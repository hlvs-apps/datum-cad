//! Batched kernel MEASUREMENTS ([`GeometryBackend::measure_chains`]): independent chains of
//! volume / common-volume / guide-span / planar-bearing measurements answered CONCURRENTLY
//! on one context, each chain in its order on one worker, the answers in input order.
//!
//! Every job is the very method the serial call runs — `volume`, `common_volume` and
//! `cylindrical_spans` are `const` methods of the shim, and `planar_bearing_measure` is
//! `planar_bearing`'s body without the final push of its mask — so its answer is the serial
//! call's answer bit for bit, with the same error ([`measure_job_serial`]). None of them
//! pushes a shape: the arena is only READ. The kernel work only reads the shapes' shared
//! TShapes as in [`crate::pair_batch`] (mass properties, classifiers, non-destructive and
//! single-threaded booleans), with two writes, both kept harmless:
//!
//! * `TopoDS_Builder::Add` clears the `Free` flag of a shape it puts into a compound (the
//!   booleans of `common_volume` wrap their operands): every common-volume operand is FROZEN
//!   before the workers start (`OcctCtx::freeze_operands`, on the caller's thread), so the
//!   concurrent writes store back the value already there — and exactly the shapes the
//!   serial calls freeze end frozen. Every sub-shape (a face a guide span or a bearing puts
//!   into its own compound) is frozen already, as a member of its parent.
//! * A planar bearing extrudes faces of its COIL and patches of its SEAT; a prism may record
//!   new curves on the edges of the face it extrudes (as the serial call does). Both are
//!   shared: two placements of one coil (`locate`) are two handles over the same edges, and
//!   seats are shared by parallel coils between the same two plates. So the measurement's
//!   prisms extrude private copies of those faces (`planar_bearing_measure` in `shim.cpp`):
//!   the coil and the seat are only READ. A coil is still measured by one chain at most and
//!   by nothing else of the batch ([`private_coils`]); a batch that breaks this runs one job
//!   after the other on the caller's thread (the same answers).
//!
//! The answers are DETERMINISTIC whatever the thread count or schedule: each chain is
//! computed whole by one thread from the same inputs and stored at its index.
//!
//! [`GeometryBackend::measure_chains`]: datum_core::geom::GeometryBackend::measure_chains
//! [`measure_job_serial`]: datum_core::geom::measure_job_serial

use std::collections::BTreeSet;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::OnceLock;

use datum_core::geom::{GeometryError, MeasureAnswer, MeasureJob};

use super::{decode_spans, ffi};

/// The context, shared READ-ONLY by the workers of one batch.
struct Shared<'a>(&'a ffi::OcctCtx);

// SAFETY: the workers call nothing through it but the `const` measurement methods (see the
// module docs and `shim.h`). The batch borrows the backend mutably for its whole run
// ([`answer_chains`] is only reached through `&mut OcctBackend`), so nothing pushes,
// truncates or meshes on the context meanwhile. The shared-state writes the measurements make
// are made harmless before the workers start (operands frozen, coils private to one chain);
// a planar bearing's coil and seat are only read (its prisms extrude private copies).
unsafe impl Sync for Shared<'_> {}

fn kernel(e: crate::Exception) -> GeometryError {
    crate::message_err(e.what())
}

impl Shared<'_> {
    /// The answer to one job (never panics: every kernel failure is its message).
    fn answer(&self, job: &MeasureJob) -> MeasureAnswer {
        match *job {
            MeasureJob::Volume(h) => MeasureAnswer::Value(self.0.volume(h.0).map_err(kernel)),
            MeasureJob::CommonVolume(a, b) => {
                MeasureAnswer::Value(self.0.common_volume(a.0, b.0).map_err(kernel))
            }
            MeasureJob::CylindricalSpans {
                member,
                nominal_radius,
                bore,
            } => MeasureAnswer::Spans(
                self.0
                    .cylindrical_spans(member.0, nominal_radius, bore)
                    .map_err(kernel)
                    .and_then(|rows| decode_spans(&rows)),
            ),
            MeasureJob::PlanarBearing {
                coil,
                seat,
                center,
                coil_outward,
                seat_inward,
                tolerance,
            } => {
                let [x, y, z] = center;
                let [nx, ny, nz] = coil_outward;
                let [sx, sy, sz] = seat_inward;
                let mut area = 0.0;
                let mut offset = 0.0;
                let found = self
                    .0
                    .planar_bearing_measure(
                        coil.0,
                        seat.0,
                        &[x, y, z, nx, ny, nz, sx, sy, sz],
                        tolerance,
                        &mut area,
                        &mut offset,
                    )
                    .map_err(kernel);
                MeasureAnswer::Bearing(found.map(|f| f.then_some((area, offset))))
            }
        }
    }

    /// A chain's answers, in order, up to the first one `stop` holds for.
    fn chain(
        &self,
        jobs: &[MeasureJob],
        stop: &(dyn Fn(&MeasureAnswer) -> bool + Sync),
    ) -> Vec<MeasureAnswer> {
        let mut out = Vec::with_capacity(jobs.len());
        for job in jobs {
            let a = self.answer(job);
            let done = stop(&a);
            out.push(a);
            if done {
                break;
            }
        }
        out
    }
}

/// Whether every coil a planar bearing extrudes is measured by its own chain only: no other
/// chain names it in any job (see the module docs).
fn private_coils(chains: &[Vec<MeasureJob>]) -> bool {
    let operands = |job: &MeasureJob| match *job {
        MeasureJob::Volume(h) => vec![h.0],
        MeasureJob::CommonVolume(a, b) => vec![a.0, b.0],
        MeasureJob::CylindricalSpans { member, .. } => vec![member.0],
        MeasureJob::PlanarBearing { coil, seat, .. } => vec![coil.0, seat.0],
    };
    let mut owner: std::collections::BTreeMap<usize, usize> = Default::default();
    for (i, chain) in chains.iter().enumerate() {
        for job in chain {
            if let MeasureJob::PlanarBearing { coil, .. } = job {
                if *owner.entry(coil.0).or_insert(i) != i {
                    return false;
                }
            }
        }
    }
    chains.iter().enumerate().all(|(i, chain)| {
        chain
            .iter()
            .flat_map(operands)
            .all(|h| owner.get(&h).is_none_or(|&o| o == i))
    })
}

/// The error answer of a job its batch could not reach (never expected: every chain is
/// taken by exactly one worker).
fn unanswered(job: &MeasureJob) -> MeasureAnswer {
    let e = || GeometryError::new("the measurement batch left this job unanswered");
    match job {
        MeasureJob::Volume(_) | MeasureJob::CommonVolume(..) => MeasureAnswer::Value(Err(e())),
        MeasureJob::CylindricalSpans { .. } => MeasureAnswer::Spans(Err(e())),
        MeasureJob::PlanarBearing { .. } => MeasureAnswer::Bearing(Err(e())),
    }
}

/// Answer `chains` on `ctx` concurrently (see [`GeometryBackend::measure_chains`]): the
/// workers take the chains IN ORDER from a shared counter, each runs a whole chain. Every
/// common-volume operand is frozen first (see the module docs).
///
/// [`GeometryBackend::measure_chains`]: datum_core::geom::GeometryBackend::measure_chains
pub(crate) fn answer_chains(
    ctx: &mut crate::UniquePtr<ffi::OcctCtx>,
    chains: &[Vec<MeasureJob>],
    stop: &(dyn Fn(&MeasureAnswer) -> bool + Sync),
) -> Vec<Vec<MeasureAnswer>> {
    let Some(mut ctx) = ctx.as_mut() else {
        let gone = || MeasureAnswer::Value(Err(GeometryError::new("the OCCT context is gone")));
        return chains.iter().map(|_| vec![gone()]).collect();
    };
    let operands: BTreeSet<usize> = chains
        .iter()
        .flatten()
        .filter_map(|job| match *job {
            MeasureJob::CommonVolume(a, b) => Some([a.0, b.0]),
            _ => None,
        })
        .flatten()
        .collect();
    let operands: Vec<usize> = operands.into_iter().collect();
    ctx.as_mut().freeze_operands(&operands);
    let shared = Shared(ctx.into_ref().get_ref());
    let n = chains.len();
    let slots: Vec<OnceLock<Vec<MeasureAnswer>>> = (0..n).map(|_| OnceLock::new()).collect();
    let next = AtomicUsize::new(0);
    let work = || loop {
        let i = next.fetch_add(1, Ordering::Relaxed);
        if i >= n {
            break;
        }
        let _ = slots[i].set(shared.chain(&chains[i], stop));
    };
    match crate::pair_batch::pool() {
        Some(pool) if n > 1 && pool.current_num_threads() > 1 && private_coils(chains) => {
            let workers = pool.current_num_threads().min(n);
            pool.scope(|s| {
                for _ in 0..workers {
                    s.spawn(|_| work());
                }
            });
        }
        _ => work(),
    }
    slots
        .into_iter()
        .zip(chains)
        .map(|(slot, chain)| {
            slot.into_inner()
                .unwrap_or_else(|| chain.iter().take(1).map(unanswered).collect())
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use datum_core::geom::{measure_job_serial, GeometryBackend, MeasureJob};

    use crate::OcctBackend;

    use super::private_coils;

    // Value: protects=the batch's write rule: a planar bearing extrudes its coil's faces, so a batch whose coil another chain also measures must not run concurrently; fails_when=private_coils lets a shared coil through; why_new=the batch is new; seam=none; no_claim=TShape sharing between distinct handles (a located copy of a coil).
    #[test]
    fn a_coil_measured_by_two_chains_is_not_private() {
        let mut b = OcctBackend::new();
        let coil = b.cylinder(10.0, 5.0).expect("coil");
        let seat = b.box3(20.0, 20.0, 2.0).expect("seat");
        let bearing = MeasureJob::PlanarBearing {
            coil,
            seat,
            center: [0.0; 3],
            coil_outward: [0.0, 0.0, -1.0],
            seat_inward: [0.0, 0.0, -1.0],
            tolerance: 0.025,
        };
        assert!(private_coils(&[
            vec![bearing],
            vec![MeasureJob::Volume(seat)]
        ]));
        assert!(!private_coils(&[
            vec![bearing],
            vec![MeasureJob::Volume(coil)]
        ]));
        assert!(!private_coils(&[vec![bearing], vec![bearing]]));
        assert!(private_coils(&[vec![bearing, bearing]]));
    }

    // Value: protects=bit-exactness of every batched measurement against its serial method (the reference measure_job_serial), on any number of chains; fails_when=a const shim method diverges from the method the serial call runs, a planar bearing's area / offset differs without its pushed mask, or answers land at the wrong index; why_new=the batch is new; seam=none; no_claim=the speed-up.
    #[test]
    fn a_batch_answers_every_job_like_its_method() {
        let mut b = OcctBackend::new();
        let mut chains = Vec::new();
        for i in 0..12 {
            let x = 40.0 * i as f64;
            let coil = b.cylinder(10.0, 5.0).expect("coil");
            let coil = b.translate(coil, x, 0.0, 0.1 * i as f64).expect("move");
            let seat = b.box3(20.0, 20.0, 2.0).expect("seat");
            let seat = b.translate(seat, x - 10.0, -10.0, -2.0).expect("move");
            let rod = b.cylinder(4.0, 30.0).expect("rod");
            let rod = b.translate(rod, x, 0.0, -10.0).expect("move");
            let down = [0.0, 0.0, -1.0];
            chains.push(vec![
                MeasureJob::PlanarBearing {
                    coil,
                    seat,
                    center: [x, 0.0, 0.1 * i as f64],
                    coil_outward: down,
                    seat_inward: down,
                    tolerance: 0.025,
                },
                MeasureJob::PlanarBearing {
                    coil,
                    seat,
                    center: [x, 0.0, 0.0],
                    coil_outward: down,
                    seat_inward: down,
                    tolerance: 0.025,
                },
            ]);
            chains.push(vec![
                MeasureJob::Volume(rod),
                MeasureJob::CommonVolume(rod, seat),
                MeasureJob::CylindricalSpans {
                    member: rod,
                    nominal_radius: 2.0,
                    bore: false,
                },
            ]);
        }
        chains.push(vec![MeasureJob::Volume(datum_core::geom::Handle(1 << 40))]);
        let stop = |_: &datum_core::geom::MeasureAnswer| false;
        let batch = b.measure_chains(&chains, &stop);
        let serial: Vec<Vec<_>> = chains
            .iter()
            .map(|chain| {
                chain
                    .iter()
                    .map(|j| measure_job_serial(&mut b, j))
                    .collect()
            })
            .collect();
        // Bit for bit: the `Debug` form prints every number in its shortest round-trip form.
        assert_eq!(format!("{batch:?}"), format!("{serial:?}"));
        assert!(
            batch
                .iter()
                .flatten()
                .any(|a| matches!(a, datum_core::geom::MeasureAnswer::Bearing(Ok(Some(_))))),
            "some bearing is found"
        );
        assert!(batch
            .last()
            .is_some_and(|c| matches!(c[..], [datum_core::geom::MeasureAnswer::Value(Err(_))])));
        // Every chain cut after its first answer: that answer, nothing after it.
        let first = b.measure_chains(&chains, &|_| true);
        let heads: Vec<Vec<_>> = serial.iter().map(|c| c[..1].to_vec()).collect();
        assert_eq!(format!("{first:?}"), format!("{heads:?}"));
    }
}
