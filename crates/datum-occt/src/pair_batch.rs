//! Batched pair queries ([`GeometryBackend::pair_queries_until`]): many INDEPENDENT kernel
//! queries answered CONCURRENTLY on one context, in input order.
//!
//! Every query is one call of the shim's `OcctCtx::pair_query`, a `const` method: it places
//! its operands exactly as `locate` does (a location on the shared shape, nothing pushed)
//! and measures them with the bodies of `distance` / `separation` / `common_volume`, so its
//! answer is the serial calls' answer bit for bit ([`pair_query_serial`]). It only READS
//! the arena and the shapes' shared TShapes: OCCT's distance, classifiers, box and mass
//! properties read them, and every boolean of `common_volume` is non-destructive and
//! single-threaded — it copies what it would modify (the trust model of the geometry cache
//! and the memo, which hand the same TShapes to later operations). Nothing in a query
//! meshes: BRepMesh writes triangulations into shared faces and never runs here.
//!
//! The ONE write a query makes to shared state is a flag: `TopoDS_Builder::Add` clears the
//! `Free` flag of a shape it puts into a compound (`boundary_gap` wraps a bare solid, the
//! booleans build their own compounds), and an operand's top-level TShape is shared by every
//! query over it (every sub-shape is frozen already, as a member of its parent). No result
//! reads the flag, but the BRep bytes carry it (a geometry-cache entry written later for a
//! shape sharing that TShape), and with an early stop WHICH queries ran depends on the
//! schedule. So the batch freezes every operand BEFORE its workers start
//! (`OcctCtx::freeze_operands`, on the caller's thread): during the batch every such write
//! stores back the value already there, and after it the shapes are in the same state
//! whichever queries ran.
//!
//! The answers are DETERMINISTIC whatever the thread count or schedule: each query is
//! computed whole by one thread from the same inputs, and the answers are stored at their
//! query's index. BRepExtrema's own parallel distance (and the shim's gap engine, which runs
//! its algorithm) cuts its work by the size of OCCT's default thread pool (a constant of the
//! process), never by which threads are free — so whether a query spreads it over OCCT's pool
//! at all (not when the batch's workers already fill every thread) changes no bit.
//!
//! [`GeometryBackend::pair_queries_until`]: datum_core::geom::GeometryBackend::pair_queries_until
//! [`pair_query_serial`]: datum_core::geom::pair_query_serial

use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::OnceLock;

use datum_core::geom::{GeometryError, PairAnswer, PairMeasure, PairQuery};

use super::ffi;

/// The stack of a kernel worker: the compile thread's (`datum-cli`'s `COMPILE_STACK_BYTES`),
/// where every kernel call ran before — a deep kernel recursion must not find a smaller
/// stack on a worker. Virtual memory: pages are committed only as they are touched.
const WORKER_STACK_BYTES: usize = 256 * 1024 * 1024;

/// The pool the batches run on: as many threads as rayon's global pool (so
/// `RAYON_NUM_THREADS` bounds it too), each with a [`WORKER_STACK_BYTES`] stack. `None`
/// when it cannot be built: the batches then run on the calling thread, one query after
/// the other (the same answers).
pub(crate) fn pool() -> Option<&'static rayon::ThreadPool> {
    static POOL: OnceLock<Option<rayon::ThreadPool>> = OnceLock::new();
    POOL.get_or_init(|| {
        rayon::ThreadPoolBuilder::new()
            .num_threads(rayon::current_num_threads())
            .stack_size(WORKER_STACK_BYTES)
            .thread_name(|i| format!("datum-kernel-{i}"))
            .build()
            .ok()
    })
    .as_ref()
}

/// The context, shared READ-ONLY by the workers of one batch, and the batch's operand facts
/// (`SolidFacts` in `shim.h`: whether a solid is inverted, an operand's volume — what the
/// common volumes of the batch learn about an operand, kept per exact shape so the still body
/// of a hundred probes is checked once). They hold only the shapes the queries share: what a
/// query makes for itself (a placed operand, a mesh's solids) has that call's own facts. The
/// facts live exactly as long as the batch: they are made before its workers start and
/// dropped when [`answer_until`] returns, so they never see an operand change.
struct Shared<'a>(&'a ffi::OcctCtx, &'a ffi::SolidFacts);

// SAFETY: the workers call nothing through it but `pair_query`, a `const` method that
// reads the arena (`at`) and runs read-only kernel queries and non-destructive,
// single-threaded booleans on the shapes (see the module docs and `shim.h`). The batch
// borrows the backend mutably for its whole run ([`answer_until`] is only reached through
// `&mut OcctBackend`), so nothing pushes, truncates or meshes on the context meanwhile.
// The only write a query makes to a shared TShape is `TopoDS_Builder::Add` clearing its
// `Free` flag; [`answer_until`] clears it on every operand before the workers start, so
// those concurrent writes store back the value already there (a formal race on a flag
// word, as in OCCT's own parallel booleans, that changes no bit), and no result reads it.
// The facts are written by the queries concurrently, but only under their own locks (a map
// lock, then one lock per shape), and each fact is a pure function of its shape.
unsafe impl Sync for Shared<'_> {}

impl Shared<'_> {
    /// The answer to one query (never panics: every kernel failure is its message);
    /// `inner_parallel`: whether its distances may also spread over OCCT's thread pool (the
    /// same answer either way).
    fn answer(&self, q: &PairQuery, inner_parallel: bool) -> PairAnswer {
        let mut place = [0.0f64; 16];
        for (k, at) in [q.a_at, q.b_at].into_iter().enumerate() {
            if let Some(p) = at {
                place[8 * k..8 * k + 8].copy_from_slice(&[
                    1.0, p.axis[0], p.axis[1], p.axis[2], p.angle, p.trans[0], p.trans[1],
                    p.trans[2],
                ]);
            }
        }
        let (measure, apart_above) = match q.measure {
            PairMeasure::Distance => (0, 0.0),
            PairMeasure::Separation => (1, 0.0),
            PairMeasure::CommonVolume => (2, 0.0),
            PairMeasure::SeparationThenCommon { apart_above } => (3, apart_above),
        };
        decode(self.0.pair_query(
            q.a.0,
            q.b.0,
            &place,
            measure,
            apart_above,
            inner_parallel,
            self.1,
        ))
    }
}

/// The shim's answer as the serial calls give it: a failure has its code apart from its text.
fn decode(raw: ffi::PairAnswerRaw) -> PairAnswer {
    PairAnswer {
        first: if raw.first_ok {
            Ok(raw.first)
        } else {
            Err(crate::message_err(&raw.first_error))
        },
        then: match raw.then_state {
            0 => None,
            1 => Some(Ok(raw.then)),
            _ => Some(Err(crate::message_err(&raw.then_error))),
        },
    }
}

/// Answer `queries` on `ctx` concurrently (see [`GeometryBackend::pair_queries_until`]):
/// the workers take the queries IN ORDER from a shared counter, so the earliest ones are
/// measured first; once an answer satisfies `stop`, no query after the earliest such one is
/// started (the answers after it may be `None`). Every query up to that one is answered:
/// a query is skipped only when a smaller index already stopped, so the first stopping
/// query — and everything before it — is always measured. Every operand is frozen first
/// (see the module docs), so the shapes end in the same state whichever queries ran.
///
/// [`GeometryBackend::pair_queries_until`]: datum_core::geom::GeometryBackend::pair_queries_until
pub(crate) fn answer_until(
    ctx: &mut crate::UniquePtr<ffi::OcctCtx>,
    queries: &[PairQuery],
    stop: &(dyn Fn(&PairAnswer) -> bool + Sync),
) -> Vec<Option<PairAnswer>> {
    let Some(mut ctx) = ctx.as_mut() else {
        let gone = || PairAnswer {
            first: Err(GeometryError::new("the OCCT context is gone")),
            then: None,
        };
        return queries.iter().map(|_| Some(gone())).collect();
    };
    let operands: Vec<usize> = queries.iter().flat_map(|q| [q.a.0, q.b.0]).collect();
    ctx.as_mut().freeze_operands(&operands);
    let facts = ffi::new_solid_facts();
    let Some(facts) = facts.as_ref() else {
        // Null only when the process is out of memory.
        let gone = || PairAnswer {
            first: Err(GeometryError::new(
                "the OCCT operand facts could not be made",
            )),
            then: None,
        };
        return queries.iter().map(|_| Some(gone())).collect();
    };
    let shared = Shared(ctx.into_ref().get_ref(), facts);
    let n = queries.len();
    let slots: Vec<OnceLock<PairAnswer>> = (0..n).map(|_| OnceLock::new()).collect();
    let next = AtomicUsize::new(0);
    let first_stop = AtomicUsize::new(usize::MAX);
    let work = |inner_parallel: bool| loop {
        let i = next.fetch_add(1, Ordering::Relaxed);
        if i >= n || i > first_stop.load(Ordering::Relaxed) {
            break;
        }
        let a = shared.answer(&queries[i], inner_parallel);
        if stop(&a) {
            first_stop.fetch_min(i, Ordering::Relaxed);
        }
        let _ = slots[i].set(a);
    };
    match pool() {
        Some(pool) if n > 1 && pool.current_num_threads() > 1 => {
            let threads = pool.current_num_threads();
            let workers = threads.min(n);
            // A worker per thread keeps every core busy: each query then measures its
            // distances on its own worker. Fewer queries than threads leave cores free for
            // OCCT's pool.
            let inner_parallel = workers < threads;
            pool.scope(|s| {
                for _ in 0..workers {
                    s.spawn(|_| work(inner_parallel));
                }
            });
        }
        _ => work(true),
    }
    slots.into_iter().map(OnceLock::into_inner).collect()
}

#[cfg(test)]
mod tests {
    use datum_core::geom::{GeometryBackend, Handle, PairAnswer, PairMeasure, PairQuery};

    use crate::OcctBackend;

    /// The exact BRep bytes of `h` (the geometry cache's entry format, `Free` flag included).
    fn bytes(b: &mut OcctBackend, h: Handle) -> Vec<u8> {
        b.ctx.brep_bytes(h.0).expect("exact bytes")
    }

    /// A batch of separations, each over two fresh BARE solids of its own (the first two
    /// overlapping, every other pair apart), answered with an early stop at the first query
    /// (`stop_first`) or in full; the exact bytes of every operand afterwards, and of one
    /// fresh solid no query touched.
    fn operand_bytes_after(stop_first: bool) -> (Vec<Vec<u8>>, Vec<u8>) {
        let mut b = OcctBackend::new();
        let mut queries = Vec::new();
        for i in 0..160 {
            let x = 30.0 * i as f64;
            let a = b.box3(10.0, 10.0, 10.0).expect("box");
            let a = b.translate(a, x, 0.0, 0.0).expect("move");
            let o = b.box3(10.0, 10.0, 10.0).expect("box");
            let o = b
                .translate(o, x, if i == 0 { 5.0 } else { 12.0 }, 0.0)
                .expect("move");
            queries.push(PairQuery {
                a,
                a_at: None,
                b: o,
                b_at: None,
                measure: PairMeasure::Separation,
            });
        }
        let untouched = b.box3(10.0, 10.0, 10.0).expect("box");
        let untouched = b.translate(untouched, 0.0, 0.0, 0.0).expect("move");
        let stop = |a: &PairAnswer| stop_first && matches!(a.first, Ok(v) if v <= 0.0);
        let answers = b.pair_queries_until(&queries, &stop);
        assert!(matches!(answers[0].as_ref().map(|a| &a.first), Some(Ok(v)) if *v == 0.0));
        if !stop_first {
            assert!(answers.iter().all(Option::is_some));
        }
        let ops: Vec<Handle> = queries.iter().flat_map(|q| [q.a, q.b]).collect();
        let out = ops.into_iter().map(|h| bytes(&mut b, h)).collect();
        (out, bytes(&mut b, untouched))
    }

    // Value: protects=a query that fails in a batch has the error of the call of its own: the code apart from the text; fails_when=the kernel's text is handed on as it is, `E0417:` in the middle of it; why_new=it was, and only the other batches are compared with their calls; seam=decode, as no query is known to fail this way; no_claim=which queries fail.
    #[test]
    fn a_failure_in_a_batch_keeps_its_code() {
        let raw = crate::ffi::PairAnswerRaw {
            first_ok: false,
            first: 0.0,
            first_error: "common_volume: E0417: fuse: the kernel returned a wrong solid".into(),
            then_state: 2,
            then: 0.0,
            then_error: "common_volume: E0417: cut: the kernel returned a wrong solid".into(),
        };
        let answer = super::decode(raw);
        for (said, what) in [(Some(answer.first), "fuse"), (answer.then, "cut")] {
            let e = said.expect("an answer").expect_err("a failure");
            assert_eq!(e.code.as_deref(), Some("E0417"));
            assert_eq!(
                e.message,
                format!("{what}: the kernel returned a wrong solid")
            );
        }
    }

    // Value: protects=determinism of the shapes a batch leaves behind (the bytes a later geometry-cache entry writes): with an early stop, WHICH queries after the stopping one still run depends on the schedule, and a query freezes the bare solids it measures (`TopoDS_Builder::Add` clears their `Free` flag); fails_when=the batch stops freezing its operands up front, so the operands of skipped queries stay free while a full batch freezes them; why_new=the batch is new; seam=none; no_claim=the serial path's state (it freezes only the operands of the queries it ran) and the flags of shapes built later.
    #[test]
    fn a_batch_leaves_its_operands_the_same_whichever_queries_ran() {
        let (stopped, fresh) = operand_bytes_after(true);
        let (full, _) = operand_bytes_after(false);
        // The frozen state shows in the bytes (else this test would prove nothing).
        assert_ne!(full[0], fresh, "a measured operand reads as a fresh solid");
        assert_eq!(stopped.len(), full.len());
        for (k, (s, f)) in stopped.iter().zip(&full).enumerate() {
            assert!(s == f, "operand {k} differs after an early stop");
        }
    }
}
