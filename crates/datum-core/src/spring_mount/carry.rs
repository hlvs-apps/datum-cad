//! CARRY: the guides of a closing member's printed coils bring it home through the closing
//! stroke.
//!
//! A printed coil whose guide is a third part must be compressed with that guide already
//! fastened to the first seat ([`super::GeneralInstalled::guide_first`]). When the closing
//! member `b` cannot go in past its guides (a yoke over the shoulders of the legs that guide
//! its coils), no order of single parts and pre-assembled groups exists, but a person still
//! mounts it: `b` is held one STROKE short of its seat with its coils relaxed between it and
//! the first seats, each guide is pushed in through `b` and its coil until the guide's stop
//! meets `b`, and then `b` and its guides are pushed home together, compressing the coils.
//! The guides are fastened to the first seats afterwards (the hold of `b` lasts until then,
//! [`super::hold`]).
//!
//! `b` may be a pre-assembled GROUP, and so may a guide: a guide with the parts fastened to it
//! that cannot leave it on their own (a bottom plate resting on the shoulders of two legs and
//! screwed to both) is put together on the bench and threaded in as ONE CARRIER GROUP, which
//! then carries `b` home with the other groups. The groups and their sweeps are the search's
//! (`insertion.rs` `withdraw_carry`, [`crate::insertion::Carry::carrier_groups`]); every rule
//! below is per guide: each member of a carrier group that guides a coil is its own guide of
//! its own coil.
//!
//! [`Scene::carry_rule`] decides, once per closing member and independent of which other
//! parts are in, whether that move is open to it; [`Scene::carry_coils`] proves the coils'
//! side of one carry in a given state (the rigid sweeps are the search's,
//! `insertion.rs` `withdraw_carry`). The rule, per coil (pose frame: the first seat at
//! `z = 0`, `+Z` toward `b`; the stroke `S`, the installed length `L`, the end turns `e` =
//! the wire's axial thickness):
//!
//! - TOUCH: every guide touches `b` in the finished assembly (else UNPROVEN: no stop of it
//!   brings `b` home, but it might still go in on its own through `b` held one stroke short, a
//!   carry this rule does not plan);
//! - STOP: every guide is a finished end stop of `b` ([`Scene::released`]'s stops: a slide /
//!   rail at the end of its range, the stops locking `b`'s spin), every such stop guides one of
//!   the coils, and `b`'s end face bears, MEASURED, on each one, so pushing the guide pushes
//!   `b` (else UNPROVEN);
//! - ROD: each guide is a rod through its coil (a bore round it is UNPROVEN: the rules below
//!   measure a rod);
//! - CAPTIVITY: the guide is in every active turn at every pose of the stroke: its material
//!   reaches past `e − S` (else REFUSED: the loaded turns would ride on nothing), proven slab
//!   by slab inside the coil's bore over `[e − S, e]`, at most 256 slabs (the finished guide
//!   fit, `E0837`, covers `[e, L − e]`);
//! - NO CATCH: a guide section that grows toward `b` must not move into the loaded active
//!   turns. Each full cylindrical section of the guide whose end toward the first seat lies
//!   at `z_s` with `e < z_s + S` and `z_s < L − e` moves from `z_s + S` to `z_s` through
//!   turns that sat on the guide between it and the first seat (lower `z`). When the guide
//!   has no material within 0.1 mm inside that section's radius over one wire thickness on
//!   that side (a square shoulder), a turn off-centre by more than the bore's clearance on the
//!   section would catch on it. Where the turns sit inside their play is not measured, so a
//!   square shoulder leaves the carry UNPROVEN (never refused), with the clearance and what
//!   locates the coil's end in the reason. A full coaxial taper up to 45° opens a centered
//!   path. The sweep checks the coil envelope enlarged by the positioning allowance against
//!   every solid in that state, including the complete guide. Without that envelope proof,
//!   other guide faces toward the first seat can also leave the carry unproven.
//!
//! A REFUSED rule (the reach of CAPTIVITY) is a witnessed `E0840` (the carry is no move for
//! this design); anything not proven either way is a `W0832`.

use super::general::overlap;
use super::{shift, MountAction, Scene, SpringStep, AXIAL_EPS};
use crate::diag::Diagnostic;
use crate::geom::{GeometryBackend, GeometryError, GeometryResult, Handle};
use crate::mechanism::place;
use crate::spring::GuideKind;
use crate::spring_pose::general::scale;

/// How far inside a guide section's radius (mm) the band on the first seat's side of its end
/// must be empty for the end to count as a square shoulder.
const SHOULDER_DEPTH: f64 = 0.1;
/// Common volume (mm³) below which a probe meets no material.
const PROBE_EPS: f64 = 1e-6;
/// How far two coils' strokes (mm) may differ for one carry (the accepted geometry
/// tolerance).
const STROKE_EPS: f64 = 1e-3;
/// How far apart (mm) a guide and its closing member may stand in the finished assembly and
/// still touch (the accepted geometry tolerance).
const TOUCH_MM: f64 = 1e-3;
/// How far (mm) NO CATCH shifts a guide toward the first seat to find its faces that face
/// it: the accepted geometry tolerance, so a gap under it below a face is no gap.
const FACE_SHIFT: f64 = 1e-3;
/// The volume (mm³) of the shifted guide outside itself above which a face counts: a face
/// of the accepted tolerance squared (0.001 mm by 0.001 mm) shifted [`FACE_SHIFT`] — any
/// larger face, however small, could catch a turn that sits off-centre.
const FACE_EPS: f64 = FACE_SHIFT * FACE_SHIFT * FACE_SHIFT;
/// The most half-wire slabs CAPTIVITY probes over one stroke: a longer stroke (or a thinner
/// wire) leaves the carry unproven instead of running unbounded geometry.
const MAX_SLABS: usize = 256;
/// Radial allowance around the coaxial coil path when the installer keeps the turns centered.
pub(crate) const CARRY_CENTERING_MM: f64 = 0.1;

enum CoilCarry {
    Clear,
    Centered,
    Unproven(String),
}

/// A carry open to closing member `closer` ([`Scene::carry_rule`]).
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct CarryPlan {
    pub closer: usize,
    /// The guides that carry it (its end stops), ascending.
    pub carriers: Vec<usize>,
    /// The general springs it closes (all printed coils on those guides).
    pub springs: Vec<usize>,
    /// The withdrawal direction: the coils' push (`+Z` of their poses).
    pub axis: [f64; 3],
    /// The closing stroke (mm).
    pub stroke: f64,
    /// `(guide, spring site)` of each coil, by guide.
    pub threads: Vec<(usize, usize)>,
    /// Use the wider envelope for the controlled, centered coil path.
    pub center_coils: bool,
}

/// Why no carry is open to a closing member: the reason, and whether it is witnessed (`E0840`) or only unproven (`W0832`).
#[derive(Clone, Debug)]
pub(crate) struct CarryRefusal {
    pub why: String,
    pub witnessed: bool,
}

/// A length for a message: at most two decimals, no trailing zeros.
fn mm(v: f64) -> String {
    let s = format!("{v:.2}");
    let s = s.trim_end_matches('0').trim_end_matches('.');
    if s == "-0" {
        "0".to_owned()
    } else {
        s.to_owned()
    }
}

impl Scene<'_> {
    /// Whether the CARRY ([`self`]) is open to closing member `b`, independent of the present
    /// set: its plan, or why not. `name` renders a member for the messages.
    pub(crate) fn carry_rule(
        &self,
        backend: &mut impl GeometryBackend,
        b: usize,
        name: &dyn Fn(usize) -> String,
    ) -> Result<CarryPlan, CarryRefusal> {
        let springs: Vec<usize> = (0..self.general.len())
            .filter(|&i| self.general[i].pose.members.b == b)
            .collect();
        let Some(&first) = springs.first() else {
            return Err(CarryRefusal {
                why: format!("{} closes no spring", name(b)),
                witnessed: false,
            });
        };
        let unknown = |why: String| CarryRefusal {
            why,
            witnessed: false,
        };
        if self.springs.iter().any(|s| {
            let m = s.pose.members;
            m.a == b || m.b == b
        }) || self.general.iter().any(|s| s.pose.members.a == b)
        {
            return Err(unknown(format!(
                "{} is also a seat of another spring",
                name(b)
            )));
        }
        let axis = self.general[first].pose.frame.z_axis();
        let mut stroke = f64::NEG_INFINITY;
        let mut strokes = Vec::with_capacity(springs.len());
        for &i in &springs {
            let s = &self.general[i];
            let (Some(c), Some(_)) = (s.printed_coil(), s.guide_first()) else {
                return Err(unknown(format!(
                    "{} closes spring #{} that is no printed coil on a guide of its own",
                    name(b),
                    s.pose.site.0
                )));
            };
            let same = s
                .pose
                .frame
                .z_axis()
                .into_iter()
                .zip(axis)
                .all(|(p, q)| (p - q).abs() <= AXIAL_EPS);
            let own = c.coil.free - s.pose.length;
            if !same || !(own.is_finite() && own > 0.0) {
                return Err(unknown(format!(
                    "the coils {} closes do not share one closing stroke",
                    name(b)
                )));
            }
            stroke = stroke.max(own);
            strokes.push(own);
        }
        if strokes.iter().any(|&s| stroke - s > STROKE_EPS) {
            return Err(unknown(format!(
                "the coils {} closes are compressed by different strokes",
                name(b)
            )));
        }
        // TOUCH: a guide whose stop brings `b` home bears on it in the finished assembly. One
        // that stands off it is no carrier, but it may still go in another way (through `b`
        // held one stroke short, to its own seat, before the others carry `b` home), a move this
        // rule does not plan: unproven, never witnessed.
        let closer = self.members.get(b).map(|m| m.handle);
        for &i in &springs {
            let Some(g) = self.general[i].guide_first() else {
                continue;
            };
            let gap = match (closer, self.members.get(g)) {
                (Some(closer), Some(guide)) => backend.separation(guide.handle, closer),
                _ => Err(GeometryError::new(
                    "the guide or the closing member is unmeasured",
                )),
            };
            match gap {
                Ok(gap) if gap.is_finite() && gap > TOUCH_MM => {
                    return Err(unknown(format!(
                        "{} does not touch {} in the finished assembly ({} mm apart), so no \
                         stop of it brings {} home, and datum plans no carry in which it goes in \
                         on its own",
                        name(g),
                        name(b),
                        mm(gap),
                        name(b)
                    )));
                }
                Ok(gap) if gap.is_finite() => {}
                Ok(_) => {
                    return Err(unknown(format!(
                        "the gap between {} and {} is unmeasured",
                        name(g),
                        name(b)
                    )))
                }
                Err(e) => return Err(unknown(e.message)),
            }
        }
        // STOP: the guides are the closing member's finished end stops.
        let carriers = match self.stops.get(first).cloned().flatten() {
            Some(stops) if !stops.is_empty() => stops,
            _ => {
                let guide = self.general[first].guide_first().unwrap_or(b);
                return Err(unknown(format!(
                    "{} rests on no finished end stop of its guide {} (a slide or rail at \
                         the end of its range that it bears on, the stops locking its spin), \
                         so pushing the guide is not proven to carry it",
                    name(b),
                    name(guide)
                )));
            }
        };
        for &i in &springs {
            let s = &self.general[i];
            let guide = s.guide_first().unwrap_or(b);
            if self.stops.get(i).cloned().flatten().as_ref() != Some(&carriers)
                || !carriers.contains(&guide)
                || carriers.contains(&s.pose.members.a)
            {
                return Err(unknown(format!(
                    "the guide {} of spring #{} is not one of the end stops {} rests on",
                    name(guide),
                    s.pose.site.0,
                    name(b)
                )));
            }
        }
        // Every carrier pushes `b` home: each is the guide of a coil it closes (a stop that
        // threads no coil is no move this rule plans), and `b`'s end face bears, MEASURED, on
        // each one (the stops ask it of one only; a guide that only touches `b` sideways, in
        // its bore, pushes nothing).
        for &c in &carriers {
            if !springs
                .iter()
                .any(|&i| self.general[i].guide_first() == Some(c))
            {
                return Err(unknown(format!(
                    "{} is an end stop of {} but guides none of the coils it closes, so the \
                     carry does not plan how it goes in",
                    name(c),
                    name(b)
                )));
            }
            if !self.bears_on_stop(backend, first, c) {
                return Err(unknown(format!(
                    "{} is not measured bearing on {} along the push, so pushing it is not \
                     proven to carry {} home",
                    name(b),
                    name(c),
                    name(b)
                )));
            }
        }
        // CAPTIVITY and NO CATCH, coil by coil.
        let mut unproven = None;
        let mut center_coils = false;
        for &i in &springs {
            match self.carry_coil_rule(backend, i, stroke, name) {
                Ok(CoilCarry::Clear) => {}
                Ok(CoilCarry::Centered) => center_coils = true,
                Ok(CoilCarry::Unproven(why)) => {
                    unproven.get_or_insert(unknown(why));
                }
                Err(refusal) => return Err(refusal),
            }
        }
        if let Some(refusal) = unproven {
            return Err(refusal);
        }
        let mut threads: Vec<(usize, usize)> = springs
            .iter()
            .filter_map(|&i| {
                let s = &self.general[i];
                Some((s.guide_first()?, s.pose.site.0))
            })
            .collect();
        threads.sort_unstable();
        Ok(CarryPlan {
            closer: b,
            carriers,
            springs,
            axis,
            stroke,
            threads,
            center_coils,
        })
    }

    /// CAPTIVITY and NO CATCH ([`self`]) for general spring `i` carried through `stroke`:
    /// An error is a witnessed obstruction.
    fn carry_coil_rule(
        &self,
        backend: &mut impl GeometryBackend,
        i: usize,
        stroke: f64,
        name: &dyn Fn(usize) -> String,
    ) -> Result<CoilCarry, CarryRefusal> {
        let s = &self.general[i];
        let p = &s.pose;
        let Some(c) = s.printed_coil() else {
            return Ok(CoilCarry::Unproven("the coil is no printed coil".into()));
        };
        let Some(g) = s.guide_first() else {
            return Ok(CoilCarry::Unproven(
                "the coil has no guide of its own".into(),
            ));
        };
        let site = p.site.0;
        if c.guide.spec.kind != GuideKind::Rod {
            return Ok(CoilCarry::Unproven(format!(
                "spring #{site}'s guide {} is a bore round the coil, not a rod through it: the \
                 carry is measured for a rod only",
                name(g)
            )));
        }
        let refuse = |why: String| CarryRefusal {
            why,
            witnessed: true,
        };
        let unmeasured =
            |e: GeometryError| format!("the carry of spring #{site} is unmeasured: {}", e.message);
        let (Some(guide), Some(seat)) = (self.members.get(g), self.members.get(p.members.a)) else {
            return Ok(CoilCarry::Unproven(format!(
                "the carry of spring #{site} is unmeasured"
            )));
        };
        let length = p.length;
        let end = c.coil.thickness + 0.002 * c.coil.thickness + 0.0001;
        let bore = c.coil.diameter / 2.0 - c.coil.width / 2.0;
        let outside = c.coil.diameter / 2.0 + c.coil.width / 2.0;
        let to_pose = p.frame.inverse();
        let local = match place(backend, guide.handle, &to_pose) {
            Ok(h) => h,
            Err(e) => return Ok(CoilCarry::Unproven(unmeasured(e))),
        };
        // CAPTIVITY: the guide's reach toward the first seat at the start of the stroke.
        let reach = match backend.measure_bbox_tight(local) {
            Ok(b) => b.min[2],
            Err(e) => return Ok(CoilCarry::Unproven(unmeasured(e))),
        };
        if reach > end - stroke + 1e-6 {
            return Err(refuse(format!(
                "at the start of the stroke, {} mm short of its seat, {} ends {} mm from the \
                 first seat, short of spring #{site}'s active turns (they begin {} mm from it): \
                 the loaded turns there would ride on no guide",
                mm(stroke),
                name(g),
                mm(reach + stroke),
                mm(end)
            )));
        }
        // NO CATCH: every full cylindrical section's end toward the first seat.
        let spans = match backend.cylindrical_spans(local, bore, false) {
            Ok(spans) => spans,
            Err(e) => return Ok(CoilCarry::Unproven(unmeasured(e))),
        };
        let mut unproven = None;
        let mut tapers = None;
        let mut centered = false;
        for span in spans {
            if span.axis[0].hypot(span.axis[1]) > 1e-7
                || span.origin[0].hypot(span.origin[1]) > 1e-6
            {
                continue;
            }
            let z = span.axial[0].min(span.axial[1]);
            let r = span.radius;
            if !(z + stroke > end + 1e-6 && z < length - end - 1e-6) {
                continue;
            }
            let thickness = c.coil.thickness;
            let band = (|| -> GeometryResult<(f64, f64)> {
                let outer = backend.cylinder(2.0 * r, thickness)?;
                let inner = backend.cylinder(2.0 * (r - SHOULDER_DEPTH).max(0.0), thickness)?;
                let ring = backend.cut(outer, inner)?;
                let ring = backend.translate(ring, 0.0, 0.0, z - thickness)?;
                Ok((backend.common_volume(ring, local)?, backend.volume(ring)?))
            })();
            let (filled, full) = match band {
                Ok(v) => v,
                Err(e) => return Ok(CoilCarry::Unproven(unmeasured(e))),
            };
            if !(filled.is_finite() && full.is_finite()) {
                return Ok(CoilCarry::Unproven(format!(
                    "the carry of spring #{site} is unmeasured"
                )));
            }
            if filled >= full - PROBE_EPS {
                // The guide is at least as wide toward the first seat: no shoulder faces the
                // turns here.
                continue;
            }
            if filled > PROBE_EPS {
                // A measured taper leading to this cylindrical section opens a centered
                // path. The path relies on positioning the coils. The full widened envelope
                // is swept in carry_coils, so it needs no friction or self-centering model.
                let cones = tapers.get_or_insert_with(|| {
                    backend
                        .conical_spans(local, bore, false)
                        .unwrap_or_default()
                });
                if cones.iter().any(|cone| {
                    let [lo, hi] = cone.axial;
                    let [small, large] = cone.radius;
                    cone.axis[0].hypot(cone.axis[1]) <= 1e-7
                        && cone.origin[0].hypot(cone.origin[1]) <= 1e-6
                        && (hi - z).abs() <= 1e-5
                        && (large - r).abs() <= 1e-5
                        && large > small + 1e-6
                        && large - small <= hi - lo + 1e-6
                        && large <= bore - CARRY_CENTERING_MM
                }) {
                    centered = true;
                    continue;
                }
                unproven.get_or_insert_with(|| {
                    format!(
                        "the Ø{} section of {} ends {} mm from the first seat, inside spring \
                         #{site}'s loaded turns during the stroke, in no square shoulder datum \
                         can measure (a lead-in it does not prove)",
                        mm(2.0 * r),
                        name(g),
                        mm(z)
                    )
                });
                continue;
            }
            // A square shoulder: what centres the turns it moves into?
            let clearance = bore - r;
            let recess = match self.seat_recess(backend, seat.handle, &to_pose, outside, end) {
                Ok(recess) => recess,
                Err(e) => return Ok(CoilCarry::Unproven(unmeasured(e))),
            };
            let centred = recess.is_some_and(|wall| wall - outside <= clearance + 1e-6);
            if centred {
                unproven.get_or_insert_with(|| {
                    format!(
                        "the Ø{} section of {} ends in a square shoulder {} mm from the first \
                         seat, inside spring #{site}'s loaded turns during the stroke; the \
                         seat's recess centres the coil's end, but not the turns between",
                        mm(2.0 * r),
                        name(g),
                        mm(z)
                    )
                });
                continue;
            }
            let located = match recess {
                Some(wall) => format!(
                    "the recess round the first seat (Ø{}) leaves the coil (Ø{} outside) {} mm \
                     of play",
                    mm(2.0 * wall),
                    mm(2.0 * outside),
                    mm(wall - outside)
                ),
                None => "nothing at the first seat locates the coil's end".to_owned(),
            };
            // Unproven, never witnessed: the play lets a turn sit off-centre enough to catch,
            // but where the turns sit inside it is not measured — a turn that stays centred
            // passes the shoulder — so no catch is proven and the carry is not refused.
            unproven.get_or_insert_with(|| {
                format!(
                    "the Ø{} section of {} ends in a square shoulder {} mm from the first seat, \
                     inside spring #{site}'s turns for the whole stroke: it moves from {} mm to {} \
                     mm from that seat, into turns that sat on the thinner section between it and \
                     the seat. A turn more than {} mm off-centre there (the coil's Ø{} bore on \
                     Ø{}) would catch on the shoulder under load, and nothing centres the turns \
                     closer: {located}; where the turns sit inside that play is not measured",
                    mm(2.0 * r),
                    name(g),
                    mm(z),
                    mm(z + stroke),
                    mm(z),
                    mm(clearance),
                    mm(2.0 * bore),
                    mm(2.0 * r)
                )
            });
        }
        if let Some(why) = unproven {
            return Ok(CoilCarry::Unproven(why));
        }
        // NO CATCH, every other shape: the spans above are the full, exactly coaxial
        // cylinders only. Any face of the guide inside the bore that faces the first seat
        // within the same band (a key, a flat, a polygon or cone section, an off-axis collar)
        // shows as material of the guide shifted a hair (`FACE_SHIFT`) toward the first seat
        // where the guide is not — however narrow the face, and whatever other feature lies
        // further down. Datum measures no catch for such a face, so it leaves the carry
        // unproven.
        let (lo, hi) = (end - stroke, length - end - FACE_SHIFT);
        if !centered && hi > lo {
            let faces = (|| -> GeometryResult<f64> {
                let shifted = backend.translate(local, 0.0, 0.0, -FACE_SHIFT)?;
                let below = backend.cut(shifted, local)?;
                let band = backend.cylinder(2.0 * bore, hi - lo)?;
                let band = backend.translate(band, 0.0, 0.0, lo)?;
                backend.common_volume(band, below)
            })();
            let faces = match faces {
                Ok(v) if v.is_finite() => v,
                Ok(_) => {
                    return Ok(CoilCarry::Unproven(format!(
                        "the carry of spring #{site} is unmeasured"
                    )))
                }
                Err(e) => return Ok(CoilCarry::Unproven(unmeasured(e))),
            };
            if faces > FACE_EPS {
                return Ok(CoilCarry::Unproven(format!(
                    "{} has a face toward the first seat inside spring #{site}'s loaded turns \
                     during the stroke that is no full coaxial cylinder's end (a key, a flat, a \
                     polygon or cone section, an off-axis collar): a turn could catch on it, and \
                     datum does not measure that",
                    name(g)
                )));
            }
        }
        // CAPTIVITY, proven: guide material inside the bore in every half-wire slab over
        // `[end - stroke, end]` (a turn's band always contains one).
        let slab = c.coil.thickness / 2.0;
        let slabs = (stroke / slab).ceil();
        if !(slab > 0.0 && slabs.is_finite() && slabs <= MAX_SLABS as f64) {
            return Ok(CoilCarry::Unproven(format!(
                "spring #{site}'s stroke ({} mm) is more than {MAX_SLABS} half-wire slabs: the \
                 guide inside its turns over it is not measured",
                mm(stroke)
            )));
        }
        // Counted, not accumulated: `slabs` probes, the last one ending at `end`.
        for k in 0..slabs as usize {
            let at = end - stroke + k as f64 * slab;
            let height = slab.min(end - at).max(1e-3);
            let present = (|| -> GeometryResult<bool> {
                let probe = backend.cylinder(2.0 * bore, height)?;
                let probe = backend.translate(probe, 0.0, 0.0, at)?;
                Ok(backend.common_volume(probe, local)? > PROBE_EPS)
            })();
            match present {
                Ok(true) => {}
                Ok(false) => {
                    return Ok(CoilCarry::Unproven(format!(
                        "{} is not proven inside spring #{site}'s turns {} mm from the first \
                         seat at the start of the stroke",
                        name(g),
                        mm(at)
                    )))
                }
                Err(e) => return Ok(CoilCarry::Unproven(unmeasured(e))),
            }
        }
        Ok(if centered {
            CoilCarry::Centered
        } else {
            CoilCarry::Clear
        })
    }

    /// The radius of the narrowest bore wall of the first seat (placed by `to_pose` in the
    /// coil's pose frame) that surrounds the coil's end turn (`[0, end]`) at or outside its
    /// outer radius `outside` — the recess that centres the coil's end — or `None`.
    fn seat_recess(
        &self,
        backend: &mut impl GeometryBackend,
        seat: Handle,
        to_pose: &crate::assembly::Transform,
        outside: f64,
        end: f64,
    ) -> GeometryResult<Option<f64>> {
        let local = place(backend, seat, to_pose)?;
        let spans = backend.cylindrical_spans(local, outside, true)?;
        Ok(spans
            .into_iter()
            .filter(|s| {
                let (lo, hi) = (s.axial[0].min(s.axial[1]), s.axial[0].max(s.axial[1]));
                s.axis[0].hypot(s.axis[1]) <= 1e-7
                    && s.origin[0].hypot(s.origin[1]) <= 1e-6
                    && s.radius >= outside - 1e-6
                    && hi.min(end) - lo.max(0.0) > 1e-6
            })
            .map(|s| s.radius)
            .reduce(f64::min))
    }

    /// Whether the carry `plan` may start in `present`, its UNITS being the members of
    /// `units` (the closing member's fastened group first, then the carrier groups — each goes
    /// in as one): its coils installed and no other spring (no other coil's state to keep), no
    /// installed hardware between two units or between a unit and a part outside the carry
    /// (only the hardware fastening ONE unit's members to each other is put in on the bench
    /// and comes in with it), no relaxed leaf standing (its blade is in no member's rigid
    /// view), and each coil's closing member released or held there (a later part takes its
    /// push) — released onto guides fastened to the first seat when the closing member is not
    /// held.
    pub(crate) fn carry_ready(
        &self,
        present: &[bool],
        plan: &CarryPlan,
        units: &[Vec<usize>],
    ) -> bool {
        let unit_of = |m: usize| units.iter().position(|u| u.contains(&m));
        plan.springs
            .iter()
            .all(|&i| self.general[i].installed(present))
            && self
                .general
                .iter()
                .enumerate()
                .all(|(i, s)| plan.springs.contains(&i) || !s.installed(present))
            && !self.springs.iter().any(|s| Self::installed(s, present))
            && !self.general.iter().any(|s| s.relaxed_leaf(present))
            && !self.hardware.iter().any(|h| {
                let home = h.members.first().copied().and_then(&unit_of);
                h.members.iter().all(|&m| Self::present(present, m))
                    && h.members.iter().any(|&m| unit_of(m).is_some())
                    && !(home.is_some() && h.members.iter().all(|&m| unit_of(m) == home))
            })
            && plan.springs.iter().all(|&i| {
                if self.held_spring(present, i) {
                    return true;
                }
                if !self.released(present, i) {
                    return false;
                }
                let (a, b) = (
                    self.general[i].pose.members.a,
                    self.general[i].pose.members.b,
                );
                let without = Self::without(present, b);
                self.general[i]
                    .guide_first()
                    .is_none_or(|g| self.secured(&without, g, a))
            })
    }

    /// The coils' side of the carry `plan` in `present` ([`self`]), the carried unit being
    /// the members of `inside`: for each coil, the tube it may fill — relaxed while the
    /// closing member's group comes in (as one unit over `approach`, on the closer or on the
    /// first seat), loaded over the stroke — clear of every present part outside the unit and
    /// of the installed hardware not carried with it; the tube relative to each member of the
    /// unit over that member's own travel in `moves` (its group's: the closer group's
    /// `approach`, a carrier group's threading travel from its stop pose out) and the stroke,
    /// and relative to the hardware carried in with each unit over that unit's travel, clear
    /// of them. Returns each coil's spring step.
    pub(crate) fn carry_coils(
        &self,
        backend: &mut impl GeometryBackend,
        present: &[bool],
        plan: &CarryPlan,
        inside: &[bool],
        approach: f64,
        moves: &[(usize, f64)],
    ) -> Result<Vec<SpringStep>, Diagnostic> {
        let unit = |m: usize| Self::present(inside, m);
        let travel_of = |m: usize| moves.iter().find(|&&(x, _)| x == m).map(|&(_, t)| t);
        let furthest = moves.iter().map(|&(_, t)| t).fold(approach, f64::max);
        let mut steps = Vec::with_capacity(plan.springs.len());
        for &i in &plan.springs {
            let s = &self.general[i];
            let p = &s.pose;
            let fail = |why: String| p.diagnostic(self.design, why, "W0832");
            let Some(c) = s.printed_coil() else {
                return Err(fail("the carried coil is no printed coil".into()));
            };
            let up = p.frame.z_axis();
            let stroke = plan.stroke;
            let length = p.length;
            let centering = if plan.center_coils {
                CARRY_CENTERING_MM
            } else {
                0.0
            };
            // The carry accepts nearly parallel axes. Cover their lateral divergence over
            // the entire translation, including the approach from outside the assembly.
            let error = std::array::from_fn::<_, 3, _>(|j| up[j] - plan.axis[j]);
            let drift = error[0].hypot(error[1]).hypot(error[2]);
            let tube = |length: f64, travel: f64| {
                let mut envelope = c.envelope(length);
                let extra = centering + drift * travel;
                envelope.inner_radius -= extra;
                envelope.outer_radius += extra;
                envelope
            };
            let hit = (|| -> GeometryResult<Option<String>> {
                // Relaxed (on the closer as it comes in, or on the first seat) and loaded.
                let fixed_travel = approach.max(stroke);
                let fixed = tube(length + fixed_travel, fixed_travel).build(backend, &p.frame)?;
                for (m, member) in self.members.iter().enumerate() {
                    if Self::present(present, m)
                        && !unit(m)
                        && overlap(backend, fixed, member.handle)?
                    {
                        return Ok(Some(format!(
                            "the carried coil's envelope meets member #{m}"
                        )));
                    }
                }
                // Installed hardware: what stays meets the fixed tube; what rides with the
                // group meets the tube relative to it (below).
                let mut riding = Vec::new();
                for h in &self.hardware {
                    if !h.members.iter().all(|&m| Self::present(present, m)) {
                        continue;
                    }
                    let solid = h.solid.ok_or_else(|| {
                        GeometryError::new(format!("hardware `{}` is unmeasured", h.name))
                    })?;
                    if h.members.iter().all(|&m| unit(m)) {
                        // It rides with its own unit: over that unit's travel (the furthest of
                        // them when no member of it moves, which cannot happen).
                        let travel = h
                            .members
                            .iter()
                            .filter_map(|&m| travel_of(m))
                            .fold(f64::NEG_INFINITY, f64::max);
                        let travel = if travel.is_finite() { travel } else { furthest };
                        riding.push((solid.handle, h.name.clone(), travel));
                    } else if overlap(backend, fixed, solid.handle)? {
                        return Ok(Some(format!(
                            "the carried coil's envelope meets hardware `{}`",
                            h.name
                        )));
                    }
                }
                // Relative to every member of the unit, over its own travel and the stroke.
                for (m, travel) in moves.iter().map(|&(m, t)| (m, t.max(stroke))) {
                    let Some(member) = self.members.get(m) else {
                        continue;
                    };
                    let rel = tube(length + travel, travel)
                        .build(backend, &shift(p.frame, scale(up, -travel)))?;
                    if overlap(backend, rel, member.handle)? {
                        return Ok(Some(format!(
                            "the carried coil's envelope meets member #{m} as it moves"
                        )));
                    }
                }
                for (handle, name, travel) in riding {
                    let travel = travel.max(stroke);
                    let rel = tube(length + travel, travel)
                        .build(backend, &shift(p.frame, scale(up, -travel)))?;
                    if overlap(backend, rel, handle)? {
                        return Ok(Some(format!(
                            "the carried coil's envelope meets hardware `{name}` as it moves"
                        )));
                    }
                }
                Ok(None)
            })()
            .map_err(|e| fail(e.message))?;
            if let Some(why) = hit {
                return Err(fail(why));
            }
            steps.push(s.step(
                MountAction::CompressPrintedCoil,
                plan.closer,
                scale(up, -1.0),
                stroke,
                c.coil.force(length),
            ));
        }
        Ok(steps)
    }
}
