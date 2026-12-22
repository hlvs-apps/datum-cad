//! `rail_along` — a KEYED CARRIAGE THAT TRAVELS ALONG A PATH — and `rack_drive` — a pinion
//! on that carriage that the travel ROLLS on a `rack_along` rack (LANGUAGE.md §9.5).
//!
//! A `rail_along(track, carriage, path, lo, hi [, at])` is a mechanism joint
//! ([`crate::ir::MechKind::PathRail`]) with ONE coordinate, the travel along the path. Its
//! two mate frames:
//!
//! - the TRACK side is synthesized by the evaluator: the PATH FRAME at the home arc length
//!   `s_h` ([`crate::path_frame::Rail::frame`]), in the coordinates of the track solid the
//!   path is drawn in;
//! - the CARRIAGE side is the carriage's located interface; at the modeled pose it lies on
//!   the path frame at `s_h` (that is how `s_h` is found).
//!
//! The joint coordinate `u` is the travel from the modeled pose (`0` = the modeled pose,
//! like every mechanism coordinate), so the carriage's frame is the path frame at
//! `s = s_h + u` and the joint's motion is `K(u) = F(s_h)⁻¹ · F(s_h + u)`. The user-facing
//! range, pose and every report are ABSOLUTE arc lengths `s` ([`PathRailSpec::shown`]).
//! Past an open path's end the frame runs straight on along the end tangent (the carriage
//! leaving its guide: the retention proof and the threading sweep go there).
//!
//! A `rack_drive(rack, pinion)` couples a free `pivot` (the pinion's) to a `rail_along`
//! ([`RackDrive`]): as the carriage travels, the pinion turns by its pitch point's ROLLING
//! ADVANCE over the pitch radius `m · z / 2`, in the sense that rolls it on the rack. The
//! rolling advance `λ(s) = ∫ (dQ/ds · t) ds` is the frame-fixed pitch point `Q`'s velocity
//! projected on the frame-fixed tangential direction `t` at the contact (the frame's `+Z`):
//! no slip at the contact with the rack standing still. It is NOT the true length of `Q`'s
//! line — on a climbing turn with a fixed `up` the frame twists, and `Q` picks up sideways
//! and axial motion that does not roll the pinion (on a real ramp the line is 0.6 %, locally
//! 8 %, longer: more than half a tooth over its length). `rack_along` spaces its teeth by
//! the same `λ` ([`crate::path_frame::Rail::rolling_stations`]), so the two agree. The solver treats the
//! pivot's coordinate as a dependent one ([`crate::mechanism`]); the sense is read from the
//! assembled pose ([`drive_geometry`]), which also proves the pinion sits on the rack's
//! pitch line and meshes it in phase (`E0526`, `E0527`); the carriage's whole range must keep
//! it on the rack's teeth ([`RackDrive::off_teeth`], `E0526`) — the phase alone extrapolates
//! the tooth pattern past the rack's ends.
//!
//! Kernel-free, deterministic (fixed iteration counts, `Vec`s), total (every loop bounded).

use std::sync::Arc;

use crate::assembly::Transform;
use crate::ir::{PathId, ShapeId};
use crate::path_frame::{LocusTable, PathFrame, Rail};
use crate::span::Span;

/// How far (mm) the carriage's located frame may lie off the path frame at its home `s`.
pub const ON_PATH_MM: f64 = 1e-3;
/// How far (rad) its axes may be turned from the path frame's there.
pub const ON_PATH_RAD: f64 = 1e-4;
/// How far (mm, rad) a carriage's frame may lie off its path where its coordinate is read back
/// from a solved pose ([`PathRailSpec::coordinate_on`]).
const READ_BACK_MM: f64 = 1e-2;
const READ_BACK_RAD: f64 = 1e-3;

/// A path's frames, shared (the evaluator builds them once per path). `Debug` prints the
/// length only and two are equal when their paths are: the spine is the path's own data.
#[derive(Clone)]
pub struct RailFrames(pub Arc<Rail>);

impl std::fmt::Debug for RailFrames {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            f,
            "RailFrames {{ length: {:?}, closed: {:?} }}",
            self.0.length(),
            self.0.is_closed()
        )
    }
}

impl PartialEq for RailFrames {
    fn eq(&self, other: &Self) -> bool {
        Arc::ptr_eq(&self.0, &other.0)
            || (self.0.length() == other.0.length() && self.0.is_closed() == other.0.is_closed())
    }
}

/// A [`PathFrame`] as a rigid [`Transform`] (columns `x`, `y`, `z`; the origin).
pub fn frame_transform(f: &PathFrame) -> Transform {
    Transform {
        rot: f.matrix(),
        trans: f.origin,
    }
}

/// One `rail_along(track, carriage, path, lo, hi [, at])`.
#[derive(Clone, Debug, PartialEq)]
pub struct PathRailSpec {
    /// The path the carriage travels along (in the track solid's coordinates).
    pub path: PathId,
    /// The track solid the path is drawn in.
    pub track: ShapeId,
    /// The carriage's located interface (index into [`crate::ir::Design::interfaces`]).
    pub carriage: usize,
    /// The modeled pose's arc length `s_h` (mm, absolute; a closed path's chosen lap).
    pub home: f64,
    /// The path frame at `s_h` (the track side's mate frame).
    pub home_frame: Transform,
    /// The path's frames.
    pub frames: RailFrames,
    /// The `rail_along` call.
    pub span: Span,
}

impl PathRailSpec {
    /// The path's arc length (mm).
    pub fn length(&self) -> f64 {
        self.frames.0.length()
    }

    /// Whether the path is a closed loop (no ends).
    pub fn closed(&self) -> bool {
        self.frames.0.is_closed()
    }

    /// The absolute arc length `s` of joint coordinate `u`.
    pub fn shown(&self, u: f64) -> f64 {
        self.home + u
    }

    /// The path frame at arc length `s` in the track's coordinates; past an open path's end
    /// the end frame carried straight on along its tangent. `None` where the frame is
    /// undefined (the evaluator samples the range for that, `E0521`).
    pub fn frame(&self, s: f64) -> Option<Transform> {
        let rail = &self.frames.0;
        if !s.is_finite() {
            return None;
        }
        if rail.is_closed() {
            return rail.frame(s).ok().map(|f| frame_transform(&f));
        }
        let len = rail.length();
        let (at, over) = if s > len {
            (len, s - len)
        } else if s < 0.0 {
            (0.0, s)
        } else {
            (s, 0.0)
        };
        let f = rail.frame(at).ok()?;
        let mut t = frame_transform(&f);
        if over != 0.0 {
            for k in 0..3 {
                t.trans[k] += f.z[k] * over;
            }
        }
        Some(t)
    }

    /// The joint's motion at coordinate `u`: the carriage frame seen from the track side's
    /// mate frame, `F(s_h)⁻¹ · F(s_h + u)`. A frame that cannot be evaluated gives a
    /// non-finite transform (the solver reads that pose as unsolved, never as placed).
    pub fn motion(&self, u: f64) -> Transform {
        match self.frame(self.home + u) {
            Some(f) => self.home_frame.inverse().compose(&f),
            None => Transform {
                rot: [[f64::NAN; 3]; 3],
                trans: [f64::NAN; 3],
            },
        }
    }

    /// The coordinate `u` whose frame's origin is nearest the origin of `e` — a carriage
    /// frame seen from the track side's mate frame (`W_a⁻¹ · W_b`) — starting from `guess`:
    /// the projection onto the path (with its straight runs past an open path's ends), by
    /// the fixed-point step `s ← s + (p − o(s)) · t(s)` (`|do/ds| = 1`), at most 200 steps.
    pub fn coordinate(&self, e: &Transform, guess: f64) -> f64 {
        let p = self.home_frame.apply(e.trans);
        let mut s = self.home + if guess.is_finite() { guess } else { 0.0 };
        for _ in 0..200 {
            let Some(f) = self.frame(s) else {
                break;
            };
            let z = f.z_axis();
            let d: f64 = (0..3).map(|k| (p[k] - f.trans[k]) * z[k]).sum();
            if !d.is_finite() {
                break;
            }
            s += d;
            if d.abs() <= 1e-12 * (1.0 + s.abs()) {
                break;
            }
        }
        s - self.home
    }

    /// The coordinate `u` near one of the `guesses` (the first that leads to one) at which the
    /// carriage's frame IS `e`, its frame seen from the track side's mate frame
    /// ([`PathRailSpec::coordinate`]); `None` where it lies on the path at none of them.
    pub(crate) fn coordinate_on(
        &self,
        e: &Transform,
        guesses: impl IntoIterator<Item = f64>,
    ) -> Option<f64> {
        guesses.into_iter().find_map(|guess| {
            let u = self.coordinate(e, guess);
            let off = self.motion(u).inverse().compose(e);
            (off.distance_from_origin() <= READ_BACK_MM && off.axis_angle()?.1 <= READ_BACK_RAD)
                .then_some(u)
        })
    }
}

/// Coordinates spread over the range of `rail_along` joint `j` (and its modeled pose): where to
/// look for a carriage whose coordinate nothing tells ([`PathRailSpec::coordinate_on`]).
pub(crate) fn range_grid(design: &crate::ir::Design, j: usize) -> impl Iterator<Item = f64> {
    const PIECES: u32 = 32;
    let range = design.mech_joints.get(j).and_then(|m| m.range);
    std::iter::once(0.0).chain(range.into_iter().flat_map(|(lo, hi)| {
        (0..=PIECES).map(move |i| lo + (hi - lo) * f64::from(i) / f64::from(PIECES))
    }))
}

/// One `rack_drive(rack, pinion)`: the pinion's pivot coordinate is DRIVEN by the travel of a
/// `rail_along` along the rack's path.
#[derive(Clone, Debug, PartialEq)]
pub struct RackDrive {
    /// The `rail_along`'s mechanism joint (index into [`crate::ir::Design::mech_joints`]).
    pub rail_joint: usize,
    /// The pinion's pivot (mechanism joint index) and its connector.
    pub pivot_joint: usize,
    pub pivot_connector: usize,
    /// Whether the gear's part is the pivot's SECOND operand (the hub): its turn relative to
    /// the other side is then `+θ`, else `−θ`.
    pub pinion_is_hub: bool,
    /// The rack as `rack_along` built it, and the gear as `spur_gear` built it (each before
    /// the moves / turns that place it in its part).
    pub rack: ShapeId,
    pub gear: ShapeId,
    /// The rack's tooth form (`rack_along`'s arguments; `dir` normalized).
    pub module: f64,
    pub pressure_angle: f64,
    pub rack_width: f64,
    pub pitch_point: (f64, f64),
    /// The pitch point's offset along the frame's tangent (`rack_along`'s `(x, y, z)`).
    pub pitch_z: f64,
    pub dir: (f64, f64),
    /// The first tooth's centre (the path's arc length).
    pub rack_s0: f64,
    /// The LAST tooth's centre (the path's arc length, on `rack_s0`'s lap: `≥ rack_s0`). The
    /// rack is toothed from half a pitch before its first tooth to half a pitch past its last
    /// (the middles of the gaps beyond them, where its band ends): [`RackDrive::off_teeth`].
    pub rack_s1: f64,
    /// The rack's own backlash allowance (`rack_along`'s `backlash`, mm along the pitch line).
    pub rack_backlash: f64,
    /// The gear's teeth and face width.
    pub teeth: u32,
    pub gear_width: f64,
    /// The pitch point's rolling-advance table over one whole path (lap), for the turn.
    pub locus: LocusCache,
    /// The `rack_drive` call.
    pub span: Span,
}

/// The pitch point's rolling-advance table over the whole path ([`LocusTable`],
/// [`crate::path_frame::Rail::rolling`]); `Debug` prints its total only, two are equal when
/// their totals are.
#[derive(Clone)]
pub struct LocusCache(pub Arc<LocusTable>);

impl std::fmt::Debug for LocusCache {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "LocusCache {{ length: {:?} }}", self.0.length())
    }
}

impl PartialEq for LocusCache {
    fn eq(&self, other: &Self) -> bool {
        Arc::ptr_eq(&self.0, &other.0) || self.0.length() == other.0.length()
    }
}

impl RackDrive {
    /// The pinion's pitch radius `m · z / 2` (mm).
    pub fn pitch_radius(&self) -> f64 {
        self.module * f64::from(self.teeth) / 2.0
    }

    /// The circular pitch `π · m` (mm).
    pub fn pitch(&self) -> f64 {
        std::f64::consts::PI * self.module
    }

    /// The pitch point's ROLLING ADVANCE `λ` from the path's start to arc length `s` (mm): past
    /// an open path's ends the frame runs straight on (one mm per mm); a loop adds a whole
    /// lap's advance per lap.
    pub fn rolled(&self, rail: &PathRailSpec, s: f64) -> Option<f64> {
        let r = &rail.frames.0;
        let len = r.length();
        let table = &self.locus.0;
        if !s.is_finite() {
            return None;
        }
        if r.is_closed() {
            let laps = (s / len).floor();
            let w = s - laps * len;
            return Some(laps * table.length() + table.length_at(r, w).ok()?);
        }
        if s > len {
            Some(table.length() + (s - len))
        } else if s < 0.0 {
            Some(s)
        } else {
            table.length_at(r, s).ok()
        }
    }

    /// Whether the pinion's contact runs off the rack's teeth while the carriage travels its
    /// whole range `[lo, hi]` (absolute arc lengths): the contact is the rack's pitch point at
    /// the carriage's `s` (`E0526` puts the pinion's centre there), and it must stay within
    /// half a tooth pitch `π·m/2` of the rack's first and last tooth — the middles of the gaps
    /// beyond them, where the rack's band ends — measured, like the teeth's spacing, by the
    /// rolling advance `λ`. On a loop a rack whose teeth go all the way round (the last tooth a
    /// pitch or less short of the first, a lap on) holds any range; else the contact is read
    /// modulo a lap, from half a pitch before the first tooth. `None` = it stays on.
    /// Deterministic and bounded (a fixed-count bisection for where it leaves).
    pub fn off_teeth(&self, rail: &PathRailSpec, lo: f64, hi: f64) -> Option<OffTeeth> {
        let at = |s: f64| self.rolled(rail, s).ok_or(OffTeeth::Unreadable { s });
        let read = || -> Result<Option<OffTeeth>, OffTeeth> {
            let half = self.pitch() / 2.0;
            let tol = 1e-6;
            let l0 = at(self.rack_s0)?;
            // The rolling advance from the first tooth to the last.
            let span = at(self.rack_s1)? - l0;
            let (mut a, mut b) = (at(lo)? - l0, at(hi)? - l0);
            let mut shift = 0.0;
            if rail.closed() {
                let lap = self.locus.0.length();
                if span + 2.0 * half >= lap - tol {
                    return Ok(None);
                }
                // The lap of the range's start, read from half a pitch before the first tooth.
                shift = ((a + half + tol) / lap).floor() * lap;
                a -= shift;
                b -= shift;
            }
            if a < -half - tol {
                // Before the first tooth at the range's start (an open path only: on a loop the
                // shift puts the start at or past it).
                let edge = self.s_at(rail, l0 - half, lo, hi);
                return Ok(Some(OffTeeth::Off {
                    past_last: false,
                    end: lo,
                    by: -a,
                    edge,
                }));
            }
            if b > span + half + tol {
                let edge = self.s_at(rail, l0 + shift + span + half, lo, hi);
                return Ok(Some(OffTeeth::Off {
                    past_last: true,
                    end: hi,
                    by: b - span,
                    edge,
                }));
            }
            Ok(None)
        };
        match read() {
            Ok(v) => v,
            Err(e) => Some(e),
        }
    }

    /// The arc length in `[lo, hi]` where the rolling advance [`RackDrive::rolled`] reaches
    /// `target` (an end of the range when it lies outside): bisection, 64 steps.
    fn s_at(&self, rail: &PathRailSpec, target: f64, lo: f64, hi: f64) -> f64 {
        let (mut a, mut b) = (lo, hi);
        for _ in 0..64 {
            let m = 0.5 * (a + b);
            match self.rolled(rail, m) {
                Some(l) if l < target => a = m,
                Some(_) => b = m,
                None => break,
            }
        }
        0.5 * (a + b)
    }

    /// The pinion's turn (rad, about its pivot's axis, as the pivot's coordinate) at the
    /// rail's coordinate `u`, with the rolling sense `sign` ([`drive_geometry`]): `sign ·
    /// (L(s_h + u) − L(s_h)) / r`.
    pub fn turn(&self, rail: &PathRailSpec, u: f64, sign: f64) -> f64 {
        match (
            self.rolled(rail, rail.home + u),
            self.rolled(rail, rail.home),
        ) {
            (Some(a), Some(b)) => sign * (a - b) / self.pitch_radius(),
            _ => f64::NAN,
        }
    }
}

/// How a carriage's range takes a `rack_drive`n pinion off its rack's teeth
/// ([`RackDrive::off_teeth`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum OffTeeth {
    /// The rack's pitch line cannot be evaluated at arc length `s`.
    Unreadable { s: f64 },
    /// The contact passes half a tooth pitch beyond the rack's last tooth (`past_last`) or
    /// before its first: at the carriage's arc length `edge` (inside the range; the range's
    /// start when it starts off the teeth), toward the range's end `end` (`hi` past the last,
    /// `lo` before the first), where it lies `by` mm of rolling advance from that tooth's centre.
    Off {
        past_last: bool,
        end: f64,
        by: f64,
        edge: f64,
    },
}

/// What [`drive_geometry`] reads from a pose: the rolling sense and how the pinion sits on
/// the rack.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DriveGeometry {
    /// `±1`: the pivot coordinate that rolls the pinion on the rack as `s` grows.
    pub sign: f64,
    /// The pinion centre's distance from the pitch line past the pitch radius (mm,
    /// positive = away from the rack: backlash).
    pub offset: f64,
    /// Its offset along the path from the rack's pitch point (mm).
    pub along: f64,
    /// The angle (rad) between the gear's axis and the rack's face-width direction.
    pub axis_tilt: f64,
    /// The angle (rad) between the gear's axis and its pivot's, and the gear centre's
    /// distance from the pivot's axis (mm).
    pub pivot_tilt: f64,
    pub pivot_off: f64,
    /// The overlap (mm) of the gear's face with the rack's along the face width.
    pub face_overlap: f64,
    /// The phase error (mm along the pitch line): `0` = a rack tooth centred in a pinion
    /// gap, `±π·m/2` = a tooth on a tooth.
    pub phase: f64,
    /// The backlash the centre offset and the rack's own allowance leave (mm along the pitch
    /// line, both flanks).
    pub backlash: f64,
    /// The arc length `s` this was read at.
    pub s: f64,
}

/// The world frames [`drive_geometry`] reads: the rack's path frame at the carriage's arc
/// length `s` (the rack's member placement · its path coordinates), the gear's own frame
/// (its `+Z` the axis, tooth 0 on `+X`) and the pivot's axle frame (its `+Z` the axis).
#[derive(Clone, Copy, Debug)]
pub struct DrivePose {
    pub rack_frame: Transform,
    pub gear_frame: Transform,
    pub pivot_frame: Transform,
    pub s: f64,
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn norm(a: [f64; 3]) -> f64 {
    dot(a, a).sqrt()
}

/// The angle (rad) between two LINES (direction either way).
fn line_angle(a: [f64; 3], b: [f64; 3]) -> f64 {
    let c = (dot(a, b) / (norm(a) * norm(b)).max(1e-300))
        .abs()
        .clamp(0.0, 1.0);
    let s = norm(cross(a, b)) / (norm(a) * norm(b)).max(1e-300);
    s.atan2(c)
}

/// `x` wrapped into `(−p/2, p/2]`.
fn wrap(x: f64, p: f64) -> f64 {
    x - p * (x / p).round()
}

/// How the pinion of `drive` sits on its rack in one pose (see [`DriveGeometry`]); `None`
/// when a frame or the locus cannot be evaluated.
pub fn drive_geometry(
    drive: &RackDrive,
    rail: &PathRailSpec,
    pose: &DrivePose,
) -> Option<DriveGeometry> {
    let f = &pose.rack_frame;
    let (px, py) = drive.pitch_point;
    let (dx, dy) = drive.dir;
    let p = f.apply([px, py, drive.pitch_z]);
    let d = f.apply_dir([dx, dy, 0.0]);
    let w = f.apply_dir([-dy, dx, 0.0]);
    let z = f.z_axis();
    let g = &pose.gear_frame;
    let c = g.trans;
    let a = g.z_axis();
    let r = drive.pitch_radius();
    let cp = [c[0] - p[0], c[1] - p[1], c[2] - p[2]];
    let offset = dot(cp, d) - r;
    let along = dot(cp, z);
    let axis_tilt = line_angle(a, w);
    // The pivot's axis: the line through its frame's origin along its +Z.
    let pa = pose.pivot_frame.z_axis();
    let pivot_tilt = line_angle(a, pa);
    let po = pose.pivot_frame.trans;
    let co = [c[0] - po[0], c[1] - po[1], c[2] - po[2]];
    let ax = dot(co, pa) / norm(pa).max(1e-300);
    let pivot_off = (dot(co, co) - ax * ax).max(0.0).sqrt();
    // The faces along the width direction: the rack's ±width/2 about the pitch point, the
    // gear's z ∈ [0, width] along its axis.
    let wc = dot(cp, w);
    let aw = dot(a, w).signum();
    let (g0, g1) = {
        let e = wc + aw * drive.gear_width;
        (wc.min(e), wc.max(e))
    };
    let half = drive.rack_width / 2.0;
    let face_overlap = g1.min(half) - g0.max(-half);
    // The rolling sense: the pivot coordinate θ turns the pinion by `±θ` about the pivot's
    // +Z (`pinion_is_hub`), and the pinion's contact point (centre − r·d) must move with
    // the rack: r·φ'·((A × d) · z) = dL/ds.
    let s_a = dot(cross(pa, d), z).signum();
    let sign = if drive.pinion_is_hub { s_a } else { -s_a };
    // The phase: the pitch point's place past the nearest rack tooth centre (along +s), and
    // the nearest pinion tooth centre's place past the contact point (along +s, on the pitch
    // circle). In mesh a pinion GAP faces a rack TOOTH: e_p + e_r ≡ π·m/2 (mod π·m).
    let pitch = drive.pitch();
    let l = drive.rolled(rail, pose.s)?;
    let l0 = drive.rolled(rail, drive.rack_s0)?;
    let e_r = wrap(l - l0, pitch);
    let inv = g.inverse();
    let toward = inv.apply_dir([-d[0], -d[1], -d[2]]);
    let alpha = toward[1].atan2(toward[0]);
    let tooth = std::f64::consts::TAU / f64::from(drive.teeth.max(1));
    // The nearest tooth's angle past the contact direction, about the gear's +Z.
    let beta = -wrap(alpha, tooth);
    // A turn about the gear's +Z moves the contact point along +s by this sense.
    let sense = dot(cross(a, [-d[0], -d[1], -d[2]]), z).signum();
    let e_p = r * beta * sense;
    let phase = wrap(e_p + e_r - pitch / 2.0, pitch);
    let backlash = 2.0 * offset.max(0.0) * drive.pressure_angle.tan() + drive.rack_backlash;
    Some(DriveGeometry {
        sign,
        offset,
        along,
        axis_tilt,
        pivot_tilt,
        pivot_off,
        face_overlap,
        phase,
        backlash,
        s: pose.s,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn straight_rail(len: f64) -> PathRailSpec {
        let spec = crate::geom::PointPathSpec {
            points: (0..=10)
                .map(|i| (0.0, 0.0, len * i as f64 / 10.0))
                .collect(),
            closed: false,
            up: crate::geom::PathUp::Fixed((0.0, 1.0, 0.0)),
        };
        let rail = Arc::new(Rail::points(&spec).expect("rail"));
        let home = 20.0;
        let home_frame = frame_transform(&rail.frame(home).expect("frame"));
        PathRailSpec {
            path: PathId(0),
            track: ShapeId(0),
            carriage: 0,
            home,
            home_frame,
            frames: RailFrames(rail),
            span: Span::new(0, 0),
        }
    }

    #[test]
    fn motion_is_identity_at_home_and_travels_along_the_path() {
        let r = straight_rail(100.0);
        let m0 = r.motion(0.0);
        assert!(m0.trans.iter().all(|v| v.abs() < 1e-9));
        let m = r.motion(7.5);
        assert!((m.trans[2] - 7.5).abs() < 1e-6, "{:?}", m.trans);
        // Past the end it runs straight on.
        let m = r.motion(90.0);
        assert!((m.trans[2] - 90.0).abs() < 1e-6, "{:?}", m.trans);
    }

    /// A ramp-like climbing turn with a FIXED `up` (the frame twists): a quarter turn of
    /// radius 100 mm climbing 150 mm.
    fn climbing_turn() -> Rail {
        let n = 40;
        let spec = crate::geom::PointPathSpec {
            points: (0..=n)
                .map(|i| {
                    let f = std::f64::consts::FRAC_PI_2 * i as f64 / n as f64;
                    (
                        100.0 * f.sin(),
                        100.0 * (1.0 - f.cos()),
                        150.0 * i as f64 / n as f64,
                    )
                })
                .collect(),
            closed: false,
            up: crate::geom::PathUp::Fixed((0.0, 0.0, 1.0)),
        };
        Rail::points(&spec).expect("rail")
    }

    /// The world velocity (per mm of `s`), projected on the frame's tangent, of the pinion's
    /// material point at the contact: a pinion carried in the frame (centre `C`, axis `a`, both
    /// frame-fixed, contact `Q` on its pitch circle) turned by `turn(s)` about `a`. Zero = it
    /// rolls on a static rack laid along `Q`'s line without slipping.
    fn slip(rail: &Rail, turn: &dyn Fn(f64) -> f64, s: f64) -> f64 {
        let (q, c, a) = ([11.75, 14.0, 0.0], [5.75, 14.0, 0.0], [0.0, -1.0, 0.0]);
        let x = |s2: f64| {
            let th = turn(s2) - turn(s);
            let v = [q[0] - c[0], q[1] - c[1], q[2] - c[2]];
            // Rodrigues about the unit `a`.
            let (sn, cs) = th.sin_cos();
            let axv = [
                a[1] * v[2] - a[2] * v[1],
                a[2] * v[0] - a[0] * v[2],
                a[0] * v[1] - a[1] * v[0],
            ];
            let adv = a[0] * v[0] + a[1] * v[1] + a[2] * v[2];
            let r: [f64; 3] =
                std::array::from_fn(|k| v[k] * cs + axv[k] * sn + a[k] * adv * (1.0 - cs));
            let f = rail.frame(s2).unwrap();
            f.point([c[0] + r[0], c[1] + r[1], c[2] + r[2]])
        };
        let h = 1e-4;
        let (p0, p1) = (x(s - h), x(s + h));
        let z = rail.frame(s).unwrap().z;
        (0..3).map(|k| (p1[k] - p0[k]) / (2.0 * h) * z[k]).sum()
    }

    #[test]
    fn the_rolling_advance_rolls_a_carried_pinion_without_slip_the_locus_length_does_not() {
        let rail = climbing_turn();
        let len = rail.length();
        let q = [11.75, 14.0, 0.0];
        let roll = rail.rolling(q, 0.0, len).unwrap();
        let locus = rail.locus(q, 0.0, len).unwrap();
        let r = 6.0;
        // `a × d` has a −1 tangential part here: the pinion turns the negative way.
        let by_roll = |s: f64| -(roll.length_at(&rail, s).unwrap()) / r;
        let by_length = |s: f64| -(locus.length_at(&rail, s).unwrap()) / r;
        let mut worst_roll = 0.0_f64;
        let mut worst_length = 0.0_f64;
        for i in 1..40 {
            let s = len * i as f64 / 40.0;
            worst_roll = worst_roll.max(slip(&rail, &by_roll, s).abs());
            worst_length = worst_length.max(slip(&rail, &by_length, s).abs());
        }
        assert!(worst_roll < 1e-6, "the rolling law slips {worst_roll}");
        assert!(
            worst_length > 1e-3,
            "the length law should slip, {worst_length}"
        );
        // Over the ramp the true length runs ahead of what the pinion rolls: teeth spaced by
        // it drift out of phase.
        let drift = locus.length() - roll.length();
        assert!(drift > 0.5, "drift {drift} mm over {len} mm");
        let st = rail
            .rolling_stations(q, std::f64::consts::PI, 0.0, len)
            .unwrap();
        let sl = rail.stations(q, std::f64::consts::PI, 0.0, len).unwrap();
        let n = st.len().min(sl.len()) - 1;
        assert!(st[n] - sl[n] > 0.3, "{} vs {}", st[n], sl[n]);
    }

    #[test]
    fn coordinate_inverts_motion() {
        let r = straight_rail(100.0);
        for u in [-15.0, -3.0, 0.0, 12.5, 79.0, 95.0] {
            let got = r.coordinate(&r.motion(u), 0.0);
            assert!((got - u).abs() < 1e-6, "{u} -> {got}");
        }
    }

    /// A module-1 drive on `rail` whose rack's pitch point is the frame's origin (its rolling
    /// advance is the arc length itself), teeth from `s0` to `s1`.
    fn drive_on(rail: &PathRailSpec, s0: f64, s1: f64) -> RackDrive {
        let r = &rail.frames.0;
        RackDrive {
            rail_joint: 0,
            pivot_joint: 1,
            pivot_connector: 0,
            pinion_is_hub: true,
            rack: ShapeId(0),
            gear: ShapeId(1),
            module: 1.0,
            pressure_angle: 20f64.to_radians(),
            rack_width: 4.0,
            pitch_point: (0.0, 0.0),
            pitch_z: 0.0,
            dir: (-1.0, 0.0),
            rack_s0: s0,
            rack_s1: s1,
            rack_backlash: 0.0,
            teeth: 10,
            gear_width: 4.0,
            locus: LocusCache(Arc::new(r.rolling([0.0; 3], 0.0, r.length()).unwrap())),
            span: Span::new(0, 0),
        }
    }

    fn off(past_last: bool, edge: f64, got: Option<OffTeeth>) {
        match got {
            Some(OffTeeth::Off {
                past_last: p,
                edge: e,
                ..
            }) if p == past_last && (e - edge).abs() < 1e-6 => {}
            other => panic!(
                "expected off the teeth (past the last: {past_last}) at {edge}, got {other:?}"
            ),
        }
    }

    #[test]
    fn the_carriage_range_must_keep_the_pinion_on_the_racks_teeth() {
        let pi = std::f64::consts::PI;
        let rail = straight_rail(100.0);
        // Eleven teeth, 10 .. 10 + 10π: the contact may run half a pitch (π/2) past either.
        let (s0, s1) = (10.0, 10.0 + 10.0 * pi);
        let d = drive_on(&rail, s0, s1);
        assert_eq!(d.off_teeth(&rail, s0 - 1.5, s1 + 1.5), None);
        off(false, s0 - pi / 2.0, d.off_teeth(&rail, s0 - 1.6, 30.0));
        off(true, s1 + pi / 2.0, d.off_teeth(&rail, 20.0, s1 + 1.6));
        // A range wholly past the rack leaves it at its start.
        off(true, 60.0, d.off_teeth(&rail, 60.0, 90.0));
    }

    #[test]
    fn on_a_loop_the_teeth_are_read_per_lap_and_a_rack_all_round_holds_any_range() {
        let pi = std::f64::consts::PI;
        let n = 64;
        let spec = crate::geom::PointPathSpec {
            points: (0..n)
                .map(|i| {
                    let a = std::f64::consts::TAU * i as f64 / n as f64;
                    (100.0 * a.cos(), 100.0 * a.sin(), 0.0)
                })
                .collect(),
            closed: true,
            up: crate::geom::PathUp::Fixed((0.0, 0.0, 1.0)),
        };
        let r = Arc::new(Rail::points(&spec).expect("rail"));
        let len = r.length();
        let rail = PathRailSpec {
            path: PathId(0),
            track: ShapeId(0),
            carriage: 0,
            home: 0.0,
            home_frame: frame_transform(&r.frame(0.0).expect("frame")),
            frames: RailFrames(r),
            span: Span::new(0, 0),
        };
        // Teeth all the way round (the last one a pitch short of the first, a lap on): any
        // range, even laps of it.
        let all = drive_on(&rail, 0.0, len - pi);
        assert_eq!(all.off_teeth(&rail, -50.0, 2.5 * len), None);
        // Teeth over 0 .. 100 only.
        let d = drive_on(&rail, 0.0, 100.0);
        // Across the seam, from just before the first tooth a lap on: on the teeth.
        assert_eq!(d.off_teeth(&rail, len - 1.0, len + 50.0), None);
        // Starting in the untoothed stretch: off from the start.
        off(true, len - 3.0, d.off_teeth(&rail, len - 3.0, len + 50.0));
        // Past the last tooth, and on round the loop through the stretch without teeth.
        off(true, 100.0 + pi / 2.0, d.off_teeth(&rail, 20.0, 120.0));
        off(true, 100.0 + pi / 2.0, d.off_teeth(&rail, 20.0, len + 10.0));
    }
}
