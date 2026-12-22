//! # `segment_path` — the exact spine of a `segment_path(start, heading, segments)`
//!
//! An open path of lines, level turns and vertical bends joined tangentially, always upright
//! (`up` = `+Z`). Each segment becomes one to three PIECES, in arc length:
//!
//! - a line is a straight edge, a plain turn or bend one circular arc: exact, nothing sampled;
//! - a transition of length `t` is a clothoid (the curvature grows linearly over `t`), one at
//!   either end of its arc. No kernel has that curve, so it is a cubic spline through points of
//!   the true clothoid, at their arc lengths, held to the exact tangents at both ends.
//!
//! The pieces meet with one point and one direction; the curvature may jump there. A turn runs
//! on level ground and a bend in a vertical plane, so the upright frame (local `+X` left of
//! travel, `+Y` up, `+Z` the tangent) is carried along a line without turning and round an arc
//! as a rigid body about the arc's own axis: the sweep of a section is a prism along a line and
//! a solid of revolution round an arc ([`SegmentPath::sweep_spec`]), true planes, cylinders,
//! cones and tori.
//!
//! The spine PARAMETER is the arc length: on a transition that of the true clothoid, which its
//! spline keeps to within about 4e-7 of the radius.

use crate::geom::{SegmentSweepSpec, SweepPiece, MAX_POINT_PATH_POINTS, POINT_PATH_MIN_SPACING};
use crate::ir::{PathSegment, SegmentShape};
use crate::path_frame::{PathFrame, V3};
use crate::route::ClampedSpline;
use crate::units::Quantity;

/// The most pieces one path may have (each is a stretch of its own in the kernel).
pub const MAX_SEGMENT_PIECES: usize = 2_500;

/// A run of constant curvature shorter than this (mm) beside its transitions is rounding of
/// `radius · angle − transition`, not a piece.
const NO_ARC: f64 = 1e-9;

/// A stretch's first or last piece shorter than this (mm) that turns less than this (rad) is
/// left out of its sweep: the stretch ends at the joint beside it, far inside the tolerance of
/// any shape. Both: a bend of a tiny radius carries a section beside the path a long way in no
/// length at all.
const SLIVER: f64 = 1e-5;
const SLIVER_TURN: f64 = 1e-8;

/// A stretch of a transition shorter than this (mm) is swept as the arc between its ends, on
/// which the kernel's guided pipe fails ...
const SHORT_SPLINE: f64 = 1e-3;
/// ... where the two are the same: they part by about a sixth of its length times its turn (rad),
/// which has to stay inside the kernel's sewing tolerance (1e-6 mm).
const SHORT_SPLINE_BOW: f64 = 1e-6;

/// One piece of the spine.
#[derive(Clone, Debug)]
struct Piece {
    /// Where it starts (arc length) and how long it is.
    s0: f64,
    len: f64,
    start: V3,
    /// The direction at its start: the heading in the XY plane and the grade (rad).
    heading: f64,
    grade: f64,
    curve: PieceCurve,
}

#[derive(Clone, Debug)]
enum PieceCurve {
    Line,
    /// An arc on level ground; the radius is signed (positive: to the left).
    Turn(f64),
    /// An arc in the vertical plane of the heading (positive: upward).
    Bend(f64),
    /// A transition.
    Clothoid(Box<Transition>),
}

#[derive(Clone, Debug)]
struct Transition {
    points: Vec<V3>,
    params: Vec<f64>,
    /// The unit tangents at both ends.
    ends: [V3; 2],
    /// The radius at its tight end.
    radius: f64,
    spline: ClampedSpline,
}

/// The upright frame's axes at a heading and a grade.
fn upright(heading: f64, grade: f64) -> [V3; 3] {
    let ((sh, ch), (sg, cg)) = (heading.sin_cos(), grade.sin_cos());
    [
        [-sh, ch, 0.0],
        [-sg * ch, -sg * sh, cg],
        [cg * ch, cg * sh, sg],
    ]
}

fn along(p: V3, d: V3, k: f64) -> V3 {
    [p[0] + d[0] * k, p[1] + d[1] * k, p[2] + d[2] * k]
}

impl Piece {
    /// The frame `t` past the piece's start.
    fn frame(&self, t: f64) -> PathFrame {
        let (heading, grade) = match &self.curve {
            PieceCurve::Line => (self.heading, self.grade),
            PieceCurve::Turn(r) => (self.heading + t / r, self.grade),
            PieceCurve::Bend(r) => (self.heading, self.grade + t / r),
            PieceCurve::Clothoid(c) => {
                let [origin, d, _] = c.spline.at(t);
                // (A transition never comes near `up`: its direction has a heading.)
                let [x, y, z] = upright(d[1].atan2(d[0]), d[2].atan2(d[0].hypot(d[1])));
                return PathFrame { origin, x, y, z };
            }
        };
        let [x, y, z] = upright(heading, grade);
        let origin = match self.curve {
            PieceCurve::Turn(r) => along(self.centre(r), x, -r),
            PieceCurve::Bend(r) => along(self.centre(r), y, -r),
            _ => along(self.start, z, t),
        };
        PathFrame { origin, x, y, z }
    }

    /// An arc's centre (`r` its signed radius).
    fn centre(&self, r: f64) -> V3 {
        let [x, y, _] = upright(self.heading, self.grade);
        let toward = if matches!(self.curve, PieceCurve::Turn(_)) {
            x
        } else {
            y
        };
        along(self.start, toward, r)
    }

    /// The frame `t` past the start, the spine's velocity there and the frame's turning rate
    /// (a rotation vector).
    fn motion(&self, t: f64) -> (PathFrame, V3, V3) {
        let f = self.frame(t);
        match &self.curve {
            PieceCurve::Line => (f, f.z, [0.0; 3]),
            PieceCurve::Turn(r) => (f, f.z, [0.0, 0.0, 1.0 / r]),
            PieceCurve::Bend(r) => (f, f.z, f.x.map(|v| -v / r)),
            PieceCurve::Clothoid(c) => {
                let [_, d1, d2] = c.spline.at(t);
                let speed2 = d1.iter().map(|v| v * v).sum::<f64>();
                let turn = [
                    d1[1] * d2[2] - d1[2] * d2[1],
                    d1[2] * d2[0] - d1[0] * d2[2],
                    d1[0] * d2[1] - d1[1] * d2[0],
                ];
                (f, d1, turn.map(|v| v / speed2))
            }
        }
    }
}

/// Why a `segment_path` cannot be built (`E0528`).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SegmentError {
    /// The segment at fault, from zero.
    pub segment: usize,
    /// What is wrong with it.
    pub why: String,
}

impl std::fmt::Display for SegmentError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "segment {}: {}", self.segment, self.why)
    }
}

/// The spine of a `segment_path`. See the module docs.
#[derive(Clone, Debug)]
pub struct SegmentPath {
    pieces: Vec<Piece>,
    /// How many points the transitions were sampled at.
    samples: usize,
}

impl SegmentPath {
    /// The spine from `start` (mm) with the given `heading` (rad, from `+X` toward `+Y`).
    pub fn new(
        start: &(Quantity, Quantity, Quantity),
        heading: &Quantity,
        segments: &[PathSegment],
    ) -> Result<SegmentPath, SegmentError> {
        let mut b = Builder {
            path: SegmentPath {
                pieces: Vec::new(),
                samples: 0,
            },
            at: [start.0.value, start.1.value, start.2.value],
            heading: heading.value,
            grade: 0.0,
        };
        let fail = |segment: usize, why: String| SegmentError { segment, why };
        for (i, s) in segments.iter().enumerate() {
            b.append(s).map_err(|why| fail(i, why))?;
        }
        if b.path.pieces.is_empty() || !b.at.iter().all(|v| v.is_finite()) {
            let last = segments.len().saturating_sub(1);
            return Err(fail(last, "the path needs a finite start and end".into()));
        }
        Ok(b.path)
    }

    /// The arc length (mm).
    pub fn length(&self) -> f64 {
        self.pieces.last().map_or(0.0, |p| p.s0 + p.len)
    }

    /// What the path costs to keep and to build: its pieces and the points of its transitions.
    pub fn size(&self) -> usize {
        self.pieces.len() + self.samples
    }

    /// `s`, or the joint it only misses by rounding: `path_length(p) - 20mm` IS where the last
    /// 20 mm start, and what a stretch reads at its ends may not come from the piece beside it.
    pub fn snapped(&self, s: f64) -> f64 {
        let near = 1e-9_f64.max(1e-13 * self.length());
        let k = self.pieces.partition_point(|p| p.s0 < s);
        let joint = |i: usize| self.pieces.get(i).map(|p| p.s0);
        let beside = [k.checked_sub(1).and_then(joint), joint(k)];
        let hit = beside.into_iter().flatten().find(|j| (j - s).abs() <= near);
        hit.unwrap_or(s)
    }

    /// The piece holding arc length `s` and how far into it that is (clamped into the path). At
    /// a joint: the piece that starts there, or (`before`) the one that ends.
    fn locate(&self, s: f64, before: bool) -> (&Piece, f64) {
        let k = self
            .pieces
            .partition_point(|p| p.s0 < s || (p.s0 == s && !before))
            .clamp(1, self.pieces.len());
        let piece = &self.pieces[k - 1];
        (piece, (s - piece.s0).clamp(0.0, piece.len))
    }

    /// The upright frame at arc length `s` (clamped into the path).
    pub fn frame(&self, s: f64) -> PathFrame {
        let (piece, t) = self.locate(s, false);
        piece.frame(t)
    }

    /// The frame at arc length `s`, the spine's velocity and the frame's rotation vector there.
    /// They jump at a joint: those of the piece that starts in it, or (`before`) of the one that
    /// ends.
    pub fn motion(&self, s: f64, before: bool) -> (PathFrame, V3, V3) {
        let (piece, t) = self.locate(s, before);
        piece.motion(t)
    }

    /// The arc lengths strictly inside `(from, to)` where the spine is less than smooth,
    /// ascending: the joints and the knots of the transitions.
    pub fn breaks(&self, from: f64, to: f64) -> Vec<f64> {
        let mut out = Vec::new();
        for p in &self.pieces {
            out.push(p.s0);
            if let PieceCurve::Clothoid(c) = &p.curve {
                out.extend(c.params[1..c.params.len() - 1].iter().map(|k| p.s0 + k));
            }
        }
        out.retain(|&s| s > from && s < to);
        out
    }

    /// The stretch between the arc lengths `from` and `to` as the kernel sweeps it.
    pub fn sweep_spec(&self, from: f64, to: f64) -> SegmentSweepSpec {
        let mut cut: Vec<(&Piece, f64, f64)> = self
            .pieces
            .iter()
            .filter_map(|p| {
                let (a, b) = ((from - p.s0).max(0.0), (to - p.s0).min(p.len));
                (b > a).then_some((p, a, b))
            })
            .collect();
        let sliver = |&(p, a, b): &(&Piece, f64, f64)| {
            let turns = match &p.curve {
                PieceCurve::Line => 0.0,
                PieceCurve::Turn(r) | PieceCurve::Bend(r) => (b - a) / r.abs(),
                PieceCurve::Clothoid(c) => (b - a) / c.radius,
            };
            b - a < SLIVER && turns < SLIVER_TURN
        };
        while cut.len() > 1 && sliver(&cut[0]) {
            cut.remove(0);
        }
        while cut.len() > 1 && cut.last().is_some_and(sliver) {
            cut.pop();
        }
        let mut spec = SegmentSweepSpec {
            joints: Vec::with_capacity(cut.len() + 1),
            pieces: Vec::with_capacity(cut.len()),
        };
        for (k, &(p, a, b)) in cut.iter().enumerate() {
            let first = p.frame(a);
            spec.joints.push(first);
            if k + 1 == cut.len() {
                spec.joints.push(p.frame(b));
            }
            let arc = |r: f64, axis: V3| SweepPiece::Arc {
                centre: p.centre(r),
                axis,
                angle: (b - a) / r.abs(),
            };
            let [x, _, _] = upright(p.heading, p.grade);
            if matches!(p.curve, PieceCurve::Clothoid(_)) && b - a < SHORT_SPLINE {
                if let Some(arc) = short_arc(&first, &p.frame(b), b - a) {
                    spec.pieces.push(arc);
                    continue;
                }
            }
            spec.pieces.push(match &p.curve {
                PieceCurve::Line => SweepPiece::Line,
                PieceCurve::Turn(r) => arc(*r, [0.0, 0.0, r.signum()]),
                PieceCurve::Bend(r) => arc(*r, x.map(|v| -v * r.signum())),
                PieceCurve::Clothoid(c) => SweepPiece::Spline {
                    points: c.points.clone(),
                    params: c.params.clone(),
                    tangents: c.ends,
                    from: a,
                    to: b,
                },
            });
        }
        spec
    }
}

/// The arc (no turn worth one: the line) of length `len` from the frame `a` to the frame `b`,
/// which turn about one axis of both. `None` where the clothoid is another curve
/// ([`SHORT_SPLINE_BOW`]).
fn short_arc(a: &PathFrame, b: &PathFrame, len: f64) -> Option<SweepPiece> {
    let across = |axis: V3| (0..3).map(|i| b.z[i] * axis[i]).sum::<f64>();
    // The turn to the left and the turn up: a transition has only one of them.
    let (left, up) = (across(a.x), across(a.y));
    let (turn, toward, axis) = if left.abs() > up.abs() {
        (left, a.x, a.y)
    } else {
        (up, a.y, a.x.map(|v| -v))
    };
    if turn.abs() < 1e-9 {
        return Some(SweepPiece::Line);
    }
    if turn.abs() * len > SHORT_SPLINE_BOW {
        return None;
    }
    let angle = turn.asin();
    Some(SweepPiece::Arc {
        centre: along(a.origin, toward, len / angle),
        axis: axis.map(|v| v * angle.signum()),
        angle: angle.abs(),
    })
}

struct Builder {
    path: SegmentPath,
    at: V3,
    heading: f64,
    grade: f64,
}

impl Builder {
    fn append(&mut self, segment: &PathSegment) -> Result<(), String> {
        let size = segment.size.value;
        let (turn, bend, t) = match &segment.shape {
            SegmentShape::Line => (0.0, 0.0, 0.0),
            SegmentShape::Turn { angle, transition } => (angle.value, 0.0, transition.value),
            SegmentShape::Bend { angle, transition } => (0.0, angle.value, transition.value),
        };
        let angle = turn + bend;
        if ![size, angle, t].iter().all(|v| v.is_finite()) {
            return Err("the numbers of a segment must be finite".into());
        }
        if size <= 0.0 {
            return Err("length or radius must be positive".into());
        }
        if matches!(segment.shape, SegmentShape::Line) {
            return self.piece(PieceCurve::Line, size);
        }
        if angle == 0.0 {
            return Err("a turn or bend needs a nonzero angle".into());
        }
        if turn != 0.0 && self.grade != 0.0 {
            return Err(
                "turns require level ground; return the grade to zero with path_bend first".into(),
            );
        }
        let grade = self.grade + bend;
        if grade.abs() >= 89.0_f64.to_radians() {
            return Err(
                "grade must stay strictly between -89 and 89 degrees for upright frames".into(),
            );
        }
        let arc = size * angle.abs();
        if angle.abs() > std::f64::consts::TAU || !arc.is_finite() {
            return Err("use a finite arc of at most 360 degrees".into());
        }
        if t < 0.0 || t > arc + NO_ARC {
            return Err(
                "transition length must lie between 0 and radius times the absolute angle in \
                 radians"
                    .into(),
            );
        }
        let t = t.min(arc);
        let radius = size * angle.signum();
        let level = turn != 0.0;
        // A symmetric pair of clothoids adds `t` to the run and takes the place of `t` of the
        // arc, for the same change of direction.
        let (heading, round) = (self.heading, arc - t);
        if t > 0.0 {
            self.transition(radius, t, level, true)?;
        }
        if t == 0.0 || round > NO_ARC {
            let curve = if level {
                PieceCurve::Turn(radius)
            } else {
                PieceCurve::Bend(radius)
            };
            self.piece(curve, round)?;
        }
        if t > 0.0 {
            self.transition(radius, t, level, false)?;
        }
        // (Not the sum of the pieces' turns: no rounding builds up along the path.)
        self.heading = heading + turn;
        self.grade = if grade.abs() < 1e-12 { 0.0 } else { grade };
        Ok(())
    }

    /// Add a line or an arc of `len`.
    fn piece(&mut self, curve: PieceCurve, len: f64) -> Result<(), String> {
        if len < POINT_PATH_MIN_SPACING {
            return Err(format!(
                "a piece of it is only {len:.2e} mm long (at least {POINT_PATH_MIN_SPACING} mm); \
                 of a curve with transitions, the arc between them"
            ));
        }
        let turned = match curve {
            PieceCurve::Turn(r) => (len / r, 0.0),
            PieceCurve::Bend(r) => (0.0, len / r),
            _ => (0.0, 0.0),
        };
        self.push(curve, len)?;
        self.heading += turned.0;
        self.grade += turned.1;
        Ok(())
    }

    fn push(&mut self, curve: PieceCurve, len: f64) -> Result<(), String> {
        if self.path.pieces.len() >= MAX_SEGMENT_PIECES {
            return Err(format!(
                "the path exceeds {MAX_SEGMENT_PIECES} lines, arcs and transitions; use fewer \
                 segments"
            ));
        }
        let piece = Piece {
            s0: self.path.length(),
            len,
            start: self.at,
            heading: self.heading,
            grade: self.grade,
            curve,
        };
        self.at = piece.frame(len).origin;
        self.path.pieces.push(piece);
        Ok(())
    }

    /// Add the clothoid of length `t` into (`entry`) or out of an arc of the signed `radius`.
    fn transition(&mut self, radius: f64, t: f64, level: bool, entry: bool) -> Result<(), String> {
        // A step turns by at most 0.06 rad.
        let n = (t / (0.06 * radius.abs())).ceil().clamp(4.0, 128.0) as usize;
        let h = t / n as f64;
        if h < POINT_PATH_MIN_SPACING {
            return Err(format!(
                "its transition is too small: {t:.2e} mm long to a radius of {:.2e} mm (at least \
                 {} mm and {} mm); use a larger one, or none",
                radius.abs(),
                4.0 * POINT_PATH_MIN_SPACING,
                20.0 * POINT_PATH_MIN_SPACING,
            ));
        }
        self.path.samples += n + 1;
        if self.path.samples > MAX_POINT_PATH_POINTS {
            return Err(format!(
                "the transitions exceed {MAX_POINT_PATH_POINTS} interpolation points; use fewer \
                 segments"
            ));
        }
        // How far the direction has turned `s` into it.
        let turned = |s: f64| {
            if entry {
                s * s / (2.0 * t * radius)
            } else {
                (s - s * s / (2.0 * t)) / radius
            }
        };
        let (heading, grade) = (self.heading, self.grade);
        let tangent = |s: f64| {
            let a = turned(s);
            let (heading, grade) = if level {
                (heading + a, grade)
            } else {
                (heading, grade + a)
            };
            upright(heading, grade)[2]
        };
        let mut points = vec![self.at];
        let mut params = vec![0.0];
        let mut p = self.at;
        for i in 1..=n {
            let (a, b) = ((i - 1) as f64 * h, if i == n { t } else { i as f64 * h });
            let step = integrate(a, b, &tangent);
            p = along(p, step, 1.0);
            points.push(p);
            params.push(b);
        }
        let ends = [tangent(0.0), tangent(t)];
        let spline = ClampedSpline::new(&points, &params, ends);
        let curve = PieceCurve::Clothoid(Box::new(Transition {
            points,
            params,
            ends,
            radius: radius.abs(),
            spline,
        }));
        self.push(curve, t)?;
        if level {
            self.heading += turned(t);
        } else {
            self.grade += turned(t);
        }
        Ok(())
    }
}

/// The integral of a direction over one short span (at most 0.06 rad of turning): four-point
/// Gauss-Legendre.
fn integrate(a: f64, b: f64, direction: &impl Fn(f64) -> V3) -> V3 {
    let (m, h) = (0.5 * (a + b), 0.5 * (b - a));
    let mut sum = [0.0; 3];
    for (node, weight) in [
        (0.339_981_043_584_856_3, 0.652_145_154_862_546_1),
        (0.861_136_311_594_052_6, 0.347_854_845_137_453_85),
    ] {
        for s in [m - h * node, m + h * node] {
            sum = along(sum, direction(s), weight * h);
        }
    }
    sum
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::path_frame::Rail;
    use crate::units::Dimension as D;
    use std::f64::consts::FRAC_PI_2;

    fn mm(v: f64) -> Quantity {
        Quantity::mm(v)
    }

    fn angle(v: f64) -> Quantity {
        Quantity::new(v, D::Angle)
    }

    fn line(length: f64) -> PathSegment {
        PathSegment {
            size: mm(length),
            shape: SegmentShape::Line,
        }
    }

    fn turn(radius: f64, by: f64, transition: f64) -> PathSegment {
        PathSegment {
            size: mm(radius),
            shape: SegmentShape::Turn {
                angle: angle(by),
                transition: mm(transition),
            },
        }
    }

    fn bend(radius: f64, by: f64, transition: f64) -> PathSegment {
        PathSegment {
            size: mm(radius),
            shape: SegmentShape::Bend {
                angle: angle(by),
                transition: mm(transition),
            },
        }
    }

    fn path(segments: &[PathSegment]) -> SegmentPath {
        SegmentPath::new(&(mm(0.0), mm(0.0), mm(0.0)), &angle(0.0), segments).unwrap()
    }

    fn dist(a: V3, b: V3) -> f64 {
        (0..3).map(|i| (a[i] - b[i]).powi(2)).sum::<f64>().sqrt()
    }

    #[test]
    fn a_plain_curve_is_its_circle_everywhere() {
        // Value: protects=round is round: no sampling error on an arc, however long the path;
        // fails_when=an arc is interpolated; seam=none
        let p = path(&[
            line(20.0),
            turn(50.0, -FRAC_PI_2, 0.0),
            bend(80.0, 0.6, 0.0),
        ]);
        let quarter = 50.0 * FRAC_PI_2;
        assert!((p.length() - (20.0 + quarter + 48.0)).abs() < 1e-12);
        for i in 0..=100 {
            let f = f64::from(i) / 100.0;
            let at = p.frame(20.0 + quarter * f);
            assert!((dist(at.origin, [20.0, -50.0, 0.0]) - 50.0).abs() < 1e-12);
            // The climb starts at (70, -50), heading -Y.
            let at = p.frame(20.0 + quarter + 48.0 * f);
            assert!((dist(at.origin, [70.0, -50.0, 80.0]) - 80.0).abs() < 1e-12);
        }
    }

    #[test]
    fn a_transition_follows_the_true_clothoid() {
        // Value: protects=LANGUAGE.md's 4e-7 of the radius (a short transition is the worst);
        // fails_when=the spline loses its end tangents or its samples thin out; seam=none
        for t in [100.0, 24.0] {
            clothoid_within(100.0, t);
        }
    }

    fn clothoid_within(r: f64, t: f64) {
        let p = path(&[turn(r, 1.0, t)]);
        let direction = |s: f64| {
            let a = s * s / (2.0 * t * r);
            [a.cos(), a.sin(), 0.0]
        };
        let (mut at, mut worst) = ([0.0; 3], 0.0_f64);
        for i in 0..2000 {
            let (a, b) = (t * f64::from(i) / 2000.0, t * f64::from(i + 1) / 2000.0);
            at = along(at, integrate(a, b, &direction), 1.0);
            worst = worst.max(dist(p.frame(b).origin, at));
        }
        assert!(
            worst < 4.2e-7 * r,
            "t = {t}: {worst:.2e} mm off the clothoid"
        );
    }

    #[test]
    fn a_point_beside_the_path_runs_its_own_length_across_the_joints() {
        // Value: protects=rack teeth and stations beside a path whose curvature jumps;
        // fails_when=a derivative straddles a joint; seam=none
        let p = path(&[
            line(20.0),
            turn(50.0, FRAC_PI_2, 0.0),
            line(7.0),
            bend(80.0, 0.5, 0.0),
        ]);
        let rail = Rail::segments(std::sync::Arc::new(p));
        // 12 to the left (inside the turn) and 5 up (inside the climb).
        let own = 20.0 + (50.0 - 12.0) * FRAC_PI_2 + 7.0 + (80.0 - 5.0) * 0.5;
        let got = rail.locus([12.0, 5.0, 0.0], 0.0, rail.length()).unwrap();
        assert!((got.length() - own).abs() < 1e-9, "{}", got.length());
        let turned = rail.turning(0.0, rail.length()).unwrap();
        assert!((turned - FRAC_PI_2 - 0.5).abs() < 1e-9, "{turned}");
    }

    #[test]
    fn the_rates_of_the_frame_are_its_differences() {
        // Value: protects=the motion checks' and rack's derivatives; fails_when=a turning
        // rate has the wrong sign or axis; seam=none
        let p = path(&[
            turn(60.0, 0.8, 15.0),
            turn(50.0, -0.7, 0.0),
            bend(90.0, 0.5, 20.0),
            line(10.0),
            bend(70.0, -0.5, 0.0),
        ]);
        let (h, q) = (1e-4, [7.0, -4.0, 2.0]);
        for i in 1..200 {
            let u = p.length() * f64::from(i) / 200.0;
            if !p.breaks(u - h, u + h).is_empty() {
                continue;
            }
            let (f, velocity, spin) = p.motion(u, false);
            let arm: V3 = std::array::from_fn(|k| f.point(q)[k] - f.origin[k]);
            let (a, b) = (p.frame(u - h), p.frame(u + h));
            let turned = [
                spin[1] * arm[2] - spin[2] * arm[1],
                spin[2] * arm[0] - spin[0] * arm[2],
                spin[0] * arm[1] - spin[1] * arm[0],
            ];
            let (a, b) = (a.point(q), b.point(q));
            let got: V3 = std::array::from_fn(|k| (b[k] - a[k]) / (2.0 * h));
            let want = along(velocity, turned, 1.0);
            assert!(dist(got, want) < 1e-6, "u = {u}: {got:?} for {want:?}");
        }
    }

    #[test]
    fn a_stretch_drops_only_slivers_beside_its_ends() {
        // Value: protects=the kernel from a face thinner than its tolerance; fails_when=a
        // stretch cut a hair off a joint keeps that hair as a piece; seam=none
        let p = path(&[line(20.0), turn(50.0, 1.0, 0.0), line(20.0)]);
        let count = |from: f64, to: f64| p.sweep_spec(from, to).pieces.len();
        assert_eq!(count(0.0, 90.0), 3);
        assert_eq!(count(20.0 - 1e-6, 70.0 + 1e-6), 1);
        assert_eq!(count(20.0 - 1e-3, 70.0 + 1e-3), 3);
        // As short, but it turns a section beside the path a long way.
        let tight = path(&[turn(0.01, FRAC_PI_2, 0.0), line(10.0)]);
        assert_eq!(tight.sweep_spec(0.015699, 1.0).pieces.len(), 2);
        let spec = p.sweep_spec(30.0, 80.0);
        assert_eq!(spec.defect(), None);
        assert_eq!(spec.joints[0], p.frame(30.0));
        assert_eq!(spec.joints[2], p.frame(80.0));
    }

    #[test]
    fn a_hair_of_a_transition_is_swept_as_its_arc() {
        // Value: protects=a stretch that ends a rounded decimal inside a transition; fails_when=
        // the kernel's guided pipe is asked for 1e-5 .. 2e-4 mm of spline (E0443); seam=the
        // built solid is datum-occt's segment_path.rs
        let p = path(&[
            line(20.0),
            turn(50.0, 1.0, 10.0),
            bend(80.0, -0.5, 10.0),
            line(5.0),
        ]);
        // Into the first transition, out of the climb's last one, and both inside one.
        let end = p.length() - 5.0;
        for (from, to) in [
            (0.0, 20.0 + 1e-4),
            (end - 3e-4, end + 2.0),
            (26.0, 26.0 + 5e-4),
        ] {
            let spec = p.sweep_spec(from, to);
            assert_eq!(spec.defect(), None);
            for (k, piece) in spec.pieces.iter().enumerate() {
                let (a, b) = (&spec.joints[k], &spec.joints[k + 1]);
                match piece {
                    SweepPiece::Spline { .. } => panic!("[{from}, {to}]: a spline"),
                    SweepPiece::Line => assert!(dist(a.z, b.z) < 2e-9),
                    SweepPiece::Arc {
                        centre,
                        axis,
                        angle,
                    } => {
                        // The start turned about the axis is the end, to first order.
                        let arm: V3 = std::array::from_fn(|i| a.origin[i] - centre[i]);
                        let way = [
                            axis[1] * arm[2] - axis[2] * arm[1],
                            axis[2] * arm[0] - axis[0] * arm[2],
                            axis[0] * arm[1] - axis[1] * arm[0],
                        ];
                        assert!(dist(along(a.origin, way, *angle), b.origin) < 1e-7);
                    }
                }
            }
        }
    }

    #[test]
    fn a_short_transition_of_a_tiny_radius_stays_a_spline() {
        // Value: protects=a transition of 1e-3 mm into a radius it is not small beside; fails_when=
        // it is swept as an arc that misses the next joint by over 1e-6 mm (E0443); seam=none
        let p = path(&[line(5.0), turn(0.05, -1.396, 0.00099), line(5.0)]);
        let splines = |p: &SegmentPath| {
            let spec = p.sweep_spec(0.0, p.length());
            let spline = |s: &&SweepPiece| matches!(s, SweepPiece::Spline { .. });
            spec.pieces.iter().filter(spline).count()
        };
        assert_eq!(splines(&p), 2);
        let p = path(&[line(5.0), turn(5.0, -1.396, 0.00099), line(5.0)]);
        assert_eq!(splines(&p), 0);
    }

    #[test]
    fn a_plain_curve_too_small_to_build_is_refused_not_dropped() {
        // Value: protects=the direction the author asked for; fails_when=a tiny arc is taken for
        // what rounding leaves between two transitions, and its 90 degrees vanish; seam=none
        let start = (mm(0.0), mm(0.0), mm(0.0));
        let e = SegmentPath::new(
            &start,
            &angle(0.0),
            &[line(10.0), turn(1e-10, FRAC_PI_2, 0.0)],
        );
        assert!(e.is_err_and(|e| e.segment == 1 && e.why.contains("only")));
    }

    #[test]
    fn a_stretch_is_judged_by_its_own_pieces_up_to_its_end() {
        // Value: protects=a rack on the straight before a tight turn; fails_when=the fold test
        // reads the curvature that begins where the stretch ends (E0524 on a sound rack);
        // seam=none
        let p = path(&[line(20.0), turn(10.0, FRAC_PI_2, 0.0), line(20.0)]);
        let rail = Rail::segments(std::sync::Arc::new(p));
        let inside = [20.0, 0.0, 0.0];
        assert_eq!(rail.first_fold(inside, 0.0, 20.0, 1e-6), Ok(None));
        let round = 20.0 + 10.0 * FRAC_PI_2;
        assert_eq!(
            rail.first_fold(inside, round, rail.length(), 1e-6),
            Ok(None)
        );
        let folds = rail.first_fold(inside, 0.0, 20.5, 1e-6).unwrap();
        assert!((folds.unwrap().0 - 20.0).abs() < 1e-9);
        // Computed, both joints are missed by a rounding step or two.
        for off in [-4e-15, 4e-15, -3e-12, 3e-12] {
            let (before, after) = (20.0 + off, round + off);
            assert_eq!(
                rail.first_fold(inside, 0.0, before, 1e-6),
                Ok(None),
                "{off}"
            );
            assert_eq!(
                rail.first_fold(inside, after, rail.length(), 1e-6),
                Ok(None),
                "{off}"
            );
            // On the bend's own centre a point would stall there.
            let centre = [10.0, 0.0, 0.0];
            let own = rail.locus(centre, 0.0, before).map(|t| t.length());
            assert!(own.is_ok_and(|l| (l - 20.0).abs() < 1e-9), "{off}");
            assert!(rail.locus(centre, after, rail.length()).is_ok(), "{off}");
        }
    }

    #[test]
    fn a_transition_may_be_the_whole_curve_but_not_leave_a_scrap() {
        // Value: protects=`transition = radius * angle` written out by the author; fails_when=
        // rounding refuses it or leaves an arc of no length; seam=none
        let start = (mm(0.0), mm(0.0), mm(0.0));
        let build = |t: f64| SegmentPath::new(&start, &angle(0.0), &[turn(120.0, 0.3, t)]);
        let all = 120.0 * 0.3;
        for t in [all, all + 1e-12, all - 1e-12] {
            assert_eq!(build(t).unwrap().pieces.len(), 2, "{t}");
        }
        assert_eq!(build(all - 1e-3).unwrap().pieces.len(), 3);
        for (t, why) in [
            (all + 1e-6, "between 0 and radius"),
            (all - 1e-6, "only"),
            (1e-5, "transition is too small"),
        ] {
            let e = build(t).unwrap_err();
            assert!(e.why.contains(why), "{t}: {e}");
        }
    }
}
