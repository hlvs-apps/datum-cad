//! 2D sketch profiles (kernel-agnostic, pure f64).
//!
//! A [`Sketch`] is a single closed 2D profile in a local `(u, v)` plane
//! (millimetres). It is built from a head-to-tail path of [`PathSeg`]s — straight
//! lines, 3-point circular arcs, and interpolating B-splines — or as a full
//! [`Sketch::Circle`]. The geometry backend turns a sketch into 3D:
//!
//!  - **extrude** embeds `(u, v) -> (X, Y)` and sweeps along `+Z` (a prism, or a
//!    twisted prism for a non-zero twist);
//!  - **revolve** embeds `(u, v) -> (radius = X = u, height = Z = v)` and revolves
//!    about the `+Z` axis (lathe-natural — the turned part's axis is `+Z`, matching
//!    [`crate::ir::ShapeKind::Cylinder`]); every `u` must be `>= 0` (a radius);
//!  - **loft** stacks several sketches at increasing `Z` and skins them.
//!
//! There is NO geometry-kernel dependency here, so the path math (tessellation,
//! bounds, signed area, validation, the FFI opcode encoding) is unit-tested on its
//! own. The OCCT backend decodes the opcode stream into EXACT edges (arcs and
//! splines stay curves in STEP); the dependency-free stub records the tessellated
//! point count.
//!
//! ## Auto-close
//!
//! A path profile is always treated as a CLOSED region: the backend connects the
//! last point back to the start with a straight line if they are not already
//! coincident. A `circle` is closed by construction.

use std::f64::consts::PI;

/// A 2D point in a sketch's local plane (millimetres).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Point2 {
    pub x: f64,
    pub y: f64,
}

impl Point2 {
    /// A new point.
    pub fn new(x: f64, y: f64) -> Self {
        Point2 { x, y }
    }

    /// Whether both coordinates are finite.
    pub fn is_finite(self) -> bool {
        self.x.is_finite() && self.y.is_finite()
    }

    /// Euclidean distance to another point.
    pub fn distance(self, other: Point2) -> f64 {
        let dx = self.x - other.x;
        let dy = self.y - other.y;
        (dx * dx + dy * dy).sqrt()
    }
}

/// One segment of a sketch path. Each one starts at the previous segment's
/// endpoint (or, for the first segment, the sketch's start point) and ends at the
/// point named below.
#[derive(Clone, Debug, PartialEq)]
pub enum PathSeg {
    /// A straight line to the endpoint.
    Line(Point2),
    /// A circular arc from the current point THROUGH `mid` to `end` (a 3-point
    /// arc — `mid` fixes the radius and the turn direction unambiguously).
    Arc { mid: Point2, end: Point2 },
    /// A cubic B-spline interpolating from the current point THROUGH each point in
    /// `through` (the last is the new endpoint). At least one point.
    Spline { through: Vec<Point2> },
}

impl PathSeg {
    /// The endpoint this segment terminates at.
    pub fn end(&self) -> Point2 {
        match self {
            PathSeg::Line(p) => *p,
            PathSeg::Arc { end, .. } => *end,
            PathSeg::Spline { through } => *through.last().expect("spline has >= 1 point"),
        }
    }
}

/// A transient sketch path segment, produced by the `start`/`line`/`arc`/`spline`
/// builtins and consumed only by `sketch(...)` via [`assemble`]. Unlike [`PathSeg`]
/// (which always starts at the previous endpoint), this carries an explicit
/// [`SegmentValue::Start`] head so the ordered list can be validated before folding
/// into a [`Sketch::Path`].
#[derive(Clone, Debug, PartialEq)]
pub enum SegmentValue {
    /// `start(x, y)` — the path's start point. Must be the first (and only) start.
    Start(Point2),
    /// `line(to_x, to_y)` — a straight line to the endpoint.
    Line(Point2),
    /// `arc(via_x, via_y, to_x, to_y)` — a 3-point arc through `mid` to `end`.
    Arc { mid: Point2, end: Point2 },
    /// `spline(x1, y1, ..., xn, yn)` — a B-spline through each `Point2` (>= 2 pts).
    Spline { through: Vec<Point2> },
}

/// Fold an ordered [`SegmentValue`] list (the output of the segment builtins) into a
/// validated, CCW-canonical [`Sketch::Path`]. Returns a human-readable error string
/// (the caller localizes it to the `sketch(...)` call span). GUARDS:
///
/// 1. the FIRST segment must be `Start`;
/// 2. no other `Start` may appear;
/// 3. at least one non-start segment;
/// 4. the winding is canonicalized to CCW (if the tessellated signed area is
///    negative the path is reversed so extrude/revolve/loft never get an inside-out
///    profile);
/// 5. an `Arc` whose 3 points are collinear is a HARD ERROR (it defines no circle) —
///    NOT the tessellator's silent line-fallback.
///
/// Finally [`Sketch::validate`] is called and its error propagated.
pub fn assemble(segs: &[SegmentValue]) -> Result<Sketch, String> {
    // (1) first must be Start.
    let start = match segs.first() {
        Some(SegmentValue::Start(p)) => *p,
        _ => return Err("a sketch must begin with start(x, y)".to_string()),
    };
    // (2) no other Start.
    if segs[1..]
        .iter()
        .any(|s| matches!(s, SegmentValue::Start(_)))
    {
        return Err("start(...) may only be the first segment".to_string());
    }
    // (3) at least one non-start segment.
    if segs.len() < 2 {
        return Err("a sketch needs at least one segment after start(...)".to_string());
    }
    // Fold into PathSegs, rejecting collinear arcs hard (guard 5).
    let mut cur = start;
    let mut segments = Vec::with_capacity(segs.len() - 1);
    for s in &segs[1..] {
        match s {
            SegmentValue::Start(_) => unreachable!("handled by guard 2"),
            SegmentValue::Line(p) => {
                segments.push(PathSeg::Line(*p));
                cur = *p;
            }
            SegmentValue::Arc { mid, end } => {
                // A collinear via point defines no circle: HARD error here, not the
                // tessellator's silent line-fallback.
                if circle_through(cur, *mid, *end).is_none() {
                    return Err(
                        "arc(via, end): the via point is collinear with the start and end; \
                         it defines no circle"
                            .to_string(),
                    );
                }
                segments.push(PathSeg::Arc {
                    mid: *mid,
                    end: *end,
                });
                cur = *end;
            }
            SegmentValue::Spline { through } => {
                segments.push(PathSeg::Spline {
                    through: through.clone(),
                });
                cur = *through.last().expect("spline has >= 1 point");
            }
        }
    }
    let mut sketch = Sketch::Path { start, segments };
    // (4) canonicalize winding to CCW.
    if signed_area(&sketch.tessellate()) < 0.0 {
        sketch = reverse_path(&sketch);
    }
    // Final structural validation (finite, >= 3 distinct points, non-zero area).
    sketch.validate()?;
    Ok(sketch)
}

/// Reverse a [`Sketch::Path`]'s winding direction, preserving the closed loop. The
/// reversed path starts at the old last endpoint and walks the segments backwards;
/// each curved segment keeps its via/control points so the geometry is identical,
/// only the orientation flips. (Circles are CCW by construction, never reversed.)
fn reverse_path(sketch: &Sketch) -> Sketch {
    let Sketch::Path { start, segments } = sketch else {
        return sketch.clone();
    };
    // The ordered vertex chain: start, then each segment endpoint.
    let mut chain = vec![*start];
    for seg in segments {
        chain.push(seg.end());
    }
    // New start is the old final endpoint.
    let new_start = *chain.last().unwrap();
    let mut new_segments = Vec::with_capacity(segments.len());
    // Walk segments in reverse; segment i goes from chain[i] -> chain[i+1], so the
    // reversed segment goes from chain[i+1] -> chain[i].
    for (i, seg) in segments.iter().enumerate().rev() {
        let prev = chain[i]; // the new endpoint for this reversed segment
        match seg {
            PathSeg::Line(_) => new_segments.push(PathSeg::Line(prev)),
            PathSeg::Arc { mid, .. } => new_segments.push(PathSeg::Arc {
                mid: *mid,
                end: prev,
            }),
            PathSeg::Spline { through } => {
                // Through points in reverse, ending at `prev`.
                let mut rev: Vec<Point2> = through.iter().rev().skip(1).copied().collect();
                rev.push(prev);
                new_segments.push(PathSeg::Spline { through: rev });
            }
        }
    }
    Sketch::Path {
        start: new_start,
        segments: new_segments,
    }
}

/// FFI opcodes for the flat-`f64` sketch command stream the OCCT shim decodes.
/// Stable wire values (do not renumber — the C++ shim hard-codes them).
pub mod opcode {
    /// `[START, x, y]` — the path start point (first opcode of a path).
    pub const START: f64 = 0.0;
    /// `[LINE, x, y]` — straight line to `(x, y)`.
    pub const LINE: f64 = 1.0;
    /// `[ARC, mx, my, x, y]` — arc through `(mx, my)` to `(x, y)`.
    pub const ARC: f64 = 2.0;
    /// `[SPLINE, n, x1, y1, ..., xn, yn]` — B-spline through `n` points.
    pub const SPLINE: f64 = 3.0;
    /// `[CIRCLE, cx, cy, r]` — a full circle (a complete profile on its own).
    pub const CIRCLE: f64 = 4.0;
    /// `[CLOSE]` — close the path back to its start (a line if not coincident).
    pub const CLOSE: f64 = 5.0;
}

/// Which plane a sketch is embedded into when built in 3D.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Plane {
    /// `(u, v) -> (X, Y)` at `Z = 0` — for extrude / loft.
    Xy,
    /// `(u, v) -> (X = u, Z = v)` at `Y = 0` — for revolve about `+Z` (`u` = radius).
    Xz,
}

/// A single closed 2D profile.
#[derive(Clone, Debug, PartialEq)]
pub enum Sketch {
    /// A full circle of `radius` centred at `center`.
    Circle { center: Point2, radius: f64 },
    /// A path: a start point plus head-to-tail segments, treated as a closed loop.
    Path {
        start: Point2,
        segments: Vec<PathSeg>,
    },
}

/// How finely a curved segment is sampled when TESSELLATING a sketch into a point
/// loop (for the stub backend, bounds, and signed area). The OCCT backend ignores
/// this — it builds exact curves.
const ARC_SAMPLES: usize = 24;
const SPLINE_SAMPLES_PER_SPAN: usize = 12;
const CIRCLE_SAMPLES: usize = 48;

impl Sketch {
    /// A circle profile of `diameter` centred at the origin (the common case for
    /// `extrude(circle(d), h)` == a cylinder).
    pub fn circle(diameter: f64) -> Sketch {
        Sketch::Circle {
            center: Point2::new(0.0, 0.0),
            radius: diameter / 2.0,
        }
    }

    /// A path profile from a start point and its segments.
    pub fn path(start: Point2, segments: Vec<PathSeg>) -> Sketch {
        Sketch::Path { start, segments }
    }

    /// Validate the profile is buildable: finite, non-degenerate (>= 3 distinct loop
    /// vertices and non-zero enclosed area), positive radius for a circle. Returns a
    /// human-readable error string (the caller localizes it), or `Ok(())`.
    pub fn validate(&self) -> Result<(), String> {
        match self {
            Sketch::Circle { center, radius } => {
                if !center.is_finite() || !radius.is_finite() {
                    return Err("circle has a non-finite centre or radius".to_string());
                }
                if *radius <= 0.0 {
                    return Err(format!(
                        "circle radius must be positive, got {}",
                        crate::ir::format_value(*radius)
                    ));
                }
                Ok(())
            }
            Sketch::Path { start, segments } => {
                if !start.is_finite() {
                    return Err("sketch start point is non-finite".to_string());
                }
                if segments.is_empty() {
                    return Err("a sketch path needs at least one segment".to_string());
                }
                for seg in segments {
                    let ok = match seg {
                        PathSeg::Line(p) => p.is_finite(),
                        PathSeg::Arc { mid, end } => mid.is_finite() && end.is_finite(),
                        PathSeg::Spline { through } => {
                            !through.is_empty() && through.iter().all(|p| p.is_finite())
                        }
                    };
                    if !ok {
                        return Err("a sketch segment has a non-finite point".to_string());
                    }
                }
                let loop_pts = self.tessellate();
                if distinct_count(&loop_pts) < 3 {
                    return Err(
                        "a closed profile needs at least 3 distinct points (this path is degenerate)"
                            .to_string(),
                    );
                }
                if signed_area(&loop_pts).abs() < 1e-9 {
                    return Err(
                        "the profile encloses no area (its points are collinear or the loop self-cancels)"
                            .to_string(),
                    );
                }
                Ok(())
            }
        }
    }

    /// The smallest `u` (local-x) coordinate appearing in the profile. For a
    /// revolve this is the smallest radius; it must be `>= 0`. Tessellated, so it
    /// accounts for the bulge of arcs/splines.
    pub fn min_u(&self) -> f64 {
        self.tessellate()
            .iter()
            .map(|p| p.x)
            .fold(f64::INFINITY, f64::min)
    }

    /// Tessellate the closed loop into a point list (CCW order as authored), sampling
    /// arcs and splines. The loop is NOT explicitly closed (the first point is not
    /// repeated at the end); callers that need the closing edge add it. Used by the
    /// stub backend, [`Sketch::bounds`], and [`signed_area`].
    pub fn tessellate(&self) -> Vec<Point2> {
        match self {
            Sketch::Circle { center, radius } => (0..CIRCLE_SAMPLES)
                .map(|i| {
                    let a = 2.0 * PI * (i as f64) / (CIRCLE_SAMPLES as f64);
                    Point2::new(center.x + radius * a.cos(), center.y + radius * a.sin())
                })
                .collect(),
            Sketch::Path { start, segments } => {
                let mut pts = vec![*start];
                let mut cur = *start;
                for seg in segments {
                    match seg {
                        PathSeg::Line(p) => {
                            pts.push(*p);
                            cur = *p;
                        }
                        PathSeg::Arc { mid, end } => {
                            sample_arc(cur, *mid, *end, ARC_SAMPLES, &mut pts);
                            cur = *end;
                        }
                        PathSeg::Spline { through } => {
                            sample_spline(cur, through, &mut pts);
                            cur = *through.last().unwrap();
                        }
                    }
                }
                pts
            }
        }
    }

    /// The axis-aligned bounding box of the profile, `(min, max)`. Tessellated.
    pub fn bounds(&self) -> (Point2, Point2) {
        let pts = self.tessellate();
        let mut min = Point2::new(f64::INFINITY, f64::INFINITY);
        let mut max = Point2::new(f64::NEG_INFINITY, f64::NEG_INFINITY);
        for p in &pts {
            min.x = min.x.min(p.x);
            min.y = min.y.min(p.y);
            max.x = max.x.max(p.x);
            max.y = max.y.max(p.y);
        }
        (min, max)
    }

    /// Encode the profile into the flat-`f64` opcode stream the OCCT shim decodes
    /// into exact edges. The `Plane` is passed to the shim SEPARATELY (it is not in
    /// the stream); this encoding is plane-independent.
    pub fn encode(&self) -> Vec<f64> {
        let mut s = Vec::new();
        match self {
            Sketch::Circle { center, radius } => {
                s.extend([opcode::CIRCLE, center.x, center.y, *radius]);
            }
            Sketch::Path { start, segments } => {
                s.extend([opcode::START, start.x, start.y]);
                for seg in segments {
                    match seg {
                        PathSeg::Line(p) => s.extend([opcode::LINE, p.x, p.y]),
                        PathSeg::Arc { mid, end } => {
                            s.extend([opcode::ARC, mid.x, mid.y, end.x, end.y])
                        }
                        PathSeg::Spline { through } => {
                            s.push(opcode::SPLINE);
                            s.push(through.len() as f64);
                            for p in through {
                                s.extend([p.x, p.y]);
                            }
                        }
                    }
                }
                s.push(opcode::CLOSE);
            }
        }
        s
    }
}

/// Count distinct points (within a small tolerance) in a loop.
fn distinct_count(pts: &[Point2]) -> usize {
    let mut n = 0;
    for (i, p) in pts.iter().enumerate() {
        let dup = pts[..i].iter().any(|q| p.distance(*q) < 1e-9);
        if !dup {
            n += 1;
        }
    }
    n
}

/// The signed area of a closed polygon (the shoelace formula); positive for a CCW
/// loop. The loop is closed implicitly (last point connects to first).
pub fn signed_area(pts: &[Point2]) -> f64 {
    if pts.len() < 3 {
        return 0.0;
    }
    let mut a = 0.0;
    for i in 0..pts.len() {
        let p = pts[i];
        let q = pts[(i + 1) % pts.len()];
        a += p.x * q.y - q.x * p.y;
    }
    a / 2.0
}

/// Sample a 3-point circular arc from `start` through `mid` to `end` into `out`
/// (excluding `start`, including `end`). Falls back to a straight line to `end`
/// when the three points are collinear (no finite circle).
fn sample_arc(start: Point2, mid: Point2, end: Point2, samples: usize, out: &mut Vec<Point2>) {
    match circle_through(start, mid, end) {
        Some((center, radius)) => {
            let a0 = (start.y - center.y).atan2(start.x - center.x);
            let a1 = (mid.y - center.y).atan2(mid.x - center.x);
            let a2 = (end.y - center.y).atan2(end.x - center.x);
            // Choose the sweep direction that passes through `mid`.
            let sweep = arc_sweep(a0, a1, a2);
            for i in 1..=samples {
                let t = i as f64 / samples as f64;
                let a = a0 + sweep * t;
                out.push(Point2::new(
                    center.x + radius * a.cos(),
                    center.y + radius * a.sin(),
                ));
            }
        }
        None => out.push(end),
    }
}

/// The circle (centre, radius) through three points, or `None` if collinear.
///
/// `pub(crate)` so the manufacturability classifier ([`crate::manufacture`]) can
/// reuse the SAME 3-point circle math the tessellator and `assemble` use to read an
/// authored arc's radius (its tool-reach pre-check), rather than re-deriving it.
pub(crate) fn circle_through(a: Point2, b: Point2, c: Point2) -> Option<(Point2, f64)> {
    let d = 2.0 * (a.x * (b.y - c.y) + b.x * (c.y - a.y) + c.x * (a.y - b.y));
    if d.abs() < 1e-12 {
        return None;
    }
    let a2 = a.x * a.x + a.y * a.y;
    let b2 = b.x * b.x + b.y * b.y;
    let c2 = c.x * c.x + c.y * c.y;
    let ux = (a2 * (b.y - c.y) + b2 * (c.y - a.y) + c2 * (a.y - b.y)) / d;
    let uy = (a2 * (c.x - b.x) + b2 * (a.x - c.x) + c2 * (b.x - a.x)) / d;
    let center = Point2::new(ux, uy);
    Some((center, center.distance(a)))
}

/// The signed sweep angle from `a0` to `a2` that passes through `a1` (so the arc
/// bulges the way the mid point indicates). Result in `(-2π, 2π)`.
fn arc_sweep(a0: f64, a1: f64, a2: f64) -> f64 {
    // Normalize a delta into (0, 2π).
    let norm = |x: f64| {
        let mut v = x % (2.0 * PI);
        if v <= 0.0 {
            v += 2.0 * PI;
        }
        v
    };
    let ccw_total = norm(a2 - a0);
    let ccw_mid = norm(a1 - a0);
    if ccw_mid < ccw_total {
        ccw_total // CCW passes through mid
    } else {
        ccw_total - 2.0 * PI // go CW instead
    }
}

/// Sample a B-spline interpolating from `start` through `through` into `out`
/// (excluding `start`, including the last point). A simple Catmull-Rom-style
/// sampling that passes through every control point — a faithful preview of the
/// OCCT-interpolated curve (which is the authoritative geometry).
fn sample_spline(start: Point2, through: &[Point2], out: &mut Vec<Point2>) {
    // Build the full ordered knot list: start, then each `through` point.
    let mut pts = Vec::with_capacity(through.len() + 1);
    pts.push(start);
    pts.extend_from_slice(through);
    if pts.len() == 2 {
        // Two points: just a line.
        out.push(pts[1]);
        return;
    }
    // Catmull-Rom over the knot polyline (clamped endpoints).
    for i in 0..pts.len() - 1 {
        let p0 = pts[i.saturating_sub(1)];
        let p1 = pts[i];
        let p2 = pts[i + 1];
        let p3 = pts[(i + 2).min(pts.len() - 1)];
        for s in 1..=SPLINE_SAMPLES_PER_SPAN {
            let t = s as f64 / SPLINE_SAMPLES_PER_SPAN as f64;
            out.push(catmull_rom(p0, p1, p2, p3, t));
        }
    }
}

/// A Catmull-Rom interpolation at parameter `t in [0, 1]` over the span `p1..p2`.
fn catmull_rom(p0: Point2, p1: Point2, p2: Point2, p3: Point2, t: f64) -> Point2 {
    let t2 = t * t;
    let t3 = t2 * t;
    let f = |a: f64, b: f64, c: f64, d: f64| {
        0.5 * ((2.0 * b)
            + (-a + c) * t
            + (2.0 * a - 5.0 * b + 4.0 * c - d) * t2
            + (-a + 3.0 * b - 3.0 * c + d) * t3)
    };
    Point2::new(f(p0.x, p1.x, p2.x, p3.x), f(p0.y, p1.y, p2.y, p3.y))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn p(x: f64, y: f64) -> Point2 {
        Point2::new(x, y)
    }

    #[test]
    fn a_triangle_path_is_valid_and_encloses_area() {
        let s = Sketch::path(
            p(0.0, 0.0),
            vec![PathSeg::Line(p(10.0, 0.0)), PathSeg::Line(p(5.0, 8.0))],
        );
        assert!(s.validate().is_ok());
        let area = signed_area(&s.tessellate());
        // Triangle area = 0.5 * base(10) * height(8) = 40.
        assert!((area.abs() - 40.0).abs() < 1e-9, "area was {area}");
    }

    #[test]
    fn a_degenerate_two_point_path_is_rejected() {
        let s = Sketch::path(p(0.0, 0.0), vec![PathSeg::Line(p(10.0, 0.0))]);
        assert!(s.validate().is_err(), "a line back-and-forth encloses no area");
    }

    #[test]
    fn circle_validates_and_bounds_are_symmetric() {
        let c = Sketch::circle(20.0);
        assert!(c.validate().is_ok());
        let (lo, hi) = c.bounds();
        assert!((lo.x + 10.0).abs() < 1e-6 && (hi.x - 10.0).abs() < 1e-6);
        assert!((lo.y + 10.0).abs() < 1e-6 && (hi.y - 10.0).abs() < 1e-6);
        // A zero/negative diameter is rejected.
        assert!(Sketch::circle(0.0).validate().is_err());
    }

    #[test]
    fn circle_area_approximates_pi_r_squared() {
        let c = Sketch::circle(20.0); // r = 10
        let area = signed_area(&c.tessellate()).abs();
        let exact = PI * 100.0;
        // 48-gon underestimates slightly; within 1%.
        assert!((area - exact).abs() / exact < 0.01, "area {area} vs {exact}");
    }

    #[test]
    fn arc_through_three_points_passes_through_the_mid() {
        // Quarter circle: start (10,0), mid (~7.07,7.07), end (0,10), centre origin.
        let mid = p(10.0 * (PI / 4.0).cos(), 10.0 * (PI / 4.0).sin());
        let s = Sketch::path(
            p(10.0, 0.0),
            vec![
                PathSeg::Arc { mid, end: p(0.0, 10.0) },
                PathSeg::Line(p(0.0, 0.0)),
            ],
        );
        assert!(s.validate().is_ok());
        let pts = s.tessellate();
        // Every arc point sits on radius 10 from the origin.
        for q in &pts {
            let r = (q.x * q.x + q.y * q.y).sqrt();
            assert!(r <= 10.0 + 1e-6, "no point exceeds the arc radius, got {r}");
        }
        // The mid point appears (within sampling) on the loop at radius 10.
        assert!(pts.iter().any(|q| (q.x * q.x + q.y * q.y).sqrt() > 9.99));
    }

    #[test]
    fn min_u_reports_the_smallest_radius_for_revolve() {
        // A profile offset to u in [5, 15].
        let s = Sketch::path(
            p(5.0, 0.0),
            vec![
                PathSeg::Line(p(15.0, 0.0)),
                PathSeg::Line(p(15.0, 10.0)),
                PathSeg::Line(p(5.0, 10.0)),
            ],
        );
        assert!((s.min_u() - 5.0).abs() < 1e-9);
    }

    #[test]
    fn spline_passes_through_its_control_points() {
        let s = Sketch::path(
            p(0.0, 0.0),
            vec![
                PathSeg::Spline {
                    through: vec![p(5.0, 5.0), p(10.0, 0.0)],
                },
                PathSeg::Line(p(5.0, -5.0)),
            ],
        );
        assert!(s.validate().is_ok());
        let pts = s.tessellate();
        // The intermediate control point (5,5) is hit by the sampling.
        assert!(
            pts.iter().any(|q| q.distance(p(5.0, 5.0)) < 1e-6),
            "spline should pass through its control points"
        );
    }

    #[test]
    fn encode_round_trips_the_opcodes() {
        let s = Sketch::path(
            p(0.0, 0.0),
            vec![
                PathSeg::Line(p(10.0, 0.0)),
                PathSeg::Arc { mid: p(12.0, 5.0), end: p(10.0, 10.0) },
                PathSeg::Spline { through: vec![p(5.0, 12.0), p(0.0, 10.0)] },
            ],
        );
        let e = s.encode();
        assert_eq!(e[0], opcode::START);
        assert!(e.contains(&opcode::LINE));
        assert!(e.contains(&opcode::ARC));
        assert!(e.contains(&opcode::SPLINE));
        assert_eq!(*e.last().unwrap(), opcode::CLOSE);
        // The spline opcode is followed by its point count (2).
        let i = e.iter().position(|&x| x == opcode::SPLINE).unwrap();
        assert_eq!(e[i + 1], 2.0);

        let c = Sketch::circle(8.0).encode();
        assert_eq!(c[0], opcode::CIRCLE);
        assert_eq!(c[3], 4.0); // radius = d/2
    }

    /// A logical decoded segment, the Rust mirror of what the C++ `build_wire`
    /// reconstructs from the opcode stream. Used only by the round-trip test below
    /// to PIN the wire-format contract the C++ shim relies on (the shim itself is
    /// untestable without the OCCT kernel).
    #[derive(Clone, Debug, PartialEq)]
    enum DecodedSeg {
        Start(Point2),
        Line(Point2),
        Arc { mid: Point2, end: Point2 },
        Spline { through: Vec<Point2> },
        Circle { center: Point2, radius: f64 },
        Close,
    }

    /// Decode a `Sketch::encode()` stream back into logical segments — a small,
    /// independent reader that mirrors the C++ shim's `build_wire` opcode walk. Panics
    /// on a malformed stream (the test asserts the encoder never produces one).
    fn decode_ops(ops: &[f64]) -> Vec<DecodedSeg> {
        let mut out = Vec::new();
        let mut i = 0usize;
        while i < ops.len() {
            let op = ops[i];
            if op == opcode::START {
                out.push(DecodedSeg::Start(p(ops[i + 1], ops[i + 2])));
                i += 3;
            } else if op == opcode::LINE {
                out.push(DecodedSeg::Line(p(ops[i + 1], ops[i + 2])));
                i += 3;
            } else if op == opcode::ARC {
                out.push(DecodedSeg::Arc {
                    mid: p(ops[i + 1], ops[i + 2]),
                    end: p(ops[i + 3], ops[i + 4]),
                });
                i += 5;
            } else if op == opcode::SPLINE {
                let cnt = ops[i + 1] as usize;
                let mut through = Vec::with_capacity(cnt);
                for k in 0..cnt {
                    through.push(p(ops[i + 2 + 2 * k], ops[i + 2 + 2 * k + 1]));
                }
                out.push(DecodedSeg::Spline { through });
                i += 2 + cnt * 2;
            } else if op == opcode::CIRCLE {
                out.push(DecodedSeg::Circle {
                    center: p(ops[i + 1], ops[i + 2]),
                    radius: ops[i + 3],
                });
                i += 4;
            } else if op == opcode::CLOSE {
                out.push(DecodedSeg::Close);
                i += 1;
            } else {
                panic!("unknown opcode {op} at index {i}");
            }
        }
        out
    }

    #[test]
    fn encode_decode_round_trips_a_path_and_a_circle() {
        // A path with start + line + arc + spline must decode back to the same
        // logical segments (this pins the wire contract the C++ build_wire relies on).
        let s = Sketch::path(
            p(0.0, 0.0),
            vec![
                PathSeg::Line(p(10.0, 0.0)),
                PathSeg::Arc {
                    mid: p(12.0, 5.0),
                    end: p(10.0, 10.0),
                },
                PathSeg::Spline {
                    through: vec![p(5.0, 12.0), p(0.0, 10.0)],
                },
            ],
        );
        let decoded = decode_ops(&s.encode());
        assert_eq!(
            decoded,
            vec![
                DecodedSeg::Start(p(0.0, 0.0)),
                DecodedSeg::Line(p(10.0, 0.0)),
                DecodedSeg::Arc {
                    mid: p(12.0, 5.0),
                    end: p(10.0, 10.0),
                },
                DecodedSeg::Spline {
                    through: vec![p(5.0, 12.0), p(0.0, 10.0)],
                },
                DecodedSeg::Close,
            ],
            "the path opcode stream must round-trip to its logical segments"
        );

        // A circle decodes to exactly [Circle] (4 doubles, NO Close).
        let c = Sketch::circle(20.0);
        let dc = decode_ops(&c.encode());
        assert_eq!(
            dc,
            vec![DecodedSeg::Circle {
                center: p(0.0, 0.0),
                radius: 10.0,
            }],
            "a circle stream is exactly [CIRCLE, cx, cy, r] with no CLOSE"
        );
        // And the circle stream is precisely 4 doubles long.
        assert_eq!(c.encode().len(), 4);
    }

    #[test]
    fn non_finite_points_are_rejected() {
        let s = Sketch::path(
            p(0.0, 0.0),
            vec![PathSeg::Line(p(f64::NAN, 0.0)), PathSeg::Line(p(5.0, 5.0))],
        );
        assert!(s.validate().is_err());
    }

    #[test]
    fn assemble_rejects_no_start() {
        // First segment is a Line, not a Start.
        let err = assemble(&[SegmentValue::Line(p(10.0, 0.0))]).unwrap_err();
        assert!(err.contains("begin with start"), "got: {err}");
    }

    #[test]
    fn assemble_rejects_double_start() {
        let err = assemble(&[
            SegmentValue::Start(p(0.0, 0.0)),
            SegmentValue::Line(p(10.0, 0.0)),
            SegmentValue::Start(p(5.0, 5.0)),
        ])
        .unwrap_err();
        assert!(err.contains("only be the first"), "got: {err}");
    }

    #[test]
    fn assemble_rejects_start_only() {
        // A start with no following segment.
        let err = assemble(&[SegmentValue::Start(p(0.0, 0.0))]).unwrap_err();
        assert!(err.contains("at least one segment"), "got: {err}");
    }

    #[test]
    fn assemble_canonicalizes_winding() {
        // A CW triangle: start (0,0) -> (5,8) -> (10,0) -> close. Authored CW
        // (negative signed area); assemble must reverse it to CCW.
        let cw = assemble(&[
            SegmentValue::Start(p(0.0, 0.0)),
            SegmentValue::Line(p(5.0, 8.0)),
            SegmentValue::Line(p(10.0, 0.0)),
        ])
        .unwrap();
        assert!(
            signed_area(&cw.tessellate()) > 0.0,
            "assemble must canonicalize to CCW (positive signed area)"
        );
        // A CCW triangle is left as-is and stays CCW.
        let ccw = assemble(&[
            SegmentValue::Start(p(0.0, 0.0)),
            SegmentValue::Line(p(10.0, 0.0)),
            SegmentValue::Line(p(5.0, 8.0)),
        ])
        .unwrap();
        assert!(signed_area(&ccw.tessellate()) > 0.0);
        // Both enclose the same |area| (40), winding aside.
        assert!((signed_area(&cw.tessellate()).abs() - 40.0).abs() < 1e-9);
        assert!((signed_area(&ccw.tessellate()).abs() - 40.0).abs() < 1e-9);
    }

    #[test]
    fn assemble_rejects_collinear_arc() {
        // start (0,0), arc via (5,0) to (10,0): all three collinear => no circle.
        // This is a HARD error in assemble (not the tessellator's line-fallback).
        let err = assemble(&[
            SegmentValue::Start(p(0.0, 0.0)),
            SegmentValue::Arc {
                mid: p(5.0, 0.0),
                end: p(10.0, 0.0),
            },
            SegmentValue::Line(p(5.0, 8.0)),
        ])
        .unwrap_err();
        assert!(err.contains("collinear"), "got: {err}");
    }

    #[test]
    fn assemble_builds_a_valid_ccw_arc_path() {
        // A real arc (non-collinear via) assembles fine.
        let s = assemble(&[
            SegmentValue::Start(p(10.0, 0.0)),
            SegmentValue::Arc {
                mid: p(7.07, 7.07),
                end: p(0.0, 10.0),
            },
            SegmentValue::Line(p(0.0, 0.0)),
        ])
        .unwrap();
        assert!(s.validate().is_ok());
    }
}
