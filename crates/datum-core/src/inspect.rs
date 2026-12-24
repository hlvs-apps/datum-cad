//! `datum inspect`: what a geometry file (STEP / STL) or a design's built deliverables
//! contain, MEASURED on the exact B-rep — so analysing a supplied part (a tested thread, a
//! customer's bracket) never needs a hand-written OCCT or mesh script.
//!
//! On top of the body table ([`Survey`] per solid) three probes:
//!
//! - **sections** ([`classify_curve`]): the curves where an axis-aligned plane cuts each
//!   body — exact lines and circles as the kernel returns them, every other curve sampled
//!   and fitted (a B-spline section that IS a line or an arc within 0.1 µm says so).
//! - **rays** ([`ray_report`]): where a line enters and leaves each body.
//! - **threads** ([`fit_thread`], [`fit_pair`]): the thread on a body — its axis (the body's
//!   symmetry axis of inertia, or a given one, re-centred on the crest), pitch, major / minor
//!   diameter, flank angles, its hand, and the ISO 68-1 external profile it matches
//!   (nominal size, radial scale, deviation) — then, for every screw and hole of the same
//!   pitch and hand, the radial gaps, the engagement, the flank gap and the axial play with
//!   the screw centred.
//!
//! A thread is read from radial RAYS cast from its axis (the exact face crossings, no
//! mesh): along the axis at one angle for the profile, around it for the centre, and at
//! ±[`HAND_ANGLE`] for the hand (the profile there is shifted forward for a right-hand
//! helix, back for a left-hand one). The
//! profile of an EXTERNAL thread (the axis inside material: a screw, a hole cutter) is the
//! outermost crossing, that of an INTERNAL one (a nut, a threaded hole) the innermost.
//! Every position is fixed by the body's geometry, so the report is deterministic.

/// The face surface kinds of [`Survey::face_kinds`], in OCCT `GeomAbs_SurfaceType` order.
pub const SURFACE_KINDS: [&str; 11] = [
    "plane",
    "cylinder",
    "cone",
    "sphere",
    "torus",
    "bezier",
    "bspline",
    "revolution",
    "extrusion",
    "offset",
    "other",
];

/// What of a body bounds NO volume and so is left out of [`Survey::volume`] (its faces count
/// to the area only) — all zero for a closed body.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct OpenParts {
    /// Shells whose faces do not bound a volume (open, or not coherently oriented).
    pub shells: usize,
    /// Faces outside any shell (a mesh read as loose triangles) that together bound no
    /// volume; 0 when they do.
    pub loose_faces: usize,
    /// Over those: edges used by one face only (unshared — the boundary of an open surface).
    pub free_edges: usize,
    /// Over those: edges used by several faces whose orientations do not cancel (a flipped
    /// face, a non-manifold edge).
    pub unbalanced_edges: usize,
    /// Whether the loose faces close, but run through themselves: some places are in their surface
    /// twice, or in it the wrong way round.
    pub through_itself: bool,
}

impl OpenParts {
    /// Whether nothing was left out (a closed body).
    pub fn is_empty(&self) -> bool {
        self.shells == 0 && self.loose_faces == 0
    }
}

/// What one body is: its mass properties (unit density) and its topology.
#[derive(Clone, Debug, PartialEq)]
pub struct Survey {
    /// Volume (mm³) of the shells (and loose faces) that bound one — 0 when none does;
    /// [`Survey::open`] says what was left out.
    pub volume: f64,
    /// Total face area (mm²).
    pub area: f64,
    /// Volumetric centroid (mm) — the area centroid when the volume is 0, which one that is no
    /// larger than its own error counts as (a flat body).
    pub centroid: [f64; 3],
    /// Principal moments of inertia about the centroid (mm⁵, unit density), ascending.
    pub moments: [f64; 3],
    /// The principal axes, one per moment (unit vectors).
    pub axes: [[f64; 3]; 3],
    /// Tight axis-aligned bounding box: min corner.
    pub bbox_min: [f64; 3],
    /// Tight axis-aligned bounding box: max corner.
    pub bbox_max: [f64; 3],
    /// Number of solids, shells, faces and edges.
    pub solids: usize,
    /// Number of shells.
    pub shells: usize,
    /// Number of faces.
    pub faces: usize,
    /// Number of edges.
    pub edges: usize,
    /// Faces per surface kind ([`SURFACE_KINDS`] order).
    pub face_kinds: [usize; 11],
    /// What bounds no volume and is left out of [`Survey::volume`].
    pub open: OpenParts,
    /// How far [`Survey::volume`] may be off (mm³); infinite where the kernel cannot say.
    pub volume_error: f64,
    /// The same for [`Survey::area`] (mm²).
    pub area_error: f64,
    /// The same for [`Survey::centroid`] (mm).
    pub centroid_error: f64,
    /// The same for [`Survey::moments`] (mm⁵) and every other entry of the inertia.
    pub inertia_error: f64,
}

/// The kernel's type of a section curve.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CurveKind {
    /// A straight segment (its two end points).
    Line,
    /// A circular arc or full circle.
    Circle,
    /// Any other curve (ellipse, B-spline, …), sampled.
    Other,
}

/// One curve of a section: its kernel type, points along it (the two end points for a
/// line, evenly spaced samples otherwise) and, for a circle, its centre and radius.
#[derive(Clone, Debug, PartialEq)]
pub struct SectionCurve {
    /// The kernel's curve type.
    pub kind: CurveKind,
    /// Points on the curve, first to last (mm).
    pub points: Vec<[f64; 3]>,
    /// Centre and radius of a [`CurveKind::Circle`].
    pub circle: Option<([f64; 3], f64)>,
}

/// A section curve in the section plane's own coordinates, classified.
#[derive(Clone, Debug, PartialEq)]
pub enum Planar {
    /// A straight segment from → to.
    Line {
        /// Start point.
        from: [f64; 2],
        /// End point.
        to: [f64; 2],
        /// Whether the kernel returned a line (`false`: a fitted curve).
        exact: bool,
    },
    /// A circular arc (or full circle) about `centre`, from → to.
    Arc {
        /// Centre.
        centre: [f64; 2],
        /// Radius.
        radius: f64,
        /// Start point.
        from: [f64; 2],
        /// End point.
        to: [f64; 2],
        /// Whether the kernel returned a circle (`false`: a fitted curve).
        exact: bool,
    },
    /// Any other curve, as its samples.
    Curve {
        /// The sampled points.
        points: Vec<[f64; 2]>,
    },
}

/// How close (mm) a sampled curve must lie to a line or circle to be reported as one.
pub const FIT_TOLERANCE: f64 = 1e-4;

/// The two in-plane coordinates of a point on the plane normal to `axis` (0/1/2 = X/Y/Z):
/// `x = c` → `(y, z)`, `y = c` → `(x, z)`, `z = c` → `(x, y)`.
pub fn plane_coords(axis: usize, p: [f64; 3]) -> [f64; 2] {
    match axis {
        0 => [p[1], p[2]],
        1 => [p[0], p[2]],
        _ => [p[0], p[1]],
    }
}

/// The names of the two in-plane coordinates of [`plane_coords`].
pub fn plane_axes(axis: usize) -> (&'static str, &'static str) {
    match axis {
        0 => ("y", "z"),
        1 => ("x", "z"),
        _ => ("x", "y"),
    }
}

fn dist_to_line(p: [f64; 2], a: [f64; 2], b: [f64; 2]) -> f64 {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let len = (dx * dx + dy * dy).sqrt();
    if len < 1e-12 {
        return ((p[0] - a[0]).powi(2) + (p[1] - a[1]).powi(2)).sqrt();
    }
    ((p[0] - a[0]) * dy - (p[1] - a[1]) * dx).abs() / len
}

/// Least-squares circle through `pts` (Kåsa fit): `(centre, radius)`, `None` when the
/// points are (nearly) collinear.
fn fit_circle(pts: &[[f64; 2]]) -> Option<([f64; 2], f64)> {
    let n = pts.len() as f64;
    if pts.len() < 3 {
        return None;
    }
    let (mx, my) = (
        pts.iter().map(|p| p[0]).sum::<f64>() / n,
        pts.iter().map(|p| p[1]).sum::<f64>() / n,
    );
    let (mut suu, mut suv, mut svv, mut suuu, mut svvv, mut suvv, mut svuu) =
        (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
    for p in pts {
        let (u, v) = (p[0] - mx, p[1] - my);
        suu += u * u;
        suv += u * v;
        svv += v * v;
        suuu += u * u * u;
        svvv += v * v * v;
        suvv += u * v * v;
        svuu += v * u * u;
    }
    let det = suu * svv - suv * suv;
    if det.abs() < 1e-18 * (suu + svv).powi(2).max(1e-300) {
        return None;
    }
    let (b1, b2) = (0.5 * (suuu + suvv), 0.5 * (svvv + svuu));
    let uc = (b1 * svv - b2 * suv) / det;
    let vc = (b2 * suu - b1 * suv) / det;
    let r = (uc * uc + vc * vc + (suu + svv) / n).sqrt();
    Some(([uc + mx, vc + my], r))
}

/// Classify a section curve in the coordinates of the plane normal to `axis`: an exact
/// kernel line / circle as such, a sampled curve as a line or an arc when every sample
/// lies within [`FIT_TOLERANCE`] of one, else as its samples.
pub fn classify_curve(axis: usize, c: &SectionCurve) -> Planar {
    let pts: Vec<[f64; 2]> = c.points.iter().map(|&p| plane_coords(axis, p)).collect();
    let (first, last) = match (pts.first(), pts.last()) {
        (Some(&f), Some(&l)) => (f, l),
        _ => return Planar::Curve { points: pts },
    };
    match (c.kind, c.circle) {
        (CurveKind::Line, _) => {
            return Planar::Line {
                from: first,
                to: last,
                exact: true,
            }
        }
        (CurveKind::Circle, Some((centre, radius))) => {
            return Planar::Arc {
                centre: plane_coords(axis, centre),
                radius,
                from: first,
                to: last,
                exact: true,
            }
        }
        _ => {}
    }
    if pts.len() >= 2
        && pts
            .iter()
            .all(|&p| dist_to_line(p, first, last) <= FIT_TOLERANCE)
    {
        let chord = ((last[0] - first[0]).powi(2) + (last[1] - first[1]).powi(2)).sqrt();
        if chord > FIT_TOLERANCE {
            return Planar::Line {
                from: first,
                to: last,
                exact: false,
            };
        }
    }
    if let Some((centre, radius)) = fit_circle(&pts) {
        let off = pts
            .iter()
            .map(|p| {
                (((p[0] - centre[0]).powi(2) + (p[1] - centre[1]).powi(2)).sqrt() - radius).abs()
            })
            .fold(0.0, f64::max);
        if off <= FIT_TOLERANCE && radius < 1e6 {
            return Planar::Arc {
                centre,
                radius,
                from: first,
                to: last,
                exact: false,
            };
        }
    }
    Planar::Curve { points: pts }
}

/// Casts rays at ONE body: for each `[ox, oy, oz, dx, dy, dz]` (unit direction) the ray
/// parameters `t >= 0` (mm) of every boundary crossing, in any order. The OCCT backend's
/// `GeometryBackend::ray_hits` on a body, wrapped in a closure.
pub type RayCaster<'a> = dyn FnMut(&[[f64; 6]]) -> Result<Vec<Vec<f64>>, String> + 'a;

/// Where a line meets a body: the ray parameters (mm along the unit direction from the
/// origin, negative behind it) of every boundary crossing, ascending.
pub fn ray_report(
    cast: &mut RayCaster,
    origin: [f64; 3],
    dir: [f64; 3],
) -> Result<Vec<f64>, String> {
    let d = unit_dir(dir)
        .filter(|_| origin.iter().all(|v| v.is_finite()))
        .ok_or_else(|| "the ray needs a finite origin and a non-zero direction".to_string())?;
    // a line is cast as two rays, back and forth, so a body behind the origin shows too
    let hits = cast(&[ray(origin, d), ray(origin, scale(d, -1.0))])?;
    let mut all: Vec<f64> = hits[0].iter().copied().filter(|t| *t >= 0.0).collect();
    all.extend(hits[1].iter().filter(|t| **t > 0.0).map(|t| -t));
    Ok(dedup_sorted(all))
}

/// `d` scaled to unit length without overflow or underflow — divided by its largest
/// component first, so `(1e200, 0, 0)` and `(1e-200, 0, 0)` are both `(1, 0, 0)`; `None` for
/// a zero or non-finite vector.
pub fn unit_dir(d: [f64; 3]) -> Option<[f64; 3]> {
    if d.iter().any(|v| !v.is_finite()) {
        return None;
    }
    let m = d.iter().fold(0.0f64, |m, v| m.max(v.abs()));
    if m <= 0.0 {
        return None;
    }
    let s = d.map(|v| v / m);
    let n = norm(s);
    Some(s.map(|v| v / n))
}

/// What a line through a body is made of, from its boundary hits ([`ray_report`]) and the
/// material state of each STRETCH between two consecutive hits ([`line_material`]).
#[derive(Clone, Debug, PartialEq)]
pub struct LineMaterial {
    /// Per hit (ascending): `true` when the line only TOUCHES the boundary there (a tangency:
    /// the same state on both sides), `false` for a real crossing into or out of material.
    pub touch: Vec<bool>,
    /// The ray-parameter intervals in material, ascending (a touch inside material does not
    /// split one).
    pub spans: Vec<(f64, f64)>,
}

/// The midpoint of every stretch between consecutive hits `ts` (ascending) of the line
/// `origin + t · dir` (`dir` a unit vector) — the points [`line_material`]'s states are
/// classified at.
pub fn stretch_midpoints(origin: [f64; 3], dir: [f64; 3], ts: &[f64]) -> Vec<[f64; 3]> {
    ts.windows(2)
        .map(|w| add(origin, scale(dir, 0.5 * (w[0] + w[1]))))
        .collect()
}

/// The crossings, touches and material spans of a line with boundary hits `ts` (ascending)
/// whose stretch `i` (between `ts[i]` and `ts[i + 1]`) is in material when `inside[i]`;
/// beyond the first and the last hit the line is outside (a body is bounded). A hit with
/// the same state on both sides is a touch — never the start or end of a span, so a line
/// tangent to two lobes of one body reports no material between them. `Err` when `inside`
/// does not hold one state per stretch.
pub fn line_material(ts: &[f64], inside: &[bool]) -> Result<LineMaterial, String> {
    if inside.len() != ts.len().saturating_sub(1) {
        return Err(format!(
            "{} hits need {} stretch states, got {}",
            ts.len(),
            ts.len().saturating_sub(1),
            inside.len()
        ));
    }
    let state_after = |i: usize| inside.get(i).copied().unwrap_or(false);
    let mut touch = Vec::with_capacity(ts.len());
    let mut spans = Vec::new();
    let mut start: Option<f64> = None;
    let mut before = false;
    for (i, &t) in ts.iter().enumerate() {
        let after = state_after(i);
        touch.push(before == after);
        match (before, after) {
            (false, true) => start = Some(t),
            (true, false) => {
                if let Some(s) = start.take() {
                    spans.push((s, t));
                }
            }
            _ => {}
        }
        before = after;
    }
    Ok(LineMaterial { touch, spans })
}

/// The fixed, generic directions of [`inside_by_parity`] (normalized at use): irrational
/// ratios, so no axis, face diagonal or mesh edge of a modelled part lines up with them.
const PARITY_DIRS: [[f64; 3]; 3] = [
    [1.0, 0.618_033_988_749_895, 0.414_213_562_373_095],
    [-0.267_949_192_431_123, 1.0, 0.732_050_807_568_877],
    [0.459_697_694_131_860, -0.302_775_637_731_995, 1.0],
];

/// Whether each of `points` lies inside a CLOSED body (a mesh, which the kernel cannot
/// classify as a solid) by ray PARITY: a ray from inside crosses the boundary an odd number
/// of times. Three fixed, generic directions ([`PARITY_DIRS`]) must agree — a ray grazing an
/// edge would miscount — else the point is undecided and the whole answer an `Err`.
pub fn inside_by_parity(cast: &mut RayCaster, points: &[[f64; 3]]) -> Result<Vec<bool>, String> {
    let dirs = PARITY_DIRS.map(unit);
    let rays: Vec<[f64; 6]> = points
        .iter()
        .flat_map(|&p| dirs.iter().map(move |&d| ray(p, d)))
        .collect();
    let hits = cast(&rays)?;
    if hits.len() != rays.len() {
        return Err("the kernel answered a different number of rays".to_string());
    }
    let mut out = Vec::with_capacity(points.len());
    for (k, per_point) in hits.chunks(dirs.len()).enumerate() {
        let odd: Vec<bool> = per_point
            .iter()
            .map(|h| dedup_sorted(h.iter().copied().filter(|t| *t > 1e-6).collect()).len() % 2 == 1)
            .collect();
        let first = odd.first().copied().unwrap_or(false);
        if odd.iter().any(|&o| o != first) {
            let p = points.get(k).copied().unwrap_or_default();
            return Err(format!(
                "inside / outside at ({:.4}, {:.4}, {:.4}) is undecided (the parity rays \
                 disagree)",
                p[0], p[1], p[2]
            ));
        }
        out.push(first);
    }
    Ok(out)
}

// ---------------------------------------------------------------------------------------
// Threads
// ---------------------------------------------------------------------------------------

/// `H / P` of ISO 68-1: the height of the fundamental 60° triangle per unit pitch.
pub const H_PER_P: f64 = 0.866_025_403_784_438_6;
/// Radial depth of the ISO 68-1 external thread (major to `d3`) per unit pitch: `17 H / 24`.
pub const ISO_DEPTH_PER_P: f64 = 17.0 / 24.0 * H_PER_P;
/// The ISO 261 nominal diameters (mm), M1 to M64: every size of the coarse series (first and
/// second choice, coarse pitches 0.25 … 6 mm — M45 × 4.5, M52 × 5, M56 × 5.5, M60 × 5.5
/// included) plus the third-choice M5.5, M9, M11, M15 and M17.
pub const ISO_261_SIZES: [f64; 42] = [
    1.0, 1.1, 1.2, 1.4, 1.6, 1.8, 2.0, 2.2, 2.5, 3.0, 3.5, 4.0, 4.5, 5.0, 5.5, 6.0, 7.0, 8.0, 9.0,
    10.0, 11.0, 12.0, 14.0, 15.0, 16.0, 17.0, 18.0, 20.0, 22.0, 24.0, 27.0, 30.0, 33.0, 36.0, 39.0,
    42.0, 45.0, 48.0, 52.0, 56.0, 60.0, 64.0,
];
/// Samples per pitch of a measured profile.
pub const PROFILE_BINS: usize = 200;

/// A line in space: a point on it and its unit direction.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Axis {
    /// A point on the axis.
    pub point: [f64; 3],
    /// Unit direction.
    pub dir: [f64; 3],
}

/// The ISO 68-1 external profile a measured thread matches best.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct IsoMatch {
    /// Nominal (major) diameter of the unscaled ISO thread (mm): the ISO 261 size the free
    /// fit lies within 2 % of, else the free fit itself.
    pub nominal: f64,
    /// Whether `nominal` is an ISO 261 size (`scale` = major ÷ nominal).
    pub standard: bool,
    /// The radial scale of the ISO profile (major = scale × nominal).
    pub scale: f64,
    /// The free fit's nominal size: from the crest and the pitch diameter.
    pub fit_nominal: f64,
    /// The free fit's radial scale.
    pub fit_scale: f64,
    /// The measured pitch diameter (mm): where the ridge is half a pitch wide.
    pub pitch_diameter: f64,
    /// RMS radial deviation of the measured profile from the scaled ISO one (mm).
    pub rms: f64,
    /// Largest radial deviation (mm).
    pub max: f64,
}

/// A thread measured on a body.
#[derive(Clone, Debug, PartialEq)]
pub struct ThreadFit {
    /// The thread axis, re-centred on the crest; its point lies at the middle of the
    /// sampled window.
    pub axis: Axis,
    /// `true`: an internal thread (nut, threaded hole) read on the innermost crossing;
    /// `false`: an external one (screw, hole cutter) read on the outermost.
    pub internal: bool,
    /// The sampled axial window, relative to `axis.point` along `axis.dir` (mm).
    pub window: (f64, f64),
    /// Pitch (mm).
    pub pitch: f64,
    /// Major diameter (mm): twice the largest profile radius.
    pub major: f64,
    /// Minor diameter (mm): twice the smallest profile radius.
    pub minor: f64,
    /// Angle of each flank to the plane normal to the axis (deg; 30° for an unscaled ISO
    /// thread), the rising flank first. `Err` (a sentence naming the flank) when the profile
    /// does not resolve a flank (a square thread's step): not measured, never a NaN.
    pub flanks: Result<(f64, f64), String>,
    /// How far the crest radius varies around the axis after centring (mm, max − min).
    pub roundness: f64,
    /// The matching ISO 68-1 profile.
    pub iso: IsoMatch,
    /// One pitch of the profile radius, [`PROFILE_BINS`] samples (mean over the sampled
    /// pitches), sample `b` at `window.0 + b × pitch / PROFILE_BINS` (mod pitch).
    pub profile: Vec<f64>,
    /// The hand of the helix, read from the axial shift of the profile on rays turned
    /// ±[`HAND_ANGLE`] about the axis; `None` when the shift does not tell (annular
    /// grooves, six or more starts, a profile that differs around the axis).
    pub hand: Option<Hand>,
}

/// Why [`fit_thread`] measured no thread.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ThreadMiss {
    /// The body carries no measurable thread (a sentence: the report's `thread: none — …`).
    NoThread(String),
    /// The measurement itself failed — a kernel ray query answered an error: a requested
    /// measurement that failed (`E0792` in `datum inspect`), not a body without a thread.
    Failed(String),
}

/// Which way a thread's helix winds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Hand {
    /// Right-hand (the common thread): in a right-handed frame along the axis the helix
    /// advances `+z` as it turns counter-clockwise; screwed in clockwise.
    Right,
    /// Left-hand: the mirror image; screwed in counter-clockwise.
    Left,
}

impl Hand {
    /// `right-hand` / `left-hand`.
    pub fn name(self) -> &'static str {
        match self {
            Hand::Right => "right-hand",
            Hand::Left => "left-hand",
        }
    }
}

/// The ray angle (rad) either side of the profile's ray at which the hand is read. A ray
/// turned by `θ` about the axis sees the profile shifted along it by `lead × θ / 2π`
/// (forward for a right-hand helix): at 30° that is `P/12` for a single start and stays
/// inside half a pitch up to five starts, so its sign is the hand.
pub const HAND_ANGLE: f64 = std::f64::consts::PI / 6.0;

/// A screw measured in a hole of the same pitch (coaxial), centred axially.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PairFit {
    /// Smallest distance between the two profiles in the axial section, the screw centred
    /// (mm): the flank gap.
    pub flank_gap: f64,
    /// How far the screw can slide along the axis without touching (mm).
    pub axial_play: f64,
    /// Radial overlap of the screw's crest past the hole's minor radius (mm): how deep the
    /// threads engage.
    pub engagement: f64,
    /// Radial gap between the screw's crest and the hole's root (mm).
    pub crest_gap: f64,
    /// Radial gap between the hole's minor bore and the screw's root (mm).
    pub root_gap: f64,
}

fn ray(o: [f64; 3], d: [f64; 3]) -> [f64; 6] {
    [o[0], o[1], o[2], d[0], d[1], d[2]]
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
fn scale(a: [f64; 3], k: f64) -> [f64; 3] {
    [a[0] * k, a[1] * k, a[2] * k]
}
fn add(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn unit(a: [f64; 3]) -> [f64; 3] {
    scale(a, 1.0 / norm(a))
}

/// Sort and merge crossings closer than 1e-6 mm (a ray through an edge meets both faces).
fn dedup_sorted(mut v: Vec<f64>) -> Vec<f64> {
    v.retain(|t| t.is_finite());
    v.sort_by(f64::total_cmp);
    let mut out: Vec<f64> = Vec::with_capacity(v.len());
    for t in v {
        if out.last().is_none_or(|&l| t - l > 1e-6) {
            out.push(t);
        }
    }
    out
}

/// Flip `d` so its largest component is positive; snap it onto a coordinate axis when it
/// is within 1e-9 of one (a deterministic, readable axis).
fn canonical_dir(d: [f64; 3]) -> [f64; 3] {
    let d = unit(d);
    let (mut big, mut idx) = (0.0, 0);
    for (i, v) in d.iter().enumerate() {
        if v.abs() > big {
            big = v.abs();
            idx = i;
        }
    }
    let d = if d[idx] < 0.0 { scale(d, -1.0) } else { d };
    if 1.0 - d[idx] < 1e-9 {
        let mut e = [0.0; 3];
        e[idx] = 1.0;
        return e;
    }
    d
}

/// The body's symmetry axis of inertia: the principal axis whose moment differs from the
/// two (nearly equal) others, through the centroid. `Err` when no two moments agree within
/// 5 % (no rotational symmetry), all three do (a sphere-like body: no unique axis), or the
/// kernel does not know them to a part in a million of the two.
pub fn symmetry_axis(s: &Survey) -> Result<Axis, String> {
    let m = s.moments;
    // (Ascending: the middle one is always one of the two.)
    if s.inertia_error.is_nan() || s.inertia_error > 1e-6 * m[1] {
        return Err(
            "no axis: the body's inertia could not be measured closely enough; give --axis"
                .to_string(),
        );
    }
    let rel = |a: f64, b: f64| (a - b).abs() / a.abs().max(b.abs()).max(1e-300);
    let pairs = [(0usize, 1usize, 2usize), (1, 2, 0), (0, 2, 1)];
    let (i, j, k) = pairs
        .iter()
        .copied()
        .min_by(|a, b| rel(m[a.0], m[a.1]).total_cmp(&rel(m[b.0], m[b.1])))
        .unwrap_or((0, 1, 2));
    if rel(m[i], m[j]) > 0.05 {
        return Err(format!(
            "no rotational axis (principal moments {:.4e} {:.4e} {:.4e}); give --axis",
            m[0], m[1], m[2]
        ));
    }
    if rel(m[k], m[i]) < 0.05 && rel(m[k], m[j]) < 0.05 {
        return Err("no unique axis (all three principal moments agree); give --axis".to_string());
    }
    Ok(Axis {
        point: s.centroid,
        dir: canonical_dir(s.axes[k]),
    })
}

/// Unit vectors `(ex, ey)` completing `u` to a right-handed frame, `ex` normal to the
/// coordinate axis least aligned with `u` (deterministic).
fn transverse(u: [f64; 3]) -> ([f64; 3], [f64; 3]) {
    let mut least = 0;
    for i in 1..3 {
        if u[i].abs() < u[least].abs() {
            least = i;
        }
    }
    let mut e = [0.0; 3];
    e[least] = 1.0;
    let ex = unit(cross(e, u));
    let ey = cross(u, ex);
    (ex, ey)
}

/// The rays per kernel call (keeps each FFI batch bounded).
const RAY_BATCH: usize = 4096;

/// Why a measured profile is no thread: some phase of it saw no surface.
const GAPS: &str = "the profile has gaps (rays that meet nothing)";

struct Prober<'a, 'b> {
    cast: &'a mut RayCaster<'b>,
    internal: bool,
    rays_cast: usize,
}

impl Prober<'_, '_> {
    /// The crossings (merged, `t >= 0`) of the rays along `d` from `o + z u`, `z` in `a`. A
    /// kernel that fails (or answers another number of rays) is [`ThreadMiss::Failed`].
    fn hits(
        &mut self,
        o: [f64; 3],
        u: [f64; 3],
        d: [f64; 3],
        a: &[f64],
    ) -> Result<Vec<Vec<f64>>, ThreadMiss> {
        let mut out = Vec::with_capacity(a.len());
        for chunk in a.chunks(RAY_BATCH) {
            let rays: Vec<[f64; 6]> = chunk.iter().map(|&z| ray(add(o, scale(u, z)), d)).collect();
            let hits = (self.cast)(&rays).map_err(ThreadMiss::Failed)?;
            if hits.len() != rays.len() {
                return Err(ThreadMiss::Failed(
                    "the kernel answered a different number of rays".to_string(),
                ));
            }
            self.rays_cast += rays.len();
            out.extend(
                hits.into_iter()
                    .map(|hs| dedup_sorted(hs.into_iter().filter(|t| *t >= 0.0).collect())),
            );
        }
        Ok(out)
    }

    /// The profile radius at axial positions `a` (relative to `o` along `u`) on the rays
    /// of direction `d` (unit, normal to `u`): the outermost crossing (external) or the
    /// innermost (internal); `None` where a ray meets nothing.
    fn radii(
        &mut self,
        o: [f64; 3],
        u: [f64; 3],
        d: [f64; 3],
        a: &[f64],
    ) -> Result<Vec<Option<f64>>, ThreadMiss> {
        let internal = self.internal;
        Ok(self
            .hits(o, u, d, a)?
            .into_iter()
            .map(|hs| {
                if internal {
                    hs.first().copied()
                } else {
                    hs.last().copied()
                }
            })
            .collect())
    }
}

fn median(v: &mut [f64]) -> f64 {
    v.sort_by(f64::total_cmp);
    v[v.len() / 2]
}

fn percentile(v: &[f64], q: f64) -> f64 {
    let mut s: Vec<f64> = v.to_vec();
    s.sort_by(f64::total_cmp);
    s[((s.len() - 1) as f64 * q).round() as usize]
}

/// The radius of the UNSCALED ISO 68-1 external thread (nominal `d`, pitch `p`) at axial
/// offset `s` from the middle of a groove (root bottom): the root arc of radius `H/6`
/// tangent to the 60° flanks, the flanks, the crest flat `P/8` on `d/2`.
pub fn iso_radius(d: f64, p: f64, s: f64) -> f64 {
    let h = H_PER_P * p;
    let s = (s / p - (s / p).round()).abs() * p; // fold into [0, p/2]
    let tangent = d / 2.0 - 5.0 * h / 8.0;
    if s <= p / 8.0 {
        let rad = h / 6.0;
        let centre = d / 2.0 - 13.0 * h / 24.0;
        centre - (rad * rad - s * s).max(0.0).sqrt()
    } else if s <= 7.0 * p / 16.0 {
        tangent + (s - p / 8.0) / (30f64).to_radians().tan()
    } else {
        d / 2.0
    }
}

/// Linear interpolation of a periodic sampled profile (`v.len()` samples per `period`).
fn periodic(v: &[f64], period: f64, z: f64) -> f64 {
    let n = v.len();
    let x = (z / period).rem_euclid(1.0) * n as f64;
    let i = (x.floor() as usize) % n;
    let f = x - x.floor();
    v[i] * (1.0 - f) + v[(i + 1) % n] * f
}

/// The axial width (mm) of the part of one measured pitch `prof` that lies beyond radius
/// `rho` (the ridge at that radius), linear between the samples.
fn ridge_width(prof: &[f64], pitch: f64, rho: f64) -> f64 {
    let n = prof.len();
    let dz = pitch / n as f64;
    let mut w = 0.0;
    for b in 0..n {
        let (r0, r1) = (prof[b], prof[(b + 1) % n]);
        if r0 > rho && r1 > rho {
            w += dz;
        } else if r0 > rho || r1 > rho {
            w += dz * (r0.max(r1) - rho) / (r0 - r1).abs();
        }
    }
    w
}

/// The ISO 68-1 external profile matching one measured pitch `prof` (of an external or
/// internal thread). The radial scale `k` comes from the crest and the PITCH DIAMETER — the
/// radius where the ridge is exactly half a pitch wide, `k (d/2 − 3H/8)` on a radially
/// scaled ISO thread — so it rests on the crest and the straight flanks only, never on the
/// root rounding (which differs between CAD exports by a few µm). The phase is then searched
/// over the whole pitch (a flat root has no single deepest sample) and the deviation from the
/// scaled ISO profile reported.
pub fn iso_match(prof: &[f64], pitch: f64) -> IsoMatch {
    let rmax = prof.iter().copied().fold(f64::MIN, f64::max);
    let rmin = prof.iter().copied().fold(f64::MAX, f64::min);
    let n = prof.len();
    // the pitch radius: ridge_width falls from `pitch` at rmin to 0 at rmax
    let (mut lo, mut hi) = (rmin, rmax);
    for _ in 0..80 {
        let m = 0.5 * (lo + hi);
        if ridge_width(prof, pitch, m) > 0.5 * pitch {
            lo = m;
        } else {
            hi = m;
        }
    }
    let pitch_radius = 0.5 * (lo + hi);
    let fit_scale = (rmax - pitch_radius) / (3.0 * H_PER_P * pitch / 8.0);
    let fit_nominal = 2.0 * rmax / fit_scale;
    // A CAD body a few µm off the ISO flanks moves the free fit by tenths of a percent
    // (1 µm on the pitch radius of an M5 is 0.4 % of scale): a fit within 2 % of an ISO 261
    // size is reported as that size, scaled by major ÷ nominal.
    let standard = ISO_261_SIZES
        .iter()
        .copied()
        .min_by(|a, b| (a - fit_nominal).abs().total_cmp(&(b - fit_nominal).abs()))
        .filter(|s| (s - fit_nominal).abs() <= 0.02 * s);
    let nominal = standard.unwrap_or(fit_nominal);
    let k = 2.0 * rmax / nominal;
    // the deviation (rms, max) with the groove middle at `bin` (a fractional sample index)
    let deviation = |bin: f64| -> (f64, f64) {
        let phase = bin * pitch / n as f64;
        let (mut sq, mut mx) = (0.0, 0.0f64);
        for (b, &r) in prof.iter().enumerate() {
            let z = b as f64 * pitch / n as f64;
            let dev = (r - k * iso_radius(nominal, pitch, z - phase)).abs();
            sq += dev * dev;
            mx = mx.max(dev);
        }
        ((sq / n as f64).sqrt(), mx)
    };
    // the best phase: every sample first — never only near the deepest one, which on a flat
    // root (a plateau of equally deep samples) can lie anywhere on it — then 1/50 of a
    // sample within two samples of the best (the first best on a tie: deterministic)
    let mut coarse = (f64::MAX, 0usize);
    for b in 0..n {
        let rms = deviation(b as f64).0;
        if rms < coarse.0 {
            coarse = (rms, b);
        }
    }
    let mut best = (f64::MAX, 0.0);
    for step in -100..=100 {
        let (rms, mx) = deviation(coarse.1 as f64 + f64::from(step) / 50.0);
        if rms < best.0 {
            best = (rms, mx);
        }
    }
    IsoMatch {
        nominal,
        standard: standard.is_some(),
        scale: k,
        fit_nominal,
        fit_scale,
        pitch_diameter: 2.0 * pitch_radius,
        rms: best.0,
        max: best.1,
    }
}

/// The flank angles (deg, to the plane normal to the axis) of one measured pitch: a line
/// fitted to each flank between 20 % and 80 % of the depth, the rising flank first. `Err`
/// names a flank with fewer than two samples there (steeper than the samples resolve) or
/// whose samples give no line.
fn flank_angles(prof: &[f64], pitch: f64) -> Result<(f64, f64), String> {
    let n = prof.len();
    let rmax = prof.iter().copied().fold(f64::MIN, f64::max);
    let rmin = prof.iter().copied().fold(f64::MAX, f64::min);
    let (lo, hi) = (rmin + 0.2 * (rmax - rmin), rmin + 0.8 * (rmax - rmin));
    let dz = pitch / n as f64;
    // start the walk at the deepest sample so neither flank wraps around the end
    let start = (0..n)
        .min_by(|&a, &b| prof[a].total_cmp(&prof[b]))
        .unwrap_or(0);
    let mut rising: Vec<(f64, f64)> = Vec::new();
    let mut falling: Vec<(f64, f64)> = Vec::new();
    for i in 0..n {
        let b = (start + i) % n;
        let r = prof[b];
        if r <= lo || r >= hi {
            continue;
        }
        let z = (start + i) as f64 * dz;
        let slope = prof[(b + 1) % n] - prof[(b + n - 1) % n];
        if slope > 0.0 {
            rising.push((r, z));
        } else if slope < 0.0 {
            falling.push((r, z));
        }
    }
    let angle = |pts: &[(f64, f64)], which: &str| -> Result<f64, String> {
        if pts.len() < 2 {
            return Err(format!(
                "the {which} flank has {} between 20 % and 80 % of the depth (steeper than \
                 {n} samples per pitch resolve)",
                match pts.len() {
                    1 => "1 sample".to_string(),
                    k => format!("{k} samples"),
                }
            ));
        }
        let m = pts.len() as f64;
        let (mr, mz) = (
            pts.iter().map(|p| p.0).sum::<f64>() / m,
            pts.iter().map(|p| p.1).sum::<f64>() / m,
        );
        let (mut srr, mut srz) = (0.0, 0.0);
        for &(r, z) in pts {
            srr += (r - mr) * (r - mr);
            srz += (r - mr) * (z - mz);
        }
        let deg = (srz / srr).abs().atan().to_degrees();
        if deg.is_finite() {
            Ok(deg)
        } else {
            Err(format!("the {which} flank's samples give no line"))
        }
    };
    Ok((angle(&rising, "rising")?, angle(&falling, "falling")?))
}

/// Measure the thread on body `h`. `axis` (else the body's symmetry axis of inertia) gives
/// its direction and an approximate position; the position is re-centred on the crest.
/// The sampled window is the middle half of the body's extent along the axis (at most
/// 16 mm), clear of chamfered ends and heads. `Err`: [`ThreadMiss::NoThread`] (a sentence)
/// when the body carries no measurable thread, [`ThreadMiss::Failed`] when a kernel ray query
/// fails. A flank the profile does not resolve leaves the fit with [`ThreadFit::flanks`] `Err`.
pub fn fit_thread(
    cast: &mut RayCaster,
    survey: &Survey,
    axis: Option<Axis>,
) -> Result<(ThreadFit, usize), ThreadMiss> {
    let ax = match axis {
        Some(a) => {
            if norm(a.dir).is_nan() || norm(a.dir) <= 1e-12 {
                return Err(ThreadMiss::NoThread(
                    "the axis direction is zero".to_string(),
                ));
            }
            Axis {
                point: a.point,
                dir: unit(a.dir),
            }
        }
        None => symmetry_axis(survey).map_err(ThreadMiss::NoThread)?,
    };
    let mut u = ax.dir;
    let (mut ex, mut ey) = transverse(u);
    // the body's extent along the axis, from its box corners
    let (bmin, bmax) = (survey.bbox_min, survey.bbox_max);
    let (mut a0, mut a1) = (f64::MAX, f64::MIN);
    for c in 0..8 {
        let corner = [
            if c & 1 == 0 { bmin[0] } else { bmax[0] },
            if c & 2 == 0 { bmin[1] } else { bmax[1] },
            if c & 4 == 0 { bmin[2] } else { bmax[2] },
        ];
        let t = dot(sub(corner, ax.point), u);
        a0 = a0.min(t);
        a1 = a1.max(t);
    }
    let len = a1 - a0;
    if len.is_nan() || len <= 0.0 {
        return Err(ThreadMiss::NoThread(
            "the body has no extent along the axis".to_string(),
        ));
    }
    let mut pr = Prober {
        cast,
        internal: false,
        rays_cast: 0,
    };
    let base = ax.point;
    // external (axis inside material: an odd number of crossings) or internal
    let probe: Vec<f64> = (0..16)
        .map(|i| a0 + len * (0.1 + 0.8 * (f64::from(i) + 0.5) / 16.0))
        .collect();
    let counts: Vec<usize> = pr.hits(base, u, ex, &probe)?.iter().map(Vec::len).collect();
    let odd = counts.iter().filter(|&&c| c % 2 == 1).count();
    let none = counts.iter().filter(|&&c| c == 0).count();
    if none == counts.len() {
        return Err(ThreadMiss::NoThread(
            "no surface around the axis (is the axis outside the body?)".to_string(),
        ));
    }
    pr.internal = odd * 2 < counts.len();

    // where the thread is: the whole length scanned along one ray, the longest run of
    // evenly spaced profile peaks and valleys (a screw's head, shoulder and run-out are not
    // part of it), measured inside that run (at most 16 mm of it)
    let n_scan = ((len / 0.04) as usize).clamp(400, 1500);
    let scan: Vec<f64> = (0..n_scan)
        .map(|i| a0 + len * (0.005 + 0.99 * i as f64 / (n_scan - 1) as f64))
        .collect();
    let rs = pr.radii(base, u, ex, &scan)?;
    let (t0, t1) = thread_run(&scan, &rs, pr.internal).map_err(ThreadMiss::NoThread)?;
    let half = (0.5 * (t1 - t0)).min(8.0);
    let mut o = add(base, scale(u, 0.5 * (t0 + t1)));
    let (w0, w1) = (-half, half);

    // a first pitch along one ray (on the approximate axis)
    let n0 = 400;
    let zs: Vec<f64> = (0..n0)
        .map(|i| w0 + (w1 - w0) * i as f64 / (n0 - 1) as f64)
        .collect();
    let rs = pr.radii(o, u, ex, &zs)?;
    let p0 = pitch_of(&zs, &rs, pr.internal, w1 - w0).map_err(ThreadMiss::NoThread)?;

    // centre on the crest: the crest / root radius at 8 angles around the axis, fitted to
    // R + e·d, at two stations along it (position AND direction: a helical body's axis of
    // inertia is tilted a little off its thread axis) — or one when the window is short
    let stations: Vec<f64> = if (w1 - w0) - p0 >= 2.0 * p0 {
        vec![w0 + 0.5 * p0, w1 - 0.5 * p0]
    } else {
        vec![0.0]
    };
    let mut roundness = 0.0f64;
    for _ in 0..3 {
        let mut moved = 0.0f64;
        let mut centres: Vec<[f64; 3]> = Vec::new();
        roundness = 0.0;
        for &at in &stations {
            let za: Vec<f64> = (0..=40)
                .map(|i| at - 0.5 * p0 + p0 * f64::from(i) / 40.0)
                .collect();
            let mut crest = [0.0f64; 8];
            let mut root = [0.0f64; 8];
            for j in 0..8 {
                let th = f64::from(j as u8) * std::f64::consts::PI / 4.0;
                let d = add(scale(ex, th.cos()), scale(ey, th.sin()));
                let v: Vec<f64> = pr.radii(o, u, d, &za)?.into_iter().flatten().collect();
                if v.is_empty() {
                    return Err(ThreadMiss::NoThread(
                        "a ray around the axis meets nothing".to_string(),
                    ));
                }
                crest[j] = v.iter().copied().fold(f64::MIN, f64::max);
                root[j] = v.iter().copied().fold(f64::MAX, f64::min);
            }
            let (mut cx, mut cy) = (0.0, 0.0);
            for j in 0..8 {
                let th = f64::from(j as u8) * std::f64::consts::PI / 4.0;
                let w = 0.5 * (crest[j] + root[j]);
                cx += w * th.cos() / 4.0;
                cy += w * th.sin() / 4.0;
            }
            let shift = add(scale(ex, cx), scale(ey, cy));
            moved = moved.max(norm(shift));
            let lo = crest.iter().copied().fold(f64::MAX, f64::min);
            let hi = crest.iter().copied().fold(f64::MIN, f64::max);
            roundness = roundness.max(hi - lo);
            centres.push(add(add(o, scale(u, at)), shift));
        }
        if let [q0, q1] = centres[..] {
            // the axis through both centres, its point at the window's middle
            u = unit(sub(q1, q0));
            o = scale(add(q0, q1), 0.5);
            (ex, ey) = transverse(u);
        } else {
            o = centres[0];
        }
        if moved < 5e-5 {
            break;
        }
    }

    // the profile on the centred axis: whole pitches at PROFILE_BINS samples each; the
    // pitch measured again there, each sample binned by its phase and averaged
    let pitches = (((w1 - w0) / p0).floor() as usize).clamp(1, 6);
    let start = -0.5 * pitches as f64 * p0;
    let count = pitches * PROFILE_BINS;
    let za: Vec<f64> = (0..count)
        .map(|i| start + i as f64 * p0 / PROFILE_BINS as f64)
        .collect();
    let r = pr.radii(o, u, ex, &za)?;
    let pitch = if pitches >= 2 {
        pitch_of(&za, &r, pr.internal, pitches as f64 * p0).map_err(ThreadMiss::NoThread)?
    } else {
        p0
    };
    let mut sum = vec![0.0; PROFILE_BINS];
    let mut num = vec![0usize; PROFILE_BINS];
    for (z, v) in za.iter().zip(&r) {
        if let Some(v) = v {
            let b = (((z - start) / pitch).rem_euclid(1.0) * PROFILE_BINS as f64) as usize;
            sum[b.min(PROFILE_BINS - 1)] += v;
            num[b.min(PROFILE_BINS - 1)] += 1;
        }
    }
    if num.iter().filter(|&&n| n > 0).count() * 10 < PROFILE_BINS * 9 {
        return Err(ThreadMiss::NoThread(GAPS.to_string()));
    }
    // a phase no sample fell into: the mean of its nearest filled neighbours
    let mut profile: Vec<f64> = vec![0.0; PROFILE_BINS];
    for b in 0..PROFILE_BINS {
        profile[b] = if num[b] > 0 {
            sum[b] / num[b] as f64
        } else {
            let find = |step: isize| {
                (1..PROFILE_BINS as isize)
                    .map(|k| (b as isize + step * k).rem_euclid(PROFILE_BINS as isize) as usize)
                    .find(|&c| num[c] > 0)
                    .map(|c| sum[c] / num[c] as f64)
            };
            match (find(-1), find(1)) {
                (Some(x), Some(y)) => 0.5 * (x + y),
                _ => return Err(ThreadMiss::NoThread(GAPS.to_string())),
            }
        };
    }
    let rmax = profile.iter().copied().fold(f64::MIN, f64::max);
    let rmin = profile.iter().copied().fold(f64::MAX, f64::min);
    let iso = iso_match(&profile, pitch);
    let flanks = flank_angles(&profile, pitch);
    // the hand: the same profile on rays turned ±HAND_ANGLE about the axis (two pitches each)
    let zh: Vec<f64> = za[..pitches.min(2) * PROFILE_BINS].to_vec();
    let mut shifts = [0.0f64; 2];
    let mut readable = true;
    for (slot, sign) in [(0usize, 1.0f64), (1, -1.0)] {
        let d = add(
            scale(ex, HAND_ANGLE.cos()),
            scale(ey, sign * HAND_ANGLE.sin()),
        );
        let r = pr.radii(o, u, d, &zh)?;
        match profile_shift(&profile, &zh, &r, start, pitch, rmax - rmin) {
            Some(s) => shifts[slot] = s,
            None => readable = false,
        }
    }
    let hand = if readable {
        hand_from_shifts(shifts[0], shifts[1], pitch)
    } else {
        None
    };
    Ok((
        ThreadFit {
            axis: Axis {
                point: o,
                dir: canonical_dir(u),
            },
            internal: pr.internal,
            window: (start, start + pitches as f64 * p0),
            pitch,
            major: 2.0 * rmax,
            minor: 2.0 * rmin,
            flanks,
            roundness,
            iso,
            profile,
            hand,
        },
        pr.rays_cast,
    ))
}

/// The axial shift (mm, in `(-pitch/2, pitch/2]`) of a profile read at positions `zs`
/// (radii `rs`, binned by phase like [`ThreadFit::profile`] from `start`) against the
/// reference `profile`: the circular shift with the least squared difference, refined
/// between bins by a parabola. `None` when too few bins are filled or the best match still
/// differs by more than a tenth of the profile's depth `amp` (not the same profile).
fn profile_shift(
    profile: &[f64],
    zs: &[f64],
    rs: &[Option<f64>],
    start: f64,
    pitch: f64,
    amp: f64,
) -> Option<f64> {
    let n = PROFILE_BINS;
    let mut sum = vec![0.0; n];
    let mut num = vec![0usize; n];
    for (z, v) in zs.iter().zip(rs) {
        if let Some(v) = v {
            let b = (((z - start) / pitch).rem_euclid(1.0) * n as f64) as usize;
            sum[b.min(n - 1)] += v;
            num[b.min(n - 1)] += 1;
        }
    }
    let filled: Vec<(usize, f64)> = (0..n)
        .filter(|&b| num[b] > 0)
        .map(|b| (b, sum[b] / num[b] as f64))
        .collect();
    if filled.len() * 10 < n * 9 || profile.len() != n || amp.is_nan() || amp <= 0.0 {
        return None;
    }
    // q[b] = profile[b - k]: the read profile is the reference moved k bins along the axis
    let costs: Vec<f64> = (0..n)
        .map(|k| {
            filled
                .iter()
                .map(|&(b, q)| (q - profile[(b + n - k) % n]).powi(2))
                .sum::<f64>()
                / filled.len() as f64
        })
        .collect();
    let mut k = 0;
    for (i, &c) in costs.iter().enumerate() {
        if c < costs[k] {
            k = i;
        }
    }
    if costs[k].sqrt() > 0.1 * amp {
        return None;
    }
    let (cm, c0, cp) = (costs[(k + n - 1) % n], costs[k], costs[(k + 1) % n]);
    let den = cm - 2.0 * c0 + cp;
    let frac = if den > 0.0 {
        (0.5 * (cm - cp) / den).clamp(-0.5, 0.5)
    } else {
        0.0
    };
    let s = (k as f64 + frac) * pitch / n as f64;
    Some(if s > 0.5 * pitch { s - pitch } else { s })
}

/// The hand from the profile's axial shifts on the rays turned `+θ` (`plus`) and `-θ`
/// (`minus`) about the axis ([`HAND_ANGLE`]): a right-hand helix moves it forward at `+θ`
/// and back at `-θ`, a left-hand one the other way. Both shifts must be clearly opposite —
/// beyond a quarter of a single start's `P/12` — else `None`.
fn hand_from_shifts(plus: f64, minus: f64, pitch: f64) -> Option<Hand> {
    let t = pitch / 48.0;
    if plus > t && minus < -t {
        Some(Hand::Right)
    } else if plus < -t && minus > t {
        Some(Hand::Left)
    } else {
        None
    }
}

/// The axial range `(from, to)` of the thread on a profile scanned at positions `zs`: the
/// longest run of profile extrema (peaks and valleys) whose spacings all lie within 35 % of
/// the run's median spacing, at least two turns (four extrema), shrunk by one spacing at
/// each end (off the run-out). `Err` for a profile with no such run.
fn thread_run(zs: &[f64], rs: &[Option<f64>], internal: bool) -> Result<(f64, f64), String> {
    let pts: Vec<(f64, f64)> = zs
        .iter()
        .zip(rs)
        .filter_map(|(&z, r)| r.map(|r| (z, r)))
        .collect();
    if pts.len() < 8 {
        return Err("the rays from the axis miss the body over much of its length".to_string());
    }
    let (lo, hi) = pts
        .iter()
        .fold((f64::MAX, f64::MIN), |(a, b), p| (a.min(p.1), b.max(p.1)));
    if hi - lo < 1e-3 {
        return Err(format!(
            "the radius does not vary along the axis (a plain {} of Ø{:.4})",
            if internal { "bore" } else { "cylinder" },
            2.0 * hi
        ));
    }
    // extrema: where the (non-zero) slope changes sign; a flat between keeps the last slope
    let mut ext: Vec<f64> = Vec::new();
    let mut last = 0.0f64;
    let mut last_z = pts[0].0;
    for w in pts.windows(2) {
        let d = w[1].1 - w[0].1;
        if d.abs() < 1e-7 {
            continue;
        }
        if last != 0.0 && d.signum() != last.signum() {
            // the turn lies between the last sloped sample and this one
            ext.push(0.5 * (last_z + w[0].0));
        }
        last = d;
        last_z = w[1].0;
    }
    if ext.len() < 4 {
        return Err("less than two turns of a thread along the body".to_string());
    }
    let gaps: Vec<f64> = ext.windows(2).map(|w| w[1] - w[0]).collect();
    // the longest run of gaps i..j (inclusive) that all lie within 35 % of their median
    let mut best: Option<(usize, usize)> = None;
    for i in 0..gaps.len() {
        for j in i..gaps.len() {
            if let Some((bi, bj)) = best {
                if j - i <= bj - bi {
                    continue;
                }
            }
            let mut g: Vec<f64> = gaps[i..=j].to_vec();
            let m = median(&mut g);
            if gaps[i..=j].iter().all(|x| (x - m).abs() <= 0.35 * m) {
                best = Some((i, j));
            }
        }
    }
    let (i, j) = best.ok_or_else(|| "the profile is not periodic along the axis".to_string())?;
    if j - i + 2 < 4 {
        return Err("less than two turns of a thread along the body".to_string());
    }
    let mut g: Vec<f64> = gaps[i..=j].to_vec();
    let spacing = median(&mut g);
    let (from, to) = (ext[i] + spacing, ext[j + 1] - spacing);
    if to - from < 2.0 * spacing {
        return Err("less than two turns of a thread along the body".to_string());
    }
    Ok((from, to))
}

/// The pitch of a profile sampled at axial positions `zs` (ascending) over a window of
/// `span` mm: the least-squares spacing of the rising crossings of its mid radius. `Err`
/// for a body that is no thread (a constant radius, less than one turn, uneven spacing).
fn pitch_of(zs: &[f64], rs: &[Option<f64>], internal: bool, span: f64) -> Result<f64, String> {
    let valid: Vec<f64> = rs.iter().flatten().copied().collect();
    if valid.len() * 5 < rs.len() * 4 {
        return Err("the rays from the axis miss the body over much of its length".to_string());
    }
    let (rlo, rhi) = (percentile(&valid, 0.05), percentile(&valid, 0.95));
    if rhi - rlo < 1e-3 {
        return Err(format!(
            "the radius does not vary along the axis (a plain {} of Ø{:.4})",
            if internal { "bore" } else { "cylinder" },
            2.0 * rhi
        ));
    }
    let level = 0.5 * (rlo + rhi);
    let mut ups: Vec<f64> = Vec::new();
    for i in 0..zs.len().saturating_sub(1) {
        if let (Some(r0), Some(r1)) = (rs[i], rs[i + 1]) {
            if r0 < level && r1 >= level {
                ups.push(zs[i] + (level - r0) / (r1 - r0) * (zs[i + 1] - zs[i]));
            }
        }
    }
    if ups.len() < 2 {
        return Err(format!(
            "less than one turn in the sampled window ({span:.3} mm)"
        ));
    }
    let mut diffs: Vec<f64> = ups.windows(2).map(|w| w[1] - w[0]).collect();
    let p0 = median(&mut diffs.clone());
    if diffs.iter().any(|d| (d - p0).abs() > 0.15 * p0) {
        diffs.sort_by(f64::total_cmp);
        return Err(format!(
            "the profile is not periodic along the axis (crest spacing {:.4}..{:.4} mm)",
            diffs[0],
            diffs[diffs.len() - 1]
        ));
    }
    // least squares z_k = z0 + k P over the crossing numbers
    let ks: Vec<f64> = ups.iter().map(|z| ((z - ups[0]) / p0).round()).collect();
    let m = ks.len() as f64;
    let (mk, mz) = (ks.iter().sum::<f64>() / m, ups.iter().sum::<f64>() / m);
    let (mut skk, mut skz) = (0.0, 0.0);
    for (k, z) in ks.iter().zip(&ups) {
        skk += (k - mk) * (k - mk);
        skz += (k - mk) * (z - mz);
    }
    Ok(skz / skk)
}

/// How much larger (mm) a hole's crest and root diameters must measure than a screw's for
/// the two to be a pair: two copies of one body differ only by measurement noise.
pub const PAIR_MARGIN: f64 = 1e-3;

/// Whether `screw` (external) and `hole` (an external hole cutter or an internal thread)
/// form a screw / hole pair: their sizes do ([`sizes_pair`]) and both are of the same,
/// MEASURED hand — a left-hand nut never takes a right-hand screw, and a thread whose hand
/// could not be read is paired with nothing.
pub fn is_pair(screw: &ThreadFit, hole: &ThreadFit) -> bool {
    sizes_pair(screw, hole) && screw.hand.is_some() && screw.hand == hole.hand
}

/// Whether `screw` and `hole` would pair by size alone: the same pitch (within 0.5 %),
/// about the same nominal size (5 %), the hole larger at both crest and root (by
/// [`PAIR_MARGIN`]). [`is_pair`] also demands the same hand.
pub fn sizes_pair(screw: &ThreadFit, hole: &ThreadFit) -> bool {
    !screw.internal
        && (screw.pitch - hole.pitch).abs() <= 0.005 * screw.pitch.max(hole.pitch)
        && (screw.iso.nominal - hole.iso.nominal).abs() <= 0.05 * screw.iso.nominal
        && hole.major > screw.major + PAIR_MARGIN
        && hole.minor > screw.minor + PAIR_MARGIN
}

/// Fit `screw` coaxially into `hole` (both measured with [`fit_thread`]; see [`is_pair`]):
/// the axial shifts at which the screw profile stays inside the hole profile (the axial
/// play), and with the screw centred in that range the smallest distance between the two
/// profiles in the axial section (the flank gap). `Err` when the screw interferes at every
/// shift.
pub fn fit_pair(screw: &ThreadFit, hole: &ThreadFit) -> Result<PairFit, String> {
    let p = 0.5 * (screw.pitch + hole.pitch);
    const M: usize = 2000;
    let dz = p / M as f64;
    let s: Vec<f64> = (0..M)
        .map(|i| periodic(&screw.profile, p, i as f64 * dz))
        .collect();
    let c: Vec<f64> = (0..M)
        .map(|i| periodic(&hole.profile, p, i as f64 * dz))
        .collect();
    // feasible shifts: s(z - t) <= c(z) for every z
    let ok: Vec<bool> = (0..M)
        .map(|t| (0..M).all(|i| s[(i + M - t) % M] <= c[i] + 1e-9))
        .collect();
    if ok.iter().all(|&f| !f) {
        return Err("the screw interferes with the hole at every axial position".to_string());
    }
    // the longest cyclic run of feasible shifts
    let (mut best_len, mut best_start) = (0usize, 0usize);
    if ok.iter().all(|&f| f) {
        best_len = M;
    } else {
        let first_bad = ok.iter().position(|&f| !f).unwrap_or(0);
        let mut run = 0usize;
        let mut run_start = 0usize;
        for k in 1..=M {
            let t = (first_bad + k) % M;
            if ok[t] {
                if run == 0 {
                    run_start = t;
                }
                run += 1;
                if run > best_len {
                    best_len = run;
                    best_start = run_start;
                }
            } else {
                run = 0;
            }
        }
    }
    let centre = (best_start as f64 + 0.5 * (best_len as f64 - 1.0)) * dz;
    let axial_play = if best_len == M {
        p
    } else {
        (best_len as f64 + 1.0) * dz
    };
    // the flank gap: screw polyline (one pitch, shifted) against three pitches of the hole
    let spts: Vec<[f64; 2]> = (0..M)
        .map(|i| {
            let z = i as f64 * dz;
            [z, periodic(&screw.profile, p, z - centre)]
        })
        .collect();
    let cpts: Vec<[f64; 2]> = (0..3 * M + 1)
        .map(|i| {
            let z = (i as f64 - M as f64) * dz;
            [z, periodic(&hole.profile, p, z)]
        })
        .collect();
    let mut gap = f64::MAX;
    for q in &spts {
        for w in cpts.windows(2) {
            let (a, b) = (w[0], w[1]);
            if (a[0] - q[0]).abs() > 0.6 * p {
                continue;
            }
            let (vx, vy) = (b[0] - a[0], b[1] - a[1]);
            let l2 = vx * vx + vy * vy;
            let t = if l2 > 0.0 {
                (((q[0] - a[0]) * vx + (q[1] - a[1]) * vy) / l2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let (px, py) = (a[0] + t * vx - q[0], a[1] + t * vy - q[1]);
            gap = gap.min((px * px + py * py).sqrt());
        }
    }
    let (smax, smin) = (screw.major / 2.0, screw.minor / 2.0);
    let (cmax, cmin) = (hole.major / 2.0, hole.minor / 2.0);
    Ok(PairFit {
        flank_gap: gap,
        axial_play,
        engagement: smax - cmin,
        crest_gap: cmax - smax,
        root_gap: cmin - smin,
    })
}

/// One triangle of an STL mesh: its three corners (mm), exactly as the file stores them.
pub type MeshTriangle = [[f64; 3]; 3];

/// The size of a binary STL holding one facet (an 80-byte header, the facet count, one
/// 50-byte facet). A shorter file is ASCII, and so is a longer one whose first this many
/// bytes are all printable ASCII — the kernel's (OCCT `RWStl_Reader::IsAscii`) rule, so the
/// mesh split here reads the file the way the kernel does.
const STL_MIN_BINARY: usize = 134;

/// The triangles of an STL file's bytes, binary or ASCII (told apart like the kernel does,
/// [`STL_MIN_BINARY`]), in file order. An ASCII file may hold several `solid … endsolid`
/// blocks. `Err` names what is malformed (a facet without three corners, a bad number, a
/// binary file shorter than its facet count says).
pub fn parse_stl(bytes: &[u8]) -> Result<Vec<MeshTriangle>, String> {
    let ascii = bytes.len() < STL_MIN_BINARY || bytes[..STL_MIN_BINARY].iter().all(|&b| b <= b'~');
    if ascii {
        parse_ascii_stl(bytes)
    } else {
        parse_binary_stl(bytes)
    }
}

fn parse_binary_stl(bytes: &[u8]) -> Result<Vec<MeshTriangle>, String> {
    let count = bytes
        .get(80..84)
        .and_then(|b| <[u8; 4]>::try_from(b).ok())
        .map(u32::from_le_bytes)
        .ok_or("a binary STL shorter than its 84-byte header")? as usize;
    let end = count
        .checked_mul(50)
        .and_then(|n| n.checked_add(84))
        .filter(|&end| end <= bytes.len())
        .ok_or_else(|| format!("a binary STL announcing {count} facets is shorter than that"))?;
    let mut out = Vec::with_capacity(count);
    for facet in bytes[84..end].as_chunks::<50>().0 {
        let mut tri = [[0.0; 3]; 3];
        for (c, corner) in tri.iter_mut().enumerate() {
            for (k, x) in corner.iter_mut().enumerate() {
                // Corner `c` starts after the 12-byte normal.
                let at = 12 + 12 * c + 4 * k;
                let raw = facet
                    .get(at..at + 4)
                    .and_then(|b| <[u8; 4]>::try_from(b).ok())
                    .ok_or("a truncated binary STL facet")?;
                let v = f64::from(f32::from_le_bytes(raw));
                if !v.is_finite() {
                    return Err("a binary STL corner that is not a finite number".into());
                }
                *x = v;
            }
        }
        out.push(tri);
    }
    Ok(out)
}

/// An ASCII STL, line by line like the kernel's reader: a line's FIRST word is its keyword
/// (`facet` opens a facet, `vertex x y z` is a corner, `endfacet` closes it); every other
/// line (`solid <name>`, `outer loop`, `endloop`, `endsolid`) carries no geometry.
fn parse_ascii_stl(bytes: &[u8]) -> Result<Vec<MeshTriangle>, String> {
    let mut out = Vec::new();
    let mut corners: Option<Vec<[f64; 3]>> = None;
    for (n, line) in bytes.split(|&b| b == b'\n').enumerate() {
        let mut words = line
            .split(|b| b.is_ascii_whitespace())
            .filter(|t| !t.is_empty());
        let Some(key) = words.next() else { continue };
        let at = |what: &str| format!("line {}: {what}", n + 1);
        if key.eq_ignore_ascii_case(b"facet") {
            if corners.is_some() {
                return Err(at("a `facet` inside another facet"));
            }
            corners = Some(Vec::with_capacity(3));
        } else if key.eq_ignore_ascii_case(b"vertex") {
            let facet = corners
                .as_mut()
                .ok_or_else(|| at("a `vertex` outside a facet"))?;
            let mut p = [0.0; 3];
            for x in &mut p {
                *x = words
                    .next()
                    .and_then(|w| std::str::from_utf8(w).ok())
                    .and_then(|w| w.parse::<f64>().ok())
                    .filter(|v| v.is_finite())
                    .ok_or_else(|| at("a `vertex` without three finite numbers"))?;
            }
            facet.push(p);
        } else if key.eq_ignore_ascii_case(b"endfacet") {
            match corners.take().as_deref() {
                Some(&[a, b, c]) => out.push([a, b, c]),
                Some(_) => return Err(at("a facet without exactly three corners")),
                None => return Err(at("an `endfacet` without its facet")),
            }
        }
    }
    if corners.is_some() {
        return Err("an ASCII STL facet that never ends".into());
    }
    Ok(out)
}

/// A corner as an exact key: its coordinates' bits, `-0.0` read as `0.0` (equal corners
/// are one vertex, as the kernel merges them).
fn corner_key(p: [f64; 3]) -> [u64; 3] {
    p.map(|x| {
        if x == 0.0 {
            0.0f64.to_bits()
        } else {
            x.to_bits()
        }
    })
}

/// The kernel's sewing tolerance when it reads an STL (mm): OCCT's `StlAPI_Reader` sews the
/// file's triangle faces at `1e-6`, so corners closer than this are one vertex, and a
/// triangle no taller than this has no area.
pub const STL_SEW_TOLERANCE: f64 = 1e-6;

/// A union-find over `0..n` (the root of a set is its smallest member: deterministic).
struct Sets(Vec<usize>);

impl Sets {
    fn new(n: usize) -> Self {
        Sets((0..n).collect())
    }
    fn find(&mut self, mut i: usize) -> usize {
        while let Some(&p) = self.0.get(i) {
            if p == i {
                break;
            }
            let up = self.0.get(p).copied().unwrap_or(p);
            if let Some(slot) = self.0.get_mut(i) {
                *slot = up;
            }
            i = up;
        }
        i
    }
    fn join(&mut self, a: usize, b: usize) {
        let (a, b) = (self.find(a), self.find(b));
        if let Some(slot) = self.0.get_mut(a.max(b)) {
            *slot = a.min(b);
        }
    }
}

/// Whether the triangle has no area at the kernel's tolerance: its height over its longest
/// edge is at most [`STL_SEW_TOLERANCE`] (collinear or coincident corners).
fn zero_area(t: &MeshTriangle) -> bool {
    let [a, b, c] = *t;
    let twice_area = norm(cross(sub(b, a), sub(c, a)));
    let longest = norm(sub(b, a)).max(norm(sub(c, b))).max(norm(sub(a, c)));
    twice_area <= STL_SEW_TOLERANCE * longest
}

/// Whether the ray `o + t · d` (`d` a unit vector, `t > 0`) crosses the triangle: `Ok(true)`
/// through its interior, `Ok(false)` a miss, `Err(())` too close to call (the ray grazes an
/// edge or a corner, runs in the triangle's plane, or starts on it).
fn ray_crosses(o: [f64; 3], d: [f64; 3], t: &MeshTriangle) -> Result<bool, ()> {
    const EPS: f64 = 1e-9;
    let [a, b, c] = *t;
    let (e1, e2) = (sub(b, a), sub(c, a));
    let pv = cross(d, e2);
    let det = dot(e1, pv);
    if det.abs() <= 1e-12 * norm(e1) * norm(e2) {
        return Err(());
    }
    let s = sub(o, a);
    let u = dot(s, pv) / det;
    let q = cross(s, e1);
    let v = dot(d, q) / det;
    let along = dot(e2, q) / det;
    if u < -EPS || v < -EPS || u + v > 1.0 + EPS || along < -EPS {
        return Ok(false);
    }
    if u <= EPS || v <= EPS || u + v >= 1.0 - EPS || along <= EPS {
        return Err(());
    }
    Ok(true)
}

/// Whether `p` lies inside the closed mesh `tris` by ray parity: the three [`PARITY_DIRS`]
/// must each cross it cleanly and agree (`None`: undecided from this point).
fn inside_mesh(p: [f64; 3], tris: &[&MeshTriangle]) -> Option<bool> {
    let mut first = None;
    for d in PARITY_DIRS.map(unit) {
        let mut odd = false;
        for t in tris {
            if ray_crosses(p, d, t).ok()? {
                odd = !odd;
            }
        }
        if *first.get_or_insert(odd) != odd {
            return None;
        }
    }
    first
}

/// One connected component of a mesh, as [`mesh_bodies`] reads it.
struct Component {
    /// Its triangles (indices into the mesh, file order).
    tris: Vec<usize>,
    /// Its lowest corner (x, then y, then z).
    low: [f64; 3],
    /// Its corner box (lowest, highest).
    lo: [f64; 3],
    hi: [f64; 3],
    /// Its distinct corners, in file order (the points a containment is probed from).
    probes: Vec<[f64; 3]>,
    /// Every edge is shared by an even number of its triangles: it bounds a volume.
    closed: bool,
    /// Its signed volume (positive when its triangles are wound outward).
    volume: f64,
}

/// The BODIES of a triangle mesh, each as the indices of its triangles in file order —
/// read the way the kernel reads the STL. Corners within [`STL_SEW_TOLERANCE`] are one
/// vertex (the kernel sews at that tolerance), and triangles that share a vertex are one
/// connected component. A triangle without area (no taller than the tolerance: two corners
/// on one vertex, or all three on a line) joins nothing and belongs to no body, as the
/// kernel drops it.
/// A component that lies INSIDE another, closed one (a corner of it inside by ray parity)
/// and is wound the other way is a CAVITY: one body with its innermost container, so a
/// hollow part is one body (a component inside a cavity is a body of its own again). The
/// bodies are ordered by their lowest corner (x, then y, then z), which no two bodies
/// share: deterministic for a given mesh, whatever the order of its triangles. `Err` when
/// whether a component lies inside another cannot be decided from any of its corners.
pub fn mesh_bodies(tris: &[MeshTriangle]) -> Result<Vec<Vec<usize>>, String> {
    use std::collections::{BTreeMap, BTreeSet};
    const TOL: f64 = STL_SEW_TOLERANCE;
    // The distinct corners (exact), then one vertex for corners within the tolerance.
    let mut index: BTreeMap<[u64; 3], usize> = BTreeMap::new();
    let mut corners: Vec<[f64; 3]> = Vec::new();
    let tri_c: Vec<[usize; 3]> = tris
        .iter()
        .map(|t| {
            t.map(|p| {
                *index.entry(corner_key(p)).or_insert_with(|| {
                    corners.push(p);
                    corners.len() - 1
                })
            })
        })
        .collect();
    let mut sets = Sets::new(corners.len());
    let mut grid: BTreeMap<[i64; 3], Vec<usize>> = BTreeMap::new();
    for (i, &p) in corners.iter().enumerate() {
        // `as` saturates: an absurdly far corner shares a cell, it is never lost.
        let cell = p.map(|x| (x / TOL).floor() as i64);
        for dx in -1i64..=1 {
            for dy in -1i64..=1 {
                for dz in -1i64..=1 {
                    let key = [
                        cell[0].saturating_add(dx),
                        cell[1].saturating_add(dy),
                        cell[2].saturating_add(dz),
                    ];
                    for &j in grid.get(&key).into_iter().flatten() {
                        if corners.get(j).is_some_and(|&q| norm(sub(q, p)) <= TOL) {
                            sets.join(i, j);
                        }
                    }
                }
            }
        }
        grid.entry(cell).or_default().push(i);
    }
    let vertex: Vec<usize> = (0..corners.len()).map(|i| sets.find(i)).collect();
    let kept: Vec<Option<[usize; 3]>> = tri_c
        .iter()
        .zip(tris)
        .map(|(c, t)| {
            let v = c.map(|i| vertex.get(i).copied().unwrap_or(i));
            (v[0] != v[1] && v[1] != v[2] && v[0] != v[2] && !zero_area(t)).then_some(v)
        })
        .collect();
    // Connected components: vertices joined through every kept triangle.
    for v in kept.iter().flatten() {
        sets.join(v[0], v[1]);
        sets.join(v[0], v[2]);
    }
    let lower = |a: [f64; 3], b: [f64; 3]| {
        a[0].total_cmp(&b[0])
            .then(a[1].total_cmp(&b[1]))
            .then(a[2].total_cmp(&b[2]))
    };
    let mut groups: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for (i, v) in kept.iter().enumerate() {
        if let Some(v) = v {
            groups.entry(sets.find(v[0])).or_default().push(i);
        }
    }
    let mut comps: Vec<Component> = groups
        .into_values()
        .map(|ts| {
            let mut seen: BTreeSet<[u64; 3]> = BTreeSet::new();
            let mut probes = Vec::new();
            let mut edges: BTreeMap<(usize, usize), usize> = BTreeMap::new();
            for &i in &ts {
                for p in tris.get(i).into_iter().flatten() {
                    if seen.insert(corner_key(*p)) {
                        probes.push(*p);
                    }
                }
                if let Some(Some(v)) = kept.get(i) {
                    for (a, b) in [(v[0], v[1]), (v[1], v[2]), (v[2], v[0])] {
                        *edges.entry((a.min(b), a.max(b))).or_insert(0) += 1;
                    }
                }
            }
            let low = probes
                .iter()
                .copied()
                .min_by(|&a, &b| lower(a, b))
                .unwrap_or_default();
            let mut lo = [f64::INFINITY; 3];
            let mut hi = [f64::NEG_INFINITY; 3];
            for p in &probes {
                for k in 0..3 {
                    lo[k] = lo[k].min(p[k]);
                    hi[k] = hi[k].max(p[k]);
                }
            }
            let volume = ts
                .iter()
                .filter_map(|&i| tris.get(i))
                .map(|t| {
                    let [a, b, c] = t.map(|p| sub(p, low));
                    dot(a, cross(b, c)) / 6.0
                })
                .sum();
            Component {
                tris: ts,
                low,
                lo,
                hi,
                probes,
                closed: !edges.is_empty() && edges.values().all(|n| n % 2 == 0),
                volume,
            }
        })
        .collect();
    comps.sort_by(|a, b| lower(a.low, b.low));
    // The closed components each one lies inside: its corner box within theirs, then a
    // corner of it inside by parity (the first corner the parity decides).
    let mut containers: Vec<Vec<usize>> = vec![Vec::new(); comps.len()];
    for (c, inner) in comps.iter().enumerate() {
        for (a, outer) in comps.iter().enumerate() {
            let boxed = (0..3)
                .all(|k| inner.lo[k] >= outer.lo[k] - TOL && inner.hi[k] <= outer.hi[k] + TOL);
            if a == c || !outer.closed || !boxed {
                continue;
            }
            let shell: Vec<&MeshTriangle> =
                outer.tris.iter().filter_map(|&i| tris.get(i)).collect();
            let inside = inner
                .probes
                .iter()
                .find_map(|&p| inside_mesh(p, &shell))
                .ok_or_else(|| {
                    format!(
                        "whether the mesh component at ({:.4}, {:.4}, {:.4}) lies inside the \
                         one at ({:.4}, {:.4}, {:.4}) is undecided (every parity ray grazes it)",
                        inner.low[0],
                        inner.low[1],
                        inner.low[2],
                        outer.low[0],
                        outer.low[1],
                        outer.low[2]
                    )
                })?;
            if inside {
                containers[c].push(a);
            }
        }
    }
    // A cavity: inside a closed component that is no cavity itself (its innermost container,
    // the one inside the most others), wound the other way. Decided outermost first.
    let depth: Vec<usize> = containers.iter().map(Vec::len).collect();
    let mut order: Vec<usize> = (0..comps.len()).collect();
    order.sort_by_key(|&c| depth[c]);
    let mut host: Vec<Option<usize>> = vec![None; comps.len()];
    for c in order {
        let innermost = containers[c]
            .iter()
            .copied()
            .max_by_key(|&a| (depth[a], std::cmp::Reverse(a)));
        host[c] =
            innermost.filter(|&p| host[p].is_none() && comps[c].volume * comps[p].volume < 0.0);
    }
    let mut bodies: Vec<Vec<usize>> = Vec::new();
    let mut body_of: Vec<usize> = vec![0; comps.len()];
    for (c, comp) in comps.iter().enumerate() {
        if host[c].is_none() {
            body_of[c] = bodies.len();
            bodies.push(comp.tris.clone());
        }
    }
    for (c, comp) in comps.iter().enumerate() {
        if let Some(b) = host[c].and_then(|p| bodies.get_mut(body_of[p])) {
            b.extend_from_slice(&comp.tris);
        }
    }
    for b in &mut bodies {
        b.sort_unstable();
    }
    Ok(bodies)
}

/// An ASCII STL of the triangles `body` of `tris` (one [`mesh_bodies`] entry), every
/// coordinate written in its shortest exact form — read back it is the same corners, bit
/// for bit. (The kernel ignores facet normals; they are written as `0 0 0`.)
pub fn ascii_stl(tris: &[MeshTriangle], body: &[usize]) -> String {
    use std::fmt::Write as _;
    let mut s = String::from("solid body\n");
    for t in body.iter().filter_map(|&i| tris.get(i)) {
        s.push_str("facet normal 0 0 0\n outer loop\n");
        for p in t {
            let _ = writeln!(s, "  vertex {:?} {:?} {:?}", p[0], p[1], p[2]);
        }
        s.push_str(" endloop\nendfacet\n");
    }
    s.push_str("endsolid body\n");
    s
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_iso_radius_is_the_iso_68_1_external_profile() {
        let (d, p) = (6.0, 1.0);
        let h = H_PER_P * p;
        // crest on d/2, root bottom on d3/2, tangent points on d/2 - 5H/8
        assert!((iso_radius(d, p, 0.5) - 3.0).abs() < 1e-12);
        assert!((iso_radius(d, p, 0.0) - (d / 2.0 - 17.0 * h / 24.0)).abs() < 1e-12);
        assert!((2.0 * iso_radius(d, p, 0.0) - 4.7731).abs() < 1e-4);
        assert!((iso_radius(d, p, p / 8.0) - (d / 2.0 - 5.0 * h / 8.0)).abs() < 1e-12);
        assert!((iso_radius(d, p, 7.0 * p / 16.0) - 3.0).abs() < 1e-12);
        // periodic and symmetric
        assert!((iso_radius(d, p, 0.3) - iso_radius(d, p, -0.3)).abs() < 1e-12);
        assert!((iso_radius(d, p, 0.3) - iso_radius(d, p, 2.3)).abs() < 1e-12);
    }

    // Value: protects=every size of the ISO 261 coarse series M1–M64, measured at its coarse
    // pitch, is reported AS that size (`standard`, nominal = d); fails_when=a coarse size is
    // missing from ISO_261_SIZES (M45, M52, M56, M60 read as free fits, `standard: false`);
    // why_new=the sizes were never checked against the series; seam=none; no_claim=the fine-
    // pitch-only third-choice sizes (M25, M32, …), which are no coarse size.
    #[test]
    fn every_iso_261_coarse_size_is_reported_as_that_size() {
        // ISO 261 coarse series (nominal mm, coarse pitch mm), first and second choice plus
        // the third-choice M7.
        const COARSE: [(f64, f64); 37] = [
            (1.0, 0.25),
            (1.1, 0.25),
            (1.2, 0.25),
            (1.4, 0.3),
            (1.6, 0.35),
            (1.8, 0.35),
            (2.0, 0.4),
            (2.2, 0.45),
            (2.5, 0.45),
            (3.0, 0.5),
            (3.5, 0.6),
            (4.0, 0.7),
            (4.5, 0.75),
            (5.0, 0.8),
            (6.0, 1.0),
            (7.0, 1.0),
            (8.0, 1.25),
            (10.0, 1.5),
            (12.0, 1.75),
            (14.0, 2.0),
            (16.0, 2.0),
            (18.0, 2.5),
            (20.0, 2.5),
            (22.0, 2.5),
            (24.0, 3.0),
            (27.0, 3.0),
            (30.0, 3.5),
            (33.0, 3.5),
            (36.0, 4.0),
            (39.0, 4.0),
            (42.0, 4.5),
            (45.0, 4.5),
            (48.0, 5.0),
            (52.0, 5.0),
            (56.0, 5.5),
            (60.0, 5.5),
            (64.0, 6.0),
        ];
        let missing: Vec<String> = COARSE
            .iter()
            .filter(|&&(d, p)| {
                let m = iso_match(&flat_root_profile(d, p, 0.3 * p, 0.0), p);
                !(m.standard && m.nominal == d && m.rms < 1e-3 * p)
            })
            .map(|(d, p)| format!("M{d} × {p}"))
            .collect();
        assert!(
            missing.is_empty(),
            "not reported as their size: {missing:?}"
        );
    }

    /// One pitch of the ISO profile of `M d × p` (scale 1) at [`PROFILE_BINS`] samples, the
    /// groove middle at `phase` (mm), with the root cut FLAT `flat` mm above its bottom.
    fn flat_root_profile(d: f64, p: f64, phase: f64, flat: f64) -> Vec<f64> {
        let bottom = iso_radius(d, p, 0.0);
        (0..PROFILE_BINS)
            .map(|b| {
                let z = b as f64 * p / PROFILE_BINS as f64;
                iso_radius(d, p, z - phase).max(bottom + flat)
            })
            .collect()
    }

    // Value: protects=a thread whose root is a flat plateau (every sample there equally deep)
    // is matched at the plateau's MIDDLE, so a matching profile stays matched;
    // fails_when=the phase is searched only ±2 bins around the deepest sample (the plateau's
    // first one): ~0.03 P off, rms several times the 1 % `NOT this profile` bar;
    // why_new=every synthetic profile had a rounded root with one deepest sample; seam=none;
    // no_claim=profiles that are not ISO-like (several equally good phases).
    #[test]
    fn a_flat_root_is_matched_at_the_middle_of_its_plateau() {
        for (d, p, phase) in [(6.0, 1.0, 0.37), (12.0, 1.75, 1.1), (6.0, 1.0, 0.95)] {
            // 5 µm per mm of pitch: a plateau ±0.038 P wide (±7 bins), 5 µm off the arc at most
            let flat = 0.005 * p;
            let m = iso_match(&flat_root_profile(d, p, phase, flat), p);
            assert!(m.standard && m.nominal == d, "{m:?}");
            assert!(m.max <= flat + 1e-9, "{m:?}");
            assert!(m.rms < 0.002 * p, "{m:?}");
        }
    }

    /// A synthetic threaded body about an axis along +Z through `(cx, cy)`, z in `[0, len]`:
    /// the ISO profile scaled radially by `k`, with a lead of `lead` pitches per turn (`1`
    /// right-hand, `-1` left-hand, `2` two starts, `0` annular grooves), as a rod (material
    /// inside the profile) or as a nut (material between the profile and a wall at radius
    /// `2d`). Rays are answered by marching and bisecting the boundary.
    #[derive(Clone, Copy)]
    struct Rod {
        d: f64,
        p: f64,
        k: f64,
        cx: f64,
        cy: f64,
        len: f64,
        nut: bool,
        lead: f64,
    }

    impl Rod {
        fn solid_at(&self, x: f64, y: f64, z: f64) -> bool {
            if !(0.0..=self.len).contains(&z) {
                return false;
            }
            let (x, y) = (x - self.cx, y - self.cy);
            let r = (x * x + y * y).sqrt();
            let th = y.atan2(x);
            let s = self.k
                * iso_radius(
                    self.d,
                    self.p,
                    z - self.lead * self.p * th / std::f64::consts::TAU,
                );
            if self.nut {
                r > s && r < 2.0 * self.d
            } else {
                r < s
            }
        }

        fn cast(&self, rays: &[[f64; 6]]) -> Vec<Vec<f64>> {
            rays.iter()
                .map(|r| {
                    let at =
                        |t: f64| self.solid_at(r[0] + t * r[3], r[1] + t * r[4], r[2] + t * r[5]);
                    let mut hits = Vec::new();
                    let mut prev = at(0.0);
                    let step = 0.002;
                    let mut t = 0.0;
                    while t < 4.0 * self.d {
                        let nt = t + step;
                        let now = at(nt);
                        if now != prev {
                            let (mut lo, mut hi) = (t, nt);
                            for _ in 0..50 {
                                let m = 0.5 * (lo + hi);
                                if at(m) == prev {
                                    lo = m;
                                } else {
                                    hi = m;
                                }
                            }
                            hits.push(0.5 * (lo + hi));
                            prev = now;
                        }
                        t = nt;
                    }
                    hits
                })
                .collect()
        }

        fn survey(&self) -> Survey {
            Survey {
                volume: 1.0,
                area: 1.0,
                // the centroid of a real thread sits a little off its axis
                centroid: [self.cx + 0.003, self.cy - 0.002, self.len / 2.0],
                moments: [1.0, 5.0, 5.0],
                axes: [[0.0, 0.0, 1.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
                bbox_min: [self.cx - 2.0 * self.d, self.cy - 2.0 * self.d, 0.0],
                bbox_max: [self.cx + 2.0 * self.d, self.cy + 2.0 * self.d, self.len],
                solids: 1,
                shells: 1,
                faces: 1,
                edges: 1,
                face_kinds: [0; 11],
                open: OpenParts::default(),
                volume_error: 0.0,
                area_error: 0.0,
                centroid_error: 0.0,
                inertia_error: 0.0,
            }
        }

        fn fit(&self) -> ThreadFit {
            let rod = *self;
            let mut cast = move |rays: &[[f64; 6]]| Ok(rod.cast(rays));
            fit_thread(&mut cast, &self.survey(), None)
                .expect("a thread")
                .0
        }
    }

    const M6_PRINTED: Rod = Rod {
        d: 6.0,
        p: 1.0,
        k: 0.9,
        cx: 1.25,
        cy: -0.5,
        len: 20.0,
        nut: false,
        lead: 1.0,
    };

    #[test]
    fn a_scaled_iso_thread_is_measured_back() {
        for (d, p, k) in [(6.0, 1.0, 0.9), (6.0, 1.0, 1.083), (12.0, 1.75, 1.0)] {
            let fit = Rod {
                d,
                p,
                k,
                ..M6_PRINTED
            }
            .fit();
            assert!(!fit.internal);
            assert!((fit.pitch - p).abs() < 1e-3, "pitch {}", fit.pitch);
            assert!(
                (fit.major - k * d).abs() < 5e-3,
                "major {} vs {}",
                fit.major,
                k * d
            );
            assert!((fit.iso.scale - k).abs() < 5e-3, "scale {}", fit.iso.scale);
            assert!(
                (fit.iso.nominal - d).abs() < 0.03,
                "nominal {}",
                fit.iso.nominal
            );
            assert!(fit.iso.rms < 5e-3, "rms {}", fit.iso.rms);
            assert_eq!(fit.hand, Some(Hand::Right));
            let want = ((30f64).to_radians().tan() / k).atan().to_degrees();
            let flanks = fit.flanks.clone().expect("both flanks resolved");
            assert!((flanks.0 - want).abs() < 0.5, "{flanks:?} vs {want}");
            assert!((flanks.1 - want).abs() < 0.5, "{flanks:?} vs {want}");
            // re-centred onto the true axis
            assert!((fit.axis.point[0] - 1.25).abs() < 2e-3, "{:?}", fit.axis);
            assert!((fit.axis.point[1] + 0.5).abs() < 2e-3, "{:?}", fit.axis);
        }
    }

    #[test]
    fn a_tilted_axis_of_inertia_is_corrected_onto_the_thread_axis() {
        // a helical body's principal axis is tilted a little off its thread axis
        let rod = M6_PRINTED;
        let mut s = rod.survey();
        s.axes[0] = unit([0.004, -0.002, 1.0]);
        let mut cast = move |rays: &[[f64; 6]]| Ok(rod.cast(rays));
        let (fit, _) = fit_thread(&mut cast, &s, None).unwrap();
        assert!(
            fit.axis.dir[0].abs() < 2e-4 && fit.axis.dir[1].abs() < 2e-4,
            "{:?}",
            fit.axis
        );
        assert!((fit.pitch - 1.0).abs() < 2e-4, "pitch {}", fit.pitch);
        assert!(
            (fit.iso.scale - 0.9).abs() < 2e-3,
            "scale {}",
            fit.iso.scale
        );
    }

    #[test]
    fn a_screw_in_its_hole_has_the_expected_play() {
        let s = M6_PRINTED.fit();
        let h = Rod {
            k: 1.083,
            cx: 8.0,
            ..M6_PRINTED
        }
        .fit();
        assert!(is_pair(&s, &h) && !is_pair(&h, &s));
        let f = fit_pair(&s, &h).unwrap();
        // radial: crest gap = (1.083 - 0.9) * 3, engagement = 0.9 * 3 - 1.083 * d3 / 2
        assert!((f.crest_gap - 0.183 * 3.0).abs() < 5e-3, "{f:?}");
        let d3 = 6.0 - 1.226_869;
        assert!(
            (f.engagement - (2.7 - 1.083 * d3 / 2.0)).abs() < 5e-3,
            "{f:?}"
        );
        assert!(f.flank_gap > 0.2 && f.flank_gap < 0.32, "{f:?}");
        assert!(f.axial_play > 2.0 * f.flank_gap, "{f:?}");
        // a screw as large as its hole does not fit
        let same = Rod {
            cx: 3.0,
            ..M6_PRINTED
        }
        .fit();
        assert!(!is_pair(&same, &s));
    }

    // Value: protects=the hand of a thread is MEASURED (right / left / undetermined) and a
    // screw pairs only with a hole of the same hand; fails_when=handedness is not read, so a
    // left-hand nut pairs with a right-hand screw; why_new=every synthetic rod was
    // right-hand; seam=none; no_claim=threads of six or more starts.
    #[test]
    fn the_hand_is_measured_and_a_pair_needs_the_same_hand() {
        let left = Rod {
            lead: -1.0,
            ..M6_PRINTED
        };
        let hole = |lead: f64| Rod {
            k: 1.083,
            cx: 8.0,
            lead,
            ..M6_PRINTED
        };
        let (rs, ls) = (M6_PRINTED.fit(), left.fit());
        assert_eq!((rs.hand, ls.hand), (Some(Hand::Right), Some(Hand::Left)));
        // a left-hand nut (internal) reads left-hand too
        let nut = Rod {
            k: 1.083,
            nut: true,
            lead: -1.0,
            ..M6_PRINTED
        }
        .fit();
        assert!(nut.internal);
        assert_eq!(nut.hand, Some(Hand::Left));
        let (rh, lh) = (hole(1.0).fit(), hole(-1.0).fit());
        assert_eq!((rh.hand, lh.hand), (Some(Hand::Right), Some(Hand::Left)));
        // the sizes fit either way; only the same hand screws in
        for (s, h) in [(&rs, &lh), (&ls, &rh), (&rs, &nut)] {
            assert!(sizes_pair(s, h) && !is_pair(s, h));
        }
        for (s, h) in [(&rs, &rh), (&ls, &lh), (&ls, &nut)] {
            assert!(is_pair(s, h));
        }
        // two starts still wind right; annular grooves have no hand and pair with nothing
        let two = Rod {
            lead: 2.0,
            ..M6_PRINTED
        }
        .fit();
        assert_eq!(two.hand, Some(Hand::Right));
        let rings = |k: f64, cx: f64| {
            Rod {
                k,
                cx,
                lead: 0.0,
                ..M6_PRINTED
            }
            .fit()
        };
        let (rings_screw, rings_hole) = (rings(0.9, 1.25), rings(1.083, 8.0));
        assert_eq!((rings_screw.hand, rings_hole.hand), (None, None));
        assert!(sizes_pair(&rings_screw, &rings_hole) && !is_pair(&rings_screw, &rings_hole));
    }

    #[test]
    fn an_internal_thread_is_read_on_the_inner_crossing() {
        let fit = Rod {
            k: 1.083,
            nut: true,
            ..M6_PRINTED
        }
        .fit();
        assert!(fit.internal);
        assert!((fit.major - 1.083 * 6.0).abs() < 5e-3, "{}", fit.major);
        assert!((fit.iso.scale - 1.083).abs() < 5e-3, "{}", fit.iso.scale);
        // the printed screw fits it like the cutter
        let f = fit_pair(&M6_PRINTED.fit(), &fit).unwrap();
        assert!(f.flank_gap > 0.2 && f.flank_gap < 0.32, "{f:?}");
    }

    #[test]
    fn a_plain_cylinder_has_no_thread() {
        let mut cast = |rays: &[[f64; 6]]| -> Result<Vec<Vec<f64>>, String> {
            Ok(rays.iter().map(|_| vec![3.0]).collect())
        };
        let err = fit_thread(&mut cast, &M6_PRINTED.survey(), None).unwrap_err();
        assert!(
            matches!(&err, ThreadMiss::NoThread(why) if why.contains("does not vary")),
            "{err:?}"
        );
    }

    // Value: protects=a kernel ray query that fails while `--thread` measures is a FAILED
    // measurement (`ThreadMiss::Failed`, the CLI's E0792 / exit 3), whether the first rays or
    // a later batch fail, while a body without a thread stays `NoThread`; fails_when=the
    // kernel's error comes back as the same plain sentence as "no thread" (the CLI prints
    // `thread: none — …`, exit 0); why_new=no test fed fit_thread a failing caster;
    // seam=the CLI's thread block (inspect.rs tests); no_claim=which OCCT calls fail.
    #[test]
    fn a_failing_ray_query_is_a_failed_measurement_not_no_thread() {
        for after in [0usize, 16, 2000] {
            let rod = M6_PRINTED;
            let mut cast_so_far = 0usize;
            let mut cast = |rays: &[[f64; 6]]| -> Result<Vec<Vec<f64>>, String> {
                if cast_so_far + rays.len() > after {
                    return Err("ray_hits: the kernel failed".to_string());
                }
                cast_so_far += rays.len();
                Ok(rod.cast(rays))
            };
            let err = fit_thread(&mut cast, &rod.survey(), None).unwrap_err();
            assert_eq!(
                err,
                ThreadMiss::Failed("ray_hits: the kernel failed".to_string()),
                "after {after} rays"
            );
        }
    }

    // Value: protects=a flank the profile does not resolve (fewer than two samples between
    // 20 % and 80 % of the depth: a square thread's vertical step) is an error naming the
    // flank, never a NaN angle; fails_when=flank_angles returns NaN (printed `NaN° / NaN°`,
    // exit 0); why_new=every tested profile had 60°-like flanks; seam=the CLI marks it
    // `not measured (E0792)`; no_claim=buttress threads (one steep flank still resolved).
    #[test]
    fn an_unresolved_flank_is_an_error_never_nan() {
        let n = PROFILE_BINS;
        // a square thread: half a pitch at the crest, half at the root, a step between
        let square: Vec<f64> = (0..n).map(|b| if b < n / 2 { 3.0 } else { 2.5 }).collect();
        let err = flank_angles(&square, 1.0).unwrap_err();
        assert!(
            err.contains("rising flank") && err.contains("0 samples"),
            "{err}"
        );
        // a resolved ISO profile still reads 30° each side
        let iso: Vec<f64> = (0..n)
            .map(|b| iso_radius(6.0, 1.0, b as f64 / n as f64 - 0.3))
            .collect();
        let (a, b) = flank_angles(&iso, 1.0).expect("both flanks");
        assert!((a - 30.0).abs() < 0.5 && (b - 30.0).abs() < 0.5, "{a} {b}");
    }

    #[test]
    fn a_body_without_a_rotational_axis_needs_one_given() {
        let mut s = M6_PRINTED.survey();
        s.moments = [1.0, 2.0, 3.0];
        assert!(symmetry_axis(&s).unwrap_err().contains("--axis"));
        s.moments = [3.0, 3.0, 3.0];
        assert!(symmetry_axis(&s).unwrap_err().contains("--axis"));
    }

    // Value: protects=a thread's axis is only taken from an inertia the kernel knows; fails_when=the
    // error of the inertia stops at the survey and the axis of an unmeasured body is printed as
    // found; why_new=the survey had no error; seam=none; no_claim=which bodies the kernel cannot
    // measure (none of the examples).
    #[test]
    fn no_axis_is_taken_from_an_inertia_that_is_not_known() {
        let mut s = M6_PRINTED.survey();
        s.inertia_error = 1e-6;
        assert!(symmetry_axis(&s).is_ok());
        for error in [1e-3, f64::INFINITY, f64::NAN] {
            s.inertia_error = error;
            assert!(symmetry_axis(&s).unwrap_err().contains("closely enough"));
        }
    }

    #[test]
    fn a_line_through_a_body_reports_both_sides() {
        let mut cast = |rays: &[[f64; 6]]| -> Result<Vec<Vec<f64>>, String> {
            // a slab 2 <= x <= 5 seen from x = 3 along +x and -x
            Ok(rays
                .iter()
                .map(|r| if r[3] > 0.0 { vec![2.0] } else { vec![1.0] })
                .collect())
        };
        let t = ray_report(&mut cast, [3.0, 0.0, 0.0], [2.0, 0.0, 0.0]).unwrap();
        assert_eq!(t, vec![-1.0, 2.0]);
        assert!(ray_report(&mut cast, [0.0; 3], [0.0; 3]).is_err());
    }

    #[test]
    fn sampled_lines_and_arcs_are_recognised() {
        let line = SectionCurve {
            kind: CurveKind::Other,
            points: (0..=10)
                .map(|i| [0.0, f64::from(i), 2.0 * f64::from(i)])
                .collect(),
            circle: None,
        };
        assert!(matches!(
            classify_curve(0, &line),
            Planar::Line { exact: false, .. }
        ));
        let arc = SectionCurve {
            kind: CurveKind::Other,
            points: (0..=10)
                .map(|i| {
                    let a = f64::from(i) * 0.1;
                    [1.0 + 2.0 * a.cos(), 5.0, 3.0 + 2.0 * a.sin()]
                })
                .collect(),
            circle: None,
        };
        match classify_curve(1, &arc) {
            Planar::Arc {
                centre,
                radius,
                exact: false,
                ..
            } => {
                assert!((centre[0] - 1.0).abs() < 1e-9 && (centre[1] - 3.0).abs() < 1e-9);
                assert!((radius - 2.0).abs() < 1e-9);
            }
            other => panic!("{other:?}"),
        }
        let wave = SectionCurve {
            kind: CurveKind::Other,
            points: (0..=20)
                .map(|i| [f64::from(i), (f64::from(i) * 0.7).sin(), 0.0])
                .collect(),
            circle: None,
        };
        assert!(matches!(classify_curve(2, &wave), Planar::Curve { .. }));
    }

    // Value: protects=a hit with the same material state on both sides is a touch and never
    // bounds a span (outside two tangent lobes, inside one bore-tangent block), and parity
    // classifies points of a closed body; fails_when=hits are paired as entry / exit, or a
    // touch inside material splits the span; why_new=no test classified line stretches;
    // seam=none; no_claim=the kernel's solid classifier (cli_inspect_ray_material covers it).
    #[test]
    fn touches_never_bound_a_material_span() {
        // Tangent to two lobes: outside on every stretch.
        let m = line_material(&[20.0, 38.0], &[false]).expect("states");
        assert_eq!(m.touch, [true, true]);
        assert!(m.spans.is_empty());
        // In material, touching a bore from inside at 20: one span.
        let m = line_material(&[5.0, 20.0, 35.0], &[true, true]).expect("states");
        assert_eq!(m.touch, [false, true, false]);
        assert_eq!(m.spans, [(5.0, 35.0)]);
        // Two lobes crossed.
        let m = line_material(&[15.0, 25.0, 33.0, 43.0], &[true, false, true]).expect("states");
        assert_eq!(m.spans, [(15.0, 25.0), (33.0, 43.0)]);
        assert!(m.touch.iter().all(|t| !t));
        // One hit alone is a touch; a wrong state count is refused.
        assert_eq!(line_material(&[3.0], &[]).expect("states").touch, [true]);
        assert!(line_material(&[1.0, 2.0], &[]).is_err());
        assert_eq!(
            stretch_midpoints([0.0, 1.0, 0.0], [1.0, 0.0, 0.0], &[2.0, 4.0, 10.0]),
            [[3.0, 1.0, 0.0], [7.0, 1.0, 0.0]]
        );
        // Parity against the unit cube [0, 1]³ (exact ray / box crossings).
        let mut cube = |rays: &[[f64; 6]]| -> Result<Vec<Vec<f64>>, String> {
            Ok(rays
                .iter()
                .map(|r| {
                    let (mut lo, mut hi) = (f64::NEG_INFINITY, f64::INFINITY);
                    for k in 0..3 {
                        let (o, d) = (r[k], r[k + 3]);
                        let (a, b) = ((0.0 - o) / d, (1.0 - o) / d);
                        lo = lo.max(a.min(b));
                        hi = hi.min(a.max(b));
                    }
                    [lo, hi]
                        .into_iter()
                        .filter(|t| *t >= 0.0 && lo <= hi)
                        .collect()
                })
                .collect())
        };
        assert_eq!(
            inside_by_parity(&mut cube, &[[0.5, 0.5, 0.5], [2.0, 0.5, 0.5]]),
            Ok(vec![true, false])
        );
    }

    // Value: protects=a direction is normalized without overflow or underflow and a ray with
    // a huge direction is cast along it; fails_when=`norm` squares the components first
    // (`1e200` → infinite length → a zero vector; `1e-200` → zero length → refused);
    // why_new=no test used an extreme direction; seam=none; no_claim=extreme origins.
    #[test]
    fn a_huge_or_tiny_direction_normalizes() {
        assert_eq!(unit_dir([1e200, 0.0, 0.0]), Some([1.0, 0.0, 0.0]));
        assert_eq!(unit_dir([0.0, -1e-200, 0.0]), Some([0.0, -1.0, 0.0]));
        let d = unit_dir([3e300, 4e300, 0.0]).expect("a direction");
        assert!(
            (d[0] - 0.6).abs() < 1e-15 && (d[1] - 0.8).abs() < 1e-15,
            "{d:?}"
        );
        assert_eq!(unit_dir([0.0, 0.0, 0.0]), None);
        assert_eq!(unit_dir([f64::INFINITY, 0.0, 0.0]), None);
        assert_eq!(unit_dir([f64::NAN, 1.0, 0.0]), None);
        let mut seen: Vec<[f64; 6]> = Vec::new();
        let mut cast = |r: &[[f64; 6]]| -> Result<Vec<Vec<f64>>, String> {
            seen.extend_from_slice(r);
            Ok(vec![vec![2.0], vec![]])
        };
        assert_eq!(
            ray_report(&mut cast, [0.0; 3], [1e200, 0.0, 0.0]),
            Ok(vec![2.0])
        );
        assert_eq!(seen[0], [0.0, 0.0, 0.0, 1.0, 0.0, 0.0]);
    }

    /// The four faces of the tetrahedron with corners `o`, `o + x`, `o + y`, `o + z`.
    fn tetra(o: [f64; 3]) -> Vec<MeshTriangle> {
        let [a, b, c, d] = [
            o,
            [o[0] + 1.0, o[1], o[2]],
            [o[0], o[1] + 1.0, o[2]],
            [o[0], o[1], o[2] + 1.0],
        ];
        vec![[a, c, b], [a, b, d], [a, d, c], [b, c, d]]
    }

    // Value: protects=a mesh splits into its corner-connected bodies, ordered by their lowest
    // corner whatever the file order, with degenerate triangles joining nothing and `-0.0` one
    // corner with `0.0`; fails_when=the split joins by triangle adjacency in file order, keeps
    // file order, lets a degenerate triangle (dropped by the kernel) bridge two bodies, or
    // tells `-0.0` from `0.0`; why_new=no test split a mesh; seam=none; no_claim=what the
    // kernel measures on each body (cli_inspect_stl_bodies covers that).
    #[test]
    fn a_mesh_splits_into_its_connected_bodies_in_a_fixed_order() {
        // The far body first in the file, then a degenerate triangle touching both bodies,
        // then the near body.
        let mut tris = tetra([10.0, 0.0, 0.0]);
        tris.push([[1.0, 0.0, 0.0], [1.0, 0.0, 0.0], [10.0, 0.0, 0.0]]);
        tris.extend(tetra([0.0, 0.0, 0.0]));
        let bodies = mesh_bodies(&tris).expect("decided");
        assert_eq!(bodies, [vec![5, 6, 7, 8], vec![0, 1, 2, 3]]);
        // Reordering the triangles keeps the bodies' order.
        let mut rev = tris.clone();
        rev.reverse();
        let got: Vec<Vec<usize>> = mesh_bodies(&rev)
            .expect("decided")
            .into_iter()
            .map(|b| {
                let mut b: Vec<usize> = b.into_iter().map(|i| tris.len() - 1 - i).collect();
                b.sort_unstable();
                b
            })
            .collect();
        assert_eq!(got, bodies);
        // Two triangles sharing ONE corner, written `0` in one and `-0` in the other, are one
        // body.
        let fan: Vec<MeshTriangle> = vec![
            [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
            [[-0.0, 0.0, 0.0], [0.0, 0.0, 1.0], [-1.0, 0.0, 1.0]],
        ];
        assert_eq!(mesh_bodies(&fan), Ok(vec![vec![0, 1]]));
        // One connected mesh is one body.
        assert_eq!(
            mesh_bodies(&tetra([0.0, 0.0, 0.0])),
            Ok(vec![vec![0, 1, 2, 3]])
        );
        assert_eq!(mesh_bodies(&[]), Ok(Vec::new()));
    }

    /// The twelve triangles of the box `o .. o + s`, wound outward (or inward: a cavity).
    fn box_tris(o: [f64; 3], s: [f64; 3], outward: bool) -> Vec<MeshTriangle> {
        let p = |dx: f64, dy: f64, dz: f64| [o[0] + dx * s[0], o[1] + dy * s[1], o[2] + dz * s[2]];
        let sides = [
            [p(0., 0., 0.), p(0., 1., 0.), p(1., 1., 0.), p(1., 0., 0.)],
            [p(0., 0., 0.), p(1., 0., 0.), p(1., 0., 1.), p(0., 0., 1.)],
            [p(0., 1., 0.), p(0., 1., 1.), p(1., 1., 1.), p(1., 1., 0.)],
            [p(0., 0., 0.), p(0., 0., 1.), p(0., 1., 1.), p(0., 1., 0.)],
            [p(1., 0., 0.), p(1., 1., 0.), p(1., 1., 1.), p(1., 0., 1.)],
            [p(0., 0., 1.), p(1., 0., 1.), p(1., 1., 1.), p(0., 1., 1.)],
        ];
        sides
            .iter()
            .flat_map(|c| [[c[0], c[1], c[2]], [c[0], c[2], c[3]]])
            .map(|[a, b, c]| if outward { [a, b, c] } else { [a, c, b] })
            .collect()
    }

    // Value: protects=a hollow mesh (a closed shell wound inward inside a closed one) is ONE
    // body, a loose part inside its cavity and an outward solid inside another its own
    // bodies, a zero-area facet makes no body, and corners within the kernel's sewing
    // tolerance are one vertex; fails_when=every connected component is its own body (the
    // cavity a second body), a collinear facet or a crack below 1e-6 splits the mesh;
    // why_new=no test had a cavity, a collinear facet or near-equal corners; seam=none;
    // no_claim=what the kernel measures on each body (cli_inspect_stl_bodies covers that).
    #[test]
    fn a_cavity_is_part_of_its_body_and_a_flat_facet_or_a_crack_is_nothing() {
        let cube = box_tris([0.0; 3], [10.0; 3], true);
        let void = box_tris([3.0; 3], [4.0; 3], false);
        let mut hollow = void.clone();
        hollow.extend(cube.iter().copied());
        // The cavity first in the file: still one body, its triangles in file order.
        assert_eq!(
            mesh_bodies(&hollow),
            Ok(vec![(0..24).collect::<Vec<usize>>()])
        );
        // A loose ball (a box wound outward) inside the cavity is a body of its own.
        let mut rattle = hollow.clone();
        rattle.extend(box_tris([4.0; 3], [1.0; 3], true));
        assert_eq!(
            mesh_bodies(&rattle),
            Ok(vec![(0..24).collect::<Vec<usize>>(), (24..36).collect()])
        );
        // An OUTWARD solid inside another (overlapping parts, not a void) is its own body.
        let mut nested = cube.clone();
        nested.extend(box_tris([3.0; 3], [4.0; 3], true));
        assert_eq!(
            mesh_bodies(&nested),
            Ok(vec![(0..12).collect::<Vec<usize>>(), (12..24).collect()])
        );
        // A facet whose three distinct corners lie on one line, far off: no body.
        let mut flat = cube.clone();
        flat.push([[50.0, 0.0, 0.0], [51.0, 1.0, 1.0], [53.0, 3.0, 3.0]]);
        assert_eq!(
            mesh_bodies(&flat),
            Ok(vec![(0..12).collect::<Vec<usize>>()])
        );
        // The top side's corners written 1e-7 higher (its two triangles share no exact corner
        // with the rest): the same vertices, one body.
        let cracked: Vec<MeshTriangle> = cube
            .iter()
            .enumerate()
            .map(|(i, t)| {
                if i >= 10 {
                    t.map(|p| [p[0], p[1], p[2] + 1e-7])
                } else {
                    *t
                }
            })
            .collect();
        assert_eq!(
            mesh_bodies(&cracked),
            Ok(vec![(0..12).collect::<Vec<usize>>()])
        );
    }

    // Value: protects=an STL body written back by `ascii_stl` reads as the very same corners
    // (bit for bit), and binary and ASCII files are told apart by the kernel's rule;
    // fails_when=the writer rounds coordinates, or a binary file starting `solid` is read as
    // ASCII; why_new=no test parsed STL bytes; seam=none; no_claim=files the kernel rejects.
    #[test]
    fn an_stl_body_round_trips_exactly_and_both_formats_parse() {
        let tris: Vec<MeshTriangle> = vec![
            [
                [0.1, -2.5e-7, 1.0 / 3.0],
                [123456.789, 0.0, -0.0],
                [1e-300, 7.0, 2.0],
            ],
            [
                [0.1, -2.5e-7, 1.0 / 3.0],
                [5.0, 6.0, 7.0],
                [1e-300, 7.0, 2.0],
            ],
        ];
        let text = ascii_stl(&tris, &[0, 1]);
        let back = parse_stl(text.as_bytes()).expect("parse");
        assert_eq!(back.len(), 2);
        for (a, b) in back.iter().zip(&tris) {
            for (p, q) in a.iter().zip(b) {
                assert_eq!(corner_key(*p), corner_key(*q), "{p:?} vs {q:?}");
            }
        }
        // A binary STL whose header starts with `solid` (as many exporters write it).
        let mut bin = b"solid binary".to_vec();
        bin.resize(80, b' ');
        bin.extend(2u32.to_le_bytes());
        for t in tetra([1.0, 2.0, 3.0]).iter().take(2) {
            bin.extend([0u8; 12]);
            for p in t {
                for x in p {
                    bin.extend((*x as f32).to_le_bytes());
                }
            }
            bin.extend([0u8; 2]);
        }
        // The facet bytes hold a byte above `~` (an f32 of 1.0 is 0x3F800000).
        let got = parse_stl(&bin).expect("binary");
        assert_eq!(got, tetra([1.0, 2.0, 3.0])[..2]);
        // A binary file shorter than its facet count says is refused, not misread.
        let short = &bin[..bin.len() - 10];
        assert!(parse_stl(short).is_err());
        // An ASCII facet missing a corner is refused.
        let bad = "solid x\nfacet normal 0 0 0\nouter loop\nvertex 0 0 0\nvertex 1 0 0\nendloop\nendfacet\nendsolid x\n";
        assert!(parse_stl(bad.as_bytes()).is_err());
    }
}
