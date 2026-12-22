//! # `path_frame` — the profile frame of a sweep path at an arc length (pure Rust)
//!
//! The PATH FRAME at spine arc length `s` is exactly the frame `sweep(profile, path)` seats
//! the profile in there: a part placed in it (`on_path`) coincides with a sweep of the same
//! section at that `s`, so things built by sweeping and things placed along the path fit by
//! construction. No kernel calls, no I/O, no `HashMap`, every loop bounded; deterministic.
//!
//! - **Point paths** (`point_path` / `closed_point_path`, and a `sub_path` of one): the frame
//!   of [`crate::route::Route`] — the kernel's own spine (OCCT `GeomAPI_Interpolate` on the
//!   chord-length parameters) and `up` field (fixed, or the per-point Catmull-Rom blend). The
//!   origin is on the spine, local `+Z` the unit tangent, local `+Y` the `up` in force there
//!   minus its along-path part, local `+X = Y × Z`. The shim (`sweep_point_path`) seats the
//!   section in exactly that frame at every stretch boundary and guides the pipe between them
//!   with an auxiliary spine displaced along the same projected `up` (normal-plane mode), so
//!   the swept section follows it everywhere (`datum-occt/tests/path_frame.rs` measures it).
//! - **Segment paths** (`segment_path`, and a `sub_path` of one): the same upright frame with
//!   `up` = `+Z` on the exact lines and arcs of [`crate::segment_path::SegmentPath`] (a
//!   transition's on its spline), carried along each line and round each arc as a rigid body,
//!   which is how the kernel sweeps it.
//! - **Arc paths**: the arc in the X-Z plane from the origin, tangent `+Z`, turning toward
//!   `+X`; the kernel sweeps it in Frenet mode, i.e. the profile turns about the `+Y` axis
//!   through the centre `(radius, 0, 0)`: local `X = (cos θ, 0, −sin θ)`, `Y = +Y`, `Z` the
//!   tangent, `θ = s / radius`.
//! - **Helix paths**: the helix's AXIAL section (LANGUAGE.md `sweep` along a helix): local
//!   `+X` radially outward, local `+Y` along the axis (`+Z`), origin on the helix — the start
//!   seat (local `(x, y, 0)` → world `(x, 0, y)`) screwed about the axis through
//!   `(−radius, 0, 0)` by `θ = s / √(radius² + (pitch / 2π)²)`, rising `pitch · θ / 2π`.
//!   (Local `+Z` is NOT the tangent there: it is `X × Y`, the section plane's normal.)
//!
//! On top of the frame: the LOCUS of a frame-fixed point `p` (what [`Rail::locus_point`]
//! traces as `s` runs), its true arc length (adaptive Gauss-Legendre on the spine parameter,
//! [`LocusTable`]), the spine stations at which `p` has advanced a given distance along its
//! own locus ([`Rail::stations`]), a dense point-path TRACE of the locus whose interpolating
//! spline stays within [`TRACE_TOL`] of it ([`Rail::trace`]), and the exact sweep fold test
//! of a section point ([`Rail::first_fold`]). The mechanism solver can call [`Rail::frame`]
//! directly — it needs no kernel.

use crate::geom::{PathUp, PointPathSpec, MAX_POINT_PATH_POINTS};
use crate::ir::{Design, Path, PathId};
use crate::route::{Route, RouteError};
use crate::segment_path::SegmentPath;

/// A 3-vector (mm or unit-less).
pub type V3 = [f64; 3];

fn add(a: V3, b: V3) -> V3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn scale(a: V3, k: f64) -> V3 {
    [a[0] * k, a[1] * k, a[2] * k]
}
fn dot(a: V3, b: V3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: V3, b: V3) -> V3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
fn norm(a: V3) -> f64 {
    dot(a, a).sqrt()
}

/// Gauss-Legendre 5-point nodes on `[-1, 1]` and their weights.
const GL_X: [f64; 5] = [
    -0.906_179_845_938_664,
    -0.538_469_310_105_683,
    0.0,
    0.538_469_310_105_683,
    0.906_179_845_938_664,
];
const GL_W: [f64; 5] = [
    0.236_926_885_056_189,
    0.478_628_670_499_366,
    0.568_888_888_888_889,
    0.478_628_670_499_366,
    0.236_926_885_056_189,
];

/// The locus arc length of one adaptive panel is accepted when splitting it changes the
/// integral by at most this (mm) per mm of spine parameter: the whole table is within
/// about `LOCUS_TOL · length` of the true locus length (1e-7 mm on a metre).
pub const LOCUS_TOL: f64 = 1e-10;
/// The deepest adaptive split of one breakpoint segment.
const LOCUS_MAX_DEPTH: u32 = 32;
/// The most adaptive panels one locus table may hold (bounds the work).
pub const LOCUS_MAX_PANELS: usize = 2_000_000;
/// A traced point whose locus speed falls below this fraction of the spine's speed
/// STALLS: its locus has (nearly) a cusp there and no spacing along it is defined.
pub const LOCUS_STALL: f64 = 1e-3;
/// The most stations [`Rail::stations`] returns.
pub const MAX_STATIONS: usize = 10_000;
/// A trace's interpolating spline stays within this (mm) of the true locus at every
/// checked point (span quarter, mid and three-quarter points). The promise is 1e-3 mm;
/// the target leaves room for what lies between the checked points.
pub const TRACE_TOL: f64 = 2.5e-4;
/// Refinement rounds of a trace before it gives up.
const TRACE_ROUNDS: usize = 12;

/// The rigid frame a profile is seated in at one station: `origin` plus the unit local
/// axes in world coordinates (`x`, `y` in the profile plane, `z` its normal; right-handed).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PathFrame {
    /// The frame origin (mm): the spine point (a helix: the point on the helix).
    pub origin: V3,
    /// The profile's local `+X`.
    pub x: V3,
    /// The profile's local `+Y`.
    pub y: V3,
    /// The profile's local `+Z` (`x × y`; on a point path or an arc, the unit tangent).
    pub z: V3,
}

impl PathFrame {
    /// The world position of the frame-local point `p` (mm).
    pub fn point(&self, p: V3) -> V3 {
        add(
            self.origin,
            add(
                scale(self.x, p[0]),
                add(scale(self.y, p[1]), scale(self.z, p[2])),
            ),
        )
    }

    /// The world direction of the frame-local direction `d`.
    pub fn dir(&self, d: V3) -> V3 {
        add(
            scale(self.x, d[0]),
            add(scale(self.y, d[1]), scale(self.z, d[2])),
        )
    }

    /// The rotation as a row-major matrix whose COLUMNS are `x`, `y`, `z`.
    pub fn matrix(&self) -> [[f64; 3]; 3] {
        let (x, y, z) = (self.x, self.y, self.z);
        [[x[0], y[0], z[0]], [x[1], y[1], z[1]], [x[2], y[2], z[2]]]
    }

    /// This frame composed with a frame-local rigid map: the frame whose axes are this
    /// frame's images of `local`'s axes and whose origin is this frame's image of
    /// `local.origin`.
    pub fn compose(&self, local: &PathFrame) -> PathFrame {
        PathFrame {
            origin: self.point(local.origin),
            x: self.dir(local.x),
            y: self.dir(local.y),
            z: self.dir(local.z),
        }
    }
}

/// The rotation of a (proper, orthonormal) row-major matrix as `(unit axis, angle)` with
/// `angle` in `[0, π]` — what `rotate(solid, ax, ay, az, angle)` takes. The identity is
/// `((0, 0, 1), 0)`. Robust near `0` and `π` (Shepperd's quaternion extraction).
pub fn axis_angle(m: &[[f64; 3]; 3]) -> (V3, f64) {
    let tr = m[0][0] + m[1][1] + m[2][2];
    // Quaternion (w, x, y, z), the largest component first for stability.
    let (w, x, y, z);
    if tr >= m[0][0] && tr >= m[1][1] && tr >= m[2][2] {
        let r = (1.0 + tr).max(0.0).sqrt();
        let s = 0.5 / r;
        w = 0.5 * r;
        x = (m[2][1] - m[1][2]) * s;
        y = (m[0][2] - m[2][0]) * s;
        z = (m[1][0] - m[0][1]) * s;
    } else if m[0][0] >= m[1][1] && m[0][0] >= m[2][2] {
        let r = (1.0 + m[0][0] - m[1][1] - m[2][2]).max(0.0).sqrt();
        let s = 0.5 / r;
        x = 0.5 * r;
        w = (m[2][1] - m[1][2]) * s;
        y = (m[0][1] + m[1][0]) * s;
        z = (m[0][2] + m[2][0]) * s;
    } else if m[1][1] >= m[2][2] {
        let r = (1.0 - m[0][0] + m[1][1] - m[2][2]).max(0.0).sqrt();
        let s = 0.5 / r;
        y = 0.5 * r;
        w = (m[0][2] - m[2][0]) * s;
        x = (m[0][1] + m[1][0]) * s;
        z = (m[1][2] + m[2][1]) * s;
    } else {
        let r = (1.0 - m[0][0] - m[1][1] + m[2][2]).max(0.0).sqrt();
        let s = 0.5 / r;
        z = 0.5 * r;
        w = (m[1][0] - m[0][1]) * s;
        x = (m[0][2] + m[2][0]) * s;
        y = (m[1][2] + m[2][1]) * s;
    }
    let (w, v) = if w < 0.0 {
        (-w, [-x, -y, -z])
    } else {
        (w, [x, y, z])
    };
    let sn = norm(v);
    if sn < 1e-300 {
        return ([0.0, 0.0, 1.0], 0.0);
    }
    (scale(v, 1.0 / sn), 2.0 * sn.atan2(w))
}

/// The angle (rad, in `[0, π]`) of the rotation from the axes `a` to the axes `b` ([`PathFrame::matrix`]).
fn matrix_angle(a: &[[f64; 3]; 3], b: &[[f64; 3]; 3]) -> f64 {
    let r: [[f64; 3]; 3] =
        std::array::from_fn(|i| std::array::from_fn(|j| (0..3).map(|k| a[k][i] * b[k][j]).sum()));
    axis_angle(&r).1
}

/// Why a path's frames, locus or stations cannot be evaluated.
#[derive(Clone, Debug, PartialEq)]
pub enum RailError {
    /// The path itself is degenerate (`code` is its builder's E-code: `E0440` for an arc /
    /// helix, `E0494` for a point path).
    Invalid {
        /// The E-code of the defect.
        code: &'static str,
        /// What is wrong.
        message: String,
    },
    /// The upright frame is undefined (the path runs along `up`, a collapsing `up` blend,
    /// a cusp) — the kernel rejects the same sweep (`E0495`/`E0496`).
    Frame {
        /// What is wrong (names a point near the defect).
        message: String,
    },
    /// A traced point's locus stalls (a cusp of the locus) at spine arc length `s`.
    Stall {
        /// The spine arc length (mm, the path's own `s`).
        s: f64,
        /// The traced point there (mm).
        near: V3,
    },
    /// More of something than the cap allows.
    TooMany {
        /// What (`"stations"`, `"trace points"`, `"locus panels"`).
        what: &'static str,
        /// The cap.
        max: usize,
    },
    /// The trace did not reach [`TRACE_TOL`] within the point cap.
    TraceInaccurate {
        /// The worst deviation reached (mm).
        deviation: f64,
        /// At this spine arc length (mm).
        s: f64,
    },
}

fn fmt_point(p: &V3) -> String {
    format!("({:.3}, {:.3}, {:.3})", p[0], p[1], p[2])
}

impl std::fmt::Display for RailError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            RailError::Invalid { message, .. } | RailError::Frame { message } => {
                f.write_str(message)
            }
            RailError::Stall { s, near } => write!(
                f,
                "the traced point's line stalls at s = {s:.4} mm (near {}): the point sits on \
                 the axis the frame turns about there, so it does not advance along the path",
                fmt_point(near)
            ),
            RailError::TooMany { what, max } => write!(f, "more than {max} {what}"),
            RailError::TraceInaccurate { deviation, s } => write!(
                f,
                "the traced line cannot be followed within {TRACE_TOL} mm with at most \
                 {MAX_POINT_PATH_POINTS} points (deviation {deviation:.2e} mm near s = {s:.3} mm)"
            ),
        }
    }
}

impl std::error::Error for RailError {}

fn route_error(e: RouteError) -> RailError {
    match e {
        RouteError::InvalidPath(d) => RailError::Invalid {
            code: "E0494",
            message: format!("invalid point path: {d}"),
        },
        other => RailError::Frame {
            message: other.to_string(),
        },
    }
}

/// The spine a [`Rail`] follows.
#[derive(Clone, Debug)]
enum Spine {
    /// A point path: the kernel's spine and `up` field. The parameter is the route's. SHARED:
    /// a window ([`Rail::window`], a `sub_path`) reads its base's route, it does not copy it.
    Points(std::sync::Arc<Route>),
    /// A segment path. The parameter is the segment path's; SHARED like a point path's route.
    Segments(std::sync::Arc<SegmentPath>),
    /// An arc of `radius` through `angle` (rad). The parameter is the arc length.
    Arc { radius: f64, angle: f64 },
    /// A helix. The parameter is the arc length.
    Helix { radius: f64, pitch: f64 },
}

/// A path's frames by arc length: a whole path, or a `sub_path` window `[from, to]` of a
/// point or segment path's spine (its `s = 0` at `from`). See the module docs.
#[derive(Debug)]
pub struct Rail {
    spine: Spine,
    /// The window's start on the base spine (arc length, mm).
    from: f64,
    /// The window's length (mm).
    len: f64,
    /// Whether `s` wraps (an untrimmed closed loop or full-turn arc).
    closed: bool,
    /// The WORK done so far: frames evaluated (plus the points of every trial spline a
    /// trace fits). Deterministic — the evaluator charges fuel by it ([`Rail::work`]).
    work: std::sync::atomic::AtomicU64,
    /// A point path's cumulative turning, built once when first asked ([`Rail::turning`]).
    turned: std::sync::OnceLock<Option<TurnTable>>,
}

/// How far a point path's frame has turned from the rail's start at stations along it
/// ([`Rail::turning`]): between two of them it turns one way, by little.
#[derive(Debug)]
struct TurnTable {
    /// Arc lengths (mm, ascending from `0` to the rail's length).
    s: Vec<f64>,
    /// The frame's axes there.
    frame: Vec<[[f64; 3]; 3]>,
    /// The turning up to each (rad, `turn[0] = 0`, never falling).
    turn: Vec<f64>,
}

/// The pieces each stretch between two breakpoints is first read in for its turning, each at its
/// quarter points ([`Rail::turning`]). Between two points the tangent of a cubic turns less than
/// half a turn and the `up` blend runs from one direction to the next, so none hides a whole turn.
const TURN_PIECES: usize = 2;
/// A piece is halved (at most [`TURN_HALVINGS`] times) while it turns further than this (rad) ...
const TURN_PIECE_RAD: f64 = 0.1;
/// ... or while its quarters add up to more than the angle between its ends by more than this
/// share of it (and [`TURN_BACK_RAD`]): it bends back, or about another axis, on the way.
const TURN_BACK: f64 = 1e-4;
const TURN_BACK_RAD: f64 = 1e-7;
/// ... or while one quarter of it turns less than this share of what another does, and all of it
/// more than [`TURN_BACK_RAD`]: the turning slows to nothing inside it or beside it, where it may
/// turn round, and a turn back between two quarter points shows in no sum over them. (Within a
/// quarter beside a cusp some 1e-4 rad can still hide: 0.1 mm on an arm of a metre.)
const TURN_EVEN: f64 = 0.4;
const TURN_HALVINGS: usize = 24;

/// The parameter a frame's finite difference steps by, relative to the parameter range.
const FD_REL: f64 = 1e-5;

impl Rail {
    /// The rail of path `id` of `design`. A `sub_path` builds its base's whole spine here:
    /// a caller with many windows of one base builds the base once and takes each with
    /// [`Rail::window`] (the evaluator does, so a window's fuel is the base's, paid once).
    pub fn from_design(design: &Design, id: PathId) -> Result<Rail, RailError> {
        match design.paths.get(id.0) {
            None => Err(RailError::Invalid {
                code: "E0440",
                message: format!("internal error: dangling path id {}", id.0),
            }),
            Some(Path::Arc { radius, angle }) => Rail::arc(radius.value, angle.value),
            Some(Path::Helix {
                radius,
                pitch,
                turns,
            }) => Rail::helix(radius.value, pitch.value, turns.value),
            Some(Path::Points { points, closed, up }) => {
                let spec = crate::modeling::point_path_spec(points, *closed, up);
                Rail::points(&spec)
            }
            Some(Path::Segments {
                start,
                heading,
                segments,
            }) => {
                let spine =
                    SegmentPath::new(start, heading, segments).map_err(|e| RailError::Invalid {
                        code: "E0528",
                        message: format!("invalid segment path: {e}"),
                    })?;
                Ok(Rail::segments(std::sync::Arc::new(spine)))
            }
            Some(Path::Sub { base, from, to }) => {
                let whole = Rail::from_design(design, *base)?;
                whole.window(from.value, to.value)
            }
        }
    }

    /// The rail of a point path.
    pub fn points(spec: &PointPathSpec) -> Result<Rail, RailError> {
        let route = Route::from_point_path(spec).map_err(route_error)?;
        let len = route.length();
        Ok(Rail {
            closed: route.is_closed(),
            spine: Spine::Points(std::sync::Arc::new(route)),
            from: 0.0,
            len,
            work: Default::default(),
            turned: Default::default(),
        })
    }

    /// The rail of a segment path.
    pub fn segments(spine: std::sync::Arc<SegmentPath>) -> Rail {
        Rail {
            from: 0.0,
            len: spine.length(),
            spine: Spine::Segments(spine),
            closed: false,
            work: Default::default(),
            turned: Default::default(),
        }
    }

    /// The rail of `arc_path(radius, angle)` (radians).
    pub fn arc(radius: f64, angle: f64) -> Result<Rail, RailError> {
        if !(radius.is_finite() && radius > 0.0) {
            return Err(RailError::Invalid {
                code: "E0440",
                message: format!("an arc path needs a positive radius (got {radius} mm)"),
            });
        }
        if !(angle.is_finite() && angle > 0.0 && angle <= std::f64::consts::TAU + 1e-12) {
            return Err(RailError::Invalid {
                code: "E0440",
                message: format!("an arc path's angle must lie in (0, 2π] (got {angle} rad)"),
            });
        }
        Ok(Rail {
            spine: Spine::Arc { radius, angle },
            from: 0.0,
            len: radius * angle,
            closed: (angle - std::f64::consts::TAU).abs() < 1e-12,
            work: Default::default(),
            turned: Default::default(),
        })
    }

    /// The rail of `helix_path(radius, pitch, turns)`.
    pub fn helix(radius: f64, pitch: f64, turns: f64) -> Result<Rail, RailError> {
        if ![radius, pitch, turns]
            .iter()
            .all(|v| v.is_finite() && *v > 0.0)
        {
            return Err(RailError::Invalid {
                code: "E0440",
                message: "a helix path needs a positive radius, pitch and turn count".into(),
            });
        }
        let per_turn = (std::f64::consts::TAU * radius).hypot(pitch);
        Ok(Rail {
            spine: Spine::Helix { radius, pitch },
            from: 0.0,
            len: per_turn * turns,
            closed: false,
            work: Default::default(),
            turned: Default::default(),
        })
    }

    /// The window `[from, to]` (this rail's arc lengths) of a POINT- or SEGMENT-path rail as a
    /// rail of its own. An untrimmed closed loop accepts any `from` (wrapped) and `to` up to one lap
    /// past it; anything else must lie inside `[0, length]`. Arc and helix rails have no
    /// windows (`E0440` here; the evaluator reports its own code first). The window SHARES
    /// this rail's spine: it costs O(1) to build and to keep, whatever the base's points.
    pub fn window(&self, from: f64, to: f64) -> Result<Rail, RailError> {
        if !matches!(self.spine, Spine::Points(_) | Spine::Segments(_)) {
            return Err(RailError::Invalid {
                code: "E0440",
                message: "only a point path or a segment path has sub-paths".into(),
            });
        }
        let (a, b) = self.normalize_range(from, to).ok_or(RailError::Invalid {
            code: "E0440",
            message: format!("the window [{from}, {to}] mm lies outside the path"),
        })?;
        Ok(Rail {
            spine: self.spine.clone(),
            from: self.from + a,
            len: b - a,
            closed: false,
            work: Default::default(),
            turned: Default::default(),
        })
    }

    /// The work done on this rail so far (frames evaluated; deterministic): the evaluator
    /// charges a path query's fuel by how much it grew.
    pub fn work(&self) -> u64 {
        self.work.load(std::sync::atomic::Ordering::Relaxed)
    }

    fn add_work(&self, n: u64) {
        self.work.fetch_add(n, std::sync::atomic::Ordering::Relaxed);
    }

    /// The arc length (mm).
    pub fn length(&self) -> f64 {
        self.len
    }

    /// Whether arc lengths wrap (a whole closed loop).
    pub fn is_closed(&self) -> bool {
        self.closed
    }

    /// The canonical form of the arc-length range `[s0, s1]` on this rail, or `None` when
    /// it does not fit: on an open rail `0 ≤ s0 ≤ s1 ≤ length` (a hair of slack at the
    /// ends is clamped); on a closed one `s0` is wrapped into `[0, length)` and
    /// `0 ≤ s1 - s0 ≤ length`.
    pub fn normalize_range(&self, s0: f64, s1: f64) -> Option<(f64, f64)> {
        if !(s0.is_finite() && s1.is_finite()) || s1 < s0 {
            return None;
        }
        let slack = 1e-9 * self.len.max(1.0);
        if self.closed {
            let w = s0.rem_euclid(self.len);
            let w = if w >= self.len { 0.0 } else { w };
            let span = s1 - s0;
            if span > self.len + slack {
                return None;
            }
            return Some((w, w + span.min(self.len)));
        }
        if s0 < -slack || s1 > self.len + slack {
            return None;
        }
        Some((s0.max(0.0), s1.min(self.len)))
    }

    /// The stretch `[from, to]` moved by whole laps so that it starts inside a loop's first
    /// one, `[0, length)` (a hair before the seam is the seam): the form a
    /// [`Path::Sub`] stores and the kernel sweeps. An open rail's is itself.
    pub fn into_first_lap(&self, from: f64, to: f64) -> (f64, f64) {
        if !self.closed {
            return (from, to);
        }
        let slack = 1e-9 * self.len.max(1.0);
        let lap = ((from + slack) / self.len).floor() * self.len;
        ((from - lap).max(0.0), to - lap)
    }

    /// Whether `s` is a station of this rail (closed: any finite `s`; open: inside
    /// `[0, length]` with a hair of slack).
    pub fn accepts(&self, s: f64) -> bool {
        if !s.is_finite() {
            return false;
        }
        self.closed || (s >= -1e-9 * self.len.max(1.0) && s <= self.len * (1.0 + 1e-9) + 1e-9)
    }

    /// The base-spine arc length of this rail's `s` (clamped into an open rail).
    fn base_s(&self, s: f64) -> f64 {
        if self.closed {
            self.from + s
        } else {
            self.from + s.clamp(0.0, self.len)
        }
    }

    /// The spine parameter at this rail's arc length `s` (unwrapped on a loop).
    fn u_of(&self, s: f64) -> f64 {
        let b = self.base_s(s);
        match &self.spine {
            Spine::Points(r) => r.param_at_arc(b),
            Spine::Segments(p) => p.param_at_arc(b),
            _ => b,
        }
    }

    /// This rail's arc length at spine parameter `u` (unwrapped).
    fn s_of(&self, u: f64) -> f64 {
        let b = match &self.spine {
            Spine::Points(r) => r.arc_at_param(u),
            Spine::Segments(p) => p.arc_at_param(u),
            _ => u,
        };
        b - self.from
    }

    /// The spine parameter domain inside which frames exist (an open spine's ends).
    fn u_domain(&self) -> Option<(f64, f64)> {
        match &self.spine {
            Spine::Points(r) if !r.is_closed() => Some((0.0, r.param_length())),
            Spine::Points(_) => None,
            Spine::Segments(p) => Some((0.0, p.param_length())),
            Spine::Arc { radius, angle } => {
                if (angle - std::f64::consts::TAU).abs() < 1e-12 {
                    None
                } else {
                    Some((0.0, radius * angle))
                }
            }
            // A helix rail is never windowed: its domain is the whole spine.
            Spine::Helix { .. } => Some((0.0, self.from + self.len)),
        }
    }

    /// The spine's parameter scale (for finite-difference steps).
    fn u_scale(&self) -> f64 {
        match &self.spine {
            Spine::Points(r) => r.param_length().max(1.0),
            Spine::Segments(p) => p.param_length().max(1.0),
            _ => (self.from + self.len).max(1.0),
        }
    }

    /// The breakpoints (where the spine or `up` blend is only C1/C2) strictly inside
    /// `(ua, ub)` (unwrapped), ascending.
    fn breaks(&self, ua: f64, ub: f64) -> Vec<f64> {
        if let Spine::Segments(p) = &self.spine {
            return p.breaks(ua, ub);
        }
        let mut out = Vec::new();
        if let Spine::Points(r) = &self.spine {
            let knots = r.point_params();
            let period = r.param_length();
            if r.is_closed() {
                // Saturating: the casts saturate far from the origin, a `± 1` must not
                // overflow there (callers pass at most a lap or two of range).
                let lap0 = ((ua / period).floor() as i64).saturating_sub(1);
                let lap1 = ((ub / period).ceil() as i64).saturating_add(1);
                for lap in lap0..=lap1 {
                    for &k in &knots[..knots.len() - 1] {
                        let u = k + lap as f64 * period;
                        if u > ua && u < ub {
                            out.push(u);
                        }
                    }
                }
            } else {
                out.extend(knots.iter().copied().filter(|&k| k > ua && k < ub));
            }
        }
        out.sort_by(f64::total_cmp);
        out.dedup();
        out
    }

    /// The frame at spine parameter `u` (unwrapped).
    fn frame_u(&self, u: f64) -> Result<PathFrame, RailError> {
        self.add_work(1);
        match &self.spine {
            Spine::Points(r) => {
                let f = r.frame_at_param(u).map_err(route_error)?;
                Ok(PathFrame {
                    origin: f.origin,
                    x: f.lateral,
                    y: f.up,
                    z: f.tangent,
                })
            }
            Spine::Segments(p) => Ok(p.frame_at_param(u)),
            Spine::Arc { radius, .. } => {
                let t = u / radius;
                let (s, c) = t.sin_cos();
                Ok(PathFrame {
                    origin: [radius * (1.0 - c), 0.0, radius * s],
                    x: [c, 0.0, -s],
                    y: [0.0, 1.0, 0.0],
                    z: [s, 0.0, c],
                })
            }
            Spine::Helix { radius, pitch, .. } => {
                let k = (radius * radius + (pitch / std::f64::consts::TAU).powi(2)).sqrt();
                let t = u / k;
                let (s, c) = t.sin_cos();
                // Rz(t) · Rx(90°): local x → (c, s, 0), local y → (0, 0, 1), local z →
                // Rz(t)·(0, -1, 0) = (s, -c, 0).
                Ok(PathFrame {
                    origin: [
                        radius * c - radius,
                        radius * s,
                        pitch * t / std::f64::consts::TAU,
                    ],
                    x: [c, s, 0.0],
                    y: [0.0, 0.0, 1.0],
                    z: [s, -c, 0.0],
                })
            }
        }
    }

    /// The path frame at this rail's arc length `s` (wrapped on a loop; clamped into an
    /// open rail — check [`Rail::accepts`] first).
    pub fn frame(&self, s: f64) -> Result<PathFrame, RailError> {
        self.frame_u(self.u_of(s))
    }

    /// The angle (rad) the frame TURNS THROUGH between arc lengths `s0` and `s1` (in either
    /// order): every bend, climb and bank on the way added up, whether or not a later one undoes
    /// it. Not the angle between the two frames ([`Rail::angle`], never more than this) — that is
    /// `0` a lap of a loop apart, and a whole number of laps along an open path that traces one
    /// circle again and again. Past an open path's ends the frame runs straight on (no turning);
    /// on a loop laps add up. `None` where it cannot be read.
    ///
    /// A point path's is added up over stations close enough that the frame turns one way
    /// between two (to [`TURN_BACK`] of it; closer and closer where it turns round, down to
    /// [`TURN_BACK_RAD`] in all), from the frames at `s0` and `s1` themselves.
    pub fn turning(&self, s0: f64, s1: f64) -> Option<f64> {
        if !(s0.is_finite() && s1.is_finite()) {
            return None;
        }
        let (a, b) = (s0.min(s1), s0.max(s1));
        let on = |s: f64| {
            if self.closed {
                s
            } else {
                s.clamp(0.0, self.len)
            }
        };
        let (a, b) = (on(a), on(b));
        let evenly = match &self.spine {
            Spine::Arc { radius, .. } => Some(*radius),
            Spine::Helix { radius, pitch } => Some(radius.hypot(pitch / std::f64::consts::TAU)),
            Spine::Points(_) | Spine::Segments(_) => None,
        };
        if let Some(radius) = evenly {
            return Some((b - a) / radius).filter(|t| t.is_finite());
        }
        let table = self.turned.get_or_init(|| self.turn_table()).as_ref()?;
        let last = table.s.len() - 1;
        // The lap of `s`, and where on it.
        let place = |s: f64| {
            let lap = if self.closed {
                (s / self.len).floor()
            } else {
                0.0
            };
            (lap, (s - lap * self.len).clamp(0.0, self.len))
        };
        // The first station from `a` on, the last one up to `b`.
        let ((lap_a, at_a), (lap_b, at_b)) = (place(a), place(b));
        let ka = table.s.partition_point(|&x| x < at_a).min(last);
        let kb = table.s.partition_point(|&x| x <= at_b).max(1) - 1;
        let (fa, fb) = (self.frame(a).ok()?.matrix(), self.frame(b).ok()?.matrix());
        // Of a piece that turns too little to say where it turns round, all it turns.
        let whole = |end: usize| -> f64 {
            match table.turn.get(end.wrapping_sub(1)..=end) {
                Some(&[from, to]) if to - from <= TURN_BACK_RAD => to - from,
                _ => 0.0,
            }
        };
        let t = if lap_a < lap_b || (lap_a == lap_b && ka <= kb) {
            whole(ka)
                + matrix_angle(&fa, &table.frame[ka])
                + (lap_b - lap_a) * table.turn[last]
                + (table.turn[kb] - table.turn[ka])
                + matrix_angle(&table.frame[kb], &fb)
                + whole(kb + 1)
        } else {
            matrix_angle(&fa, &fb) + whole(ka)
        };
        t.is_finite().then_some(t.max(0.0))
    }

    /// The angle (rad, up to half a turn) between the frames at arc lengths `s0` and `s1`.
    pub fn angle(&self, s0: f64, s1: f64) -> Option<f64> {
        if !(s0.is_finite() && s1.is_finite()) {
            return None;
        }
        let (a, b) = (self.frame(s0).ok()?, self.frame(s1).ok()?);
        Some(matrix_angle(&a.matrix(), &b.matrix())).filter(|t| t.is_finite())
    }

    /// The cumulative turning over the whole rail ([`TurnTable`]). `None`: a frame is undefined.
    fn turn_table(&self) -> Option<TurnTable> {
        let (ua, ub) = (self.u_of(0.0), {
            let u = self.u_of(self.len);
            // (A whole lap's end is its start a parameter period on.)
            match &self.spine {
                Spine::Points(r) if self.closed && u <= self.u_of(0.0) => u + r.param_length(),
                _ => u,
            }
        });
        let mut knots = vec![ua];
        knots.extend(self.breaks(ua, ub));
        knots.push(ub);
        let at = |u: f64| Some(self.frame_u(u).ok()?.matrix());
        let first = at(ua)?;
        let mut table = TurnTable {
            s: vec![0.0],
            frame: vec![first],
            turn: vec![0.0],
        };
        let mut sum = 0.0;
        let mut last = first;
        for w in knots.windows(2) {
            for i in 0..TURN_PIECES {
                let u = |k: usize| w[0] + (w[1] - w[0]) * k as f64 / TURN_PIECES as f64;
                // The pieces still to be read, the next one last: `(from, to, frame at to, halvings)`.
                let mut open = vec![(u(i), u(i + 1), at(u(i + 1))?, 0)];
                while let Some((u0, u1, end, halvings)) = open.pop() {
                    let q = |k: f64| u0 + (u1 - u0) * k;
                    let mid = at(q(0.5))?;
                    let four = [at(q(0.25))?, mid, at(q(0.75))?, end];
                    let mut turn = 0.0;
                    let (mut least, mut most) = (f64::INFINITY, 0.0_f64);
                    let mut from = last;
                    for f in &four {
                        let quarter = matrix_angle(&from, f);
                        turn += quarter;
                        (least, most) = (least.min(quarter), most.max(quarter));
                        from = *f;
                    }
                    if !turn.is_finite() {
                        return None;
                    }
                    let back = turn - matrix_angle(&last, &end);
                    if halvings < TURN_HALVINGS
                        && (turn > TURN_PIECE_RAD
                            || back > TURN_BACK * turn + TURN_BACK_RAD
                            || (turn > TURN_BACK_RAD && least < TURN_EVEN * most))
                    {
                        open.push((q(0.5), u1, end, halvings + 1));
                        open.push((u0, q(0.5), mid, halvings + 1));
                        continue;
                    }
                    sum += turn;
                    table.s.push(self.s_of(u1));
                    table.frame.push(end);
                    table.turn.push(sum);
                    last = end;
                }
            }
        }
        Some(table)
    }

    /// The world point of the frame-fixed `p` at arc length `s`.
    pub fn locus_point(&self, p: V3, s: f64) -> Result<V3, RailError> {
        Ok(self.frame(s)?.point(p))
    }

    /// `(frame, d origin/du, d q/du)` at parameter `u` for the frame-fixed `p`, the
    /// derivatives by a second-order finite difference (one-sided at an open spine's end) — on
    /// a segment path exact: its curvature jumps at a joint, which no difference may straddle.
    fn frame_d(&self, u: f64, p: V3) -> Result<(PathFrame, V3, V3), RailError> {
        self.frame_d_beside(u, p, false)
    }

    /// [`Rail::frame_d`], at a segment path's joint of the piece that ends there (`before`) or
    /// of the one that starts.
    fn frame_d_beside(
        &self,
        u: f64,
        p: V3,
        before: bool,
    ) -> Result<(PathFrame, V3, V3), RailError> {
        if let Spine::Segments(path) = &self.spine {
            self.add_work(1);
            let (f, d_o, turn) = path.motion_at_param(u, before);
            let d_q = add(d_o, cross(turn, sub(f.point(p), f.origin)));
            return Ok((f, d_o, d_q));
        }
        let h = FD_REL * self.u_scale();
        let f0 = self.frame_u(u)?;
        let (lo, hi) = self
            .u_domain()
            .unwrap_or((f64::NEG_INFINITY, f64::INFINITY));
        let pair = |a: &PathFrame, b: &PathFrame, k: f64| {
            (
                scale(sub(b.origin, a.origin), k),
                scale(sub(b.point(p), a.point(p)), k),
            )
        };
        let (d_o, d_q) = if u - h >= lo && u + h <= hi {
            let fm = self.frame_u(u - h)?;
            let fp = self.frame_u(u + h)?;
            pair(&fm, &fp, 0.5 / h)
        } else {
            // One-sided: (-3 f(u) + 4 f(u ± h) - f(u ± 2h)) / (± 2h).
            let sgn = if u - h < lo { 1.0 } else { -1.0 };
            let f1 = self.frame_u(u + sgn * h)?;
            let f2 = self.frame_u(u + 2.0 * sgn * h)?;
            let comb = |a: V3, b: V3, c: V3| {
                scale(
                    add(scale(a, -3.0), add(scale(b, 4.0), scale(c, -1.0))),
                    sgn * 0.5 / h,
                )
            };
            (
                comb(f0.origin, f1.origin, f2.origin),
                comb(f0.point(p), f1.point(p), f2.point(p)),
            )
        };
        Ok((f0, d_o, d_q))
    }

    /// The locus arc-length table of the frame-fixed `p` over this rail's `[s0, s1]`
    /// (canonical, see [`Rail::normalize_range`]). Stalls (the locus speed below
    /// [`LOCUS_STALL`] of the spine's) are [`RailError::Stall`].
    pub fn locus(&self, p: V3, s0: f64, s1: f64) -> Result<LocusTable, RailError> {
        LocusTable::build(self, p, self.u_of(s0), self.u_of(s1), false)
    }

    /// The ROLLING-ADVANCE table of the frame-fixed `p` over `[s0, s1]`: `λ(s) = ∫ (dq/ds ·
    /// z(s)) ds`, the point's velocity projected on the frame's own `+Z` (its tangential
    /// direction there). It is how far a gear carried in the frame with its pitch point at
    /// `p` (its axis and its line of centres in the profile plane) ROLLS on a rack laid along
    /// the line `p` traces: the parts of the point's motion that do not roll it (sideways
    /// and along the axis, which a frame twisting on a climbing turn adds) are left out —
    /// `λ` is shorter than the true locus length there. A stall (`λ` not advancing) is
    /// [`RailError::Stall`].
    pub fn rolling(&self, p: V3, s0: f64, s1: f64) -> Result<LocusTable, RailError> {
        LocusTable::build(self, p, self.u_of(s0), self.u_of(s1), true)
    }

    /// The spine arc lengths `s_k` (this rail's `s`, ascending, `s_0 = s0`) at which the
    /// frame-fixed point `p` has advanced exactly `k · pitch` along its own locus, up to
    /// `s1`. `pitch > 0`, `[s0, s1]` canonical.
    pub fn stations(&self, p: V3, pitch: f64, s0: f64, s1: f64) -> Result<Vec<f64>, RailError> {
        let table = self.locus(p, s0, s1)?;
        self.stations_on(&table, pitch, s0)
    }

    /// [`Rail::stations`] by the ROLLING advance of `p` ([`Rail::rolling`]): where a gear
    /// carried in the frame has rolled exactly `k · pitch` — the stations `rack_along` sets
    /// its teeth at.
    pub fn rolling_stations(
        &self,
        p: V3,
        pitch: f64,
        s0: f64,
        s1: f64,
    ) -> Result<Vec<f64>, RailError> {
        let table = self.rolling(p, s0, s1)?;
        self.stations_on(&table, pitch, s0)
    }

    /// The stations `k · pitch` apart along `table` (built from `s0`).
    fn stations_on(&self, table: &LocusTable, pitch: f64, s0: f64) -> Result<Vec<f64>, RailError> {
        let total = table.length();
        // Counted in `f64` and bounded BEFORE the cast: a tiny pitch gives a count past
        // `usize::MAX` (the cast would saturate and the `+ 1` overflow), a NaN none at all.
        let count = ((total + 1e-9 * total.max(1.0)) / pitch).floor() + 1.0;
        if count.is_nan() || count > MAX_STATIONS as f64 {
            return Err(RailError::TooMany {
                what: "stations",
                max: MAX_STATIONS,
            });
        }
        let count = count as usize;
        let mut out = Vec::with_capacity(count);
        for k in 0..count {
            let target = (k as f64 * pitch).min(total);
            let u = table.u_at(self, target)?;
            out.push(if k == 0 {
                s0
            } else {
                self.s_of(u) + (s0 - self.s_of(table.u[0]))
            });
        }
        Ok(out)
    }

    /// The first arc length in `[s0, s1]` where the section point `p` reaches past the
    /// bend's centre (`dq/ds · tangent ≤ margin`), sampled at the locus table's nodes
    /// (Gauss-Legendre nodes of panels no longer than `max_step` mm of spine) — `None`
    /// when it never does. Only meaningful on point paths and arcs (local `+Z` = tangent).
    pub fn first_fold(
        &self,
        p: V3,
        s0: f64,
        s1: f64,
        margin: f64,
    ) -> Result<Option<(f64, V3)>, RailError> {
        let (ua, ub) = (self.u_of(s0), self.u_of(s1));
        let mut pts: Vec<f64> = vec![ua];
        pts.extend(self.breaks(ua, ub));
        pts.push(ub);
        for w in pts.windows(2) {
            let n = (((w[1] - w[0]) / (0.5 * FOLD_STEP)).ceil() as usize).clamp(1, 1 << 20);
            for i in 0..=n {
                let u = w[0] + (w[1] - w[0]) * i as f64 / n as f64;
                let (f, d_o, d_q) = self.frame_d_beside(u, p, i == n)?;
                let speed = norm(d_o);
                if speed.is_nan() || speed <= 0.0 {
                    continue;
                }
                if dot(d_q, f.z) / speed <= margin {
                    return Ok(Some((self.s_of(u) - self.s_of(ua) + s0, f.point(p))));
                }
            }
        }
        Ok(None)
    }

    /// A dense POINT-PATH trace of the frame-fixed `p` over `[s0, s1]` (canonical): its
    /// points lie on the locus, its per-point `up` is the moving frame's `+Y` there, and
    /// the spline datum fits through them (the kernel's) stays within [`TRACE_TOL`] of the
    /// locus at every span's quarter, middle and three-quarter point. Returns the spec.
    pub fn trace(&self, p: V3, s0: f64, s1: f64) -> Result<PointPathSpec, RailError> {
        let table = self.locus(p, s0, s1)?;
        let total = table.length();
        if total.is_nan() || total <= 1e-3 {
            return Err(RailError::Invalid {
                code: "E0520",
                message: format!(
                    "the traced point moves only {total:.2e} mm over [{s0}, {s1}] mm: there is \
                     no line to trace"
                ),
            });
        }
        // Start at ~1 mm spacing (at least 8 spans), refine where the fit misses.
        let mut n = ((total / 1.0).ceil() as usize).clamp(8, MAX_POINT_PATH_POINTS - 1);
        let mut last = (f64::INFINITY, s0);
        for _ in 0..TRACE_ROUNDS {
            let lams: Vec<f64> = (0..=n).map(|k| total * k as f64 / n as f64).collect();
            let mut us = Vec::with_capacity(n + 1);
            for &l in &lams {
                us.push(table.u_at(self, l)?);
            }
            let mut points = Vec::with_capacity(n + 1);
            let mut ups = Vec::with_capacity(n + 1);
            for &u in &us {
                let f = self.frame_u(u)?;
                let q = f.point(p);
                points.push((q[0], q[1], q[2]));
                ups.push((f.y[0], f.y[1], f.y[2]));
            }
            let spec = PointPathSpec {
                points,
                closed: false,
                up: PathUp::PerPoint(ups),
            };
            // Fitting the trial spline costs about as much as a frame per point.
            self.add_work(4 * spec.points.len() as u64);
            let route = Route::from_point_path(&spec).map_err(route_error)?;
            let knots = route.point_params().to_vec();
            let mut worst = (0.0_f64, s0);
            for i in 0..n {
                for frac in [0.25, 0.5, 0.75] {
                    let fit = route.point_at_param(knots[i] + frac * (knots[i + 1] - knots[i]));
                    let ut = table.u_at(self, lams[i] + frac * (lams[i + 1] - lams[i]))?;
                    let (_, _, dq) = self.frame_d(ut, p)?;
                    let q = self.frame_u(ut)?.point(p);
                    let t = scale(dq, 1.0 / norm(dq).max(1e-300));
                    let e = sub(fit, q);
                    let off = norm(sub(e, scale(t, dot(e, t))));
                    if off > worst.0 {
                        worst = (off, self.s_of(ut) - self.s_of(us[0]) + s0);
                    }
                }
            }
            if worst.0 <= TRACE_TOL {
                return Ok(spec);
            }
            last = worst;
            if n >= MAX_POINT_PATH_POINTS - 1 {
                break;
            }
            // Cubic interpolation: the error falls with the fourth power of the spacing.
            let grow = (worst.0 / TRACE_TOL).powf(0.25) * 1.25;
            let next = ((n as f64) * grow.max(1.5)).ceil() as usize;
            n = next.min(MAX_POINT_PATH_POINTS - 1);
        }
        Err(RailError::TraceInaccurate {
            deviation: last.0,
            s: last.1,
        })
    }
}

/// The spine step (mm of spine parameter, roughly) of [`Rail::first_fold`]'s sampling.
const FOLD_STEP: f64 = 0.5;

/// The cumulative locus arc length of a frame-fixed point over a spine-parameter range:
/// adaptive Gauss-Legendre panels (split at every spine breakpoint) and the length at each
/// panel boundary.
#[derive(Clone, Debug)]
pub struct LocusTable {
    p: V3,
    /// The ROLLING ADVANCE instead of the arc length ([`Rail::rolling`]).
    rolling: bool,
    /// Panel boundaries (spine parameter, ascending, unwrapped).
    u: Vec<f64>,
    /// Cumulative locus length at each boundary (mm, `lam[0] = 0`).
    lam: Vec<f64>,
}

impl LocusTable {
    fn build(rail: &Rail, p: V3, ua: f64, ub: f64, rolling: bool) -> Result<LocusTable, RailError> {
        let mut table = LocusTable {
            p,
            rolling,
            u: vec![ua],
            lam: vec![0.0],
        };
        if ub.partial_cmp(&ua) != Some(std::cmp::Ordering::Greater) {
            return Ok(table);
        }
        let mut pts = vec![ua];
        pts.extend(rail.breaks(ua, ub));
        pts.push(ub);
        let tol = LOCUS_TOL;
        for w in pts.windows(2) {
            // An explicit stack (no recursion): (a, b, depth, integral over [a, b]).
            let first = gl(rail, p, w[0], w[1], rolling)?;
            let mut stack = vec![(w[0], w[1], 0u32, first)];
            while let Some((a, b, depth, whole)) = stack.pop() {
                let m = 0.5 * (a + b);
                let left = gl(rail, p, a, m, rolling)?;
                let right = gl(rail, p, m, b, rolling)?;
                if (left + right - whole).abs() <= tol * (b - a) || depth >= LOCUS_MAX_DEPTH {
                    let base = *table.lam.last().unwrap_or(&0.0);
                    table.u.push(m);
                    table.lam.push(base + left);
                    table.u.push(b);
                    table.lam.push(base + left + right);
                    if table.u.len() > LOCUS_MAX_PANELS {
                        return Err(RailError::TooMany {
                            what: "locus panels",
                            max: LOCUS_MAX_PANELS,
                        });
                    }
                } else {
                    // Right half pushed first so the left half is finished first.
                    stack.push((m, b, depth + 1, right));
                    stack.push((a, m, depth + 1, left));
                }
            }
        }
        // The stall check on every quadrature node's neighbourhood is in `gl`.
        Ok(table)
    }

    /// The locus length over the whole table (mm).
    pub fn length(&self) -> f64 {
        *self.lam.last().unwrap_or(&0.0)
    }

    /// The locus length from the table's start to this rail's arc length `s` (clamped into
    /// the table): the stored length at the panel boundary below `s` plus one 5-point
    /// Gauss-Legendre panel up to it (the panels are already refined to [`LOCUS_TOL`]).
    pub fn length_at(&self, rail: &Rail, s: f64) -> Result<f64, RailError> {
        let n = self.u.len();
        let u = rail.u_of_unclamped(s);
        if n < 2 || u <= self.u[0] {
            return Ok(0.0);
        }
        if u >= self.u[n - 1] {
            return Ok(self.length());
        }
        let k = self.u.partition_point(|&x| x <= u).clamp(1, n - 1) - 1;
        Ok(self.lam[k] + gl(rail, self.p, self.u[k], u, self.rolling)?)
    }

    /// The spine parameter at locus length `target` (clamped into the table).
    fn u_at(&self, rail: &Rail, target: f64) -> Result<f64, RailError> {
        let n = self.u.len();
        if n < 2 || target <= 0.0 {
            return Ok(self.u[0]);
        }
        if target >= self.length() {
            return Ok(self.u[n - 1]);
        }
        let k = self.lam.partition_point(|&l| l <= target).clamp(1, n - 1) - 1;
        let (a, b) = (self.u[k], self.u[k + 1]);
        let want = target - self.lam[k];
        let span = self.lam[k + 1] - self.lam[k];
        let (mut lo, mut hi) = (a, b);
        let mut u = if span > 0.0 {
            a + (b - a) * want / span
        } else {
            a
        };
        for _ in 0..64 {
            let have = gl(rail, self.p, a, u, self.rolling)?;
            let r = have - want;
            if r.abs() <= 1e-12 * span.max(1.0) {
                break;
            }
            if r > 0.0 {
                hi = u;
            } else {
                lo = u;
            }
            let (f, _, dq) = rail.frame_d(u, self.p)?;
            let g = if self.rolling { dot(dq, f.z) } else { norm(dq) };
            let next = u - r / g;
            u = if g > 0.0 && next > lo && next < hi {
                next
            } else {
                0.5 * (lo + hi)
            };
            if hi - lo <= 1e-15 * (b - a).abs().max(1e-300) {
                break;
            }
        }
        Ok(u)
    }
}

/// The locus length of `p` over `[a, b]` by 5-point Gauss-Legendre, checking every node for
/// a stall — or, `rolling`, its ROLLING ADVANCE: the integral of `p`'s velocity projected on
/// the frame's own `+Z` ([`Rail::rolling`]).
fn gl(rail: &Rail, p: V3, a: f64, b: f64, rolling: bool) -> Result<f64, RailError> {
    let (c, r) = (0.5 * (a + b), 0.5 * (b - a));
    let mut sum = 0.0;
    for (x, w) in GL_X.iter().zip(GL_W) {
        let u = c + r * x;
        let (f, d_o, d_q) = rail.frame_d(u, p)?;
        let g = if rolling { dot(d_q, f.z) } else { norm(d_q) };
        if g.is_nan() || g < LOCUS_STALL * norm(d_o) {
            return Err(RailError::Stall {
                s: rail.s_of(u),
                near: f.point(p),
            });
        }
        sum += w * g;
    }
    Ok(sum * r)
}

// ---------------------------------------------------------------------------------------
// Advancing along a locus (both directions)
// ---------------------------------------------------------------------------------------

impl Rail {
    /// The arc length at which the frame-fixed `p` is `dist` further along (`forward`) or
    /// back along its locus from arc length `s` — `None` when an open path ends first.
    pub fn advance(
        &self,
        p: V3,
        s: f64,
        dist: f64,
        forward: bool,
    ) -> Result<Option<f64>, RailError> {
        self.advance_by(p, s, dist, forward, false)
    }

    /// [`Rail::advance`] by the locus length, or (`rolling`) by the rolling advance.
    fn advance_by(
        &self,
        p: V3,
        s: f64,
        dist: f64,
        forward: bool,
        rolling: bool,
    ) -> Result<Option<f64>, RailError> {
        if dist.is_nan() || dist <= 0.0 {
            return Ok(Some(s));
        }
        // Grow a window from `s` until its locus covers `dist` (or the path ends).
        let (lo, hi) = if self.closed {
            (s - self.len, s + self.len)
        } else {
            (0.0, self.len)
        };
        let mut w = 2.0 * dist;
        for _ in 0..64 {
            let (a, b) = if forward {
                (s, (s + w).min(hi))
            } else {
                ((s - w).max(lo), s)
            };
            if b > a {
                let table = LocusTable::build(
                    self,
                    p,
                    self.u_of_unclamped(a),
                    self.u_of_unclamped(b),
                    rolling,
                )?;
                let total = table.length();
                if total >= dist {
                    let target = if forward { dist } else { total - dist };
                    let u = table.u_at(self, target)?;
                    let ua = self.u_of_unclamped(a);
                    return Ok(Some(a + (self.s_of(u) - self.s_of(ua))));
                }
            }
            let ended = if forward { s + w >= hi } else { s - w <= lo };
            if ended {
                return Ok(None);
            }
            w *= 2.0;
        }
        Ok(None)
    }

    /// [`Rail::u_of`] without clamping into an open rail (callers keep `s` inside).
    fn u_of_unclamped(&self, s: f64) -> f64 {
        let b = self.from + s;
        match &self.spine {
            Spine::Points(r) => r.param_at_arc(b),
            Spine::Segments(p) => p.param_at_arc(b),
            _ => b,
        }
    }
}

// ---------------------------------------------------------------------------------------
// A toothed rack along a path (`rack_along`)
// ---------------------------------------------------------------------------------------

/// What `rack_along` builds: an ISO 53 basic-rack tooth form (addendum `module`, dedendum
/// `1.25 · module`, tooth thickness `π · module / 2` on the pitch line, flanks at the
/// pressure angle, no backlash — the rack `spur_gear(module, …, pressure_angle, …)` meshes
/// with) whose pitch line is the locus of the frame-fixed `(x, y, 0)`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RackSpec {
    /// The module (mm).
    pub module: f64,
    /// The pressure angle (rad).
    pub pressure_angle: f64,
    /// The face width (mm), along the in-plane perpendicular of `dir`.
    pub width: f64,
    /// The pitch point `(x, y)` in the profile plane (mm).
    pub pitch_point: (f64, f64),
    /// The pitch point's offset along the frame's `+Z` (mm; `0` = in the profile plane): the
    /// teeth stand at the frame-fixed `(x, y, z)` of their stations.
    pub pitch_z: f64,
    /// The in-plane direction the teeth point along (need not be unit).
    pub dir: (f64, f64),
    /// The first tooth's centre (this rail's arc length, mm).
    pub s0: f64,
    /// No tooth centre past this (mm).
    pub s1: f64,
    /// The depth of the band behind the root line (mm).
    pub backing: f64,
    /// The BACKLASH allowance (mm along the pitch line): every gap this much wider than the
    /// basic rack's (`π · module / 2`), the teeth as much thinner, centred on their stations.
    pub backlash: f64,
}

/// Why a rack cannot be laid out.
#[derive(Clone, Debug, PartialEq)]
pub enum RackError {
    /// A tooth parameter is unusable (`E0523`).
    Spec(String),
    /// The range is unusable (`E0520`).
    Range(String),
    /// A frame / locus failure (its own code).
    Rail(RailError),
    /// The curve is too tight for the tooth form at arc length `s` (`E0524`).
    TooTight {
        /// The arc length (mm).
        s: f64,
        /// What happens there.
        why: String,
    },
}

impl From<RailError> for RackError {
    fn from(e: RailError) -> RackError {
        RackError::Rail(e)
    }
}

/// The rack, laid out: one swept band and the tooth GAPS to cut from it in one boolean (the
/// last one on its own where the rack closes on itself: [`RackLayout::closing`]).
#[derive(Clone, Debug)]
pub struct RackLayout {
    /// The band's section in the profile plane (mm, counter-clockwise): root line minus
    /// the backing to the tip line, across the face width.
    pub band: [(f64, f64); 4],
    /// The band's stretch of the rail (arc lengths, mm): from the middle of the gap before
    /// the first tooth to the middle of the gap after the last one (an open path's end
    /// cuts it short).
    pub band_from: f64,
    /// See [`RackLayout::band_from`].
    pub band_to: f64,
    /// The gap prism's outline in its own frame (`x` along the path, `y` toward the tip):
    /// the root line to past the tip line along the flanks.
    pub gap_outline: [(f64, f64); 4],
    /// The gap prism's extent along its own `z` (the face width, past both faces).
    pub gap_z: (f64, f64),
    /// Where each gap prism goes: the rail frame at its station composed with the
    /// tooth-plane frame.
    pub gaps: Vec<PathFrame>,
    /// The spine arc length of each gap's centre (same order).
    pub gap_stations: Vec<f64>,
    /// How a rack all round its loop closes on itself (`None`: its end gaps lie apart).
    pub closing: Option<Closing>,
    /// The tooth centres (spine arc lengths, mm).
    pub teeth: Vec<f64>,
}

/// Where a rack all round its loop closes on itself: its last gap lies over its first.
#[derive(Clone, Debug, PartialEq)]
pub enum Closing {
    /// The two are the same gap to [`RACK_CLOSED_MM`]: the band is the section swept once round
    /// the whole loop, without ends, and the first gap serves for both.
    Ring,
    /// They lie further apart, the band's ends inside them: the outlines (in the gaps' own
    /// frames) of the FIRST and the LAST gap's prism, each only on its own side of the band's
    /// end there (and a little past it). Two whole prisms would stand on all but the same planes.
    Halves([[(f64, f64); 4]; 2]),
}

/// How far apart (mm) the first and the last gap of a rack all round its loop may lie, short of
/// a lap or past it, and still be one gap ([`Closing::Ring`]): the largest deviation datum
/// accepts in a shape.
pub const RACK_CLOSED_MM: f64 = 1e-3;

/// The gaps' overshoot past the tip line and both width faces: `max(0.1 · module, 0.1 mm)`.
fn rack_overshoot(module: f64) -> f64 {
    (0.1 * module).max(0.1)
}

/// Whether the band `rack_layout` sweeps holds every tooth gap: the band is the
/// profile-plane section swept `z` (the pitch point's offset along the frame) further along
/// than the gaps' stations, so at gap station `s` the band stands in the frame at `s + z`
/// while the gap stands in the frame at `s`, `z` along it. Exact on a straight stretch (and
/// for `z = 0`); where the frame turns over `z` the two part, and a gap whose centre lies off
/// the band's pitch point across the rack (along the teeth or the face width), or whose frame
/// is turned from the band's, by more than three quarters of what the gaps reach past the band
/// would not cut through it ([`RackError::TooTight`], `E0524`, at that `s`).
fn band_holds_gaps(
    rail: &Rail,
    spec: &RackSpec,
    gaps: &[(f64, PathFrame)],
) -> Result<(), RackError> {
    let pz = spec.pitch_z;
    if pz == 0.0 {
        return Ok(());
    }
    let (px, py) = spec.pitch_point;
    let m = spec.module;
    let e = rack_overshoot(m);
    // The farthest a gap's flank point lies from its centre (along the path, across the rack).
    let reach = (std::f64::consts::PI * m / 4.0
        + spec.backlash / 2.0
        + 2.25 * m * spec.pressure_angle.tan())
    .hypot(spec.width / 2.0)
    .hypot(2.25 * m);
    for &(s, g) in gaps {
        let at = s + pz;
        if !rail.is_closed() && !(0.0..=rail.length()).contains(&at) {
            continue;
        }
        let fb = rail.frame(at)?;
        let fg = rail.frame(s)?;
        let off = sub(fg.point([px, py, pz]), fb.point([px, py, 0.0]));
        // The gap's tooth direction and face width (`g`: the gap's own frame, y and z).
        let along_d = dot(off, g.y).abs();
        let along_w = dot(off, g.z).abs();
        let rel = [
            [dot(fb.x, fg.x), dot(fb.y, fg.x), dot(fb.z, fg.x)],
            [dot(fb.x, fg.y), dot(fb.y, fg.y), dot(fb.z, fg.y)],
            [dot(fb.x, fg.z), dot(fb.y, fg.z), dot(fb.z, fg.z)],
        ];
        let (_, turn) = axis_angle(&rel);
        let miss = along_d + along_w + turn * reach;
        if miss > 0.75 * e {
            return Err(RackError::TooTight {
                s,
                why: format!(
                    "the rack's band (its section swept {pz} mm further along, the pitch point's \
                     offset) stands {miss:.4} mm off the tooth gap there (off {along_d:.4} mm \
                     along the teeth, {along_w:.4} mm across, turned {:.4}°), more than the gaps \
                     reach past it ({e:.4} mm): over {pz} mm the path's frame turns too much for \
                     an offset pitch point — keep the pitch point in the profile plane (z = 0: \
                     put the carriage's station at the pinion)",
                    turn.to_degrees()
                ),
            });
        }
    }
    Ok(())
}

/// The least distance between two neighbouring gap prisms, as a fraction of the module:
/// a thinner tooth (or none) means the curve is too tight for the tooth form.
pub const RACK_MIN_TOOTH: f64 = 0.1;

/// Lay out a rack along `rail` (see [`RackSpec`], [`RackLayout`]).
pub fn rack_layout(rail: &Rail, spec: &RackSpec) -> Result<RackLayout, RackError> {
    let m = spec.module;
    let alpha = spec.pressure_angle;
    let max_alpha = (std::f64::consts::PI / 5.0).atan();
    if !(m.is_finite() && m > 0.0) {
        return Err(RackError::Spec(format!(
            "the module must be positive (got {m} mm)"
        )));
    }
    if !(alpha.is_finite() && alpha > 0.0 && alpha < max_alpha) {
        return Err(RackError::Spec(format!(
            "the pressure angle must lie between 0° and {:.2}° (got {:.3}°): steeper flanks \
             meet before the root",
            max_alpha.to_degrees(),
            alpha.to_degrees()
        )));
    }
    if !(spec.width.is_finite() && spec.width > 0.0) {
        return Err(RackError::Spec(format!(
            "the face width must be positive (got {} mm)",
            spec.width
        )));
    }
    if !(spec.backing.is_finite() && spec.backing >= 0.0) {
        return Err(RackError::Spec(format!(
            "the backing must not be negative (got {} mm)",
            spec.backing
        )));
    }
    // A tooth must keep at least half its basic thickness at the pitch line.
    if !(spec.backlash.is_finite()
        && spec.backlash >= 0.0
        && spec.backlash <= std::f64::consts::PI * spec.module / 4.0)
    {
        return Err(RackError::Spec(format!(
            "the backlash must be 0 .. π · module / 4 = {:.4} mm (half the tooth's thickness), \
             got {} mm",
            std::f64::consts::PI * spec.module / 4.0,
            spec.backlash
        )));
    }
    let (px, py) = spec.pitch_point;
    let dn = spec.dir.0.hypot(spec.dir.1);
    if !(px.is_finite() && py.is_finite()) {
        return Err(RackError::Spec("the pitch point must be finite".into()));
    }
    if !(dn.is_finite() && dn > 1e-12) {
        return Err(RackError::Spec(
            "the tooth direction (dx, dy) must be a non-zero direction in the profile plane".into(),
        ));
    }
    let d = (spec.dir.0 / dn, spec.dir.1 / dn);
    let w = (-d.1, d.0);
    let (s0, s1) = rail.normalize_range(spec.s0, spec.s1).ok_or_else(|| {
        RackError::Range(format!(
            "the tooth range [{}, {}] mm does not lie on the path (length {:.4} mm{})",
            spec.s0,
            spec.s1,
            rail.length(),
            if rail.is_closed() {
                "; a loop allows one lap"
            } else {
                ""
            }
        ))
    })?;
    let pz = spec.pitch_z;
    if !pz.is_finite() {
        return Err(RackError::Spec("the pitch point must be finite".into()));
    }
    let p = [px, py, pz];
    let half = std::f64::consts::PI * m / 2.0;
    // Every half pitch of ROLLING advance along the pitch line (how far a pinion carried in
    // the frame rolls — not the line's true length, which a twisting frame stretches): even
    // = tooth centres, odd = gap centres.
    let hs = rail.rolling_stations(p, half, s0, s1)?;
    let teeth: Vec<f64> = hs.iter().step_by(2).copied().collect();
    let mut gap_s: Vec<Option<f64>> = Vec::with_capacity(teeth.len() + 1);
    gap_s.push(rail.advance_by(p, s0, half, false, true)?);
    gap_s.extend(hs.iter().skip(1).step_by(2).map(|&g| Some(g)));
    if hs.len() % 2 == 1 {
        let last = *teeth.last().unwrap_or(&s0);
        gap_s.push(rail.advance_by(p, last, half, true, true)?);
    }
    // A pitch point off the profile plane (`z ≠ 0`): the band is the profile-plane band swept
    // `z` further along — exact on a straight stretch; where the frame turns over `z` the
    // check below ([`band_holds_gaps`]) refuses a band that would miss its gaps.
    let shift = |v: f64| {
        if rail.is_closed() {
            v + pz
        } else {
            (v + pz).clamp(0.0, rail.length())
        }
    };
    // On a loop the gap before the first tooth may lie before the seam, or its band (a pitch
    // point `z` ahead) past it: the band's stretch starts inside the first lap (it runs up to
    // one lap past its start).
    let (band_from, mut band_to) = rail.into_first_lap(
        shift(gap_s[0].unwrap_or(0.0)),
        shift(gap_s[gap_s.len() - 1].unwrap_or(rail.length())),
    );
    // The band section: root line minus the backing .. tip line, across the face width.
    let corner = |b: f64, c: f64| (px + d.0 * b + w.0 * c, py + d.1 * b + w.1 * c);
    let (b0, b1) = (-(1.25 * m + spec.backing), m);
    let (c0, c1) = (-spec.width / 2.0, spec.width / 2.0);
    let band = [
        corner(b0, c0),
        corner(b1, c0),
        corner(b1, c1),
        corner(b0, c1),
    ];
    // The gap prism: centred on the pitch line, flanks at the pressure angle, root flat.
    let e = rack_overshoot(m);
    let hw = |v: f64| std::f64::consts::PI * m / 4.0 + spec.backlash / 2.0 + v * alpha.tan();
    let (yr, yt) = (-1.25 * m, m + e);
    let gap_outline = [(-hw(yr), yr), (hw(yr), yr), (hw(yt), yt), (-hw(yt), yt)];
    let gap_z = (-(spec.width / 2.0 + e), spec.width / 2.0 + e);
    // The tooth-plane frame inside the profile frame: x along the path (local +Z), y the
    // tooth direction, z the face width.
    let tooth_plane = PathFrame {
        origin: [px, py, pz],
        x: [0.0, 0.0, 1.0],
        y: [d.0, d.1, 0.0],
        z: [w.0, w.1, 0.0],
    };
    let mut gaps = Vec::with_capacity(gap_s.len());
    let mut stations = Vec::with_capacity(gap_s.len());
    for (k, g) in gap_s.iter().enumerate() {
        let frame = match g {
            Some(sg) => {
                stations.push(*sg);
                rail.frame(*sg)?
            }
            // An open path ends within half a pitch of the first / last tooth: that gap is
            // seated at the path's end, carried straight on along its tangent.
            None => {
                let at_start = k == 0;
                let se = if at_start { 0.0 } else { rail.length() };
                let tooth = if at_start {
                    teeth[0]
                } else {
                    *teeth.last().unwrap_or(&s0)
                };
                let (lo, hi) = if at_start { (se, tooth) } else { (tooth, se) };
                let covered = rail.rolling(p, lo, hi)?.length();
                let f = rail.frame(se)?;
                let shift = (half - covered).max(0.0) * if at_start { -1.0 } else { 1.0 };
                stations.push(se);
                PathFrame {
                    origin: add(f.origin, scale(f.z, shift)),
                    ..f
                }
            }
        };
        gaps.push(frame.compose(&tooth_plane));
    }
    // On a loop the last gap may be the first again, a lap on: how far past the last one that lies,
    // rolled along the path (negative: before it). Infinite where the two do not meet — and where
    // they only meet in space, a loop that crosses itself with the rest of it untoothed.
    let ends = (gaps[0], gaps[gaps.len() - 1]);
    let prism = |f: &PathFrame| Convex::prism(f, &gap_outline, gap_z.0, gap_z.1);
    let left = match (gap_s[0], gap_s[gap_s.len() - 1]) {
        (Some(first), Some(last))
            if rail.is_closed()
                && gaps.len() > 2
                && separation(&prism(&ends.0), &prism(&ends.1)) <= 0.0 =>
        {
            let next = first + rail.length();
            let rolled = |a: f64, b: f64| rail.rolling(p, a, b).map(|t| t.length());
            if (next - last).abs() <= 1e-9 * rail.length() {
                0.0
            } else if next > last {
                rolled(last, next).unwrap_or(f64::INFINITY)
            } else {
                -rolled(next, last).unwrap_or(f64::INFINITY)
            }
        }
        _ => f64::INFINITY,
    };
    let ring = left.abs() <= RACK_CLOSED_MM;
    if ring {
        band_to = band_from + rail.length();
    }
    if rail.is_closed() && band_to - band_from > rail.length() + 1e-9 {
        return Err(RackError::Range(format!(
            "the rack ({} teeth) is {:.4} mm longer than the loop ({:.4} mm): give a shorter \
             tooth range",
            teeth.len(),
            band_to - band_from - rail.length(),
            rail.length()
        )));
    }
    // Neighbouring gaps (and the next but one) must leave a tooth between them.
    let prisms: Vec<Convex> = gaps.iter().map(prism).collect();
    for i in 0..prisms.len() {
        for j in (i + 1)..(i + 3).min(prisms.len()) {
            let sep = separation(&prisms[i], &prisms[j]);
            if sep < RACK_MIN_TOOTH * m {
                let s = 0.5 * (stations[i] + stations[j]);
                return Err(RackError::TooTight {
                    s,
                    why: format!(
                        "the tooth gaps at s = {:.4} mm and s = {:.4} mm come within {:.4} mm \
                         of each other (at least {:.4} mm of tooth must stay between them)",
                        stations[i],
                        stations[j],
                        sep.max(0.0),
                        RACK_MIN_TOOTH * m
                    ),
                });
            }
        }
    }
    // Where the band's end face at `s` stands in an end gap's frame, along the path: in the
    // gap's middle, but for a pitch point off the profile plane on a curve, where the band ends
    // in the frame at `s + z` and the gap stands `z` along the one at `s`.
    let end_face = |gap: &PathFrame, s: f64| -> Result<(f64, f64), RailError> {
        let f = rail.frame(s)?;
        let mut span = (f64::INFINITY, f64::NEG_INFINITY);
        for b in [-1.25 * m, m] {
            for c in [c0, c1] {
                let (x, y) = corner(b, c);
                let at = dot(sub(f.point([x, y, 0.0]), gap.origin), gap.x);
                span = (span.0.min(at), span.1.max(at));
            }
        }
        Ok(span)
    };
    let from = end_face(&ends.0, band_from)?;
    let to = end_face(&ends.1, band_to)?;
    // It must end inside the gap, or it cuts the last tooth short or stands on past the gap
    // (an open path's own end may cut it short).
    let root = hw(yr);
    for (g, (lo, hi)) in [(gap_s[0], from), (gap_s[gap_s.len() - 1], to)] {
        let Some(s) = g.filter(|&s| {
            pz != 0.0 && !ring && (rail.is_closed() || (0.0..=rail.length()).contains(&(s + pz)))
        }) else {
            continue;
        };
        if lo < -root || hi > root {
            return Err(RackError::TooTight {
                s,
                why: format!(
                    "the rack's band (its section swept {pz} mm further along, the pitch point's \
                     offset) ends {:.4} mm off the middle of the rack's end gap there, outside it \
                     (± {root:.4} mm at its root): over {pz} mm the path turns too much for an \
                     offset pitch point this far off it — keep the pitch point in the profile \
                     plane (z = 0: put the carriage's station at the pinion)",
                    hi.max(-lo)
                ),
            });
        }
    }
    let closing = if ring {
        Some(Closing::Ring)
    } else if left < std::f64::consts::PI * m {
        // Each cuts all the band there is on its side of the gap.
        let (from, to) = ((from.0 - e).max(-root), (to.1 + e).min(root));
        Some(Closing::Halves([
            [(from, yr), (hw(yr), yr), (hw(yt), yt), (from, yt)],
            [(-hw(yr), yr), (to, yr), (to, yt), (-hw(yt), yt)],
        ]))
    } else {
        None
    };
    // The band itself must not fold (its section reaching past a bend's centre).
    for &(bx, by) in &band {
        if let Some((s, near)) = rail.first_fold([bx, by, 0.0], band_from, band_to, 1e-6)? {
            return Err(RackError::TooTight {
                s,
                why: format!(
                    "the rack band's edge at ({bx:.3}, {by:.3}) in the profile reaches past the \
                     centre of the bend there (near {}): the band would fold on itself",
                    fmt_point(&near)
                ),
            });
        }
    }
    let placed: Vec<(f64, PathFrame)> = gap_s
        .iter()
        .zip(&gaps)
        .filter_map(|(g, f)| g.map(|s| (s, *f)))
        .collect();
    band_holds_gaps(rail, spec, &placed)?;
    Ok(RackLayout {
        band,
        band_from,
        band_to,
        gap_outline,
        gap_z,
        gaps,
        gap_stations: stations,
        closing,
        teeth,
    })
}

// ---------------------------------------------------------------------------------------
// Convex prism separation (the rack's gap check)
// ---------------------------------------------------------------------------------------

/// A convex polyhedron by its vertices and the directions its separating-axis test uses
/// (face normals and edge directions).
#[derive(Clone, Debug)]
pub struct Convex {
    /// The vertices (mm).
    pub vertices: Vec<V3>,
    /// The face normals (unit or not; non-zero).
    pub normals: Vec<V3>,
    /// The edge directions.
    pub edges: Vec<V3>,
}

impl Convex {
    /// A prism: the convex polygon `outline` (frame-local `(x, y)`, CCW or CW) extruded
    /// along local `+Z` over `[z0, z1]`, seated by `frame`.
    pub fn prism(frame: &PathFrame, outline: &[(f64, f64)], z0: f64, z1: f64) -> Convex {
        let n = outline.len();
        let mut vertices = Vec::with_capacity(2 * n);
        for &z in &[z0, z1] {
            for &(x, y) in outline {
                vertices.push(frame.point([x, y, z]));
            }
        }
        let mut normals = vec![frame.z];
        let mut edges = vec![frame.z];
        for i in 0..n {
            let (a, b) = (outline[i], outline[(i + 1) % n]);
            let e = frame.dir([b.0 - a.0, b.1 - a.1, 0.0]);
            edges.push(e);
            normals.push(cross(e, frame.z));
        }
        Convex {
            vertices,
            normals,
            edges,
        }
    }

    fn project(&self, axis: V3) -> (f64, f64) {
        let mut lo = f64::INFINITY;
        let mut hi = f64::NEG_INFINITY;
        for v in &self.vertices {
            let d = dot(*v, axis);
            lo = lo.min(d);
            hi = hi.max(d);
        }
        (lo, hi)
    }
}

/// A lower bound on the distance between two convex polyhedra by the separating-axis
/// theorem (the largest gap between their projections over the face normals and the
/// edge-edge cross products); `≤ 0` when they overlap (or touch).
pub fn separation(a: &Convex, b: &Convex) -> f64 {
    let mut best = f64::NEG_INFINITY;
    let mut test = |axis: V3| {
        let m = norm(axis);
        if m.is_nan() || m <= 1e-12 {
            return;
        }
        let axis = scale(axis, 1.0 / m);
        let (a0, a1) = a.project(axis);
        let (b0, b1) = b.project(axis);
        best = best.max((b0 - a1).max(a0 - b1));
    };
    for &n in a.normals.iter().chain(&b.normals) {
        test(n);
    }
    for &ea in &a.edges {
        for &eb in &b.edges {
            test(cross(ea, eb));
        }
    }
    best
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: V3, b: V3, tol: f64) -> bool {
        norm(sub(a, b)) <= tol
    }

    #[test]
    fn axis_angle_round_trips_through_rodrigues() {
        let cases: [(V3, f64); 5] = [
            ([0.0, 0.0, 1.0], 0.3),
            ([1.0, 2.0, -0.5], 2.9),
            ([0.3, -0.2, 0.9], std::f64::consts::PI - 1e-9),
            ([1.0, 0.0, 0.0], std::f64::consts::PI),
            ([0.0, 1.0, 0.0], 1e-12),
        ];
        for (axis, angle) in cases {
            let k = scale(axis, 1.0 / norm(axis));
            let (s, c) = angle.sin_cos();
            let rot = |v: V3| {
                add(
                    add(scale(v, c), scale(cross(k, v), s)),
                    scale(k, dot(k, v) * (1.0 - c)),
                )
            };
            let f = PathFrame {
                origin: [0.0; 3],
                x: rot([1.0, 0.0, 0.0]),
                y: rot([0.0, 1.0, 0.0]),
                z: rot([0.0, 0.0, 1.0]),
            };
            let (a2, t2) = axis_angle(&f.matrix());
            let (s2, c2) = t2.sin_cos();
            let rot2 = |v: V3| {
                add(
                    add(scale(v, c2), scale(cross(a2, v), s2)),
                    scale(a2, dot(a2, v) * (1.0 - c2)),
                )
            };
            for v in [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.3, -0.7, 0.2]] {
                assert!(close(rot(v), rot2(v), 1e-12), "{axis:?} {angle}");
            }
        }
    }

    #[test]
    fn an_arc_rail_turns_about_y_through_its_centre() {
        let r = Rail::arc(50.0, std::f64::consts::FRAC_PI_2).unwrap();
        assert!((r.length() - 25.0 * std::f64::consts::PI).abs() < 1e-12);
        let f = r.frame(r.length()).unwrap();
        assert!(close(f.origin, [50.0, 0.0, 50.0], 1e-9));
        assert!(close(f.z, [1.0, 0.0, 0.0], 1e-12));
        assert!(close(f.x, [0.0, 0.0, -1.0], 1e-12));
        // A point 10 mm toward +X (the bend's inside) traces radius 40: locus = 40·π/2.
        let t = r.locus([10.0, 0.0, 0.0], 0.0, r.length()).unwrap();
        assert!((t.length() - 20.0 * std::f64::consts::PI).abs() < 1e-7);
    }

    fn ring_spec(n: usize, r: f64) -> PointPathSpec {
        PointPathSpec {
            points: (0..n)
                .map(|i| {
                    let a = std::f64::consts::TAU * i as f64 / n as f64;
                    (r * a.cos(), r * a.sin(), 0.0)
                })
                .collect(),
            closed: true,
            up: PathUp::Fixed((0.0, 0.0, 1.0)),
        }
    }

    #[test]
    fn a_window_shares_its_base_spine_and_reads_the_same_frames() {
        // A sub-path's rail is a window of its base's: the spine (the fitted route, as big as
        // the base's points) is shared, not copied, so a window costs O(1) to build and keep.
        let whole = Rail::points(&ring_spec(64, 100.0)).unwrap();
        let part = whole.window(30.0, 130.0).unwrap();
        let route = |r: &Rail| -> *const Route {
            match &r.spine {
                Spine::Points(route) => {
                    let route: &Route = route;
                    route
                }
                _ => panic!("a point rail"),
            }
        };
        assert!(std::ptr::eq(route(&whole), route(&part)));
        assert!((part.length() - 100.0).abs() < 1e-12);
        let (a, b) = (whole.frame(55.0).unwrap(), part.frame(25.0).unwrap());
        assert!(close(a.origin, b.origin, 1e-12) && close(a.z, b.z, 1e-12));
    }

    #[test]
    fn turning_adds_up_every_bend_even_where_the_frame_comes_back() {
        // Value: protects=how far a path really turns between two stations, whatever the angle
        // between the two frames there; fails_when=a lap, a repeated circle or a bend and its
        // counter-bend read as no turning; why_new=the motion sweep spaces its samples by it;
        // seam=none
        let tau = std::f64::consts::TAU;
        // (The spline through 24 points of a circle turns within 1e-2 rad of the circle.)
        // A loop: a lap is a whole turn, laps add up, either order.
        let ring = Rail::points(&ring_spec(24, 60.0)).unwrap();
        let lap = ring.length();
        for (a, b, turns) in [
            (0.0, lap, 1.0),
            (0.25 * lap, 16.25 * lap, 16.0),
            (0.5 * lap, 0.0, 0.5),
            (-0.5 * lap, 0.25 * lap, 0.75),
        ] {
            let t = ring.turning(a, b).unwrap();
            assert!((t - turns * tau).abs() < 1e-2, "{a} .. {b}: {t}");
        }
        // The same circle traced three times by an open path, and a window of it.
        let spec = PointPathSpec {
            points: (0..=72)
                .map(|i| {
                    let a = tau * f64::from(i) / 24.0;
                    (60.0 * a.cos(), 60.0 * a.sin(), 0.0)
                })
                .collect(),
            closed: false,
            up: PathUp::Fixed((0.0, 0.0, 1.0)),
        };
        let open = Rail::points(&spec).unwrap();
        let t = open.turning(0.5 * lap, 2.5 * lap).unwrap();
        assert!((t - 2.0 * tau).abs() < 1e-2, "{t}");
        // Past its ends the frame runs straight on.
        let whole = open.turning(-1e3, open.length() + 1e3).unwrap();
        assert!(
            (whole - open.turning(0.0, open.length()).unwrap()).abs() < 1e-12
                && (whole - 3.0 * tau).abs() < 1e-2,
            "{whole}"
        );
        let part = open.window(0.5 * lap, 2.5 * lap).unwrap();
        assert!((part.turning(0.0, part.length()).unwrap() - t).abs() < 1e-3);
        // A zigzag comes back to one direction at every crest: its bends add up. A straight one
        // whose `up` rolls once round turns once.
        let wave = |n: usize, up: PathUp| {
            Rail::points(&PointPathSpec {
                points: (0..=n)
                    .map(|i| {
                        let y = if i % 2 == 0 { 0.0 } else { 5.0 };
                        (10.0 * i as f64, y, 0.0)
                    })
                    .collect(),
                closed: false,
                up,
            })
            .unwrap()
        };
        let zigzag = wave(8, PathUp::Fixed((0.0, 0.0, 1.0)));
        assert!(zigzag.turning(0.0, zigzag.length()).unwrap() > 7.0 * 0.7);
        let rolled = Rail::points(&PointPathSpec {
            points: (0..=8).map(|i| (10.0 * f64::from(i), 0.0, 0.0)).collect(),
            closed: false,
            up: PathUp::PerPoint(
                (0..=8)
                    .map(|i| {
                        let a = tau * f64::from(i) / 8.0;
                        (0.0, a.cos(), a.sin())
                    })
                    .collect(),
            ),
        })
        .unwrap();
        let t = rolled.turning(0.0, rolled.length()).unwrap();
        assert!((t - tau).abs() < 1e-3, "{t}");
        // An arc and a helix turn evenly.
        let arc = Rail::arc(20.0, 1.5).unwrap();
        assert!((arc.turning(0.0, arc.length()).unwrap() - 1.5).abs() < 1e-12);
        let helix = Rail::helix(20.0, 5.0, 40.0).unwrap();
        assert!((helix.turning(0.0, helix.length()).unwrap() - 40.0 * tau).abs() < 1e-9);
        assert!(ring.turning(0.0, f64::NAN).is_none());
    }

    #[test]
    fn a_path_turns_as_far_as_its_frames_do_step_by_step_wherever_a_stretch_starts() {
        // Value: protects=the turning over ANY stretch is what its frames turn through in small
        // steps, inside a sharp corner as well as across it; fails_when=it is spread evenly over
        // a coarse table piece (a stretch beside a corner reads as turning, one in it as turning
        // less than it does) or a bend and its counter-bend inside one piece cancel out;
        // why_new=the motion check bounds how far a body swings between two samples by it;
        // seam=none
        // Straight, a sharp S, straight; the S's points are 1 mm apart.
        let spec = PointPathSpec {
            points: vec![
                (0.0, 0.0, 0.0),
                (20.0, 0.0, 0.0),
                (21.0, 0.0, 0.0),
                (22.0, 1.0, 0.0),
                (23.0, 1.0, 0.0),
                (40.0, 1.0, 2.0),
            ],
            closed: false,
            up: PathUp::Fixed((0.0, 0.0, 1.0)),
        };
        let rail = Rail::points(&spec).unwrap();
        let len = rail.length();
        let stepped = |a: f64, b: f64| -> f64 {
            const N: usize = 4000;
            (0..N)
                .map(|i| {
                    let s = |i: usize| a + (b - a) * i as f64 / N as f64;
                    rail.angle(s(i), s(i + 1)).unwrap()
                })
                .sum()
        };
        for i in 0..40 {
            for width in [0.05, 0.4, 3.0, 25.0] {
                let a = (len - width) * f64::from(i) / 39.0;
                let (t, want) = (rail.turning(a, a + width).unwrap(), stepped(a, a + width));
                assert!(
                    (t - want).abs() <= 1e-3 * want + 1e-5,
                    "{a} + {width}: {t} for {want}"
                );
                assert!(t >= rail.angle(a, a + width).unwrap() - 1e-12);
            }
        }
        // (It does bend to and fro there: far more than its two ends show.)
        let (t, shown) = (rail.turning(0.0, len), rail.angle(0.0, len));
        assert!(t.unwrap() > shown.unwrap() + 1.0, "{t:?} {shown:?}");
    }

    #[test]
    fn a_stretch_across_an_inflection_turns_no_less_than_its_frames_do() {
        // Value: protects=the turning over a short stretch is never read smaller than it is (by more
        // than the 1 % its users allow for), which bounds how far an arm swings between two
        // samples; fails_when=a table piece holds an inflection between two of its quarter points,
        // so a stretch across it reads as the angle between its two ends, all but nothing;
        // why_new=the test above allows a fixed 1e-5 rad and hits no such stretch; seam=none
        let (s60, c60) = 60f64.to_radians().sin_cos();
        let specs = [
            vec![
                (0.0, 0.0, 0.0),
                (1.0, 0.0, 0.0),
                (1.0 + c60, -s60, 0.0),
                (2.4396926, -0.5240053, 0.0),
            ],
            // Waves, and a bend that runs out into a straight.
            (0..13)
                .map(|i| {
                    (
                        f64::from(i),
                        0.3 * f64::from(i).cos(),
                        0.1 * f64::from(i).sin(),
                    )
                })
                .collect(),
            vec![
                (0.0, 0.0, 0.0),
                (5.0, 0.0, 0.0),
                (9.0, 2.0, 0.0),
                (30.0, 12.5, 0.0),
            ],
        ];
        for points in specs {
            let rail = Rail::points(&PointPathSpec {
                points,
                closed: false,
                up: PathUp::Fixed((0.0, 0.0, 1.0)),
            })
            .unwrap();
            let len = rail.length();
            for width in [0.004 * len, 0.02 * len, 0.1 * len] {
                for i in 0..400 {
                    let a = (len - width) * f64::from(i) / 399.0;
                    const N: usize = 48;
                    let at = |k: usize| a + width * k as f64 / N as f64;
                    let want: f64 = (0..N).map(|k| rail.angle(at(k), at(k + 1)).unwrap()).sum();
                    let t = rail.turning(a, a + width).unwrap();
                    assert!(1.01 * t >= want - 1e-9, "{a} + {width}: {t} for {want}");
                }
            }
        }
    }

    #[test]
    fn stations_space_the_locus_not_the_spine() {
        // A planar ring of radius 100 (counter-clockwise, up +Z): local +X = up × tangent
        // points INTO the ring, so (20, 0, 0) runs on radius 80.
        let rail = Rail::points(&ring_spec(64, 100.0)).unwrap();
        let p = [20.0, 0.0, 0.0];
        let table = rail.locus(p, 0.0, rail.length()).unwrap();
        let ratio = table.length() / rail.length();
        assert!((ratio - 0.8).abs() < 1e-4, "{ratio}");
        let st = rail.stations(p, 10.0, 0.0, 205.0).unwrap();
        assert_eq!(st[0], 0.0);
        for w in st.windows(2) {
            let a = rail.locus_point(p, w[0]).unwrap();
            let b = rail.locus_point(p, w[1]).unwrap();
            let arc = rail.locus(p, w[0], w[1]).unwrap().length();
            assert!((arc - 10.0).abs() < 1e-7, "{arc}");
            // Chord a touch shorter than the arc on radius 80.
            assert!(norm(sub(a, b)) < 10.0 && norm(sub(a, b)) > 9.99);
        }
        // 205 mm of spine is ~164 mm of locus: 17 stations (0, 10, …, 160).
        assert_eq!(st.len(), 17);
    }

    #[test]
    fn a_trace_follows_the_locus_and_keeps_the_frame_up() {
        let rail = Rail::points(&ring_spec(48, 60.0)).unwrap();
        let p = [-5.0, 3.0, 0.0];
        let spec = rail.trace(p, 10.0, 150.0).unwrap();
        let PathUp::PerPoint(ups) = &spec.up else {
            panic!("per-point up")
        };
        assert_eq!(ups.len(), spec.points.len());
        for u in ups {
            assert!((u.2 - 1.0).abs() < 1e-9);
        }
        // Every point is 65 from the centre and at height 3.
        for &(x, y, z) in &spec.points {
            assert!(((x * x + y * y).sqrt() - 65.0).abs() < 2e-3);
            assert!((z - 3.0).abs() < 1e-9);
        }
    }

    #[test]
    fn a_point_past_the_bend_centre_folds() {
        // Ring radius 60; a point 70 toward the inside sits past the centre.
        let rail = Rail::points(&ring_spec(48, 60.0)).unwrap();
        let fold = rail
            .first_fold([70.0, 0.0, 0.0], 0.0, 50.0, 0.0)
            .unwrap()
            .expect("folds");
        assert!(fold.0 >= 0.0 && fold.0 < 1.0);
        assert!(rail
            .first_fold([-30.0, 0.0, 0.0], 0.0, 50.0, 0.0)
            .unwrap()
            .is_none());
    }

    /// `backlash` widens every gap by exactly that much at the pitch line (the teeth as much
    /// thinner, their stations unchanged); one that would leave less than half a tooth is
    /// refused (`E0523`).
    #[test]
    fn backlash_widens_every_gap_by_its_amount_and_keeps_the_stations() {
        let straight = PointPathSpec {
            points: (0..=10).map(|i| (20.0 * i as f64, 0.0, 0.0)).collect(),
            closed: false,
            up: PathUp::Fixed((0.0, 0.0, 1.0)),
        };
        let rail = Rail::points(&straight).unwrap();
        let spec = |b: f64| RackSpec {
            module: 1.0,
            pressure_angle: 20f64.to_radians(),
            width: 3.4,
            pitch_point: (8.0, 6.0),
            pitch_z: 0.0,
            dir: (-1.0, 0.0),
            s0: 10.0,
            s1: 180.0,
            backing: 2.5,
            backlash: b,
        };
        // the gap's width at the pitch line (its outline's y = 0), from its flank lines
        let width_at_pitch = |l: &RackLayout| {
            let g = l.gap_outline;
            let x_at = |a: (f64, f64), b: (f64, f64)| a.0 + (b.0 - a.0) * (0.0 - a.1) / (b.1 - a.1);
            x_at(g[1], g[2]) - x_at(g[0], g[3])
        };
        let plain = rack_layout(&rail, &spec(0.0)).unwrap();
        let loose = rack_layout(&rail, &spec(0.2)).unwrap();
        assert!((width_at_pitch(&plain) - std::f64::consts::PI / 2.0).abs() < 1e-9);
        assert!((width_at_pitch(&loose) - width_at_pitch(&plain) - 0.2).abs() < 1e-9);
        assert_eq!(plain.teeth, loose.teeth);
        assert!(matches!(
            rack_layout(&rail, &spec(std::f64::consts::PI / 4.0 + 0.01)),
            Err(RackError::Spec(_))
        ));
        assert!(matches!(
            rack_layout(&rail, &spec(-0.1)),
            Err(RackError::Spec(_))
        ));
    }

    /// Where a rack all round its loop closes on itself the first and the last gap are one: a
    /// ring where they lie within 1e-3 mm (a hair short of a lap or past it), else each prism
    /// keeps its own side of the band's end, and the two meet past it. Any other rack's end gaps
    /// are whole.
    #[test]
    fn a_rack_that_closes_on_its_loop_halves_its_end_gaps() {
        // The pitch line on radius 50.01: 100 teeth and 0.063 mm.
        let rail = Rail::points(&ring_spec(72, 58.01)).unwrap();
        let spec = |s1: f64| RackSpec {
            module: 1.0,
            pressure_angle: 20f64.to_radians(),
            width: 4.0,
            pitch_point: (8.0, 6.0),
            pitch_z: 0.0,
            dir: (-1.0, 0.0),
            s0: 0.0,
            s1,
            backing: 3.0,
            backlash: 0.1,
        };
        let round = rack_layout(&rail, &spec(rail.length() - 1.0)).unwrap();
        assert_eq!(round.teeth.len(), 100);
        let Some(Closing::Halves([first, last])) = round.closing else {
            panic!("closes by halves, got {:?}", round.closing);
        };
        let whole = round.gap_outline;
        assert_eq!((first[1], first[2]), (whole[1], whole[2]));
        assert_eq!((last[0], last[3]), (whole[0], whole[3]));
        // 0.1 mm past the middle, over the 0.063 mm the rack leaves open.
        for (x, want) in [
            (first[0].0, -0.1),
            (first[3].0, -0.1),
            (last[1].0, 0.1),
            (last[2].0, 0.1),
        ] {
            assert!((x - want).abs() < 1e-9, "{x}, want {want}");
        }
        let one_less = rack_layout(&rail, &spec(rail.length() - 5.0)).unwrap();
        assert_eq!((one_less.teeth.len(), one_less.closing), (99, None));
        // 100 teeth on radius 50: the spline through the points is 2.5e-5 mm short of it.
        for r in [58.0, 58.00003] {
            let rail = Rail::points(&ring_spec(72, r)).unwrap();
            let ring = rack_layout(&rail, &spec(rail.length() - 1.0)).unwrap();
            assert_eq!(ring.closing, Some(Closing::Ring), "R = {r}");
            assert!((ring.band_to - ring.band_from - rail.length()).abs() < 1e-12);
        }
        // Short by 0.006 mm: no ring, and the message says by how much.
        let short = Rail::points(&ring_spec(72, 57.999)).unwrap();
        match rack_layout(&short, &spec(short.length() - 1.0)) {
            Err(RackError::Range(m)) => assert!(m.contains("0.0073 mm longer"), "{m}"),
            other => panic!("expected the rack too long, got {other:?}"),
        }
    }

    /// A loop that crosses itself brings the ends of a rack together with a whole lobe of it
    /// untoothed: no ring, and no closing gap.
    #[test]
    fn a_rack_whose_ends_meet_at_a_crossing_of_the_loop_does_not_close() {
        // A figure of eight, one lobe 40 mm wide and one 15, crossing itself in the origin.
        let n = 48;
        let points = (0..n)
            .map(|i| {
                let (sin, cos) = (std::f64::consts::TAU * f64::from(i) / f64::from(n)).sin_cos();
                let r = if 2 * i <= n { 40.0 } else { 15.0 };
                (r * sin, r * sin * cos, 0.0)
            })
            .collect();
        let rail = Rail::points(&PointPathSpec {
            points,
            closed: true,
            up: PathUp::Fixed((0.0, 0.0, 1.0)),
        })
        .unwrap();
        let off = |s: f64| norm(rail.frame(s).unwrap().origin);
        // Where the path comes back to the crossing, the wide lobe behind it.
        let near = (400..950)
            .map(|k| rail.length() * f64::from(k) / 1000.0)
            .min_by(|a, b| off(*a).total_cmp(&off(*b)))
            .unwrap();
        let (mut lo, mut hi) = (near - 0.2, near + 0.2);
        for _ in 0..80 {
            let (a, b) = (lo + (hi - lo) / 3.0, hi - (hi - lo) / 3.0);
            if off(a) < off(b) {
                hi = b;
            } else {
                lo = a;
            }
        }
        let back = 0.5 * (lo + hi);
        assert!(off(back) < 1e-6 && back > 0.6 * rail.length());
        // 160 teeth from the crossing to the crossing, the gaps at both ends in it.
        let pitch = back / 160.0;
        let spec = RackSpec {
            module: pitch / std::f64::consts::PI,
            pressure_angle: 20f64.to_radians(),
            width: 2.0,
            pitch_point: (0.0, 0.0),
            pitch_z: 0.0,
            dir: (0.0, 1.0),
            s0: 0.5 * pitch,
            s1: back - 0.4 * pitch,
            backing: 1.0,
            backlash: 0.0,
        };
        let rack = rack_layout(&rail, &spec).unwrap();
        assert_eq!(rack.teeth.len(), 160);
        let (first, last) = (rack.gaps[0], rack.gaps[160]);
        assert!(norm(sub(first.origin, last.origin)) < RACK_CLOSED_MM);
        assert_eq!(rack.closing, None);
        assert!((rack.band_to - rack.band_from - back).abs() < 1e-3);
    }

    /// A pitch point `z` along the frame on a curve: the band ends in the frame at `s + z`, off
    /// the end gap's middle. The closing halves part at that end, not in the middle; a band that
    /// ends outside the gap (the tooth beside it cut short) is refused.
    #[test]
    fn an_offset_band_ends_inside_its_end_gaps() {
        let spec = |x: f64, z: f64, s1: f64| RackSpec {
            module: 1.0,
            pressure_angle: 20f64.to_radians(),
            width: 4.0,
            pitch_point: (x, 6.0),
            pitch_z: z,
            dir: (-1.0, 0.0),
            s0: 0.0,
            s1,
            backing: 3.0,
            backlash: 0.0,
        };
        let rail = Rail::points(&ring_spec(72, 58.3)).unwrap();
        // The band turns by 0.6 / 58.3 on radius 28.3: it ends 0.309 before the gap's middle
        // there, 0.33 at the tips and 0.29 at the root.
        let round = rack_layout(&rail, &spec(30.0, 0.6, rail.length() - 5.0)).unwrap();
        let Some(Closing::Halves([first, last])) = round.closing else {
            panic!("closes by halves, got {:?}", round.closing);
        };
        // (The first may not reach past the root's half width, 0.330.)
        assert!((first[0].0 + 0.3304).abs() < 1e-3, "{first:?}");
        assert!((last[1].0 + 0.19).abs() < 0.03, "{last:?}");
        // On radius 20 of 100 a millimetre of z ends the band 0.8 mm off: outside the gap.
        let rail = Rail::points(&ring_spec(72, 100.0)).unwrap();
        match rack_layout(&rail, &spec(80.0, 1.0, 60.0)) {
            Err(RackError::TooTight { why, .. }) => assert!(why.contains("end gap"), "{why}"),
            other => panic!("expected the band's end refused, got {other:?}"),
        }
        assert!(rack_layout(&rail, &spec(0.0, 1.0, 60.0)).is_ok());
    }

    /// A pitch point `z` along the frame (a pinion ahead of the carriage's station): on a
    /// straight stretch the band swept `z` further along holds every gap; on a climbing turn
    /// it would miss them (the band is in the frame at `s + z`, the gaps at `s`, `z` along it)
    /// — refused with the `s`, never built with uncut teeth.
    #[test]
    fn an_offset_pitch_point_is_held_on_a_straight_and_refused_where_the_band_misses() {
        let straight = PointPathSpec {
            points: (0..=10).map(|i| (20.0 * i as f64, 0.0, 0.0)).collect(),
            closed: false,
            up: PathUp::Fixed((0.0, 0.0, 1.0)),
        };
        let n = 40;
        let turn = PointPathSpec {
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
            up: PathUp::Fixed((0.0, 0.0, 1.0)),
        };
        for dir in [(-1.0, 0.0), (1.0, 0.0)] {
            let spec = |len: f64| RackSpec {
                module: 1.0,
                pressure_angle: 20f64.to_radians(),
                width: 3.4,
                pitch_point: (8.0 * -dir.0, 6.0),
                pitch_z: 5.75,
                dir,
                s0: 10.0,
                s1: len - 10.0,
                backing: 2.5,
                backlash: 0.0,
            };
            let rail = Rail::points(&straight).unwrap();
            let layout = rack_layout(&rail, &spec(rail.length())).unwrap();
            let rolled = rail
                .rolling([8.0 * -dir.0, 6.0, 5.75], 10.0, rail.length() - 10.0)
                .unwrap()
                .length();
            let teeth = layout.teeth.len() as f64;
            assert!(
                (teeth - rolled / std::f64::consts::PI).abs() <= 1.0,
                "{teeth} teeth"
            );
            let rail = Rail::points(&turn).unwrap();
            assert!(
                matches!(
                    rack_layout(&rail, &spec(rail.length())),
                    Err(RackError::TooTight { .. })
                ),
                "the band would miss the gaps on the turn"
            );
            // In the profile plane the same rack is fine.
            let mut flat = spec(rail.length());
            flat.pitch_z = 0.0;
            assert!(rack_layout(&rail, &flat).is_ok());
        }
    }

    #[test]
    fn the_separating_axis_bound_sees_gaps_and_overlaps() {
        let id = PathFrame {
            origin: [0.0; 3],
            x: [1.0, 0.0, 0.0],
            y: [0.0, 1.0, 0.0],
            z: [0.0, 0.0, 1.0],
        };
        let sq = [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)];
        let a = Convex::prism(&id, &sq, 0.0, 1.0);
        let moved = PathFrame {
            origin: [2.5, 0.0, 0.0],
            ..id
        };
        let b = Convex::prism(&moved, &sq, 0.0, 1.0);
        assert!((separation(&a, &b) - 0.5).abs() < 1e-12);
        let over = PathFrame {
            origin: [1.5, 0.0, 0.0],
            ..id
        };
        assert!(separation(&a, &Convex::prism(&over, &sq, 0.0, 1.0)) < 0.0);
    }
}
