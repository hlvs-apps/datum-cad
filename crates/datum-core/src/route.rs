//! # `route` — path, arc-length and chain-motion math for the `ride` connector (W6)
//!
//! Pure, deterministic geometry: no kernel calls, no I/O, no `HashMap`, every loop bounded.
//! It owns only PATH and POSE math; the assembly walk (`assembly.rs`) owns every placement
//! and calls in here (plan A5). Canonical units: mm and rad. Every failure is a typed
//! [`RouteError`] (the `ride` wiring maps each to a localized E-code), never a panic.
//!
//! ## The path: [`Route`]
//!
//! A [`Route`] is built from the very [`PointPathSpec`] the kernel sweeps a track along
//! ([`GeometryBackend::sweep_point_path`](crate::geom::GeometryBackend::sweep_point_path))
//! and reproduces the kernel's SPINE — the same curve family on the same parameterization
//! (OCCT `GeomAPI_Interpolate` with no tangents given, which the shim calls):
//!
//! - parameters are chord lengths: `u_0 = 0`, `u_i = u_(i-1) + |p_i - p_(i-1)|`; a loop adds
//!   the closing chord, so its parameter period is `U = u_n`;
//! - open, 2 points: the straight segment; open, 3 points: the parabola through them;
//! - open, ≥ 4 points: the C2 cubic spline with a knot at every point whose end slopes are
//!   the derivative of the cubic through the first (last) four points at the end;
//! - closed: the cubic spline through `p_0 … p_(n-1), p_0` (a knot at every point) with BOTH
//!   end slopes the derivative at `u_0` of the cubic (3 points: the parabola) through the
//!   first four points — C2 everywhere except the seam, which is C1.
//!
//! The `up` field is the kernel's too: one fixed direction, or per-point directions blended
//! by a non-uniform Catmull-Rom cubic on the same parameters. The upright [`Frame`] at a
//! station is (unit tangent, `up` minus its tangential part, their cross product) — exactly
//! the frame the swept profile is seated in. A route is rejected where the kernel would
//! reject the sweep's frame (the path within 1° of `up`, a collapsing `up` blend, a cusp).
//!
//! ## Arc length with a proven bound
//!
//! Every spline span is a cubic Bézier; it is subdivided (de Casteljau, deterministic order)
//! into LEAVES. On a leaf the true arc length lies between its chord `Lc` and its control
//! polygon `Lp`; the leaf length is estimated by `(Lc + Lp) / 2` (Gravesen), so the cumulative
//! error is at most `Σ (Lp - Lc) / 2`. Within a leaf `s(u)` is linear; the speed `|P'|` there
//! is bracketed by the Bernstein coefficients of `|P'|²` (`m ≤ |P'| ≤ M`, in leaf units), so
//! the within-leaf error is at most `(M - m) / 4`. [`Route::length_error_bound`] is the sum
//! of both — a bound on `|ŝ(u) - s(u)|` for EVERY `u` (up to floating-point rounding, which is
//! ~1e-12 relative). A leaf is accepted only with a PROVEN positive speed lower bound, so the
//! tangent exists everywhere (else [`RouteError::Cusp`]).
//!
//! ## Chains, closure and the tensioner
//!
//! A chain of `N` rigid links of pitch `p` rides the route with its joint centres ON the
//! path, consecutive joints exactly `p` apart (chord). Joint 0 sits at the PHASE (an arc
//! length); every next joint is the FIRST point ahead at chord distance `p`, found by sphere
//! tracing (`u += |d| / V` with `V` a proven speed bound: every step is root-free, so the
//! first crossing is never skipped). A closed chain closes when the would-be joint `N` lands
//! on joint 0; [`ClosureGap`] reports the miss.
//!
//! A real loop never closes for every phase on a rigid track (the polygon effect changes the
//! needed length), so it closes with a [`Tensioner`]: chosen path points move by
//! `t · w_i · d` (a sliding idler: `w_i = 1` on its wrap, a ramp along the runs feeding it).
//! The tensioned spine keeps the BASE parameterization, so it is exactly
//! `P_t(u) = P_0(u) + t · W(u) · d` with `W` the same spline fit of the weights — linear in
//! `t`, equal to the kernel spine at `t = 0`. [`solve_closure`] finds the `t` in the travel
//! range that closes the loop at a phase (deterministic bracketing + Illinois, bounded
//! iterations); no root in range is [`RouteError::NoClosure`] carrying the best residual.
//! Phases are arc lengths on the BASE route (`t`-independent), so the same phase names the
//! same joint-0 parameter for every `t`.
//!
//! ## Motion over a circulation: [`Ride`]
//!
//! [`Ride::simulate`] sweeps the phase over a COMPLETE circulation (joint 0 once round the
//! loop, every link through every track position) or over the derived pattern period (joint
//! 0 advances to where joint `m` was, `m` the link pattern's period — an exact period of the
//! kinds-at-positions configuration, see [`MotionSpan::PatternPeriod`]); never one pitch
//! (plan OV6). At each sample the loop is closed with the tensioner and every joint's
//! relative angles (yaw about the link's `up`, pitch about its lateral axis, twist about the
//! link) and every link's chord-vs-path deviation are measured.
//!
//! Between samples the worst value is CERTIFIED by a Lipschitz split, with NO monotonicity
//! assumed anywhere. Per interval `[a, b]`, `Ride::enclose` (private) proves bounds `D_j ≥ |du_j/dφ|`
//! on every joint parameter and `D_t ≥ |dt/dφ|` on the tensioner: the loop's constraints
//! are differentiated into a recursion along the chain, every factor of it is enclosed
//! over a box around the samples from proven per-span bounds, and a bootstrap
//! (`D·h ≤ R`) shows the motion never leaves the box — so a joint or the tensioner may turn
//! back inside the interval and is still covered (by its total variation `D·h`, not by its
//! endpoint difference). Then each joint's spatial path length is at most
//! `τ = V·D_j·h + W·D_t·h` (proven speed bound `V` of the tensioned spine, proven `|W|`),
//! each link direction turns by at most `(τ_0 + τ_1) / p`, its upright frame by at most that
//! plus the `up` projection's sensitivity, so each angle changes by at most a known `G`,
//! LINEAR in the phase; hence on `[a, b]` the angle never exceeds `(θ_a + θ_b + G) / 2`
//! (an angle's own turning point inside the interval is exactly what this split covers).
//! The tensioner envelope is certified the same way, `(t_a + t_b ± D_t·h) / 2`. Intervals
//! are bisected until each bound is within the requested resolution of the worst sample
//! (or decides a limit); an interval whose enclosure fails even at the finest level (a
//! link at 90° to the track, a tensioner the closure is insensitive to) is
//! [`RouteError::MotionIrregular`]. Rounding: interval arithmetic uses ordinary rounding,
//! the rates are inflated by a relative 1e-9.

use std::collections::BTreeMap;

use crate::geom::{validate_point_path, PathUp, PointPathDefect, PointPathSpec};

// ---------------------------------------------------------------------------------------
// Constants
// ---------------------------------------------------------------------------------------

/// Relative tolerance on one arc-length leaf's bracket: a leaf is subdivided until
/// `Lp - Lc ≤ 2 · ARC_REL_TOL · Lp`, so the cumulative length error is at most
/// `ARC_REL_TOL · length` (plus the local term) — 2.6e-5 mm on a 2.6 m conveyor loop.
pub const ARC_REL_TOL: f64 = 1e-8;

/// Absolute tolerance (mm) on one leaf's within-leaf linear `s(u)` model, `(M - m) / 4`.
pub const ARC_LOCAL_TOL: f64 = 1e-7;

/// The hard cap on arc-length leaves (bounds the work on an untrusted path).
pub const ARC_MAX_LEAVES: usize = 2_000_000;

/// Joint placement tolerance (mm): a placed joint's chord to its predecessor is within
/// this of the pitch.
pub const PLACE_TOL: f64 = 1e-11;

/// Closure tolerance (mm): a solved loop's [`ClosureSolution::residual`] is within this.
pub const CLOSURE_TOL: f64 = 1e-7;

/// Limit on the closing joint's parameter error when reusing circulation for threading.
/// A small spatial residual alone could occur at a different crossing of the path.
const SHARED_SEAM_PARAM_TOL: f64 = 1e-6;

/// The default angular resolution of [`Ride::simulate`] (rad): the certified worst angle
/// is within this of the worst sampled angle unless refinement is capped. 0.5°.
pub const DEFAULT_ANGLE_RESOLUTION: f64 = 0.5 * std::f64::consts::PI / 180.0;

/// The default deviation resolution of [`Ride::simulate`] (mm): the certified worst
/// deviation is within this of the worst per-sample bound.
pub const DEFAULT_DEVIATION_RESOLUTION: f64 = 0.05;

/// The default tensioner resolution of [`Ride::simulate`] (mm): the certified tensioner
/// travel envelope is within this of the sampled one.
pub const DEFAULT_TENSION_RESOLUTION: f64 = 0.01;

/// The default sample budget of [`Ride::simulate`] (each sample is one closure solve).
pub const DEFAULT_MAX_SAMPLES: usize = 200_000;

const ARC_MAX_DEPTH: u32 = 40;
const PLACE_MAX_ITER: usize = 200_000;
const CLOSURE_MAX_ITER: usize = 200;
const CLOSURE_GRID: usize = 16;
const CLOSURE_PROBES: usize = 48;
/// Kernel-mirrored frame checks (shim.cpp `PP_*`): stations per span, min, max.
const KERNEL_STATIONS_PER_SPAN: usize = 32;
const KERNEL_MIN_STATIONS: usize = 512;
const KERNEL_MAX_STATIONS: usize = 1 << 18;
/// sin(1°): the path may not run within 1° of `up` (kernel `PP_UP_MIN_SIN`).
const UP_MIN_SIN: f64 = 0.017452406;
/// A blended per-point `up` shorter than this collapsed (kernel check).
const UP_MIN_BLEND: f64 = 0.5;
/// A link frame degenerates when `up` comes within ~3° of the link (rad).
const PSI_MIN: f64 = 0.05;
const MOTION_MAX_DEPTH: u32 = 30;
/// Chord points per link for the deviation measure (`λ = i / DEV_SAMPLES`).
const DEV_SAMPLES: usize = 16;
/// How far a complete span's end tension may differ from its start (mm).
const PERIOD_TOL: f64 = 1e-5;
const UP_BOUND_MAX_DEPTH: u32 = 10;
/// The absolute slack (mm / spine-parameter units) on a PROVEN-monotone quantity's
/// endpoint difference: the two samples are closure solutions to within the solver's
/// tolerances ([`CLOSURE_TOL`], [`PLACE_TOL`]), so their difference is known to about that.
const MONOTONE_SLACK: f64 = 1e-6;
/// Bootstrap rounds of the per-interval rate enclosure before the interval is split.
const ENCLOSE_ROUNDS: usize = 8;

// ---------------------------------------------------------------------------------------
// Errors
// ---------------------------------------------------------------------------------------

/// A failure of the route / chain-motion math. Each is a typed, recoverable condition (the
/// `ride` wiring maps every variant to a localized E-code); nothing here panics.
#[derive(Clone, Debug, PartialEq)]
pub enum RouteError {
    /// The point list or `up` is degenerate — the geometry-free rule the kernel runs first
    /// ([`validate_point_path`]).
    InvalidPath(PointPathDefect),
    /// The spine's tangent vanishes (no positive speed could be proven) near `near`.
    Cusp {
        /// A point of the spine near the cusp (mm).
        near: [f64; 3],
    },
    /// The path runs within 1° of the `up` in force near `near`: the upright frame
    /// degenerates (the kernel rejects the same sweep).
    UpAlongPath {
        /// A spine point near the degenerate station (mm).
        near: [f64; 3],
    },
    /// A per-point `up` blend collapses (shorter than 0.5) near `near`.
    UpTurnsTooFast {
        /// A spine point near the collapse (mm).
        near: [f64; 3],
    },
    /// The arc-length subdivision exceeded [`ARC_MAX_LEAVES`].
    TooComplex {
        /// How many leaves were needed when the cap hit.
        leaves: usize,
    },
    /// The chain spec is unusable.
    InvalidChain {
        /// What is wrong.
        reason: String,
    },
    /// The tensioner spec is unusable.
    InvalidTensioner {
        /// What is wrong.
        reason: String,
    },
    /// The link pattern, limits or motion spec is unusable.
    InvalidMotion {
        /// What is wrong.
        reason: String,
    },
    /// On an open path, joint `joint` would lie past the path's end.
    ChainLeavesPath {
        /// The joint that does not fit.
        joint: usize,
    },
    /// An open chain on a closed route is longer than the loop: joint `joint` wraps past
    /// joint 0.
    ChainOverlapsItself {
        /// The first joint past joint 0.
        joint: usize,
    },
    /// The whole loop stays within one pitch of joint `joint` — no next joint exists.
    PitchExceedsLoop {
        /// The joint with no successor.
        joint: usize,
    },
    /// Placing joint `joint` did not converge (a pathologically tangential crossing).
    PlacementStalled {
        /// The joint being placed.
        joint: usize,
        /// Its remaining chord error (mm, negative = short).
        residual: f64,
    },
    /// No tensioner position in the travel range closes the loop at `phase` (plan OV5).
    NoClosure {
        /// The phase (base-route arc length of joint 0, mm).
        phase: f64,
        /// The tensioner position with the smallest |residual| evaluated.
        best_t: f64,
        /// That residual (mm; > 0 the chain is too long, < 0 too short).
        best_residual: f64,
        /// The residual at the travel's lower end.
        residual_at_min: f64,
        /// The residual at the travel's upper end.
        residual_at_max: f64,
    },
    /// The closure root-finder did not reach [`CLOSURE_TOL`]: it ran out of iterations, or
    /// the residual JUMPS across zero (a joint switching between pitch-sphere crossings, a
    /// path grazing a pitch sphere) so no tensioner position closes the loop there.
    ClosureNotConverged {
        /// The phase (mm).
        phase: f64,
        /// The last tensioner position.
        t: f64,
        /// Its residual (mm).
        residual: f64,
    },
    /// An interval of the motion sweep could not be certified even at the finest
    /// refinement: the joint / tensioner rates could not be enclosed there (a link at 90°
    /// to the track — the chain would jam —, a tensioner the closure is insensitive to, a
    /// degenerate link frame), or a sanity check of the proven bounds failed.
    MotionIrregular {
        /// The interval's start phase (mm).
        phase: f64,
        /// The joint (or link) involved.
        joint: usize,
        /// Which check failed.
        reason: &'static str,
    },
    /// A complete span's end configuration does not match its start (the closure solver
    /// switched branches): the sweep is not a period.
    PeriodMismatch {
        /// Tensioner position at the start phase.
        t_start: f64,
        /// Tensioner position at the end phase.
        t_end: f64,
    },
}

fn fmt_point(p: &[f64; 3]) -> String {
    format!("({:.3}, {:.3}, {:.3})", p[0], p[1], p[2])
}

impl std::fmt::Display for RouteError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            RouteError::InvalidPath(d) => write!(f, "invalid route: {d}"),
            RouteError::Cusp { near } => {
                write!(
                    f,
                    "the route has a cusp (zero tangent) near {}",
                    fmt_point(near)
                )
            }
            RouteError::UpAlongPath { near } => write!(
                f,
                "the route runs parallel to `up` near {}; the upright frame is undefined there",
                fmt_point(near)
            ),
            RouteError::UpTurnsTooFast { near } => write!(
                f,
                "the `up` directions turn too fast near {}",
                fmt_point(near)
            ),
            RouteError::TooComplex { leaves } => write!(
                f,
                "the route needs more than {ARC_MAX_LEAVES} arc-length pieces ({leaves})"
            ),
            RouteError::InvalidChain { reason } => write!(f, "invalid chain: {reason}"),
            RouteError::InvalidTensioner { reason } => write!(f, "invalid tensioner: {reason}"),
            RouteError::InvalidMotion { reason } => write!(f, "invalid motion check: {reason}"),
            RouteError::ChainLeavesPath { joint } => {
                write!(f, "the chain runs off the end of the path at joint {joint}")
            }
            RouteError::ChainOverlapsItself { joint } => write!(
                f,
                "the open chain is longer than the loop: joint {joint} wraps past joint 0"
            ),
            RouteError::PitchExceedsLoop { joint } => write!(
                f,
                "the whole loop stays within one pitch of joint {joint}: no next joint"
            ),
            RouteError::PlacementStalled { joint, residual } => write!(
                f,
                "placing joint {joint} did not converge (chord error {residual:.3e} mm)"
            ),
            RouteError::NoClosure {
                phase,
                best_t,
                best_residual,
                residual_at_min,
                residual_at_max,
            } => write!(
                f,
                "the chain loop cannot close inside the tensioner travel at phase {phase:.3} mm: \
                 best residual {best_residual:.4} mm at t = {best_t:.4} mm (residual \
                 {residual_at_min:.4} mm at the travel's start, {residual_at_max:.4} mm at its \
                 end; > 0 = chain too long, < 0 = too short)"
            ),
            RouteError::ClosureNotConverged { phase, t, residual } => write!(
                f,
                "closing the loop at phase {phase:.3} mm did not converge (t = {t:.6} mm, \
                 residual {residual:.3e} mm)"
            ),
            RouteError::MotionIrregular {
                phase,
                joint,
                reason,
            } => write!(
                f,
                "the chain motion is irregular near phase {phase:.4} mm at joint {joint}: {reason}"
            ),
            RouteError::PeriodMismatch { t_start, t_end } => write!(
                f,
                "the motion span is not a period: the tensioner closes at t = {t_start:.6} mm at \
                 its start but t = {t_end:.6} mm at its end"
            ),
        }
    }
}

impl std::error::Error for RouteError {}

// ---------------------------------------------------------------------------------------
// Small vector helpers
// ---------------------------------------------------------------------------------------

type V3 = [f64; 3];

#[inline]
fn add(a: V3, b: V3) -> V3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
#[inline]
fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
#[inline]
fn scale(a: V3, k: f64) -> V3 {
    [a[0] * k, a[1] * k, a[2] * k]
}
#[inline]
fn axpy(a: V3, k: f64, b: V3) -> V3 {
    [a[0] + k * b[0], a[1] + k * b[1], a[2] + k * b[2]]
}
#[inline]
fn dot(a: V3, b: V3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
#[inline]
fn cross(a: V3, b: V3) -> V3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
#[inline]
fn norm(a: V3) -> f64 {
    dot(a, a).sqrt()
}
#[inline]
fn mid(a: V3, b: V3) -> V3 {
    [
        (a[0] + b[0]) * 0.5,
        (a[1] + b[1]) * 0.5,
        (a[2] + b[2]) * 0.5,
    ]
}
/// `|a - b|` with the kernel's operation order (gp_Pnt::Distance).
#[inline]
fn dist(a: V3, b: V3) -> f64 {
    norm(sub(a, b))
}
/// Whether `m` is a proper rotation (orthonormal, det +1) within 1e-6.
fn orthonormal(m: &[[f64; 3]; 3]) -> bool {
    if !m.iter().flatten().all(|v| v.is_finite()) {
        return false;
    }
    for i in 0..3 {
        for j in 0..3 {
            let d: f64 = (0..3).map(|k| m[k][i] * m[k][j]).sum();
            if (d - if i == j { 1.0 } else { 0.0 }).abs() > 1e-6 {
                return false;
            }
        }
    }
    let det = m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
        - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
        + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
    (det - 1.0).abs() <= 1e-6
}

fn mat3(a: &[[f64; 3]; 3], b: &[[f64; 3]; 3]) -> [[f64; 3]; 3] {
    let mut m = [[0.0; 3]; 3];
    for (i, row) in m.iter_mut().enumerate() {
        for (j, cell) in row.iter_mut().enumerate() {
            *cell = (0..3).map(|k| a[i][k] * b[k][j]).sum();
        }
    }
    m
}

fn transpose3(a: &[[f64; 3]; 3]) -> [[f64; 3]; 3] {
    let mut m = [[0.0; 3]; 3];
    for (i, row) in m.iter_mut().enumerate() {
        for (j, cell) in row.iter_mut().enumerate() {
            *cell = a[j][i];
        }
    }
    m
}

/// The unit quaternion `(w, x, y, z)` of a rotation matrix (Shepperd's method).
fn quat_of(m: &[[f64; 3]; 3]) -> [f64; 4] {
    let tr = m[0][0] + m[1][1] + m[2][2];
    if tr > 0.0 {
        let s = (tr + 1.0).sqrt() * 2.0;
        [
            0.25 * s,
            (m[2][1] - m[1][2]) / s,
            (m[0][2] - m[2][0]) / s,
            (m[1][0] - m[0][1]) / s,
        ]
    } else if m[0][0] > m[1][1] && m[0][0] > m[2][2] {
        let s = (1.0 + m[0][0] - m[1][1] - m[2][2]).max(0.0).sqrt() * 2.0;
        [
            (m[2][1] - m[1][2]) / s,
            0.25 * s,
            (m[0][1] + m[1][0]) / s,
            (m[0][2] + m[2][0]) / s,
        ]
    } else if m[1][1] > m[2][2] {
        let s = (1.0 + m[1][1] - m[0][0] - m[2][2]).max(0.0).sqrt() * 2.0;
        [
            (m[0][2] - m[2][0]) / s,
            (m[0][1] + m[1][0]) / s,
            0.25 * s,
            (m[1][2] + m[2][1]) / s,
        ]
    } else {
        let s = (1.0 + m[2][2] - m[0][0] - m[1][1]).max(0.0).sqrt() * 2.0;
        [
            (m[1][0] - m[0][1]) / s,
            (m[0][2] + m[2][0]) / s,
            (m[1][2] + m[2][1]) / s,
            0.25 * s,
        ]
    }
}

/// A link frame's axes as COLUMNS (`[x y z]`).
fn link_axes(l: &LinkPose) -> [[f64; 3]; 3] {
    [
        [l.x[0], l.y[0], l.z[0]],
        [l.x[1], l.y[1], l.z[1]],
        [l.x[2], l.y[2], l.z[2]],
    ]
}

/// The mover's joint frame relative to the receiver's at one pose (see
/// [`JointRangeLimit`]): the identity at the neutral pose.
pub fn joint_rotation(limit: &JointRangeLimit, prev: &LinkPose, next: &LinkPose) -> [[f64; 3]; 3] {
    let wp = mat3(&link_axes(prev), &limit.prev_frame);
    let wn = mat3(&link_axes(next), &limit.next_frame);
    let (recv, mov) = if limit.mover_next { (wp, wn) } else { (wn, wp) };
    mat3(&transpose3(&recv), &mov)
}

/// The two measures of a joint range at relative rotation `r`, in [`JointMeasure::of`]
/// order: a ball's `[tilt, |twist|]`, a hinge's `[turn, off-axis]` (the turn unwrapped to
/// within a half turn of the range's middle).
pub fn range_measures(limit: &JointRangeLimit, r: &[[f64; 3]; 3]) -> [f64; 2] {
    match limit.range {
        crate::joint::JointRange::Ball { .. } => {
            let (tilt, _, tau) = crate::joint::swing_twist(r);
            [tilt, tau.abs()]
        }
        crate::joint::JointRange::Hinge { lo, hi } => {
            let off = r[0][0].clamp(-1.0, 1.0).acos();
            let q = quat_of(r);
            let mut a = 2.0 * q[1].atan2(q[0]);
            let mid = 0.5 * (lo + hi);
            a += std::f64::consts::TAU * ((mid - a) / std::f64::consts::TAU).round();
            [a, off]
        }
    }
}

fn unit(a: V3) -> Option<V3> {
    let n = norm(a);
    if n.is_finite() && n > 0.0 {
        Some(scale(a, 1.0 / n))
    } else {
        None
    }
}

// ---------------------------------------------------------------------------------------
// Spline fitting — the kernel's interpolant (GeomAPI_Interpolate, no tangents)
// ---------------------------------------------------------------------------------------

/// Chord-length parameters exactly as the kernel computes them (`u_0 = 0`; a loop adds the
/// closing chord, so it has `n + 1` entries).
fn chord_params(points: &[V3], closed: bool) -> Vec<f64> {
    let n = points.len();
    let m = if closed { n + 1 } else { n };
    let mut u = Vec::with_capacity(m);
    u.push(0.0);
    for i in 1..m {
        let d = dist(points[i - 1], points[i % n]);
        u.push(u[i - 1] + d);
    }
    u
}

/// The derivative at node `r` of the Lagrange polynomial through `(x_j, y_j)`.
fn lagrange_derivative_at_node(x: &[f64], y: &[f64], r: usize) -> f64 {
    let xr = x[r];
    let mut out = 0.0;
    for (j, (&xj, &yj)) in x.iter().zip(y).enumerate() {
        let coef = if j == r {
            x.iter()
                .enumerate()
                .filter(|&(m, _)| m != r)
                .map(|(_, &xm)| 1.0 / (xr - xm))
                .sum::<f64>()
        } else {
            let num: f64 = x
                .iter()
                .enumerate()
                .filter(|&(m, _)| m != j && m != r)
                .map(|(_, &xm)| xr - xm)
                .product();
            let den: f64 = x
                .iter()
                .enumerate()
                .filter(|&(m, _)| m != j)
                .map(|(_, &xm)| xj - xm)
                .product();
            num / den
        };
        out += coef * yj;
    }
    out
}

/// Solve a tridiagonal system (sub `a`, diagonal `b`, super `c`, right side `r`) by the
/// Thomas algorithm. Only called on the strictly diagonally dominant spline systems.
fn thomas(a: &[f64], b: &[f64], c: &[f64], r: &[f64]) -> Vec<f64> {
    let n = b.len();
    let mut cp = vec![0.0; n];
    let mut rp = vec![0.0; n];
    cp[0] = c[0] / b[0];
    rp[0] = r[0] / b[0];
    for i in 1..n {
        let den = b[i] - a[i] * cp[i - 1];
        cp[i] = c[i] / den;
        rp[i] = (r[i] - a[i] * rp[i - 1]) / den;
    }
    let mut x = vec![0.0; n];
    x[n - 1] = rp[n - 1];
    for i in (0..n - 1).rev() {
        x[i] = rp[i] - cp[i] * x[i + 1];
    }
    x
}

/// The complete (clamped) C2 cubic spline through `(u_i, y_i)`, `i = 0..=m`, with end
/// slopes `s0`, `s1`, as per-span power coefficients `[a, b, c, d]` in `t = u - u_i`.
fn complete_spline(u: &[f64], y: &[f64], s0: f64, s1: f64) -> Vec<[f64; 4]> {
    let m = u.len() - 1;
    let h: Vec<f64> = u.windows(2).map(|w| w[1] - w[0]).collect();
    let delta: Vec<f64> = y
        .windows(2)
        .zip(&h)
        .map(|(w, &hi)| (w[1] - w[0]) / hi)
        .collect();
    // Moments M_0..M_m (second derivatives at the knots).
    let mut a = vec![0.0; m + 1];
    let mut b = vec![0.0; m + 1];
    let mut c = vec![0.0; m + 1];
    let mut r = vec![0.0; m + 1];
    b[0] = 2.0 * h[0];
    c[0] = h[0];
    r[0] = 6.0 * (delta[0] - s0);
    for i in 1..m {
        a[i] = h[i - 1];
        b[i] = 2.0 * (h[i - 1] + h[i]);
        c[i] = h[i];
        r[i] = 6.0 * (delta[i] - delta[i - 1]);
    }
    a[m] = h[m - 1];
    b[m] = 2.0 * h[m - 1];
    r[m] = 6.0 * (s1 - delta[m - 1]);
    let mm = thomas(&a, &b, &c, &r);
    (0..m)
        .map(|i| {
            let hi = h[i];
            [
                y[i],
                delta[i] - hi * (2.0 * mm[i] + mm[i + 1]) / 6.0,
                mm[i] / 2.0,
                (mm[i + 1] - mm[i]) / (6.0 * hi),
            ]
        })
        .collect()
}

/// The kernel's interpolant of scalar data `y` at the parameters `u` (closed: `u` has one
/// more entry than `y`), as per-span power coefficients.
fn fit_scalar(u: &[f64], y: &[f64], closed: bool) -> Vec<[f64; 4]> {
    let n = y.len();
    if closed {
        // PerformPeriodic: knots at every parameter (multiplicity 2 at the seam), both end
        // derivatives = the one-sided Lagrange derivative at the first point.
        let k = if n >= 4 { 4 } else { 3 };
        let s = lagrange_derivative_at_node(&u[..k], &y[..k], 0);
        let mut ext = y.to_vec();
        ext.push(y[0]);
        return complete_spline(u, &ext, s, s);
    }
    match n {
        2 => vec![[y[0], (y[1] - y[0]) / (u[1] - u[0]), 0.0, 0.0]],
        3 => {
            // Degree 2 through the three points (knots at the ends only).
            let (h0, h1) = (u[1] - u[0], u[2] - u[1]);
            let f01 = (y[1] - y[0]) / h0;
            let f12 = (y[2] - y[1]) / h1;
            let f012 = (f12 - f01) / (h0 + h1);
            vec![
                [y[0], f01 - f012 * h0, f012, 0.0],
                [y[1], f01 + f012 * h0, f012, 0.0],
            ]
        }
        _ => {
            let s0 = lagrange_derivative_at_node(&u[..4], &y[..4], 0);
            let s1 = lagrange_derivative_at_node(&u[n - 4..], &y[n - 4..], 3);
            complete_spline(u, y, s0, s1)
        }
    }
}

/// Power coefficients of a scalar span → its cubic Bézier ordinates over `t ∈ [0, h]`.
fn scalar_bezier(c: &[f64; 4], h: f64) -> [f64; 4] {
    let (p0, p1, p2, p3) = (c[0], c[1] * h, c[2] * h * h, c[3] * h * h * h);
    [
        p0,
        p0 + p1 / 3.0,
        p0 + 2.0 * p1 / 3.0 + p2 / 3.0,
        p0 + p1 + p2 + p3,
    ]
}

// ---------------------------------------------------------------------------------------
// The spine curve
// ---------------------------------------------------------------------------------------

/// A piecewise-cubic spine in power form per span.
#[derive(Clone, Debug, PartialEq)]
struct Curve {
    closed: bool,
    /// Span boundaries `u_0 = 0 < … < u_m = U`.
    knots: Vec<f64>,
    /// Per span `[a, b, c, d]`: `P = a + b t + c t² + d t³`, `t = u - u_i`.
    coef: Vec<[V3; 4]>,
}

impl Curve {
    fn fit(points: &[V3], knots: Vec<f64>, closed: bool) -> Curve {
        let comp = |k: usize| {
            let y: Vec<f64> = points.iter().map(|p| p[k]).collect();
            fit_scalar(&knots, &y, closed)
        };
        let (cx, cy, cz) = (comp(0), comp(1), comp(2));
        let coef = cx
            .iter()
            .zip(&cy)
            .zip(&cz)
            .map(|((x, y), z)| {
                [
                    [x[0], y[0], z[0]],
                    [x[1], y[1], z[1]],
                    [x[2], y[2], z[2]],
                    [x[3], y[3], z[3]],
                ]
            })
            .collect();
        Curve {
            closed,
            knots,
            coef,
        }
    }

    /// The open C2 cubic through `points` at the parameters `knots` with the given derivatives
    /// at both ends (the kernel's `GeomAPI_Interpolate` with its end tangents loaded).
    fn clamped(points: &[V3], knots: &[f64], ends: [V3; 2]) -> Curve {
        let comp = |k: usize| {
            let y: Vec<f64> = points.iter().map(|p| p[k]).collect();
            complete_spline(knots, &y, ends[0][k], ends[1][k])
        };
        let (cx, cy, cz) = (comp(0), comp(1), comp(2));
        let coef = (0..knots.len() - 1)
            .map(|i| std::array::from_fn(|j| [cx[i][j], cy[i][j], cz[i][j]]))
            .collect();
        Curve {
            closed: false,
            knots: knots.to_vec(),
            coef,
        }
    }

    fn spans(&self) -> usize {
        self.coef.len()
    }

    /// The parameter length `U`.
    fn period(&self) -> f64 {
        self.knots[self.coef.len()]
    }

    /// `u` wrapped into `[0, U)` (closed) or clamped into `[0, U]` (open).
    fn wrap(&self, u: f64) -> f64 {
        let big_u = self.period();
        if self.closed {
            let w = u.rem_euclid(big_u);
            if w >= big_u {
                0.0
            } else {
                w
            }
        } else {
            u.clamp(0.0, big_u)
        }
    }

    fn span_of(&self, w: f64) -> usize {
        self.knots
            .partition_point(|&k| k <= w)
            .saturating_sub(1)
            .min(self.spans() - 1)
    }

    fn locate(&self, u: f64) -> (usize, f64) {
        let w = self.wrap(u);
        let i = self.span_of(w);
        (i, w - self.knots[i])
    }

    fn point(&self, u: f64) -> V3 {
        let (i, t) = self.locate(u);
        let [a, b, c, d] = self.coef[i];
        axpy(a, t, axpy(b, t, axpy(c, t, d)))
    }

    fn d1(&self, u: f64) -> (V3, V3) {
        let (i, t) = self.locate(u);
        let [a, b, c, d] = self.coef[i];
        let p = axpy(a, t, axpy(b, t, axpy(c, t, d)));
        let dp = axpy(b, t, axpy(scale(c, 2.0), t, scale(d, 3.0)));
        (p, dp)
    }

    /// `|P''|` bound on span `i` (P'' is linear in `t`, so its norm peaks at an end).
    fn span_accel_bound(&self, i: usize) -> f64 {
        let [_, _, c, d] = self.coef[i];
        let h = self.knots[i + 1] - self.knots[i];
        let a0 = scale(c, 2.0);
        let a1 = axpy(a0, 6.0 * h, d);
        norm(a0).max(norm(a1))
    }

    fn span_bezier(&self, i: usize) -> [V3; 4] {
        let h = self.knots[i + 1] - self.knots[i];
        let [a, b, c, d] = self.coef[i];
        let p1 = scale(b, h);
        let p2 = scale(c, h * h);
        let p3 = scale(d, h * h * h);
        [
            a,
            axpy(a, 1.0 / 3.0, p1),
            add(axpy(a, 2.0 / 3.0, p1), scale(p2, 1.0 / 3.0)),
            add(add(a, p1), add(p2, p3)),
        ]
    }

    /// A proven bound on `|dP/du|` over span `i` (convex hull of the derivative's
    /// Bézier control vectors).
    fn span_speed_bound(&self, i: usize) -> f64 {
        let h = self.knots[i + 1] - self.knots[i];
        let b = self.span_bezier(i);
        (0..3)
            .map(|k| norm(sub(b[k + 1], b[k])) * 3.0 / h)
            .fold(0.0, f64::max)
    }

    fn speed_bound(&self) -> f64 {
        (0..self.spans())
            .map(|i| self.span_speed_bound(i))
            .fold(0.0, f64::max)
    }

    /// `self + t · w · d` (the tensioned spine; `w` is the weight spline on the same knots).
    fn displaced(&self, w: &[[f64; 4]], d: V3, t: f64) -> Curve {
        let coef = self
            .coef
            .iter()
            .zip(w)
            .map(|(c, wc)| {
                [
                    axpy(c[0], t * wc[0], d),
                    axpy(c[1], t * wc[1], d),
                    axpy(c[2], t * wc[2], d),
                    axpy(c[3], t * wc[3], d),
                ]
            })
            .collect();
        Curve {
            closed: self.closed,
            knots: self.knots.clone(),
            coef,
        }
    }

    /// The maximum of a per-span quantity over every span meeting the (unwrapped)
    /// parameter range between `ua` and `ub`.
    fn range_max(&self, vals: &[f64], ua: f64, ub: f64) -> f64 {
        self.range_max_by(ua, ub, |i| vals[i])
    }

    /// [`Curve::range_max`] of a quantity computed per span on demand.
    fn range_max_by(&self, ua: f64, ub: f64, f: impl Fn(usize) -> f64) -> f64 {
        let (lo, hi) = if ua <= ub { (ua, ub) } else { (ub, ua) };
        let big_u = self.period();
        let m = self.spans();
        if self.closed {
            if hi - lo >= big_u {
                return (0..m).map(&f).fold(0.0, f64::max);
            }
            let w = self.wrap(lo);
            let end = w + (hi - lo);
            let mut i = self.span_of(w);
            let mut lap = 0.0;
            let mut best = f(i);
            for _ in 0..=m {
                if self.knots[i + 1] + lap >= end {
                    break;
                }
                i += 1;
                if i == m {
                    i = 0;
                    lap += big_u;
                }
                best = best.max(f(i));
            }
            best
        } else {
            let i0 = self.span_of(lo.clamp(0.0, big_u));
            let i1 = self.span_of(hi.clamp(0.0, big_u));
            (i0..=i1).map(f).fold(0.0, f64::max)
        }
    }
}

// ---------------------------------------------------------------------------------------
// Bézier leaf measures (arc length)
// ---------------------------------------------------------------------------------------

fn split_bezier(b: &[V3; 4]) -> ([V3; 4], [V3; 4]) {
    let m01 = mid(b[0], b[1]);
    let m12 = mid(b[1], b[2]);
    let m23 = mid(b[2], b[3]);
    let m012 = mid(m01, m12);
    let m123 = mid(m12, m23);
    let m = mid(m012, m123);
    ([b[0], m01, m012, m], [m, m123, m23, b[3]])
}

/// `(chord, control polygon, min, max)` of a Bézier leaf, the last two the Bernstein
/// bounds of its speed SQUARED in leaf units (`t ∈ [0, 1]`).
fn leaf_measures(b: &[V3; 4]) -> (f64, f64, f64, f64) {
    let lc = dist(b[3], b[0]);
    let lp = dist(b[1], b[0]) + dist(b[2], b[1]) + dist(b[3], b[2]);
    let d0 = scale(sub(b[1], b[0]), 3.0);
    let d1 = scale(sub(b[2], b[1]), 3.0);
    let d2 = scale(sub(b[3], b[2]), 3.0);
    let beta = [
        dot(d0, d0),
        dot(d0, d1),
        (dot(d0, d2) + 2.0 * dot(d1, d1)) / 3.0,
        dot(d1, d2),
        dot(d2, d2),
    ];
    let lo = beta.iter().copied().fold(f64::INFINITY, f64::min);
    let hi = beta.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    (lc, lp, lo, hi)
}

/// The piecewise-linear `s(u)` model over the arc-length leaves.
#[derive(Clone, Debug, PartialEq)]
struct ArcTable {
    /// Leaf start parameters, plus the end `U` (strictly increasing).
    u: Vec<f64>,
    /// Cumulative arc length at each `u` entry (the last is the total).
    s: Vec<f64>,
    /// A bound on `|ŝ(u) - s(u)|` for every `u`.
    bound: f64,
}

impl ArcTable {
    fn build(curve: &Curve) -> Result<ArcTable, RouteError> {
        let mut u = Vec::new();
        let mut s = Vec::new();
        let mut acc = 0.0;
        let mut cum = 0.0;
        let mut local: f64 = 0.0;
        for i in 0..curve.spans() {
            let (k0, h) = (curve.knots[i], curve.knots[i + 1] - curve.knots[i]);
            let mut stack: Vec<([V3; 4], f64, f64, u32)> =
                vec![(curve.span_bezier(i), 0.0, 1.0, 0)];
            while let Some((b, t0, t1, depth)) = stack.pop() {
                let (lc, lp, lo2, hi2) = leaf_measures(&b);
                let speed_ok = lo2 > 0.0;
                let (lo, hi) = (lo2.max(0.0).sqrt(), hi2.max(0.0).sqrt());
                let ok = speed_ok
                    && lp - lc <= 2.0 * ARC_REL_TOL * lp
                    && (hi - lo) / 4.0 <= ARC_LOCAL_TOL;
                if ok || depth >= ARC_MAX_DEPTH {
                    if !speed_ok {
                        return Err(RouteError::Cusp { near: b[0] });
                    }
                    u.push(k0 + h * t0);
                    s.push(acc);
                    acc += (lc + lp) / 2.0;
                    cum += (lp - lc) / 2.0;
                    local = local.max((hi - lo) / 4.0);
                    if u.len() > ARC_MAX_LEAVES {
                        return Err(RouteError::TooComplex { leaves: u.len() });
                    }
                } else {
                    let (l, r) = split_bezier(&b);
                    let tm = 0.5 * (t0 + t1);
                    stack.push((r, tm, t1, depth + 1));
                    stack.push((l, t0, tm, depth + 1));
                }
            }
        }
        u.push(curve.period());
        s.push(acc);
        Ok(ArcTable {
            u,
            s,
            bound: cum + local,
        })
    }

    fn total(&self) -> f64 {
        self.s[self.s.len() - 1]
    }

    /// `ŝ(u)` for `u` in `[0, U]`.
    fn s_of(&self, u: f64) -> f64 {
        let k = self
            .u
            .partition_point(|&x| x <= u)
            .saturating_sub(1)
            .min(self.u.len() - 2);
        let f = (u - self.u[k]) / (self.u[k + 1] - self.u[k]);
        self.s[k] + f * (self.s[k + 1] - self.s[k])
    }

    /// The slope `du/dŝ` of leaf `k` (the model is linear on each leaf).
    fn slope(&self, k: usize) -> f64 {
        (self.u[k + 1] - self.u[k]) / (self.s[k + 1] - self.s[k])
    }

    /// The largest slope `du/dŝ` over the leaves meeting `[w, w + len]` (`w` in `[0, U]`,
    /// wrapping round a loop): the exact Lipschitz constant of `u(ŝ)` there.
    fn rate_max(&self, w: f64, len: f64, closed: bool) -> f64 {
        let leaves = self.u.len() - 1;
        let big_u = self.u[leaves];
        if closed && len >= big_u {
            return (0..leaves).map(|k| self.slope(k)).fold(0.0, f64::max);
        }
        let end = w + len;
        let mut k = self
            .u
            .partition_point(|&x| x <= w)
            .saturating_sub(1)
            .min(leaves - 1);
        let mut lap = 0.0;
        let mut best = self.slope(k);
        for _ in 0..=leaves {
            if self.u[k + 1] + lap >= end {
                break;
            }
            k += 1;
            if k == leaves {
                if !closed {
                    break;
                }
                k = 0;
                lap += big_u;
            }
            best = best.max(self.slope(k));
        }
        best
    }

    /// The inverse `u(ŝ)` for `ŝ` in `[0, L]`.
    fn u_of(&self, s: f64) -> f64 {
        let k = self
            .s
            .partition_point(|&x| x <= s)
            .saturating_sub(1)
            .min(self.s.len() - 2);
        let f = (s - self.s[k]) / (self.s[k + 1] - self.s[k]);
        self.u[k] + f * (self.u[k + 1] - self.u[k])
    }
}

// ---------------------------------------------------------------------------------------
// The `up` field (port of the kernel's UpField)
// ---------------------------------------------------------------------------------------

#[derive(Clone, Debug, PartialEq)]
enum UpField {
    Fixed(V3),
    PerPoint {
        ups: Vec<V3>,
        params: Vec<f64>,
        closed: bool,
    },
}

impl UpField {
    fn new(up: &PathUp, params: &[f64], closed: bool) -> UpField {
        let nrm = |&(x, y, z): &(f64, f64, f64)| {
            let v = [x, y, z];
            scale(v, 1.0 / norm(v))
        };
        match up {
            PathUp::Fixed(u) => UpField::Fixed(nrm(u)),
            PathUp::PerPoint(v) if v.len() == 1 => UpField::Fixed(nrm(&v[0])),
            PathUp::PerPoint(v) => UpField::PerPoint {
                ups: v.iter().map(nrm).collect(),
                params: params.to_vec(),
                closed,
            },
        }
    }

    fn per_point_parts(&self) -> Option<(&[V3], &[f64], bool)> {
        match self {
            UpField::Fixed(_) => None,
            UpField::PerPoint {
                ups,
                params,
                closed,
            } => Some((ups, params, *closed)),
        }
    }

    fn param(ups: &[V3], params: &[f64], closed: bool, i: i64) -> f64 {
        let n = ups.len() as i64;
        if !closed {
            return params[i.clamp(0, n - 1) as usize];
        }
        let period = params[n as usize] - params[0];
        let mut k = i % n;
        let mut wraps = i / n;
        if k < 0 {
            k += n;
            wraps -= 1;
        }
        params[k as usize] + wraps as f64 * period
    }

    fn value_at(ups: &[V3], closed: bool, i: i64) -> V3 {
        let n = ups.len() as i64;
        if !closed {
            return ups[i.clamp(0, n - 1) as usize];
        }
        ups[(((i % n) + n) % n) as usize]
    }

    fn slope(ups: &[V3], params: &[f64], closed: bool, i: i64) -> V3 {
        let n = ups.len() as i64;
        let (mut a, mut b) = (i - 1, i + 1);
        if !closed {
            a = a.max(0);
            b = b.min(n - 1);
        }
        let dt = Self::param(ups, params, closed, b) - Self::param(ups, params, closed, a);
        if dt > 0.0 {
            scale(
                sub(
                    Self::value_at(ups, closed, b),
                    Self::value_at(ups, closed, a),
                ),
                1.0 / dt,
            )
        } else {
            [0.0; 3]
        }
    }

    /// The (unnormalized) blended `up` at a WRAPPED / clamped parameter `u`.
    fn at(&self, u: f64) -> V3 {
        let (ups, params, closed) = match self {
            UpField::Fixed(v) => return *v,
            UpField::PerPoint {
                ups,
                params,
                closed,
            } => (ups.as_slice(), params.as_slice(), *closed),
        };
        let n = ups.len() as i64;
        let segs = if closed { n } else { n - 1 };
        let i =
            (params[..=segs as usize].partition_point(|&p| p <= u) as i64 - 1).clamp(0, segs - 1);
        let t0 = Self::param(ups, params, closed, i);
        let t1 = Self::param(ups, params, closed, i + 1);
        let h = t1 - t0;
        let s = if h > 0.0 {
            ((u - t0) / h).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let (s2, s3) = (s * s, s * s * s);
        let v0 = Self::value_at(ups, closed, i);
        let v1 = Self::value_at(ups, closed, i + 1);
        let m0 = Self::slope(ups, params, closed, i);
        let m1 = Self::slope(ups, params, closed, i + 1);
        let mut out = scale(v0, 2.0 * s3 - 3.0 * s2 + 1.0);
        out = axpy(out, h * (s3 - 2.0 * s2 + s), m0);
        out = axpy(out, -2.0 * s3 + 3.0 * s2, v1);
        axpy(out, h * (s3 - s2), m1)
    }

    /// A proven bound on `|d(up / |up|) / du|` over each spine span (0 for a fixed `up`).
    fn rate_bounds(&self, spans: usize) -> Vec<f64> {
        let Some((ups, params, closed)) = self.per_point_parts() else {
            return vec![0.0; spans];
        };
        (0..spans)
            .map(|i| {
                let i = i as i64;
                let t0 = Self::param(ups, params, closed, i);
                let h = Self::param(ups, params, closed, i + 1) - t0;
                let v0 = Self::value_at(ups, closed, i);
                let v1 = Self::value_at(ups, closed, i + 1);
                let m0 = Self::slope(ups, params, closed, i);
                let m1 = Self::slope(ups, params, closed, i + 1);
                let b = [v0, axpy(v0, h / 3.0, m0), axpy(v1, -h / 3.0, m1), v1];
                up_rate_bound(&b, h, 0)
            })
            .collect()
    }
}

/// `max |d(û)/du|` bound for a cubic Bézier `up` segment over a parameter span `h`:
/// `max |up'| / min |up|` with both from Bernstein bounds, subdividing until `|up|²`'s
/// lower bound is positive.
fn up_rate_bound(b: &[V3; 4], h: f64, depth: u32) -> f64 {
    let d = [sub(b[1], b[0]), sub(b[2], b[1]), sub(b[3], b[2])];
    let dmax = d.iter().map(|v| norm(*v) * 3.0 / h).fold(0.0, f64::max);
    // |up|² as a degree-6 Bernstein polynomial.
    const C3: [f64; 4] = [1.0, 3.0, 3.0, 1.0];
    const C6: [f64; 7] = [1.0, 6.0, 15.0, 20.0, 15.0, 6.0, 1.0];
    let mut beta = [0.0; 7];
    for (i, bi) in b.iter().enumerate() {
        for (j, bj) in b.iter().enumerate() {
            beta[i + j] += C3[i] * C3[j] * dot(*bi, *bj);
        }
    }
    let lo = beta
        .iter()
        .zip(C6)
        .map(|(v, c)| v / c)
        .fold(f64::INFINITY, f64::min);
    if lo > 0.0 {
        return dmax / lo.sqrt();
    }
    if depth >= UP_BOUND_MAX_DEPTH {
        return f64::INFINITY;
    }
    let (l, r) = split_bezier(b);
    up_rate_bound(&l, h * 0.5, depth + 1).max(up_rate_bound(&r, h * 0.5, depth + 1))
}

// ---------------------------------------------------------------------------------------
// Route
// ---------------------------------------------------------------------------------------

/// The upright frame of a route at a station: the frame a swept profile is seated in.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Frame {
    /// The spine point (mm).
    pub origin: [f64; 3],
    /// The unit tangent (direction of travel).
    pub tangent: [f64; 3],
    /// The unit `up`: the `up` field with its tangential part removed (the profile's +Y).
    pub up: [f64; 3],
    /// `up × tangent`: the unit lateral axis, to the LEFT of travel for an upward `up`
    /// (the profile's +X).
    pub lateral: [f64; 3],
}

/// A path through ordered points — the kernel's sweep spine plus its `up` field — with
/// arc length (proven error bound), positions, tangents and upright frames. See the module
/// docs for the exact curve family.
#[derive(Clone, Debug, PartialEq)]
pub struct Route {
    points: Vec<V3>,
    curve: Curve,
    up: UpField,
    arc: ArcTable,
}

impl Route {
    /// Build the route of a point-path spec (the same spec `sweep_point_path` consumes).
    ///
    /// Errors: [`RouteError::InvalidPath`] (the kernel's geometry-free rules),
    /// [`RouteError::Cusp`], [`RouteError::UpAlongPath`], [`RouteError::UpTurnsTooFast`]
    /// (the kernel's frame checks, at the kernel's stations), [`RouteError::TooComplex`].
    pub fn from_point_path(spec: &PointPathSpec) -> Result<Route, RouteError> {
        validate_point_path(spec).map_err(RouteError::InvalidPath)?;
        let points: Vec<V3> = spec.points.iter().map(|&(x, y, z)| [x, y, z]).collect();
        let knots = chord_params(&points, spec.closed);
        let up = UpField::new(&spec.up, &knots, spec.closed);
        let curve = Curve::fit(&points, knots, spec.closed);
        Route::assemble(points, curve, up)
    }

    /// The route of an open spline through `points` at the ascending parameters `params` (from
    /// `0`) with the derivatives `ends` at its ends and one fixed `up`: a transition of a
    /// [`crate::segment_path::SegmentPath`].
    pub(crate) fn clamped(
        points: &[V3],
        params: &[f64],
        ends: [V3; 2],
        up: V3,
    ) -> Result<Route, RouteError> {
        if points.len() < 2 || points.len() != params.len() {
            return Err(RouteError::InvalidPath(PointPathDefect::TooFewPoints {
                got: points.len().min(params.len()),
                min: 2,
            }));
        }
        let curve = Curve::clamped(points, params, ends);
        Route::assemble(points.to_vec(), curve, UpField::Fixed(up))
    }

    fn assemble(points: Vec<V3>, curve: Curve, up: UpField) -> Result<Route, RouteError> {
        check_stations(&curve, &up)?;
        let arc = ArcTable::build(&curve)?;
        Ok(Route {
            points,
            curve,
            up,
            arc,
        })
    }

    /// Whether the route is a closed loop.
    pub fn is_closed(&self) -> bool {
        self.curve.closed
    }

    /// The route's points (mm), in order.
    pub fn points(&self) -> &[[f64; 3]] {
        &self.points
    }

    /// The spine parameter of every point (chord length; a loop has one more entry — the
    /// closing parameter `U`).
    pub fn point_params(&self) -> &[f64] {
        &self.curve.knots
    }

    /// The parameter length `U` (a loop's parameter period).
    pub fn param_length(&self) -> f64 {
        self.curve.period()
    }

    /// The arc length (mm), within [`Route::length_error_bound`] of the true length.
    pub fn length(&self) -> f64 {
        self.arc.total()
    }

    /// A proven bound (mm) on the error of every arc-length value this route returns.
    pub fn length_error_bound(&self) -> f64 {
        self.arc.bound
    }

    /// How many arc-length leaves the route was split into.
    pub fn arc_leaves(&self) -> usize {
        self.arc.u.len() - 1
    }

    /// The arc length at spine parameter `u`. A loop accepts any `u` (laps add the
    /// length); an open route clamps `u` into `[0, U]`.
    pub fn arc_at_param(&self, u: f64) -> f64 {
        let big_u = self.curve.period();
        if self.curve.closed {
            let lap = (u / big_u).floor();
            let mut w = u - lap * big_u;
            let mut lap = lap;
            if w >= big_u {
                w -= big_u;
                lap += 1.0;
            }
            let w = w.max(0.0);
            lap * self.arc.total() + self.arc.s_of(w)
        } else {
            self.arc.s_of(u.clamp(0.0, big_u))
        }
    }

    /// The largest `du/ds` of [`Route::param_at_arc`] over the parameter range between
    /// `ua` and `ub` (unwrapped on a loop): its exact Lipschitz constant there.
    fn param_rate_max(&self, ua: f64, ub: f64) -> f64 {
        let (lo, hi) = if ua <= ub { (ua, ub) } else { (ub, ua) };
        let w = self.curve.wrap(lo);
        self.arc.rate_max(w, hi - lo, self.curve.closed)
    }

    /// The spine parameter at arc length `s` (the inverse of [`Route::arc_at_param`]).
    pub fn param_at_arc(&self, s: f64) -> f64 {
        let len = self.arc.total();
        if self.curve.closed {
            let lap = (s / len).floor();
            let mut w = s - lap * len;
            let mut lap = lap;
            if w >= len {
                w -= len;
                lap += 1.0;
            }
            let w = w.max(0.0);
            lap * self.curve.period() + self.arc.u_of(w)
        } else {
            self.arc.u_of(s.clamp(0.0, len))
        }
    }

    /// The spine point at parameter `u` (mm).
    pub fn point_at_param(&self, u: f64) -> [f64; 3] {
        self.curve.point(u)
    }

    /// `dP/du` at parameter `u` (not normalized).
    pub fn derivative_at_param(&self, u: f64) -> [f64; 3] {
        self.curve.d1(u).1
    }

    /// `dP/du` and `d²P/du²` at parameter `u`.
    pub(crate) fn derivatives_at_param(&self, u: f64) -> (V3, V3) {
        let (i, t) = self.curve.locate(u);
        let [_, _, c, d] = self.curve.coef[i];
        (self.curve.d1(u).1, axpy(scale(c, 2.0), 6.0 * t, d))
    }

    /// The spine point at arc length `s` (mm).
    pub fn point_at(&self, s: f64) -> [f64; 3] {
        self.point_at_param(self.param_at_arc(s))
    }

    /// The unit tangent at arc length `s`. Always defined: construction PROVES a positive
    /// speed on every arc-length leaf (else [`RouteError::Cusp`]).
    pub fn tangent_at(&self, s: f64) -> [f64; 3] {
        let d = self.derivative_at_param(self.param_at_arc(s));
        scale(d, 1.0 / norm(d))
    }

    /// The normalized `up` FIELD at parameter `u` (before removing its tangential part).
    /// Errors ([`RouteError::UpTurnsTooFast`]) where a per-point blend collapses to zero.
    pub fn up_field_at_param(&self, u: f64) -> Result<[f64; 3], RouteError> {
        let v = self.up.at(self.curve.wrap(u));
        unit(v).ok_or(RouteError::UpTurnsTooFast {
            near: self.curve.point(u),
        })
    }

    /// The upright frame at parameter `u`.
    pub fn frame_at_param(&self, u: f64) -> Result<Frame, RouteError> {
        frame_of(&self.curve, &self.up, u)
    }

    /// The upright frame at arc length `s`.
    pub fn frame_at(&self, s: f64) -> Result<Frame, RouteError> {
        self.frame_at_param(self.param_at_arc(s))
    }

    /// Place a chain with joint 0 at arc length `phase`: every next joint is the FIRST
    /// point ahead at chord distance `pitch` from its predecessor. A closed chain needs a
    /// closed route and reports its [`ClosureGap`]; an open chain must fit on the path
    /// ([`RouteError::ChainLeavesPath`]) or inside one lap of a loop
    /// ([`RouteError::ChainOverlapsItself`]).
    pub fn place_chain(&self, chain: &ChainSpec, phase: f64) -> Result<ChainPlacement, RouteError> {
        chain.validate(self.is_closed())?;
        let u0 = self.param_at_arc(phase);
        let bounds = SpineBounds::of(&self.curve);
        if chain.closed {
            let (us, residual) = closed_chain_params(&self.curve, bounds, u0, chain)?;
            Ok(self.placement_from(&self.curve, &us, chain, Some(residual)))
        } else {
            let limit = if self.is_closed() {
                u0 + self.curve.period()
            } else {
                self.curve.period()
            };
            let mut us = vec![u0];
            let mut q = self.curve.point(u0);
            for j in 1..=chain.links {
                let u = next_joint(&self.curve, bounds, q, us[j - 1], chain.pitch, j)?;
                if u > limit {
                    return Err(if self.is_closed() {
                        RouteError::ChainOverlapsItself { joint: j }
                    } else {
                        RouteError::ChainLeavesPath { joint: j }
                    });
                }
                q = self.curve.point(u);
                us.push(u);
            }
            Ok(self.placement_from(&self.curve, &us, chain, None))
        }
    }

    fn placement_from(
        &self,
        curve: &Curve,
        us: &[f64],
        chain: &ChainSpec,
        residual: Option<f64>,
    ) -> ChainPlacement {
        let count = if chain.closed {
            chain.links
        } else {
            chain.links + 1
        };
        let joints: Vec<PlacedJoint> = us[..count]
            .iter()
            .map(|&u| PlacedJoint {
                param: u,
                arc: self.arc_at_param(u),
                point: curve.point(u),
            })
            .collect();
        let closure = residual.map(|r| ClosureGap {
            gap: dist(joints[0].point, joints[count - 1].point) - chain.pitch,
            residual: r,
        });
        ChainPlacement { joints, closure }
    }

    /// The route with the tensioner at travel `t`: points moved by `t · w_i · d`, the
    /// spine `P_0(u) + t · W(u) · d` on the BASE parameterization (see the module docs),
    /// the same `up` field. Errors as [`Route::from_point_path`] plus
    /// [`RouteError::InvalidTensioner`].
    pub fn tensioned(&self, tensioner: &Tensioner, t: f64) -> Result<Route, RouteError> {
        let fam = Family::new(self, tensioner)?;
        if !t.is_finite() {
            return Err(RouteError::InvalidTensioner {
                reason: "the travel `t` must be finite".into(),
            });
        }
        let points = self
            .points
            .iter()
            .zip(&tensioner.weights)
            .map(|(p, &w)| axpy(*p, t * w, fam.dir))
            .collect();
        Route::assemble(points, fam.curve_at(&self.curve, t), self.up.clone())
    }
}

/// The kernel's frame checks at the kernel's stations (cusp, collapsing `up`, path along
/// `up`), so a route exists exactly where the swept track's frame does.
fn check_stations(curve: &Curve, up: &UpField) -> Result<(), RouteError> {
    let spans = curve.spans().max(1);
    let ns = (spans * KERNEL_STATIONS_PER_SPAN).clamp(KERNEL_MIN_STATIONS, KERNEL_MAX_STATIONS);
    let u1 = curve.period();
    for k in 0..=ns {
        let u = if k == ns {
            u1
        } else {
            u1 * k as f64 / ns as f64
        };
        let (p, d1) = curve.d1(u);
        let m = norm(d1);
        if m.is_nan() || m <= 1e-12 {
            return Err(RouteError::Cusp { near: p });
        }
        let t = scale(d1, 1.0 / m);
        let raw = up.at(curve.wrap(u));
        let um = norm(raw);
        if um.is_nan() || um <= UP_MIN_BLEND {
            return Err(RouteError::UpTurnsTooFast { near: p });
        }
        let upv = scale(raw, 1.0 / um);
        let uperp = sub(upv, scale(t, dot(upv, t)));
        if norm(uperp) < UP_MIN_SIN {
            return Err(RouteError::UpAlongPath { near: p });
        }
    }
    Ok(())
}

fn frame_of(curve: &Curve, up: &UpField, u: f64) -> Result<Frame, RouteError> {
    let (p, d1) = curve.d1(u);
    let tangent = unit(d1).ok_or(RouteError::Cusp { near: p })?;
    let raw = up.at(curve.wrap(u));
    let upv = unit(raw).ok_or(RouteError::UpTurnsTooFast { near: p })?;
    let uperp = sub(upv, scale(tangent, dot(upv, tangent)));
    let up_dir = match unit(uperp) {
        Some(v) if norm(uperp) > 1e-9 => v,
        _ => return Err(RouteError::UpAlongPath { near: p }),
    };
    Ok(Frame {
        origin: p,
        tangent,
        up: up_dir,
        lateral: cross(up_dir, tangent),
    })
}

// ---------------------------------------------------------------------------------------
// Chain placement
// ---------------------------------------------------------------------------------------

/// A chain of `links` rigid links whose joint centres are `pitch` apart (chord).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ChainSpec {
    /// The number of links (a closed chain has as many joints; an open one, one more).
    pub links: usize,
    /// The joint-to-joint chord distance (mm).
    pub pitch: f64,
    /// Whether the last link joins back to joint 0 (a loop: needs a closed route).
    pub closed: bool,
}

impl ChainSpec {
    fn validate(&self, route_closed: bool) -> Result<(), RouteError> {
        if !self.pitch.is_finite() || self.pitch <= 0.0 {
            return Err(RouteError::InvalidChain {
                reason: format!("the pitch must be a positive length (got {})", self.pitch),
            });
        }
        let min = if self.closed { 3 } else { 1 };
        if self.links < min {
            return Err(RouteError::InvalidChain {
                reason: format!(
                    "a {} chain needs at least {min} links (got {})",
                    if self.closed { "closed" } else { "open" },
                    self.links
                ),
            });
        }
        if self.links > 1_000_000 {
            return Err(RouteError::InvalidChain {
                reason: format!("at most 1000000 links (got {})", self.links),
            });
        }
        if self.closed && !route_closed {
            return Err(RouteError::InvalidChain {
                reason: "a closed chain needs a closed route".into(),
            });
        }
        Ok(())
    }
}

/// One placed joint centre.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PlacedJoint {
    /// Its spine parameter (unwrapped: a loop's joints increase past `U`).
    pub param: f64,
    /// The arc length at that parameter on the route the placement was asked of (for a
    /// tensioned closure: on the BASE route, the phase coordinate).
    pub arc: f64,
    /// Its position (mm).
    pub point: [f64; 3],
}

/// How far a placed closed chain is from closing.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ClosureGap {
    /// `|q_0 - q_(N-1)| - pitch`: the closing link's length error (mm; > 0 it would have
    /// to stretch, < 0 to compress).
    pub gap: f64,
    /// The signed distance from joint 0 to the would-be joint `N` (mm): > 0 the chain is
    /// longer than the loop (slack), < 0 shorter (it cannot reach round). 0 = closed.
    pub residual: f64,
}

/// A placed chain.
#[derive(Clone, Debug, PartialEq)]
pub struct ChainPlacement {
    /// The joint centres in chain order (closed: `links` joints; open: `links + 1`).
    pub joints: Vec<PlacedJoint>,
    /// The closure miss (closed chains only).
    pub closure: Option<ClosureGap>,
}

/// Proven bounds of a spine used by joint placement: `|P'| ≤ v`, `|P''| ≤ a` everywhere.
#[derive(Clone, Copy, Debug)]
struct SpineBounds {
    v: f64,
    a: f64,
}

impl SpineBounds {
    fn of(curve: &Curve) -> SpineBounds {
        SpineBounds {
            v: curve.speed_bound(),
            a: (0..curve.spans())
                .map(|i| curve.span_accel_bound(i))
                .fold(0.0, f64::max),
        }
    }
}

/// The first parameter after `u_from` whose point is exactly `pitch` (chord) from `q`,
/// to within [`PLACE_TOL`].
///
/// `d(u) = |P(u) - q| - pitch` is `V`-Lipschitz in `u`, so a SPHERE-TRACING step `|d| / V`
/// from a point with `d < 0` is root-free: the first crossing is never skipped. Near it a
/// Newton step `u_N = u + |d| / d'(u)` is taken only when `d` is PROVEN increasing on
/// `[u, u_N]` (`d' ≥ d'(u) - (u_N - u)·D2 > 0` with `|d''| ≤ V² / |r|_min + A`): then that
/// interval holds at most one root — the first one — and is bracketed exactly.
fn next_joint(
    curve: &Curve,
    bounds: SpineBounds,
    q: V3,
    u_from: f64,
    pitch: f64,
    joint: usize,
) -> Result<f64, RouteError> {
    let vmax = bounds.v;
    let lap = if curve.closed {
        curve.period()
    } else {
        f64::INFINITY
    };
    let end = if curve.closed {
        f64::INFINITY
    } else {
        curve.period()
    };
    let mut u = u_from;
    let mut d = -pitch;
    for _ in 0..PLACE_MAX_ITER {
        let (p, dp) = curve.d1(u);
        let r = sub(p, q);
        let dl = norm(r);
        d = dl - pitch;
        if d.abs() <= PLACE_TOL {
            return Ok(u);
        }
        let g = if dl > 0.0 { dot(r, dp) / dl } else { 0.0 };
        if g > 0.0 {
            let un = u + (-d) / g;
            let rmin = dl - vmax * (un - u);
            if un <= end && un - u_from <= lap && rmin > 0.0 {
                let d2 = vmax * vmax / rmin + bounds.a;
                if g > d2 * (un - u) * (1.0 + 1e-9) {
                    let dn = dist(curve.point(un), q) - pitch;
                    if dn.abs() <= PLACE_TOL {
                        return Ok(un);
                    }
                    if dn < 0.0 {
                        // `d` rises on [u, un] and is still negative: root-free.
                        u = un;
                        continue;
                    }
                    return Ok(refine_monotone(curve, q, pitch, (u, d), (un, dn)));
                }
            }
        }
        u += -d / vmax;
        if u > end {
            return Err(RouteError::ChainLeavesPath { joint });
        }
        if u - u_from > lap {
            return Err(RouteError::PitchExceedsLoop { joint });
        }
    }
    Err(RouteError::PlacementStalled { joint, residual: d })
}

/// The root of the chord error inside `[a, b]`, on which it is proven increasing with
/// `d(a) < 0 < d(b)`: Newton with a bisection fallback, the bracket kept (bounded).
fn refine_monotone(curve: &Curve, q: V3, pitch: f64, a: (f64, f64), b: (f64, f64)) -> f64 {
    let (mut a, mut b) = (a, b);
    let mut x = if -a.1 < b.1 { a.0 } else { b.0 };
    for _ in 0..200 {
        let (p, dp) = curve.d1(x);
        let r = sub(p, q);
        let dl = norm(r);
        let d = dl - pitch;
        if d.abs() <= PLACE_TOL {
            return x;
        }
        if d < 0.0 {
            a = (x, d);
        } else {
            b = (x, d);
        }
        if b.0 - a.0 <= 4.0 * f64::EPSILON * b.0.abs().max(1.0) {
            break;
        }
        let g = if dl > 0.0 { dot(r, dp) / dl } else { 0.0 };
        let xn = if g > 0.0 { x - d / g } else { f64::NAN };
        x = if xn > a.0 && xn < b.0 {
            xn
        } else {
            0.5 * (a.0 + b.0)
        };
    }
    if -a.1 < b.1 {
        a.0
    } else {
        b.0
    }
}

/// Place joints `0..N-1` of a closed chain plus the would-be joint `N`; return their
/// parameters (`N + 1` of them) and the signed closure residual.
fn closed_chain_params(
    curve: &Curve,
    bounds: SpineBounds,
    u0: f64,
    chain: &ChainSpec,
) -> Result<(Vec<f64>, f64), RouteError> {
    let mut us = Vec::with_capacity(chain.links + 1);
    us.push(u0);
    let q0 = curve.point(u0);
    let mut q = q0;
    for j in 1..=chain.links {
        let u = next_joint(curve, bounds, q, us[j - 1], chain.pitch, j)?;
        q = curve.point(u);
        us.push(u);
    }
    let over = us[chain.links] - (u0 + curve.period());
    let chord = dist(q, q0);
    let residual = if over > 0.0 {
        chord
    } else if over < 0.0 {
        -chord
    } else {
        0.0
    };
    Ok((us, residual))
}

// ---------------------------------------------------------------------------------------
// Tensioner and closure
// ---------------------------------------------------------------------------------------

/// A tensioner: route points that slide along `direction` by `t · weight` for a travel
/// `t ∈ [travel.0, travel.1]` (mm). A printed sliding idler is `weight = 1` on the points of
/// its wrap; a ramp `0 → 1` along the straight runs feeding it keeps them straight.
#[derive(Clone, Debug, PartialEq)]
pub struct Tensioner {
    /// The slide direction (normalized here; must be finite and non-zero).
    pub direction: [f64; 3],
    /// One weight per route point (finite; 0 = fixed, 1 = moves fully).
    pub weights: Vec<f64>,
    /// The travel range `(t_min, t_max)` (mm, finite, `t_min ≤ t_max`).
    pub travel: (f64, f64),
}

impl Tensioner {
    /// A rigid slide of the points `moved` (weight 1; every other point fixed).
    pub fn rigid(
        point_count: usize,
        moved: &[usize],
        direction: [f64; 3],
        travel: (f64, f64),
    ) -> Tensioner {
        let mut weights = vec![0.0; point_count];
        for &i in moved {
            if let Some(w) = weights.get_mut(i) {
                *w = 1.0;
            }
        }
        Tensioner {
            direction,
            weights,
            travel,
        }
    }

    /// A tensioner that never moves (`t ≡ 0`): the loop must close on the bare route.
    pub fn fixed(point_count: usize) -> Tensioner {
        Tensioner {
            direction: [1.0, 0.0, 0.0],
            weights: vec![0.0; point_count],
            travel: (0.0, 0.0),
        }
    }
}

/// The tensioned family `P_t = P_0 + t · W · d` of a route.
#[derive(Clone, Debug)]
struct Family {
    dir: V3,
    /// The weight spline, per span (same knots as the route).
    w: Vec<[f64; 4]>,
    travel: (f64, f64),
}

impl Family {
    fn new(route: &Route, tens: &Tensioner) -> Result<Family, RouteError> {
        let bad = |reason: String| Err(RouteError::InvalidTensioner { reason });
        if tens.weights.len() != route.points.len() {
            return bad(format!(
                "one weight per route point is needed ({} weights for {} points)",
                tens.weights.len(),
                route.points.len()
            ));
        }
        if let Some(i) = tens.weights.iter().position(|w| !w.is_finite()) {
            return bad(format!("weight {i} is not finite"));
        }
        let Some(dir) = unit(tens.direction) else {
            return bad("the direction must be finite and non-zero".into());
        };
        let (lo, hi) = tens.travel;
        if !lo.is_finite() || !hi.is_finite() || lo > hi {
            return bad(format!(
                "the travel must be a finite range with min ≤ max (got {lo} .. {hi})"
            ));
        }
        let w = fit_scalar(&route.curve.knots, &tens.weights, route.curve.closed);
        Ok(Family {
            dir,
            w,
            travel: tens.travel,
        })
    }

    fn curve_at(&self, base: &Curve, t: f64) -> Curve {
        if t == 0.0 {
            return base.clone();
        }
        base.displaced(&self.w, self.dir, t)
    }

    /// `W(u)` (the weight spline) on `curve`'s knots.
    fn w_at(&self, curve: &Curve, u: f64) -> f64 {
        let (i, t) = curve.locate(u);
        let c = self.w[i];
        c[0] + t * (c[1] + t * (c[2] + t * c[3]))
    }

    /// Whether the tensioner can move at all (a travel range and a non-zero weight).
    fn has_travel(&self) -> bool {
        self.travel.1 > self.travel.0 && self.w.iter().any(|c| c.iter().any(|&x| x != 0.0))
    }
}

/// One evaluated tensioner position.
#[derive(Clone, Debug)]
struct ClosureEval {
    t: f64,
    residual: f64,
    us: Vec<f64>,
    curve: Curve,
}

fn closure_eval(
    base: &Curve,
    fam: &Family,
    chain: &ChainSpec,
    u0: f64,
    t: f64,
) -> Result<ClosureEval, RouteError> {
    let curve = fam.curve_at(base, t);
    let bounds = SpineBounds::of(&curve);
    let (us, residual) = closed_chain_params(&curve, bounds, u0, chain)?;
    Ok(ClosureEval {
        t,
        residual,
        us,
        curve,
    })
}

/// Solve `residual(t) = 0` over the travel at joint-0 parameter `u0`: a bracket from the
/// `hint` (secant-guided probes) or else the lowest sign change of a fixed grid, then
/// Illinois. Deterministic, bounded.
fn solve_tension(
    base: &Curve,
    fam: &Family,
    chain: &ChainSpec,
    u0: f64,
    phase: f64,
    hint: Option<f64>,
) -> Result<(ClosureEval, usize), RouteError> {
    let (lo, hi) = fam.travel;
    let mut evals = 0usize;
    let mut eval = |t: f64| -> Result<ClosureEval, RouteError> {
        evals += 1;
        closure_eval(base, fam, chain, u0, t)
    };
    if hi - lo <= 0.0 {
        let e = eval(lo)?;
        if e.residual.abs() <= CLOSURE_TOL {
            return Ok((e, 1));
        }
        return Err(RouteError::NoClosure {
            phase,
            best_t: lo,
            best_residual: e.residual,
            residual_at_min: e.residual,
            residual_at_max: e.residual,
        });
    }
    let mut bracket: Option<(ClosureEval, ClosureEval)> = None;
    if let Some(h) = hint.filter(|h| h.is_finite()) {
        let mut a = eval(h.clamp(lo, hi))?;
        if a.residual.abs() <= CLOSURE_TOL {
            return Ok((a, evals));
        }
        let delta = ((hi - lo) * 1e-4).max(1e-9);
        let first = if a.t + delta <= hi {
            a.t + delta
        } else {
            a.t - delta
        };
        let mut b = eval(first)?;
        for _ in 0..CLOSURE_PROBES {
            if b.residual.abs() <= CLOSURE_TOL {
                return Ok((b, evals));
            }
            if (a.residual < 0.0) != (b.residual < 0.0) {
                bracket = Some((a, b));
                break;
            }
            let slope = (b.residual - a.residual) / (b.t - a.t);
            let step_min = 2.0 * (b.t - a.t).abs();
            let mut step = if slope != 0.0 && slope.is_finite() {
                -b.residual / slope * 1.5
            } else {
                (b.t - a.t) * 2.0
            };
            if step.abs() < step_min {
                step = step_min * step.signum();
            }
            let next = (b.t + step).clamp(lo, hi);
            if next == b.t {
                break;
            }
            a = b;
            b = eval(next)?;
        }
    }
    let (mut a, mut b) = match bracket {
        Some(p) => p,
        None => {
            // The grid: the LOWEST sign change wins.
            let mut prev = eval(lo)?;
            let at_min = prev.residual;
            let mut best = (prev.t, prev.residual);
            let mut last = prev.residual;
            let found = 'grid: {
                for k in 1..=CLOSURE_GRID {
                    if prev.residual.abs() <= CLOSURE_TOL {
                        return Ok((prev, evals));
                    }
                    let t = if k == CLOSURE_GRID {
                        hi
                    } else {
                        lo + (hi - lo) * k as f64 / CLOSURE_GRID as f64
                    };
                    let cur = eval(t)?;
                    if cur.residual.abs() < best.1.abs() {
                        best = (cur.t, cur.residual);
                    }
                    last = cur.residual;
                    if cur.residual.abs() <= CLOSURE_TOL {
                        return Ok((cur, evals));
                    }
                    if (prev.residual < 0.0) != (cur.residual < 0.0) {
                        break 'grid Some((prev, cur));
                    }
                    prev = cur;
                }
                None
            };
            match found {
                Some(p) => p,
                None => {
                    return Err(RouteError::NoClosure {
                        phase,
                        best_t: best.0,
                        best_residual: best.1,
                        residual_at_min: at_min,
                        residual_at_max: last,
                    });
                }
            }
        }
    };
    if a.t > b.t {
        std::mem::swap(&mut a, &mut b);
    }
    // Illinois (modified regula falsi) on [a, b].
    let (mut fa, mut fb) = (a.residual, b.residual);
    let mut side = 0i8;
    let width_tol = 1e-13 * (hi - lo).max(1.0);
    let mut best = if a.residual.abs() <= b.residual.abs() {
        a.clone()
    } else {
        b.clone()
    };
    for _ in 0..CLOSURE_MAX_ITER {
        let mut c = (a.t * fb - b.t * fa) / (fb - fa);
        if !(c > a.t && c < b.t) {
            c = 0.5 * (a.t + b.t);
        }
        let e = eval(c)?;
        if e.residual.abs() < best.residual.abs() {
            best = e.clone();
        }
        if e.residual.abs() <= CLOSURE_TOL {
            return Ok((best, evals));
        }
        if (b.t - a.t) <= width_tol {
            // The bracket collapsed onto a sign change the residual JUMPS across (a joint
            // switching crossings): no closure there, never a silent "closed".
            break;
        }
        if (e.residual < 0.0) == (fb < 0.0) {
            fb = e.residual;
            b = e;
            if side == -1 {
                fa *= 0.5;
            }
            side = -1;
        } else {
            fa = e.residual;
            a = e;
            if side == 1 {
                fb *= 0.5;
            }
            side = 1;
        }
    }
    Err(RouteError::ClosureNotConverged {
        phase,
        t: best.t,
        residual: best.residual,
    })
}

/// A closed loop, closed by the tensioner at one phase.
#[derive(Clone, Debug, PartialEq)]
pub struct ClosureSolution {
    /// The tensioner travel that closes the loop (mm).
    pub t: f64,
    /// The remaining signed closure residual (mm, within [`CLOSURE_TOL`]).
    pub residual: f64,
    /// The closing link's length error `|q_0 - q_(N-1)| - pitch` (mm).
    pub gap: f64,
    /// Travel left toward the range's lower end, `t - t_min` (mm).
    pub slack_below: f64,
    /// Travel left toward the range's upper end, `t_max - t` (mm).
    pub slack_above: f64,
    /// How many closure residuals were evaluated.
    pub evaluations: usize,
    /// The closed chain (joint arcs measured on the base route).
    pub placement: ChainPlacement,
}

/// Close a chain loop with the tensioner at `phase` (base-route arc length of joint 0):
/// the tensioner travel `t` with `residual(t) = 0` (the lowest one if several), by a
/// deterministic grid bracket + Illinois with bounded iterations.
///
/// Errors: [`RouteError::InvalidChain`] (needs a closed chain on a closed route),
/// [`RouteError::InvalidTensioner`], [`RouteError::NoClosure`] (no root in the travel,
/// with the best residual), placement errors.
pub fn solve_closure(
    route: &Route,
    tensioner: &Tensioner,
    chain: &ChainSpec,
    phase: f64,
) -> Result<ClosureSolution, RouteError> {
    if !chain.closed {
        return Err(RouteError::InvalidChain {
            reason: "closure needs a closed chain".into(),
        });
    }
    chain.validate(route.is_closed())?;
    let fam = Family::new(route, tensioner)?;
    let u0 = route.param_at_arc(phase);
    let (e, evaluations) = solve_tension(&route.curve, &fam, chain, u0, phase, None)?;
    let placement = route.placement_from(&e.curve, &e.us, chain, Some(e.residual));
    let gap = placement.closure.map(|c| c.gap).unwrap_or(0.0);
    Ok(ClosureSolution {
        t: e.t,
        residual: e.residual,
        gap,
        slack_below: e.t - fam.travel.0,
        slack_above: fam.travel.1 - e.t,
        evaluations,
        placement,
    })
}

// ---------------------------------------------------------------------------------------
// Link patterns, limits, motion
// ---------------------------------------------------------------------------------------

/// A repeating pattern of link kinds (e.g. `A+paddle, B, A, B`): link `k` has kind
/// `sequence[k % sequence.len()]`, an index into `kinds`.
#[derive(Clone, Debug, PartialEq)]
pub struct LinkPattern {
    kinds: Vec<String>,
    sequence: Vec<usize>,
}

impl LinkPattern {
    /// A pattern over named `kinds`; `sequence` (non-empty) lists one kind index per link.
    pub fn new(kinds: Vec<String>, sequence: Vec<usize>) -> Result<LinkPattern, RouteError> {
        if kinds.is_empty() || sequence.is_empty() {
            return Err(RouteError::InvalidMotion {
                reason: "a link pattern needs at least one kind and one link".into(),
            });
        }
        if let Some(&k) = sequence.iter().find(|&&k| k >= kinds.len()) {
            return Err(RouteError::InvalidMotion {
                reason: format!("link kind {k} is not one of the {} kinds", kinds.len()),
            });
        }
        Ok(LinkPattern { kinds, sequence })
    }

    /// Every link the same kind.
    pub fn uniform(kind: &str) -> LinkPattern {
        LinkPattern {
            kinds: vec![kind.to_string()],
            sequence: vec![0],
        }
    }

    /// The kind names.
    pub fn kinds(&self) -> &[String] {
        &self.kinds
    }

    /// The repeating kind sequence.
    pub fn sequence(&self) -> &[usize] {
        &self.sequence
    }

    /// The kind of link `link`.
    pub fn kind_of(&self, link: usize) -> usize {
        self.sequence[link % self.sequence.len()]
    }

    /// The MINIMAL period of the sequence (`[A, B, A, B]` → 2).
    pub fn period(&self) -> usize {
        let n = self.sequence.len();
        (1..=n)
            .find(|&m| {
                n.is_multiple_of(m) && (0..n).all(|i| self.sequence[i] == self.sequence[i % m])
            })
            .unwrap_or(n)
    }
}

/// One joint degree of freedom: the relative rotation of link `k` in link `k-1`'s frame
/// as intrinsic Z-Y-X angles (`R = Rz(yaw) · Ry(-pitch) · Rx(twist)`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Dof {
    /// Bend about the link's `up` (+ = toward its lateral / left axis).
    Yaw = 0,
    /// Bend about the link's lateral axis (+ = toward its `up`).
    Pitch = 1,
    /// Twist about the link axis (+ = right-handed about the direction of travel).
    Twist = 2,
}

impl Dof {
    /// All three, in index order.
    pub const ALL: [Dof; 3] = [Dof::Yaw, Dof::Pitch, Dof::Twist];

    /// The lower-case name.
    pub fn name(self) -> &'static str {
        match self {
            Dof::Yaw => "yaw",
            Dof::Pitch => "pitch",
            Dof::Twist => "twist",
        }
    }
}

/// Allowed joint angle ranges (rad) for joints between a link of kind `prev` and the next
/// link, of kind `next`. Pairs without limits are unlimited.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PairLimits {
    /// The kind of the link before the joint.
    pub prev: usize,
    /// The kind of the link after the joint.
    pub next: usize,
    /// `(min, max)` per [`Dof`] index (yaw, pitch, twist), rad.
    pub ranges: [(f64, f64); 3],
}

/// Which phases a motion check covers.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum MotionSpan {
    /// Joint 0 once round the loop: every link through every track position (complete).
    FullCirculation,
    /// Joint 0 advances to where joint `m` was, `m` the pattern's minimal period (the
    /// chain must have a multiple of `m` links). After it the joint POSITIONS are those of
    /// the start shifted by `m` links — the same kinds at the same places, the tensioner
    /// at the same travel — so this is an exact period of everything the check measures
    /// (complete). Note it is NOT `m · pitch` of arc length: chords are shorter than arcs.
    PatternPeriod,
    /// An explicit phase window `[start, end]` (mm): NOT complete unless it covers a
    /// period (kept for diagnostics and the OV6 demonstration).
    Window {
        /// The end phase (mm, > the start).
        end: f64,
    },
    /// The THREADING of an open chain ([`Ride::threading`]): joint 0 from the start phase
    /// to `end` — the whole motion the caller models, so complete by definition (the only
    /// span an open chain takes).
    Thread {
        /// The end phase (mm, > the start).
        end: f64,
    },
}

/// A motion-check request for [`Ride::simulate`].
#[derive(Clone, Debug, PartialEq)]
pub struct MotionSpec {
    /// Which phases to cover.
    pub span: MotionSpan,
    /// The start phase (base-route arc length of joint 0, mm).
    pub start_phase: f64,
    /// Joint angle limits per kind pair (others unlimited).
    pub limits: Vec<PairLimits>,
    /// Refine until each certified angle bound is within this of the worst sample (rad).
    pub angle_resolution: f64,
    /// Refine until the certified deviation bound is within this of the worst sample (mm).
    pub deviation_resolution: f64,
    /// Refine until the certified tensioner envelope is within this of the sampled one (mm).
    pub tension_resolution: f64,
    /// The sample budget (each sample is one closure solve). Hitting it leaves sound but
    /// looser bounds ([`MotionReport::refinement_capped`]).
    pub max_samples: usize,
    /// Joint operating ranges checked in each JOINT's own frame (W6b: the retained ball /
    /// hinge joints between consecutive links), per kind pair. Empty = none.
    pub joint_ranges: Vec<JointRangeLimit>,
}

impl MotionSpec {
    /// A complete-circulation check from `start_phase` with default resolutions, no limits.
    pub fn full_circulation(start_phase: f64) -> MotionSpec {
        MotionSpec {
            span: MotionSpan::FullCirculation,
            start_phase,
            limits: Vec::new(),
            angle_resolution: DEFAULT_ANGLE_RESOLUTION,
            deviation_resolution: DEFAULT_DEVIATION_RESOLUTION,
            tension_resolution: DEFAULT_TENSION_RESOLUTION,
            max_samples: DEFAULT_MAX_SAMPLES,
            joint_ranges: Vec::new(),
        }
    }
}

/// A retained joint's OPERATING RANGE checked in the joint's own frame along the motion
/// (W6b): every joint between a link of kind `prev` and the next link, of kind `next`.
///
/// The joint frame is fixed in both links (`prev_frame` / `next_frame`: its axes as
/// COLUMNS in the link frame `(x, y, z)` of [`LinkPose`]); at a phase the mover's joint
/// frame relative to the receiver's is `R = J_r^T L_r^T L_m J_m` (identity = the neutral
/// pose). A ball is checked by its swing–twist decomposition (the tilt of the mover's
/// `+Z` and its twist about it, [`crate::joint::swing_twist`]); a hinge by its turn about
/// `+X` (the swing–twist twist about `+X`) and its OFF-AXIS bend (the angle its `+X`
/// leaves the receiver's — a hinge only allows its pin's play, `off_axis`).
///
/// Certified between samples like the link angles: the relative rotation's path length
/// is at most `Ω = ω_(j-1) + ω_j` (the two link frames' turn bounds), the tilt / off-axis
/// angle is 1-Lipschitz in it and a swing–twist twist `1 / cos(swing_max / 2)`-Lipschitz
/// (`dτ = 2 (w dz − z dw) / (w² + z²)`, `|dq| = |ω| / 2`, `w² + z² = cos²(swing / 2)`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct JointRangeLimit {
    /// The kind of the link before the joint.
    pub prev: usize,
    /// The kind of the link after the joint.
    pub next: usize,
    /// The joint frame's axes (columns) in the previous link's frame.
    pub prev_frame: [[f64; 3]; 3],
    /// The joint frame's axes (columns) in the next link's frame.
    pub next_frame: [[f64; 3]; 3],
    /// Whether the joint's MOVER (ball / pin) is on the next link (else the previous).
    pub mover_next: bool,
    /// The operating range.
    pub range: crate::joint::JointRange,
    /// A hinge's allowed off-axis bend (rad, ≥ 0: the pin's play); ignored for a ball.
    pub off_axis: f64,
}

/// One checked quantity of a joint range ([`JointRangeLimit`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum JointMeasure {
    /// A ball's tilt: the angle between the mover's `+Z` and the receiver's (rad, ≥ 0).
    Tilt,
    /// A ball's |twist| about its neck (rad, in `[0, π]`).
    Twist,
    /// A hinge's turn about `+X` (rad, unwrapped to within a half turn of the range's middle).
    Turn,
    /// A hinge's off-axis bend: the angle between the mover's `+X` and the receiver's (rad).
    OffAxis,
}

impl JointMeasure {
    /// The lower-case name (`tilt`, `twist`, `turn`, `off-axis`).
    pub fn name(self) -> &'static str {
        match self {
            JointMeasure::Tilt => "tilt",
            JointMeasure::Twist => "twist",
            JointMeasure::Turn => "turn",
            JointMeasure::OffAxis => "off-axis",
        }
    }

    /// The (up to two) measures of a range, in report order, with their limits — `None`
    /// for an unlimited one (a ball's twist of ±180° or more, a hinge's full turn).
    pub fn of(limit: &JointRangeLimit) -> [(JointMeasure, Option<(f64, f64)>); 2] {
        match limit.range {
            crate::joint::JointRange::Ball { tilt, twist } => [
                (JointMeasure::Tilt, Some((f64::NEG_INFINITY, tilt))),
                (
                    JointMeasure::Twist,
                    (twist < std::f64::consts::PI).then_some((f64::NEG_INFINITY, twist)),
                ),
            ],
            crate::joint::JointRange::Hinge { lo, hi } => [
                (
                    JointMeasure::Turn,
                    (hi - lo < std::f64::consts::TAU - 1e-9).then_some((lo, hi)),
                ),
                (
                    JointMeasure::OffAxis,
                    Some((f64::NEG_INFINITY, limit.off_axis.max(0.0))),
                ),
            ],
        }
    }
}

/// The checked measures of the joints between one kind pair.
#[derive(Clone, Debug, PartialEq)]
pub struct RangeReport {
    /// The kind before the joint.
    pub prev: usize,
    /// The kind after the joint.
    pub next: usize,
    /// The range checked.
    pub range: crate::joint::JointRange,
    /// Per LIMITED measure (unlimited ones are not checked), its extremes and verdict.
    pub measures: Vec<(JointMeasure, DofReport)>,
}

/// The relative angles at one joint.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct JointAngles {
    /// Yaw, pitch, twist (rad), indexed by [`Dof`].
    pub angles: [f64; 3],
}

/// How far a link's chord strays from the path.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LinkDeviation {
    /// The largest sampled `|chord point - path point|` (mm) over `λ = i / 16`, the path
    /// point at the linearly interpolated parameter (an upper bound on the distance from
    /// that chord point to the path; exactly the sagitta on a circular arc).
    pub sampled: f64,
    /// A proven bound on that distance over the WHOLE chord (`sampled` plus the
    /// second-derivative interpolation term).
    pub bound: f64,
    /// The worst offset's component along the path frame's lateral axis there (mm).
    pub lateral: f64,
    /// The worst offset's component along the path frame's `up` there (mm).
    pub up: f64,
}

/// One link's pose at a phase.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LinkPose {
    /// The link's kind (index into the pattern's kinds).
    pub kind: usize,
    /// Its start joint (mm): the link frame's origin.
    pub origin: [f64; 3],
    /// Unit axis along the chord (toward the next joint).
    pub x: [f64; 3],
    /// Unit lateral axis `z × x` (left of travel for an upward `up`).
    pub y: [f64; 3],
    /// Unit `up`: the route's `up` field at the link's mid parameter, made perpendicular to
    /// the chord.
    pub z: [f64; 3],
    /// The chord-vs-path deviation.
    pub deviation: LinkDeviation,
}

/// The whole chain at one phase: closed by the tensioner, every link posed.
#[derive(Clone, Debug, PartialEq)]
pub struct ChainPose {
    /// The phase (base-route arc length of joint 0, mm).
    pub phase: f64,
    /// The tensioner travel that closes the loop here (mm).
    pub tension: f64,
    /// The remaining closure residual (mm).
    pub residual: f64,
    /// The joint centres (joint `k` starts link `k`; an OPEN chain being threaded,
    /// [`Ride::threading`], has one more: the head's front end).
    pub joints: Vec<PlacedJoint>,
    /// The links (link `k` runs from joint `k` to joint `k + 1`, the last back to joint 0 —
    /// on an open chain to the extra joint).
    pub links: Vec<LinkPose>,
    /// Joint `j`'s angles: link `j` relative to link `j - 1` (joint 0: link 0 relative to
    /// the last link — on an open chain that is between its free ends: no joint, never
    /// checked).
    pub joint_angles: Vec<JointAngles>,
}

/// A verdict of one checked quantity.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Verdict {
    /// Proven within the limits over the whole span.
    Pass,
    /// No sample violates the limits but the certified bound does not rule it out.
    Indeterminate,
    /// A sample violates the limits.
    Fail,
}

/// An extreme sample.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Extreme {
    /// The value.
    pub value: f64,
    /// The phase where it occurs (mm).
    pub phase: f64,
    /// The joint (for angles; the links are `joint - 1` and `joint`) or link index.
    pub index: usize,
}

/// One DOF of one kind pair over the span.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DofReport {
    /// The limits applied (`(-∞, ∞)` when none).
    pub limits: (f64, f64),
    /// The largest sampled value.
    pub max: Extreme,
    /// The smallest sampled value.
    pub min: Extreme,
    /// A certified upper bound over the whole span.
    pub bound_max: f64,
    /// A certified lower bound over the whole span.
    pub bound_min: f64,
    /// Pass / Indeterminate / Fail against the limits.
    pub verdict: Verdict,
}

/// The joints between one kind pair.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PairReport {
    /// The kind before the joint.
    pub prev: usize,
    /// The kind after the joint.
    pub next: usize,
    /// Per [`Dof`] index.
    pub dofs: [DofReport; 3],
}

/// The tensioner travel over the span.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TensionEnvelope {
    /// The smallest sampled closing travel (mm).
    pub min: f64,
    /// The largest sampled closing travel (mm).
    pub max: f64,
    /// Where the smallest occurs (phase, mm).
    pub phase_at_min: f64,
    /// Where the largest occurs (phase, mm).
    pub phase_at_max: f64,
    /// A certified lower bound of the closing travel over the whole span (mm): a turning
    /// point of the tensioner between samples is covered.
    pub bound_min: f64,
    /// A certified upper bound of the closing travel over the whole span (mm).
    pub bound_max: f64,
    /// `bound_min - t_min`: travel certainly left below the envelope (mm).
    pub slack_below: f64,
    /// `t_max - bound_max`: travel certainly left above the envelope (mm).
    pub slack_above: f64,
}

/// The worst chord-vs-path deviation of one link kind.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct KindDeviation {
    /// The kind.
    pub kind: usize,
    /// The worst sampled deviation (mm), at `link` / `phase`.
    pub sampled: f64,
    /// A certified bound over the whole span (mm).
    pub bound: f64,
    /// The link where the worst sample occurs.
    pub link: usize,
    /// The phase where it occurs (mm).
    pub phase: f64,
    /// Its lateral component (mm).
    pub lateral: f64,
    /// Its `up` component (mm).
    pub up: f64,
}

/// The result of [`Ride::simulate`].
#[derive(Clone, Debug, PartialEq)]
pub struct MotionReport {
    /// The first phase covered (mm).
    pub phase_start: f64,
    /// The last phase covered (mm).
    pub phase_end: f64,
    /// Whether the span is a proven period (full circulation or pattern period).
    pub complete: bool,
    /// How many phases were sampled (closure solves).
    pub samples: usize,
    /// Whether refinement stopped at the sample budget or depth cap somewhere.
    pub refinement_capped: bool,
    /// One report per kind pair that occurs, ordered by `(prev, next)`.
    pub pairs: Vec<PairReport>,
    /// The tensioner travel envelope.
    pub tension: TensionEnvelope,
    /// One entry per link kind that occurs, ordered by kind.
    pub deviation: Vec<KindDeviation>,
    /// The joint operating ranges ([`MotionSpec::joint_ranges`]), one per kind pair that
    /// has one and occurs, ordered by `(prev, next)`.
    pub ranges: Vec<RangeReport>,
}

impl MotionReport {
    /// The worst verdict over every pair and DOF and every joint-range measure (an
    /// incomplete span never passes: its best is [`Verdict::Indeterminate`]).
    pub fn verdict(&self) -> Verdict {
        let v = self
            .pairs
            .iter()
            .flat_map(|p| p.dofs.iter().map(|d| d.verdict))
            .chain(
                self.ranges
                    .iter()
                    .flat_map(|r| r.measures.iter().map(|(_, d)| d.verdict)),
            )
            .max()
            .unwrap_or(Verdict::Pass);
        // The tensioner must close the loop EVERYWHERE: a certified envelope that reaches
        // past either end of the travel leaves the closure between samples undecided (a
        // sample outside the travel would have been a closure error).
        let v = if self.tension.slack_below < 0.0 || self.tension.slack_above < 0.0 {
            v.max(Verdict::Indeterminate)
        } else {
            v
        };
        if !self.complete && v == Verdict::Pass {
            Verdict::Indeterminate
        } else {
            v
        }
    }

    /// The certified `(min, max)` of one DOF over every pair.
    pub fn bound(&self, dof: Dof) -> (f64, f64) {
        self.pairs
            .iter()
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), p| {
                let d = &p.dofs[dof as usize];
                (lo.min(d.bound_min), hi.max(d.bound_max))
            })
    }

    /// The pair report of `(prev, next)`, if that pair occurs.
    pub fn pair(&self, prev: usize, next: usize) -> Option<&PairReport> {
        self.pairs.iter().find(|p| p.prev == prev && p.next == next)
    }
}

/// One sampled phase (internal to the sweep).
#[derive(Clone, Debug)]
struct Sample {
    pose: ChainPose,
    /// Joint parameters (unwrapped, `N` of them).
    us: Vec<f64>,
    /// Per link: the angle between its `up` and its chord, folded into `[0, π/2]`.
    psi: Vec<f64>,
    /// Per joint: `∂P_t/∂u` at its parameter (the tensioned spine's derivative).
    dp: Vec<V3>,
    /// Per joint: the weight spline `W` at its parameter.
    wv: Vec<f64>,
}

/// One sampled phase of a [`Ride`] ([`Ride::sample_at`]): the chain closed and posed,
/// plus what [`Ride::motion_between`] needs to certify the motion to another sample.
#[derive(Clone, Debug)]
pub struct RideSample(Sample);

impl RideSample {
    /// The closed, posed chain at this phase.
    pub fn pose(&self) -> &ChainPose {
        &self.0.pose
    }
}

/// Certified motion bounds between two samples ([`Ride::motion_between`]).
#[derive(Clone, Debug, PartialEq)]
pub struct LinkMotion {
    /// Per link `k`: a bound on the path length of its frame's origin (joint `k`), mm.
    pub travel: Vec<f64>,
    /// Per joint: a bound on the total variation of its base-spine parameter.
    pub param_travel: Vec<f64>,
    /// Per link: a bound on the rotation path length of its frame (rad).
    pub turn: Vec<f64>,
    /// A bound on the tensioner travel's total variation (mm).
    pub tension: f64,
}

/// A chain riding a closed route, closed by a tensioner: poses at a phase and the motion
/// check over a circulation.
#[derive(Clone, Debug)]
pub struct Ride<'a> {
    route: &'a Route,
    family: Family,
    chain: ChainSpec,
    pattern: LinkPattern,
    /// Per span: `|∂P_0/∂u|` bound (the base spine's speed).
    v0: Vec<f64>,
    /// Per span: `|W'|` bound (so `|∂P_t/∂u| ≤ v0 + |t|·vw`, `|∂P_t/∂t| ≤ w0`).
    vw: Vec<f64>,
    /// Per span: `|W|` bound.
    w0: Vec<f64>,
    /// Per span: `|∂²P_0/∂u²|` bound.
    a0: Vec<f64>,
    /// Per span: `|W''|` bound.
    aw: Vec<f64>,
    /// Per span: `|d û / du|` bound of the `up` field.
    up_rate: Vec<f64>,
    /// An OPEN chain at a FIXED tensioner travel ([`Ride::threading`]): `links + 1` joints
    /// walked forward from joint 0, no closing link, no closure solve.
    open: bool,
    require_shared_seam: bool,
}

impl<'a> Ride<'a> {
    /// A closed `chain` of `pattern` links on the closed `route`, closed by `tensioner`
    /// (use [`Tensioner::fixed`] for a bare loop that must close by itself).
    pub fn new(
        route: &'a Route,
        tensioner: &Tensioner,
        chain: ChainSpec,
        pattern: LinkPattern,
    ) -> Result<Ride<'a>, RouteError> {
        if !chain.closed {
            return Err(RouteError::InvalidChain {
                reason: "a ride needs a closed chain".into(),
            });
        }
        chain.validate(route.is_closed())?;
        let family = Family::new(route, tensioner)?;
        Ok(Ride::assemble(route, family, chain, pattern, false))
    }

    /// The OPEN chain of `chain.links` links being THREADED along the closed `route` with
    /// the tensioner held at travel `t` (W6b: an enclosed channel's chain is fed in from an
    /// entry and pulled round before its closing snap). Joint 0 sits at the phase; joints
    /// `1 … links` follow at chord distance `pitch` along the route tensioned at `t` — the
    /// same chord walk as the closed chain's, but nothing closes it: no closing link, no
    /// tensioner solve (the pose's `tension` is `t`). Every certified bound of the closed
    /// ride holds with the tensioner's rate zero ([`Ride::motion_between`],
    /// [`Ride::simulate`] over a [`MotionSpan::Thread`]); joint 0 (between the two FREE
    /// ends) is no joint: its angles are never checked.
    ///
    /// Errors: [`RouteError::InvalidChain`] (a closed `chain`, a bad pitch / count, an open
    /// route), [`RouteError::InvalidTensioner`] (as [`Ride::new`]; `t` not finite or outside
    /// the travel).
    pub fn threading(
        route: &'a Route,
        tensioner: &Tensioner,
        t: f64,
        chain: ChainSpec,
        pattern: LinkPattern,
    ) -> Result<Ride<'a>, RouteError> {
        if chain.closed || !route.is_closed() {
            return Err(RouteError::InvalidChain {
                reason: "threading takes an open chain on a closed route".into(),
            });
        }
        chain.validate(true)?;
        let (lo, hi) = tensioner.travel;
        if !t.is_finite() || t < lo - 1e-9 || t > hi + 1e-9 {
            return Err(RouteError::InvalidTensioner {
                reason: format!("the threading travel {t} is outside the travel {lo} .. {hi}"),
            });
        }
        let held = Tensioner {
            travel: (t, t),
            ..tensioner.clone()
        };
        let family = Family::new(route, &held)?;
        Ok(Ride::assemble(route, family, chain, pattern, true))
    }

    fn assemble(
        route: &'a Route,
        family: Family,
        chain: ChainSpec,
        pattern: LinkPattern,
        open: bool,
    ) -> Ride<'a> {
        let curve = &route.curve;
        let spans = curve.spans();
        let (mut v0, mut vw, mut w0, mut a0, mut aw) = (
            Vec::with_capacity(spans),
            Vec::with_capacity(spans),
            Vec::with_capacity(spans),
            Vec::with_capacity(spans),
            Vec::with_capacity(spans),
        );
        for (i, wc) in family.w.iter().enumerate() {
            let h = curve.knots[i + 1] - curve.knots[i];
            let wb = scalar_bezier(wc, h);
            v0.push(curve.span_speed_bound(i));
            vw.push(
                (0..3)
                    .map(|k| (wb[k + 1] - wb[k]).abs() * 3.0 / h)
                    .fold(0.0, f64::max),
            );
            w0.push(wb.iter().map(|x| x.abs()).fold(0.0, f64::max));
            a0.push(curve.span_accel_bound(i));
            aw.push(
                (2.0 * wc[2])
                    .abs()
                    .max((2.0 * wc[2] + 6.0 * wc[3] * h).abs()),
            );
        }
        let up_rate = route.up.rate_bounds(spans);
        Ride {
            route,
            family,
            chain,
            pattern,
            v0,
            vw,
            w0,
            a0,
            aw,
            up_rate,
            open,
            require_shared_seam: false,
        }
    }

    /// Require the closing chord to end near the seam in path parameter as well as space.
    /// The threading shortcut depends on the circulating link using the same up field.
    pub(crate) fn for_threading_clearance(mut self) -> Self {
        self.require_shared_seam = true;
        self
    }

    /// Whether this is an open chain being threaded ([`Ride::threading`]).
    pub fn is_open(&self) -> bool {
        self.open
    }

    /// The base-route ARC intervals `[s0, s1]` (ascending, within one lap) where the
    /// tensioner can move the path by more than `eps` (mm) over a travel change of `reach`:
    /// the spans whose `|W|` bound times `reach` exceeds `eps`, adjacent ones merged.
    /// Elsewhere every tensioned path lies within `eps` of every other (the weight spline is
    /// a global fit: it decays away from the moved points but is not exactly zero).
    /// Empty when nothing moves that far.
    pub fn tensioner_arcs(&self, reach: f64, eps: f64) -> Vec<(f64, f64)> {
        let curve = &self.route.curve;
        let mut out: Vec<(f64, f64)> = Vec::new();
        for i in 0..curve.spans() {
            // (A NaN bound counts as moving.)
            if self.w0.get(i).is_some_and(|w| w * reach <= eps) {
                continue;
            }
            let (a, b) = (
                self.route.arc_at_param(curve.knots[i]),
                self.route.arc_at_param(curve.knots[i + 1]),
            );
            match out.last_mut() {
                Some(l) if (l.1 - a).abs() <= 1e-9 => l.1 = b,
                _ => out.push((a, b)),
            }
        }
        out
    }

    /// Displacement bound from a threaded link pose to the circulating pose with the
    /// same rear parameter, throughout one enclosed threading interval. Both eyes and
    /// the chord walk between them (including a pitch of padding) must be on the fixed
    /// path. Failure to establish the bound leaves the interval for direct checking.
    pub(crate) fn shared_pose_bound(
        &self,
        start: &RideSample,
        link: usize,
        du: [f64; 2],
        travel_reach: f64,
        radius: f64,
        eps: f64,
    ) -> Option<f64> {
        let a = &start.0;
        let curve = &self.route.curve;
        let pitch = self.chain.pitch;
        let (rear, front) = (a.us[link], a.us[link + 1]);
        let (lo, hi) = (
            self.route
                .param_at_arc(self.route.arc_at_param(rear) - pitch),
            self.route
                .param_at_arc(self.route.arc_at_param(front) + pitch),
        );
        let w = curve.range_max(&self.w0, lo, hi);
        let shift = w * travel_reach;
        if !shift.is_finite() || shift > eps {
            return None;
        }
        let reach = a.pose.tension.abs() + travel_reach;
        let speed = curve.range_max_by(lo, hi, |i| self.v0[i] + reach * self.vw[i]);
        let accel = curve.range_max_by(lo, hi, |i| self.a0[i] + reach * self.aw[i]);
        let wd = curve.range_max(&self.vw, lo, hi);
        let up_rate = curve.range_max(&self.up_rate, lo, hi);

        // A cone of tangents with half-angle θ < π/4 proves both that this is the
        // first chord crossing (distance from the rear increases everywhere) and
        // that its distance grows at ≥ (|P'|_min)·cos(2θ). Use the open front
        // tangent for the cone axis, enclosing the entire prefix and a small pad
        // past the front. The pad is verified against that derivative below.
        let tangent = a.dp[link + 1];
        let speed_ref = norm(tangent);
        let error = 2.0 * shift + 2.0 * PLACE_TOL;
        let pad = 16.0 * error / speed_ref + SHARED_SEAM_PARAM_TOL;
        let min_u = rear - du[0];
        let max_u = front + du[1] + pad;
        if !(lo <= min_u && max_u <= hi && rear + du[0] < front - du[1] - pad) {
            return None;
        }
        let tangent_delta = accel * (front - min_u).max(max_u - front) + wd * travel_reach;
        if !tangent_delta.is_finite() || tangent_delta >= 0.5 * speed_ref {
            return None;
        }
        let theta = (tangent_delta / speed_ref).asin();
        let slope = (speed_ref - tangent_delta) * (2.0 * theta).cos();
        let front_shift = error / slope + SHARED_SEAM_PARAM_TOL;
        if !front_shift.is_finite() || front_shift >= pad {
            return None;
        }

        // At fixed rear parameter its displacement is at most `shift`. The
        // front moves additionally along the spine by at most `speed · front_shift`.
        // Interpolate both the tensioner and front parameter. The frame amplifies chord
        // and up-field turn by at most 1/sin(ψ) along this interpolation.
        let front_motion = shift + speed * front_shift;
        let chord_motion = shift + front_motion;
        let min_chord = pitch - PLACE_TOL - chord_motion;
        if min_chord <= 0.0 {
            return None;
        }
        let alpha = chord_motion / min_chord;
        let beta = 0.5 * up_rate * front_shift;
        let open_chord = speed * (du[0] + du[1]) / (pitch - PLACE_TOL);
        let open_up = 0.5 * up_rate * (du[0] + du[1]);
        let psi = a.psi[link] - open_chord - open_up - alpha - beta;
        if !psi.is_finite() || psi < PSI_MIN {
            return None;
        }
        let turn = (alpha + beta) / psi.sin();
        // The modeled link midpoint is offset half a pitch from its rear.
        let bound = shift + 0.5 * pitch * alpha + turn * radius;
        bound.is_finite().then_some(bound)
    }

    /// The number of joints: `links` on a closed chain, `links + 1` on an open one.
    pub fn joint_count(&self) -> usize {
        self.chain.links + usize::from(self.open)
    }

    /// The chain closed and posed at `phase` (base-route arc length of joint 0).
    pub fn pose(&self, phase: f64) -> Result<ChainPose, RouteError> {
        Ok(self.sample(phase, None)?.pose)
    }

    fn sample(&self, phase: f64, hint: Option<f64>) -> Result<Sample, RouteError> {
        if !phase.is_finite() {
            return Err(RouteError::InvalidMotion {
                reason: "the phase must be finite".into(),
            });
        }
        let route = self.route;
        let n = self.chain.links;
        let nj = self.joint_count();
        let u0 = route.param_at_arc(phase);
        let e = if self.open {
            // The open walk at the held travel: `n + 1` joints, nothing to close.
            closure_eval(
                &route.curve,
                &self.family,
                &self.chain,
                u0,
                self.family.travel.0,
            )?
        } else {
            solve_tension(&route.curve, &self.family, &self.chain, u0, phase, hint)?.0
        };
        let curve = &e.curve;
        let big_u = curve.period();
        if self.require_shared_seam && (e.us[n] - u0 - big_u).abs() > SHARED_SEAM_PARAM_TOL {
            return Err(RouteError::MotionIrregular {
                phase,
                joint: n - 1,
                reason: "the closing link does not reach the same path station",
            });
        }
        let open = self.open;
        let param = |j: usize| {
            if j == n && !open {
                e.us[0] + big_u
            } else {
                e.us[j]
            }
        };
        let q: Vec<V3> = (0..nj).map(|j| curve.point(e.us[j])).collect();
        let point = |j: usize| q[j % nj];
        let mut links = Vec::with_capacity(n);
        let mut psi = Vec::with_capacity(n);
        for k in 0..n {
            let (a, b) = (point(k), point(k + 1));
            let x = unit(sub(b, a)).ok_or(RouteError::MotionIrregular {
                phase,
                joint: k,
                reason: "two joints coincide",
            })?;
            let (ua, ub) = (param(k), param(k + 1));
            let um = 0.5 * (ua + ub);
            let up = unit(route.up.at(curve.wrap(um))).ok_or(RouteError::UpTurnsTooFast {
                near: curve.point(um),
            })?;
            let c = dot(up, x);
            psi.push(c.abs().min(1.0).acos());
            let z = unit(sub(up, scale(x, c))).ok_or(RouteError::MotionIrregular {
                phase,
                joint: k,
                reason: "the `up` field runs along a link",
            })?;
            let y = cross(z, x);
            let deviation = link_deviation(curve, &route.up, a, b, ua, ub)?;
            links.push(LinkPose {
                kind: self.pattern.kind_of(k),
                origin: a,
                x,
                y,
                z,
                deviation,
            });
        }
        let joint_angles = (0..n)
            .map(|j| {
                let prev = &links[(j + n - 1) % n];
                let next = &links[j];
                JointAngles {
                    angles: relative_angles(prev, next),
                }
            })
            .collect();
        let joints = (0..nj)
            .map(|j| PlacedJoint {
                param: e.us[j],
                arc: route.arc_at_param(e.us[j]),
                point: q[j],
            })
            .collect();
        Ok(Sample {
            pose: ChainPose {
                phase,
                tension: e.t,
                residual: e.residual,
                joints,
                links,
                joint_angles,
            },
            us: e.us[..nj].to_vec(),
            psi,
            dp: e.us[..nj].iter().map(|&u| curve.d1(u).1).collect(),
            wv: e.us[..nj]
                .iter()
                .map(|&u| self.family.w_at(curve, u))
                .collect(),
        })
    }

    /// Proven bounds on how far every joint parameter `u_j` and the tensioner `t` travel
    /// over the phase interval `[a, b]` — their TOTAL VARIATION, not their endpoint
    /// differences, so no monotone motion is assumed.
    ///
    /// Along the motion the loop's constraints are `|P_t(u_k) - P_t(u_(k-1))| = p`
    /// (`k = 1..N`, `u_N = u_0 + U`). Differentiating (`P_t' = s T`, chord `ĉ`):
    /// `du_k = α_k du_(k-1) + β_k dt` with `α_k = s_(k-1) (ĉ·T_(k-1)) / (s_k (ĉ·T_k))`,
    /// `β_k = -(W_k - W_(k-1)) (ĉ·d) / (s_k (ĉ·T_k))`; so `du_k = A_k du_0 + B_k dt` and the
    /// closure `du_N = du_0` gives `dt = (1 - A_N) / B_N du_0`. Over a BOX (each `u_j`
    /// within `R_j` of sample `a`, `t` within `R_t`) every factor is enclosed in an
    /// interval from proven per-span bounds: positions move ≤ `V R + W R_t`, so the chord
    /// turns ≤ `asin(r / |chord|)`; `P_t'` moves ≤ `A R + |W'| R_t`, so the speed and the
    /// tangent are enclosed; the chord–tangent angle `θ` lies within those turns, and
    /// `cos θ` is enclosed from `θ ± γ` — second order on straights (`θ ≈ 0`), so the
    /// products over a long chain do not blow up. That yields `D_j ≥ |du_j/dφ|` and
    /// `D_t ≥ |dt/dφ|` on the whole box (`du_0/dφ` is the arc model's exact slope).
    ///
    /// The bootstrap: if `D h ≤ R` for every joint and the tensioner, the motion that
    /// starts at `a` cannot leave the box within `[a, b]` (it would have to travel farther
    /// than its rate allows), so the rates hold along it; the boxes contain sample `b`
    /// (`R ≥ 1.25 |Δ|`), and inside a box the enclosed Jacobian is nonsingular (`den > 0`,
    /// `0 ∉ B_N`), so the root there is unique — the motion from `a` reaches sample `b`.
    /// Otherwise `R` is enlarged and retried; after [`ENCLOSE_ROUNDS`] the interval is
    /// reported irregular (the sweep splits it).
    fn enclose(&self, a: &Sample, b: &Sample) -> Result<Enclosure, Irregular> {
        let n = self.joint_count();
        let h = b.pose.phase - a.pose.phase;
        let u0p = self.route.param_rate_max(a.us[0], b.us[0]);
        let travel = self.family.has_travel();
        let mut radius: Vec<f64> = (0..n)
            .map(|j| {
                if j == 0 {
                    u0p * h
                } else {
                    1.25 * (b.us[j] - a.us[j]).abs() + 1e-12 * (1.0 + a.us[j].abs())
                }
            })
            .collect();
        let mut radius_t = if travel {
            1.25 * (b.pose.tension - a.pose.tension).abs() + 1e-12 * (1.0 + a.pose.tension.abs())
        } else {
            0.0
        };
        for _ in 0..ENCLOSE_ROUNDS {
            let br = self.rate_bounds(a, &radius, radius_t, u0p)?;
            let (rates, rate_t) = (&br.rates, br.rate_t);
            let fits = (1..n).all(|j| rates[j] * h <= radius[j]) && rate_t * h <= radius_t;
            if fits {
                return Ok(Enclosure {
                    du: rates.iter().map(|r| r * h).collect(),
                    dt: rate_t * h,
                    radius,
                    radius_t,
                    monotone: br.monotone,
                    monotone_t: br.monotone_t,
                    sin_rear: br.sin_rear,
                    sin_front: br.sin_front,
                    dw: br.dw,
                });
            }
            for j in 1..n {
                radius[j] = radius[j].max(1.25 * rates[j] * h);
            }
            radius_t = radius_t.max(1.25 * rate_t * h);
        }
        Err(Irregular {
            joint: 0,
            reason: "the joint and tensioner rates could not be enclosed over the interval",
        })
    }

    /// `(D_j, D_t)`: bounds on `|du_j/dφ|` and `|dt/dφ|` over the box of radii
    /// `radius` / `radius_t` around sample `a` (see [`Ride::enclose`]).
    fn rate_bounds(
        &self,
        a: &Sample,
        radius: &[f64],
        radius_t: f64,
        u0p: f64,
    ) -> Result<BoxRates, Irregular> {
        // `n` links; `nj` joints (an open chain has one more and no closing link).
        let n = self.chain.links;
        let nj = self.joint_count();
        let curve = &self.route.curve;
        let reach = a.pose.tension.abs() + radius_t;
        let mut pos_r = Vec::with_capacity(nj);
        let mut speed = Vec::with_capacity(nj);
        let mut tangent = Vec::with_capacity(nj);
        let mut turn = Vec::with_capacity(nj);
        let mut weight = Vec::with_capacity(nj);
        for (j, &rj) in radius.iter().enumerate().take(nj) {
            let (lo, hi) = (a.us[j] - rj, a.us[j] + rj);
            let v = curve.range_max_by(lo, hi, |i| self.v0[i] + reach * self.vw[i]);
            let w = curve.range_max(&self.w0, lo, hi);
            let acc = curve.range_max_by(lo, hi, |i| self.a0[i] + reach * self.aw[i]);
            let wd = curve.range_max(&self.vw, lo, hi);
            pos_r.push(v * rj + w * radius_t);
            let s_a = norm(a.dp[j]);
            let delta = acc * rj + wd * radius_t;
            if delta.is_nan() || delta >= 0.5 * s_a {
                return Err(Irregular {
                    joint: j,
                    reason: "a joint's speed cannot be bounded away from zero over the interval",
                });
            }
            speed.push(Iv::new(s_a - delta, s_a + delta));
            tangent.push(scale(a.dp[j], 1.0 / s_a));
            turn.push((delta / s_a).asin());
            weight.push(Iv::new(a.wv[j] - wd * rj, a.wv[j] + wd * rj));
        }
        let q = |j: usize| a.pose.joints[j % nj].point;
        let half_pi = std::f64::consts::FRAC_PI_2;
        let mut big_a = Iv::point(1.0);
        let mut big_b = Iv::point(0.0);
        let mut per_joint = Vec::with_capacity(n);
        let mut sin_rear = vec![1.0; n];
        let mut sin_front = vec![1.0; n];
        let mut dw = vec![0.0; n];
        for k in 1..=n {
            let (jp, jk) = (k - 1, k % nj);
            let m = sub(q(k), q(k - 1));
            let ml = norm(m);
            let r = pos_r[jp] + pos_r[jk];
            if r.is_nan() || r >= 0.5 * ml {
                return Err(Irregular {
                    joint: jp,
                    reason: "the links move too far over the interval to enclose",
                });
            }
            let c = scale(m, 1.0 / ml);
            let gc = (r / ml).asin();
            let cosine = |j: usize| -> Result<Iv, Irregular> {
                let th = dot(c, tangent[j]).clamp(-1.0, 1.0).acos();
                let g = gc + turn[j];
                if th + g >= half_pi - 1e-9 {
                    return Err(Irregular {
                        joint: j,
                        reason: "a link comes near 90° to the track (the chain would jam)",
                    });
                }
                Ok(Iv::new((th + g).cos(), (th - g).max(0.0).cos()))
            };
            // The chord–tangent angles' sine bounds (the same enclosure, below 90°).
            let sine = |j: usize| {
                let th = dot(c, tangent[j]).clamp(-1.0, 1.0).acos();
                (th + gc + turn[j]).min(half_pi).sin()
            };
            sin_rear[jp] = sine(jp);
            sin_front[jp] = sine(jk);
            dw[jp] = weight[jk].sub(weight[jp]).mag();
            let num = speed[jp].mul(cosine(jp)?);
            let den = speed[jk].mul(cosine(jk)?);
            let alpha = num.div(den).ok_or(Irregular {
                joint: jk,
                reason: "a link comes near 90° to the track (the chain would jam)",
            })?;
            let cd = dot(c, self.family.dir);
            let cd = Iv::new(cd - gc, cd + gc);
            let beta = Iv::point(0.0)
                .sub(weight[jk].sub(weight[jp]).mul(cd))
                .div(den)
                .ok_or(Irregular {
                    joint: jk,
                    reason: "a link comes near 90° to the track (the chain would jam)",
                })?;
            big_a = alpha.mul(big_a);
            big_b = alpha.mul(big_b).add(beta);
            if k < nj {
                per_joint.push((big_a, big_b));
            }
        }
        let t_rate = if self.family.has_travel() {
            Iv::point(1.0).sub(big_a).div(big_b).ok_or(Irregular {
                joint: 0,
                reason: "the tensioner cannot follow the motion (the closure is insensitive to it)",
            })?
        } else {
            Iv::point(0.0)
        };
        let inflate = 1.0 + 1e-9;
        // A rate interval that excludes zero (with a rounding margin) proves the quantity
        // monotone over the box: `du_0/dφ > 0` always (the phase is joint 0's arc length).
        let excludes_zero = |iv: Iv| {
            let tol = 1e-9 * iv.mag() + 1e-15;
            iv.lo > tol || iv.hi < -tol
        };
        let mut rates = Vec::with_capacity(nj);
        let mut monotone = Vec::with_capacity(nj);
        rates.push(u0p * inflate);
        monotone.push(true);
        for &(ak, bk) in &per_joint {
            let iv = ak.add(bk.mul(t_rate));
            rates.push(iv.mag() * u0p * inflate);
            monotone.push(excludes_zero(iv));
        }
        Ok(BoxRates {
            rates,
            rate_t: t_rate.mag() * u0p * inflate,
            monotone,
            monotone_t: self.family.has_travel() && excludes_zero(t_rate),
            sin_rear,
            sin_front,
            dw,
        })
    }

    /// The end phase of `span` starting at sample `first`, and whether the span is a
    /// proven period (see [`MotionSpan`]). Errors: [`RouteError::InvalidMotion`] for a
    /// pattern period that does not tile the chain or an empty window.
    fn span_end(&self, span: MotionSpan, first: &Sample) -> Result<(f64, bool), RouteError> {
        let n = self.chain.links;
        let start = first.pose.phase;
        let window = |end: f64| {
            if !end.is_finite() || end <= start {
                return Err(RouteError::InvalidMotion {
                    reason: "a phase window needs end > start".into(),
                });
            }
            Ok(end)
        };
        if self.open != matches!(span, MotionSpan::Thread { .. }) {
            return Err(RouteError::InvalidMotion {
                reason: if self.open {
                    "an open chain's motion is its threading window (MotionSpan::Thread)".into()
                } else {
                    "a threading window needs an open chain (Ride::threading)".into()
                },
            });
        }
        match span {
            MotionSpan::Thread { end } => Ok((window(end)?, true)),
            MotionSpan::FullCirculation => Ok((start + self.route.length(), true)),
            MotionSpan::PatternPeriod => {
                let m = self.pattern.period();
                if !n.is_multiple_of(m) {
                    return Err(RouteError::InvalidMotion {
                        reason: format!(
                            "the pattern period ({m} links) does not tile the {n}-link chain; \
                             use the full circulation"
                        ),
                    });
                }
                let um = if m == n {
                    first.us[0] + self.route.param_length()
                } else {
                    first.us[m]
                };
                Ok((self.route.arc_at_param(um), true))
            }
            MotionSpan::Window { end } => Ok((window(end)?, false)),
        }
    }

    /// The chain closed and posed at `phase`, kept for a caller's own between-sample
    /// certification (the W6b link-vs-structure clearance). `hint`: a tensioner travel
    /// near the expected one (a neighbouring sample's), or `None`.
    pub fn sample_at(&self, phase: f64, hint: Option<f64>) -> Result<RideSample, RouteError> {
        Ok(RideSample(self.sample(phase, hint)?))
    }

    /// The end phase of `span` from the sample `first` and whether it is a proven period
    /// (complete circulation, or the pattern period — see [`MotionSpan`]).
    pub fn span_from(
        &self,
        span: MotionSpan,
        first: &RideSample,
    ) -> Result<(f64, bool), RouteError> {
        self.span_end(span, &first.0)
    }

    /// CERTIFIED bounds on how far every link moves between two samples `a` and `b`
    /// (`a` before `b`): per link the path length of its origin and the rotation path
    /// length of its frame, and the tensioner's total variation — TOTAL variation, so no
    /// monotone motion is assumed ([`Ride::enclose`]). A point rigidly attached to link
    /// `k` at distance `r` from its origin moves at most `travel[k] + turn[k] · r`.
    /// `None` when the interval cannot be enclosed as it stands (split it and retry).
    pub fn motion_between(&self, a: &RideSample, b: &RideSample) -> Option<LinkMotion> {
        if b.0.pose.phase.is_nan() || a.0.pose.phase.is_nan() || b.0.pose.phase <= a.0.pose.phase {
            return None;
        }
        let ctx = SweepCtx {
            ride: self,
            limits: &[],
            joint_pair: &[],
            spec: &MotionSpec::full_circulation(a.0.pose.phase),
        };
        let m = ctx.motion(&a.0, &b.0).ok()?;
        Some(LinkMotion {
            travel: m.tau,
            param_travel: m.enc.du,
            turn: m.omega,
            tension: m.enc.dt,
        })
    }

    /// The route the chain rides.
    pub fn route(&self) -> &Route {
        self.route
    }

    /// The chain.
    pub fn chain(&self) -> ChainSpec {
        self.chain
    }

    /// The link pattern.
    pub fn pattern(&self) -> &LinkPattern {
        &self.pattern
    }

    /// Check the motion over `spec.span`: per kind pair and DOF the sampled and certified
    /// extremes (with phase and joint) against the limits, the tensioner travel envelope,
    /// and per link kind the chord-vs-path deviation. See the module docs for the
    /// certified (Lipschitz-split, rate-enclosed) bound — no monotone motion assumed.
    ///
    /// Errors: [`RouteError::InvalidMotion`] (bad spec; a pattern period that does not
    /// tile the chain), closure / placement errors at any sample, [`RouteError::PeriodMismatch`],
    /// [`RouteError::MotionIrregular`].
    pub fn simulate(&self, spec: &MotionSpec) -> Result<MotionReport, RouteError> {
        let n = self.chain.links;
        let bad = |reason: String| Err(RouteError::InvalidMotion { reason });
        if !spec.start_phase.is_finite() {
            return bad("the start phase must be finite".into());
        }
        if !spec.angle_resolution.is_finite() || spec.angle_resolution <= 0.0 {
            return bad("the angle resolution must be positive".into());
        }
        if !spec.deviation_resolution.is_finite() || spec.deviation_resolution <= 0.0 {
            return bad("the deviation resolution must be positive".into());
        }
        if !spec.tension_resolution.is_finite() || spec.tension_resolution <= 0.0 {
            return bad("the tension resolution must be positive".into());
        }
        if spec.max_samples < 2 {
            return bad("the sample budget must allow at least 2 samples".into());
        }
        for l in &spec.limits {
            if l.prev >= self.pattern.kinds.len() || l.next >= self.pattern.kinds.len() {
                return bad(format!(
                    "limits name an unknown kind pair ({}, {})",
                    l.prev, l.next
                ));
            }
            if l.ranges
                .iter()
                .any(|(lo, hi)| lo.is_nan() || hi.is_nan() || lo > hi)
            {
                return bad(format!(
                    "limits of pair ({}, {}) need min ≤ max",
                    l.prev, l.next
                ));
            }
        }
        // The pairs that occur, in (prev, next) order (an open chain's joint 0 is none).
        let first_joint = usize::from(self.open);
        let mut pair_index: BTreeMap<(usize, usize), usize> = BTreeMap::new();
        for j in first_joint..n {
            pair_index.insert(
                (
                    self.pattern.kind_of((j + n - 1) % n),
                    self.pattern.kind_of(j),
                ),
                0,
            );
        }
        for (i, v) in pair_index.values_mut().enumerate() {
            *v = i;
        }
        let joint_pair: Vec<usize> = (0..n)
            .map(|j| {
                if j < first_joint {
                    return NO_PAIR;
                }
                pair_index[&(
                    self.pattern.kind_of((j + n - 1) % n),
                    self.pattern.kind_of(j),
                )]
            })
            .collect();
        let mut limits = vec![[(f64::NEG_INFINITY, f64::INFINITY); 3]; pair_index.len()];
        for l in &spec.limits {
            if let Some(&i) = pair_index.get(&(l.prev, l.next)) {
                limits[i] = l.ranges;
            }
        }
        // The joint operating ranges: at most one per kind pair, sane frames.
        let nk = self.pattern.kinds.len();
        for (i, r) in spec.joint_ranges.iter().enumerate() {
            if r.prev >= nk || r.next >= nk {
                return bad(format!(
                    "a joint range names an unknown kind pair ({}, {})",
                    r.prev, r.next
                ));
            }
            if spec.joint_ranges[..i]
                .iter()
                .any(|o| o.prev == r.prev && o.next == r.next)
            {
                return bad(format!(
                    "two joint ranges for the kind pair ({}, {})",
                    r.prev, r.next
                ));
            }
            if !orthonormal(&r.prev_frame) || !orthonormal(&r.next_frame) {
                return bad(format!(
                    "the joint frames of kind pair ({}, {}) are not rotations",
                    r.prev, r.next
                ));
            }
            if !r.off_axis.is_finite() || r.off_axis < 0.0 {
                return bad("a hinge's off-axis play must be finite and ≥ 0".into());
            }
        }
        let joint_range: Vec<Option<usize>> = (0..n)
            .map(|j| {
                if j < first_joint {
                    return None;
                }
                let key = (
                    self.pattern.kind_of((j + n - 1) % n),
                    self.pattern.kind_of(j),
                );
                spec.joint_ranges
                    .iter()
                    .position(|r| (r.prev, r.next) == key)
            })
            .collect();
        let kinds: Vec<usize> = {
            let mut k: Vec<usize> = (0..n).map(|i| self.pattern.kind_of(i)).collect();
            k.sort_unstable();
            k.dedup();
            k
        };
        let first = self.sample(spec.start_phase, None)?;
        let (end, complete) = self.span_end(spec.span, &first)?;
        let mut acc = Acc::new(
            pair_index.len(),
            &kinds,
            &first,
            &joint_pair,
            spec.joint_ranges.clone(),
            joint_range.clone(),
        );
        let ctx = SweepCtx {
            ride: self,
            limits: &limits,
            joint_pair: &joint_pair,
            spec,
        };
        let span_len = end - spec.start_phase;
        // An initial grid of pitch / 8 (each joint travels about that per step), never more
        // than half the sample budget: coarser steps stay sound, their bounds just open up.
        let n0 = (span_len / (self.chain.pitch / 8.0))
            .ceil()
            .clamp(4.0, (spec.max_samples / 2).max(4) as f64) as usize;
        let mut prev = first;
        let t_start = prev.pose.tension;
        for i in 1..=n0 {
            let phase = if i == n0 {
                end
            } else {
                spec.start_phase + span_len * i as f64 / n0 as f64
            };
            let next = self.sample(phase, Some(prev.pose.tension))?;
            acc.add_sample(&next, &joint_pair);
            ctx.process(&mut acc, &prev, &next, 0)?;
            prev = next;
        }
        if complete && (prev.pose.tension - t_start).abs() > PERIOD_TOL {
            return Err(RouteError::PeriodMismatch {
                t_start,
                t_end: prev.pose.tension,
            });
        }
        Ok(acc.report(
            spec,
            &pair_index,
            &limits,
            self.family.travel,
            end,
            complete,
        ))
    }
}

/// The chord-vs-path deviation of the link from `a` (param `ua`) to `b` (param `ub`).
fn link_deviation(
    curve: &Curve,
    up: &UpField,
    a: V3,
    b: V3,
    ua: f64,
    ub: f64,
) -> Result<LinkDeviation, RouteError> {
    let mut worst = (0.0, 0.0);
    for i in 1..DEV_SAMPLES {
        let lam = i as f64 / DEV_SAMPLES as f64;
        let c = axpy(a, lam, sub(b, a));
        let u = ua + lam * (ub - ua);
        let e = sub(c, curve.point(u));
        let m = norm(e);
        if m > worst.0 {
            worst = (m, u);
        }
    }
    let du = ub - ua;
    let accel = curve.range_max_by(ua, ub, |i| curve.span_accel_bound(i));
    let h = 1.0 / DEV_SAMPLES as f64;
    let bound = worst.0 + accel * du * du * h * h / 8.0;
    let (lateral, upc) = if worst.0 > 0.0 {
        let f = frame_of(curve, up, worst.1)?;
        let u = worst.1;
        let lam = (u - ua) / du;
        let c = axpy(a, lam, sub(b, a));
        let e = sub(c, f.origin);
        (dot(e, f.lateral), dot(e, f.up))
    } else {
        (0.0, 0.0)
    };
    Ok(LinkDeviation {
        sampled: worst.0,
        bound,
        lateral,
        up: upc,
    })
}

/// Z-Y-X angles of `next`'s frame in `prev`'s frame: `[yaw, pitch, twist]`.
fn relative_angles(prev: &LinkPose, next: &LinkPose) -> [f64; 3] {
    // R[r][c] = (axis c of next) · (axis r of prev), axes ordered (x, y, z).
    let r00 = dot(next.x, prev.x);
    let r10 = dot(next.x, prev.y);
    let r20 = dot(next.x, prev.z);
    let r21 = dot(next.y, prev.z);
    let r22 = dot(next.z, prev.z);
    let yaw = r10.atan2(r00);
    let pitch = r20.atan2(r00.hypot(r10));
    let twist = r21.atan2(r22);
    [yaw, pitch, twist]
}

/// The running deviation extremes of one link kind.
struct DevAcc {
    kind: usize,
    /// The worst sampled deviation (value, phase, link).
    worst: Extreme,
    lateral: f64,
    up: f64,
    /// The certified bound over the accepted intervals.
    bound: f64,
    /// The largest per-sample bound (sampled + chord interpolation term): the reference
    /// the interval bounds are resolved against (the per-sample term does not shrink with
    /// phase refinement).
    sample_bound: f64,
}

/// The sweep's running extremes.
struct Acc {
    /// Per pair, per DOF: (max extreme, min extreme, bound max, bound min).
    pairs: Vec<[(Extreme, Extreme, f64, f64); 3]>,
    /// Per kind present: the worst sampled deviation and where.
    dev: Vec<DevAcc>,
    t_min: (f64, f64),
    t_max: (f64, f64),
    /// The certified tensioner envelope over the accepted intervals.
    t_bound: (f64, f64),
    samples: usize,
    capped: bool,
    /// The joint ranges checked ([`MotionSpec::joint_ranges`]).
    range_limits: Vec<JointRangeLimit>,
    /// Per joint: its range entry (index into `range_limits`), if any.
    joint_range: Vec<Option<usize>>,
    /// Per range entry, per measure: (max extreme, min extreme, bound max, bound min).
    ranges: Vec<[(Extreme, Extreme, f64, f64); 2]>,
}

impl Acc {
    fn new(
        pairs: usize,
        kinds: &[usize],
        first: &Sample,
        joint_pair: &[usize],
        range_limits: Vec<JointRangeLimit>,
        joint_range: Vec<Option<usize>>,
    ) -> Acc {
        let none = Extreme {
            value: f64::NAN,
            phase: first.pose.phase,
            index: 0,
        };
        let nr = range_limits.len();
        let mut acc = Acc {
            range_limits,
            joint_range,
            ranges: vec![[(none, none, f64::NEG_INFINITY, f64::INFINITY); 2]; nr],
            pairs: vec![[(none, none, f64::NEG_INFINITY, f64::INFINITY); 3]; pairs],
            dev: kinds
                .iter()
                .map(|&kind| DevAcc {
                    kind,
                    worst: none,
                    lateral: 0.0,
                    up: 0.0,
                    bound: f64::NEG_INFINITY,
                    sample_bound: f64::NEG_INFINITY,
                })
                .collect(),
            t_min: (f64::INFINITY, first.pose.phase),
            t_max: (f64::NEG_INFINITY, first.pose.phase),
            t_bound: (f64::INFINITY, f64::NEG_INFINITY),
            samples: 0,
            capped: false,
        };
        acc.add_sample(first, joint_pair);
        acc
    }

    /// Joint `j`'s range entry and its two measures at sample `s`.
    fn measures_at(&self, s: &Sample, j: usize) -> Option<(usize, [f64; 2])> {
        let e = self.joint_range.get(j).copied().flatten()?;
        let n = s.pose.links.len();
        let lim = self.range_limits.get(e)?;
        let r = joint_rotation(lim, &s.pose.links[(j + n - 1) % n], &s.pose.links[j]);
        Some((e, range_measures(lim, &r)))
    }

    fn add_sample(&mut self, s: &Sample, joint_pair: &[usize]) {
        self.samples += 1;
        let phase = s.pose.phase;
        for j in 0..s.pose.links.len() {
            let Some((e, m)) = self.measures_at(s, j) else {
                continue;
            };
            let limits = JointMeasure::of(&self.range_limits[e]);
            for (i, slot) in self.ranges[e].iter_mut().enumerate() {
                if limits[i].1.is_none() {
                    continue;
                }
                let v = m[i];
                if slot.0.value.is_nan() || v > slot.0.value {
                    slot.0 = Extreme {
                        value: v,
                        phase,
                        index: j,
                    };
                }
                if slot.1.value.is_nan() || v < slot.1.value {
                    slot.1 = Extreme {
                        value: v,
                        phase,
                        index: j,
                    };
                }
            }
        }
        for (j, ja) in s.pose.joint_angles.iter().enumerate() {
            if joint_pair[j] == NO_PAIR {
                continue;
            }
            let pr = &mut self.pairs[joint_pair[j]];
            for (d, slot) in pr.iter_mut().enumerate() {
                let v = ja.angles[d];
                if slot.0.value.is_nan() || v > slot.0.value {
                    slot.0 = Extreme {
                        value: v,
                        phase,
                        index: j,
                    };
                }
                if slot.1.value.is_nan() || v < slot.1.value {
                    slot.1 = Extreme {
                        value: v,
                        phase,
                        index: j,
                    };
                }
            }
        }
        for (k, l) in s.pose.links.iter().enumerate() {
            if let Some(slot) = self.dev.iter_mut().find(|d| d.kind == l.kind) {
                if slot.worst.value.is_nan() || l.deviation.sampled > slot.worst.value {
                    slot.worst = Extreme {
                        value: l.deviation.sampled,
                        phase,
                        index: k,
                    };
                    slot.lateral = l.deviation.lateral;
                    slot.up = l.deviation.up;
                }
                slot.sample_bound = slot.sample_bound.max(l.deviation.bound);
            }
        }
        let t = s.pose.tension;
        if t < self.t_min.0 {
            self.t_min = (t, phase);
        }
        if t > self.t_max.0 {
            self.t_max = (t, phase);
        }
    }

    fn report(
        &self,
        spec: &MotionSpec,
        pair_index: &BTreeMap<(usize, usize), usize>,
        limits: &[[(f64, f64); 3]],
        travel: (f64, f64),
        end: f64,
        complete: bool,
    ) -> MotionReport {
        let pairs = pair_index
            .iter()
            .map(|(&(prev, next), &i)| {
                let dofs = std::array::from_fn(|d| {
                    let (mx, mn, bmax, bmin) = self.pairs[i][d];
                    let (lo, hi) = limits[i][d];
                    let bound_max = bmax.max(mx.value);
                    let bound_min = bmin.min(mn.value);
                    let verdict = if mx.value > hi || mn.value < lo {
                        Verdict::Fail
                    } else if bound_max <= hi && bound_min >= lo {
                        Verdict::Pass
                    } else {
                        Verdict::Indeterminate
                    };
                    DofReport {
                        limits: (lo, hi),
                        max: mx,
                        min: mn,
                        bound_max,
                        bound_min,
                        verdict,
                    }
                });
                PairReport { prev, next, dofs }
            })
            .collect();
        let deviation = self
            .dev
            .iter()
            .map(|d| KindDeviation {
                kind: d.kind,
                sampled: d.worst.value,
                bound: d.bound.max(d.sample_bound),
                link: d.worst.index,
                phase: d.worst.phase,
                lateral: d.lateral,
                up: d.up,
            })
            .collect();
        let mut used: Vec<usize> = self.joint_range.iter().flatten().copied().collect();
        used.sort_unstable();
        used.dedup();
        let mut ranges: Vec<RangeReport> = used
            .into_iter()
            .filter_map(|e| {
                let lim = self.range_limits.get(e)?;
                let measures = JointMeasure::of(lim)
                    .iter()
                    .enumerate()
                    .filter_map(|(i, &(m, limit))| {
                        let (lo, hi) = limit?;
                        let (mx, mn, bmax, bmin) = self.ranges[e][i];
                        let bound_max = bmax.max(mx.value);
                        let bound_min = bmin.min(mn.value);
                        let verdict = if mx.value > hi || mn.value < lo {
                            Verdict::Fail
                        } else if bound_max <= hi && bound_min >= lo {
                            Verdict::Pass
                        } else {
                            Verdict::Indeterminate
                        };
                        Some((
                            m,
                            DofReport {
                                limits: (lo, hi),
                                max: mx,
                                min: mn,
                                bound_max,
                                bound_min,
                                verdict,
                            },
                        ))
                    })
                    .collect();
                Some(RangeReport {
                    prev: lim.prev,
                    next: lim.next,
                    range: lim.range,
                    measures,
                })
            })
            .collect();
        ranges.sort_by_key(|r| (r.prev, r.next));
        MotionReport {
            phase_start: spec.start_phase,
            phase_end: end,
            complete,
            samples: self.samples,
            refinement_capped: self.capped,
            ranges,
            pairs,
            tension: {
                let bound_min = self.t_bound.0.min(self.t_min.0);
                let bound_max = self.t_bound.1.max(self.t_max.0);
                TensionEnvelope {
                    min: self.t_min.0,
                    max: self.t_max.0,
                    phase_at_min: self.t_min.1,
                    phase_at_max: self.t_max.1,
                    bound_min,
                    bound_max,
                    slack_below: bound_min - travel.0,
                    slack_above: travel.1 - bound_max,
                }
            },
            deviation,
        }
    }
}

/// A closed real interval (interval arithmetic for the rate enclosure; ordinary rounding —
/// the final rates are inflated by a relative 1e-9 to cover it).
#[derive(Clone, Copy, Debug)]
struct Iv {
    lo: f64,
    hi: f64,
}

impl Iv {
    fn new(lo: f64, hi: f64) -> Iv {
        Iv { lo, hi }
    }
    fn point(x: f64) -> Iv {
        Iv { lo: x, hi: x }
    }
    fn add(self, o: Iv) -> Iv {
        Iv::new(self.lo + o.lo, self.hi + o.hi)
    }
    fn sub(self, o: Iv) -> Iv {
        Iv::new(self.lo - o.hi, self.hi - o.lo)
    }
    fn mul(self, o: Iv) -> Iv {
        let p = [
            self.lo * o.lo,
            self.lo * o.hi,
            self.hi * o.lo,
            self.hi * o.hi,
        ];
        Iv::new(
            p.iter().copied().fold(f64::INFINITY, f64::min),
            p.iter().copied().fold(f64::NEG_INFINITY, f64::max),
        )
    }
    /// `self / d` for a `d` that excludes zero.
    fn div(self, d: Iv) -> Option<Iv> {
        if d.lo > 0.0 || d.hi < 0.0 {
            Some(self.mul(Iv::new(1.0 / d.hi, 1.0 / d.lo)))
        } else {
            None
        }
    }
    fn mag(self) -> f64 {
        self.lo.abs().max(self.hi.abs())
    }
}

/// Proven travel bounds of every joint parameter and of the tensioner over one phase
/// interval — WITHOUT assuming monotone motion (see [`Ride::enclose`]).
struct Enclosure {
    /// Per joint: `R_j`, the half-width of its parameter box around sample `a`.
    radius: Vec<f64>,
    /// `R_t`, the half-width of the tensioner box around sample `a`.
    radius_t: f64,
    /// Per joint: `sup |du_j/dφ| · h` — a bound on the parameter's total variation.
    du: Vec<f64>,
    /// `sup |dt/dφ| · h` — a bound on the tensioner's total variation.
    dt: f64,
    /// Per joint: whether `u_j` is PROVEN monotone over the box (its rate interval excludes
    /// 0) — then its total variation is exactly its endpoint difference.
    monotone: Vec<bool>,
    /// Whether the tensioner travel is proven monotone over the box.
    monotone_t: bool,
    /// Per link `k`: an upper bound of `sin` of the angle between its chord and the track
    /// tangent at its REAR joint (`k`) over the box.
    sin_rear: Vec<f64>,
    /// … and at its FRONT joint (`k + 1`).
    sin_front: Vec<f64>,
    /// Per link `k`: a bound on `|W(u_(k+1)) − W(u_k)|` over the box (the tensioner weights).
    dw: Vec<f64>,
}

/// What [`Ride::rate_bounds`] proves over one box.
struct BoxRates {
    /// `D_j ≥ |du_j/dφ|`.
    rates: Vec<f64>,
    /// `D_t ≥ |dt/dφ|`.
    rate_t: f64,
    /// Per joint: the rate interval excludes zero (monotone).
    monotone: Vec<bool>,
    /// The tensioner's rate interval excludes zero.
    monotone_t: bool,
    /// Per link: `sin` bounds of the chord–tangent angles at its rear / front joint.
    sin_rear: Vec<f64>,
    sin_front: Vec<f64>,
    /// Per link: `|W_(k+1) − W_k|` bound.
    dw: Vec<f64>,
}

/// The certified bounds of one interval.
struct IntervalBounds {
    /// Per joint, per DOF: (lower, upper).
    dof: Vec<[(f64, f64); 3]>,
    /// Per link: upper deviation bound.
    dev: Vec<f64>,
    /// The tensioner travel: (lower, upper).
    tension: (f64, f64),
    /// Per joint with a range entry, per measure: (lower, upper) — `(-∞, ∞)` where the
    /// interval does not bound it (the sweep then splits the interval).
    ranges: Vec<Option<[(f64, f64); 2]>>,
}

/// The certified link motion over one interval (see [`SweepCtx::motion`]).
struct IntervalMotion {
    enc: Enclosure,
    /// Per joint: the path-length bound of the joint centre.
    tau: Vec<f64>,
    /// Per link: the rotation path-length bound of its frame.
    omega: Vec<f64>,
    /// Per link: the certified deviation bound.
    dev: Vec<f64>,
}

/// Why an interval cannot be bounded as it stands.
#[derive(Debug)]
struct Irregular {
    joint: usize,
    reason: &'static str,
}

/// The `joint_pair` entry of an open chain's joint 0 (between its free ends: no joint).
const NO_PAIR: usize = usize::MAX;

struct SweepCtx<'r, 'a> {
    ride: &'r Ride<'a>,
    limits: &'r [[(f64, f64); 3]],
    joint_pair: &'r [usize],
    spec: &'r MotionSpec,
}

impl SweepCtx<'_, '_> {
    /// The Lipschitz-split bounds over `[a, b]` (see the module docs). Every travel term
    /// comes from [`Ride::enclose`] — total-variation bounds, no monotonicity assumed.
    fn bounds(&self, a: &Sample, b: &Sample) -> Result<IntervalBounds, Irregular> {
        let n = self.ride.chain.links;
        let IntervalMotion {
            enc,
            tau: _,
            omega,
            dev,
        } = self.motion(a, b)?;
        let (ta, tb) = (a.pose.tension, b.pose.tension);
        let tension = (0.5 * (ta + tb - enc.dt), 0.5 * (ta + tb + enc.dt));
        let mut dof = Vec::with_capacity(n);
        for j in 0..n {
            if self.ride.open && j == 0 {
                // Between an open chain's free ends: no joint, nothing bounded or checked.
                dof.push([(f64::NEG_INFINITY, f64::INFINITY); 3]);
                continue;
            }
            let big_omega = omega[(j + n - 1) % n] + omega[j];
            let (ta, tb) = (a.pose.joint_angles[j].angles, b.pose.joint_angles[j].angles);
            let rho = 0.5 * (ta[1].abs() + tb[1].abs() + big_omega);
            if rho >= std::f64::consts::FRAC_PI_2 - 1e-3 {
                return Err(Irregular {
                    joint: j,
                    reason: "a joint pitches too close to 90° between samples",
                });
            }
            let g = [big_omega / rho.cos(), big_omega, big_omega / rho.cos()];
            let mut out = [(0.0, 0.0); 3];
            for d in 0..3 {
                if (ta[d] - tb[d]).abs() > g[d] + 1e-12 {
                    return Err(Irregular {
                        joint: j,
                        reason: "a joint angle jumps by more than its proven bound",
                    });
                }
                out[d] = (0.5 * (ta[d] + tb[d] - g[d]), 0.5 * (ta[d] + tb[d] + g[d]));
            }
            dof.push(out);
        }
        let ranges = (0..n)
            .map(|j| self.range_bounds(a, b, j, omega[(j + n - 1) % n] + omega[j]))
            .collect();
        Ok(IntervalBounds {
            dof,
            dev,
            tension,
            ranges,
        })
    }

    /// The certified bounds of joint `j`'s range measures over `[a, b]` given the bound
    /// `big_omega` on its relative rotation's path length (see [`JointRangeLimit`]).
    fn range_bounds(
        &self,
        a: &Sample,
        b: &Sample,
        j: usize,
        big_omega: f64,
    ) -> Option<[(f64, f64); 2]> {
        let e = self.joint_range(j)?;
        let lim = &self.spec.joint_ranges[e];
        let n = a.pose.links.len();
        let ra = joint_rotation(lim, &a.pose.links[(j + n - 1) % n], &a.pose.links[j]);
        let rb = joint_rotation(lim, &b.pose.links[(j + n - 1) % n], &b.pose.links[j]);
        let (ma, mb) = (range_measures(lim, &ra), range_measures(lim, &rb));
        // Lipschitz factors: the swing angle (ball tilt / hinge off-axis) is 1-Lipschitz
        // in the relative rotation; a swing–twist twist is 1 / cos(swing_max / 2).
        let pi = std::f64::consts::PI;
        let (swing_i, twist_i) = match lim.range {
            crate::joint::JointRange::Ball { .. } => (0, 1),
            crate::joint::JointRange::Hinge { .. } => (1, 0),
        };
        let swing_max = 0.5 * (ma[swing_i] + mb[swing_i] + big_omega);
        let mut g = [0.0; 2];
        g[swing_i] = big_omega;
        g[twist_i] = if swing_max < pi - 1e-6 {
            big_omega / (0.5 * swing_max).cos()
        } else {
            f64::INFINITY
        };
        let mut out = [(f64::NEG_INFINITY, f64::INFINITY); 2];
        for i in 0..2 {
            // A hinge turn is unwrapped near the range's middle: a bound of a half turn
            // or more could straddle the wrap, so it bounds nothing.
            let wraps = i == twist_i
                && matches!(lim.range, crate::joint::JointRange::Hinge { .. })
                && g[i] >= pi;
            if g[i].is_finite() && !wraps && (ma[i] - mb[i]).abs() <= g[i] + 1e-12 {
                out[i] = (0.5 * (ma[i] + mb[i] - g[i]), 0.5 * (ma[i] + mb[i] + g[i]));
            }
        }
        Some(out)
    }

    /// Joint `j`'s range entry (index into the spec's joint ranges), if any.
    fn joint_range(&self, j: usize) -> Option<usize> {
        let n = self.ride.chain.links;
        if self.ride.open && j == 0 {
            return None;
        }
        let p = &self.ride.pattern;
        let key = (p.kind_of((j + n - 1) % n), p.kind_of(j));
        self.spec
            .joint_ranges
            .iter()
            .position(|r| (r.prev, r.next) == key)
    }

    /// The certified motion of every joint and link over `[a, b]`: the enclosure, the
    /// joint path lengths `τ`, the link frame turns `ω`, the deviation bounds.
    fn motion(&self, a: &Sample, b: &Sample) -> Result<IntervalMotion, Irregular> {
        let ride = self.ride;
        let curve = &ride.route.curve;
        let n = ride.chain.links;
        // Joints: `n` (closed; joint `n` is joint 0 a lap on) or `n + 1` (open).
        let nj = ride.joint_count();
        let p = ride.chain.pitch;
        let big_u = curve.period();
        let enc = ride.enclose(a, b)?;
        let reach = a.pose.tension.abs() + enc.radius_t;
        let param = |s: &Sample, j: usize| {
            if j == n && !ride.open {
                s.us[0] + big_u
            } else {
                s.us[j]
            }
        };
        let rad = |j: usize| enc.radius[j % nj];
        let speed =
            |lo: f64, hi: f64| curve.range_max_by(lo, hi, |i| ride.v0[i] + reach * ride.vw[i]);
        // Sanity: the travel bounds cover the endpoint differences.
        if (b.pose.tension - a.pose.tension).abs() > enc.dt * (1.0 + 1e-9) + 1e-12 {
            return Err(Irregular {
                joint: 0,
                reason: "the tensioner moves farther than its proven rate allows",
            });
        }
        // The total variations: a quantity PROVEN monotone over the box (its rate interval
        // excludes zero, `BoxRates`) varies by exactly its endpoint difference; otherwise
        // by at most its rate bound times `h`.
        // (+ MONOTONE_SLACK: the samples are closure solutions to within the solver's
        // tolerances, so their endpoint difference is known to about that much.)
        let tv_t = if enc.monotone_t {
            ((b.pose.tension - a.pose.tension).abs() + MONOTONE_SLACK).min(enc.dt)
        } else {
            enc.dt
        };
        let mut du = Vec::with_capacity(nj);
        for j in 0..nj {
            if (b.us[j] - a.us[j]).abs() > enc.du[j] * (1.0 + 1e-9) + 1e-12 {
                return Err(Irregular {
                    joint: j,
                    reason: "a joint moves farther than its proven rate allows",
                });
            }
            du.push(if enc.monotone[j] {
                ((b.us[j] - a.us[j]).abs() + MONOTONE_SLACK).min(enc.du[j])
            } else {
                enc.du[j]
            });
        }
        // Joint path-length bounds τ_j = τp_j (along the spine) + W·TV(t) (the tensioner
        // sliding the spine), over the joint's box, any t in the tensioner box. Along the
        // spine: |∂P_t/∂u| ≤ |P_0'| + |t||W'|, so a monotone joint travels at most the base
        // arc length between its endpoints (proven arc-length bound) + |t|·|W'|·Δu.
        let arc_err = 2.0 * ride.route.length_error_bound();
        let mut tau = Vec::with_capacity(nj);
        let mut tau_path = Vec::with_capacity(nj);
        for (j, &duj) in du.iter().enumerate() {
            let (lo, hi) = (a.us[j] - rad(j), a.us[j] + rad(j));
            let w = curve.range_max(&ride.w0, lo, hi);
            let mut tp = speed(lo, hi) * duj;
            if enc.monotone[j] {
                let arc0 = (ride.route.arc_at_param(b.us[j]) - ride.route.arc_at_param(a.us[j]))
                    .abs()
                    + arc_err;
                let wd = curve.range_max(&ride.vw, lo, hi);
                tp = tp.min(arc0 + reach * wd * duj);
            }
            tau_path.push(tp);
            tau.push(tp + w * tv_t);
        }
        // Link frame rotation (path length) bounds ω_k and deviation bounds.
        let mut omega = Vec::with_capacity(n);
        let mut dev = Vec::with_capacity(n);
        for k in 0..n {
            let k1 = (k + 1) % nj;
            // The chord x = (q_(k+1) − q_k) / p has constant length, so ẋ = ċ / p with ċ ⟂ x:
            // only the joints' velocity components PERPENDICULAR to the chord turn it —
            // |q̇_j^⊥| ≤ |∂P_t/∂u|·|u̇_j|·sin(chord, tangent) along the spine, and the
            // tensioner slides both joints by (W_(k+1) − W_k)·d·ṫ relative to each other.
            let alpha = (enc.sin_rear[k] * tau_path[k]
                + enc.sin_front[k] * tau_path[k1]
                + enc.dw[k] * tv_t)
                / p;
            let ma = 0.5 * (param(a, k) + param(a, k + 1));
            let mr = 0.5 * (rad(k) + rad(k + 1));
            let mu = curve.range_max(&ride.up_rate, ma - mr, ma + mr);
            let beta = mu * 0.5 * (du[k] + du[k1]);
            let psi_lb = 0.5 * (a.psi[k] + b.psi[k] - alpha - beta);
            if psi_lb.is_nan() || psi_lb < PSI_MIN || !beta.is_finite() {
                return Err(Irregular {
                    joint: k,
                    reason: "a link's frame comes too close to degenerate between samples",
                });
            }
            // The frame (x, y, z) turns at |Ω|² = |ẋ|² + (ż·y)² (|ẋ|² = Ω_y² + Ω_z²), and
            // ż·y = −(û'·y − cos ψ · ẋ·y) / sin ψ (z = (û − (û·x)x) / sin ψ), so
            // |Ω| ≤ |ẋ| / sin ψ + |û'| / sin ψ pointwise; integrate.
            omega.push((alpha + beta) / psi_lb.sin());
            // Deviation: chord points move ≤ max τ, their path points ≤ V·|Δũ| + W·|Δt|.
            let (lo, hi) = (param(a, k) - rad(k), param(a, k + 1) + rad(k + 1));
            let w = curve.range_max(&ride.w0, lo, hi);
            let g_dev = tau[k].max(tau[k1]) + speed(lo, hi) * du[k].max(du[k1]) + w * tv_t;
            let (da, db) = (&a.pose.links[k].deviation, &b.pose.links[k].deviation);
            if da.sampled > db.bound + g_dev + 1e-12 || db.sampled > da.bound + g_dev + 1e-12 {
                return Err(Irregular {
                    joint: k,
                    reason: "a link's deviation jumps by more than its proven bound",
                });
            }
            dev.push(0.5 * (da.bound + db.bound + g_dev));
        }
        let mut enc = enc;
        enc.dt = tv_t;
        Ok(IntervalMotion {
            enc,
            tau,
            omega,
            dev,
        })
    }

    /// Bound `[a, b]`, bisecting while the bound is undecided against a limit or more than
    /// the resolution beyond the worst sample (depth-first, deterministic).
    fn process(&self, acc: &mut Acc, a: &Sample, b: &Sample, depth: u32) -> Result<(), RouteError> {
        let bounds = self.bounds(a, b);
        let refine = match &bounds {
            Err(_) => true,
            Ok(ib) => self.needs_refinement(acc, a, b, ib),
        };
        if refine {
            if depth < MOTION_MAX_DEPTH && acc.samples < self.spec.max_samples {
                let mid_phase = 0.5 * (a.pose.phase + b.pose.phase);
                let hint = 0.5 * (a.pose.tension + b.pose.tension);
                let m = self.ride.sample(mid_phase, Some(hint))?;
                acc.add_sample(&m, self.joint_pair);
                self.process(acc, a, &m, depth + 1)?;
                return self.process(acc, &m, b, depth + 1);
            }
            acc.capped = true;
        }
        match bounds {
            // Not certifiable even at the finest refinement: an error. Out of BUDGET only:
            // nothing is certified over this interval (every bound opens up, so no verdict
            // can be Pass).
            Err(irr) if depth >= MOTION_MAX_DEPTH => Err(RouteError::MotionIrregular {
                phase: a.pose.phase,
                joint: irr.joint,
                reason: irr.reason,
            }),
            Err(_) => {
                for pr in &mut acc.pairs {
                    for slot in pr.iter_mut() {
                        slot.2 = f64::INFINITY;
                        slot.3 = f64::NEG_INFINITY;
                    }
                }
                for d in &mut acc.dev {
                    d.bound = f64::INFINITY;
                }
                for r in &mut acc.ranges {
                    for slot in r.iter_mut() {
                        slot.2 = f64::INFINITY;
                        slot.3 = f64::NEG_INFINITY;
                    }
                }
                acc.t_bound = (f64::NEG_INFINITY, f64::INFINITY);
                Ok(())
            }
            Ok(ib) => {
                for (j, rb) in ib.ranges.iter().enumerate() {
                    let (Some(rb), Some(e)) = (rb, self.joint_range(j)) else {
                        continue;
                    };
                    for (slot, &(lo, hi)) in acc.ranges[e].iter_mut().zip(rb) {
                        slot.2 = slot.2.max(hi);
                        slot.3 = slot.3.min(lo);
                    }
                }
                for (j, jb) in ib.dof.iter().enumerate() {
                    if self.joint_pair[j] == NO_PAIR {
                        continue;
                    }
                    let pr = &mut acc.pairs[self.joint_pair[j]];
                    for (slot, &(lo, hi)) in pr.iter_mut().zip(jb) {
                        slot.2 = slot.2.max(hi);
                        slot.3 = slot.3.min(lo);
                    }
                }
                for (k, &ub) in ib.dev.iter().enumerate() {
                    let kind = self.ride.pattern.kind_of(k);
                    if let Some(slot) = acc.dev.iter_mut().find(|d| d.kind == kind) {
                        slot.bound = slot.bound.max(ub);
                    }
                }
                acc.t_bound = (
                    acc.t_bound.0.min(ib.tension.0),
                    acc.t_bound.1.max(ib.tension.1),
                );
                Ok(())
            }
        }
    }

    fn needs_refinement(&self, acc: &Acc, a: &Sample, b: &Sample, ib: &IntervalBounds) -> bool {
        let res = self.spec.angle_resolution;
        for (j, jb) in ib.dof.iter().enumerate() {
            let pi = self.joint_pair[j];
            if pi == NO_PAIR {
                continue;
            }
            let pr = &acc.pairs[pi];
            for d in 0..3 {
                let (lo, hi) = jb[d];
                let (llo, lhi) = self.limits[pi][d];
                let (va, vb) = (
                    a.pose.joint_angles[j].angles[d],
                    b.pose.joint_angles[j].angles[d],
                );
                // Undecided against a limit (the samples are inside, the bound is not).
                if (hi > lhi && va.max(vb) <= lhi) || (lo < llo && va.min(vb) >= llo) {
                    return true;
                }
                // Not resolved against the worst sample of this pair.
                if hi > pr[d].0.value + res || lo < pr[d].1.value - res {
                    return true;
                }
            }
        }
        for (j, rb) in ib.ranges.iter().enumerate() {
            let (Some(rb), Some(e)) = (rb, self.joint_range(j)) else {
                continue;
            };
            let limits = JointMeasure::of(&self.spec.joint_ranges[e]);
            let (Some((_, ma)), Some((_, mb))) = (acc.measures_at(a, j), acc.measures_at(b, j))
            else {
                continue;
            };
            for i in 0..2 {
                let Some((llo, lhi)) = limits[i].1 else {
                    continue;
                };
                let (lo, hi) = rb[i];
                let (va, vb) = (ma[i], mb[i]);
                if (hi > lhi && va.max(vb) <= lhi) || (lo < llo && va.min(vb) >= llo) {
                    return true;
                }
                let slot = &acc.ranges[e][i];
                if hi > slot.0.value + res || lo < slot.1.value - res {
                    return true;
                }
            }
        }
        let dres = self.spec.deviation_resolution;
        for (k, &ub) in ib.dev.iter().enumerate() {
            let kind = self.ride.pattern.kind_of(k);
            if let Some(slot) = acc.dev.iter().find(|d| d.kind == kind) {
                if ub > slot.sample_bound + dres {
                    return true;
                }
            }
        }
        // Undecided against the travel's ends: the samples are inside, the bound is not.
        if self.ride.family.has_travel() {
            let (tlo, thi) = self.ride.family.travel;
            let (ta, tb) = (a.pose.tension, b.pose.tension);
            if (ib.tension.1 > thi && ta.max(tb) <= thi)
                || (ib.tension.0 < tlo && ta.min(tb) >= tlo)
            {
                return true;
            }
        }
        let tres = self.spec.tension_resolution;
        ib.tension.1 > acc.t_max.0 + tres || ib.tension.0 < acc.t_min.0 - tres
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn circle(n: usize, r: f64) -> PointPathSpec {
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
    fn the_spline_interpolates_every_point_at_its_parameter() {
        for closed in [false, true] {
            for n in [2usize, 3, 4, 5, 9] {
                if closed && n < 3 {
                    continue;
                }
                let pts: Vec<V3> = (0..n)
                    .map(|i| {
                        let x = i as f64;
                        [x * 10.0, (x * 1.3).sin() * 7.0, (x * 0.7).cos() * 3.0]
                    })
                    .collect();
                let knots = chord_params(&pts, closed);
                let c = Curve::fit(&pts, knots.clone(), closed);
                for (i, p) in pts.iter().enumerate() {
                    let q = c.point(knots[i]);
                    assert!(dist(*p, q) < 1e-9, "n={n} closed={closed} i={i}");
                }
                if closed {
                    // The seam is C1: equal slopes from both sides.
                    let big_u = c.period();
                    let (_, d_end) = c.d1(big_u - 1e-9);
                    let (_, d_start) = c.d1(0.0);
                    assert!(dist(d_end, d_start) < 1e-6);
                }
            }
        }
    }

    #[test]
    fn lagrange_derivative_matches_a_cubic() {
        let x = [0.0, 1.0, 2.5, 4.0];
        let f = |t: f64| 2.0 + 0.5 * t - 0.3 * t * t + 0.1 * t * t * t;
        let df = |t: f64| 0.5 - 0.6 * t + 0.3 * t * t;
        let y: Vec<f64> = x.iter().map(|&t| f(t)).collect();
        assert!((lagrange_derivative_at_node(&x, &y, 0) - df(0.0)).abs() < 1e-12);
        assert!((lagrange_derivative_at_node(&x, &y, 3) - df(4.0)).abs() < 1e-12);
    }

    #[test]
    fn a_straight_open_route_has_exact_length() {
        let spec = PointPathSpec {
            points: vec![
                (0.0, 0.0, 0.0),
                (10.0, 0.0, 0.0),
                (25.0, 0.0, 0.0),
                (40.0, 0.0, 0.0),
            ],
            closed: false,
            up: PathUp::Fixed((0.0, 0.0, 1.0)),
        };
        let r = Route::from_point_path(&spec).unwrap();
        assert!((r.length() - 40.0).abs() < 1e-9);
        assert!(r.length_error_bound() < 1e-9);
        let p = r.point_at(17.0);
        assert!(dist(p, [17.0, 0.0, 0.0]) < 1e-9);
    }

    #[test]
    fn up_rate_bound_is_zero_for_a_fixed_up_and_finite_per_point() {
        let r = Route::from_point_path(&circle(16, 30.0)).unwrap();
        assert!(r.up.rate_bounds(r.curve.spans()).iter().all(|&m| m == 0.0));
        let mut spec = circle(16, 30.0);
        spec.up = PathUp::PerPoint(
            (0..16)
                .map(|i| {
                    let a = 0.3 * (i as f64 * 0.4).sin();
                    (a.sin(), 0.0, a.cos())
                })
                .collect(),
        );
        let r = Route::from_point_path(&spec).unwrap();
        assert!(r
            .up
            .rate_bounds(r.curve.spans())
            .iter()
            .all(|m| m.is_finite()));
    }

    #[test]
    fn tensioner_arcs_cover_only_spans_above_the_displacement_threshold() {
        let path = Route::from_point_path(&circle(24, 50.0)).unwrap();
        let tensioner = Tensioner::rigid(24, &[0], [1.0, 0.0, 0.0], (0.0, 1.0));
        let chain = ChainSpec {
            links: 24,
            pitch: 10.0,
            closed: false,
        };
        let ride =
            Ride::threading(&path, &tensioner, 0.0, chain, LinkPattern::uniform("link")).unwrap();
        assert!(ride.tensioner_arcs(0.0, 0.1).is_empty());
        let moved = ride.tensioner_arcs(1.0, 0.1);
        assert_eq!(moved.first().unwrap().0, 0.0);
        assert_eq!(moved.last().unwrap().1, path.length());
        assert!(moved.len() >= 2);
        for (i, &weight) in ride.w0.iter().enumerate() {
            let u = 0.5 * (path.curve.knots[i] + path.curve.knots[i + 1]);
            let center = path.arc_at_param(u);
            assert_eq!(
                moved.iter().any(|&(a, b)| a < center && center < b),
                weight > 0.1
            );
        }
    }

    #[test]
    fn range_max_wraps_round_a_loop() {
        let r = Route::from_point_path(&circle(8, 30.0)).unwrap();
        let vals: Vec<f64> = (0..8).map(|i| i as f64).collect();
        let big_u = r.param_length();
        let k = r.curve.knots[7];
        // From the last span across the seam into span 0.
        assert_eq!(r.curve.range_max(&vals, k + 0.1, big_u + 0.1), 7.0);
        assert_eq!(r.curve.range_max(&vals, 0.1, 0.2), 0.0);
        assert_eq!(r.curve.range_max(&vals, 0.0, 2.0 * big_u), 7.0);
    }

    /// A 12-link loop on a circle of radius 40 whose right half stretches along +x with the
    /// tensioner (weight cos⁺ of the angle): the closing travel oscillates with the phase.
    fn stretchy_ride_parts() -> (Route, Tensioner, ChainSpec) {
        let spec = circle(64, 40.0);
        let weights = spec
            .points
            .iter()
            .map(|&(x, _, _)| (x / 40.0).max(0.0))
            .collect();
        (
            Route::from_point_path(&spec).unwrap(),
            Tensioner {
                direction: [1.0, 0.0, 0.0],
                weights,
                travel: (-10.0, 10.0),
            },
            ChainSpec {
                links: 12,
                pitch: 20.0,
                closed: true,
            },
        )
    }

    #[test]
    fn a_tensioner_turning_point_inside_an_interval_is_bounded() {
        let (route, tens, chain) = stretchy_ride_parts();
        let ride = Ride::new(&route, &tens, chain, LinkPattern::uniform("l")).unwrap();
        let t_at = |ph: f64| ride.sample(ph, None).unwrap().pose.tension;
        // A local maximum of the closing travel t(φ).
        let step = 0.05;
        let ts: Vec<f64> = (0..=500).map(|i| t_at(i as f64 * step)).collect();
        let i_max = (40..460)
            .find(|&i| ts[i] > ts[i - 1] && ts[i] >= ts[i + 1])
            .expect("t(φ) turns somewhere in the first 25 mm");
        // Refine the peak (t is unimodal over the two grid cells around it).
        let (mut lo, mut hi) = ((i_max - 1) as f64 * step, (i_max + 1) as f64 * step);
        for _ in 0..40 {
            let (m1, m2) = (lo + (hi - lo) / 3.0, hi - (hi - lo) / 3.0);
            if t_at(m1) < t_at(m2) {
                lo = m1;
            } else {
                hi = m2;
            }
        }
        let peak = 0.5 * (lo + hi);
        // An interval straddling the turning point, both ends below the peak.
        let (pa, pb) = (peak - 0.08, peak + 0.07);
        let (a, b) = (
            ride.sample(pa, None).unwrap(),
            ride.sample(pb, None).unwrap(),
        );
        let (ta, tb) = (a.pose.tension, b.pose.tension);
        // Dense truth inside the interval.
        let dense: Vec<Sample> = (0..=150)
            .map(|i| {
                ride.sample(pa + (pb - pa) * i as f64 / 150.0, None)
                    .unwrap()
            })
            .collect();
        let t_max = dense
            .iter()
            .map(|s| s.pose.tension)
            .fold(f64::MIN, f64::max);
        let excursion = dense
            .iter()
            .map(|s| (s.pose.tension - ta).abs())
            .fold(0.0, f64::max);
        // The OLD certificate assumed t monotone inside: its tensioner travel term was
        // |t_b - t_a| and its envelope the samples' — both under-report here.
        assert!(
            excursion > (tb - ta).abs() + 2e-6,
            "excursion {excursion} vs |Δt| {}",
            (tb - ta).abs()
        );
        assert!(t_max > ta.max(tb) + 2e-6, "{t_max} vs {}", ta.max(tb));
        // The NEW enclosure bounds the total variation of t and of every joint parameter.
        let enc = ride.enclose(&a, &b).unwrap();
        assert!(
            enc.dt >= excursion,
            "D_t·h {} < excursion {excursion}",
            enc.dt
        );
        for j in 0..chain.links {
            let du = dense
                .iter()
                .map(|s| (s.us[j] - a.us[j]).abs())
                .fold(0.0, f64::max);
            assert!(du <= enc.du[j], "joint {j}: {du} > {}", enc.du[j]);
        }
        // ... and the interval's certified tensioner envelope and angle bounds hold.
        let spec = MotionSpec::full_circulation(0.0);
        let limits = vec![[(f64::NEG_INFINITY, f64::INFINITY); 3]];
        let joint_pair = vec![0; chain.links];
        let ctx = SweepCtx {
            ride: &ride,
            limits: &limits,
            joint_pair: &joint_pair,
            spec: &spec,
        };
        let ib = ctx.bounds(&a, &b).unwrap();
        assert!(ib.tension.1 >= t_max && ib.tension.0 <= ta.min(tb));
        for s in &dense {
            for (j, ja) in s.pose.joint_angles.iter().enumerate() {
                for (d, &v) in ja.angles.iter().enumerate() {
                    let (lo, hi) = ib.dof[j][d];
                    assert!(v >= lo - 1e-12 && v <= hi + 1e-12, "joint {j} dof {d}");
                }
            }
        }
    }

    /// W6b: on a flat circle every joint turns by `2π/N` about the links' common `up`:
    /// a ball whose joint `+Z` is that up reads it as TWIST (no tilt); a hinge whose `+X` is
    /// that up reads it as TURN (no off-axis bend) — certified, and a too-small range FAILs.
    #[test]
    fn joint_ranges_measure_the_relative_rotation_in_the_joint_frame() {
        let n = 12;
        let r = 50.0;
        let route = Route::from_point_path(&circle(48, r)).expect("route");
        let pitch = 2.0 * r * (std::f64::consts::PI / n as f64).sin();
        let chain = ChainSpec {
            links: n,
            pitch,
            closed: true,
        };
        let moved: Vec<usize> = (0..12).collect();
        let tens = Tensioner::rigid(48, &moved, [1.0, 0.0, 0.0], (-1.0, 1.0));
        let ride = Ride::new(&route, &tens, chain, LinkPattern::uniform("link")).expect("ride");
        let step = std::f64::consts::TAU / n as f64;
        let id = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        let ball = |twist: f64| JointRangeLimit {
            prev: 0,
            next: 0,
            prev_frame: id,
            next_frame: id,
            mover_next: true,
            range: crate::joint::JointRange::Ball { tilt: 0.2, twist },
            off_axis: 0.0,
        };
        let run = |lim: JointRangeLimit| {
            ride.simulate(&MotionSpec {
                span: MotionSpan::Window { end: pitch },
                joint_ranges: vec![lim],
                ..MotionSpec::full_circulation(0.0)
            })
            .expect("sweep")
        };
        let rep = run(ball(0.8));
        let rr = &rep.ranges[0];
        let (m0, tilt) = &rr.measures[0];
        let (m1, twist) = &rr.measures[1];
        assert_eq!((*m0, *m1), (JointMeasure::Tilt, JointMeasure::Twist));
        assert!(
            tilt.max.value < 1e-6 && tilt.verdict == Verdict::Pass,
            "{tilt:?}"
        );
        assert!((twist.max.value - step).abs() < 0.01, "{twist:?} vs {step}");
        assert!(twist.bound_max >= twist.max.value && twist.verdict == Verdict::Pass);
        assert_eq!(
            run(ball(0.4)).ranges[0].measures[1].1.verdict,
            Verdict::Fail
        );
        // A hinge whose +X is the links' up (joint axes: x = link z, y = link x, z = link y).
        let j = [[0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]];
        let hinge = JointRangeLimit {
            prev: 0,
            next: 0,
            prev_frame: j,
            next_frame: j,
            mover_next: true,
            range: crate::joint::JointRange::Hinge { lo: -1.0, hi: 1.0 },
            off_axis: 0.02,
        };
        let rep = run(hinge);
        let (m0, turn) = &rep.ranges[0].measures[0];
        let (m1, off) = &rep.ranges[0].measures[1];
        assert_eq!((*m0, *m1), (JointMeasure::Turn, JointMeasure::OffAxis));
        assert!((turn.max.value.abs() - step).abs() < 0.01, "{turn:?}");
        assert!(off.max.value < 1e-6, "{off:?}");
        assert_eq!(
            rep.verdict(),
            Verdict::Indeterminate,
            "a window is never complete"
        );
        assert!(rep.ranges[0]
            .measures
            .iter()
            .all(|(_, d)| d.verdict == Verdict::Pass));
        // A hinge whose axis lies IN the plane bends off-axis: beyond its play.
        let flat = JointRangeLimit {
            prev_frame: id,
            next_frame: id,
            ..hinge
        };
        let rep = run(flat);
        assert_eq!(rep.ranges[0].measures[1].1.verdict, Verdict::Fail);
    }

    /// W6b threading: the open chain is the chord walk on the route tensioned at the held
    /// travel — `links + 1` joints, every chord the pitch, nothing closed.
    #[test]
    fn a_threaded_open_chain_is_walked_on_the_held_route() {
        let (route, tens, mut chain) = stretchy_ride_parts();
        chain.closed = false;
        let ride = Ride::threading(&route, &tens, -5.0, chain, LinkPattern::uniform("l")).unwrap();
        assert!(ride.is_open() && ride.joint_count() == 13);
        let s = ride.sample(3.0, None).unwrap();
        assert_eq!((s.pose.joints.len(), s.pose.links.len()), (13, 12));
        assert_eq!(s.pose.tension, -5.0);
        let held = route.tensioned(&tens, -5.0).unwrap();
        assert!(dist(s.pose.joints[0].point, held.point_at_param(s.us[0])) < 1e-9);
        for k in 0..12 {
            let c = dist(s.pose.joints[k].point, s.pose.joints[k + 1].point);
            assert!((c - 20.0).abs() < 1e-6, "chord {k}: {c}");
            assert!(dist(s.pose.links[k].origin, s.pose.joints[k].point) < 1e-12);
        }
        // The travel must be inside the tensioner's; a closed chain is no thread.
        assert!(Ride::threading(&route, &tens, -11.0, chain, LinkPattern::uniform("l")).is_err());
        chain.closed = true;
        assert!(Ride::threading(&route, &tens, 0.0, chain, LinkPattern::uniform("l")).is_err());
    }

    /// The threading motion bounds are sound: every joint's travel and every link frame's
    /// turn over an interval stay inside [`Ride::motion_between`]'s bounds (dense truth).
    #[test]
    fn a_threaded_chains_motion_bounds_hold_between_samples() {
        let (route, tens, mut chain) = stretchy_ride_parts();
        chain.closed = false;
        let ride = Ride::threading(&route, &tens, 7.5, chain, LinkPattern::uniform("l")).unwrap();
        for (pa, mut pb) in [(0.0, 1.5), (20.0, 21.0), (61.0, 63.5)] {
            let a = ride.sample_at(pa, None).unwrap();
            // Halve the interval until it encloses (as the sweeps' partitions do).
            let m = loop {
                let b = ride.sample_at(pb, None).unwrap();
                if let Some(m) = ride.motion_between(&a, &b) {
                    break m;
                }
                pb = pa + 0.5 * (pb - pa);
                assert!(pb - pa > 1e-3, "[{pa}, {pb}] never encloses");
            };
            assert_eq!((m.travel.len(), m.turn.len(), m.tension), (13, 12, 0.0));
            let mut path = [0.0; 13];
            let mut prev = a.pose().clone();
            for i in 1..=200 {
                let s = ride
                    .sample_at(pa + (pb - pa) * i as f64 / 200.0, None)
                    .unwrap();
                let p = s.pose();
                for (j, pj) in path.iter_mut().enumerate() {
                    *pj += dist(p.joints[j].point, prev.joints[j].point);
                }
                for k in 0..12 {
                    let (la, lk) = (&a.pose().links[k], &p.links[k]);
                    let c = (dot(la.x, lk.x) + dot(la.y, lk.y) + dot(la.z, lk.z) - 1.0) / 2.0;
                    let angle = c.clamp(-1.0, 1.0).acos();
                    assert!(
                        angle <= m.turn[k] + 1e-9,
                        "link {k}: {angle} > {}",
                        m.turn[k]
                    );
                }
                prev = p.clone();
            }
            for (j, pj) in path.iter().enumerate() {
                assert!(
                    *pj <= m.travel[j] + 1e-9,
                    "joint {j}: {pj} > {}",
                    m.travel[j]
                );
            }
        }
    }

    /// The threading span: complete by definition, joint 0 (the free ends) never checked,
    /// the tensioner pinned; the span and the chain kind must agree.
    #[test]
    fn a_threading_window_is_complete_and_skips_the_free_ends() {
        let (route, tens, mut chain) = stretchy_ride_parts();
        let closed = Ride::new(&route, &tens, chain, LinkPattern::uniform("l")).unwrap();
        let thread = MotionSpec {
            span: MotionSpan::Thread { end: 30.0 },
            ..MotionSpec::full_circulation(0.0)
        };
        assert!(closed.simulate(&thread).is_err());
        chain.closed = false;
        let open = Ride::threading(&route, &tens, -2.0, chain, LinkPattern::uniform("l")).unwrap();
        assert!(open.simulate(&MotionSpec::full_circulation(0.0)).is_err());
        let rep = open.simulate(&thread).unwrap();
        assert!(rep.complete);
        assert_eq!((rep.tension.min, rep.tension.max), (-2.0, -2.0));
        assert_eq!(rep.verdict(), Verdict::Pass);
        // Every sampled joint extreme is at an inner joint (1 … 11).
        for p in &rep.pairs {
            for d in &p.dofs {
                assert!(d.max.index >= 1 && d.min.index >= 1, "{:?}", d.max);
            }
        }
    }
}
