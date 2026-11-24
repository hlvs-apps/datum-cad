//! RETAINED JOINTS (W5) — `ball_joint(...)` / `hinge_joint(...)` builders whose fits
//! are auto-calculated from the print process, and the PROOFS that the two printed
//! parts stay assembleable, cannot fall apart, and move freely over their operating
//! range.
//!
//! ## Why
//!
//! A ball that hangs on a neck in an OPEN cup simply slides out (the user's printed
//! chain fell apart). datum makes that impossible: the only way to leave a rotational
//! freedom between two printed parts is a joint generated here, and the joint carries
//! a spec into the IR that the proofs below check before anything is written.
//!
//! ## The joint frame
//!
//! Every joint is built in its JOINT FRAME: the origin is the joint centre (the ball
//! centre / a point on the hinge axis midway along the barrel), `+Z` is the OPENING
//! axis — the direction the moving feature is inserted along (reversed) and would be
//! pulled out along. The MOVER (ball + neck, pin + cheeks) attaches to its part on the
//! `+Z` side; the RECEIVER (socket, barrel / clip) attaches on the `-Z` side. A hinge
//! turns about the joint `+X` axis. The builders return the two features modelled in
//! that frame; the author places them with `move` / `rotate` and fuses them into the
//! parts. `joint(receiver_feature, mover_feature)` then joins the parts: it provides a
//! located interface on each placed feature (its mate frame is the placed joint frame)
//! and records a [`crate::ir::ConnectorKind::Ball`] / [`crate::ir::ConnectorKind::Hinge`]
//! connector, so the parts are positioned with their joint frames coincident (the
//! NEUTRAL pose) like every other located connector.
//!
//! ## Styles
//!
//!  - `keyed`: the moving feature has two FLATS and passes the receiver's SLOT only at
//!    an ASSEMBLY POSE outside the operating range (a ball twisted 90° about its neck,
//!    a pin turned 90° from the middle of its range); inside the range its full width
//!    is held by the slot. Pure geometry — no material. Retention is CONDITIONAL
//!    (decision D14): the escape pose is reported as a `W0720` warning.
//!  - `snap` / `snap_repeated`: a round feature passes the receiver's narrower opening
//!    by elastically spreading FINGERS (ring-segment cantilevers for a ball socket,
//!    rectangular-section jaws for a hinge clip). Sized against the material's
//!    permissible (RECOVERABLE) strain — assembled once (`snap`) or repeatedly
//!    (`snap_repeated`) — with the across-layer knockdown. Retention is unconditional.
//!
//! ## Fits (never a hard-coded mm)
//!
//! Every gap and size comes from the FDM settings ([`crate::process::FdmSettings`]):
//! the running clearance (cavity / bore over ball / pin, neck clearance), the
//! print-in-place clearance (gaps inside one part that must not fuse: finger slits,
//! finger-to-cup gap), the dimensional tolerance (worst-case stacking), the line width
//! (the retention margin is [`RETENTION_MARGIN_LINES`] extrusion lines on the width)
//! and the perimeter shell depth (the thinnest printable wall: fingers, lips). The
//! builder sizes with the DESIGN-level settings (`process fdm { … }`, read at
//! evaluation time); the proofs re-check with each part's RESOLVED settings and
//! material, so a part printed with a worse tolerance is caught.
//!
//! ## Proofs (worst-case tolerance stacking — every size at its worst within ±tol)
//!
//!  - ASSEMBLEABLE — keyed: at the assembly pose the moving feature's widest section
//!    passes the slot (feature at +tol, slot at −tol); snap: the finger strain while the
//!    feature passes is at most the permissible recoverable strain and the insertion
//!    force is at most [`MAX_INSERTION_FORCE_N`] (analytic, validated geometries only).
//!  - RETAINED — over the whole operating set the retaining width (feature at −tol)
//!    exceeds the opening (at +tol) by the margin; checked by LIPSCHITZ-BOUNDED adaptive
//!    sampling ([`certify_min`]) so a dip cannot hide between samples. Snap: the pull-out
//!    force is at least the required hold force.
//!  - FREE — no binding at worst-case tolerances and the neck clears the opening over
//!    the operating set (closed form); the bodies around the joint are checked against
//!    the kernel ([`kernel_free`]).
//!
//! Kernel cross-check (A6): with the real geometry, a straight pull along the opening
//! axis must be blocked by the receiver at the operating poses. Disagreement with the
//! analytic proof is an error — neither side is trusted silently.
//!
//! Every failing proof is a localized E-code naming the margin (actual vs required)
//! and a concrete fix; an unmeasurable one is an explicit INDETERMINATE (`W0721`).

use crate::assembly::Transform;
use crate::diag::Diagnostic;
use crate::discharge::Status;
use crate::ir::{Design, ShapeId};
use crate::material::Material;
use crate::process::FdmSettings;
use crate::span::Span;
use crate::units::Quantity;

// ---------------------------------------------------------------------------
// Constants (every one a documented engineering choice, not a fit dimension)
// ---------------------------------------------------------------------------

/// The retention margin on a WIDTH, in extrusion line widths: the retaining feature
/// must overhang the opening by at least this many lines in total (one line per side)
/// at worst-case tolerances — a lip narrower than one extrusion line does not print
/// reliably and bears nothing.
pub const RETENTION_MARGIN_LINES: f64 = 2.0;

/// The minimum neck diameter as a fraction of the ball diameter (a thinner neck snaps
/// off before the joint is useful).
pub const NECK_MIN_FRACTION: f64 = 0.3;

/// The largest neck the builder makes, as a fraction of the ball diameter.
pub const NECK_MAX_FRACTION: f64 = 0.6;

/// The target arc width of one ball-socket finger (mm, at its inner face). More,
/// narrower fingers are flatter ring segments (less bending strain for the same
/// deflection); fewer are stiffer. A layout rule, not a fit.
pub const FINGER_ARC_MM: f64 = 3.0;

/// The friction coefficient bound for the insertion-force UPPER bound (printed
/// PLA/PETG/ABS on themselves: 0.3–0.5) [estimated].
pub const MU_MAX: f64 = 0.5;

/// The lead-in angle of a snap hook (45° chamfer on the hook's top inner edge).
pub const LEAD_ANGLE_DEG: f64 = 45.0;

/// The secant-modulus factor for the pull-out-force LOWER bound: at the permissible
/// strain a thermoplastic's secant modulus is at least about half its Young's modulus
/// (Bayer snap-fit guide, secant-modulus curves) [estimated].
pub const SECANT_FACTOR: f64 = 0.5;

/// The largest insertion force a person assembles by hand (N) [estimated: a firm
/// thumb press]. A snap joint needing more is not "assembleable".
pub const MAX_INSERTION_FORCE_N: f64 = 50.0;

/// The default required pull-out force of a snap joint (N) when the builder is not
/// given one [estimated: a firm tug by hand, far above a small printed part's weight].
pub const DEFAULT_HOLD_N: f64 = 10.0;

/// The adaptive Lipschitz certifier's box budget per proof. More boxes than this
/// without a decision is INDETERMINATE (never a guess).
pub const CERTIFY_BUDGET: usize = 20_000;

// ---------------------------------------------------------------------------
// The spec carried into the IR
// ---------------------------------------------------------------------------

/// Ball (spherical) or hinge (revolute) joint.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum JointKind {
    /// A ball on a neck in a socket: tilt (any direction) + twist about the neck.
    Ball,
    /// A pin in a barrel / clip: rotation about the joint `+X` axis.
    Hinge,
}

impl JointKind {
    /// `ball` / `hinge`.
    pub fn name(self) -> &'static str {
        match self {
            JointKind::Ball => "ball",
            JointKind::Hinge => "hinge",
        }
    }

    /// The names of the (mover, receiver) features (`j.ball` / `j.socket`, …).
    pub fn feature_names(self) -> (&'static str, &'static str) {
        match self {
            JointKind::Ball => ("ball", "socket"),
            JointKind::Hinge => ("pin", "barrel"),
        }
    }
}

/// How the joint is retained (see the module docs).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum JointStyle {
    /// Flats + slot; passes only at an assembly pose outside the range (conditional).
    Keyed,
    /// Elastic fingers; `repeated` sizes for repeated assembly (lower strain).
    Snap {
        /// Sized and proven for repeated assembly (`snap_repeated`).
        repeated: bool,
    },
}

impl JointStyle {
    /// The style ident as written in source.
    pub fn ident(self) -> &'static str {
        match self {
            JointStyle::Keyed => "keyed",
            JointStyle::Snap { repeated: false } => "snap",
            JointStyle::Snap { repeated: true } => "snap_repeated",
        }
    }

    /// Parse a style ident (`keyed` / `snap` / `snap_repeated`).
    pub fn from_ident(s: &str) -> Option<JointStyle> {
        match s {
            "keyed" => Some(JointStyle::Keyed),
            "snap" => Some(JointStyle::Snap { repeated: false }),
            "snap_repeated" => Some(JointStyle::Snap { repeated: true }),
            _ => None,
        }
    }

    /// Whether this is a snap style.
    pub fn is_snap(self) -> bool {
        matches!(self, JointStyle::Snap { .. })
    }
}

/// The idents accepted as a joint style.
pub const STYLE_IDENTS: [&str; 3] = ["keyed", "snap", "snap_repeated"];

/// The OPERATING range of a joint (radians), relative to its neutral (placed) pose.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum JointRange {
    /// A ball: the neck tilts at most `tilt` from the socket axis in any direction,
    /// and twists at most `twist` either way about itself (`twist >= π` = unlimited).
    Ball {
        /// Maximum tilt (rad), `[0, π/2)`.
        tilt: f64,
        /// Maximum |twist| (rad), `[0, π]` (π = a full turn either way).
        twist: f64,
    },
    /// A hinge turns from `lo` to `hi` about the joint `+X` axis (`hi - lo <= 2π`).
    Hinge {
        /// Lower bound (rad).
        lo: f64,
        /// Upper bound (rad).
        hi: f64,
    },
}

impl JointRange {
    /// A short human rendering (`tilt ≤ 25°, twist ±30°` / `-30°..90°`).
    pub fn describe(&self) -> String {
        match *self {
            JointRange::Ball { tilt, twist } => {
                if twist >= std::f64::consts::PI - 1e-12 {
                    format!("tilt ≤ {}°, twist unlimited", deg(tilt))
                } else {
                    format!("tilt ≤ {}°, twist ±{}°", deg(tilt), deg(twist))
                }
            }
            JointRange::Hinge { lo, hi } => format!("{}°..{}°", deg(lo), deg(hi)),
        }
    }
}

/// The derived geometry of a joint (mm / rad), in the joint frame — what the builder
/// modelled and the proofs read. Every value derives from the spec + the sizing
/// settings; none is a free constant.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct JointDims {
    /// Nominal ball / pin diameter.
    pub d: f64,
    /// Cavity / bore diameter (`d + 2 × running_clearance`).
    pub cavity_d: f64,
    /// The opening the feature must not pass: keyed — the slot width; snap — the hook
    /// opening (diameter for a ball, jaw gap for a hinge clip).
    pub opening: f64,
    /// Keyed ball: the slot length (across the slot's long direction, joint `Y`).
    /// Hinge: the barrel / clip length along the hinge axis. Snap ball: 0.
    pub length: f64,
    /// Keyed: the width across the feature's flats (`d` for snap).
    pub flats: f64,
    /// Keyed hinge: the hinge angle at which the flats' normal is the joint `+Z`
    /// (the middle of the operating range). 0 otherwise.
    pub flat_angle: f64,
    /// Ball: the neck diameter. Hinge: 0.
    pub neck_d: f64,
    /// The `z` of the top of the retaining lip (the neck must clear the opening up to
    /// here over the tilt range).
    pub lip_top: f64,
    /// Snap: the `z` of the hook underside edge (where the feature bears on pull-out).
    pub hook_z: f64,
    /// The `z` of the mover's attachment plane (top of the neck / cheeks).
    pub mover_top: f64,
    /// The depth of the receiver feature's bottom face below the joint centre (> 0).
    pub receiver_bottom: f64,
    /// The receiver feature's outer width / diameter (across `Y`).
    pub receiver_width: f64,
    /// Hinge: the axial gap between the cheeks' inner faces. 0 for a ball.
    pub cheek_gap: f64,
    /// Snap: the number of fingers (ball) / jaws (hinge: 2). 0 for keyed.
    pub fingers: u32,
    /// Snap: finger / jaw thickness (radial).
    pub finger_t: f64,
    /// Snap: finger / jaw beam length (root to hook underside).
    pub finger_len: f64,
    /// Snap ball: finger inner radius (ring segment). Hinge: 0.
    pub finger_ri: f64,
    /// Snap ball: finger half-angle (rad, ring segment). Hinge: 0.
    pub finger_half_angle: f64,
    /// Snap hinge: jaw breadth (rectangular section, along the hinge axis). Ball: 0.
    pub finger_b: f64,
    /// Snap: the root plane `z` of the fingers / jaws.
    pub finger_root: f64,
    /// Snap: the slit / gap width between fingers and from the rigid seat.
    pub slit: f64,
    /// The design strain the snap fingers were sized for (0 for keyed).
    pub sized_strain: f64,
}

/// A retained joint's SPEC, carried in the IR ([`Design::joints`]): what the author
/// asked for, the settings it was sized with, the derived dimensions, and the two
/// feature shapes the builder made.
#[derive(Clone, Debug, PartialEq)]
pub struct JointSpec {
    /// Ball or hinge.
    pub kind: JointKind,
    /// Keyed or snap.
    pub style: JointStyle,
    /// The operating range.
    pub range: JointRange,
    /// The required pull-out force of a snap joint (N).
    pub hold: f64,
    /// The material a snap joint was sized for (`None` = the most demanding FDM
    /// filament, so any filament passes the strain proof at the sizing tolerances).
    pub sized_for: Option<&'static Material>,
    /// The DESIGN-level FDM settings the builder sized with.
    pub sizing: FdmSettings,
    /// The derived geometry.
    pub dims: JointDims,
    /// The mover feature (ball + neck / pin + cheeks), modelled in the joint frame.
    pub mover: ShapeId,
    /// The receiver feature (socket / barrel or clip), modelled in the joint frame.
    pub receiver: ShapeId,
    /// The builder call.
    pub span: Span,
}

impl JointSpec {
    /// A short human label: `ball/snap Ø10mm` / `hinge/keyed Ø5mm × 12mm`.
    pub fn label(&self) -> String {
        match self.kind {
            JointKind::Ball => format!(
                "{} {} Ø{}mm",
                self.kind.name(),
                self.style.ident(),
                num(self.dims.d)
            ),
            JointKind::Hinge => format!(
                "{} {} Ø{}mm × {}mm",
                self.kind.name(),
                self.style.ident(),
                num(self.dims.d),
                num(self.dims.length)
            ),
        }
    }
}

/// Which side of a joint a feature is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum JointSide {
    /// The moving feature (ball / pin) — the connector's SECOND operand.
    Mover,
    /// The receiving feature (socket / barrel) — the connector's FIRST operand.
    Receiver,
}

// ---------------------------------------------------------------------------
// Small helpers
// ---------------------------------------------------------------------------

/// Degrees, rounded for messages.
pub fn deg(rad: f64) -> String {
    num(rad.to_degrees())
}

/// A number rounded to 3 decimals, trailing zeros trimmed (`0.45`, `12`, `-3.5`).
pub fn num(v: f64) -> String {
    if !v.is_finite() {
        return format!("{v}");
    }
    let r = (v * 1000.0).round() / 1000.0;
    let r = if r == 0.0 { 0.0 } else { r };
    let s = format!("{r:.3}");
    let s = s.trim_end_matches('0').trim_end_matches('.');
    s.to_string()
}

/// A strain as a percentage (`0.652%`).
pub fn pct(v: f64) -> String {
    format!("{}%", num(v * 100.0))
}

/// The worst-case dimensional tolerance of a part (± on a printed SIZE): the larger
/// of the in-plane and vertical tolerances, since a joint's sizes run in both.
pub fn size_tolerance(s: &FdmSettings) -> f64 {
    s.xy_tolerance.value.max(s.z_tolerance.value)
}

/// The shell depth (perimeters × line width) — the thinnest printable wall.
pub fn shell(s: &FdmSettings) -> f64 {
    s.perimeters.value * s.line_width.value
}

/// The retention margin on a width (mm): [`RETENTION_MARGIN_LINES`] × line width.
pub fn retention_margin(s: &FdmSettings) -> f64 {
    RETENTION_MARGIN_LINES * s.line_width.value
}

/// Section properties of a RING-SEGMENT (annular sector) cantilever finger: inner
/// radius `ri`, outer `ro`, half-angle `th`, bending RADIALLY (about the tangential
/// centroidal axis). Returns `(I, c_max)`: the second moment about the centroidal axis
/// and the distance from it to the extreme fibre (the outer apex or the inner corners).
pub fn ring_segment(ri: f64, ro: f64, th: f64) -> (f64, f64) {
    let area = th * (ro * ro - ri * ri);
    let ybar = 2.0 * th.sin() * (ro.powi(3) - ri.powi(3)) / (3.0 * area);
    let i0 = (ro.powi(4) - ri.powi(4)) / 4.0 * (th + th.sin() * th.cos());
    let ic = i0 - area * ybar * ybar;
    let c = (ro - ybar).max(ybar - ri * th.cos());
    (ic, c)
}

/// Section properties `(I, c_max)` of a snap finger of thickness `t` (radial) for the
/// joint's validated geometry: a ring segment (ball socket) or a rectangle of breadth
/// `b` (hinge clip jaw).
fn finger_section(dims: &JointDims, kind: JointKind, t: f64, half_angle: f64) -> (f64, f64) {
    match kind {
        JointKind::Ball => ring_segment(dims.finger_ri, dims.finger_ri + t, half_angle),
        JointKind::Hinge => (dims.finger_b * t.powi(3) / 12.0, t / 2.0),
    }
}

/// The smallest permissible snap strain (across layers) over the FDM filaments for a
/// style — what a snap joint is sized for when no material is named, so every
/// filament passes the strain proof in any print orientation.
pub fn design_strain(style: JointStyle, material: Option<&'static Material>) -> Option<f64> {
    let repeated = matches!(style, JointStyle::Snap { repeated: true });
    match material {
        Some(m) => m.snap_strain(repeated, true).map(|q| q.value),
        None => crate::material::MATERIALS
            .iter()
            .filter(|m| m.fdm_filament())
            .filter_map(|m| m.snap_strain(repeated, true).map(|q| q.value))
            .fold(None, |acc: Option<f64>, v| {
                Some(acc.map_or(v, |a| a.min(v)))
            }),
    }
}

// ---------------------------------------------------------------------------
// Builder input + sizing
// ---------------------------------------------------------------------------

/// What the author wrote in `ball_joint(...)` / `hinge_joint(...)` (canonical units).
#[derive(Clone, Copy, Debug)]
pub struct JointRequest {
    /// Ball or hinge.
    pub kind: JointKind,
    /// Ball / pin diameter (mm).
    pub d: f64,
    /// Hinge barrel length (mm); ignored for a ball.
    pub width: f64,
    /// The operating range.
    pub range: JointRange,
    /// The style.
    pub style: JointStyle,
    /// The material a snap joint is sized for (optional).
    pub material: Option<&'static Material>,
    /// The required pull-out force (N, snap only; default [`DEFAULT_HOLD_N`]).
    pub hold: Option<f64>,
}

/// Why a joint cannot be built — `(code, message with the fix)`.
#[derive(Clone, Debug, PartialEq)]
pub struct JointBuildError {
    /// `E0720` (an argument out of range) or `E0722` (no feasible geometry).
    pub code: &'static str,
    /// The message, naming the offending value and the fix.
    pub message: String,
}

fn bad_arg(message: String) -> JointBuildError {
    JointBuildError {
        code: "E0720",
        message,
    }
}

fn infeasible(message: String) -> JointBuildError {
    JointBuildError {
        code: "E0722",
        message,
    }
}

/// Validate the request's arguments (E0720).
pub fn validate_request(r: &JointRequest) -> Result<(), JointBuildError> {
    if !(r.d.is_finite() && r.d > 0.0) {
        return Err(bad_arg(format!(
            "the {} diameter must be positive, found {}mm",
            r.kind.name(),
            num(r.d)
        )));
    }
    if r.kind == JointKind::Hinge && !(r.width.is_finite() && r.width > 0.0) {
        return Err(bad_arg(format!(
            "the hinge width (barrel length) must be positive, found {}mm",
            num(r.width)
        )));
    }
    match r.range {
        JointRange::Ball { tilt, twist } => {
            if !(tilt.is_finite() && (0.0..std::f64::consts::FRAC_PI_2).contains(&tilt)) {
                return Err(bad_arg(format!(
                    "the ball tilt must be in [0°, 90°), found {}°",
                    deg(tilt)
                )));
            }
            if !(twist.is_finite() && (0.0..=std::f64::consts::TAU + 1e-12).contains(&twist)) {
                return Err(bad_arg(format!(
                    "the ball twist must be in [0°, 360°] (the largest twist either way; 180° \
                     or more is unlimited), found {}°",
                    deg(twist)
                )));
            }
        }
        JointRange::Hinge { lo, hi } => {
            if !(lo.is_finite() && hi.is_finite() && lo < hi) {
                return Err(bad_arg(format!(
                    "the hinge range must be `lo < hi`, found {}°..{}°",
                    deg(lo),
                    deg(hi)
                )));
            }
            if hi - lo > std::f64::consts::TAU + 1e-12 {
                return Err(bad_arg(format!(
                    "the hinge range spans {}°, more than a full turn (360°)",
                    deg(hi - lo)
                )));
            }
        }
    }
    if r.style == JointStyle::Keyed && (r.material.is_some() || r.hold.is_some()) {
        return Err(bad_arg(
            "a keyed joint is sized by geometry alone; the material / hold-force arguments \
             apply to `snap` joints — drop them"
                .to_string(),
        ));
    }
    if let Some(m) = r.material {
        if !m.fdm_filament() {
            return Err(bad_arg(format!(
                "a snap joint is sized for an FDM filament (pla, petg, abs); `{}` is not one",
                m.ident
            )));
        }
    }
    if let Some(h) = r.hold {
        if !(h.is_finite() && h > 0.0) {
            return Err(bad_arg(format!(
                "the required hold (pull-out) force must be positive, found {}N",
                num(h)
            )));
        }
    }
    Ok(())
}

/// The neck diameter that clears an opening of half-width `half` (minus clearance and
/// tolerance) over a tilt `tilt`, with the lip reaching up to `z_top` — the inverse of
/// the free proof's neck check: `z tanθ + (n + tol)/(2 cosθ) <= half - tol/2 - rc`.
fn neck_for_tilt(half: f64, z_top: f64, tilt: f64, tol: f64, rc: f64) -> f64 {
    let z = z_top + tol / 2.0;
    2.0 * tilt.cos() * (half - tol / 2.0 - rc - z * tilt.tan()) - tol
}

/// SIZE a joint from the request and the design-level settings: every dimension of
/// both features. `E0722` when no printable geometry satisfies the request (with the
/// limiting value and the fix).
pub fn size_joint(r: &JointRequest, s: &FdmSettings) -> Result<JointDims, JointBuildError> {
    validate_request(r)?;
    let rc = s.running_clearance.value;
    let gpi = s.print_in_place_clearance.value;
    let tol = size_tolerance(s);
    let sd = shell(s);
    let lw = s.line_width.value;
    let m = retention_margin(s);
    let d = r.d;
    let rr = d / 2.0;
    let cavity_d = d + 2.0 * rc;
    let rcav = cavity_d / 2.0;
    let mut dims = JointDims {
        d,
        cavity_d,
        opening: 0.0,
        length: 0.0,
        flats: d,
        flat_angle: 0.0,
        neck_d: 0.0,
        lip_top: 0.0,
        hook_z: 0.0,
        mover_top: 0.0,
        receiver_bottom: 0.0,
        receiver_width: 0.0,
        cheek_gap: 0.0,
        fingers: 0,
        finger_t: 0.0,
        finger_len: 0.0,
        finger_ri: 0.0,
        finger_half_angle: 0.0,
        finger_b: 0.0,
        finger_root: 0.0,
        slit: 0.0,
        sized_strain: 0.0,
    };
    // The opening: the feature at −tol must exceed it at +tol by the margin.
    let opening = d - 2.0 * tol - m;
    if opening <= 2.0 * lw {
        return Err(infeasible(format!(
            "a Ø{}mm {} is too small for this process: the retaining opening would be {}mm \
             (Ø − 2 × tolerance {}mm − margin {}mm); use a {} of at least Ø{}mm or a finer \
             process (smaller `xy_tolerance` / `line_width`)",
            num(d),
            r.kind.name(),
            num(opening),
            num(tol),
            num(m),
            r.kind.name(),
            num(2.0 * tol + m + 2.0 * lw + 0.5)
        )));
    }
    dims.opening = opening;
    let tilt = match r.range {
        JointRange::Ball { tilt, .. } => tilt,
        JointRange::Hinge { .. } => 0.0,
    };
    match (r.kind, r.style) {
        (JointKind::Ball, JointStyle::Keyed) => {
            // Slot across X (width = opening), along Y (length passes the full ball).
            let flats = opening - 2.0 * tol - 2.0 * rc;
            let length = d + 2.0 * tol + 2.0 * rc;
            let t_h = (2.0 * sd).max(0.15 * d);
            let rh = rcav + t_h;
            let z_slot = (rcav * rcav - opening * opening / 4.0).max(0.0).sqrt();
            let z_top = z_slot + sd;
            let n_max = neck_for_tilt(opening / 2.0, z_top, tilt, tol, rc);
            let neck = n_max.min(NECK_MAX_FRACTION * d).min(flats);
            let n_min = (NECK_MIN_FRACTION * d).max(2.0 * sd);
            if neck < n_min {
                return Err(infeasible(tilt_message(r, neck, n_min, |t| {
                    neck_for_tilt(opening / 2.0, z_top, t, tol, rc)
                        .min(NECK_MAX_FRACTION * d)
                        .min(flats)
                        >= n_min
                })));
            }
            dims.flats = flats;
            dims.length = length;
            dims.neck_d = neck;
            dims.lip_top = z_top;
            dims.mover_top = z_top * tilt.cos() + rh * tilt.sin() + 2.0 * rc;
            dims.receiver_bottom = rcav + t_h;
            dims.receiver_width = 2.0 * rh;
        }
        (JointKind::Ball, JointStyle::Snap { .. }) => {
            let ro_hook = opening / 2.0;
            if ro_hook <= rr / std::f64::consts::SQRT_2 {
                return Err(infeasible(format!(
                    "the snap socket's hook opening (Ø{}mm) is too narrow for a Ø{}mm ball: the \
                     ball would bear on the hook face, not its edge (the validated model); use \
                     a larger ball or a finer process",
                    num(opening),
                    num(d)
                )));
            }
            let r_cup = rcav + sd;
            let r_i = r_cup + gpi;
            let t_f = sd;
            let r_o = r_i + t_f;
            let hook_z = (rcav * rcav - ro_hook * ro_hook).sqrt();
            let ch = 0.5 * sd;
            let z_top = hook_z + 1.5 * sd;
            // Fingers: an even count of ~FINGER_ARC_MM-wide ring segments.
            let mut n = ((std::f64::consts::TAU * r_i / FINGER_ARC_MM).floor() as u32).clamp(4, 16);
            n -= n % 2;
            let slit = (2.0 * gpi).max(lw);
            let half_angle = std::f64::consts::PI / n as f64 - (slit / 2.0) / r_o;
            if half_angle <= 0.0 {
                return Err(infeasible(format!(
                    "the snap socket's fingers would be thinner than their slits (Ø{}mm ball); \
                     use a larger ball",
                    num(d)
                )));
            }
            let eps = design_strain(r.style, r.material).ok_or_else(|| {
                infeasible("no permissible snap strain is tabulated for the sizing material".into())
            })?;
            // Worst case: deflection with the feature at +tol and the opening at −tol,
            // the finger at +tol thick and −tol short (the proof's values).
            let delta = ((d + tol) - (opening - tol)) / 2.0;
            let probe = JointDims {
                finger_ri: r_i,
                ..dims
            };
            let (_, c) = finger_section(&probe, JointKind::Ball, t_f + tol, half_angle);
            let len = (3.0 * delta * c / eps).sqrt() * 1.02 + tol;
            // The cup (rigid seat) needs its floor: the fingers root below it.
            let cup_floor = -(rcav + sd);
            let root = (hook_z - len).min(cup_floor);
            // The cup rim must not touch the hook's 45° underside (print-in-place gap).
            let z_cup = (hook_z + ro_hook - r_cup - std::f64::consts::SQRT_2 * gpi - 1e-3).min(0.0);
            if z_cup < -0.5 * rr {
                return Err(infeasible(format!(
                    "the snap socket's seat cannot hold a Ø{}mm ball below its hooks with a \
                     {}mm print-in-place gap; use a larger ball",
                    num(d),
                    num(gpi)
                )));
            }
            let n_max = neck_for_tilt(ro_hook, z_top, tilt, tol, rc);
            let neck = n_max.min(NECK_MAX_FRACTION * d);
            let n_min = (NECK_MIN_FRACTION * d).max(2.0 * sd);
            if neck < n_min {
                return Err(infeasible(tilt_message(r, neck, n_min, |t| {
                    neck_for_tilt(ro_hook, z_top, t, tol, rc).min(NECK_MAX_FRACTION * d) >= n_min
                })));
            }
            let _ = ch;
            dims.neck_d = neck;
            dims.lip_top = z_top;
            dims.hook_z = hook_z;
            dims.fingers = n;
            dims.finger_t = t_f;
            dims.finger_len = hook_z - root;
            dims.finger_ri = r_i;
            dims.finger_half_angle = half_angle;
            dims.finger_root = root;
            dims.slit = slit;
            dims.sized_strain = eps;
            dims.mover_top = z_top * tilt.cos() + r_o * tilt.sin() + 2.0 * rc;
            dims.receiver_bottom = -(root - 2.0 * sd);
            dims.receiver_width = 2.0 * r_o;
            // `z_cup` is recomputed by the geometry builder from the same inputs.
        }
        (JointKind::Hinge, JointStyle::Keyed) => {
            let (lo, hi) = match r.range {
                JointRange::Hinge { lo, hi } => (lo, hi),
                JointRange::Ball { .. } => (0.0, 0.0),
            };
            let flats = opening - 2.0 * tol - 2.0 * rc;
            let t_h = (2.0 * sd).max(0.2 * d);
            let dh = cavity_d + 2.0 * t_h;
            dims.flats = flats;
            dims.flat_angle = (lo + hi) / 2.0;
            dims.length = r.width;
            dims.lip_top = dh / 2.0;
            dims.cheek_gap = r.width + 2.0 * rc;
            dims.mover_top = dh / 2.0 + 2.0 * rc;
            dims.receiver_bottom = dh / 2.0 + t_h;
            dims.receiver_width = dh;
            if flats < 2.0 * lw {
                return Err(infeasible(format!(
                    "a Ø{}mm keyed pin would keep only {}mm across its flats; use a pin of at \
                     least Ø{}mm",
                    num(d),
                    num(flats),
                    num(d + 2.0 * lw - flats + 0.5)
                )));
            }
        }
        (JointKind::Hinge, JointStyle::Snap { .. }) => {
            let ro_hook = opening / 2.0;
            if ro_hook <= rr / std::f64::consts::SQRT_2 {
                return Err(infeasible(format!(
                    "the snap clip's jaw gap ({}mm) is too narrow for a Ø{}mm pin: the pin would \
                     bear on the hook face, not its edge (the validated model); use a larger pin \
                     or a finer process",
                    num(opening),
                    num(d)
                )));
            }
            let t_s = sd;
            let y_ji = rcav + t_s + gpi;
            let t_j = sd;
            let hook_z = (rcav * rcav - ro_hook * ro_hook).sqrt();
            let z_top = hook_z + 1.5 * sd;
            let eps = design_strain(r.style, r.material).ok_or_else(|| {
                infeasible("no permissible snap strain is tabulated for the sizing material".into())
            })?;
            let delta = ((d + tol) - (opening - tol)) / 2.0;
            let len = (1.5 * (t_j + tol) * delta / eps).sqrt() * 1.02 + tol;
            let cradle_floor = -(rcav + sd);
            let root = (hook_z - len).min(cradle_floor);
            let z_cradle =
                (hook_z + ro_hook - (rcav + t_s) - std::f64::consts::SQRT_2 * gpi - 1e-3).min(0.0);
            if z_cradle < -0.5 * rr {
                return Err(infeasible(format!(
                    "the snap clip's cradle cannot hold a Ø{}mm pin below its hooks with a {}mm \
                     print-in-place gap; use a larger pin",
                    num(d),
                    num(gpi)
                )));
            }
            dims.length = r.width;
            dims.lip_top = z_top;
            dims.hook_z = hook_z;
            dims.fingers = 2;
            dims.finger_t = t_j;
            dims.finger_len = hook_z - root;
            dims.finger_b = r.width;
            dims.finger_root = root;
            dims.slit = gpi;
            dims.sized_strain = eps;
            dims.cheek_gap = r.width + 2.0 * rc;
            let dh = 2.0 * (y_ji + t_j);
            // The mover's body plane clears the clip's hook corners at every angle.
            dims.mover_top = (dh / 2.0).hypot(z_top) + 2.0 * rc;
            dims.receiver_bottom = -(root - 2.0 * sd);
            dims.receiver_width = dh;
        }
    }
    Ok(dims)
}

/// The E0722 message when a ball's tilt leaves no printable neck: the largest tilt
/// that still works (found by bisection on `feasible`).
fn tilt_message(r: &JointRequest, neck: f64, n_min: f64, feasible: impl Fn(f64) -> bool) -> String {
    let tilt = match r.range {
        JointRange::Ball { tilt, .. } => tilt,
        JointRange::Hinge { .. } => 0.0,
    };
    let (mut lo, mut hi) = (0.0_f64, tilt);
    if !feasible(0.0) {
        return format!(
            "a Ø{}mm {} ball cannot be retained with any neck of at least Ø{}mm for this \
             process; use a larger ball",
            num(r.d),
            r.style.ident(),
            num(n_min)
        );
    }
    for _ in 0..60 {
        let mid = (lo + hi) / 2.0;
        if feasible(mid) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    format!(
        "a tilt of {}° leaves a Ø{}mm ball only a Ø{}mm neck (needs at least Ø{}mm): reduce the \
         tilt to at most {}° or use a larger ball",
        deg(tilt),
        num(r.d),
        num(neck.max(0.0)),
        num(n_min),
        num((lo.to_degrees() * 10.0).floor() / 10.0)
    )
}

// ---------------------------------------------------------------------------
// Geometry construction (IR nodes in the joint frame)
// ---------------------------------------------------------------------------

/// A tiny IR builder over [`crate::geom_stub`] so the feature construction reads like
/// the modelling it is. Every node carries the builder call's span.
struct Ir<'d> {
    design: &'d mut Design,
    span: Span,
    axis: Option<ShapeId>,
}

impl Ir<'_> {
    fn z_axis(&mut self) -> ShapeId {
        if let Some(a) = self.axis {
            return a;
        }
        let a = crate::geom_stub::datum_z(self.design, self.span);
        self.axis = Some(a);
        a
    }
    fn sphere(&mut self, d: f64) -> ShapeId {
        self.design.add_shape(
            crate::ir::ShapeKind::Sphere {
                diameter: Quantity::mm(d),
            },
            self.span,
            Vec::new(),
        )
    }
    /// A cylinder along `+Z` from `z = 0` to `h`.
    fn cyl(&mut self, d: f64, h: f64) -> ShapeId {
        let axis = self.z_axis();
        crate::geom_stub::cylinder(
            self.design,
            Quantity::mm(d),
            Quantity::mm(h),
            axis,
            self.span,
        )
    }
    /// A box `[x0, x1] × [y0, y1] × [z0, z1]`.
    fn boxed(&mut self, x: (f64, f64), y: (f64, f64), z: (f64, f64)) -> ShapeId {
        let b = crate::geom_stub::box3(
            self.design,
            Quantity::mm(x.1 - x.0),
            Quantity::mm(y.1 - y.0),
            Quantity::mm(z.1 - z.0),
            self.span,
        );
        self.mv(b, x.0, y.0, z.0)
    }
    fn mv(&mut self, s: ShapeId, dx: f64, dy: f64, dz: f64) -> ShapeId {
        crate::geom_stub::translate_shape(
            self.design,
            s,
            Quantity::mm(dx),
            Quantity::mm(dy),
            Quantity::mm(dz),
            self.span,
        )
    }
    fn rot(&mut self, s: ShapeId, axis: [f64; 3], angle: f64) -> ShapeId {
        crate::geom_stub::rotate_shape(
            self.design,
            s,
            Quantity::ratio(axis[0]),
            Quantity::ratio(axis[1]),
            Quantity::ratio(axis[2]),
            Quantity::rad(angle),
            self.span,
        )
    }
    fn cut(&mut self, a: ShapeId, b: ShapeId) -> ShapeId {
        crate::geom_stub::cut(self.design, a, b, self.span)
    }
    fn fuse(&mut self, parts: &[ShapeId]) -> ShapeId {
        if parts.len() == 1 {
            return parts[0];
        }
        crate::geom_stub::fuse(self.design, parts, self.span)
    }
    fn polygon(&mut self, pts: &[(f64, f64)]) -> crate::ir::ProfileId {
        crate::geom_stub::polygon_profile(
            self.design,
            pts.iter()
                .map(|&(x, y)| (Quantity::mm(x), Quantity::mm(y)))
                .collect(),
        )
    }
    /// Revolve an `(r, z)` polygon a full turn about `+Z` (frame at the origin).
    fn revolve(&mut self, pts: &[(f64, f64)]) -> ShapeId {
        let p = self.polygon(pts);
        self.design.add_shape(
            crate::ir::ShapeKind::RevolveProfile {
                profile: p,
                angle: Quantity::rad(std::f64::consts::TAU),
                axis_offset: Quantity::mm(0.0),
            },
            self.span,
            Vec::new(),
        )
    }
    /// A cylinder along `+X` of diameter `d` from `x0` to `x1`.
    fn cyl_x(&mut self, d: f64, x0: f64, x1: f64) -> ShapeId {
        let c = self.cyl(d, x1 - x0);
        // Rotate +Z onto +X (a quarter turn about +Y), then shift to x0.
        let r = self.rot(c, [0.0, 1.0, 0.0], std::f64::consts::FRAC_PI_2);
        self.mv(r, x0, 0.0, 0.0)
    }
    /// Extrude a `(y, z)` polygon along `+X` from `x0` to `x1`.
    fn extrude_x(&mut self, pts: &[(f64, f64)], x0: f64, x1: f64) -> ShapeId {
        let p = self.polygon(pts);
        let axis = self.z_axis();
        let e = crate::geom_stub::extrude(self.design, p, Quantity::mm(x1 - x0), axis, self.span);
        // The section's (x, y, z) become the joint's (y, z, x): a 120° turn about (1,1,1).
        let s3 = 1.0 / 3.0_f64.sqrt();
        let r = self.rot(e, [s3, s3, s3], 2.0 * std::f64::consts::PI / 3.0);
        self.mv(r, x0, 0.0, 0.0)
    }
}

/// Build both features of a sized joint as IR shapes in the joint frame. Returns
/// `(mover, receiver)`.
pub fn build_features(
    design: &mut Design,
    r: &JointRequest,
    s: &FdmSettings,
    dims: &JointDims,
    span: Span,
) -> (ShapeId, ShapeId) {
    let mut ir = Ir {
        design,
        span,
        axis: None,
    };
    let rc = s.running_clearance.value;
    let gpi = s.print_in_place_clearance.value;
    let sd = shell(s);
    let d = dims.d;
    let rr = d / 2.0;
    let rcav = dims.cavity_d / 2.0;
    match (r.kind, r.style) {
        (JointKind::Ball, JointStyle::Keyed) => {
            // Mover: ball + neck, two flats normal to Y (the full Ø stays across X).
            let ball = ir.sphere(d);
            let neck = ir.cyl(dims.neck_d, dims.mover_top);
            let body = ir.fuse(&[ball, neck]);
            let w = dims.flats / 2.0;
            let big = rr + 1.0;
            let fa = ir.boxed((-big, big), (w, big), (-big, big));
            let fb = ir.boxed((-big, big), (-big, -w), (-big, big));
            let flats = ir.fuse(&[fa, fb]);
            let mover = ir.cut(body, flats);
            // Receiver: housing with a spherical cavity and a slot across X.
            let t_h = dims.receiver_bottom - rcav;
            let rh = dims.receiver_width / 2.0;
            let housing = ir.revolve(&[
                (0.0, -dims.receiver_bottom),
                (rh, -dims.receiver_bottom),
                (rh, dims.lip_top),
                (0.0, dims.lip_top),
            ]);
            let _ = t_h;
            let cavity = ir.sphere(dims.cavity_d);
            let hollow = ir.cut(housing, cavity);
            let slot = ir.boxed(
                (-dims.opening / 2.0, dims.opening / 2.0),
                (-dims.length / 2.0, dims.length / 2.0),
                (0.0, dims.lip_top + 1.0),
            );
            let receiver = ir.cut(hollow, slot);
            (mover, receiver)
        }
        (JointKind::Ball, JointStyle::Snap { .. }) => {
            let ball = ir.sphere(d);
            let neck = ir.cyl(dims.neck_d, dims.mover_top);
            let mover = ir.fuse(&[ball, neck]);
            // Receiver: base disc + rigid cup (seat) + slit fingers with 45° hooks.
            let ro_hook = dims.opening / 2.0;
            let r_cup = rcav + sd;
            let r_i = dims.finger_ri;
            let r_o = r_i + dims.finger_t;
            let ch = 0.5 * sd;
            let z_top = dims.lip_top;
            let z_h = dims.hook_z;
            let z_u = z_h - (r_i - ro_hook);
            let root = dims.finger_root;
            let z_bb = -dims.receiver_bottom;
            let z_cup = (z_h + ro_hook - r_cup - std::f64::consts::SQRT_2 * gpi - 1e-3).min(0.0);
            let body = ir.revolve(&[
                (0.0, z_bb),
                (r_o, z_bb),
                (r_o, z_top),
                (ro_hook + ch, z_top),
                (ro_hook, z_top - ch),
                (ro_hook, z_h),
                (r_i, z_u),
                (r_i, root),
                (r_cup, root),
                (r_cup, z_cup),
                (0.0, z_cup),
            ]);
            let cavity = ir.sphere(dims.cavity_d);
            let hollow = ir.cut(body, cavity);
            // Slits: through the finger wall below the cup rim, through everything
            // (hooks included) above it.
            let w = dims.slit / 2.0;
            let mut slits = Vec::new();
            for k in 0..dims.fingers {
                let a = ir.boxed((-w, w), (r_cup + gpi / 2.0, r_o + 1.0), (root, z_top + 1.0));
                let b = ir.boxed((-w, w), (0.0, r_o + 1.0), (z_cup + gpi / 2.0, z_top + 1.0));
                let ab = ir.fuse(&[a, b]);
                let ang = std::f64::consts::TAU * k as f64 / dims.fingers as f64;
                let placed = if k == 0 {
                    ab
                } else {
                    ir.rot(ab, [0.0, 0.0, 1.0], ang)
                };
                slits.push(placed);
            }
            let tool = ir.fuse(&slits);
            let receiver = ir.cut(hollow, tool);
            (mover, receiver)
        }
        (JointKind::Hinge, style) => {
            let w = dims.length;
            let t_ch = (2.0 * sd).max(0.25 * d);
            let half_gap = dims.cheek_gap / 2.0;
            let x_out = half_gap + t_ch;
            // Mover: pin through both cheeks (flats for keyed), cheeks up to mover_top.
            let pin_round = ir.cyl_x(d, -x_out, x_out);
            let pin = if style == JointStyle::Keyed {
                let wf = dims.flats / 2.0;
                let big = rr + 1.0;
                let fa = ir.boxed((-x_out - 1.0, x_out + 1.0), (-big, big), (wf, big));
                let fb = ir.boxed((-x_out - 1.0, x_out + 1.0), (-big, big), (-big, -wf));
                let f = ir.fuse(&[fa, fb]);
                // Flats' normal = Rx(-flat_angle)·Z, so at the range middle it is +Z.
                let f = if dims.flat_angle == 0.0 {
                    f
                } else {
                    ir.rot(f, [1.0, 0.0, 0.0], -dims.flat_angle)
                };
                ir.cut(pin_round, f)
            } else {
                pin_round
            };
            let r_ch = dims.receiver_width / 2.0;
            let mut parts = vec![pin];
            for side in [1.0_f64, -1.0] {
                let (x0, x1) = if side > 0.0 {
                    (half_gap, x_out)
                } else {
                    (-x_out, -half_gap)
                };
                let disc = ir.cyl_x(2.0 * r_ch, x0, x1);
                let arm = ir.boxed((x0, x1), (-r_ch, r_ch), (0.0, dims.mover_top));
                parts.push(disc);
                parts.push(arm);
            }
            let mover = ir.fuse(&parts);
            let receiver = if style == JointStyle::Keyed {
                let dh = dims.receiver_width;
                let barrel = ir.cyl_x(dh, -w / 2.0, w / 2.0);
                let foot = ir.boxed(
                    (-w / 2.0, w / 2.0),
                    (-dh / 2.0, dh / 2.0),
                    (-dims.receiver_bottom, 0.0),
                );
                let body = ir.fuse(&[barrel, foot]);
                let bore = ir.cyl_x(dims.cavity_d, -w / 2.0 - 1.0, w / 2.0 + 1.0);
                let hollow = ir.cut(body, bore);
                let slot = ir.boxed(
                    (-w / 2.0 - 1.0, w / 2.0 + 1.0),
                    (-dims.opening / 2.0, dims.opening / 2.0),
                    (0.0, dh / 2.0 + 1.0),
                );
                ir.cut(hollow, slot)
            } else {
                let ro_hook = dims.opening / 2.0;
                let y_c = rcav + sd;
                let y_ji = y_c + gpi;
                let y_jo = y_ji + dims.finger_t;
                let ch = 0.5 * sd;
                let z_top = dims.lip_top;
                let z_h = dims.hook_z;
                let z_u = z_h - (y_ji - ro_hook);
                let root = dims.finger_root;
                let z_bb = -dims.receiver_bottom;
                let z_cr = (z_h + ro_hook - y_c - std::f64::consts::SQRT_2 * gpi - 1e-3).min(0.0);
                let section = [
                    (-y_jo, z_bb),
                    (y_jo, z_bb),
                    (y_jo, z_top),
                    (ro_hook + ch, z_top),
                    (ro_hook, z_top - ch),
                    (ro_hook, z_h),
                    (y_ji, z_u),
                    (y_ji, root),
                    (y_c, root),
                    (y_c, z_cr),
                    (-y_c, z_cr),
                    (-y_c, root),
                    (-y_ji, root),
                    (-y_ji, z_u),
                    (-ro_hook, z_h),
                    (-ro_hook, z_top - ch),
                    (-ro_hook - ch, z_top),
                    (-y_jo, z_top),
                ];
                let clip = ir.extrude_x(&section, -w / 2.0, w / 2.0);
                let bore = ir.cyl_x(dims.cavity_d, -w / 2.0 - 1.0, w / 2.0 + 1.0);
                ir.cut(clip, bore)
            };
            let _ = rc;
            (mover, receiver)
        }
    }
}

/// The transform carrying the JOINT frame of `base` (a builder's feature) into the
/// modelling coordinates of `placed` (the same feature after the author's
/// `move`/`rotate`s): `construction_frame(placed) ∘ construction_frame(base)⁻¹`.
pub fn placed_joint_frame(
    design: &Design,
    base: ShapeId,
    placed: ShapeId,
) -> Result<Transform, String> {
    let f_base = crate::history::construction_frame(design, base)?;
    let f_placed = crate::history::construction_frame(design, placed)?;
    Ok(Transform::from_frame(&f_placed).compose(&Transform::from_frame(&f_base).inverse()))
}

/// Trace a joint() operand back to the builder feature it was placed from, through
/// `move` / `rotate` only. `Some((joint, side))` when it is one.
pub fn trace_feature(design: &Design, shape: ShapeId) -> Option<(usize, JointSide)> {
    let mut cur = shape;
    for _ in 0..=design.shapes.len() {
        for (k, j) in design.joints.iter().enumerate() {
            if j.mover == cur {
                return Some((k, JointSide::Mover));
            }
            if j.receiver == cur {
                return Some((k, JointSide::Receiver));
            }
        }
        let s = design.shapes.get(cur.0)?;
        match s.kind {
            crate::ir::ShapeKind::Translate { .. } | crate::ir::ShapeKind::Rotate { .. } => {
                cur = *s.inputs.first()?;
            }
            _ => return None,
        }
    }
    None
}

/// Build a diagnostic with `code` at `span` (error severity).
pub fn error(code: &str, message: impl Into<String>, span: Span) -> Diagnostic {
    Diagnostic::error(message, span).with_code(code)
}

/// The lattice join used across the proofs: any Fail is Fail, else any
/// Indeterminate is Indeterminate, else Pass.
pub fn worst(a: Status, b: Status) -> Status {
    match (a, b) {
        (Status::Fail, _) | (_, Status::Fail) => Status::Fail,
        (Status::Indeterminate, _) | (_, Status::Indeterminate) => Status::Indeterminate,
        _ => Status::Pass,
    }
}

/// The assembly-instruction text for joining `who` and `onto` through `spec`.
pub fn assembly_step_text(spec: &JointSpec, who: &str, onto: &str) -> String {
    let (m, r) = spec.kind.feature_names();
    match (spec.kind, spec.style) {
        (JointKind::Ball, JointStyle::Keyed) => format!(
            "Join {who} and {onto} at their keyed ball joint: twist the ball 90° about its neck \
             so its flats line up with the socket's slot, push it in, then turn it back into its \
             range (it comes apart only at that twist)."
        ),
        (JointKind::Hinge, JointStyle::Keyed) => format!(
            "Join {who} and {onto} at their keyed hinge: turn the {m} to {}° so its flats line \
             up with the {r}'s slot, push it in, then turn it back into its {} range (it comes \
             apart only at that angle).",
            deg(keyed_hinge_assembly_angle(spec)),
            spec.range.describe()
        ),
        (_, JointStyle::Snap { .. }) => format!(
            "Snap {who} and {onto} together: press the {m} straight into the {r} until its \
             fingers spring back over it ({} {}).",
            spec.kind.name(),
            spec.style.ident()
        ),
    }
}

/// The hinge angle a keyed pin is assembled at: the flats' normal across the slot,
/// 90° from the middle of the range — on the side nearer to the neutral pose.
pub fn keyed_hinge_assembly_angle(spec: &JointSpec) -> f64 {
    let c = spec.dims.flat_angle;
    let a = c + std::f64::consts::FRAC_PI_2;
    let b = c - std::f64::consts::FRAC_PI_2;
    if a.abs() <= b.abs() {
        a
    } else {
        b
    }
}

// ---------------------------------------------------------------------------
// The Lipschitz-bounded certifier (sound adaptive sampling)
// ---------------------------------------------------------------------------

/// The verdict of [`certify_min`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Certified {
    /// Every point of the box is PROVEN `>= threshold`: `lower_bound` is the proven
    /// minimum (sample − Lipschitz slack), `worst` the smallest SAMPLED value and `at`
    /// where it was sampled.
    Pass {
        /// The proven lower bound of the minimum (`>= threshold`).
        lower_bound: f64,
        /// The smallest value actually sampled.
        worst: f64,
        /// Where `worst` was sampled.
        at: [f64; 3],
    },
    /// A sampled point is below the threshold — a concrete counterexample.
    Fail {
        /// The value there.
        value: f64,
        /// The point.
        at: [f64; 3],
    },
    /// The budget ran out before every box was decided (never a guess).
    Indeterminate {
        /// The smallest value sampled so far.
        worst: f64,
        /// How many boxes were evaluated.
        evaluated: usize,
    },
}

/// PROVE `f >= threshold` over the box `[lo, hi]` (up to 3 parameters) by adaptive,
/// Lipschitz-bounded sampling: `f` changes by at most `lipschitz × ρ` between a box
/// centre and any point of the box, where `ρ = radius(half_widths, centre)` bounds the
/// (pose) distance. A box whose centre value minus that slack clears the threshold is
/// proven; a centre below it is a counterexample (`Fail`); otherwise the box is split in
/// two along the parameter whose halving shrinks `ρ` most. Sound by construction — a
/// thin dip cannot slip between samples, because a box is only accepted when its slack
/// says no dip below the threshold can exist inside it. Deterministic (fixed split
/// order, a LIFO stack); bounded by `budget` box evaluations (then `Indeterminate`).
pub fn certify_min(
    lo: [f64; 3],
    hi: [f64; 3],
    threshold: f64,
    lipschitz: f64,
    radius: impl Fn(&[f64; 3], &[f64; 3]) -> f64,
    mut f: impl FnMut(&[f64; 3]) -> f64,
    budget: usize,
) -> Certified {
    let mut stack: Vec<([f64; 3], [f64; 3])> = vec![(lo, hi)];
    let mut evaluated = 0usize;
    let mut lower = f64::INFINITY;
    let mut worst = f64::INFINITY;
    let mut worst_at = lo;
    while let Some((a, b)) = stack.pop() {
        if evaluated >= budget {
            return Certified::Indeterminate { worst, evaluated };
        }
        evaluated += 1;
        let c = [
            (a[0] + b[0]) / 2.0,
            (a[1] + b[1]) / 2.0,
            (a[2] + b[2]) / 2.0,
        ];
        let h = [
            (b[0] - a[0]) / 2.0,
            (b[1] - a[1]) / 2.0,
            (b[2] - a[2]) / 2.0,
        ];
        let v = f(&c);
        if !v.is_finite() {
            return Certified::Indeterminate { worst, evaluated };
        }
        if v < worst {
            worst = v;
            worst_at = c;
        }
        if v < threshold {
            return Certified::Fail { value: v, at: c };
        }
        let rho = radius(&h, &c);
        let slack = lipschitz * rho;
        if v - slack >= threshold {
            lower = lower.min(v - slack);
            continue;
        }
        // Split along the parameter whose halving shrinks the radius most.
        let mut best = 0usize;
        let mut best_r = f64::INFINITY;
        for k in 0..3 {
            if h[k] <= 0.0 {
                continue;
            }
            let mut hh = h;
            hh[k] /= 2.0;
            let r = radius(&hh, &c);
            if r < best_r {
                best_r = r;
                best = k;
            }
        }
        if !best_r.is_finite() {
            // A zero-size box that is still undecided: nothing left to refine.
            return Certified::Indeterminate { worst, evaluated };
        }
        let mut b1 = b;
        b1[best] = c[best];
        let mut a2 = a;
        a2[best] = c[best];
        // Push the upper half first so the lower half is examined first.
        stack.push((a2, b));
        stack.push((a, b1));
    }
    Certified::Pass {
        lower_bound: if lower.is_finite() { lower } else { worst },
        worst,
        at: worst_at,
    }
}

/// The ball operating set's pose bound: parameters `(tilt φ, tilt direction ψ, twist
/// τ)`, pose `swing(φ, ψ) · Rz(τ)`. From the box centre to any point the rotation angle
/// is at most `hφ + φmax·hψ + hτ` (the exponential map is 1-Lipschitz on SO(3), the
/// bi-invariant metric splits swing and twist).
pub fn ball_pose_radius(h: &[f64; 3], c: &[f64; 3]) -> f64 {
    let phi_max = c[0] + h[0];
    h[0] + phi_max * h[1] + h[2]
}

/// The rotation matrix (row-major) of a ball pose `swing(φ, ψ) · Rz(τ)`: twist about
/// the mover's own axis, then tilt by `φ` toward the direction `ψ` in the XY plane.
pub fn ball_pose(phi: f64, psi: f64, tau: f64) -> [[f64; 3]; 3] {
    let swing = Transform::rotation(-psi.sin(), psi.cos(), 0.0, phi)
        .unwrap_or(Transform::IDENTITY)
        .rot;
    let twist = Transform::rotation(0.0, 0.0, 1.0, tau)
        .unwrap_or(Transform::IDENTITY)
        .rot;
    matmul(&swing, &twist)
}

fn matmul(a: &[[f64; 3]; 3], b: &[[f64; 3]; 3]) -> [[f64; 3]; 3] {
    let mut m = [[0.0; 3]; 3];
    for (i, row) in m.iter_mut().enumerate() {
        for (j, cell) in row.iter_mut().enumerate() {
            *cell = (0..3).map(|k| a[i][k] * b[k][j]).sum();
        }
    }
    m
}

/// The width across a unit direction `u` of a ball of diameter `d` with two flats
/// `w` apart whose normal is `n` (support function of a sphere ∩ slab, both sides).
pub fn flatted_width(d: f64, w: f64, n: [f64; 3], u: [f64; 3]) -> f64 {
    let r = d / 2.0;
    let cos_a = (n[0] * u[0] + n[1] * u[1] + n[2] * u[2]).abs().min(1.0);
    let cos_b = (w / d).clamp(0.0, 1.0);
    if cos_a <= cos_b {
        return d;
    }
    let a = cos_a.acos();
    let b = cos_b.acos();
    2.0 * r * (a - b).cos()
}

// ---------------------------------------------------------------------------
// The joint sites of a design + the analytic proofs
// ---------------------------------------------------------------------------

/// One `joint(...)` connector as the proofs see it: the spec, the two parts and their
/// RESOLVED manufacturing, and the joint axis in the receiver part's modelling frame
/// (whose `+Z` is the build direction).
#[derive(Clone, Debug)]
pub struct JointSite {
    /// Index into [`Design::connectors`].
    pub connector: usize,
    /// Index into [`Design::joints`].
    pub joint: usize,
    /// The receiver member (index into the assembly graph), if the joint is in it.
    pub receiver: Option<usize>,
    /// The mover member, if the joint is in the assembly graph.
    pub mover: Option<usize>,
    /// Display names `(receiver, mover)`.
    pub names: (String, String),
    /// The receiver part's resolved manufacturing.
    pub receiver_mfg: crate::ir::PartManufacturing,
    /// The mover part's resolved manufacturing.
    pub mover_mfg: crate::ir::PartManufacturing,
    /// The joint `+Z` (opening / finger axis) in the receiver part's frame, if derivable.
    pub receiver_axis: Option<[f64; 3]>,
    /// The `joint(...)` call.
    pub span: Span,
}

/// Every `joint(...)` connector of the design, in connector order, resolved against the
/// assembly graph (its members, names and manufacturing).
pub fn joint_sites(design: &Design, graph: &crate::assembly::AssemblyGraph) -> Vec<JointSite> {
    let resolver = design.manufacturing_resolver();
    let names = crate::assembly::member_display_names(design, graph);
    let mut out = Vec::new();
    for (ci, conn) in design.connectors.iter().enumerate() {
        let Some(k) = conn.kind.joint() else { continue };
        let edge = graph.edges.iter().find(|e| e.connector == ci);
        // The connector was built receiver-first: interface `a` is the receiver's.
        let (recv, mov) = match edge {
            Some(e) => {
                let a_iface_owner = crate::assembly::interface_owner(design, conn.a);
                if a_iface_owner == Some(e.b) {
                    (Some(e.b), Some(e.a))
                } else {
                    (Some(e.a), Some(e.b))
                }
            }
            None => (None, None),
        };
        let shape_of = |m: Option<usize>, iface: usize| -> ShapeId {
            m.and_then(|m| graph.parts.get(m).map(|p| p.shape))
                .or_else(|| design.interfaces.get(iface).map(|i| i.face.shape))
                .unwrap_or(ShapeId(0))
        };
        let rs = shape_of(recv, conn.a);
        let ms = shape_of(mov, conn.b);
        let name = |m: Option<usize>, fallback: &str| -> String {
            m.and_then(|m| names.get(m).cloned())
                .unwrap_or_else(|| fallback.to_string())
        };
        let receiver_axis = crate::assembly::interface_member_frame(design, conn.a, rs)
            .ok()
            .flatten()
            .map(|t| t.z_axis());
        out.push(JointSite {
            connector: ci,
            joint: k,
            receiver: recv,
            mover: mov,
            names: (
                name(recv, "the receiving part"),
                name(mov, "the moving part"),
            ),
            receiver_mfg: resolver.part(rs),
            mover_mfg: resolver.part(ms),
            receiver_axis,
            span: conn.span,
        });
    }
    out
}

/// One proof's verdict with its human detail (the margin, actual vs required) and —
/// for a FAIL — the E-code and the fix.
#[derive(Clone, Debug, PartialEq)]
pub struct ProofLine {
    /// Pass / Fail / Indeterminate.
    pub status: Status,
    /// The margin in mm (or the relevant unit), when one was measured.
    pub margin: Option<f64>,
    /// What was shown (`overlap 0.45mm ≥ 0.45mm needed …`).
    pub detail: String,
    /// The E-code of a FAIL (`""` otherwise).
    pub code: &'static str,
    /// The concrete fix of a FAIL / the remedy of an INDETERMINATE.
    pub fix: String,
}

impl ProofLine {
    fn pass(margin: Option<f64>, detail: String) -> ProofLine {
        ProofLine {
            status: Status::Pass,
            margin,
            detail,
            code: "",
            fix: String::new(),
        }
    }
    fn fail(code: &'static str, margin: Option<f64>, detail: String, fix: String) -> ProofLine {
        ProofLine {
            status: Status::Fail,
            margin,
            detail,
            code,
            fix,
        }
    }
    fn indeterminate(detail: String, fix: String) -> ProofLine {
        ProofLine {
            status: Status::Indeterminate,
            margin: None,
            detail,
            code: "W0721",
            fix,
        }
    }
    fn not_run(why: &str) -> ProofLine {
        ProofLine::indeterminate(format!("not run: {why}"), String::new())
    }
}

/// The keyed joint's ESCAPE (D14): where it comes apart and how far that is beyond the
/// operating range.
#[derive(Clone, Debug, PartialEq)]
pub struct Escape {
    /// The escape pose in words (`twisted 90° about the neck`, `turned to 120°`).
    pub pose: String,
    /// Where retention is lost (`beyond ±58.9° twist`).
    pub lost: String,
    /// The angular distance (rad) from the operating range to the loss of retention.
    pub distance: f64,
}

/// The analytic proofs of one joint.
#[derive(Clone, Debug, PartialEq)]
pub struct AnalyticProof {
    /// A setup problem that stops the proofs (no FDM settings, no material): its
    /// FAIL / INDETERMINATE line; `None` when the proofs ran.
    pub setup: Option<ProofLine>,
    /// Assembleable.
    pub assembleable: ProofLine,
    /// Retained (geometry; snap also the pull-out force).
    pub retained: ProofLine,
    /// Free (no binding; neck clears the opening).
    pub free: ProofLine,
    /// Keyed: the conditional-retention escape (`None` for snap).
    pub escape: Option<Escape>,
}

impl AnalyticProof {
    /// The joined status of every line (setup included).
    pub fn status(&self) -> Status {
        let mut s = Status::Pass;
        if let Some(l) = &self.setup {
            s = worst(s, l.status);
        }
        for l in [&self.assembleable, &self.retained, &self.free] {
            s = worst(s, l.status);
        }
        s
    }
}

/// The worst-case numbers a proof works with: each part's size tolerance and the
/// receiver's retention margin.
struct Tol {
    /// Mover size tolerance (±, on a size).
    tm: f64,
    /// Receiver size tolerance.
    tr: f64,
    /// Required retention margin on the width (receiver's line width).
    m: f64,
}

/// RUN the analytic proofs of `spec` at `site` (see the module docs).
pub fn prove_analytic(spec: &JointSpec, site: &JointSite) -> AnalyticProof {
    let (rname, mname) = (&site.names.0, &site.names.1);
    let blank = |why: &str| AnalyticProof {
        setup: None,
        assembleable: ProofLine::not_run(why),
        retained: ProofLine::not_run(why),
        free: ProofLine::not_run(why),
        escape: None,
    };
    // Both parts must resolve FDM settings: the fits come from them.
    let (Some(rs), Some(ms)) = (site.receiver_mfg.fdm, site.mover_mfg.fdm) else {
        let who = if site.receiver_mfg.fdm.is_none() {
            rname
        } else {
            mname
        };
        let mut p = blank("no FDM settings");
        p.setup = Some(ProofLine::fail(
            "E0725",
            None,
            format!(
                "the {} joint's part `{who}` has no FDM process, so its fits cannot be \
                 checked (joints are sized from the FDM settings)",
                spec.kind.name()
            ),
            "declare `process fdm;` (optionally with settings) as the first statement of `fn \
             main`, or give the part `part.process = fdm;`"
                .to_string(),
        ));
        return p;
    };
    let tol = Tol {
        tm: size_tolerance(&ms),
        tr: size_tolerance(&rs),
        m: retention_margin(&rs),
    };
    let mut escape = None;
    let free = prove_free(spec, &tol);
    let (assembleable, retained, setup) = match spec.style {
        JointStyle::Keyed => {
            let (a, r, e) = prove_keyed(spec, &tol, rname, mname);
            escape = e;
            (a, r, None)
        }
        JointStyle::Snap { repeated } => {
            // The fingers are the receiver's: its material must be known.
            let Some(mat) = site.receiver_mfg.material else {
                let mut p = blank("no material");
                p.setup = Some(ProofLine::fail(
                    "E0726",
                    None,
                    format!(
                        "the snap {} joint's fingers are on `{rname}`, which has no material: \
                         the recoverable snap strain and the forces depend on it",
                        spec.kind.name()
                    ),
                    format!("give it a material: `{rname}.material = petg;` (or pla / abs)"),
                ));
                return p;
            };
            let across = site
                .receiver_axis
                .map(|z| z[2].abs() > 1e-6)
                .unwrap_or(true);
            prove_snap(spec, &tol, mat, repeated, across, rname)
        }
    };
    AnalyticProof {
        setup,
        assembleable,
        retained,
        free,
        escape,
    }
}

/// FREE (closed form): no binding at worst case (feature at +tol in a cavity at −tol),
/// the neck clears the opening up to the lip's top over the whole tilt cone, a hinge's
/// cheeks clear the barrel's ends, a snap feature clears its hooks when seated.
fn prove_free(spec: &JointSpec, t: &Tol) -> ProofLine {
    let dm = &spec.dims;
    let bind = ((dm.cavity_d - t.tr) - (dm.d + t.tm)) / 2.0;
    let mut parts = vec![(bind, "radial clearance in the cavity".to_string())];
    match spec.range {
        JointRange::Ball { tilt, .. } => {
            let half = match spec.style {
                JointStyle::Keyed => (dm.opening - t.tr) / 2.0,
                JointStyle::Snap { .. } => (dm.opening - t.tr) / 2.0,
            };
            let z = dm.lip_top + t.tr / 2.0;
            let reach = z * tilt.tan() + (dm.neck_d + t.tm) / (2.0 * tilt.cos());
            parts.push((
                half - reach,
                format!("neck clearance in the opening at {}° tilt", deg(tilt)),
            ));
        }
        JointRange::Hinge { .. } => {
            let axial = ((dm.cheek_gap - t.tm) - (dm.length + t.tr)) / 2.0;
            parts.push((axial, "axial clearance between the cheeks".to_string()));
        }
    }
    if spec.style.is_snap() {
        // The hook edge (opening at −tol) against the seated feature (at +tol).
        let edge = ((dm.opening - t.tr) / 2.0).hypot(dm.hook_z);
        parts.push((
            edge - (dm.d + t.tm) / 2.0,
            "clearance under the hooks when seated".to_string(),
        ));
    }
    let (m, what) = parts
        .iter()
        .cloned()
        .fold((f64::INFINITY, String::new()), |acc, p| {
            if p.0 < acc.0 {
                p
            } else {
                acc
            }
        });
    let detail = format!(
        "{} {}mm (worst case: feature +{}mm, receiver −{}mm)",
        what,
        num(m),
        num(t.tm),
        num(t.tr)
    );
    if m >= 0.0 {
        ProofLine::pass(Some(m), detail)
    } else {
        let fix = if what.starts_with("neck") {
            "reduce the tilt (the builder sized the neck for the design-level tolerance), or \
             print this part with a smaller `xy_tolerance`"
                .to_string()
        } else {
            "the parts are printed less accurately than the joint was sized for: raise \
             `running_clearance` in `process fdm { … }` or lower the parts' `xy_tolerance` / \
             `z_tolerance`"
                .to_string()
        };
        ProofLine::fail("E0733", Some(m), format!("NOT FREE: {detail}"), fix)
    }
}

/// KEYED: assembleable at the assembly pose; retained (Lipschitz-certified) over the
/// operating set; the escape pose (conditional retention, D14).
fn prove_keyed(
    spec: &JointSpec,
    t: &Tol,
    rname: &str,
    mname: &str,
) -> (ProofLine, ProofLine, Option<Escape>) {
    let dm = &spec.dims;
    let d_min = dm.d - t.tm;
    let w_min = dm.flats - t.tm;
    let need = (dm.opening + t.tr) + t.m;
    // Assembleable: at the assembly pose the flats cross the slot.
    let mut asm = vec![(
        (dm.opening - t.tr) - (dm.flats + t.tm),
        "flats through the slot",
    )];
    if spec.kind == JointKind::Ball {
        asm.push(((dm.length - t.tr) - (dm.d + t.tm), "ball along the slot"));
        asm.push((
            (dm.opening - t.tr) - (dm.neck_d + t.tm),
            "neck through the slot",
        ));
    }
    let (am, awhat) =
        asm.iter().cloned().fold(
            (f64::INFINITY, ""),
            |acc, p| if p.0 < acc.0 { p } else { acc },
        );
    let (pose_words, range_has_escape) = match spec.range {
        JointRange::Ball { twist, .. } => (
            "twisted 90° about the neck".to_string(),
            twist >= std::f64::consts::FRAC_PI_2,
        ),
        JointRange::Hinge { lo, hi } => (
            format!("turned to {}°", deg(keyed_hinge_assembly_angle(spec))),
            hi - lo >= std::f64::consts::PI,
        ),
    };
    let assembleable = if am >= 0.0 {
        ProofLine::pass(
            Some(am),
            format!(
                "at the assembly pose ({pose_words}) the {awhat} clears by {}mm (worst case)",
                num(am)
            ),
        )
    } else {
        ProofLine::fail(
            "E0727",
            Some(am),
            format!(
                "NOT ASSEMBLEABLE: at the assembly pose ({pose_words}) the {awhat} interferes by \
                 {}mm at worst-case tolerances",
                num(-am)
            ),
            "the parts are printed less accurately than the joint was sized for: lower the \
             parts' `xy_tolerance` / `z_tolerance`, or size the joint with the same settings \
             (`process fdm { … }`)"
                .to_string(),
        )
    };
    // Retained: the width across the slot's narrow direction over the operating set.
    let threshold = need;
    let (cert, lost_at) = match spec.range {
        JointRange::Ball { tilt, twist } => {
            let tw = twist.min(std::f64::consts::PI);
            let f = |p: &[f64; 3]| -> f64 {
                let r = ball_pose(p[0], p[1], p[2]);
                let n = [r[0][1], r[1][1], r[2][1]];
                flatted_width(d_min, w_min, n, [1.0, 0.0, 0.0])
            };
            let cert = certify_min(
                [0.0, 0.0, -tw],
                [tilt, std::f64::consts::TAU, tw],
                threshold,
                d_min,
                ball_pose_radius,
                f,
                CERTIFY_BUDGET,
            );
            // Where retention is lost on the pure-twist axis (for the escape report).
            let lost = bisect_loss(
                |tau| flatted_width(d_min, w_min, [-tau.sin(), tau.cos(), 0.0], [1.0, 0.0, 0.0]),
                threshold,
            );
            (cert, lost)
        }
        JointRange::Hinge { lo, hi } => {
            let c = dm.flat_angle;
            let f = |p: &[f64; 3]| -> f64 {
                let a = p[0] - c;
                flatted_width(d_min, w_min, [0.0, -a.sin(), a.cos()], [0.0, 1.0, 0.0])
            };
            let cert = certify_min(
                [lo, 0.0, 0.0],
                [hi, 0.0, 0.0],
                threshold,
                d_min,
                |h, _| h[0],
                f,
                CERTIFY_BUDGET,
            );
            let lost = bisect_loss(
                |a| flatted_width(d_min, w_min, [0.0, -a.sin(), a.cos()], [0.0, 1.0, 0.0]),
                threshold,
            );
            (cert, lost)
        }
    };
    let pose_text = |p: &[f64; 3]| -> String {
        match spec.kind {
            JointKind::Ball => format!(
                "tilt {}° toward {}°, twist {}°",
                deg(p[0]),
                deg(p[1]),
                deg(p[2])
            ),
            JointKind::Hinge => format!("angle {}°", deg(p[0])),
        }
    };
    let escape_fix = match spec.kind {
        JointKind::Ball => format!(
            "limit the twist to less than {}° (retention is lost there), or use `snap` (or a \
             retaining part) if the joint must turn further",
            deg(lost_at)
        ),
        JointKind::Hinge => format!(
            "keep the range within ±{}° of its middle ({}°), or use `snap` (or a retaining \
             part) for a wider range",
            deg(lost_at),
            deg(dm.flat_angle)
        ),
    };
    let retained =
        if range_has_escape {
            ProofLine::fail(
                "E0731",
                None,
                format!(
                    "NOT RETAINED: the keyed {} joint between `{rname}` and `{mname}` comes apart \
                 {pose_words} — and that escape pose lies INSIDE its operating range ({}), so \
                 it falls apart in normal use",
                    spec.kind.name(),
                    spec.range.describe()
                ),
                escape_fix.clone(),
            )
        } else {
            match cert {
                Certified::Pass {
                    lower_bound,
                    worst,
                    at,
                } => ProofLine::pass(
                    Some(lower_bound - (threshold - t.m)),
                    format!(
                        "over the whole operating set ({}) the width across the slot stays ≥ {}mm \
                     (proven, Lipschitz-bounded; tightest sampled {}mm at {}) against the {}mm \
                     opening — margin {}mm ≥ {}mm needed",
                        spec.range.describe(),
                        num(lower_bound),
                        num(worst),
                        pose_text(&at),
                        num(dm.opening + t.tr),
                        num(lower_bound - (dm.opening + t.tr)),
                        num(t.m)
                    ),
                ),
                Certified::Fail { value, at } => ProofLine::fail(
                    "E0730",
                    Some(value - (dm.opening + t.tr)),
                    format!(
                    "NOT RETAINED: at {} the {}'s width across the slot is {}mm, only {}mm over \
                     the {}mm opening (worst case) — needs ≥ {}mm",
                    pose_text(&at),
                    if spec.kind == JointKind::Ball { "ball" } else { "pin" },
                    num(value),
                    num(value - (dm.opening + t.tr)),
                    num(dm.opening + t.tr),
                    num(t.m)
                ),
                    escape_fix.clone(),
                ),
                Certified::Indeterminate { worst, evaluated } => ProofLine::indeterminate(
                    format!(
                    "retention could not be decided within {evaluated} sampled poses (tightest \
                     width {}mm)",
                    num(worst)
                ),
                    "narrow the operating range slightly".to_string(),
                ),
            }
        };
    let escape = match spec.range {
        JointRange::Ball { twist, .. } => Some(Escape {
            pose: pose_words.clone(),
            lost: format!("beyond ±{}° twist", deg(lost_at)),
            distance: lost_at - twist.min(std::f64::consts::PI),
        }),
        JointRange::Hinge { lo, hi } => {
            let c = dm.flat_angle;
            Some(Escape {
                pose: pose_words.clone(),
                lost: format!("outside {}°..{}°", deg(c - lost_at), deg(c + lost_at)),
                distance: ((c + lost_at) - hi).min(lo - (c - lost_at)),
            })
        }
    };
    (assembleable, retained, escape)
}

/// The smallest angle `a in [0, π/2]` where `width(a) < threshold` (bisection; the
/// width falls monotonically from the full section to the flats). `π/2` if never.
fn bisect_loss(width: impl Fn(f64) -> f64, threshold: f64) -> f64 {
    if width(std::f64::consts::FRAC_PI_2) >= threshold {
        return std::f64::consts::FRAC_PI_2;
    }
    if width(0.0) < threshold {
        return 0.0;
    }
    let (mut lo, mut hi) = (0.0_f64, std::f64::consts::FRAC_PI_2);
    for _ in 0..60 {
        let mid = (lo + hi) / 2.0;
        if width(mid) >= threshold {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    lo
}

/// The snap numbers the proofs computed (for reports and the deformation-aware
/// insertion: the certified deflection).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SnapNumbers {
    /// Worst-case radial finger deflection while the feature passes (mm).
    pub deflection: f64,
    /// Worst-case bending strain.
    pub strain: f64,
    /// The permissible recoverable strain.
    pub permissible: f64,
    /// Upper bound of the insertion force (N).
    pub insertion_force: f64,
    /// Lower bound of the peak pull-out force (N).
    pub pullout_force: f64,
}

/// The worst-case snap numbers of `spec` for size tolerances `tm` / `tr`, the material,
/// assembly count and finger orientation. `None` when the material tabulates no
/// permissible snap strain (metals).
pub fn snap_numbers(
    spec: &JointSpec,
    tm: f64,
    tr: f64,
    mat: &Material,
    repeated: bool,
    across: bool,
) -> Option<SnapNumbers> {
    let dm = &spec.dims;
    let permissible = mat.snap_strain(repeated, across)?.value;
    let e = mat.mechanical.youngs_modulus.value;
    let n = dm.fingers as f64;
    let delta = ((dm.d + tm) - (dm.opening - tr)) / 2.0;
    let (half_max, half_min) = match spec.kind {
        JointKind::Ball => {
            let n_f = dm.fingers.max(1) as f64;
            let ro = dm.finger_ri + dm.finger_t;
            (
                std::f64::consts::PI / n_f - (dm.slit / 2.0) / ro,
                std::f64::consts::PI / n_f - (dm.slit / 2.0) / dm.finger_ri,
            )
        }
        JointKind::Hinge => (0.0, 0.0),
    };
    let mut wide = *dm;
    let mut narrow = *dm;
    if spec.kind == JointKind::Hinge {
        wide.finger_b = dm.finger_b + tr;
        narrow.finger_b = (dm.finger_b - tr).max(1e-6);
    }
    let (i_max, c_max) = finger_section(&wide, spec.kind, dm.finger_t + tr, half_max);
    let (i_min, _) = finger_section(
        &narrow,
        spec.kind,
        (dm.finger_t - tr).max(1e-6),
        half_min.max(1e-6),
    );
    let l_min = (dm.finger_len - tr).max(1e-6);
    let l_max = dm.finger_len + tr;
    let strain = 3.0 * delta * c_max / (l_min * l_min);
    let p_max = 3.0 * e * i_max * delta / l_min.powi(3);
    let lead = LEAD_ANGLE_DEG.to_radians().tan();
    let insertion_force = n * p_max * (MU_MAX + lead) / (1.0 - MU_MAX * lead);
    // Pull-out: the feature (−tol) bears on the hook edge (opening at +tol); a
    // frictionless lower bound of the PEAK over the pull, from samples (each sample
    // is itself a lower bound of the peak).
    let r = (dm.d - tm) / 2.0;
    let ro = (dm.opening + tr) / 2.0;
    let k_min = 3.0 * e * SECANT_FACTOR * i_min / l_max.powi(3);
    let mut pullout: f64 = 0.0;
    if r > ro {
        let z0 = (r * r - ro * ro).sqrt();
        for i in 1..200 {
            let z = z0 * i as f64 / 200.0;
            let rc = (r * r - z * z).sqrt();
            let def = rc - ro;
            if def <= 0.0 {
                continue;
            }
            pullout = pullout.max(n * k_min * def * z / rc);
        }
    }
    Some(SnapNumbers {
        deflection: delta,
        strain,
        permissible,
        insertion_force,
        pullout_force: pullout,
    })
}

/// SNAP: strain + insertion force (assembleable), overlap + pull-out force (retained).
/// Returns `(assembleable, retained, setup)`.
fn prove_snap(
    spec: &JointSpec,
    t: &Tol,
    mat: &'static Material,
    repeated: bool,
    across: bool,
    rname: &str,
) -> (ProofLine, ProofLine, Option<ProofLine>) {
    let dm = &spec.dims;
    let Some(sn) = snap_numbers(spec, t.tm, t.tr, mat, repeated, across) else {
        let why = format!(
            "`{}` tabulates no permissible snap strain, so the finger sizing cannot be proven \
             analytically",
            mat.ident
        );
        let line = ProofLine::indeterminate(
            why.clone(),
            "print the fingers' part in pla / petg / abs, or check the fingers with FEM \
             (`datum simulate`)"
                .to_string(),
        );
        return (line.clone(), line.clone(), Some(line));
    };
    let layer = if across {
        "across layers"
    } else {
        "in the layer plane"
    };
    let count = if repeated {
        "repeated assembly"
    } else {
        "assembled once"
    };
    let geometry = match spec.kind {
        JointKind::Ball => "ring-segment fingers",
        JointKind::Hinge => "rectangular jaws",
    };
    let assembleable = if sn.strain > sn.permissible {
        let fix = if across {
            format!(
                "print `{rname}` with the joint axis in the layer plane (the fingers then bend \
                 along the layers), size the joint for `{}` (`… snap, {} )`), use a larger \
                 joint (longer fingers), or `keyed`",
                mat.ident, mat.ident
            )
        } else {
            "use a larger joint (longer fingers), a material with a higher permissible snap \
             strain, `snap` (assembled once) instead of `snap_repeated`, or `keyed`"
                .to_string()
        };
        ProofLine::fail(
            "E0728",
            Some(sn.permissible - sn.strain),
            format!(
                "NOT ASSEMBLEABLE: the {} {geometry} of `{rname}` bend {} while the {} passes \
                 ({}mm deflection, worst case) — more than the {} permissible recoverable \
                 strain of {} ({layer}, {count})",
                dm.fingers,
                pct(sn.strain),
                if spec.kind == JointKind::Ball {
                    "ball"
                } else {
                    "pin"
                },
                num(sn.deflection),
                pct(sn.permissible),
                mat.ident
            ),
            fix,
        )
    } else if sn.insertion_force > MAX_INSERTION_FORCE_N {
        ProofLine::fail(
            "E0729",
            Some(MAX_INSERTION_FORCE_N - sn.insertion_force),
            format!(
                "NOT ASSEMBLEABLE by hand: pressing the joint together needs up to {}N (worst \
                 case), more than {}N",
                num(sn.insertion_force),
                num(MAX_INSERTION_FORCE_N)
            ),
            "use a softer material, a larger joint (longer, more flexible fingers), or `keyed`"
                .to_string(),
        )
    } else {
        ProofLine::pass(
            Some(sn.permissible - sn.strain),
            format!(
                "{} {geometry}: strain {} ≤ {} permissible ({}, {layer}, {count}); insertion \
                 ≤ {}N ≤ {}N",
                dm.fingers,
                pct(sn.strain),
                pct(sn.permissible),
                mat.ident,
                num(sn.insertion_force),
                num(MAX_INSERTION_FORCE_N)
            ),
        )
    };
    let overlap = (dm.d - t.tm) - (dm.opening + t.tr);
    let retained =
        if overlap < t.m {
            ProofLine::fail(
                "E0730",
                Some(overlap - t.m),
                format!(
                "NOT RETAINED: the {} (Ø{}mm worst case) overhangs the {}mm opening by only {}mm \
                 — needs ≥ {}mm",
                if spec.kind == JointKind::Ball { "ball" } else { "pin" },
                num(dm.d - t.tm),
                num(dm.opening + t.tr),
                num(overlap),
                num(t.m)
            ),
                "the parts are printed less accurately than the joint was sized for: lower the \
             parts' `xy_tolerance` / `z_tolerance`, or size the joint with the same settings"
                    .to_string(),
            )
        } else if sn.pullout_force < spec.hold {
            ProofLine::fail(
                "E0732",
                Some(sn.pullout_force - spec.hold),
                format!(
                    "NOT RETAINED firmly enough: pulling the joint apart needs only ≥ {}N (proven \
                 lower bound), less than the required {}N",
                    num(sn.pullout_force),
                    num(spec.hold)
                ),
                "use a larger joint, a stiffer material, or a lower required hold force (the \
             builder's last argument)"
                    .to_string(),
            )
        } else {
            ProofLine::pass(
                Some(overlap - t.m),
                format!(
                "overhang {}mm ≥ {}mm needed at every pose (rotation-invariant); pull-out ≥ {}N \
                 ≥ {}N required",
                num(overlap),
                num(t.m),
                num(sn.pullout_force),
                num(spec.hold)
            ),
            )
        };
    (assembleable, retained, None)
}

/// The diagnostics of the ANALYTIC proofs over every joint of the design (run by the
/// `check` phase): an error per FAIL (its E-code, the margin and the fix), a `W0721`
/// warning per INDETERMINATE, and the keyed joints' conditional-retention `W0720`.
pub fn analytic_diagnostics(
    design: &Design,
    graph: &crate::assembly::AssemblyGraph,
) -> Vec<Diagnostic> {
    let mut out = Vec::new();
    for site in joint_sites(design, graph) {
        let Some(spec) = design.joints.get(site.joint) else {
            continue;
        };
        let proof = prove_analytic(spec, &site);
        out.extend(proof_diagnostics(spec, &site, &proof));
    }
    out
}

/// Render one joint's analytic proof as diagnostics (see [`analytic_diagnostics`]).
pub fn proof_diagnostics(
    spec: &JointSpec,
    site: &JointSite,
    proof: &AnalyticProof,
) -> Vec<Diagnostic> {
    let mut out = Vec::new();
    let head = format!(
        "{} joint `{}` ⟵ `{}`",
        spec.label(),
        site.names.0,
        site.names.1
    );
    let mut lines: Vec<&ProofLine> = Vec::new();
    if let Some(s) = &proof.setup {
        lines.push(s);
    } else {
        lines.extend([&proof.assembleable, &proof.retained, &proof.free]);
    }
    let mut seen_indeterminate = false;
    for l in lines {
        match l.status {
            Status::Fail => out.push(error(
                l.code,
                format!("{head}: {}. Fix: {}", l.detail, l.fix),
                site.span,
            )),
            Status::Indeterminate if !seen_indeterminate => {
                seen_indeterminate = true;
                let fix = if l.fix.is_empty() {
                    String::new()
                } else {
                    format!(" ({})", l.fix)
                };
                out.push(
                    Diagnostic::warning(
                        format!("{head}: proof INDETERMINATE — {}{fix}", l.detail),
                        site.span,
                    )
                    .with_code("W0721"),
                );
            }
            _ => {}
        }
    }
    if proof.status() == Status::Pass {
        if let Some(e) = &proof.escape {
            out.push(
                Diagnostic::warning(
                    format!(
                        "{head}: retention is CONDITIONAL — it comes apart if {} (retention is \
                         lost {}, {}° past the {} operating range). Inside the range it is \
                         proven retained; off the track it can come apart by hand. Use `snap` \
                         (or a retaining part) where the parts must survive handling",
                        e.pose,
                        e.lost,
                        deg(e.distance.max(0.0)),
                        spec.range.describe()
                    ),
                    site.span,
                )
                .with_code("W0720"),
            );
        }
    }
    out
}
