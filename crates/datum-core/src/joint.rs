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

use std::cell::Cell;

use crate::assembly::Transform;
use crate::diag::Diagnostic;
use crate::discharge::Status;
use crate::ir::{Design, ShapeId};
use crate::material::Material;
use crate::process::FdmSettings;
use crate::profile::Stamp;
use crate::ride_assembly::note;
use crate::span::Span;
use crate::units::Quantity;

mod surface;
use surface::{Side, SurfaceProof};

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

/// The largest ball / pin diameter a joint builder sizes (mm): printed joints, with
/// room to spare. Beyond it is `E0720` (the sizing searches are bounded by it).
pub const MAX_JOINT_SIZE_MM: f64 = 500.0;

/// The largest hold / insertion force a joint builder accepts (N).
pub const MAX_JOINT_FORCE_N: f64 = 10_000.0;

/// Sizing margins (OV4 review): the builder sizes snap fingers so the worst-case strain
/// is at most this fraction of the permissible strain …
pub const SIZING_STRAIN_MARGIN: f64 = 0.8;

/// … and the proven pull-out force at least this multiple of the required hold, so a
/// small model error cannot flip the proof at the design settings.
pub const SIZING_HOLD_MARGIN: f64 = 1.25;

/// … and the worst-case insertion force at most this fraction of the joint's
/// `max_insert` (default [`MAX_INSERTION_FORCE_N`]): the same 20 % head-room as the
/// strain margin — the insertion force is the same beam stiffness × deflection
/// (`∝ E I δ / L³`) as the strain, times a friction factor bounded at [`MU_MAX`], so a
/// stiffer-than-tabulated print or a slightly thicker finger cannot flip `E0729` at the
/// design settings (before the margin a Ø10 mm snap ball sized to 49.4 N of 50 N).
pub const SIZING_INSERT_MARGIN: f64 = 0.8;

/// The longest snap finger / jaw the sizing tries, in ball / pin diameters (+ 10 mm).
/// The pull-out lower bound is ~70× below the insertion upper bound at these sizes (both
/// at their worst-case tolerances), so with the insertion margin a Ø10 mm PLA ball on the
/// default hold needs ~55 mm fingers; the search gives up beyond this cap (`E0722`).
pub const FINGER_LENGTH_CAP_D: f64 = 6.0;

/// The thickest snap finger / jaw wall the sizing tries, in shell depths.
pub const FINGER_THICKNESS_CAP_SHELLS: f64 = 6.0;

/// The friction coefficient bound for the insertion UPPER bounds (force and root
/// strain): printed PLA/PETG/ABS on themselves are typically 0.3–0.5; Bayer's snap-fit
/// guide tabulates up to ~0.6 for like-on-like engineering polymers — 0.6 is taken as
/// the conservative bound [estimated]. Pull-out LOWER bounds use no friction at all.
pub const MU_MAX: f64 = 0.6;

/// The lead-in angle of a snap hook (45° chamfer on the hook's top inner edge).
pub const LEAD_ANGLE_DEG: f64 = 45.0;

/// The secant-modulus factor for the pull-out-force LOWER bound: at the permissible
/// strain a thermoplastic's secant modulus is at least about half its Young's modulus
/// (Bayer snap-fit guide, secant-modulus curves: below ~1 % strain the printed
/// thermoplastics are nearly linear, so ≥ 0.8 E) [estimated].
pub const SECANT_FACTOR: f64 = 0.8;

/// The largest insertion force a person assembles by hand (N) [estimated: a firm
/// thumb press]. A snap joint needing more is not "assembleable".
pub const MAX_INSERTION_FORCE_N: f64 = 50.0;

/// The default required pull-out force of a snap joint (N) when the builder is not
/// given one [estimated: ~50 g — 10–25× a small printed link's weight, so it cannot
/// fall or shake out; separating it still takes a deliberate pull].
pub const DEFAULT_HOLD_N: f64 = 0.5;

/// Float-noise allowance (mm) on a margin that the sizing makes exactly zero at the
/// design-level tolerances (`d − 2·tol − margin` read back as `margin`).
pub const EXACT_EPS: f64 = 1e-9;

/// The adaptive Lipschitz certifier's box budget per proof. More boxes than this
/// without a decision is INDETERMINATE (never a guess).
pub const CERTIFY_BUDGET: usize = 20_000;

// ---------------------------------------------------------------------------
// The spec carried into the IR
// ---------------------------------------------------------------------------

/// Ball (spherical) or hinge (revolute) joint — or (W5d) a rigid TONGUE snap.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum JointKind {
    /// A ball on a neck in a socket: tilt (any direction) + twist about the neck.
    Ball,
    /// A pin in a barrel / clip: rotation about the joint `+X` axis.
    Hinge,
    /// W5d: a flat TONGUE in a seat (`tongue_joint`, [`crate::joint_tongue`]): rigid
    /// within its fit play, locked by its own geometry. Its operating range is that play
    /// (a [`JointRange::Ball`]).
    Tongue,
}

impl JointKind {
    /// `ball` / `hinge` / `tongue`.
    pub fn name(self) -> &'static str {
        match self {
            JointKind::Ball => "ball",
            JointKind::Hinge => "hinge",
            JointKind::Tongue => "tongue",
        }
    }

    /// The names of the (mover, receiver) features (`j.ball` / `j.socket`, …).
    pub fn feature_names(self) -> (&'static str, &'static str) {
        match self {
            JointKind::Ball => ("ball", "socket"),
            JointKind::Hinge => ("pin", "barrel"),
            JointKind::Tongue => ("tongue", "seat"),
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
#[derive(Clone, PartialEq)]
pub struct JointSpec {
    /// Ball or hinge.
    pub kind: JointKind,
    /// Keyed or snap.
    pub style: JointStyle,
    /// The operating range.
    pub range: JointRange,
    /// The required pull-out force of a snap joint (N).
    pub hold: f64,
    /// Whether `hold` was given (else it is the default [`DEFAULT_HOLD_N`], not derived
    /// from any load — the proof table and `W0722` say so).
    pub hold_set: bool,
    /// The largest hand insertion force a snap joint may need (N; default
    /// [`MAX_INSERTION_FORCE_N`], overridable per joint).
    pub max_insert: f64,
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
    /// W5c: the lock (a `snap_locked` ball joint / a peg) and the peg's keys; empty for
    /// the elastic builders (and then left out of the `Debug` dump, so the IR of every
    /// elastic joint reads exactly as before).
    pub ext: crate::joint_lock::JointExt,
}

impl std::fmt::Debug for JointSpec {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        // Exhaustive on purpose: a new field fails to compile here until it is rendered.
        let JointSpec {
            kind,
            style,
            range,
            hold,
            hold_set,
            max_insert,
            sized_for,
            sizing,
            dims,
            mover,
            receiver,
            span,
            ext,
        } = self;
        let mut d = f.debug_struct("JointSpec");
        d.field("kind", kind)
            .field("style", style)
            .field("range", range)
            .field("hold", hold)
            .field("hold_set", hold_set)
            .field("max_insert", max_insert)
            .field("sized_for", sized_for)
            .field("sizing", sizing)
            .field("dims", dims)
            .field("mover", mover)
            .field("receiver", receiver)
            .field("span", span);
        if !ext.is_empty() {
            d.field("ext", ext);
        }
        d.finish()
    }
}

impl JointSpec {
    /// The lock of a `snap_locked` joint / a peg, if any.
    pub fn lock(&self) -> Option<&crate::joint_lock::LockSpec> {
        self.ext.lock.as_ref()
    }

    /// W5d: a tongue snap's geometry, if it is one.
    pub fn tongue(&self) -> Option<&crate::joint_tongue::TongueSpec> {
        self.ext.tongue.as_ref()
    }

    /// The style as written (`snap_locked` for a locked joint).
    pub fn style_ident(&self) -> &'static str {
        if self.ext.lock.is_some() || self.ext.tongue.is_some() {
            "snap_locked"
        } else {
            self.style.ident()
        }
    }

    /// The names of the (mover, receiver) features (`peg` / `socket` for a peg).
    pub fn feature_names(&self) -> (&'static str, &'static str) {
        if self.ext.peg {
            ("peg", "socket")
        } else {
            self.kind.feature_names()
        }
    }

    /// A short human label: `ball/snap Ø10mm` / `hinge/keyed Ø5mm × 12mm`.
    pub fn label(&self) -> String {
        match self.kind {
            JointKind::Ball => format!(
                "{} {} Ø{}mm",
                if self.ext.peg {
                    "peg"
                } else {
                    self.kind.name()
                },
                self.style_ident(),
                num(self.dims.d)
            ),
            JointKind::Hinge => format!(
                "{} {} Ø{}mm × {}mm",
                self.kind.name(),
                self.style.ident(),
                num(self.dims.d),
                num(self.dims.length)
            ),
            JointKind::Tongue => format!("tongue {} {}mm", self.style_ident(), num(self.dims.d)),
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
    /// The LOCK collar of a `snap_locked` joint / a peg (W5c) — `joint`'s third operand.
    Lock,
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
    /// The largest hand insertion force (N, snap only; default [`MAX_INSERTION_FORCE_N`]).
    pub max_insert: Option<f64>,
}

impl JointRequest {
    /// The requested range in words.
    pub fn range_describe(&self) -> String {
        self.range.describe()
    }
}

/// Why a joint cannot be built — `(code, message with the fix)`.
#[derive(Clone, Debug, PartialEq)]
pub struct JointBuildError {
    /// `E0720` (an argument out of range) or `E0722` (no feasible geometry).
    pub code: &'static str,
    /// The message, naming the offending value and the fix.
    pub message: String,
}

pub(crate) fn bad_arg(message: String) -> JointBuildError {
    JointBuildError {
        code: "E0720",
        message,
    }
}

pub(crate) fn infeasible(message: String) -> JointBuildError {
    JointBuildError {
        code: "E0722",
        message,
    }
}

/// Validate the request's arguments (E0720).
pub fn validate_request(r: &JointRequest) -> Result<(), JointBuildError> {
    if !(r.d.is_finite() && r.d > 0.0 && r.d <= MAX_JOINT_SIZE_MM) {
        return Err(bad_arg(format!(
            "the {} diameter must be in (0mm, {}mm] (a printed joint), found {}mm",
            r.kind.name(),
            num(MAX_JOINT_SIZE_MM),
            num(r.d)
        )));
    }
    if r.kind == JointKind::Hinge
        && !(r.width.is_finite() && r.width > 0.0 && r.width <= 4.0 * MAX_JOINT_SIZE_MM)
    {
        return Err(bad_arg(format!(
            "the hinge width (barrel length) must be in (0mm, {}mm], found {}mm",
            num(4.0 * MAX_JOINT_SIZE_MM),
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
    if r.style == JointStyle::Keyed
        && (r.material.is_some() || r.hold.is_some() || r.max_insert.is_some())
    {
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
        if !(h.is_finite() && h > 0.0 && h <= MAX_JOINT_FORCE_N) {
            return Err(bad_arg(format!(
                "the required hold (pull-out) force must be in (0N, {}N], found {}N",
                num(MAX_JOINT_FORCE_N),
                num(h)
            )));
        }
    }
    if let Some(f) = r.max_insert {
        if !(f.is_finite() && f > 0.0 && f <= MAX_JOINT_FORCE_N) {
            return Err(bad_arg(format!(
                "the largest insertion force must be in (0N, {}N], found {}N",
                num(MAX_JOINT_FORCE_N),
                num(f)
            )));
        }
    }
    Ok(())
}

/// The neck diameter that clears an opening of half-width `half` (minus clearance and
/// tolerance) over a tilt `tilt`, with the lip reaching up to `z_top` — the inverse of
/// the free proof's neck check: `z tanθ + (n + tol)/(2 cosθ) <= half - tol/2 - rc`.
pub(crate) fn neck_for_tilt(half: f64, z_top: f64, tilt: f64, tol: f64, rc: f64) -> f64 {
    let z = z_top + tol / 2.0;
    2.0 * tilt.cos() * (half - tol / 2.0 - rc - z * tilt.tan()) - tol
}

/// SIZE a joint from the request and the design-level settings: every dimension of
/// both features. `E0722` when no printable geometry satisfies the request (with the
/// limiting value and the fix).
pub fn size_joint(
    r: &JointRequest,
    s: &FdmSettings,
    fuel: &mut u64,
) -> Result<JointDims, JointBuildError> {
    validate_request(r)?;
    if r.kind == JointKind::Tongue {
        // (Sized by `crate::joint_tongue::size_tongue`; the builder never routes it here.)
        return Err(bad_arg(
            "a tongue snap is built by `tongue_joint(t, plate, snap_locked …)`".to_string(),
        ));
    }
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
    // A KEYED joint's slot + flats are solved TOGETHER for its range: the flats turn
    // across the slot by at most `g` (|n·u|) inside the operating range, and the width
    // left there must still beat the slot by the margin (worst case).
    let keyed =
        if r.style == JointStyle::Keyed {
            let (escape_inside, g) = match r.range {
                JointRange::Ball { tilt, twist } => (
                    twist >= std::f64::consts::FRAC_PI_2,
                    (tilt + twist).min(std::f64::consts::FRAC_PI_2).sin(),
                ),
                JointRange::Hinge { lo, hi } => (
                    hi - lo >= std::f64::consts::PI,
                    ((hi - lo) / 2.0).min(std::f64::consts::FRAC_PI_2).sin(),
                ),
            };
            // An escape inside the range is the proof's E0731 — size plainly and let it say so.
            let g = if escape_inside { 0.0 } else { g };
            let feasible = |slot: f64| -> bool {
                let wf = slot - 2.0 * tol - 2.0 * rc;
                wf > 2.0 * lw && flatted_width_at(d - tol, wf - tol, g) >= slot + tol + m - 1e-9
            };
            // A bounded scan (at most SLOT_STEPS candidates, each charged to fuel).
            let lo_slot = 2.0 * lw;
            let step = ((opening - lo_slot) / SLOT_STEPS as f64).max(0.01);
            let mut slot = opening;
            while slot > lo_slot && !feasible(slot) {
                spend(fuel)?;
                slot -= step;
            }
            if !feasible(slot) {
                let what = match r.range {
                    JointRange::Ball { .. } => "twist + tilt",
                    JointRange::Hinge { .. } => "range",
                };
                return Err(infeasible(format!(
                "a keyed Ø{}mm {} cannot keep its full width across the slot over its operating \
                 {what} ({}): its flats would turn too far across the slot; narrow the range, \
                 use a larger {}, or `snap`",
                num(d),
                r.kind.name(),
                r.range_describe(),
                if r.kind == JointKind::Ball { "ball" } else { "pin" }
            )));
            }
            Some((slot, slot - 2.0 * tol - 2.0 * rc))
        } else {
            None
        };
    let (opening, keyed_flats) = match keyed {
        Some((slot, wf)) => (slot, wf),
        None => (opening, d),
    };
    dims.opening = opening;
    match (r.kind, r.style) {
        (JointKind::Ball, JointStyle::Keyed) => {
            // Slot across X (width = opening), along Y (length passes the full ball).
            let flats = keyed_flats;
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
            let hook_z = (rcav * rcav - ro_hook * ro_hook).sqrt();
            let z_top = hook_z + 1.5 * sd;
            // Fingers: an even count of ~FINGER_ARC_MM-wide ring segments.
            let mut n = ((std::f64::consts::TAU * r_i / FINGER_ARC_MM).floor() as u32).clamp(4, 16);
            n -= n % 2;
            let slit = (2.0 * gpi).max(lw);
            if std::f64::consts::PI / n as f64 - (slit / 2.0) / r_i <= 0.0 {
                return Err(infeasible(format!(
                    "the snap socket's fingers would be thinner than their slits (Ø{}mm ball); \
                     use a larger ball",
                    num(d)
                )));
            }
            // The neck first: a tilt no neck survives is the clearer message, whatever
            // the fingers would need.
            let n_max = neck_for_tilt(ro_hook, z_top, tilt, tol, rc);
            let neck = n_max.min(NECK_MAX_FRACTION * d);
            let n_min = (NECK_MIN_FRACTION * d).max(2.0 * sd);
            if neck < n_min {
                return Err(infeasible(tilt_message(r, neck, n_min, |t| {
                    neck_for_tilt(ro_hook, z_top, t, tol, rc).min(NECK_MAX_FRACTION * d) >= n_min
                })));
            }
            let probe = JointDims {
                fingers: n,
                finger_ri: r_i,
                hook_z,
                slit,
                ..dims
            };
            let (t_f, len, eps) = size_fingers(r, s, &probe, JointKind::Ball, fuel)?;
            let r_o = r_i + t_f;
            let half_angle = std::f64::consts::PI / n as f64 - (slit / 2.0) / r_o;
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
            let flats = keyed_flats;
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
            let hook_z = (rcav * rcav - ro_hook * ro_hook).sqrt();
            let z_top = hook_z + 1.5 * sd;
            let probe = JointDims {
                fingers: 2,
                finger_b: r.width,
                finger_ri: y_ji,
                hook_z,
                ..dims
            };
            let (t_j, len, eps) = size_fingers(r, s, &probe, JointKind::Hinge, fuel)?;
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
            dims.finger_ri = y_ji;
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
        // Returned above.
        (JointKind::Tongue, _) => {}
    }
    Ok(dims)
}

/// SIZE a snap joint's fingers / jaws: the thickness `t` and beam length `L` (root to
/// hook underside) such that, at the DESIGN-level tolerances, (1) the worst-case bending
/// strain while the feature passes stays within the design strain (the sizing material's
/// — else the most demanding filament's — permissible strain ACROSS layers, so any print
/// orientation passes) and (2) the proven lower bound of the pull-out force reaches the
/// required hold (with the softest filament's modulus unless a material is named).
/// Longer beams may be thicker at the same strain and are stiffer (`P ∝ L³` at the strain
/// limit), so the search walks `L` up and takes the thickest `t` the strain allows.
/// Every bound is kept with its sizing margin ([`SIZING_STRAIN_MARGIN`],
/// [`SIZING_HOLD_MARGIN`], [`SIZING_INSERT_MARGIN`]); the insertion bound uses the
/// stiffest filament when no material is named. Returns `(t, L, design strain)`; `E0722`
/// when no beam up to [`FINGER_LENGTH_CAP_D`] `× d + 10mm` (and walls up to
/// [`FINGER_THICKNESS_CAP_SHELLS`] shells) works.
fn size_fingers(
    r: &JointRequest,
    s: &FdmSettings,
    probe: &JointDims,
    kind: JointKind,
    fuel: &mut u64,
) -> Result<(f64, f64, f64), JointBuildError> {
    let tol = size_tolerance(s);
    let sd = shell(s);
    let eps = design_strain(r.style, r.material).ok_or_else(|| {
        infeasible("no permissible snap strain is tabulated for the sizing material".into())
    })?;
    // The modulus of each bound: the pull-out LOWER bound with the softest filament and
    // the insertion UPPER bound with the stiffest one when no material is named (the
    // fingers may be printed in any filament; the proof reads the part's own).
    let moduli = crate::material::MATERIALS
        .iter()
        .filter(|m| m.fdm_filament())
        .map(|m| m.mechanical.youngs_modulus.value);
    let (e, e_ins) = match r.material {
        Some(m) => (
            m.mechanical.youngs_modulus.value,
            m.mechanical.youngs_modulus.value,
        ),
        None => (
            moduli.clone().fold(f64::INFINITY, f64::min),
            moduli.fold(0.0, f64::max),
        ),
    };
    let hold = r.hold.unwrap_or(DEFAULT_HOLD_N);
    let numbers = |t: f64, len: f64| -> FingerNumbers {
        let mut dm = *probe;
        dm.finger_t = t;
        dm.finger_len = len;
        let mut f = snap_numbers_with(&dm, kind, tol, tol, e);
        // The insertion force is linear in the modulus (the strain is not).
        f.insertion *= e_ins / e;
        f
    };
    let max_insert = r.max_insert.unwrap_or(MAX_INSERTION_FORCE_N);
    // Size WITH MARGINS (strain ≤ 0.8 × permissible, pull-out ≥ 1.25 × hold, insertion
    // ≤ 0.8 × max_insert).
    let eps_s = SIZING_STRAIN_MARGIN * eps;
    let hold_s = SIZING_HOLD_MARGIN * hold;
    let insert_s = SIZING_INSERT_MARGIN * max_insert;
    let fits = |f: &FingerNumbers| f.strain.is_finite() && f.strain <= eps_s;
    let l_cap = FINGER_LENGTH_CAP_D * r.d + 10.0;
    let t_cap = FINGER_THICKNESS_CAP_SHELLS * sd;
    let mut len = 2.0 * sd + tol;
    let mut best_force = 0.0_f64;
    // Geometric steps (3 %): a bounded number of candidates whatever the size.
    while len <= l_cap {
        spend(fuel)?;
        // The thickest wall (≥ the shell depth) whose worst-case strain fits…
        if fits(&numbers(sd, len)) {
            let (mut lo, mut hi) = (sd, t_cap);
            if fits(&numbers(hi, len)) {
                lo = hi;
            } else {
                for _ in 0..40 {
                    let mid = (lo + hi) / 2.0;
                    if fits(&numbers(mid, len)) {
                        lo = mid;
                    } else {
                        hi = mid;
                    }
                }
            }
            let t_max = lo;
            best_force = best_force.max(numbers(t_max, len).pullout);
            if numbers(t_max, len).pullout >= hold_s {
                // …then the THINNEST wall that still holds (least insertion force),
                // rounded up to 0.01 mm.
                let (mut a, mut b) = (sd, t_max);
                if numbers(a, len).pullout < hold_s {
                    for _ in 0..40 {
                        let mid = (a + b) / 2.0;
                        if numbers(mid, len).pullout >= hold_s {
                            b = mid;
                        } else {
                            a = mid;
                        }
                    }
                } else {
                    b = a;
                }
                let t = ((b * 100.0).ceil() / 100.0).max(sd);
                let f = numbers(t, len);
                if fits(&f) && f.pullout >= hold_s && f.insertion <= insert_s {
                    return Ok((t, len, eps));
                }
            }
        }
        len *= 1.03;
    }
    let material_hint = if r.material.is_none() {
        "name the fingers' material (`…, snap, pla)` — unnamed, the fingers must hold with the \
         softest filament and press in with the stiffest)"
    } else {
        "size it for a stiffer material"
    };
    Err(infeasible(format!(
        "a Ø{}mm snap {} cannot stay within the {} permissible snap strain, hold {}N and \
         still press together by hand (≤ {}N: the sizing keeps {}% of the {}N limit as \
         margin; its fingers reach at most {}N of hold within {}mm): lower the required \
         hold, raise `max_insert`, {material_hint}, use a larger {} or `keyed`",
        num(r.d),
        kind.name(),
        pct(eps),
        num(hold),
        num(insert_s),
        num(100.0 * (1.0 - SIZING_INSERT_MARGIN)),
        num(max_insert),
        num(best_force),
        num(l_cap),
        if kind == JointKind::Ball {
            "ball"
        } else {
            "pin"
        }
    )))
}

/// The candidate count of the keyed slot search.
const SLOT_STEPS: usize = 400;

/// Charge one sizing step to the evaluation budget (`E0300` when it runs out).
pub(crate) fn spend(fuel: &mut u64) -> Result<(), JointBuildError> {
    if *fuel == 0 {
        return Err(JointBuildError {
            code: "E0300",
            message: "evaluation budget exceeded while sizing a joint".into(),
        });
    }
    *fuel -= 1;
    Ok(())
}

/// The E0722 message when a ball's tilt leaves no printable neck: the largest tilt
/// that still works (found by bisection on `feasible`).
pub(crate) fn tilt_message(
    r: &JointRequest,
    neck: f64,
    n_min: f64,
    feasible: impl Fn(f64) -> bool,
) -> String {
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
pub(crate) struct Ir<'d> {
    pub(crate) design: &'d mut Design,
    pub(crate) span: Span,
    pub(crate) axis: Option<ShapeId>,
}

impl Ir<'_> {
    pub(crate) fn z_axis(&mut self) -> ShapeId {
        if let Some(a) = self.axis {
            return a;
        }
        let a = crate::geom_stub::datum_z(self.design, self.span);
        self.axis = Some(a);
        a
    }
    pub(crate) fn sphere(&mut self, d: f64) -> ShapeId {
        self.design.add_shape(
            crate::ir::ShapeKind::Sphere {
                diameter: Quantity::mm(d),
            },
            self.span,
            Vec::new(),
        )
    }
    /// A cylinder along `+Z` from `z = 0` to `h`.
    pub(crate) fn cyl(&mut self, d: f64, h: f64) -> ShapeId {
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
    pub(crate) fn boxed(&mut self, x: (f64, f64), y: (f64, f64), z: (f64, f64)) -> ShapeId {
        let b = crate::geom_stub::box3(
            self.design,
            Quantity::mm(x.1 - x.0),
            Quantity::mm(y.1 - y.0),
            Quantity::mm(z.1 - z.0),
            self.span,
        );
        self.mv(b, x.0, y.0, z.0)
    }
    pub(crate) fn mv(&mut self, s: ShapeId, dx: f64, dy: f64, dz: f64) -> ShapeId {
        crate::geom_stub::translate_shape(
            self.design,
            s,
            Quantity::mm(dx),
            Quantity::mm(dy),
            Quantity::mm(dz),
            self.span,
        )
    }
    pub(crate) fn rot(&mut self, s: ShapeId, axis: [f64; 3], angle: f64) -> ShapeId {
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
    pub(crate) fn cut(&mut self, a: ShapeId, b: ShapeId) -> ShapeId {
        crate::geom_stub::cut(self.design, a, b, self.span)
    }
    pub(crate) fn intersect(&mut self, a: ShapeId, b: ShapeId) -> ShapeId {
        crate::geom_stub::intersect(self.design, a, b, self.span)
    }
    pub(crate) fn fuse(&mut self, parts: &[ShapeId]) -> ShapeId {
        if parts.len() == 1 {
            return parts[0];
        }
        crate::geom_stub::fuse(self.design, parts, self.span)
    }
    pub(crate) fn polygon(&mut self, pts: &[(f64, f64)]) -> crate::ir::ProfileId {
        crate::geom_stub::polygon_profile(
            self.design,
            pts.iter()
                .map(|&(x, y)| (Quantity::mm(x), Quantity::mm(y)))
                .collect(),
        )
    }
    /// A builder outline of straight segments and EXACT circular arcs (see [`OPt`]).
    pub(crate) fn outline(&mut self, pts: &[OPt]) -> crate::ir::ProfileId {
        let q = |(x, y): (f64, f64)| (Quantity::mm(x), Quantity::mm(y));
        crate::geom_stub::outline_profile(
            self.design,
            pts.iter()
                .map(|&(at, through)| crate::ir::OutlineVertex {
                    at: q(at),
                    arc_through: through.map(q),
                })
                .collect(),
        )
    }
    /// Revolve the profile `p` by `angle` about the axis `axis_offset` from its origin
    /// (the joint's `+Z` for 0).
    fn revolve_id(&mut self, p: crate::ir::ProfileId, angle: f64, axis_offset: f64) -> ShapeId {
        self.design.add_shape(
            crate::ir::ShapeKind::RevolveProfile {
                profile: p,
                angle: Quantity::rad(angle),
                axis_offset: Quantity::mm(axis_offset),
            },
            self.span,
            Vec::new(),
        )
    }
    /// Revolve an `(r, z)` polygon a full turn about `+Z` (frame at the origin).
    pub(crate) fn revolve(&mut self, pts: &[(f64, f64)]) -> ShapeId {
        let p = self.polygon(pts);
        self.revolve_id(p, std::f64::consts::TAU, 0.0)
    }
    /// Revolve an `(r, z)` polygon by `angle` about `+Z`, starting at the `+X`
    /// half-plane and turning counter-clockwise (a SECTOR of a solid of revolution).
    pub(crate) fn revolve_part(&mut self, pts: &[(f64, f64)], angle: f64) -> ShapeId {
        let p = self.polygon(pts);
        self.revolve_id(p, angle, 0.0)
    }
    /// Revolve an `(r, z)` builder outline (its arcs EXACT — a revolved arc is a true
    /// torus / sphere) by `angle` about `+Z`, from the `+X` half-plane counter-clockwise.
    pub(crate) fn revolve_outline(&mut self, pts: &[OPt], angle: f64) -> ShapeId {
        let p = self.outline(pts);
        self.revolve_id(p, angle, 0.0)
    }
    /// A torus about `+Z` (its centre circle of radius `major` in the plane `z = 0`, its
    /// tube of radius `minor`): an EXACT circle (two arcs) revolved a full turn about an
    /// offset axis — a true toroidal face.
    pub(crate) fn torus(&mut self, major: f64, minor: f64) -> ShapeId {
        let p = self.outline(&[
            ((minor, 0.0), Some((0.0, minor))),
            ((-minor, 0.0), Some((0.0, -minor))),
        ]);
        self.revolve_id(p, std::f64::consts::TAU, major)
    }
    /// A cylinder along `+X` of diameter `d` from `x0` to `x1`.
    pub(crate) fn cyl_x(&mut self, d: f64, x0: f64, x1: f64) -> ShapeId {
        let c = self.cyl(d, x1 - x0);
        // Rotate +Z onto +X (a quarter turn about +Y), then shift to x0.
        let r = self.rot(c, [0.0, 1.0, 0.0], std::f64::consts::FRAC_PI_2);
        self.mv(r, x0, 0.0, 0.0)
    }
    /// Extrude a `(y, z)` polygon along `+X` from `x0` to `x1`.
    pub(crate) fn extrude_x(&mut self, pts: &[(f64, f64)], x0: f64, x1: f64) -> ShapeId {
        let p = self.polygon(pts);
        self.extrude_x_id(p, x0, x1)
    }
    /// Extrude a `(y, z)` builder outline (its arcs EXACT — an extruded arc is a true
    /// cylinder) along `+X` from `x0` to `x1`.
    pub(crate) fn extrude_x_outline(&mut self, pts: &[OPt], x0: f64, x1: f64) -> ShapeId {
        let p = self.outline(pts);
        self.extrude_x_id(p, x0, x1)
    }
    fn extrude_x_id(&mut self, p: crate::ir::ProfileId, x0: f64, x1: f64) -> ShapeId {
        let axis = self.z_axis();
        let e = crate::geom_stub::extrude(self.design, p, Quantity::mm(x1 - x0), axis, self.span);
        // The section's (x, y, z) become the joint's (y, z, x): a 120° turn about (1,1,1).
        let s3 = 1.0 / 3.0_f64.sqrt();
        let r = self.rot(e, [s3, s3, s3], 2.0 * std::f64::consts::PI / 3.0);
        self.mv(r, x0, 0.0, 0.0)
    }
}

/// A vertex of a builder outline ([`Ir::outline`]): the point, and — when the edge to the
/// NEXT vertex is a circular arc — a point that arc passes through ([`arc_mid`]).
pub(crate) type OPt = ((f64, f64), Option<(f64, f64)>);

/// The middle of the SHORTER circular arc about `c` from `p` to `q` (both at the same
/// distance from `c`; a sweep under half a turn): the through point of an [`OPt`] arc.
pub(crate) fn arc_mid(c: (f64, f64), p: (f64, f64), q: (f64, f64)) -> (f64, f64) {
    let r = (p.0 - c.0).hypot(p.1 - c.1);
    let a0 = (p.1 - c.1).atan2(p.0 - c.0);
    let a1 = (q.1 - c.1).atan2(q.0 - c.0);
    let mut d = a1 - a0;
    if d > std::f64::consts::PI {
        d -= std::f64::consts::TAU;
    } else if d < -std::f64::consts::PI {
        d += std::f64::consts::TAU;
    }
    let a = a0 + d / 2.0;
    (c.0 + r * a.cos(), c.1 + r * a.sin())
}

/// A builder outline without repeated consecutive vertices (a zero-length edge is not a
/// wire): a dropped vertex hands its outgoing edge (line or arc) to the one it repeats.
pub(crate) fn clean_outline(pts: &[OPt]) -> Vec<OPt> {
    let same = |a: (f64, f64), b: (f64, f64)| (a.0 - b.0).abs() < 1e-9 && (a.1 - b.1).abs() < 1e-9;
    let mut out: Vec<OPt> = Vec::with_capacity(pts.len());
    for &(p, through) in pts {
        match out.last_mut() {
            Some(last) if same(last.0, p) => last.1 = through,
            _ => out.push((p, through)),
        }
    }
    if out.len() > 1 && same(out[0].0, out[out.len() - 1].0) {
        out.pop();
    }
    out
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
            let z_cup = seat_top(r.style, dims, s);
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
                let z_cr = seat_top(style, dims, s);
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
        // (Built by `crate::joint_tongue::build_tongue`; the builder never routes it here —
        // a degenerate pair, never a panic.)
        (JointKind::Tongue, _) => {
            let a = ir.boxed((0.0, sd), (0.0, sd), (0.0, sd));
            let b = ir.boxed((0.0, sd), (0.0, sd), (-sd, 0.0));
            (a, b)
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
            if j.lock().is_some_and(|l| l.shape == cur) {
                return Some((k, JointSide::Lock));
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

/// The builder feature shape of one side of a joint (`None`: a lockless joint's lock).
pub fn side_shape(spec: &JointSpec, side: JointSide) -> Option<ShapeId> {
    match side {
        JointSide::Mover => Some(spec.mover),
        JointSide::Receiver => Some(spec.receiver),
        JointSide::Lock => spec.lock().map(|l| l.shape),
    }
}

/// The feature name of one side of a joint (`ball` / `socket` / `lock`, …).
pub fn side_name(spec: &JointSpec, side: JointSide) -> &'static str {
    let (m, r) = spec.feature_names();
    match side {
        JointSide::Mover => m,
        JointSide::Receiver => r,
        JointSide::Lock => "lock",
    }
}

// ---------------------------------------------------------------------------
// Bearing regions — joint-derived FEM loads (W7a, `joint_tension`)
// ---------------------------------------------------------------------------
//
// A chain link is loaded THROUGH its joints: the neighbour behind it holds it at one
// joint, the neighbour ahead pulls it at the other. `joint_tension(link, a, b, T)`
// turns that into an ordinary FEM load case (the same IR as `load_case`): a fixture on
// joint `a`'s BEARING PATCH and the force `T · (centre_b − centre_a)/|…|` on joint `b`'s.
//
// Where the partner presses (derived from the builder's geometry, never stated): the
// force ON the part at a joint is `f` (`−u` at `a`, `+u` at `b`, `u` = a → b). A
// RECEIVER (socket / barrel) is pushed by the partner's ball / pin on its cavity wall in
// the direction `f` from the joint centre; a MOVER (ball / pin) is pushed by the
// partner's cavity wall on its own surface on the side OPPOSITE to `f`. The contact
// direction `w` (joint frame) is therefore `f` for a receiver and `−f` for a mover, and
// the patch is the contact surface (cavity sphere / bore of `cavity_d`, or the ball /
// pin of `d`) within [`BEARING_HALF_ANGLE_DEG`] of `w` — and only where the receiver's
// RIGID SEAT is ([`seat_top`]): a snap joint's hooks are elastic fingers that hold only
// the proven pull-out force, a keyed joint's top is its slot, so a load that pulls the
// feature out through the opening has no bearing surface (`E0814`).

/// The half-angle of a joint's BEARING PATCH: the contact surface within this angle of
/// the contact direction carries the load, spread evenly. A ball or pin seated with a
/// running clearance first touches its cavity at one point; under load the contact
/// spreads over the conforming surfaces — a cosine pressure over the loaded half is the
/// classic pin-bearing model, a uniform patch of ±45° carries the same resultant through
/// the same point with a somewhat higher local pressure (conservative for the bearing
/// itself, and the load's line of action — what bends the necks and bars — is the same).
pub const BEARING_HALF_ANGLE_DEG: f64 = 45.0;

/// The bearing region's radial half-thickness, as a fraction of the sizing
/// `running_clearance`: the region is a shell `r ± band` around the contact surface, so
/// it selects that surface only (the clearance gap is the nearest other geometry).
pub const BEARING_BAND_CLEARANCE: f64 = 0.5;

/// The smallest bearing band (mm), for a near-zero running clearance.
pub const BEARING_BAND_MIN_MM: f64 = 0.02;

/// The top `z` of a receiver's RIGID SEAT in the joint frame (mm): a snap socket's cup /
/// a snap clip's cradle ends there (above it are the elastic fingers and their hooks),
/// a keyed housing / barrel at `z = 0` (above it is the slot). The SAME expression the
/// geometry builder ([`build_features`]) cuts the seat with.
pub fn seat_top(style: JointStyle, dims: &JointDims, s: &FdmSettings) -> f64 {
    match style {
        JointStyle::Keyed => 0.0,
        JointStyle::Snap { .. } => {
            let r_seat = dims.cavity_d / 2.0 + shell(s);
            (dims.hook_z + dims.opening / 2.0
                - r_seat
                - std::f64::consts::SQRT_2 * s.print_in_place_clearance.value
                - 1e-3)
                .min(0.0)
        }
    }
}

/// One joint feature's BEARING PATCH in a joint-derived load case.
#[derive(Clone, Debug, PartialEq)]
pub struct Bearing {
    /// The joint ([`Design::joints`] index).
    pub joint: usize,
    /// Which feature of the joint the part carries.
    pub side: JointSide,
    /// The joint centre, in the part's modelling frame (mm).
    pub centre: [f64; 3],
    /// The contact direction from the joint centre, in the JOINT frame (unit).
    pub contact: [f64; 3],
    /// The same direction in the part's modelling frame (unit).
    pub contact_part: [f64; 3],
    /// The contact surface's radius (mm): the ball / pin (`d / 2`) on a mover, the
    /// cavity / bore (`cavity_d / 2`) on a receiver.
    pub radius: f64,
    /// The region solid selecting the patch, in the part's modelling frame.
    pub region: ShapeId,
}

/// A chain-tension load case derived from two joints of one part.
#[derive(Clone, Debug, PartialEq)]
pub struct TensionBearings {
    /// The held joint (`a`): its patch is the fixture.
    pub fixture: Bearing,
    /// The pulled joint (`b`): its patch carries the force.
    pub force: Bearing,
    /// The tension direction `u` (part frame, unit): joint centre `a` → joint centre `b`.
    pub direction: [f64; 3],
    /// The force on `b`'s patch: `tension · u` (N, part frame).
    pub force_vector: [f64; 3],
}

/// Which argument of `joint_tension(part, a, b, tension)` a [`TensionError`] is about.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TensionArg {
    /// The held feature `a`.
    A,
    /// The pulled feature `b`.
    B,
    /// The tension.
    Tension,
}

/// Why a joint-derived load case cannot be built (`E0803` / `E0813` / `E0814`).
#[derive(Clone, Debug, PartialEq)]
pub struct TensionError {
    /// The E-code.
    pub code: &'static str,
    /// The message (names the feature and the fix).
    pub message: String,
    /// The argument it is about.
    pub at: TensionArg,
}

/// Whether `feature` is MATERIAL of `part` in the part's own frame: reachable from
/// `part` through booleans (every operand of a `fuse` / `union` / `intersect`, the base
/// of a `cut`) and local modifiers (fillets, chamfers, shells — their base) only. A
/// feature reached through a `move` / `rotate` / `mirror` / pattern is in another frame
/// (and a cut's TOOL is not material), so it does not count.
pub fn part_contains(design: &Design, part: ShapeId, feature: ShapeId) -> bool {
    use crate::ir::ShapeKind as K;
    let mut seen = vec![false; design.shapes.len()];
    let mut stack = vec![part];
    while let Some(id) = stack.pop() {
        if id == feature {
            return true;
        }
        let Some(s) = design.shapes.get(id.0) else {
            continue;
        };
        if std::mem::replace(&mut seen[id.0], true) {
            continue;
        }
        match s.kind {
            K::Union | K::Fuse | K::Intersect => stack.extend(s.inputs.iter().copied()),
            K::Cut
            | K::CutOpt
            | K::Fillet { .. }
            | K::Chamfer { .. }
            | K::FilletIn { .. }
            | K::ChamferIn { .. }
            | K::FilletEdges { .. }
            | K::ChamferEdges { .. }
            | K::Shell { .. } => stack.extend(s.inputs.first().copied()),
            _ => {}
        }
    }
    false
}

/// The `move` / `rotate` steps that placed `placed` from the builder feature `base`, in
/// application order (`None` when `placed` is not `base` placed by those only).
fn placement_chain(
    design: &Design,
    base: ShapeId,
    placed: ShapeId,
) -> Option<Vec<crate::ir::ShapeKind>> {
    let mut chain = Vec::new();
    let mut cur = placed;
    for _ in 0..=design.shapes.len() {
        if cur == base {
            chain.reverse();
            return Some(chain);
        }
        let s = design.shapes.get(cur.0)?;
        match s.kind {
            crate::ir::ShapeKind::Translate { .. } | crate::ir::ShapeKind::Rotate { .. } => {
                chain.push(s.kind.clone());
                cur = *s.inputs.first()?;
            }
            _ => return None,
        }
    }
    None
}

fn unit(v: [f64; 3]) -> Option<[f64; 3]> {
    let n = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    (n.is_finite() && n > 1e-12).then(|| [v[0] / n, v[1] / n, v[2] / n])
}

/// The bearing patch of the placed feature `placed` (joint `k`, `side`) loaded by the
/// force direction `f` (part frame, unit) — the region solid in the part's frame.
fn bearing(
    design: &mut Design,
    k: usize,
    side: JointSide,
    placed: ShapeId,
    f: [f64; 3],
    (label, at): (&str, TensionArg),
    span: Span,
) -> Result<Bearing, TensionError> {
    let bad = |code: &'static str, message: String| TensionError { code, message, at };
    let spec = design.joints[k].clone();
    if spec.kind == JointKind::Tongue {
        return Err(bad(
            "E0813",
            format!(
                "`{label}` is a tongue snap's feature: a tongue joint is a rigid attachment, not                  a chain joint — load its part with `load_case` and an explicit `force`"
            ),
        ));
    }
    let base = match side {
        JointSide::Mover => spec.mover,
        JointSide::Receiver => spec.receiver,
        // W5c: a lock collar bears no chain tension (its push on the fingers is radial).
        JointSide::Lock => {
            return Err(bad(
                "E0813",
                format!(
                    "`{label}` is a joint's lock collar, which carries no chain tension: pass the \
                     placed socket or ball the tension runs through"
                ),
            ))
        }
    };
    let frame = placed_joint_frame(design, base, placed).map_err(|e| {
        bad(
            "E0813",
            format!("the joint frame of `{label}` cannot be derived: {e}"),
        )
    })?;
    let chain = placement_chain(design, base, placed).ok_or_else(|| {
        bad(
            "E0813",
            format!("`{label}` is not a joint feature placed by `move` / `rotate` only"),
        )
    })?;
    // f in the joint frame: Rᵀ f (the frame maps joint vectors into the part frame).
    let r = frame.rot;
    let fj = [
        r[0][0] * f[0] + r[1][0] * f[1] + r[2][0] * f[2],
        r[0][1] * f[0] + r[1][1] * f[1] + r[2][1] * f[2],
        r[0][2] * f[0] + r[1][2] * f[1] + r[2][2] * f[2],
    ];
    let sign = if side == JointSide::Receiver {
        1.0
    } else {
        -1.0
    };
    let mut w = [sign * fj[0], sign * fj[1], sign * fj[2]];
    let (mover_name, receiver_name) = spec.kind.feature_names();
    let feature = if side == JointSide::Mover {
        mover_name
    } else {
        receiver_name
    };
    if spec.kind == JointKind::Hinge {
        if w[0].abs() > 1e-6 {
            return Err(bad(
                "E0814",
                format!(
                    "the tension pulls the hinge {feature} `{label}` along its axis ({}° out \
                     of the plane across the pin): a hinge bears a load across its pin, its \
                     cheeks are not a thrust bearing; orient the hinges so the chain pulls \
                     across their axes (joint `+X` perpendicular to the line between the joint \
                     centres)",
                    deg(w[0].abs().min(1.0).asin())
                ),
            ));
        }
        w = unit([0.0, w[1], w[2]]).unwrap_or([0.0, 0.0, -1.0]);
    }
    let dm = spec.dims;
    let s = spec.sizing;
    let rcav = dm.cavity_d / 2.0;
    let seat = seat_top(spec.style, &dm, &s);
    if w[2] * rcav > seat + 1e-9 {
        let above = w[2].clamp(-1.0, 1.0).asin() - (seat / rcav).clamp(-1.0, 1.0).asin();
        let through = match spec.style {
            JointStyle::Keyed => "its slot, which bears nothing".to_string(),
            JointStyle::Snap { .. } => format!(
                "its elastic hooks, which hold only the snap pull-out force (the `hold` of \
                 {}N), not a chain tension",
                num(spec.hold)
            ),
        };
        return Err(bad(
            "E0814",
            format!(
                "the tension pulls the {feature} `{label}` toward its joint's OPENING: the \
                 contact lies {}° above the rim of the {} seat (joint frame `+Z` is the \
                 opening axis), so the load would go through {through}; orient the joint so \
                 the chain pulls ACROSS its opening axis (as a chain of hanging balls does: \
                 the opening up, the pull horizontal) or into its seat",
                deg(above),
                spec.kind.name()
            ),
        ));
    }
    let radius = if side == JointSide::Receiver {
        rcav
    } else {
        dm.d / 2.0
    };
    let band = (BEARING_BAND_CLEARANCE * s.running_clearance.value).max(BEARING_BAND_MIN_MM);
    let phi = BEARING_HALF_ANGLE_DEG.to_radians();
    let mut ir = Ir {
        design,
        span,
        axis: None,
    };
    let e = radius + band + 1.0;
    let shell = match spec.kind {
        JointKind::Ball => {
            let outer = ir.sphere(2.0 * (radius + band));
            let inner = ir.sphere(2.0 * (radius - band));
            ir.cut(outer, inner)
        }
        // (Rejected above: a tongue carries no chain tension.)
        JointKind::Hinge | JointKind::Tongue => {
            let half = dm.length / 2.0;
            let outer = ir.cyl_x(2.0 * (radius + band), -half, half);
            let inner = ir.cyl_x(2.0 * (radius - band), -half - 1.0, half + 1.0);
            ir.cut(outer, inner)
        }
    };
    // The cap {p · w ≥ radius·cos φ}: a slab built about +Z, turned onto w.
    let slab = ir.boxed((-e, e), (-e, e), (radius * phi.cos(), e));
    let axis = [-w[1], w[0], 0.0];
    let cap = if axis[0].hypot(axis[1]) > 1e-12 {
        ir.rot(slab, axis, w[2].clamp(-1.0, 1.0).acos())
    } else if w[2] > 0.0 {
        slab
    } else {
        ir.rot(slab, [1.0, 0.0, 0.0], std::f64::consts::PI)
    };
    let below = ir.boxed((-e, e), (-e, e), (-e, seat + band));
    let patch = ir.intersect(shell, cap);
    let mut region = ir.intersect(patch, below);
    for kind in chain {
        region = design.add_shape(kind, span, vec![region]);
    }
    let contact_part = [
        r[0][0] * w[0] + r[0][1] * w[1] + r[0][2] * w[2],
        r[1][0] * w[0] + r[1][1] * w[1] + r[1][2] * w[2],
        r[2][0] * w[0] + r[2][1] * w[1] + r[2][2] * w[2],
    ];
    Ok(Bearing {
        joint: k,
        side,
        centre: frame.trans,
        contact: w,
        contact_part,
        radius,
        region,
    })
}

/// Derive a chain-tension load case on `part` from its two joint features (W7a): `a`
/// (held: the fixture) and `b` (pulled with `tension` N toward `b`, away from `a`). Both
/// must be placed builder features (`move` / `rotate` of a `j.socket` / `j.ball` /
/// `j.barrel` / `j.pin`) fused into `part`. `labels` are the arguments' names for the
/// messages. Adds the two region solids to the design (pure IR; nothing runs).
pub fn tension_bearings(
    design: &mut Design,
    part: ShapeId,
    a: ShapeId,
    b: ShapeId,
    tension: f64,
    labels: (&str, &str),
    span: Span,
) -> Result<TensionBearings, TensionError> {
    if !(tension.is_finite() && tension > 0.0) {
        return Err(TensionError {
            code: "E0803",
            message: format!(
                "the chain tension must be a positive force, got {}N (a chain only pulls; \
                 model a push with `load_case`)",
                num(tension)
            ),
            at: TensionArg::Tension,
        });
    }
    let traced = |x: ShapeId, label: &str, at: TensionArg| {
        trace_feature(design, x).ok_or_else(|| TensionError {
            code: "E0813",
            message: format!(
                "`{label}` is not a joint feature: pass the PLACED feature of a \
                 `ball_joint` / `hinge_joint` (e.g. `let rear = move(j.socket, …);`, fused \
                 into the part), not the part or another solid"
            ),
            at,
        })
    };
    let (ka, sa) = traced(a, labels.0, TensionArg::A)?;
    let (kb, sb) = traced(b, labels.1, TensionArg::B)?;
    for (x, label, at) in [(a, labels.0, TensionArg::A), (b, labels.1, TensionArg::B)] {
        if !part_contains(design, part, x) {
            return Err(TensionError {
                code: "E0813",
                message: format!(
                    "`{label}` is not material of the loaded part: fuse the placed feature \
                     into it in the part's own frame (a feature reached only through a later \
                     `move` / `rotate`, or a cut's tool, does not count)"
                ),
                at,
            });
        }
    }
    let frame_of = |x: ShapeId, k: usize, side: JointSide, label: &str, at: TensionArg| {
        let spec = &design.joints[k];
        let base = side_shape(spec, side).unwrap_or(spec.receiver);
        placed_joint_frame(design, base, x).map_err(|e| TensionError {
            code: "E0813",
            message: format!("the joint frame of `{label}` cannot be derived: {e}"),
            at,
        })
    };
    let ca = frame_of(a, ka, sa, labels.0, TensionArg::A)?.trans;
    let cb = frame_of(b, kb, sb, labels.1, TensionArg::B)?.trans;
    let gap = [cb[0] - ca[0], cb[1] - ca[1], cb[2] - ca[2]];
    let u = unit(gap)
        .filter(|_| (gap[0] * gap[0] + gap[1] * gap[1] + gap[2] * gap[2]).sqrt() > 1e-6)
        .ok_or_else(|| TensionError {
            code: "E0813",
            message: format!(
                "`{}` and `{}` share one joint centre: a tension runs between the part's TWO \
                 joints (the one it is held by and the one it is pulled by)",
                labels.0, labels.1
            ),
            at: TensionArg::B,
        })?;
    let fixture = bearing(
        design,
        ka,
        sa,
        a,
        [-u[0], -u[1], -u[2]],
        (labels.0, TensionArg::A),
        span,
    )?;
    let force = bearing(design, kb, sb, b, u, (labels.1, TensionArg::B), span)?;
    Ok(TensionBearings {
        fixture,
        force,
        direction: u,
        force_vector: [tension * u[0], tension * u[1], tension * u[2]],
    })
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
        (JointKind::Tongue, _) => format!(
            "Snap {who} and {onto} together: push the tongue straight up through the {r}'s slot \
             until both hooks click into its hole (tongue snap_locked — locked by its own \
             geometry, no lock part)."
        ),
        (_, JointStyle::Snap { .. }) if spec.lock().is_some() => format!(
            "Snap {who} and {onto} together: with the {r}'s lock collar parked at its base, \
             press the {} straight into the {r} until its fingers spring back over it ({} \
             snap_locked) — then slide the collar up to lock it.",
            spec.feature_names().0,
            if spec.ext.peg {
                "peg"
            } else {
                spec.kind.name()
            }
        ),
        (_, JointStyle::Snap { .. }) => format!(
            "Snap {who} and {onto} together: press the {m} straight into the {r} until its \
             fingers spring back over it ({} {}).",
            spec.kind.name(),
            spec.style.ident()
        ),
    }
}

/// The assembly-instruction text for a locked joint's COLLAR `who` on its socket's part
/// `onto` (W5c): parked before the snap, locked after it.
pub fn lock_step_text(spec: &JointSpec, who: &str, onto: &str) -> String {
    let travel = spec.lock().map(|l| l.dims.travel).unwrap_or(0.0);
    format!(
        "Lock {who} on {onto}: BEFORE the {m} goes in, push the collar down over the socket's \
         finger tips (pockets over the pawls) until it rests on the flange; AFTER the snap, \
         slide it up {}mm until it clicks over the detent bumps and stops at the ledges \
         (locked: the {m} is then held by the hooks' strength).",
        num(travel),
        m = spec.feature_names().0
    )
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
/// Lipschitz-bounded sampling: `lower(centre, ρ, f(centre))` is a SOUND lower bound of
/// `f` over the box, where `ρ = radius(half_widths, centre)` bounds the (pose) distance
/// from the centre (for an `L`-Lipschitz `f`: `f(centre) − L·ρ`; tighter monotone
/// bounds are allowed). A box whose bound clears the threshold is proven; a centre below it is a counterexample (`Fail`); otherwise the box is split in
/// two along the parameter whose halving shrinks `ρ` most. Sound by construction — a
/// thin dip cannot slip between samples, because a box is only accepted when its slack
/// says no dip below the threshold can exist inside it. Deterministic (fixed split
/// order, a LIFO stack); bounded by `budget` box evaluations (then `Indeterminate`).
pub fn certify_min(
    lo: [f64; 3],
    hi: [f64; 3],
    threshold: f64,
    mut lower: impl FnMut(&[f64; 3], f64, f64) -> f64,
    radius: impl Fn(&[f64; 3], &[f64; 3]) -> f64,
    mut f: impl FnMut(&[f64; 3]) -> f64,
    budget: usize,
) -> Certified {
    let mut stack: Vec<([f64; 3], [f64; 3])> = vec![(lo, hi)];
    let mut evaluated = 0usize;
    let mut proven = f64::INFINITY;
    // Float noise must not turn an exact-boundary value into a counterexample.
    let threshold_lo = threshold - 1e-9 * threshold.abs().max(1.0);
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
        if v < threshold_lo {
            return Certified::Fail { value: v, at: c };
        }
        let rho = radius(&h, &c);
        let bound = lower(&c, rho, v);
        if bound >= threshold_lo {
            proven = proven.min(bound);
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
        lower_bound: if proven.is_finite() { proven } else { worst },
        worst,
        at: worst_at,
    }
}

/// A pose-distance bound `(half_widths, centre) -> radians` (see [`certify_min`]).
pub type PoseRadius = fn(&[f64; 3], &[f64; 3]) -> f64;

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

/// [`flatted_width`] as a function of `|n·u|` alone (non-increasing in it).
pub fn flatted_width_at(d: f64, w: f64, cos_a: f64) -> f64 {
    let cos_a = cos_a.clamp(0.0, 1.0);
    let cos_b = (w / d).clamp(0.0, 1.0);
    if cos_a <= cos_b {
        return d;
    }
    d * (cos_a.acos() - cos_b.acos()).cos()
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

/// The SWING–TWIST decomposition of a mover rotation `r` (joint frame, row-major) as
/// [`ball_pose`] composes it: `(tilt φ, direction ψ, twist τ)` with `r = swing(φ, ψ) ·
/// Rz(τ)`. For W6's kinematic checks (is a link pose inside the joint's range?).
pub fn swing_twist(r: &[[f64; 3]; 3]) -> (f64, f64, f64) {
    // The mover's +Z after the rotation.
    let a = [r[0][2], r[1][2], r[2][2]];
    let tilt = a[2].clamp(-1.0, 1.0).acos();
    let psi = if tilt < 1e-12 { 0.0 } else { a[1].atan2(a[0]) };
    // Undo the swing and read the remaining rotation about Z.
    let swing = ball_pose(tilt, psi, 0.0);
    let st = [
        [swing[0][0], swing[1][0], swing[2][0]],
        [swing[0][1], swing[1][1], swing[2][1]],
        [swing[0][2], swing[1][2], swing[2][2]],
    ];
    let tw = matmul(&st, r);
    let tau = tw[1][0].atan2(tw[0][0]);
    (tilt, psi, tau)
}

/// How far (rad) a mover pose / hinge angle lies INSIDE the joint's operating range:
/// `>= 0` inside, `< 0` outside by that much. Ball: `r` is the mover rotation in the
/// joint frame; hinge: the angle about `+X` (read from `r`).
pub fn range_margin(spec: &JointSpec, r: &[[f64; 3]; 3]) -> f64 {
    match spec.range {
        JointRange::Ball { tilt, twist } => {
            let (t, _, tau) = swing_twist(r);
            let tw = if twist >= std::f64::consts::PI {
                f64::INFINITY
            } else {
                twist - tau.abs()
            };
            (tilt - t).min(tw)
        }
        JointRange::Hinge { lo, hi } => {
            let a = r[2][1].atan2(r[1][1]);
            // The hinge angle nearest the range (angles wrap every full turn).
            let mid = (lo + hi) / 2.0;
            let k = ((mid - a) / std::f64::consts::TAU).round();
            let a = a + k * std::f64::consts::TAU;
            (a - lo).min(hi - a)
        }
    }
}

// ---------------------------------------------------------------------------
// The joint sites of a design + the analytic proofs
// ---------------------------------------------------------------------------

/// One `joint(...)` connector as the proofs see it: the spec, the two parts and their
/// RESOLVED manufacturing (with the build direction, `print_up`), and the joint axis in
/// the receiver part's modelling frame.
#[derive(Clone, Debug)]
pub struct JointSite {
    /// Index into [`Design::connectors`].
    pub connector: usize,
    /// Index into [`Design::joints`].
    pub joint: usize,
    /// The deliverable graph the joint was resolved in (index into the graphs passed to
    /// [`joint_sites_over`] / [`deliverable_graphs`]; `0` for a single graph or an
    /// unjoined joint). [`Self::receiver`] / [`Self::mover`] index THAT graph's members.
    pub scope: usize,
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
    /// The joint `+X` in the MOVER part's frame, if derivable (W5d: a tongue printed flat).
    pub mover_x: Option<[f64; 3]>,
    /// W5c: the joint's LOCK collar, when its `joint(...)` named one.
    pub lock: Option<LockSite>,
    /// The `joint(...)` call.
    pub span: Span,
}

/// Where a locked joint's collar is in the assembly (see [`JointSite::lock`]).
#[derive(Clone, Debug)]
pub struct LockSite {
    /// Index into [`Design::connectors`] of the [`crate::ir::ConnectorKind::Lock`].
    pub connector: usize,
    /// The collar's member (index into the assembly graph), if it is one.
    pub member: Option<usize>,
    /// The collar part's display name.
    pub name: String,
    /// The collar part's resolved manufacturing.
    pub mfg: crate::ir::PartManufacturing,
    /// The joint `+Z` in the collar part's frame, if derivable (its print orientation).
    pub axis: Option<[f64; 3]>,
}

/// Every `joint(...)` connector of the design, in connector order, resolved against the
/// assembly graph (its members, names and manufacturing).
pub fn joint_sites(design: &Design, graph: &crate::assembly::AssemblyGraph) -> Vec<JointSite> {
    joint_sites_over(design, std::slice::from_ref(graph))
}

/// The connector graphs the joint proofs run over: one per EMITTED deliverable
/// (`roots`, the `emit`s' shapes in emit order; a root emitted twice counts once), so a
/// design with several `emit`s proves every joint inside the deliverable that holds it
/// (B4: the single inferred root — the LAST unconsumed shape — made every joint of an
/// earlier `emit` look unjoined, `E0723`). With no roots, the design's inferred root
/// ([`crate::assembly::build_graph`]) — what a single-deliverable caller means.
///
/// A joint held by several deliverables (a sub-assembly emitted on its own AND inside a
/// bigger one) is proven once, in the first graph that holds it; the design's inferred
/// root, when it is one of the emits, comes first — so the single-deliverable commands
/// (`datum assembly`) see the same rows.
pub fn deliverable_graphs(
    design: &Design,
    roots: &[ShapeId],
) -> Vec<crate::assembly::AssemblyGraph> {
    deliverables(design, roots)
        .into_iter()
        .map(|(_, g)| g)
        .collect()
}

/// [`deliverable_graphs`] with each graph's deliverable root (`None` for the inferred
/// root of a caller that names none).
fn deliverables(
    design: &Design,
    roots: &[ShapeId],
) -> Vec<(Option<ShapeId>, crate::assembly::AssemblyGraph)> {
    let mut seen = std::collections::BTreeSet::new();
    let mut ordered: Vec<ShapeId> = roots.iter().copied().filter(|r| seen.insert(*r)).collect();
    if let Some(root) = crate::history::assembly_root(design) {
        if let Some(i) = ordered.iter().position(|&r| r == root) {
            let r = ordered.remove(i);
            ordered.insert(0, r);
        }
    }
    if ordered.is_empty() {
        return vec![(None, crate::assembly::build_graph(design))];
    }
    ordered
        .into_iter()
        .map(|r| (Some(r), crate::assembly::build_graph_for(design, r)))
        .collect()
}

/// [`joint_sites`] over several deliverables' graphs ([`deliverable_graphs`]): each joint
/// connector, in connector order, resolved in the FIRST graph that joins two of its
/// members ([`JointSite::scope`] names it). A joint no graph joins is unjoined (no
/// members — `E0723` at `check`).
pub fn joint_sites_over(
    design: &Design,
    graphs: &[crate::assembly::AssemblyGraph],
) -> Vec<JointSite> {
    let resolver = design.manufacturing_resolver();
    let names: Vec<Vec<String>> = graphs
        .iter()
        .map(|g| crate::assembly::member_display_names(design, g))
        .collect();
    let mut out = Vec::new();
    for (ci, conn) in design.connectors.iter().enumerate() {
        let Some(k) = conn.kind.joint() else { continue };
        let found = graphs
            .iter()
            .enumerate()
            .find_map(|(gi, g)| g.edges.iter().find(|e| e.connector == ci).map(|e| (gi, e)));
        let scope = found.map(|(gi, _)| gi).unwrap_or(0);
        let empty = crate::assembly::AssemblyGraph::default();
        let graph = graphs.get(scope).unwrap_or(&empty);
        let no_names = Vec::new();
        let names = names.get(scope).unwrap_or(&no_names);
        // The connector was built receiver-first: interface `a` is the receiver's, and
        // a graph edge's `a` is always the member owning the connector's interface `a`
        // (in that graph — [`crate::assembly::build_graph_for`] numbers its own members).
        let (recv, mov) = match found {
            Some((_, e)) => (Some(e.a), Some(e.b)),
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
        let mover_x = crate::assembly::interface_member_frame(design, conn.b, ms)
            .ok()
            .flatten()
            .map(|t| t.apply_dir([1.0, 0.0, 0.0]));
        // W5c: the collar's connector (a `Lock` kind of the same builder, recorded by the
        // same `joint(...)` call: it shares this joint's receiver interface — one builder
        // may serve many joints, each with its own collar), if one was joined.
        let lock = design
            .connectors
            .iter()
            .enumerate()
            .find(|(_, c)| c.kind.lock() == Some(k) && c.a == conn.a)
            .map(|(li, lc)| {
                let edge = graph.edges.iter().find(|e| e.connector == li);
                let member = edge.and_then(|e| {
                    let owner = crate::assembly::interface_owner(design, lc.b);
                    if owner == Some(e.a) {
                        Some(e.a)
                    } else if owner == Some(e.b) {
                        Some(e.b)
                    } else {
                        None
                    }
                });
                let ls = shape_of(member, lc.b);
                LockSite {
                    connector: li,
                    member,
                    name: name(member, "the lock collar"),
                    mfg: resolver.part(ls),
                    axis: crate::assembly::interface_member_frame(design, lc.b, ls)
                        .ok()
                        .flatten()
                        .map(|t| t.z_axis()),
                }
            });
        out.push(JointSite {
            connector: ci,
            joint: k,
            scope,
            receiver: recv,
            mover: mov,
            names: (
                name(recv, "the receiving part"),
                name(mov, "the moving part"),
            ),
            receiver_mfg: resolver.part(rs),
            mover_mfg: resolver.part(ms),
            receiver_axis,
            mover_x,
            lock,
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
    pub(crate) fn pass(margin: Option<f64>, detail: String) -> ProofLine {
        ProofLine {
            status: Status::Pass,
            margin,
            detail,
            code: "",
            fix: String::new(),
        }
    }
    pub(crate) fn fail(
        code: &'static str,
        margin: Option<f64>,
        detail: String,
        fix: String,
    ) -> ProofLine {
        ProofLine {
            status: Status::Fail,
            margin,
            detail,
            code,
            fix,
        }
    }
    pub(crate) fn indeterminate(detail: String, fix: String) -> ProofLine {
        ProofLine {
            status: Status::Indeterminate,
            margin: None,
            detail,
            code: "W0721",
            fix,
        }
    }
    pub(crate) fn not_run(why: &str) -> ProofLine {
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
    /// Snap: the worst-case finger numbers (the proven pull-out force is printed next to
    /// the required hold).
    pub snap: Option<SnapNumbers>,
    /// Ball joints: the PHYSICAL tilt stop (the neck meets the socket rim, worst case) and
    /// — when retention fails at a REACHABLE pose beyond the operating range — that pose
    /// (review 5: retention must hold wherever the joint can be moved without force).
    pub reach: Option<Reach>,
    /// W5c: a locked joint's LOCK proof (the collar: parked clear of the snap, its
    /// detent, its stop, its push forces, no axial unlock force). `None` for an elastic
    /// joint and for a locked one whose collar is not joined (UNLOCKED — `W0724`).
    pub lock: Option<ProofLine>,
    /// W5c: a locked joint's numbers (the locked capacity by strength, the detent, the
    /// elastic hold of the hook fingers) and whether the collar is joined.
    pub locked: Option<crate::joint_lock::LockProofNumbers>,
    /// W5d: a tongue snap's numbers (its locked capacity by strength, its fit play).
    pub tongue: Option<crate::joint_tongue::TongueNumbers>,
}

/// What lies between a ball joint's operating range and its physical stop.
#[derive(Clone, Debug, PartialEq)]
pub struct Reach {
    /// The largest tilt (rad) the neck can reach before it touches the rim (worst case).
    pub stop: f64,
    /// A reachable pose (words) where retention fails, if any.
    pub escape: Option<String>,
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
        if let Some(l) = &self.lock {
            s = worst(s, l.status);
        }
        s
    }

    /// The proof with every PASSING verdict voided by the feature-integrity failure
    /// `by`: on altered geometry the analytic (beam / retention / free-motion) model
    /// proves nothing, so each such line becomes a FAIL carrying `by`'s code.
    pub fn voided(mut self, by: &ProofLine) -> Self {
        let detail = format!(
            "NOT CERTIFIED — the joint's features are not the builder's in these parts \
             ({}: see `intact`); the analytic model describes the builder's features only",
            by.code
        );
        for l in [&mut self.assembleable, &mut self.retained, &mut self.free]
            .into_iter()
            .chain(self.lock.as_mut())
        {
            if l.status == Status::Pass {
                *l = ProofLine::fail(by.code, None, detail.clone(), by.fix.clone());
            }
        }
        self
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
        snap: None,
        reach: None,
        lock: None,
        locked: None,
        tongue: None,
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
    let mut snap = None;
    let free = prove_free(spec, &tol);
    let reach = reach_of(spec, &tol);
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
            // The fingers' bending strain runs ACROSS the layers unless the joint axis
            // lies in the receiver's layer plane — normal to its BUILD direction, the
            // part's print orientation (`print_up`, W7 B7; default its `+Z`).
            let up = site.receiver_mfg.print_up;
            let across = site
                .receiver_axis
                .map(|z| (z[0] * up[0] + z[1] * up[1] + z[2] * up[2]).abs() > 1e-6)
                .unwrap_or(true);
            if let Some(lk) = spec.lock() {
                return prove_locked_analytic(spec, site, &tol, mat, across, lk, free, reach);
            }
            // W5d: a tongue snap — its seat printed `+z` up (the joint's `−Z` its build
            // direction), its tongue lying flat (the joint's `X` its build direction).
            if let Some(ts) = spec.tongue() {
                let up = site.receiver_mfg.print_up;
                let seat_upright = site
                    .receiver_axis
                    .map(|z| z[0] * up[0] + z[1] * up[1] + z[2] * up[2] <= -1.0 + 1e-6)
                    .unwrap_or(false);
                let mup = site.mover_mfg.print_up;
                let tongue_flat = site
                    .mover_x
                    .map(|x| (x[0] * mup[0] + x[1] * mup[1] + x[2] * mup[2]).abs() >= 1.0 - 1e-6)
                    .unwrap_or(false);
                return crate::joint_tongue::prove_tongue(
                    spec,
                    ts,
                    tol.tm,
                    tol.tr,
                    mat,
                    site.mover_mfg.material,
                    across,
                    seat_upright,
                    tongue_flat,
                    rname,
                );
            }
            snap = snap_numbers(spec, tol.tm, tol.tr, mat, repeated, across);
            prove_snap(spec, &tol, mat, repeated, across, rname)
        }
    };
    AnalyticProof {
        setup,
        assembleable,
        retained,
        free,
        escape,
        snap,
        reach,
        lock: None,
        locked: None,
        tongue: None,
    }
}

/// W5c: the analytic proofs of a LOCKED joint (`snap_locked` ball / peg) — see
/// [`crate::joint_lock`]. Assembleable = the hook fingers' elastic snap (their count
/// only); retained = the LOCKED retention (geometry + strength) when the collar is
/// joined, else the elastic hold against `hold` (UNLOCKED, `W0724`); the lock line; a
/// peg's key fins in `free`.
#[allow(clippy::too_many_arguments)]
fn prove_locked_analytic(
    spec: &JointSpec,
    site: &JointSite,
    tol: &Tol,
    mat: &'static Material,
    across: bool,
    lk: &crate::joint_lock::LockSpec,
    free: ProofLine,
    reach: Option<Reach>,
) -> AnalyticProof {
    use crate::joint_lock as jl;
    let rname = &site.names.0;
    let ld = &lk.dims;
    // A peg's key fins block every tilt: no reach beyond its (zero) range.
    let reach = if spec.ext.peg { None } else { reach };
    let share = ld.hook_fingers as f64 / spec.dims.fingers.max(1) as f64;
    let snap = snap_numbers(spec, tol.tm, tol.tr, mat, false, across).map(|mut sn| {
        sn.insertion_force *= share;
        sn.pullout_force *= share;
        sn
    });
    let free0 = free.clone();
    let base = |setup: Option<ProofLine>| AnalyticProof {
        setup: setup.clone(),
        assembleable: setup.clone().unwrap_or_else(|| ProofLine::not_run("setup")),
        retained: setup.clone().unwrap_or_else(|| ProofLine::not_run("setup")),
        free: free0.clone(),
        escape: None,
        snap,
        reach: reach.clone(),
        lock: None,
        locked: None,
        tongue: None,
    };
    let Some(sn) = snap else {
        let line = ProofLine::indeterminate(
            format!(
                "`{}` tabulates no permissible snap strain, so the finger sizing cannot be proven                  analytically",
                mat.ident
            ),
            "print the socket in pla / petg / abs".to_string(),
        );
        return base(Some(line));
    };
    let (assembleable, elastic_retained, _) =
        prove_snap_with(spec, tol, mat, false, across, rname, sn);
    let free = if spec.ext.peg {
        let keys = jl::prove_peg_keys(
            &spec.dims,
            ld,
            jl::LockTol {
                tm: tol.tm,
                tr: tol.tr,
                tl: tol.tr,
            },
        );
        if keys.status == Status::Pass && free.status == Status::Pass {
            let margin = match (free.margin, keys.margin) {
                (Some(a), Some(b)) => Some(a.min(b)),
                (a, b) => a.or(b),
            };
            ProofLine::pass(margin, format!("{}; {}", free.detail, keys.detail))
        } else if keys.status != Status::Pass {
            keys
        } else {
            free
        }
    } else {
        free
    };
    // UNLOCKED: the collar is not joined — the joint is the elastic snap only.
    let Some(ls) = &site.lock else {
        return AnalyticProof {
            assembleable,
            retained: elastic_retained,
            free,
            ..base(None)
        };
    };
    // The collar's part must resolve FDM settings and a material (its hoop strength).
    let (Some(lfdm), Some(lmat)) = (ls.mfg.fdm, ls.mfg.material) else {
        let (code, what) = if ls.mfg.fdm.is_none() {
            ("E0725", "no FDM process")
        } else {
            ("E0726", "no material")
        };
        let line = ProofLine::fail(
            code,
            None,
            format!(
                "the lock collar `{}` of this {} has {what}: its fits and hoop strength depend on                  it",
                ls.name,
                spec.label()
            ),
            format!(
                "give it `process fdm;` (the design default) and a material: `{}.material = pla;`",
                ls.name
            ),
        );
        let mut p = base(Some(line));
        p.free = free;
        return p;
    };
    let tl = size_tolerance(&lfdm);
    // The collar's hoop lies in its layer plane only when its axis IS its build direction
    // (`print_up`, W7 B7; default its `+Z`) — any tilt and some hoop fibres cross layers.
    let lup = ls.mfg.print_up;
    let lock_across = ls
        .axis
        .map(|z| (z[0] * lup[0] + z[1] * lup[1] + z[2] * lup[2]).abs() < 1.0 - 1e-6)
        .unwrap_or(true);
    let mats = jl::LockMats {
        recv: jl::StrengthProps::of(mat),
        lock: jl::StrengthProps::of(lmat),
        mover: site
            .mover_mfg
            .material
            .map(jl::StrengthProps::of)
            .unwrap_or_else(jl::StrengthProps::weakest_filament),
        across,
        lock_across,
    };
    let (lock_line, locked_retained, numbers) = jl::prove_lock(
        spec,
        ld,
        jl::LockTol {
            tm: tol.tm,
            tr: tol.tr,
            tl,
        },
        &mats,
        mat,
        tol.m,
        reach.as_ref().map(|r| r.stop),
        {
            // Printed with its joint axis as its build direction (the DFM claim's case).
            let up = site.receiver_mfg.print_up;
            site.receiver_axis
                .map(|z| (z[0] * up[0] + z[1] * up[1] + z[2] * up[2]).abs() >= 1.0 - 1e-6)
                .unwrap_or(false)
        },
        rname,
    );
    AnalyticProof {
        setup: None,
        assembleable,
        retained: locked_retained,
        free,
        escape: None,
        snap,
        reach,
        lock: Some(lock_line),
        locked: Some(numbers),
        tongue: None,
    }
}

/// The value an unreachable pose reads in the reach certification (beyond any width).
const UNREACHABLE: f64 = 1.0e9;

/// A ball joint's PHYSICAL reach (review 5): the largest tilt at which the neck still
/// clears the rim (thin neck, wide opening, low lip — the worst case for "how far can
/// it go"), and for a keyed ball the Lipschitz-certified retention over every tilt up to
/// that stop in its direction (the slot is narrower across X than along Y) and the
/// operating twist. A snap ball's sphere is retained alike at every tilt. `None` for a
/// hinge (it has no tilt).
fn reach_of(spec: &JointSpec, t: &Tol) -> Option<Reach> {
    let JointRange::Ball { tilt, twist } = spec.range else {
        return None;
    };
    let dm = &spec.dims;
    let z = (dm.lip_top - t.tr / 2.0).max(0.0);
    let n = (dm.neck_d - t.tm).max(0.0) / 2.0;
    let (hx, hy) = match spec.style {
        JointStyle::Keyed => ((dm.opening + t.tr) / 2.0, (dm.length + t.tr) / 2.0),
        JointStyle::Snap { .. } => ((dm.opening + t.tr) / 2.0, (dm.opening + t.tr) / 2.0),
    };
    // Does the neck tilted by φ toward ψ still clear the aperture?
    let clears = |phi: f64, psi: f64| -> bool {
        let a = [phi.sin() * psi.cos(), phi.sin() * psi.sin(), phi.cos()];
        if a[2] <= 1e-9 {
            return false;
        }
        let ext = |ai: f64, half: f64| {
            z * ai.abs() / a[2] + n * (ai * ai + a[2] * a[2]).sqrt() / a[2] <= half
        };
        match spec.style {
            JointStyle::Keyed => ext(a[0], hx) && ext(a[1], hy),
            // A round opening: the farthest point of the neck section from the axis.
            JointStyle::Snap { .. } => z * phi.tan() + n / phi.cos() <= hx,
        }
    };
    let stop_toward = |psi: f64| -> f64 {
        let (mut lo, mut hi) = (tilt.min(1.5), 1.55_f64);
        if !clears(lo, psi) {
            return lo;
        }
        if clears(hi, psi) {
            return hi;
        }
        for _ in 0..50 {
            let mid = (lo + hi) / 2.0;
            if clears(mid, psi) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        lo
    };
    let stop = [0.0, std::f64::consts::FRAC_PI_2]
        .iter()
        .map(|&p| stop_toward(p))
        .fold(0.0, f64::max);
    let mut escape = None;
    if spec.style == JointStyle::Keyed && stop > tilt {
        let tw = twist.min(std::f64::consts::FRAC_PI_2 - 1e-6);
        let d_min = dm.d - t.tm;
        let w_min = dm.flats - t.tm;
        let threshold = dm.opening + t.tr + t.m;
        let cert = certify_min(
            [0.0, 0.0, -tw],
            [stop, std::f64::consts::TAU, tw],
            threshold,
            |c: &[f64; 3], rho: f64, _v: f64| {
                // A box wholly past the largest stop holds no reachable pose.
                if c[0] - rho > stop {
                    return UNREACHABLE;
                }
                let r = ball_pose(c[0], c[1], c[2]);
                flatted_width_at(d_min, w_min, (r[0][1].abs() + rho).min(1.0))
            },
            ball_pose_radius,
            |p: &[f64; 3]| {
                // Only REACHABLE poses count as counterexamples.
                if !clears(p[0], p[1]) {
                    return UNREACHABLE;
                }
                let r = ball_pose(p[0], p[1], p[2]);
                flatted_width(d_min, w_min, [r[0][1], r[1][1], r[2][1]], [1.0, 0.0, 0.0])
            },
            CERTIFY_BUDGET,
        );
        escape = match cert {
            Certified::Fail { at, .. } => Some(format!(
                "tilted {}° toward {}° with {}° of twist (reachable: the neck only meets the \
                 rim at {}°)",
                deg(at[0]),
                deg(at[1]),
                deg(at[2]),
                deg(stop)
            )),
            Certified::Indeterminate { .. } => Some(format!(
                "possibly beyond the {}° operating tilt (retention up to the {}° stop could not \
                 be decided)",
                deg(tilt),
                deg(stop)
            )),
            Certified::Pass { .. } => None,
        };
    }
    Some(Reach { stop, escape })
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
    if m >= -EXACT_EPS {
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
    let assembleable = if am >= -EXACT_EPS {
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
            // The width only depends on |n·X| (non-increasing in it), and |n·X| moves by
            // at most ρ over a box: a sound, tight lower bound.
            let lower = |c: &[f64; 3], rho: f64, _v: f64| -> f64 {
                let r = ball_pose(c[0], c[1], c[2]);
                let g = (r[0][1].abs() + rho).min(1.0);
                flatted_width_at(d_min, w_min, g)
            };
            let cert = certify_min(
                [0.0, 0.0, -tw],
                [tilt, std::f64::consts::TAU, tw],
                threshold,
                lower,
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
            let lower = |p: &[f64; 3], rho: f64, _v: f64| -> f64 {
                let g = ((p[0] - c).sin().abs() + rho).min(1.0);
                flatted_width_at(d_min, w_min, g)
            };
            let cert = certify_min(
                [lo, 0.0, 0.0],
                [hi, 0.0, 0.0],
                threshold,
                lower,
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
            JointKind::Ball | JointKind::Tongue => format!(
                "tilt {}° toward {}°, twist {}°",
                deg(p[0]),
                deg(p[1]),
                deg(p[2])
            ),
            JointKind::Hinge => format!("angle {}°", deg(p[0])),
        }
    };
    let escape_fix = match spec.kind {
        JointKind::Ball | JointKind::Tongue => format!(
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
    let permissible = mat.snap_strain(repeated, across)?.value;
    let e = mat.mechanical.youngs_modulus.value;
    let f = snap_numbers_with(&spec.dims, spec.kind, tm, tr, e);
    Some(SnapNumbers {
        deflection: f.deflection,
        strain: f.strain,
        permissible,
        insertion_force: f.insertion,
        pullout_force: f.pullout,
    })
}

/// The worst-case section `(I, c_max, A)` of a finger: thick / wide (`upper`, for strain
/// and insertion force) or thin / narrow (lower, for the pull-out lower bound).
pub(crate) fn section_worst(
    dm: &JointDims,
    kind: JointKind,
    tr: f64,
    upper: bool,
) -> (f64, f64, f64) {
    let sign = if upper { 1.0 } else { -1.0 };
    let t = (dm.finger_t + sign * tr).max(1e-6);
    match kind {
        JointKind::Ball => {
            let n_f = dm.fingers.max(1) as f64;
            let ro = dm.finger_ri + t;
            // The slit takes the smallest angle at the outer radius (widest finger).
            let r_slit = if upper { ro } else { dm.finger_ri };
            let half = (std::f64::consts::PI / n_f - (dm.slit / 2.0) / r_slit).max(1e-6);
            let (i, c) = ring_segment(dm.finger_ri, ro, half);
            (i, c, half * (ro * ro - dm.finger_ri * dm.finger_ri))
        }
        JointKind::Hinge | JointKind::Tongue => {
            let b = (dm.finger_b + sign * tr).max(1e-6);
            (b * t.powi(3) / 12.0, t / 2.0, b * t)
        }
    }
}

/// The worst-case finger numbers of a snap joint (see [`snap_numbers_with`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FingerNumbers {
    /// Worst-case radial deflection while the feature passes (mm).
    pub deflection: f64,
    /// Worst-case bending strain.
    pub strain: f64,
    /// Upper bound of the insertion force (N).
    pub insertion: f64,
    /// Lower bound of the peak pull-out force (N).
    pub pullout: f64,
}

/// The worst-case finger numbers of a snap joint for the size tolerances `tm`
/// (feature) / `tr` (receiver) and Young's modulus `e` (MPa). A constant-section
/// cantilever (the validated ring-segment / rectangular sections) with, at its tip, the
/// RADIAL contact force `P` and the AXIAL force `F = k·P` acting at the hook edge, which
/// sits `e` inside the finger's centreline — so the tip also carries the moment `F·e`
/// (review: the hook load is off-centre). With `δ = P L³/3EI ∓ F e L²/2EI`:
///
///  - INSERTION (upper bounds; the feature at +tol, the opening at −tol, the finger thick
///    and short): `k = (μ + tan α)/(1 − μ tan α)` with `μ ≤` [`MU_MAX`] and the steepest
///    contact `tan α = √(R² − r_o²)/r_o` (the feature first meets the hook's inner edge —
///    the builder keeps `r_o > R/√2`, so never the lead-in face); the moment CLOSES the finger, so `P = 3EIδ / (L³ (1 − 1.5 k e/L))`; the
///    root strain is the bending `M c/EI` with `M = P L − F e`, i.e.
///    `3δc/L² · (1 − k e/L)/(1 − 1.5 k e/L)`, PLUS the axial strain `F / E A`. The force
///    is `N · F`.
///  - PULL-OUT (lower bound; the feature at −tol, the opening at +tol, the finger thin
///    and long, the secant modulus): the feature bears on the hook's lower edge; as it
///    rises the finger deflects by `δ(z) = √(R² − z²) − r_o` with `tan α' = z/√(R² − z²)`;
///    frictionless (friction only adds) `k = tan α'`; the moment OPENS the finger, so
///    `P = 3EIδ / (L³ (1 + 1.5 k e/L))`. A sphere bears on all the hooks alike at
///    EVERY tilt (rotation-invariant), so all `N` fingers count for an axial pull at any
///    reachable pose; prying the neck past its physical stop is a different load case
///    (reported, not claimed). The peak over the pull is bounded below by its largest
///    sample.
///
/// A geometry outside the model (`1.5 k e/L ≥ 0.9`) yields a non-finite strain — the
/// proof reads it INDETERMINATE, never a number.
pub fn snap_numbers_with(
    dm: &JointDims,
    kind: JointKind,
    tm: f64,
    tr: f64,
    e: f64,
) -> FingerNumbers {
    let n = dm.fingers as f64;
    let delta = ((dm.d + tm) - (dm.opening - tr)) / 2.0;
    let (i_max, c_max, a_max) = section_worst(dm, kind, tr, true);
    let (i_min, _, _) = section_worst(dm, kind, tr, false);
    let l_min = (dm.finger_len - tr).max(1e-6);
    let l_max = dm.finger_len + tr;
    // The hook edge's offset inside the finger centreline (largest: thick finger, small
    // opening).
    let ecc = ((dm.finger_ri + (dm.finger_t + tr) / 2.0) - (dm.opening - tr) / 2.0).max(0.0);
    // The steepest contact while the feature presses in: the builder keeps the hook
    // opening wider than `R/√2`, so the feature never lands on the 45° lead-in face —
    // it first meets the hook's inner edge, at `tan α = √(R² − r_o²)/r_o` (large feature,
    // small opening), and the angle only falls as it goes deeper.
    let (rmax, romin) = ((dm.d + tm) / 2.0, ((dm.opening - tr) / 2.0).max(1e-6));
    let tan_first = if romin > rmax / std::f64::consts::SQRT_2 {
        (rmax * rmax - romin * romin).max(0.0).sqrt() / romin
    } else {
        LEAD_ANGLE_DEG
            .to_radians()
            .tan()
            .max((rmax * rmax - romin * romin).max(0.0).sqrt() / romin)
    };
    if MU_MAX * tan_first >= 1.0 {
        return FingerNumbers {
            deflection: delta,
            strain: f64::NAN,
            insertion: f64::NAN,
            pullout: 0.0,
        };
    }
    let k_ins = (MU_MAX + tan_first) / (1.0 - MU_MAX * tan_first);
    let closing = 1.5 * k_ins * ecc / l_min;
    let (strain, insertion) = if closing >= 0.9 {
        (f64::NAN, f64::NAN)
    } else {
        let p = 3.0 * e * i_max * delta / (l_min.powi(3) * (1.0 - closing));
        let bend =
            3.0 * delta * c_max / (l_min * l_min) * (1.0 - k_ins * ecc / l_min) / (1.0 - closing);
        let axial = k_ins * p / (e * a_max);
        (bend + axial, n * k_ins * p)
    };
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
            let tan_a = z / rc;
            let opening = 1.0 + 1.5 * tan_a * ecc / l_max;
            pullout = pullout.max(n * k_min * def * tan_a / opening);
        }
    }
    FingerNumbers {
        deflection: delta,
        strain,
        insertion,
        pullout,
    }
}

/// The note after a hold figure: whether it was set or is the bare default.
pub fn hold_note(spec: &JointSpec) -> &'static str {
    if spec.hold_set {
        ""
    } else {
        " (default, not derived from loads)"
    }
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
    prove_snap_with(spec, t, mat, repeated, across, rname, sn)
}

/// [`prove_snap`] on already computed worst-case numbers `sn` (a locked socket passes
/// its hook fingers' numbers).
fn prove_snap_with(
    spec: &JointSpec,
    t: &Tol,
    mat: &'static Material,
    repeated: bool,
    across: bool,
    rname: &str,
    sn: SnapNumbers,
) -> (ProofLine, ProofLine, Option<ProofLine>) {
    let dm = &spec.dims;
    // A locked socket's pawls never touch the ball: only its hook fingers bear.
    let bearing = spec.lock().map_or(dm.fingers, |l| l.dims.hook_fingers);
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
        JointKind::Tongue => "rectangular arms",
    };
    let assembleable = if !(sn.strain.is_finite() && sn.insertion_force.is_finite()) {
        ProofLine::indeterminate(
            "the hook edge sits too far inside the fingers for the validated cantilever model \
             (the axial load's moment dominates)"
                .to_string(),
            "use a larger joint (longer fingers)".to_string(),
        )
    } else if sn.strain > sn.permissible * (1.0 + 1e-9) {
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
                bearing,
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
    } else if sn.insertion_force > spec.max_insert {
        ProofLine::fail(
            "E0729",
            Some(spec.max_insert - sn.insertion_force),
            format!(
                "NOT ASSEMBLEABLE by hand: pressing the joint together needs up to {}N (worst \
                 case), more than {}N",
                num(sn.insertion_force),
                num(spec.max_insert)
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
                bearing,
                pct(sn.strain),
                pct(sn.permissible),
                mat.ident,
                num(sn.insertion_force),
                num(spec.max_insert)
            ),
        )
    };
    let overlap = (dm.d - t.tm) - (dm.opening + t.tr);
    let retained =
        if overlap < t.m - EXACT_EPS {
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
        } else if sn.pullout_force < spec.hold * (1.0 - 1e-9) {
            ProofLine::fail(
                "E0732",
                Some(sn.pullout_force - spec.hold),
                format!(
                    "NOT RETAINED firmly enough: pulling the joint apart needs only ≥ {}N (proven \
                 lower bound), less than the required {}N{}",
                    num(sn.pullout_force),
                    num(spec.hold),
                    hold_note(spec)
                ),
                "use a larger joint, a stiffer material, or a lower required hold force (the \
             builder's `hold` argument)"
                    .to_string(),
            )
        } else {
            ProofLine::pass(
                Some(overlap - t.m),
                format!(
                "overhang {}mm ≥ {}mm needed at every pose (rotation-invariant); pull-out ≥ {}N \
                 (proven lower bound) ≥ {}N required{}",
                num(overlap),
                num(t.m),
                num(sn.pullout_force),
                num(spec.hold),
                hold_note(spec)
            ),
            )
        };
    (assembleable, retained, None)
}

/// The diagnostics of the ANALYTIC proofs over every joint of the design (run by the
/// `check` phase): an error per FAIL (its E-code, the margin and the fix), a `W0721`
/// warning per INDETERMINATE, and the keyed joints' conditional-retention `W0720`.
///
/// `graphs` are the emitted deliverables' connector graphs ([`deliverable_graphs`]):
/// every joint is proven in the deliverable that holds it.
pub fn analytic_diagnostics(
    design: &Design,
    graphs: &[crate::assembly::AssemblyGraph],
) -> Vec<Diagnostic> {
    let mut out = Vec::new();
    let empty = crate::assembly::AssemblyGraph::default();
    for site in joint_sites_over(design, graphs) {
        let graph = graphs.get(site.scope).unwrap_or(&empty);
        let Some(spec) = design.joints.get(site.joint) else {
            continue;
        };
        if site.receiver.is_none() || site.mover.is_none() {
            out.push(error(
                "E0723",
                format!(
                    "this {} joint does not join two members of the emitted assembly: fuse the \
                     placed `{}` and `{}` into two different parts and emit them together \
                     (`emit assembly(a, b);`)",
                    spec.kind.name(),
                    spec.kind.feature_names().1,
                    spec.kind.feature_names().0
                ),
                site.span,
            ));
            continue;
        }
        // W5c: a joined collar must be its own member of the assembly.
        if let Some(ls) = &site.lock {
            if ls.member.is_none() || ls.member == site.receiver || ls.member == site.mover {
                out.push(error(
                    "E0723",
                    format!(
                        "the lock collar of this {} is not its own member of the emitted \
                         assembly: place `j.lock` as a part by itself (`let lock = move(j.lock, \
                         …);`, with a material) and emit it with the jointed parts \
                         (`emit assembly(a, b, lock);`)",
                        spec.label()
                    ),
                    site.span,
                ));
                continue;
            }
        }
        let proof = prove_analytic(spec, &site);
        out.extend(proof_diagnostics(spec, &site, &proof));
        // Review 6: a snap joint pulled along gravity (a hanging chain) with only the
        // default hold — say so; the hold must come from the real load.
        if spec.style.is_snap() && !spec.hold_set {
            if let Some(z) = world_opening_axis(design, graph, &site) {
                if z[2].abs() >= VERTICAL_COS {
                    out.push(
                        Diagnostic::warning(
                            format!(
                                "{} joint `{}` ⟵ `{}`: its pull-out axis is vertical (it is \
                                 pulled apart along gravity), yet only the DEFAULT hold of {}N \
                                 is required — not derived from any load. Set `hold` (the \
                                 builder's 6th argument) from the real load, e.g. the weight \
                                 hanging below the joint with a safety factor",
                                spec.label(),
                                site.names.0,
                                site.names.1,
                                num(spec.hold)
                            ),
                            site.span,
                        )
                        .with_code("W0722"),
                    );
                }
            }
        }
    }
    out.extend(unjoined_features(design, graphs));
    out
}

/// `cos 30°`: an opening axis within 30° of the vertical counts as along gravity.
const VERTICAL_COS: f64 = 0.866_025_403_784_438_6;

/// The joint's opening axis in the solved assembly (world), if derivable.
fn world_opening_axis(
    design: &Design,
    graph: &crate::assembly::AssemblyGraph,
    site: &JointSite,
) -> Option<[f64; 3]> {
    let solved = crate::assembly::solve(design, graph);
    let conn = design.connectors.get(site.connector)?;
    let w = crate::assembly::world_interface_frame(design, graph, &solved, conn.a, site.receiver?)?;
    Some(w.z_axis())
}

/// Review 7: builder features USED in the design (fused / cut into something) but never
/// passed to `joint(...)` are never proven — `W0723` per feature; `E0738` when an unjoined
/// moving feature and an unjoined receiving feature of one builder sit on the SAME joint
/// frame in the solved assembly (a ball placed in its socket and never joined: clearly a
/// mating pair).
fn unjoined_features(
    design: &Design,
    graphs: &[crate::assembly::AssemblyGraph],
) -> Vec<Diagnostic> {
    unjoined_scan(design, graphs)
        .into_iter()
        .map(|(d, _)| d)
        .collect()
}

/// [`unjoined_features`] with, for each `W0723`, the builder (index into
/// [`Design::joints`]) and the side of the unjoined feature.
///
/// A pair is judged inside each deliverable's graph (`graphs`): two features sit on the
/// same joint frame only when one deliverable holds both.
fn unjoined_scan(
    design: &Design,
    graphs: &[crate::assembly::AssemblyGraph],
) -> Vec<(Diagnostic, Option<(usize, JointSide)>)> {
    let joined: Vec<ShapeId> = design
        .connectors
        .iter()
        .filter(|c| c.kind.joint().is_some() || c.kind.lock().is_some())
        .flat_map(|c| [c.a, c.b])
        .filter_map(|i| design.interfaces.get(i).map(|x| x.face.shape))
        .collect();
    // Shapes consumed by something other than a pure placement.
    let mut used = vec![false; design.shapes.len()];
    for s in &design.shapes {
        let placement = matches!(
            s.kind,
            crate::ir::ShapeKind::Translate { .. } | crate::ir::ShapeKind::Rotate { .. }
        );
        if !placement {
            for i in &s.inputs {
                if let Some(u) = used.get_mut(i.0) {
                    *u = true;
                }
            }
        }
    }
    let mut loose: Vec<(usize, JointSide, ShapeId)> = Vec::new();
    for (i, s) in design.shapes.iter().enumerate() {
        if !used[i] || joined.contains(&s.id) {
            continue;
        }
        if let Some((k, side)) = trace_feature(design, s.id) {
            loose.push((k, side, s.id));
        }
    }
    if loose.is_empty() {
        return Vec::new();
    }
    let solved: Vec<crate::assembly::SolveResult> = graphs
        .iter()
        .map(|g| crate::assembly::solve(design, g))
        .collect();
    let world = |g: usize, k: usize, side: JointSide, shape: ShapeId| -> Option<Transform> {
        let spec = design.joints.get(k)?;
        let base = side_shape(spec, side)?;
        let local = placed_joint_frame(design, base, shape).ok()?;
        crate::assembly::shape_world_frame(design, graphs.get(g)?, solved.get(g)?, shape, &local)
    };
    // Whether the two features sit on one joint frame inside ONE deliverable.
    let coincide = |a: (usize, JointSide, ShapeId), b: (usize, JointSide, ShapeId)| -> bool {
        (0..graphs.len()).any(|g| {
            let (Some(fa), Some(fb)) = (world(g, a.0, a.1, a.2), world(g, b.0, b.1, b.2)) else {
                return false;
            };
            let gap = (0..3)
                .map(|i| (fa.trans[i] - fb.trans[i]).powi(2))
                .sum::<f64>()
                .sqrt();
            gap <= 1e-3
        })
    };
    let mut paired = vec![false; loose.len()];
    let mut out = Vec::new();
    for a in 0..loose.len() {
        for b in 0..loose.len() {
            let ((ka, sa, _), (kb, sb, _)) = (loose[a], loose[b]);
            if ka != kb || sa != JointSide::Receiver || sb != JointSide::Mover {
                continue;
            }
            if coincide(loose[a], loose[b]) {
                paired[a] = true;
                paired[b] = true;
                let spec = &design.joints[ka];
                let (mn, rn) = spec.feature_names();
                out.push((
                    error(
                        "E0738",
                        format!(
                            "a `{mn}` sits in a `{rn}` of this {} (the same joint centre in the \
                             assembly) but they are never joined: the pair is never proven (it \
                             could fall apart). Join the placed features with \
                             `joint({rn}_feature, {mn}_feature);`",
                            spec.label()
                        ),
                        spec.span,
                    ),
                    None,
                ));
            }
        }
    }
    for (i, &(k, side, _)) in loose.iter().enumerate() {
        if paired[i] {
            continue;
        }
        let Some(spec) = design.joints.get(k) else {
            continue;
        };
        out.push((
            Diagnostic::warning(
                format!(
                    "a placed `{}` of this {} is built into a part but never joined with \
                     `joint(...)`, so the joint is not proven in this design: INDETERMINATE — \
                     `build -o` / `export` / `assembly -o` write nothing (exit 3) unless \
                     `--allow-indeterminate`. Join it, or drop the feature",
                    side_name(spec, side),
                    spec.label()
                ),
                spec.span,
            )
            .with_code("W0723"),
            Some((k, side)),
        ));
    }
    out
}

/// The unjoined builder features of `design` (the `W0723` half of
/// [`unjoined_features`]) for the [`JointReport`].
fn unjoined_report(
    design: &Design,
    graphs: &[crate::assembly::AssemblyGraph],
) -> Vec<UnjoinedFeature> {
    unjoined_scan(design, graphs)
        .into_iter()
        .filter_map(|(d, at)| {
            let (k, side) = at?;
            let spec = design.joints.get(k)?;
            Some(UnjoinedFeature {
                feature: side_name(spec, side),
                label: spec.label(),
                diagnostic: d,
            })
        })
        .collect()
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
        lines.extend(proof.lock.as_ref());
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
    // W5c (review 4): a peg is held within its FIT PLAY — rigid kinematically, not zero.
    if spec.ext.peg {
        if let JointRange::Ball { tilt, twist } = spec.range {
            out.push(
                Diagnostic::warning(
                    format!(
                        "{head}: the peg is held within its fit play — up to {}° of tilt and ±{}° \
                         of twist at worst-case tolerances (its key fins in their slots); every \
                         proof covers that play (free motion, the collar), but the part is not \
                         clamped: a paddle on it can rock by that much",
                        deg(tilt),
                        deg(twist)
                    ),
                    site.span,
                )
                .with_code("W0725"),
            );
        }
    }
    // W5d: a tongue snap, likewise (its slot and grooves; the axial play to its ceilings).
    if let (Some(ts), JointRange::Ball { tilt, twist }) = (spec.tongue(), spec.range) {
        let axial = proof.tongue.map_or(ts.dims.up_play, |n| n.axial);
        out.push(
            Diagnostic::warning(
                format!(
                    "{head}: the tongue is held within its fit play — up to {}° of tilt, ±{}° of \
                     twist and {}mm along its axis at worst-case tolerances (the slot, the posts' \
                     grooves, the hooks and the ceilings); every proof covers that play, but the \
                     part is not clamped: a paddle on it can rock by that much",
                    deg(tilt),
                    deg(twist),
                    num(axial)
                ),
                site.span,
            )
            .with_code("W0725"),
        );
    }
    // W5c: a locked joint joined WITHOUT its collar is only the elastic snap.
    if spec.lock().is_some() && proof.setup.is_none() && proof.lock.is_none() {
        let elastic = proof.snap.map(|s| s.pullout_force).unwrap_or(0.0);
        out.push(
            Diagnostic::warning(
                format!(
                    "{head}: UNLOCKED — its lock collar (`j.lock`) is not joined, so the joint is \
                     the elastic snap only: pull-out ≥ {}N (proven, elastic), not the locked hold. \
                     Place the collar and pass it as `joint`'s third operand: `joint(sock, {}, \
                     lock);`",
                    num(elastic),
                    spec.feature_names().0
                ),
                site.span,
            )
            .with_code("W0724"),
        );
    }
    // Review 5: a keyed ball that comes apart at a REACHABLE tilt beyond its range.
    if proof.status() != Status::Fail {
        if let Some(e) = proof.reach.as_ref().and_then(|r| r.escape.as_ref()) {
            out.push(
                Diagnostic::warning(
                    format!(
                        "{head}: retention is CONDITIONAL — it comes apart when {e}; the \
                         operating range ({}) is proven, but nothing stops the neck before \
                         that pose. Narrow the slot side's reach (a stop on the part) or use \
                         `snap`",
                        spec.range.describe()
                    ),
                    site.span,
                )
                .with_code("W0720"),
            );
        }
    }
    // Review 8: an INDETERMINATE proof does not hide the conditional retention either.
    if proof.status() != Status::Fail {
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

// ---------------------------------------------------------------------------
// Kernel proofs: the cross-check (A6) and the bodies' free motion
// ---------------------------------------------------------------------------

/// The box budget of the kernel free-motion certification per body pair (each box is
/// one rotation + one kernel distance). More is INDETERMINATE, never a guess.
pub const KERNEL_FREE_BUDGET: usize = 400;

/// The largest lift step of the kernel cross-check's stepped sweep (mm); it is also
/// capped at half the thinnest printable wall (the shell depth), so a lip cannot be
/// stepped over.
pub const CROSS_CHECK_STEP_MM: f64 = 0.45;

/// The clearance a body must keep over the operating set in the kernel free check (mm):
/// below it a sample is decided by its overlap volume (a contact is not a pass).
pub const KERNEL_CONTACT_MM: f64 = 1e-3;

/// The kernel verdicts of one joint.
#[derive(Clone, Debug, PartialEq)]
pub struct KernelProof {
    /// Index into [`Design::connectors`].
    pub connector: usize,
    /// Both joint features survive INTACT in their final parts (review 1: a later
    /// `cut` / trim must never leave the analytic proof reading geometry that is gone).
    pub intact: ProofLine,
    /// Both joint features are ATTACHED to their parts: each jointed part is ONE piece
    /// of material (`E0740`) and each feature shares a real interface with the rest of
    /// its part (`E0741`) — a socket floating above its plate passes every other proof
    /// and still comes off with zero force.
    pub attached: ProofLine,
    /// Extraction is blocked along the opening axis at the operating poses AND along a
    /// sphere of directions at the neutral pose.
    pub cross_check: ProofLine,
    /// The bodies around the joint never collide over the operating set.
    pub free_bodies: ProofLine,
}

/// The joint-frame rotations the kernel cross-check probes: the neutral pose and the
/// extremes of the operating set (full tilt in 8 directions, the twist extremes at 4 of
/// them; a hinge's ends and middle).
fn probe_poses(spec: &JointSpec) -> Vec<([[f64; 3]; 3], String)> {
    let mut out = Vec::new();
    match spec.range {
        JointRange::Ball { tilt, twist } => {
            out.push((ball_pose(0.0, 0.0, 0.0), "the neutral pose".to_string()));
            let tw = twist.min(std::f64::consts::FRAC_PI_2);
            let mut poses: Vec<(f64, f64, f64)> = Vec::new();
            for k in 0..8 {
                let psi = std::f64::consts::TAU * k as f64 / 8.0;
                if tilt > 0.0 || k == 0 {
                    poses.push((tilt, psi, 0.0));
                }
                // The twist extremes, alternating sides, at every other direction.
                if tw > 0.0 && k % 2 == 0 {
                    poses.push((tilt, psi, if k % 4 == 0 { tw } else { -tw }));
                }
            }
            for (phi, psi, tau) in poses {
                out.push((
                    ball_pose(phi, psi, tau),
                    format!(
                        "tilt {}° toward {}°, twist {}°",
                        deg(phi),
                        deg(psi),
                        deg(tau)
                    ),
                ));
            }
        }
        JointRange::Hinge { lo, hi } => {
            let mid = if lo <= 0.0 && 0.0 <= hi {
                0.0
            } else {
                (lo + hi) / 2.0
            };
            for a in [lo, mid, hi] {
                let r = Transform::rotation(1.0, 0.0, 0.0, a)
                    .unwrap_or(Transform::IDENTITY)
                    .rot;
                out.push((r, format!("angle {}°", deg(a))));
            }
        }
    }
    out
}

/// The joint-frame rotation `r` as a rotation of the world: `W · r · W⁻¹` with `W` the
/// rotation of the world joint frame.
fn joint_turn(w: &Transform, r: &[[f64; 3]; 3]) -> Transform {
    let wr = matmul(&w.rot, r);
    let wt = [
        [w.rot[0][0], w.rot[1][0], w.rot[2][0]],
        [w.rot[0][1], w.rot[1][1], w.rot[2][1]],
        [w.rot[0][2], w.rot[1][2], w.rot[2][2]],
    ];
    Transform {
        rot: matmul(&wr, &wt),
        trans: [0.0; 3],
    }
}

/// `h` (a world-placed solid) turned by the joint-frame rotation `r` about the joint
/// centre ([`joint_turn`]).
fn turn_in_joint(
    backend: &mut impl crate::geom::GeometryBackend,
    h: crate::geom::Handle,
    w: &Transform,
    r: &[[f64; 3]; 3],
) -> crate::geom::GeometryResult<crate::geom::Handle> {
    match joint_turn(w, r).axis_angle() {
        Some((_, angle)) if angle.abs() < 1e-12 => Ok(h),
        Some((axis, angle)) => {
            crate::insertion::rotate_about_axis(backend, h, axis, w.trans, angle)
        }
        None => Err(crate::geom::GeometryError::new(
            "a joint pose is not a proper rotation",
        )),
    }
}

/// Apply a rigid [`Transform`] to a backend handle (rotation about the origin, then the
/// translation).
pub fn apply_transform(
    backend: &mut impl crate::geom::GeometryBackend,
    h: crate::geom::Handle,
    t: &Transform,
) -> crate::geom::GeometryResult<crate::geom::Handle> {
    let rotated = match t.axis_angle() {
        Some((_, a)) if a.abs() < 1e-12 => h,
        Some((axis, a)) => backend.rotate(h, axis[0], axis[1], axis[2], a)?,
        None => {
            return Err(crate::geom::GeometryError::new(
                "a placement is not a proper rotation",
            ))
        }
    };
    if t.trans == [0.0; 3] {
        Ok(rotated)
    } else {
        backend.translate(rotated, t.trans[0], t.trans[1], t.trans[2])
    }
}

/// The world-placed handle of a joint FEATURE (the placed `j.ball` / `j.socket` …) of
/// member `member`: `placement ∘ path(member → feature)` applied to the feature lowered
/// on its own. `iface` is the joint interface provided on that feature.
pub fn world_feature(
    design: &Design,
    graph: &crate::assembly::AssemblyGraph,
    solved: &crate::assembly::SolveResult,
    backend: &mut impl crate::geom::GeometryBackend,
    member: usize,
    iface: usize,
) -> Option<crate::geom::Handle> {
    let i = design.interfaces.get(iface)?;
    let member_shape = graph.parts.get(member)?.shape;
    let place = solved.placement(member)?;
    let in_member = crate::assembly::interface_member_frame(design, iface, member_shape)
        .ok()
        .flatten()?;
    let path = in_member.compose(&Transform::from_frame(&i.frame?).inverse());
    let (h, _) = crate::geom::lower_shape_to(design, backend, i.face.shape).ok()?;
    apply_transform(backend, h, &place.compose(&path)).ok()
}

/// The largest distance from `o` to a corner of `b` (a Lipschitz radius).
pub fn reach_from(o: [f64; 3], b: &crate::geom::BBox) -> f64 {
    let mut r: f64 = 0.0;
    for &x in &[b.min[0], b.max[0]] {
        for &y in &[b.min[1], b.max[1]] {
            for &z in &[b.min[2], b.max[2]] {
                r = r.max(((x - o[0]).powi(2) + (y - o[1]).powi(2) + (z - o[2]).powi(2)).sqrt());
            }
        }
    }
    r
}

/// RUN the kernel proofs of every joint of the design against `backend` (lowering the
/// design once). Per joint:
///
///  - CROSS-CHECK (A6): at each probe pose of the operating set the mover is pulled
///    straight out along the opening axis in steps of at most
///    [`CROSS_CHECK_STEP_MM`] (and half the lip); some step must overlap the receiver.
///    A pull that clears the receiver while the analytic proof says RETAINED is
///    `E0735` — one side is wrong, and neither is trusted silently.
///  - FREE BODIES: the mover minus its joint feature against the whole receiver, and
///    the mover's feature against the receiver minus its feature (the feature pair is
///    the analytic proof's) — certified over the WHOLE operating set by
///    [`certify_min`] on the kernel SEPARATION (a point at radius `r` from the joint centre
///    moves at most `r·ρ`; 0 also for a body wholly inside the other, so a positive value
///    is never a nested body read as apart). A sampled overlap is `E0734` naming the pose.
///
/// What the parts' COLLISION MESHES ([`crate::collide`]) prove needs no kernel query: that a
/// lifted mover shares more than the allowance with the receiver (a blocked probe), and that a
/// part keeps clear of a swept envelope. They prove nothing else: that a pull is NOT blocked,
/// that bodies overlap or cannot be cleared is the kernel's word alone, and with
/// `DATUM_MESH_COLLISION=off` the kernel measures everything. A probe on which the kernel's
/// boolean would fail ("cross-check unmeasured") may so be decided.
///
/// Equal joints are proven once ([`KernelOptions::memo`]), and what is dear runs as one batch
/// over the distinct ones ([`prove_placed`]).
///
/// With the dependency-free stub every measurement is an error → INDETERMINATE.
///
/// `graph` is `design`'s root graph — for an earlier deliverable of several, pass a
/// design scoped to it ([`Design::scoped_to`]), which is also what gets lowered.
pub fn prove_kernel(
    design: &Design,
    graph: &crate::assembly::AssemblyGraph,
    solved: &crate::assembly::SolveResult,
    analytic: &[(JointSite, AnalyticProof)],
    backend: &mut impl crate::geom::GeometryBackend,
    options: KernelOptions,
) -> Vec<KernelProof> {
    let mut out = Vec::new();
    if analytic.is_empty() {
        return out;
    }
    let t_all = Stamp::now();
    let lowered = crate::geom::lower_with_placements(design, backend);
    profile("lower", t_all);
    let placements = match lowered {
        Ok((_, p)) => p,
        Err(diags) => {
            let why = diags
                .first()
                .map(|d| d.message.clone())
                .unwrap_or_else(|| "geometry could not be built".into());
            for (site, _) in analytic {
                out.push(KernelProof {
                    connector: site.connector,
                    intact: ProofLine::indeterminate(why.clone(), String::new()),
                    attached: ProofLine::indeterminate(why.clone(), String::new()),
                    cross_check: ProofLine::indeterminate(why.clone(), String::new()),
                    free_bodies: ProofLine::indeterminate(why.clone(), String::new()),
                });
            }
            return out;
        }
    };
    // MEMO: joints whose two parts are the SAME geometry (canonical structure, not
    // ids) in the same relation to the joint frame, with the same spec and the same
    // analytic retention verdict, have the same kernel verdict — prove once, reuse.
    let canon = if options.memo {
        Some(Canon::new(design))
    } else {
        None
    };
    let mut first: std::collections::BTreeMap<String, usize> = std::collections::BTreeMap::new();
    // The joints to prove, and per joint the one of them whose verdict it takes.
    let mut distinct: Vec<&(JointSite, AnalyticProof)> = Vec::new();
    let mut verdict_of: Vec<usize> = Vec::new();
    for joint in analytic {
        let key = canon
            .as_ref()
            .and_then(|c| memo_key(design, graph, c, &joint.0, &joint.1));
        let new = distinct.len();
        let k = key.map_or(new, |key| *first.entry(key).or_insert(new));
        if k == new {
            distinct.push(joint);
        }
        verdict_of.push(k);
    }
    let t0 = Stamp::now();
    let placed = distinct
        .iter()
        .map(|(site, proof)| place_joint(design, graph, solved, site, proof, &placements, backend))
        .collect();
    profile("features", t0);
    let proofs = prove_placed(design, graph, backend, placed);
    for ((site, _), k) in analytic.iter().zip(verdict_of) {
        out.extend(proofs.get(k).map(|proof| KernelProof {
            connector: site.connector,
            ..proof.clone()
        }));
    }
    note(
        &format!(
            "  joint proofs: {} joints, {} proven in the kernel, {} reused",
            analytic.len(),
            distinct.len(),
            analytic.len() - distinct.len()
        ),
        t_all,
    );
    out
}

/// Options of [`report_with`] / [`prove_kernel`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct KernelOptions {
    /// Reuse the kernel verdict of structurally identical joints (`DATUM_JOINT_MEMO=off`
    /// in the CLI disables it; the verdicts are identical either way).
    pub memo: bool,
}

impl Default for KernelOptions {
    fn default() -> Self {
        KernelOptions { memo: true }
    }
}

/// CANONICAL shape identities (hash-consing): two shapes get the same id iff they are
/// the same construction — the same kind with the same parameters (profiles, paths and
/// assets compared by CONTENT, never by arena index) over inputs with the same ids.
/// Exact (no hashing, no collisions) and deterministic.
pub struct Canon {
    ids: Vec<usize>,
}

impl Canon {
    /// Canonicalize every shape of `design` (inputs always precede their users).
    pub fn new(design: &Design) -> Canon {
        let mut table: std::collections::BTreeMap<String, usize> =
            std::collections::BTreeMap::new();
        let mut ids: Vec<usize> = Vec::with_capacity(design.shapes.len());
        for (i, s) in design.shapes.iter().enumerate() {
            let mut inputs = Vec::with_capacity(s.inputs.len());
            let mut forward = false;
            for x in &s.inputs {
                match ids.get(x.0) {
                    Some(&c) if x.0 < i => inputs.push(c),
                    _ => forward = true,
                }
            }
            let key = if forward {
                // Never shared: an out-of-order reference has no canonical form.
                format!("#unique{i}")
            } else {
                format!("{}|{:?}", canon_kind(design, &s.kind), inputs)
            };
            let n = table.len();
            ids.push(*table.entry(key).or_insert(n));
        }
        Canon { ids }
    }

    /// The canonical id of `shape`.
    pub fn id(&self, shape: ShapeId) -> Option<usize> {
        self.ids.get(shape.0).copied()
    }
}

fn canon_profile(design: &Design, id: crate::ir::ProfileId, depth: usize) -> String {
    if depth > 64 {
        return format!("#deep{}", id.0);
    }
    match design.profiles.get(id.0) {
        Some(crate::ir::Profile::Offset { base, distance }) => {
            format!(
                "Offset({},{distance:?})",
                canon_profile(design, *base, depth + 1)
            )
        }
        Some(crate::ir::Profile::Fillet { base, radii }) => {
            format!(
                "Fillet({},{radii:?})",
                canon_profile(design, *base, depth + 1)
            )
        }
        Some(p) => format!("{p:?}"),
        None => format!("#missing{}", id.0),
    }
}

fn canon_kind(design: &Design, kind: &crate::ir::ShapeKind) -> String {
    use crate::ir::ShapeKind as K;
    match kind {
        K::Extrude { profile, height } => {
            format!("Extrude({},{height:?})", canon_profile(design, *profile, 0))
        }
        K::RevolveProfile {
            profile,
            angle,
            axis_offset,
        } => format!(
            "RevolveProfile({},{angle:?},{axis_offset:?})",
            canon_profile(design, *profile, 0)
        ),
        K::Sweep { profile, path } => format!(
            "Sweep({},{:?})",
            canon_profile(design, *profile, 0),
            design.paths.get(path.0)
        ),
        K::SweepSections { profiles, path } => format!(
            "SweepSections({:?},{:?})",
            profiles
                .iter()
                .map(|p| canon_profile(design, *p, 0))
                .collect::<Vec<_>>(),
            design.paths.get(path.0)
        ),
        K::PlacedLoft { sections } => format!(
            "PlacedLoft({:?})",
            sections
                .iter()
                .map(|s| (canon_profile(design, s.profile, 0), s.origin, s.rotation))
                .collect::<Vec<_>>()
        ),
        K::Loft { profiles, height } => format!(
            "Loft({:?},{height:?})",
            profiles
                .iter()
                .map(|p| canon_profile(design, *p, 0))
                .collect::<Vec<_>>()
        ),
        K::ImportedSolid { asset } | K::ImportedAssembly { asset } => {
            format!(
                "Import({:?},{:?})",
                kind_tag(kind),
                design.imported_assets.get(asset.0)
            )
        }
        other => format!("{other:?}"),
    }
}

fn kind_tag(kind: &crate::ir::ShapeKind) -> &'static str {
    match kind {
        crate::ir::ShapeKind::ImportedAssembly { .. } => "assembly",
        _ => "solid",
    }
}

/// The memo key of a joint's kernel proof (`None` when any part of it is underivable —
/// then the joint is simply proven on its own).
fn memo_key(
    design: &Design,
    graph: &crate::assembly::AssemblyGraph,
    canon: &Canon,
    site: &JointSite,
    proof: &AnalyticProof,
) -> Option<String> {
    let (rm, mm) = (site.receiver?, site.mover?);
    let rs = graph.parts.get(rm)?.shape;
    let ms = graph.parts.get(mm)?.shape;
    let conn = design.connectors.get(site.connector)?;
    let spec = design.joints.get(site.joint)?;
    let fr = crate::assembly::interface_member_frame(design, conn.a, rs).ok()??;
    let fm = crate::assembly::interface_member_frame(design, conn.b, ms).ok()??;
    // The parts' resolved settings and materials: the integrity tolerance and the
    // attachment floor read them (the canonical shape ids do not carry them).
    let mfg = |m: &crate::ir::PartManufacturing| {
        format!(
            "{:?}|{:?}|{:?}",
            m.fdm,
            m.material.map(|x| x.ident),
            m.print_up
        )
    };
    // W5c: a locked joint's collar part (its geometry, relation and settings) and the
    // spec extension are part of the verdict too.
    let lock = match &site.lock {
        None => String::new(),
        Some(ls) => {
            let lm = ls.member?;
            let lshape = graph.parts.get(lm)?.shape;
            let lc = design.connectors.get(ls.connector)?;
            let fl = crate::assembly::interface_member_frame(design, lc.b, lshape).ok()??;
            format!("|lock:{}|{:?}|{}", canon.id(lshape)?, fl, mfg(&ls.mfg))
        }
    };
    let ext = if spec.ext.is_empty() {
        String::new()
    } else {
        format!("|{:?}|{:?}", spec.ext.peg, spec.ext.lock.map(|l| l.dims))
    };
    Some(format!(
        "{}|{}|{:?}|{:?}|{:?}|{:?}|{:?}|{:?}|{:?}|{}|{}|{}|{}{ext}{lock}",
        canon.id(rs)?,
        canon.id(ms)?,
        fr,
        fm,
        spec.kind,
        spec.style,
        spec.range,
        spec.dims,
        proof.retained.status,
        mfg(&site.receiver_mfg),
        mfg(&site.mover_mfg),
        spec.max_insert,
        spec.hold
    ))
}

/// One joint placed in the kernel, as its proofs read it.
struct PlacedJoint<'a> {
    spec: &'a JointSpec,
    proof: &'a AnalyticProof,
    /// The joint's frame in the world.
    w: Transform,
    /// The receiver's and the mover's whole parts.
    receiver: crate::geom::Handle,
    mover: crate::geom::Handle,
    /// The parts with their joint features; `None` when a feature could not be placed.
    parts: Option<JointParts>,
}

/// The parts of a joint with their placed joint features.
struct JointParts {
    receiver: JointPart,
    mover: JointPart,
    /// W5c: the LOCK collar's part (it rides with the receiver); `Some(None)` when the joint
    /// has one whose feature could not be placed.
    collar: Option<Option<JointPart>>,
}

impl JointParts {
    fn iter(&self) -> impl Iterator<Item = &JointPart> {
        [&self.receiver, &self.mover]
            .into_iter()
            .chain(self.collar.iter().flatten())
    }

    fn iter_mut(&mut self) -> impl Iterator<Item = &mut JointPart> {
        [&mut self.receiver, &mut self.mover]
            .into_iter()
            .chain(self.collar.iter_mut().flatten())
    }
}

/// One part of a joint.
struct JointPart {
    side: JointSide,
    /// The whole part, placed in the world.
    part: crate::geom::Handle,
    /// Its joint feature, placed as the part holds it.
    feature: crate::geom::Handle,
    /// What the part is without the feature. Every proof reads this one difference: it is
    /// among the dearest booleans of the joint.
    rest: Rest,
    /// The part's member, and the pose of its own frame in `part`.
    member: usize,
    pose: Transform,
    /// The part's collision mesh ([`crate::collide`]), when it has one: what it PROVES needs
    /// no kernel query.
    mesh: Option<crate::collide::MeshInstance>,
    /// The collision mesh of the mover's `rest`, when it has one ([`surface`]).
    rest_mesh: Option<crate::collide::MeshInstance>,
    settings: FdmSettings,
    material: Option<&'static Material>,
}

/// Place the joint of `site` in the kernel; `Err` says why it cannot be.
fn place_joint<'a>(
    design: &'a Design,
    graph: &crate::assembly::AssemblyGraph,
    solved: &crate::assembly::SolveResult,
    site: &JointSite,
    proof: &'a AnalyticProof,
    placements: &crate::geom::Placements,
    backend: &mut impl crate::geom::GeometryBackend,
) -> Result<PlacedJoint<'a>, &'static str> {
    let (Some(rm), Some(mm)) = (site.receiver, site.mover) else {
        return Err("the joint's parts are not members of the emitted assembly");
    };
    let spec = design
        .joints
        .get(site.joint)
        .ok_or("internal: missing joint spec")?;
    let conn = design
        .connectors
        .get(site.connector)
        .ok_or("internal: missing connector")?;
    let whole = |member: usize| {
        let part = graph.parts.get(member)?;
        crate::geom::placement_of(placements, part.shape)
    };
    let pose = |member: usize| solved.placement(member).unwrap_or(Transform::IDENTITY);
    let (Some(s_h), Some(m_h)) = (whole(rm), whole(mm)) else {
        return Err("a jointed part did not lower to a measurable solid");
    };
    let w = crate::assembly::world_interface_frame(design, graph, solved, conn.a, rm)
        .ok_or("the joint's world frame could not be derived")?;
    let f_m = world_feature(design, graph, solved, backend, mm, conn.b);
    let f_s = world_feature(design, graph, solved, backend, rm, conn.a);
    // A joint the assembly ARTICULATES (W6b: a ride poses its links along the track, so a
    // joint between consecutive links is turned away from its neutral pose): the proofs
    // are about the joint itself over its operating set, which is measured from the
    // NEUTRAL pose — bring the mover there (its joint frame onto the receiver's).
    let wm = crate::assembly::world_interface_frame(design, graph, solved, conn.b, mm)
        .ok_or("the joint's world frame could not be derived")?;
    let delta = w.compose(&wm.inverse());
    // (The located walk makes every un-articulated joint coincide to float noise;
    // such a joint is left exactly as it is.)
    let neutral = delta.rot_is_identity_within(1e-9) && delta.trans.iter().all(|v| v.abs() <= 1e-6);
    let (m_h, f_m) = if neutral {
        (m_h, f_m)
    } else {
        let h = apply_transform(backend, m_h, &delta)
            .map_err(|_| "the articulated joint could not be brought to neutral")?;
        (
            h,
            f_m.and_then(|f| apply_transform(backend, f, &delta).ok()),
        )
    };
    let part = |side, member, part, feature, mfg: &crate::ir::PartManufacturing| JointPart {
        side,
        part,
        feature,
        // (Built by `measure_parts`.)
        rest: Err("the difference was not built".into()),
        member,
        pose: pose(member),
        mesh: None,
        rest_mesh: None,
        settings: mfg.fdm.unwrap_or(spec.sizing),
        material: mfg.material,
    };
    let collar = site.lock.as_ref().and_then(|ls| {
        let lm = ls.member?;
        let lc = design.connectors.get(ls.connector)?;
        let l_h = whole(lm)?;
        let f_l = world_feature(design, graph, solved, backend, lm, lc.b);
        Some(f_l.map(|f_l| part(JointSide::Lock, lm, l_h, f_l, &ls.mfg)))
    });
    let parts = f_s.zip(f_m).map(|(f_s, f_m)| JointParts {
        receiver: part(JointSide::Receiver, rm, s_h, f_s, &site.receiver_mfg),
        mover: JointPart {
            pose: if neutral {
                pose(mm)
            } else {
                delta.compose(&pose(mm))
            },
            ..part(JointSide::Mover, mm, m_h, f_m, &site.mover_mfg)
        },
        collar,
    });
    Ok(PlacedJoint {
        spec,
        proof,
        w,
        receiver: s_h,
        mover: m_h,
        parts,
    })
}

/// A joint placed in the kernel, or why it could not be.
type Placed<'a> = Result<PlacedJoint<'a>, &'static str>;

/// The kernel proofs of `joints`, in order (the connector of each proof is the caller's to
/// fill in). What is dear and independent runs as ONE batch over every joint — the parts'
/// differences, their collision meshes, the integrity overlaps — so distinct joints are proven
/// side by side; the rest is one joint after the other.
fn prove_placed(
    design: &Design,
    graph: &crate::assembly::AssemblyGraph,
    backend: &mut impl crate::geom::GeometryBackend,
    mut joints: Vec<Placed>,
) -> Vec<KernelProof> {
    let t0 = Stamp::now();
    measure_parts(design, graph, backend, &mut joints);
    profile("rests + meshes", t0);
    let t0 = Stamp::now();
    let intact = prove_intact(backend, &joints);
    profile("integrity", t0);
    joints
        .iter()
        .zip(intact)
        .map(|(joint, intact)| {
            let not = |why: &str| ProofLine::indeterminate(why.to_string(), String::new());
            let (attached, cross_check, free_bodies) = match joint {
                Err(why) => (not(why), not(why), not(why)),
                Ok(joint) => {
                    let t0 = Stamp::now();
                    let attached = prove_attached(backend, joint, &intact);
                    profile("attachment", t0);
                    let t0 = Stamp::now();
                    let cross_check = cross_check(backend, joint);
                    profile("cross-check", t0);
                    let t0 = Stamp::now();
                    let free_bodies = prove_bodies_free(backend, joint);
                    profile("free bodies", t0);
                    (attached, cross_check, free_bodies)
                }
            };
            KernelProof {
                connector: 0,
                intact,
                attached,
                cross_check,
                free_bodies,
            }
        })
        .collect()
}

/// Build what the proofs read of every part of `joints`: its rest and its collision mesh.
fn measure_parts(
    design: &Design,
    graph: &crate::assembly::AssemblyGraph,
    backend: &mut impl crate::geom::GeometryBackend,
    joints: &mut [Placed],
) {
    let mut parts: Vec<&mut JointPart> = joints
        .iter_mut()
        .flatten()
        .filter_map(|j| j.parts.as_mut())
        .flat_map(JointParts::iter_mut)
        .collect();
    let pairs: Vec<_> = parts.iter().map(|p| (p.part, p.feature)).collect();
    for (part, rest) in parts.iter_mut().zip(part_rests(backend, &pairs)) {
        part.rest = rest;
    }
    // Meshed in its own frame, once per member: links repeated along a chain are one shape
    // there, meshed once ([`crate::geom::GeometryBackend::collision_meshes`]), while each placed
    // copy is a solid of its own. The pose is the one the features are placed by
    // ([`world_feature`]): a part lying anywhere else fails its integrity (`E0736`). (No mesh
    // with the mesh collision switched off: the kernel then measures everything.)
    if !crate::collide::enabled() {
        return;
    }
    // Every lowering reads an imported file again: a design with one has the very solids of the
    // proofs meshed, never another version of them.
    if !design.imported_assets.is_empty() {
        let placed = parts.iter().map(|p| p.part).collect();
        let meshes = mesh_with_rests(backend, placed, &mut parts);
        for (part, mesh) in parts.into_iter().zip(meshes) {
            part.mesh = mesh;
        }
        return;
    }
    let members: std::collections::BTreeSet<usize> = parts.iter().map(|p| p.member).collect();
    let lowered: Vec<(usize, crate::geom::Handle)> = members
        .into_iter()
        .filter_map(|m| {
            let shape = graph.parts.get(m)?.shape;
            let (h, _) = crate::geom::lower_shape_to(design, backend, shape).ok()?;
            Some((m, h))
        })
        .collect();
    let handles = lowered.iter().map(|&(_, h)| h).collect();
    let meshes: std::collections::BTreeMap<usize, _> = lowered
        .iter()
        .map(|&(m, _)| m)
        .zip(mesh_with_rests(backend, handles, &mut parts))
        .collect();
    for part in parts {
        let mesh = meshes.get(&part.member).and_then(Option::as_ref);
        part.mesh = mesh.map(|m| m.moved(&part.pose));
        if profiling() {
            let size = mesh.map(|m| (m.mesh.triangle_count(), m.mesh.deviation));
            eprintln!(
                "[joint-profile]   mesh of the {:?} (triangles, deviation): {size:?}",
                part.side
            );
        }
    }
}

/// The collision meshes of `handles`; in the same batch, the mesh of each mover's rest, where
/// it lies, into its part.
fn mesh_with_rests(
    backend: &mut impl crate::geom::GeometryBackend,
    mut handles: Vec<crate::geom::Handle>,
    parts: &mut [&mut JointPart],
) -> Vec<Option<crate::collide::MeshInstance>> {
    let count = handles.len();
    let mut rests = Vec::new();
    for part in parts.iter_mut().filter(|p| p.side == JointSide::Mover) {
        if let Ok(Some(rest)) = part.rest {
            handles.push(rest);
            rests.push(&mut part.rest_mesh);
        }
    }
    let mut meshes = backend.collision_meshes(&handles);
    for (slot, mesh) in rests
        .into_iter()
        .zip(meshes.split_off(count.min(meshes.len())))
    {
        *slot = mesh;
    }
    meshes
}

fn unplaced() -> ProofLine {
    ProofLine::indeterminate(
        "the joint features could not be placed in the kernel".into(),
        String::new(),
    )
}

fn unplaced_lock() -> ProofLine {
    ProofLine::indeterminate(
        "the lock collar could not be placed in the kernel".into(),
        String::new(),
    )
}

/// The parts' INTEGRITY, per joint: both features (and the lock collar's) survive in their
/// parts ([`feature_intact`]), and nothing else of either part lies where the joint needs its
/// room ([`Zone`]; review 9). Every overlap of every joint is measured in one batch; a verdict
/// reads its answers in the order of the checks, so the first check that fails is the one
/// reported.
fn prove_intact(
    backend: &mut impl crate::geom::GeometryBackend,
    joints: &[Placed],
) -> Vec<ProofLine> {
    let mut queries = Vec::new();
    let mut common = |a, b| {
        queries.push(crate::geom::PairQuery {
            a,
            a_at: None,
            b,
            b_at: None,
            measure: crate::geom::PairMeasure::CommonVolume,
        });
    };
    let mut zones: Vec<Vec<Zone>> = Vec::new();
    for joint in joints {
        let mut own = Vec::new();
        if let Ok(PlacedJoint {
            spec,
            w,
            parts: Some(parts),
            ..
        }) = joint
        {
            parts.iter().for_each(|p| common(p.feature, p.part));
            for part in [&parts.receiver, &parts.mover] {
                own.push(Zone::keep_out(backend, spec, w, part));
                if let Some(lk) = spec.lock() {
                    own.push(Zone::lock_path(backend, spec, &lk.dims, w, part));
                }
            }
            own.iter()
                .flat_map(Zone::pairs)
                .for_each(|(rest, k)| common(rest, k));
        }
        zones.push(own);
    }
    let mut overlaps = backend
        .pair_queries(&queries)
        .into_iter()
        .map(|a| a.first.map_err(|e| e.to_string()));
    let mut take = |n: usize| -> Vec<Result<f64, String>> { overlaps.by_ref().take(n).collect() };
    joints
        .iter()
        .zip(&zones)
        .map(|(joint, zones)| {
            let joint = match joint {
                Ok(joint) => joint,
                Err(why) => return ProofLine::indeterminate(why.to_string(), String::new()),
            };
            let Some(parts) = &joint.parts else {
                return unplaced();
            };
            let in_parts = take(parts.iter().count());
            let in_zones: Vec<_> = zones.iter().map(|z| take(z.pairs().count())).collect();
            let mut kept = Vec::new();
            for (part, overlap) in parts.iter().zip(in_parts) {
                match feature_intact(backend, joint.spec, part, overlap) {
                    Ok(x) => kept.push(x),
                    Err(line) => return line,
                }
            }
            if matches!(parts.collar, Some(None)) {
                return unplaced_lock();
            }
            for (zone, overlaps) in zones.iter().zip(in_zones) {
                if let Some(line) = zone.blocked(backend, joint.spec, overlaps) {
                    return line;
                }
            }
            let [(lost_r, tol_r), (lost_m, tol_m), ..] = kept[..] else {
                return unplaced();
            };
            let (m, r) = joint.spec.feature_names();
            ProofLine::pass(
                Some(tol_r.min(tol_m) - lost_r.max(lost_m)),
                format!(
                    "both features are intact (the {r} lost {}mm³, the {m} {}mm³ — within \
                     {}mm³, a quarter of one extrusion voxel) and no other material occupies \
                     the joint's keep-out space (flex room, cavity, insertion path) on either \
                     side",
                    num(lost_r),
                    num(lost_m),
                    num(tol_r.min(tol_m))
                ),
            )
        })
        .collect()
}

/// The ATTACHMENT of a joint's features to their parts ([`feature_attached`] of each): each
/// part one piece, each feature sharing a real interface with the rest of its part (the contact
/// area needs the feature intact).
fn prove_attached(
    backend: &mut impl crate::geom::GeometryBackend,
    joint: &PlacedJoint,
    intact: &ProofLine,
) -> ProofLine {
    let Some(parts) = &joint.parts else {
        return unplaced();
    };
    let intact = intact.status == Status::Pass;
    let mut margin = f64::INFINITY;
    let mut details = Vec::new();
    // (Every part is measured; the first that fails, in order, is reported.)
    let lines: Vec<_> = parts
        .iter()
        .map(|p| feature_attached(backend, joint.spec, p, intact))
        .collect();
    for line in lines {
        match line {
            Ok((m, detail)) => {
                margin = margin.min(m);
                details.push(detail);
            }
            Err(line) => return line,
        }
    }
    ProofLine::pass(Some(margin), details.join("; "))
}

/// The FREE MOTION of a joint's bodies: the mover against the receiver's part and — W5c — the
/// lock collar's ([`free_bodies`]).
///
/// The locked collar rides with the receiver — the mover moves against its part too. The collar
/// feature against the mover's feature is the builder's own pair (the lock proof: the neck — a
/// peg's key fins — clears its bore up to the tilt stop / over the fit play, the ball sits
/// inside the cavity), so — as for the socket — the mover's BODY is checked against the whole
/// collar part (above the clear height, which tops the collar, against its rest only) and the
/// mover's feature against the collar part's rest.
fn prove_bodies_free(
    backend: &mut impl crate::geom::GeometryBackend,
    joint: &PlacedJoint,
) -> ProofLine {
    let PlacedJoint { spec, proof, w, .. } = joint;
    let Some(parts) = &joint.parts else {
        return unplaced();
    };
    let fb = free_bodies(backend, spec, w, &parts.receiver, &parts.mover, None, None);
    let collar = match &parts.collar {
        Some(collar) if fb.status != Status::Fail => collar,
        _ => return fb,
    };
    let Some(collar) = collar else {
        return unplaced_lock();
    };
    // Over every REACHABLE pose (review W5c-1): a ball's tilt up to its neck's
    // physical stop (a peg's operating set is its fit play already).
    let mut reach_spec = (*spec).clone();
    if let (Some(r), JointRange::Ball { tilt, twist }) = (proof.reach.as_ref(), spec.range) {
        reach_spec.range = JointRange::Ball {
            tilt: r.stop.max(tilt),
            twist,
        };
    }
    let spec = &reach_spec;
    // The mover's feature never reaches outside the collar below its top
    // (the lock proof's bound): the collar part's rest there (a bridge to a
    // second collar) is exempt from the FEATURE check.
    let exempt = spec
        .lock()
        .and_then(|lk| lock_feature_exempt(backend, spec, &lk.dims, w));
    // B17: the collar is a solid of revolution about the joint axis but for
    // its pockets — its TUBE (a sound hull) lets the moving body's free motion
    // be certified over two angles instead of three.
    let hull = spec.lock().and_then(|lk| collar_hull(backend, &lk.dims, w));
    let fl = free_bodies(backend, spec, w, collar, &parts.mover, exempt, hull);
    match fl.status {
        Status::Pass if fb.status == Status::Pass => ProofLine::pass(
            fb.margin,
            format!("{}; and clear of the lock collar's part", fb.detail),
        ),
        Status::Pass => fb,
        _ => ProofLine {
            detail: format!("against the lock collar's part: {}", fl.detail),
            ..fl
        },
    }
}

/// What is left of a part without its joint feature: a solid, `None` when nothing is, or why
/// it could not be measured.
type Rest = Result<Option<crate::geom::Handle>, String>;

/// REVIEW 10 — what remains of a part once its joint feature is taken away: the
/// BOOLEAN difference `whole \ feature`, measured (never a comparison of volumes, which
/// a part that lost some of its feature and gained elsewhere would fool). `Ok(None)` only
/// when the difference is truly empty (measured, or the feature encloses the whole part).
fn part_rest(
    backend: &mut impl crate::geom::GeometryBackend,
    whole: crate::geom::Handle,
    feat: crate::geom::Handle,
) -> Rest {
    part_rests(backend, &[(whole, feat)])
        .pop()
        .unwrap_or_else(|| Err("the difference was not built".into()))
}

/// [`part_rest`] of many `(whole, feature)` pairs, the differences built at once.
fn part_rests(
    backend: &mut impl crate::geom::GeometryBackend,
    pairs: &[(crate::geom::Handle, crate::geom::Handle)],
) -> Vec<Rest> {
    let jobs: Vec<_> = pairs
        .iter()
        .map(|&(whole, feat)| (crate::geom::BooleanOp::Cut, whole, feat))
        .collect();
    let cuts = backend.booleans(&jobs);
    pairs
        .iter()
        .zip(cuts)
        .map(|(&(whole, feat), cut)| rest_of(backend, whole, feat, cut))
        .collect()
}

/// The rest [`part_rest`] reads from the difference `cut` = `whole \ feat`.
fn rest_of(
    backend: &mut impl crate::geom::GeometryBackend,
    whole: crate::geom::Handle,
    feat: crate::geom::Handle,
    cut: crate::geom::GeometryResult<crate::geom::Handle>,
) -> Rest {
    match cut {
        Ok(h) => {
            let v = backend.volume(h).map_err(|e| e.to_string())?;
            if v <= 1e-6 {
                Ok(None)
            } else {
                Ok(Some(h))
            }
        }
        Err(e) => {
            // An empty difference may surface as a kernel error: accept it only when the
            // feature measurably encloses the whole part.
            let vw = backend.volume(whole).map_err(|x| x.to_string())?;
            let c = backend
                .common_volume(whole, feat)
                .map_err(|x| x.to_string())?;
            if vw - c <= 1e-6 * vw.max(1.0) {
                Ok(None)
            } else {
                Err(e.to_string())
            }
        }
    }
}

/// The overlap (mm³) a part's other material may have with the joint's keep-out space.
const KEEP_OUT_TOL: f64 = 0.01;

/// The joint's KEEP-OUT space for one side, in the joint frame then placed by `w`: the
/// space no material of that part other than its own joint feature may occupy, or the
/// proofs (beam model, retention, certified interference) do not describe the part.
///  - RECEIVER: snap — the fingers' (jaws') flex room out to the worst deflection plus the
///    running clearance, root to lip, and the insertion path above the opening; keyed —
///    the cavity / bore and the slot with its insertion path.
///  - MOVER: the receiver feature's hull (with the snap flex room) — the moving part's
///    body must stay out of the socket / barrel / clip.
fn keep_out_solids(
    backend: &mut impl crate::geom::GeometryBackend,
    spec: &JointSpec,
    side: JointSide,
) -> Option<Vec<crate::geom::Handle>> {
    let dm = &spec.dims;
    let c = spec.sizing.running_clearance.value;
    let tol = size_tolerance(&spec.sizing);
    let flex = if spec.style.is_snap() {
        snap_deflection(spec, tol, tol) + c
    } else {
        c
    };
    let cyl_z = |backend: &mut _, r: f64, z0: f64, z1: f64| -> Option<crate::geom::Handle> {
        let h = crate::geom::GeometryBackend::cylinder(backend, 2.0 * r, z1 - z0).ok()?;
        crate::geom::GeometryBackend::translate(backend, h, 0.0, 0.0, z0).ok()
    };
    let boxed = |backend: &mut _,
                 x: (f64, f64),
                 y: (f64, f64),
                 z: (f64, f64)|
     -> Option<crate::geom::Handle> {
        let h =
            crate::geom::GeometryBackend::box3(backend, x.1 - x.0, y.1 - y.0, z.1 - z.0).ok()?;
        crate::geom::GeometryBackend::translate(backend, h, x.0, y.0, z.0).ok()
    };
    let path_top = dm.mover_top;
    let mut out = Vec::new();
    // W5d: a tongue snap's own keep-out (the passage, the arms' flex room / the seat's
    // envelope above the mounting face).
    if let Some(ts) = spec.tongue() {
        return match side {
            JointSide::Receiver => crate::joint_tongue::keep_out_receiver(backend, &ts.dims, c),
            JointSide::Mover => crate::joint_tongue::keep_out_mover(backend, &ts.dims, c),
            JointSide::Lock => Some(out),
        };
    }
    if side == JointSide::Lock {
        // The collar's own part: its slide and its locked pose are swept / collision-
        // checked against the other parts (insertion, free bodies); nothing else here.
        return Some(out);
    }
    if let (Some(lk), JointSide::Mover) = (spec.lock(), side) {
        // A locked socket's hull includes its collar (over its whole travel).
        let r_out = (dm.finger_ri + dm.finger_t + flex).max(lk.dims.r_outer + c);
        let top = dm.lip_top.max(lk.dims.z_collar[2] + c).min(path_top);
        out.push(cyl_z(backend, r_out, -dm.receiver_bottom, top)?);
        return Some(out);
    }
    match (spec.kind, spec.style, side) {
        (JointKind::Ball, JointStyle::Snap { .. }, JointSide::Receiver) => {
            let r_out = dm.finger_ri + dm.finger_t + flex;
            // Up to just above the hooks: material fused onto the finger tips braces them.
            out.push(cyl_z(backend, r_out, dm.finger_root, dm.lip_top + c)?);
            out.push(crate::geom::GeometryBackend::sphere(backend, dm.cavity_d).ok()?);
            out.push(cyl_z(backend, dm.cavity_d / 2.0, dm.lip_top, path_top)?);
        }
        (JointKind::Ball, JointStyle::Keyed, JointSide::Receiver) => {
            out.push(crate::geom::GeometryBackend::sphere(backend, dm.cavity_d).ok()?);
            out.push(boxed(
                backend,
                (-dm.opening / 2.0, dm.opening / 2.0),
                (-dm.length / 2.0, dm.length / 2.0),
                (0.0, path_top),
            )?);
        }
        (JointKind::Ball, style, JointSide::Mover) => {
            let r_out = match style {
                JointStyle::Snap { .. } => dm.finger_ri + dm.finger_t + flex,
                JointStyle::Keyed => dm.receiver_width / 2.0 + c,
            };
            out.push(cyl_z(backend, r_out, -dm.receiver_bottom, dm.lip_top)?);
        }
        (JointKind::Hinge, style, side) => {
            let w = dm.length / 2.0;
            let half_y = match style {
                JointStyle::Snap { .. } => dm.finger_ri + dm.finger_t + flex,
                JointStyle::Keyed => dm.receiver_width / 2.0 + c,
            };
            // The pin's bore / cradle along the hinge axis (joint X), over the feature's
            // own length (beyond it the pin and cheeks are the free-bodies proof's).
            let bore = |backend: &mut _| -> Option<crate::geom::Handle> {
                let b =
                    crate::geom::GeometryBackend::cylinder(backend, dm.cavity_d, 2.0 * w).ok()?;
                let b = crate::geom::GeometryBackend::rotate(
                    backend,
                    b,
                    0.0,
                    1.0,
                    0.0,
                    std::f64::consts::FRAC_PI_2,
                )
                .ok()?;
                crate::geom::GeometryBackend::translate(backend, b, -w, 0.0, 0.0).ok()
            };
            match (style, side) {
                (JointStyle::Snap { .. }, JointSide::Receiver) => {
                    out.push(boxed(
                        backend,
                        (-w, w),
                        (-half_y, half_y),
                        (dm.finger_root, dm.lip_top + c),
                    )?);
                    out.push(bore(backend)?);
                    let r = dm.cavity_d / 2.0;
                    out.push(boxed(backend, (-w, w), (-r, r), (dm.lip_top, path_top))?);
                }
                (JointStyle::Keyed, JointSide::Receiver) => {
                    out.push(bore(backend)?);
                    let o = dm.opening / 2.0;
                    out.push(boxed(backend, (-w, w), (-o, o), (0.0, path_top))?);
                }
                (_, JointSide::Mover) => {
                    out.push(boxed(
                        backend,
                        (-w, w),
                        (-half_y, half_y),
                        (-dm.receiver_bottom, dm.lip_top),
                    )?);
                }
                // Returned above (a hinge has no lock).
                (_, JointSide::Lock) => {}
            }
        }
        // Returned above.
        (JointKind::Ball, _, JointSide::Lock) | (JointKind::Tongue, _, _) => {}
    }
    Some(out)
}

/// Where `h` lies, for a message (`` around x …``); empty when it cannot be measured.
fn place_of(
    backend: &mut impl crate::geom::GeometryBackend,
    h: crate::geom::GeometryResult<crate::geom::Handle>,
) -> String {
    h.ok()
        .and_then(|h| backend.measure_bbox(h).ok())
        .map(|b| {
            format!(
                " around x {}..{}, y {}..{}, z {}..{} mm",
                num(b.min[0]),
                num(b.max[0]),
                num(b.min[1]),
                num(b.max[1]),
                num(b.min[2]),
                num(b.max[2])
            )
        })
        .unwrap_or_default()
}

/// REVIEW 9 — a space of the joint no material of one part but its own joint feature may
/// occupy: `vol((part \ feature) ∩ space) ≤` [`KEEP_OUT_TOL`].
///  - The KEEP-OUT space ([`keep_out_solids`]). Added material (a collar bracing the fingers,
///    a post in the cavity, a body inside the socket) is `E0739` — the beam model, the
///    retention proof and the certified insertion interference no longer describe the part.
///  - W5c: the lock collar's TRAVEL PATH ([`crate::joint_lock::lock_envelope`]). Material
///    there is `E0742` (the collar could not reach — or stay in — its locked position, or the
///    material braces the fingers).
struct Zone {
    side: JointSide,
    /// The travel path of the collar, not the keep-out space.
    lock_path: bool,
    /// The part's rest and the solids that make up the space, placed by the joint frame
    /// (`None`: the part is its feature alone, nothing can be in the way).
    space: Result<Option<(crate::geom::Handle, Vec<crate::geom::Handle>)>, String>,
}

impl Zone {
    fn keep_out(
        backend: &mut impl crate::geom::GeometryBackend,
        spec: &JointSpec,
        w: &Transform,
        part: &JointPart,
    ) -> Zone {
        let side = part.side;
        Zone {
            side,
            lock_path: false,
            space: Self::space(backend, w, part, |b| {
                keep_out_solids(b, spec, side).ok_or("the keep-out space could not be built")
            }),
        }
    }

    fn lock_path(
        backend: &mut impl crate::geom::GeometryBackend,
        spec: &JointSpec,
        ld: &crate::joint_lock::LockDims,
        w: &Transform,
        part: &JointPart,
    ) -> Zone {
        let c = spec.sizing.running_clearance.value;
        Zone {
            side: part.side,
            lock_path: true,
            space: Self::space(backend, w, part, |b| {
                crate::joint_lock::lock_envelope(b, &spec.dims, ld, c)
                    .map(|envelope| vec![envelope])
                    .ok_or("the lock's travel envelope could not be built")
            }),
        }
    }

    fn space<B: crate::geom::GeometryBackend>(
        backend: &mut B,
        w: &Transform,
        part: &JointPart,
        build: impl FnOnce(&mut B) -> Result<Vec<crate::geom::Handle>, &'static str>,
    ) -> Result<Option<(crate::geom::Handle, Vec<crate::geom::Handle>)>, String> {
        let Some(rest) = part.rest.clone()? else {
            return Ok(None);
        };
        let placed: Result<Vec<_>, _> = build(backend)?
            .into_iter()
            .map(|k| apply_transform(backend, k, w))
            .collect();
        Ok(Some((rest, placed.map_err(|e| e.to_string())?)))
    }

    /// The part's rest against each solid of the space, when there is anything to measure.
    fn pairs(&self) -> impl Iterator<Item = (crate::geom::Handle, crate::geom::Handle)> + '_ {
        self.space
            .iter()
            .flatten()
            .flat_map(|(rest, solids)| solids.iter().map(|&k| (*rest, k)))
    }

    /// The FAIL / INDETERMINATE line of the space for the common volumes `overlaps` of the
    /// part's rest with each of its solids; `None` when the space is free.
    fn blocked(
        &self,
        backend: &mut impl crate::geom::GeometryBackend,
        spec: &JointSpec,
        overlaps: Vec<Result<f64, String>>,
    ) -> Option<ProofLine> {
        let whose = side_name(spec, self.side);
        let unmeasured = |e: &str| {
            let what = if self.lock_path {
                "lock path unmeasured"
            } else {
                "keep-out space unmeasured"
            };
            Some(ProofLine::indeterminate(
                format!("{what}: {e}"),
                String::new(),
            ))
        };
        let (rest, solids) = match &self.space {
            Ok(Some((rest, solids))) => (*rest, solids),
            Ok(None) => return None,
            Err(e) => return unmeasured(e),
        };
        for (&k, overlap) in solids.iter().zip(overlaps) {
            let v = match overlap {
                Ok(v) if v <= KEEP_OUT_TOL => continue,
                Ok(v) => v,
                Err(e) => return unmeasured(&e),
            };
            let blocking = backend.intersect(rest, k);
            let place = place_of(backend, blocking);
            return Some(if self.lock_path {
                ProofLine::fail(
                    "E0742",
                    Some(-v),
                    format!(
                        "LOCK BLOCKED: {}mm³ of the {whose}'s part (not the joint feature){place} lies in \
                         the lock collar's travel path (from its parked position on the flange up to \
                         its locked position over the finger tips) — the collar cannot be parked or \
                         locked",
                        num(v)
                    ),
                    "keep the part's other material out of the ring around the socket the collar slides \
                     in (radius up to `j.receiver_width / 2` + the running clearance, from the flange to \
                     the collar's top)"
                        .to_string(),
                )
            } else {
                ProofLine::fail(
                    "E0739",
                    Some(-v),
                    format!(
                        "material ADDED into the joint's keep-out space on the {whose} side: {}mm³ of the \
                         part (not the joint feature){place} occupies the {} — the joint's proofs no \
                         longer describe the part",
                        num(v),
                        if spec.style.is_snap() {
                            "fingers' flex room / cavity / insertion path"
                        } else {
                            "cavity / slot / insertion path"
                        }
                    ),
                    "keep the part's other material out of the joint's space (do not fuse collars, \
                     posts or bodies into the socket / barrel or the room its fingers flex into)"
                        .to_string(),
                )
            });
        }
        None
    }
}

/// W5c — the region (world) a locked joint's MOVER FEATURE never enters over its
/// operating set: outside the collar's outer radius (plus the running clearance) below the
/// collar's top. The ball stays inside its sphere (smaller than the collar), and the neck's
/// points below the collar's top lie within `z_top tan φ + (neck + tol)/(2 cos φ)` of the
/// axis at the operating tilt `φ` (a peg's fins within the finger ring). `None` when that
/// bound does not hold (then nothing is exempt).
fn lock_feature_exempt(
    backend: &mut impl crate::geom::GeometryBackend,
    spec: &JointSpec,
    ld: &crate::joint_lock::LockDims,
    w: &Transform,
) -> Option<crate::geom::Handle> {
    let dm = &spec.dims;
    let tol = size_tolerance(&spec.sizing).max(1.0);
    let c = spec.sizing.running_clearance.value;
    let tilt = match spec.range {
        JointRange::Ball { tilt, .. } => tilt,
        JointRange::Hinge { .. } => return None,
    };
    let top = ld.z_collar[2];
    let r_in = ld.r_outer + c;
    // Generous tolerances (≥ 1 mm on every size) keep the bound clearly conservative.
    let neck = (top + tol) * tilt.tan() + (dm.neck_d + tol) / (2.0 * tilt.cos());
    let ball = (dm.d + tol) / 2.0;
    let fins = if spec.ext.peg { ld.fin[1] + tol } else { 0.0 };
    let reach = neck.max(ball).max(fins);
    if reach.is_nan() || reach >= r_in {
        return None;
    }
    let big = 1.0e4;
    let outer = backend.cylinder(2.0 * big, big).ok()?;
    let inner = backend.cylinder(2.0 * r_in, big + 2.0).ok()?;
    let inner = backend.translate(inner, 0.0, 0.0, -1.0).ok()?;
    let ring = backend.cut(outer, inner).ok()?;
    let ring = backend.translate(ring, 0.0, 0.0, top - big).ok()?;
    apply_transform(backend, ring, w).ok()
}

/// The fraction of one extrusion VOXEL (`layer_height × line_width²`) a placed joint
/// feature may lose in its part before it counts as ALTERED: boolean round-off on the
/// exact shared faces. An ABSOLUTE, process-derived tolerance — whatever the joint's
/// size, anything that prints (a slice one layer thick across even one line width of a
/// finger, a hook tip) removes at least a whole voxel, four times this tolerance. (A
/// tolerance relative to the feature's volume grows with `d³` and, from roughly
/// `d ≈ 60 mm`, let a layer-thick slice through a finger or a hook hide inside it.)
pub const INTACT_VOXEL_FRACTION: f64 = 0.25;

/// The material (mm³) a placed joint feature may lose in a part printed with `s`
/// before it counts as altered: [`INTACT_VOXEL_FRACTION`] of one extrusion voxel.
pub fn integrity_tolerance(s: &FdmSettings) -> f64 {
    INTACT_VOXEL_FRACTION * s.layer_height.value * s.line_width.value * s.line_width.value
}

/// REVIEW 1 — the joint feature `f` (world-placed) of `part` must survive INTACT in it:
/// `vol(f) − vol(f ∩ part)` (the second measured as `overlap`) within
/// [`integrity_tolerance`] of the part's settings. A later `cut` (or a trim) that removes any of it — a socket wall, half the
/// fingers, a lip, a layer-thick slice — would leave the analytic proof reasoning about
/// geometry that is no longer there: that is `E0736`, naming the feature, the lost
/// volume and where it was lost. `Ok((lost, tolerance))` when intact; `Err` carries the
/// FAIL / INDETERMINATE line.
fn feature_intact(
    backend: &mut impl crate::geom::GeometryBackend,
    spec: &JointSpec,
    part: &JointPart,
    overlap: Result<f64, String>,
) -> Result<(f64, f64), ProofLine> {
    let what = side_name(spec, part.side);
    let volume = backend.volume(part.feature).map_err(|e| e.to_string());
    let (v, c) = match volume.and_then(|v| Ok((v, overlap?))) {
        Ok(x) => x,
        Err(e) => {
            return Err(ProofLine::indeterminate(
                format!("feature integrity unmeasured: {e}"),
                String::new(),
            ))
        }
    };
    let lost = (v - c).max(0.0);
    let tol = integrity_tolerance(&part.settings);
    if lost <= tol {
        return Ok((lost, tol));
    }
    let gone = backend.cut(part.feature, part.part);
    let place = place_of(backend, gone);
    Err(ProofLine::fail(
        "E0736",
        Some(-lost),
        format!(
            "the joint's {what} is NOT INTACT in its part: {}mm³ of it is missing{place} \
             (more than the {}mm³ round-off allowance) — a later `cut` or trim altered the \
             joint, so none of its proofs apply",
            num(lost),
            num(tol)
        ),
        "cut / trim the part so the placed joint feature stays whole (keep clear of the \
         socket, its fingers and lips), or move the feature"
            .to_string(),
    ))
}

/// The smallest interface a joint feature may share with the rest of its part, in shell
/// depths per side: a section narrower than two shells (`perimeters × line_width`) each
/// way is perimeter lines with no solid core — a printed hairline, not an attachment.
pub const ATTACH_MIN_SHELLS: f64 = 2.0;

/// The safety factor on the attachment's LOAD floor: the interface must carry the
/// joint's design hand force (the larger of its `max_insert` and `hold`) at no more than
/// `1 / ATTACH_SAFETY` of the part's ACROSS-LAYER tensile strength (the weakest direction
/// of a print; the interface is often a layer boundary) [estimated: printed interlayer
/// strength scatters by tens of percent].
pub const ATTACH_SAFETY: f64 = 2.0;

/// The builder's designed ATTACHMENT FACE of one side of a joint (mm²): the face that is
/// meant to be fused to the part's body — a ball's neck top (`z = mover_top`), a
/// socket's base disc (`z = −receiver_bottom`), a hinge's two cheek tops, a barrel's /
/// clip's foot.
pub fn attachment_face_area(spec: &JointSpec, side: JointSide) -> f64 {
    let dm = &spec.dims;
    match (spec.kind, side) {
        (JointKind::Ball, JointSide::Mover) => std::f64::consts::PI * (dm.neck_d / 2.0).powi(2),
        (JointKind::Ball, JointSide::Receiver) => {
            std::f64::consts::PI * (dm.receiver_width / 2.0).powi(2)
        }
        (JointKind::Hinge, JointSide::Mover) => {
            let t_ch = (2.0 * shell(&spec.sizing)).max(0.25 * dm.d);
            2.0 * t_ch * dm.receiver_width
        }
        (JointKind::Hinge, JointSide::Receiver) => dm.length * dm.receiver_width,
        // W5d: the tongue's foot (its whole section at the mounting face); the seat's base
        // block around its slot.
        (JointKind::Tongue, JointSide::Mover) => {
            spec.tongue().map_or(0.0, |t| t.dims.t * t.dims.width)
        }
        (JointKind::Tongue, JointSide::Receiver) => spec.tongue().map_or(0.0, |t| {
            let (sx, sy) = t.dims.slot_half();
            4.0 * (t.dims.half_x * t.dims.half_y - sx * sy)
        }),
        (_, JointSide::Lock) => spec.lock().map_or(0.0, |l| {
            std::f64::consts::PI * (l.dims.r_outer.powi(2) - l.dims.r_bore.powi(2))
        }),
    }
}

/// The contact area (mm²) a joint feature needs with the rest of its part, and the
/// reason in words: the larger of the PRINT floor (`(ATTACH_MIN_SHELLS × shell)²`) and the
/// LOAD floor (`ATTACH_SAFETY × max(max_insert, hold) / σ_z`, the part's material — or the
/// weakest FDM filament when it has none), capped at the builder's own attachment face
/// ([`attachment_face_area`]): a feature fused over its whole designed face is attached as
/// well as the joint can be. A floor against hairline / point contact, not a strength
/// proof of the part (that is a `load_case`, LANGUAGE.md §9.2).
pub fn attachment_required(
    spec: &JointSpec,
    side: JointSide,
    settings: &FdmSettings,
    material: Option<&'static Material>,
) -> (f64, String) {
    let a_print = (ATTACH_MIN_SHELLS * shell(settings)).powi(2);
    if side == JointSide::Lock {
        // The collar carries no external load (its detent and its push only): the PRINT
        // floor alone, capped at its bottom face.
        let face = attachment_face_area(spec, side);
        return if face < a_print {
            (face, format!("its whole bottom face, {}mm²", num(face)))
        } else {
            (
                a_print,
                format!(
                    "{}mm²: two shells ({}mm) each way",
                    num(a_print),
                    num(ATTACH_MIN_SHELLS * shell(settings))
                ),
            )
        };
    }
    let (sigma, mat) = match material.filter(|m| m.fdm_filament()) {
        Some(m) => (m.mechanical.tensile_strength_z.value, m.ident),
        None => crate::material::MATERIALS
            .iter()
            .filter(|m| m.fdm_filament())
            .map(|m| (m.mechanical.tensile_strength_z.value, m.ident))
            .fold((f64::INFINITY, "fdm"), |a, b| if b.0 < a.0 { b } else { a }),
    };
    let force = spec.max_insert.max(spec.hold);
    let a_load = ATTACH_SAFETY * force / sigma;
    let face = attachment_face_area(spec, side);
    let floor = a_print.max(a_load);
    if face < floor {
        (
            face,
            format!(
                "its whole designed attachment face, {}mm² (smaller than the {}mm² floor)",
                num(face),
                num(floor)
            ),
        )
    } else if a_load >= a_print {
        (
            a_load,
            format!(
                "{}mm²: {}N at half the {}MPa across-layer strength of {mat}",
                num(a_load),
                num(force),
                num(sigma)
            ),
        )
    } else {
        (
            a_print,
            format!(
                "{}mm²: two shells ({}mm) each way",
                num(a_print),
                num(ATTACH_MIN_SHELLS * shell(settings))
            ),
        )
    }
}

/// THE ATTACHMENT PROOF of one side: (a) the jointed part is ONE piece of material
/// ([`crate::geom::GeometryBackend::connected_pieces`]; more is `E0740` — printed, the
/// stray piece, often the socket or ball itself, simply falls off) and (b) the feature
/// shares a real interface with the rest of its part: the contact area
/// `(A(feature) + A(rest) − A(part)) / 2` (exact face areas; `rest = part \ feature`) is
/// at least [`attachment_required`] (`E0741` — a hairline, an edge or a point contact
/// carries no load). `Ok((margin mm², detail))` when attached. The wording names the
/// side, not the part (a memoized verdict is shared by identical joints of differently
/// named parts; the diagnostic's head names them). `intact`: whether both features passed
/// the integrity check (the contact-area formula needs the feature to lie inside its part).
fn feature_attached(
    backend: &mut impl crate::geom::GeometryBackend,
    spec: &JointSpec,
    a: &JointPart,
    intact: bool,
) -> Result<(f64, String), ProofLine> {
    let (mname, rname) = spec.feature_names();
    let (what, role, face, body) = if a.side == JointSide::Lock {
        (
            "lock",
            "the lock collar's part",
            "bottom face",
            "outer wall",
        )
    } else if a.side == JointSide::Mover {
        (
            mname,
            "the moving part",
            "top face (`z = j.mover_top` above the joint centre)",
            "top face at `j.mover_top`",
        )
    } else {
        (
            rname,
            "the receiving part",
            "base (`z = -j.receiver_bottom` below the joint centre)",
            "base at `-j.receiver_bottom`",
        )
    };
    let res = (|| -> Result<Result<(f64, String), ProofLine>, String> {
        let pieces = backend
            .connected_pieces(a.part)
            .map_err(|e| e.to_string())?;
        if pieces == 0 {
            return Err("the part holds no material".into());
        }
        if pieces > 1 {
            return Ok(Err(ProofLine::fail(
                "E0740",
                None,
                format!(
                    "NOT ATTACHED: the {what}'s part ({role}) is {pieces} separate pieces of \
                     material — printed, a piece that touches the rest nowhere (or only along \
                     an edge or at a point) falls off, and a joint feature floating free of its \
                     part retains nothing"
                ),
                format!(
                    "fuse the {what} into the body of its part (place it so its {face} meets \
                     the body), or remove the stray piece"
                ),
            )));
        }
        let (need, why) = attachment_required(spec, a.side, &a.settings, a.material);
        let Some(rest) = a.rest.clone()? else {
            // The part IS its feature: nothing to attach to.
            return Ok(Ok((
                f64::INFINITY,
                format!("the {what}'s part is one piece: the {what} alone"),
            )));
        };
        if !intact {
            return Err(format!(
                "the {what}'s contact with the rest of its part is not measured on an altered \
                 feature (see `intact`)"
            ));
        }
        let af = backend.surface_area(a.feature).map_err(|e| e.to_string())?;
        let ar = backend.surface_area(rest).map_err(|e| e.to_string())?;
        let ap = backend.surface_area(a.part).map_err(|e| e.to_string())?;
        let contact = (af + ar - ap) / 2.0;
        // Round-off of three exact face areas; a contact outside [0, min(A_f, A_rest)] is
        // an inconsistent measurement (slivers), never a number to trust.
        let slack = 1e-6 * (af + ar + ap).max(1.0);
        if !(contact.is_finite() && contact >= -slack && contact <= af.min(ar) + slack) {
            return Err(format!(
                "the {what}'s contact area with the rest of its part measured inconsistently \
                 ({}mm²)",
                num(contact)
            ));
        }
        let contact = contact.max(0.0);
        if contact + slack < need * (1.0 - 1e-6) {
            let how = if contact <= slack {
                "shares NO face with the rest of its part (a gap, or contact only along an edge \
                 or at a point)"
                    .to_string()
            } else {
                format!("touches the rest of its part over only {}mm²", num(contact))
            };
            return Ok(Err(ProofLine::fail(
                "E0741",
                Some(contact - need),
                format!(
                    "NOT ATTACHED: the {what} ({role}) {how} — it needs at least {why}; a \
                     hairline joint feature breaks off its part before the joint comes apart"
                ),
                format!(
                    "fuse the {what} onto the body of its part over its {body} (or embed it \
                     deeper), so the interface carries the joint's load"
                ),
            )));
        }
        Ok(Ok((
            contact - need,
            format!(
                "the {what}'s part is one piece and the {what} is fused to the rest over {}mm² \
                 (≥ {why})",
                num(contact)
            ),
        )))
    })();
    match res {
        Ok(x) => x,
        Err(e) => Err(ProofLine::indeterminate(
            format!("attachment unmeasured: {e}"),
            String::new(),
        )),
    }
}

/// `DATUM_JOINT_PROFILE=1`: phase timings of the kernel proofs on stderr (a
/// diagnostic knob of the backend layer; never read by the evaluator).
fn profile(what: &str, t0: Stamp) {
    if profiling() {
        eprintln!("[joint-profile] {what}: {}", t0.report());
    }
}

/// Whether `DATUM_JOINT_PROFILE=1` is set.
fn profiling() -> bool {
    std::env::var("DATUM_JOINT_PROFILE").is_ok_and(|v| v == "1")
}

/// The joint's own neighbourhood as a world box: the receiver feature's extent and the
/// mover feature up to just past its attachment plane — where retention is decided.
fn joint_region(
    backend: &mut impl crate::geom::GeometryBackend,
    spec: &JointSpec,
    w: &Transform,
) -> Option<crate::geom::Handle> {
    let dm = &spec.dims;
    let half_y = dm.receiver_width / 2.0 + 2.0;
    let half_x = match spec.kind {
        JointKind::Ball => half_y,
        JointKind::Hinge => (dm.cheek_gap / 2.0 + dm.d + 2.0).max(half_y),
        JointKind::Tongue => (dm.length / 2.0 + 2.0).max(half_y),
    };
    let z0 = -dm.receiver_bottom - 1.0;
    let z1 = dm.mover_top + 1.0;
    let b = backend.box3(2.0 * half_x, 2.0 * half_y, z1 - z0).ok()?;
    let b = backend.translate(b, -half_x, -half_y, z0).ok()?;
    apply_transform(backend, b, w).ok()
}

/// The first lift of the cross-check's stepped sweep (mm).
const FIRST_LIFT_MM: f64 = 0.05;

/// One probe of the cross-check: the mover at a pose of the joint, lifted along an axis.
struct Probe {
    /// The pose, a joint-frame rotation about the joint centre, and its words.
    rot: [[f64; 3]; 3],
    words: String,
    /// The lift's direction (world).
    axis: [f64; 3],
    /// The lift at which a retained feature MUST overlap the receiver (for the opening axis:
    /// its centre at the lip's top).
    decisive: f64,
    /// Whether an overlap AT the pose is looked for too (a pre-existing overlap is no block).
    check_rest: bool,
}

impl Probe {
    /// Whether the parts' collision meshes PROVE the probe blocked: at one of the lifts the
    /// kernel would try ([`Self::lift`]) the mover shares more than the allowance with the
    /// receiver ([`crate::collide::proves_overlap`]), and at the pose itself — where that is
    /// asked — the parts are proven apart. `false` proves nothing: the kernel decides.
    fn mesh_blocks(
        &self,
        w: &Transform,
        s: &crate::collide::MeshInstance,
        m: &crate::collide::MeshInstance,
        step: f64,
    ) -> bool {
        use crate::collide::{judge_quick, proves_overlap, Quick, Verdict};
        // About the joint centre `o`: x ↦ R x + (o − R o).
        let mut pose = joint_turn(w, &self.rot);
        let turned = pose.apply(w.trans);
        pose.trans = std::array::from_fn(|k| w.trans[k] - turned[k]);
        let posed = m.moved(&pose);
        if self.check_rest
            && !matches!(
                judge_quick(&posed, s, crate::insertion::MOTION_CLEARANCE_ALLOWANCE, 1.0),
                Quick::Done(Verdict::Apart(_))
            )
        {
            return false;
        }
        let blocked_at = |lift: f64| {
            let lifted = posed.moved(&Transform {
                trans: self.axis.map(|a| a * lift),
                ..Transform::IDENTITY
            });
            proves_overlap(&lifted, s, crate::assembly_collision::PRESS_FIT_ALLOWANCE)
        };
        // The decisive lift, then a few of the stepped sweep's below it: a direction straight up
        // is lifted by more than the lip's height. (Not all of them: in a socket cut open every
        // one is a certificate tried in vain before the kernel's sweep.)
        let swept = |part: f64| {
            let steps = (part * self.decisive - FIRST_LIFT_MM) / step;
            FIRST_LIFT_MM + step * steps.round().max(0.0)
        };
        [self.decisive, swept(0.5), swept(0.25), swept(0.75)]
            .into_iter()
            .any(blocked_at)
    }

    /// The probe in the kernel, the mover `m` against the receiver `s`. `Ok(true)` blocked,
    /// `Ok(false)` it clears the receiver, `Err` unmeasured.
    ///
    /// The `decisive` lift is tried first: an overlap proves the block (any overlapping
    /// offset does). Only when it shows none is the full stepped sweep run (`step` ≤ half
    /// the thinnest wall, so a lip cannot be stepped over).
    fn lift(
        &self,
        backend: &mut impl crate::geom::GeometryBackend,
        w: &Transform,
        s: crate::geom::Handle,
        m: crate::geom::Handle,
        step: f64,
    ) -> Result<bool, String> {
        let Probe {
            rot,
            words,
            axis,
            decisive,
            check_rest,
        } = self;
        let posed = turn_in_joint(backend, m, w, rot).map_err(|e| e.to_string())?;
        if *check_rest {
            let v0 = backend.common_volume(posed, s).map_err(|e| e.to_string())?;
            if v0 > crate::insertion::MOTION_CLEARANCE_ALLOWANCE {
                return Err(format!("the parts already overlap at {words}"));
            }
        }
        let lifted = backend
            .translate(
                posed,
                axis[0] * decisive,
                axis[1] * decisive,
                axis[2] * decisive,
            )
            .map_err(|e| e.to_string())?;
        let v = backend
            .common_volume(lifted, s)
            .map_err(|e| e.to_string())?;
        if v > crate::assembly_collision::PRESS_FIT_ALLOWANCE {
            return Ok(true);
        }
        let sb = backend.measure_bbox(s).map_err(|e| e.to_string())?;
        let mb = backend.measure_bbox(posed).map_err(|e| e.to_string())?;
        let proj = |b: &crate::geom::BBox| -> (f64, f64) {
            let mut lo = f64::INFINITY;
            let mut hi = f64::NEG_INFINITY;
            for &x in &[b.min[0], b.max[0]] {
                for &y in &[b.min[1], b.max[1]] {
                    for &z in &[b.min[2], b.max[2]] {
                        let p = x * axis[0] + y * axis[1] + z * axis[2];
                        lo = lo.min(p);
                        hi = hi.max(p);
                    }
                }
            }
            (lo, hi)
        };
        let travel = proj(&sb).1 - proj(&mb).0 + 1.0;
        // The SHARED lift engine of the nest retention proof (A6: no second prover).
        let (hits, tainted) = crate::retention::lift_sweep(
            backend,
            posed,
            &mb,
            *axis,
            &[(0, s, sb)],
            FIRST_LIFT_MM,
            travel,
            step,
            true,
        );
        if !hits.is_empty() {
            return Ok(true);
        }
        if tainted {
            return Err(format!("a lift sample at {words} could not be measured"));
        }
        Ok(false)
    }
}

/// The KERNEL CROSS-CHECK: the real parts, lifted along the opening axis at the
/// operating poses of [`probe_poses`] and pulled in the 26 cube directions at the neutral
/// pose, must be blocked. It is a CONSISTENCY check on sampled poses, not the proof: the
/// retention proof is the certified analytic one, and it transfers to the real parts
/// because feature integrity checks both directions exactly (booleans, review 9/10) —
/// nothing of either feature removed (`E0736`), nothing added in the joint's keep-out
/// space (`E0739`) — and retention is MONOTONE in material outside that space (more
/// receiver can only block more). Free motion over the whole operating set is certified
/// separately ([`free_bodies`]: Lipschitz over twist and tilt).
fn cross_check(backend: &mut impl crate::geom::GeometryBackend, joint: &PlacedJoint) -> ProofLine {
    let PlacedJoint { spec, proof, w, .. } = joint;
    let (s_h, m_h) = (joint.receiver, joint.mover);
    let step = (shell(&spec.sizing) / 2.0).clamp(0.05, CROSS_CHECK_STEP_MM);
    // The lift that brings the feature's centre to the lip's top.
    let decisive = spec.dims.lip_top.max(0.5);
    let mut probes: Vec<Probe> = probe_poses(spec)
        .into_iter()
        .enumerate()
        .map(|(i, (rot, words))| Probe {
            rot,
            words,
            axis: w.z_axis(),
            decisive,
            // A pre-existing overlap at a pose is the free-motion proof's E0734; the
            // neutral pose (index 0) is measured here too, so a PASS never rests on one.
            check_rest: i == 0,
        })
        .collect();
    let poses = probes.len();
    // REVIEW 1: not only the opening axis — the feature must be held in EVERY direction
    // (a socket wall cut away lets it slide out sideways). The 26 directions of the cube
    // (faces, edges, corners) at the neutral pose: a retained feature moved by the
    // cavity's radius in any of them must meet the receiver.
    let lateral = spec.dims.cavity_d / 2.0 + spec.dims.d / 4.0;
    for i in -1i32..=1 {
        for j in -1i32..=1 {
            for k in -1i32..=1 {
                if (i, j, k) == (0, 0, 0) {
                    continue;
                }
                let l = ((i * i + j * j + k * k) as f64).sqrt();
                let u = [i as f64 / l, j as f64 / l, k as f64 / l];
                probes.push(Probe {
                    rot: ball_pose(0.0, 0.0, 0.0),
                    words: format!("the neutral pose, pulled toward ({i}, {j}, {k})"),
                    axis: w.apply_dir(u),
                    decisive: lateral,
                    check_rest: false,
                });
            }
        }
    }
    // First the parts' collision meshes: a probe whose overlap they PROVE needs no boolean.
    // They only ever prove a probe BLOCKED; that one is not, or could not be measured, is the
    // kernel's word alone.
    let meshes = joint
        .parts
        .as_ref()
        .and_then(|p| p.receiver.mesh.as_ref().zip(p.mover.mesh.as_ref()));
    let proven: Vec<bool> = {
        use rayon::prelude::*;
        probes
            .par_iter()
            .map(|probe| meshes.is_some_and(|(s, m)| probe.mesh_blocks(w, s, m, step)))
            .collect()
    };
    // Then both parts clipped to the joint's neighbourhood (a subset of the mover hitting
    // a subset of the receiver is a real block). Any pose the clipped probe cannot show
    // blocked is re-probed with the WHOLE parts — never a weaker verdict.
    let mut clipped = None;
    let mut blocked = [0usize; 2];
    let mut unblocked: Option<String> = None;
    let mut unmeasured: Option<String> = None;
    for (i, (probe, proven)) in probes.into_iter().zip(proven).enumerate() {
        let res = if proven {
            Ok(true)
        } else {
            if profiling() {
                eprintln!("[joint-profile] cross-check in the kernel: {}", probe.words);
            }
            let clipped = *clipped.get_or_insert_with(|| {
                let region = joint_region(backend, spec, w)?;
                let sc = backend.intersect(s_h, region).ok()?;
                let mc = backend.intersect(m_h, region).ok()?;
                Some((sc, mc))
            });
            let mark = backend.arena_mark();
            let mut res = match clipped {
                Some((sc, mc)) => probe.lift(backend, w, sc, mc, step),
                None => Ok(false),
            };
            let _ = backend.arena_truncate(mark);
            if res != Ok(true) {
                res = probe.lift(backend, w, s_h, m_h, step);
                let _ = backend.arena_truncate(mark);
            }
            res
        };
        match res {
            Ok(true) => blocked[usize::from(i >= poses)] += 1,
            Ok(false) => {
                unblocked.get_or_insert(probe.words);
            }
            Err(e) => {
                unmeasured.get_or_insert(e);
            }
        }
    }
    let [blocked, directions] = blocked;
    let analytic_retained = proof.retained.status == Status::Pass;
    if let Some(pose) = unblocked {
        if analytic_retained {
            let (m, r) = spec.kind.feature_names();
            return ProofLine::fail(
                "E0735",
                None,
                format!(
                    "the kernel DISAGREES with the retention proof: at {pose} the real {m} pulls \
                     straight out of its {r} along the opening axis without touching it — \
                     something in the built geometry (a later `cut`, a missing lip) opens the \
                     joint"
                ),
                "do not cut or fuse over the joint features after placing them; keep the \
                 builder's socket / barrel intact around its opening"
                    .to_string(),
            );
        }
        return ProofLine::indeterminate(
            format!("straight extraction is NOT blocked at {pose} (the analytic proof failed too)"),
            String::new(),
        );
    }
    if let Some(e) = unmeasured {
        return ProofLine::indeterminate(format!("cross-check unmeasured: {e}"), String::new());
    }
    ProofLine::pass(
        None,
        format!(
            "extraction is blocked along the opening axis at all {blocked} probed operating \
             poses and in all {directions} directions at the neutral pose (agrees with the \
             retention proof)"
        ),
    )
}

/// The FIXED body of a free-motion check: its solid, and the collision mesh of a body that
/// CONTAINS it (its whole part) when there is one.
#[derive(Clone)]
struct Fixed {
    h: crate::geom::Handle,
    mesh: Option<crate::collide::MeshInstance>,
}

/// A swept ENVELOPE of a moving piece: a connected region of the joint's twist frame that
/// holds the piece at every pose of the operating set. A fixed body that keeps a positive
/// SEPARATION from it (not the boundary distance, which reads a body wholly inside the
/// envelope as apart) proves the piece free at every pose at once.
trait Envelope {
    /// A lower bound of the distance of `p` (twist frame) from the region.
    fn distance(&self, p: [f64; 3]) -> f64;

    /// A point of the region (twist frame).
    fn witness(&self) -> [f64; 3];

    /// The region as a solid (twist frame).
    fn solid(&self, backend: &mut impl crate::geom::GeometryBackend)
        -> Option<crate::geom::Handle>;

    /// Whether `mesh` PROVES its body clear of the region ([`crate::collide::clear_of_region`]):
    /// arithmetic on its triangles, no boolean and no distance query. `false` proves nothing.
    /// Every distance takes one of `looks`; where there are none left, nothing is proven.
    fn clear_by_mesh(
        &self,
        frame: &Transform,
        mesh: &crate::collide::MeshInstance,
        looks: &Cell<usize>,
    ) -> bool {
        let local = frame.inverse();
        crate::collide::clear_of_region(mesh, KERNEL_CONTACT_MM, frame.apply(self.witness()), |p| {
            let Some(left) = looks.get().checked_sub(1) else {
                return f64::NAN;
            };
            looks.set(left);
            self.distance(local.apply(p))
        })
    }

    /// Whether the kernel measures `fixed` clear of the region.
    fn clear_by_kernel(
        &self,
        backend: &mut impl crate::geom::GeometryBackend,
        frame: &Transform,
        fixed: crate::geom::Handle,
    ) -> bool {
        let mark = backend.arena_mark();
        let clear = self
            .solid(backend)
            .and_then(|solid| apply_transform(backend, solid, frame).ok())
            .and_then(|world| clear_of(backend, world, fixed));
        let _ = backend.arena_truncate(mark);
        clear.unwrap_or(false)
    }
}

/// How many chords stand for the spherical cap of a [`HalfspaceCap`]'s solid.
const CAP_CHORDS: usize = 16;

/// HALF-SPACE envelope (ball joints, sound): a piece of the mover lying at joint-`z ≥ h`
/// (measured) and within radius `reach` of the joint centre stays, over the tilt cone (the
/// twist about its own axis keeps a half-space), inside the union of the half-spaces
/// `{x·n ≥ h}` (`n` in the cone) intersected with the ball of radius `reach`.
struct HalfspaceCap {
    h: f64,
    tilt: f64,
    reach: f64,
}

impl HalfspaceCap {
    /// The cap of a piece with the box `bb` (joint frame) within `reach` of the centre; `None`
    /// when it has none.
    fn of(spec: &JointSpec, reach: f64, bb: &crate::geom::BBox) -> Option<HalfspaceCap> {
        let JointRange::Ball { tilt, .. } = spec.range else {
            return None;
        };
        let h = bb.min[2];
        (reach.is_finite() && h.is_finite() && h > 0.0).then_some(HalfspaceCap { h, tilt, reach })
    }
}

impl Envelope for HalfspaceCap {
    /// `max_n p·n` over the cone is `|p| cos(θ − tilt)` (`θ` the angle of `p` from the axis;
    /// `|p|` inside the cone), and the half-spaces' complement is convex, so `h` less that is
    /// the distance from their union. `h` is taken at the chords of [`Self::solid`].
    fn distance(&self, p: [f64; 3]) -> f64 {
        let r = p[0].hypot(p[1]).hypot(p[2]);
        let theta = p[0].hypot(p[1]).atan2(p[2]);
        let h = self.h * (self.tilt / (2 * CAP_CHORDS) as f64).cos();
        (h - r * (theta - self.tilt).max(0.0).cos()).max(r - self.reach)
    }

    fn witness(&self) -> [f64; 3] {
        [0.0, 0.0, (self.h + self.reach) / 2.0]
    }

    /// A solid of revolution (chords inside the spherical cap so it over-covers), clipped to
    /// the ball.
    fn solid(
        &self,
        backend: &mut impl crate::geom::GeometryBackend,
    ) -> Option<crate::geom::Handle> {
        let (h, tilt) = (self.h, self.tilt);
        let big = self.reach + 1.0;
        let (st, ct) = tilt.sin_cos();
        let mut pts: Vec<(f64, f64)> = vec![(0.0, h)];
        for i in 1..=CAP_CHORDS {
            let a = tilt * i as f64 / CAP_CHORDS as f64;
            pts.push((h * a.sin(), h * a.cos()));
        }
        if st > 1e-12 {
            let z_at_big = (h - big * st) / ct;
            if z_at_big >= -big {
                pts.push((big, z_at_big));
                pts.push((big, big));
            } else {
                let r_at = (h + big * ct) / st;
                pts.push((r_at, -big));
                pts.push((big, -big));
                pts.push((big, big));
            }
        } else {
            pts.push((big, h));
            pts.push((big, big));
        }
        pts.push((0.0, big));
        let face = backend.profile(&pts).ok()?;
        let solid = backend
            .revolve_profile(face, crate::geom::ProfileAxis::Y, std::f64::consts::TAU)
            .ok()?;
        // Only the reach of this piece matters: clip the envelope to its ball.
        let ball = backend.sphere(2.0 * self.reach).ok()?;
        backend.intersect(solid, ball).ok()
    }
}

/// Whether `a` keeps more than the contact allowance ([`KERNEL_CONTACT_MM`]) from `b` — the
/// decision every envelope is built for, asked without the distance itself
/// ([`crate::geom::GeometryBackend::separation_exceeds`]). `None` when it cannot be measured.
fn clear_of(
    backend: &mut impl crate::geom::GeometryBackend,
    a: crate::geom::Handle,
    b: crate::geom::Handle,
) -> Option<bool> {
    backend.separation_exceeds(a, b, KERNEL_CONTACT_MM).ok()
}

/// The TWIST frame of a joint in the world: `+Z` along the axis the operating set
/// twists about (a ball's neck = joint `Z`; a hinge's pin = joint `X`).
fn twist_frame(spec: &JointSpec, w: &Transform) -> Transform {
    match spec.kind {
        JointKind::Ball | JointKind::Tongue => *w,
        JointKind::Hinge => {
            // Joint X → frame Z: a quarter turn about joint Y.
            let q = Transform::rotation(0.0, 1.0, 0.0, std::f64::consts::FRAC_PI_2)
                .unwrap_or(Transform::IDENTITY);
            w.compose(&q)
        }
    }
}

/// The exact-geometry box of `h` (`measure_bbox_tight`: optimized on the true curves and
/// surfaces, unlike the fast box that takes a trimmed sphere's whole extent), inflated by
/// [`TIGHT_BOX_INFLATE_MM`] to absorb the optimizer's precision — still an enclosure.
fn tight_box(
    backend: &mut impl crate::geom::GeometryBackend,
    h: crate::geom::Handle,
) -> Option<crate::geom::BBox> {
    let b = backend.measure_bbox_tight(h).ok()?;
    let e = TIGHT_BOX_INFLATE_MM;
    Some(crate::geom::BBox {
        min: [b.min[0] - e, b.min[1] - e, b.min[2] - e],
        max: [b.max[0] + e, b.max[1] + e, b.max[2] + e],
    })
}

/// The inflation of an exact-geometry box (mm) in the envelope tests.
pub const TIGHT_BOX_INFLATE_MM: f64 = 0.01;

/// SWEPT-BOX envelope (sound): the operating set is a TWIST about one axis (the ball's
/// neck / the hinge's pin) by `τ ∈ [t0, t1]`, then a SWING of at most `σ` (ball tilt;
/// 0 for a hinge). In spherical coordinates about the twist axis (radius, azimuth,
/// elevation) a piece whose box spans radii `[a, b]`, azimuths `[α0, α1]` and elevations
/// `[ε0, ε1]` therefore stays inside radii `[a, b]`, azimuths `[α0 + t0 − δ, α1 + t1 + δ]`
/// and elevations `[ε0 − σ, ε1 + σ]` (`δ = asin(sin σ / cos ε)`, the azimuth a cap of
/// radius `σ` spans at latitude `ε`; full azimuth near the pole).
struct SweptSector {
    /// The radii of the spherical shell.
    r_in: f64,
    r_out: f64,
    /// The elevations.
    el_lo: f64,
    el_hi: f64,
    /// The azimuths: from `start` over `span` (a full turn or more: all of them).
    start: f64,
    span: f64,
}

impl SweptSector {
    /// The sector of a piece with the box `bb` (twist frame) between the radii `r_lo` and
    /// `r_hi` from the centre.
    fn of(spec: &JointSpec, [r_lo, r_hi]: [f64; 2], bb: &crate::geom::BBox) -> SweptSector {
        use std::f64::consts::{FRAC_PI_2, PI, TAU};
        let (t0, t1, sigma) = match spec.range {
            JointRange::Ball { tilt, twist } => {
                let tw = twist.min(PI);
                (-tw, tw, tilt)
            }
            JointRange::Hinge { lo, hi } => (lo, hi, 0.0),
        };
        // Radii.
        let near = (0..3)
            .map(|k| {
                let d = bb.min[k].max(0.0).max(-bb.max[k]);
                d * d
            })
            .sum::<f64>()
            .sqrt();
        let mut far: f64 = 0.0;
        for &x in &[bb.min[0], bb.max[0]] {
            for &y in &[bb.min[1], bb.max[1]] {
                for &z in &[bb.min[2], bb.max[2]] {
                    far = far.max((x * x + y * y + z * z).sqrt());
                }
            }
        }
        // Distance of the box's XY rectangle from the axis (0 when it contains it).
        let rho_min = {
            let dx = bb.min[0].max(0.0).max(-bb.max[0]);
            let dy = bb.min[1].max(0.0).max(-bb.max[1]);
            (dx * dx + dy * dy).sqrt()
        };
        // The piece's shell bounds its radii too.
        let near = near.max(r_lo);
        let far = far.min(r_hi);
        let rho_max = [
            bb.min[0].abs().max(bb.max[0].abs()),
            bb.min[1].abs().max(bb.max[1].abs()),
        ];
        let rho_max = rho_max[0].hypot(rho_max[1]);
        // Elevations (atan2(z, ρ) rises with z; for z ≥ 0 it falls with ρ).
        let e_hi = if bb.max[2] >= 0.0 {
            bb.max[2].atan2(rho_min)
        } else {
            bb.max[2].atan2(rho_max)
        };
        let e_lo = if bb.min[2] <= 0.0 {
            bb.min[2].atan2(rho_min)
        } else {
            bb.min[2].atan2(rho_max)
        };
        // Azimuths: an interval attained at the corners when the rectangle misses the axis.
        let full_az = rho_min <= 1e-9;
        let (mut az0, mut az1) = (0.0_f64, TAU);
        if !full_az {
            let cx = (bb.min[0] + bb.max[0]) / 2.0;
            let cy = (bb.min[1] + bb.max[1]) / 2.0;
            let c = cy.atan2(cx);
            let (mut lo_d, mut hi_d) = (0.0_f64, 0.0_f64);
            for &x in &[bb.min[0], bb.max[0]] {
                for &y in &[bb.min[1], bb.max[1]] {
                    let mut d = y.atan2(x) - c;
                    while d > PI {
                        d -= TAU;
                    }
                    while d < -PI {
                        d += TAU;
                    }
                    lo_d = lo_d.min(d);
                    hi_d = hi_d.max(d);
                }
            }
            az0 = c + lo_d;
            az1 = c + hi_d;
        }
        // Grow by the motion.
        let e_abs = e_lo.abs().max(e_hi.abs());
        let delta = if sigma <= 0.0 {
            0.0
        } else if sigma < FRAC_PI_2 - e_abs {
            (sigma.sin() / e_abs.cos()).min(1.0).asin()
        } else {
            PI
        };
        let span = if full_az {
            TAU
        } else {
            (az1 - az0) + (t1 - t0) + 2.0 * delta
        };
        let start = az0 + t0 - delta;
        let el_lo = (e_lo - sigma).max(-FRAC_PI_2);
        let el_hi = (e_hi + sigma).min(FRAC_PI_2);
        SweptSector {
            r_in: (near - 0.01).max(0.0),
            r_out: far + 0.01,
            el_lo,
            el_hi,
            start,
            span,
        }
    }
}

impl Envelope for SweptSector {
    /// The region is an intersection of a shell, two cones about the axis and a wedge of
    /// azimuths: the largest of the distances from each is a lower bound.
    fn distance(&self, p: [f64; 3]) -> f64 {
        use std::f64::consts::{FRAC_PI_2, TAU};
        // The distance of a point at distance `r` from the edge of an angular region it lies
        // the angle `off` outside of.
        let past = |r: f64, off: f64| r * off.clamp(0.0, FRAC_PI_2).sin();
        let rho = p[0].hypot(p[1]);
        let r = rho.hypot(p[2]);
        let el = p[2].atan2(rho);
        let shell = (self.r_in - r).max(r - self.r_out);
        let cones = past(r, self.el_lo - el).max(past(r, el - self.el_hi));
        let wedge = if self.span >= TAU - 1e-9 {
            0.0
        } else {
            // How far past the wedge's end the azimuth lies, and how far before its start.
            let after = (p[1].atan2(p[0]) - self.start).rem_euclid(TAU) - self.span;
            past(rho, after.min(TAU - self.span - after))
        };
        shell.max(cones).max(wedge)
    }

    fn witness(&self) -> [f64; 3] {
        let r = (self.r_in + self.r_out) / 2.0;
        let el = (self.el_lo + self.el_hi) / 2.0;
        let az = self.start + self.span / 2.0;
        [
            r * el.cos() * az.cos(),
            r * el.cos() * az.sin(),
            r * el.sin(),
        ]
    }

    /// EXACT in radius: the spherical shell (true spheres — two analytic faces, so the
    /// distance query stays cheap on many-faced parts; a polygonal meridian made it ~10×
    /// slower) intersected with the elevation × azimuth WEDGE. The wedge's meridian section is
    /// the fan from the centre through `2·r_out` at `el_lo`, the middle elevation and `el_hi`:
    /// each chord subtends at most 90°, so it stays at radius ≥ 2·r_out·cos 45° > r_out — the
    /// fan covers the whole sector out to the shell (x = ρ, y = z).
    fn solid(
        &self,
        backend: &mut impl crate::geom::GeometryBackend,
    ) -> Option<crate::geom::Handle> {
        use std::f64::consts::TAU;
        let SweptSector {
            r_in,
            r_out,
            el_lo,
            el_hi,
            start,
            span,
        } = *self;
        let fan = 2.0 * r_out;
        let el_mid = (el_lo + el_hi) / 2.0;
        let mut pts: Vec<(f64, f64)> = vec![(0.0, 0.0)];
        for e in [el_lo, el_mid, el_hi] {
            pts.push(((fan * e.cos()).max(0.0), fan * e.sin()));
        }
        pts.dedup_by(|p, q| (p.0 - q.0).abs() < 1e-9 && (p.1 - q.1).abs() < 1e-9);
        // Pole to pole: the centre lies ON the axis edge between the two poles — drop it.
        if pts.len() == 4 && pts[1].0 < 1e-9 && pts[3].0 < 1e-9 {
            pts.remove(0);
        }
        if pts.len() < 3 || el_hi - el_lo < 1e-6 {
            return None;
        }
        let face = backend.profile(&pts).ok()?;
        let wedge = if span >= TAU - 1e-9 {
            backend
                .revolve_profile(face, crate::geom::ProfileAxis::Y, TAU)
                .ok()?
        } else {
            let sec = backend
                .revolve_profile(face, crate::geom::ProfileAxis::Y, span)
                .ok()?;
            if start.abs() < 1e-12 {
                sec
            } else {
                backend.rotate(sec, 0.0, 0.0, 1.0, start).ok()?
            }
        };
        let outer = backend.sphere(2.0 * r_out).ok()?;
        let shell = if r_in > 1e-6 {
            let inner = backend.sphere(2.0 * r_in).ok()?;
            backend.cut(outer, inner).ok()?
        } else {
            outer
        };
        backend.intersect(shell, wedge).ok()
    }
}

/// The envelopes of one piece over the whole operating set: clear of a body when one of them is.
struct Swept {
    cap: Option<HalfspaceCap>,
    sector: SweptSector,
}

impl Swept {
    /// Those of a piece with the box `bb` (twist frame) between the radii `r` from the centre.
    fn of(spec: &JointSpec, r: [f64; 2], bb: &crate::geom::BBox) -> Swept {
        Swept {
            cap: HalfspaceCap::of(spec, r[1], bb),
            sector: SweptSector::of(spec, r, bb),
        }
    }

    /// [`Envelope::clear_by_mesh`].
    fn clear_by_mesh(
        &self,
        frame: &Transform,
        mesh: &crate::collide::MeshInstance,
        looks: &Cell<usize>,
    ) -> bool {
        (self.cap.as_ref()).is_some_and(|c| c.clear_by_mesh(frame, mesh, looks))
            || self.sector.clear_by_mesh(frame, mesh, looks)
    }

    /// [`Envelope::clear_by_kernel`].
    fn clear_by_kernel(
        &self,
        backend: &mut impl crate::geom::GeometryBackend,
        frame: &Transform,
        fixed: crate::geom::Handle,
    ) -> bool {
        (self.cap.as_ref()).is_some_and(|c| c.clear_by_kernel(backend, frame, fixed))
            || self.sector.clear_by_kernel(backend, frame, fixed)
    }

    /// The profile's line of a piece.
    fn note(&self, what: &str, clear: bool, by_mesh: bool) {
        if profiling() {
            eprintln!(
                "[joint-profile] {what}: r [{:.2}, {:.2}] el [{:.1}, {:.1}] span {:.1} -> clear {clear} (by the mesh: {by_mesh})",
                self.sector.r_in,
                self.sector.r_out,
                self.sector.el_lo.to_degrees(),
                self.sector.el_hi.to_degrees(),
                self.sector.span.to_degrees(),
            );
        }
    }
}

/// Whether a swept envelope of `piece` over the whole operating set ([`Swept`]) keeps clear of
/// `fixed` — asked of the fixed body's collision mesh first, then, where that proves nothing, of
/// the kernel. `frame`: the joint's twist frame.
fn piece_clear(
    backend: &mut impl crate::geom::GeometryBackend,
    spec: &JointSpec,
    frame: &Transform,
    piece: &Piece,
    fixed: &Fixed,
) -> bool {
    let mark = backend.arena_mark();
    let bb = apply_transform(backend, piece.h, &frame.inverse())
        .ok()
        .and_then(|local| tight_box(backend, local));
    let _ = backend.arena_truncate(mark);
    let Some(bb) = bb else { return false };
    let swept = Swept::of(spec, [piece.r_lo, piece.r_hi], &bb);
    let looks = Cell::new(usize::MAX);
    let by_mesh =
        (fixed.mesh.as_ref()).is_some_and(|mesh| swept.clear_by_mesh(frame, mesh, &looks));
    let clear = by_mesh || swept.clear_by_kernel(backend, frame, fixed.h);
    swept.note("swept box", clear, by_mesh);
    clear
}

/// The region the mover FEATURE can sweep over the operating set (sound): within its
/// reach of the centre, and — a ball — never below `z = −R` (its sphere stays put, its
/// thinner neck starts above the centre and tilts less than 90°); — a hinge — within its
/// axial extent (a turn about the pin axis keeps every point's `x`).
fn feature_swept_region(
    backend: &mut impl crate::geom::GeometryBackend,
    spec: &JointSpec,
    w: &Transform,
    f_m: crate::geom::Handle,
    reach: f64,
) -> Option<crate::geom::Handle> {
    let ball = backend.sphere(2.0 * (reach + 0.01)).ok()?;
    let big = reach + 1.0;
    let cut_box = match spec.kind {
        JointKind::Ball => {
            let r = spec.dims.d / 2.0 + 0.01;
            let b = backend.box3(2.0 * big, 2.0 * big, big + r).ok()?;
            backend.translate(b, -big, -big, -r).ok()?
        }
        JointKind::Hinge => {
            let local = apply_transform(backend, f_m, &w.inverse()).ok()?;
            let bb = tight_box(backend, local)?;
            let b = backend
                .box3(bb.max[0] - bb.min[0] + 0.02, 2.0 * big, 2.0 * big)
                .ok()?;
            backend.translate(b, bb.min[0] - 0.01, -big, -big).ok()?
        }
        // A tongue: its reach ball (no further bound).
        JointKind::Tongue => {
            let b = backend.box3(2.0 * big, 2.0 * big, 2.0 * big).ok()?;
            backend.translate(b, -big, -big, -big).ok()?
        }
    };
    let region = backend.intersect(ball, cut_box).ok()?;
    apply_transform(backend, region, w).ok()
}

/// One piece of a moving body for the free-motion proof: its handle and the radii
/// `[r_lo, r_hi]` (from the joint centre) its material is known to lie within.
#[derive(Clone, Copy, Debug)]
struct Piece {
    h: crate::geom::Handle,
    r_lo: f64,
    r_hi: f64,
}

/// The radii that cut a body within `reach` of the joint centre into its shells: `0`, `r1`,
/// then steps of at least 5 mm to past `reach`.
fn shell_radii(reach: f64, r1: f64) -> Vec<f64> {
    let mut bounds = vec![0.0];
    if reach > r1 * 1.25 {
        let w = ((reach - r1) / 4.0).max(5.0);
        bounds.push(r1);
        while bounds.last().copied().unwrap_or(reach) < reach {
            let next = bounds.last().copied().unwrap_or(reach) + w;
            bounds.push(next.min(reach + 0.01));
        }
    } else {
        bounds.push(reach + 0.01);
    }
    bounds
}

/// The pieces of a moving body for the free-motion proof: its radial shells `[0, r1]`,
/// `[r1, r1 + w]`, … about the joint centre, each halved by the plane through the centre
/// across the twist axis (`frame`'s `z = 0`) — small pieces give tight swept envelopes.
/// A piece holding no material is dropped (measured, never assumed); ANY kernel failure
/// while splitting keeps the WHOLE body as one piece (never a gap). A piece `proven` clear
/// (its radii, whether it is the half at `z ≥ 0`) is left out; their number comes second.
fn body_pieces(
    backend: &mut impl crate::geom::GeometryBackend,
    body: crate::geom::Handle,
    frame: &Transform,
    r1: f64,
    proven: impl Fn([f64; 2], bool) -> bool,
) -> (Vec<Piece>, usize) {
    let o = frame.trans;
    let Ok(bb) = backend.measure_bbox(body) else {
        let whole = Piece {
            h: body,
            r_lo: 0.0,
            r_hi: f64::INFINITY,
        };
        return (vec![whole], 0);
    };
    let reach = reach_from(o, &bb);
    let whole = vec![Piece {
        h: body,
        r_lo: 0.0,
        r_hi: reach,
    }];
    let bounds = shell_radii(reach, r1);
    let mut left_out = 0;
    let split = (|| -> Option<Vec<Piece>> {
        let big = reach + 1.0;
        let mut halves = Vec::new();
        for z0 in [0.0, -big] {
            let hb = backend.box3(2.0 * big, 2.0 * big, big).ok()?;
            let hb = backend.translate(hb, -big, -big, z0).ok()?;
            halves.push(apply_transform(backend, hb, frame).ok()?);
        }
        let mut out = Vec::new();
        for k in 0..bounds.len() - 1 {
            let (a, b) = (bounds[k], bounds[k + 1]);
            let open = [true, false].map(|upper| !proven([a, b], upper));
            left_out += open.iter().filter(|&&open| !open).count();
            if open == [false; 2] {
                continue;
            }
            let outer = backend.sphere(2.0 * b).ok()?;
            let outer = backend.translate(outer, o[0], o[1], o[2]).ok()?;
            if backend.common_volume(body, outer).ok()? <= 1e-9 {
                continue;
            }
            let mut shell = backend.intersect(body, outer).ok()?;
            if a > 0.0 {
                let inner = backend.sphere(2.0 * a).ok()?;
                let inner = backend.translate(inner, o[0], o[1], o[2]).ok()?;
                let in_v = backend.common_volume(shell, inner).ok()?;
                if backend.volume(shell).ok()? - in_v <= 1e-9 {
                    continue;
                }
                if in_v > 1e-9 {
                    shell = backend.cut(shell, inner).ok()?;
                }
            }
            for (&half, _) in halves.iter().zip(open).filter(|(_, open)| *open) {
                if backend.common_volume(shell, half).ok()? <= 1e-9 {
                    continue;
                }
                let h = backend.intersect(shell, half).ok()?;
                out.push(Piece {
                    h,
                    r_lo: a,
                    r_hi: b,
                });
            }
        }
        Some(out)
    })();
    match split {
        Some(p) if !p.is_empty() || left_out > 0 => (p, left_out),
        _ => (whole, 0),
    }
}

/// How many times a piece the envelopes cannot clear is halved before it goes to the
/// Lipschitz-certified sampling.
pub const ENVELOPE_SPLIT_DEPTH: usize = 3;

/// Where a piece with the box `bb` is halved: the axis of its longest extent and the middle of
/// it; `None` for a piece too small to be worth it.
fn halving_plane(bb: &crate::geom::BBox) -> Option<(usize, f64)> {
    let ext = [0, 1, 2].map(|k| bb.max[k] - bb.min[k]);
    let k = (0..3).fold(0, |best, i| if ext[i] > ext[best] { i } else { best });
    (ext[k] >= 0.5).then(|| (k, (bb.min[k] + bb.max[k]) / 2.0))
}

/// Halve `piece` by the plane through the middle of its longest extent in `frame`'s
/// coordinates. `None` on any kernel failure (the caller keeps the whole piece); an
/// empty half is dropped (measured).
fn halve_piece(
    backend: &mut impl crate::geom::GeometryBackend,
    frame: &Transform,
    piece: Piece,
) -> Option<Vec<Piece>> {
    let local = apply_transform(backend, piece.h, &frame.inverse()).ok()?;
    let bb = backend.measure_bbox(local).ok()?;
    let (k, mid) = halving_plane(&bb)?;
    let mut out = Vec::new();
    for (lo, hi) in [(bb.min[k] - 1.0, mid), (mid, bb.max[k] + 1.0)] {
        let mut mn = [bb.min[0] - 1.0, bb.min[1] - 1.0, bb.min[2] - 1.0];
        let mut mx = [bb.max[0] + 1.0, bb.max[1] + 1.0, bb.max[2] + 1.0];
        mn[k] = lo;
        mx[k] = hi;
        let b = backend
            .box3(mx[0] - mn[0], mx[1] - mn[1], mx[2] - mn[2])
            .ok()?;
        let b = backend.translate(b, mn[0], mn[1], mn[2]).ok()?;
        let b = apply_transform(backend, b, frame).ok()?;
        if backend.common_volume(piece.h, b).ok()? <= 1e-9 {
            continue;
        }
        let h = backend.intersect(piece.h, b).ok()?;
        out.push(Piece { h, ..piece });
    }
    Some(out)
}

/// Clear `piece` against `fixed` over the WHOLE operating set by its
/// swept envelopes ([`piece_clear`]), halving it across its longest extent (in `frame`) up to [`ENVELOPE_SPLIT_DEPTH`] times — smaller pieces have tighter
/// envelopes. Returns how many pieces the envelopes cleared and the ones they could not
/// (for the certified poses; a failed split keeps the whole piece — never a gap).
#[allow(clippy::too_many_arguments)]
fn envelope_clear(
    backend: &mut impl crate::geom::GeometryBackend,
    spec: &JointSpec,
    frame: &Transform,
    piece: Piece,
    fixed: &Fixed,
    what: &'static str,
) -> (usize, Vec<Pending>) {
    let mut cleared = 0usize;
    let mut left = Vec::new();
    let mut queue = vec![(piece, 0)];
    while let Some((piece, depth)) = queue.pop() {
        if piece_clear(backend, spec, frame, &piece, fixed) {
            cleared += 1;
        } else if depth < ENVELOPE_SPLIT_DEPTH {
            match halve_piece(backend, frame, piece) {
                Some(parts) => {
                    for p in parts.into_iter().rev() {
                        queue.push((p, depth + 1));
                    }
                }
                None => left.push(Pending::piece(piece, fixed.h, what)),
            }
        } else {
            if profiling() {
                eprintln!(
                    "[joint-profile] pending piece of {what} r [{:.2}, {:.2}]",
                    piece.r_lo, piece.r_hi
                );
            }
            left.push(Pending::piece(piece, fixed.h, what));
        }
    }
    (cleared, left)
}

#[allow(clippy::too_many_arguments)]
fn free_bodies(
    backend: &mut impl crate::geom::GeometryBackend,
    spec: &JointSpec,
    w: &Transform,
    fixed: &JointPart,
    mover: &JointPart,
    feature_exempt: Option<crate::geom::Handle>,
    feature_hull: Option<crate::geom::Handle>,
) -> ProofLine {
    let o = w.trans;
    // The two pairs the analytic proof does not cover. A part that IS its feature has
    // no rest (the cut is empty) — that pair is then vacuous.
    let (s_h, f_m) = (fixed.part, mover.feature);
    // (What is left of the fixed part lies inside it: clear of the part is clear of the rest.)
    let fixed_body = |h| Fixed {
        h,
        mesh: fixed.mesh.clone(),
    };
    let unmeasured =
        |e: String| ProofLine::indeterminate(format!("free motion unmeasured: {e}"), String::new());
    let t_rest = Stamp::now();
    let (m_rest, s_rest) = match (&mover.rest, &fixed.rest) {
        (Ok(m), Ok(s)) => (*m, *s),
        (Err(e), _) | (_, Err(e)) => return unmeasured(e.clone()),
    };
    // Stage 1 — swept ENVELOPES (sound, a few booleans per piece): everything a piece
    // can reach over the WHOLE operating set, checked once against the other part.
    let r1 = (spec.dims.receiver_width / 2.0).max(spec.dims.mover_top) + 2.0;
    let mut pending: Vec<Pending> = Vec::new();
    let mut enveloped = 0usize;
    if let Some(mr) = m_rest {
        let frame = twist_frame(spec, w);
        let t_s = Stamp::now();
        // What the body's mesh proves clear needs no piece of the body.
        let by_surface = (mover.rest_mesh.as_ref())
            .zip(fixed.mesh.as_ref())
            .and_then(|(body, fixed)| SurfaceProof::of(spec, w, &frame, body, fixed));
        let open = [Side::Below, Side::Above]
            .map(|side| !(by_surface.as_ref()).is_some_and(|s| s.side_clear(side, r1)));
        enveloped += open.iter().filter(|&&open| !open).count();
        profile(&format!("  surface (below, above left: {open:?})"), t_s);
        let t_p = Stamp::now();
        // THE BUILDER'S OWN MATING PAIR, analytically: mover material above the receiver
        // feature's clear height can meet the receiver FEATURE at no pose (its designed
        // clearance — the hanger plate over the socket rim), so those pieces are checked
        // against the receiver's REST only; the rest of the body against the whole part.
        // A failed split keeps the whole body against the whole part (never a gap).
        let sides = if open == [false; 2] {
            Vec::new()
        } else {
            match split_at_height(backend, spec, w, mr, open) {
                Some([below, above]) => vec![
                    (Side::Below, below, Some(s_h)),
                    (Side::Above, above, s_rest),
                ],
                None => vec![(Side::Both, Some(mr), Some(s_h))],
            }
        };
        let mut pieces: Vec<(Piece, crate::geom::Handle)> = Vec::new();
        for (side, body, against) in sides {
            let Some(body) = body else { continue };
            let Some(against) = against else {
                // Above the clear height with no receiver rest: nothing to meet.
                enveloped += 1;
                continue;
            };
            let (left, proven) = body_pieces(backend, body, &frame, r1, |r, upper| {
                by_surface.as_ref().is_some_and(|s| s.clear(side, r, upper))
            });
            enveloped += proven;
            pieces.extend(left.into_iter().map(|p| (p, against)));
        }
        profile("  body pieces", t_p);
        for (piece, against) in pieces {
            let (n, left) = envelope_clear(
                backend,
                spec,
                &frame,
                piece,
                &fixed_body(against),
                "the moving part's body",
            );
            enveloped += n;
            pending.extend(left);
        }
    }
    profile("  envelopes", t_rest);
    let t_r = Stamp::now();
    // W5c: a region the mover's FEATURE provably never enters (analytically) is taken out
    // of the receiver's rest for the feature's check only (its body is checked in full).
    let s_rest = match (s_rest, feature_exempt) {
        (Some(sr), Some(x)) => match part_rest(backend, sr, x) {
            Ok(r) => r,
            Err(_) => Some(sr),
        },
        (sr, _) => sr,
    };
    if let Some(sr) = s_rest {
        // The mover's feature stays within its own reach of the centre.
        let fm_reach = backend
            .measure_bbox(f_m)
            .map(|b| reach_from(o, &b))
            .unwrap_or(f64::INFINITY);
        let reach_clear = fm_reach.is_finite()
            && (|| -> Option<bool> {
                let ball = backend.sphere(2.0 * fm_reach).ok()?;
                let ball = backend.translate(ball, o[0], o[1], o[2]).ok()?;
                clear_of(backend, ball, sr)
            })()
            .unwrap_or(false);
        // The mover feature's swept region over the WHOLE set (a ball: its reach ball
        // above `z = −R`; a hinge: its reach ball within the pin's axial slab — a turn
        // about the axis keeps `x`) against the receiver's rest.
        let swept_clear = reach_clear
            || fm_reach.is_finite()
                && feature_swept_region(backend, spec, w, f_m, fm_reach)
                    .and_then(|region| clear_of(backend, region, sr))
                    .unwrap_or(false);
        // A ball feature never dips below `z = −R` of the joint frame at any tilt (the
        // ball stays in its sphere; the neck, thinner, starts above the centre): a
        // receiver body wholly below that plane (exact box) is clear.
        let clear = swept_clear
            || matches!(spec.kind, JointKind::Ball)
                && apply_transform(backend, sr, &w.inverse())
                    .ok()
                    .and_then(|l| tight_box(backend, l))
                    .is_some_and(|b| b.max[2] < -(spec.dims.d / 2.0) - KERNEL_CONTACT_MM);
        if clear {
            enveloped += 1;
        } else {
            if profiling() {
                let local = apply_transform(backend, sr, &w.inverse()).ok();
                let bb = local.and_then(|l| backend.measure_bbox_tight(l).ok());
                eprintln!("[joint-profile] pending receiver side (feature reach {fm_reach:.2}) rest-local {bb:?}");
            }
            // The receiver's rest lies (partly) INSIDE the feature's coarse swept region
            // (a collar's bridge root beside the collar, within the feature's reach):
            // that region is not the feature's path. The FINER sound check, as for the
            // body: the feature in pieces (its ball — its own sphere at every pose — apart
            // from its neck), each through its own swept envelopes; only what they cannot
            // clear goes to the certified poses, each piece with its own reach.
            let frame = twist_frame(spec, w);
            let r1 = (spec.dims.d / 2.0).max(1.0) + 0.01;
            for piece in body_pieces(backend, f_m, &frame, r1, |_, _| false).0 {
                let (n, left) = envelope_clear(
                    backend,
                    spec,
                    &frame,
                    piece,
                    &fixed_body(sr),
                    "the moving part's joint feature",
                );
                enveloped += n;
                pending.extend(left);
            }
        }
    }
    profile("  receiver side", t_r);
    if pending.is_empty() {
        return ProofLine::pass(
            None,
            if enveloped > 0 {
                format!(
                    "the parts' bodies stay clear over the whole operating set ({}): each piece \
                     lies outside the other part's reach (kernel-checked swept envelopes)",
                    spec.range.describe()
                )
            } else {
                "nothing besides the joint features to collide".into()
            },
        );
    }
    // Stage 2 — Lipschitz-certified kernel separations over the operating set for the
    // pieces no envelope cleared: each piece with its own reach as Lipschitz constant. (The
    // boundary distance is Lipschitz too, and a nested pair can only come apart through a
    // contact — but the sample itself must not be a nested pair read as apart: the
    // separation is 0 there, so the overlap is measured.)
    let (lo, hi, radius): ([f64; 3], [f64; 3], PoseRadius) = match spec.range {
        JointRange::Ball { tilt, twist } => {
            let tw = twist.min(std::f64::consts::PI);
            (
                [0.0, 0.0, -tw],
                [tilt, std::f64::consts::TAU, tw],
                ball_pose_radius,
            )
        }
        JointRange::Hinge { lo, hi } => ([lo, 0.0, 0.0], [hi, 0.0, 0.0], |h, _| h[0]),
    };
    let pose_of = |p: &[f64; 3]| -> [[f64; 3]; 3] {
        match spec.range {
            JointRange::Ball { .. } => ball_pose(p[0], p[1], p[2]),
            JointRange::Hinge { .. } => {
                Transform::rotation(1.0, 0.0, 0.0, p[0])
                    .unwrap_or(Transform::IDENTITY)
                    .rot
            }
        }
    };
    let words = |p: &[f64; 3]| -> String {
        match spec.kind {
            JointKind::Ball | JointKind::Tongue => format!(
                "tilt {}° toward {}°, twist {}°",
                deg(p[0]),
                deg(p[1]),
                deg(p[2])
            ),
            JointKind::Hinge => format!("angle {}°", deg(p[0])),
        }
    };
    // One certification PER pending piece (its own reach is its Lipschitz constant, its
    // own boxes are refined only where IT needs them), searched best-first so a real
    // collision is reached within the budget instead of after certifying everything
    // before it. Any confirmed overlap is a FAIL; else any undecided piece is
    // INDETERMINATE; else PASS.
    //
    // B17 — two sound refinements of the Lipschitz bound. (1) A ball pose is
    // `swing(φ, ψ) · Rz(τ)`: over a pose box a point moves at most `|p| · swing angle +
    // ρ_z · |Δτ|`, `ρ_z` its distance from the mover's own axis (the twist turns it about
    // that axis only) — a body near the neck (a neck fillet) is bounded by its small `ρ_z`,
    // not its full reach. (2) Against a fixed part that is the receiver feature's
    // AXISYMMETRIC hull `H` (+ the part's rest), `dist(swing(φ, ψ) Rz(τ) P, H) =
    // dist(swing(φ, 0) Rz(τ − ψ) P, H)`: two angles, `φ` and `τ' = τ − ψ` over the whole
    // turn, certified first; clear of `H` and of the rest is clear of the part.
    let mark = backend.arena_mark();
    let mut error: Option<String> = None;
    let mut worst_pass = f64::INFINITY;
    let mut undecided: Option<(f64, usize, &Pending)> = None;
    let mut touch: Option<([f64; 3], f64)> = None;
    let is_ball = matches!(spec.range, JointRange::Ball { .. });
    let hull_set = match (feature_hull, is_ball) {
        (Some(h), true) => Some((h, s_rest)),
        _ => None,
    };
    for pd in &pending {
        // ρ_z: the piece's distance from the mover's axis (the joint `Z` at the neutral pose).
        let rho_z = if is_ball {
            axis_distance(backend, pd.moving, w)
                .unwrap_or(pd.reach)
                .min(pd.reach)
        } else {
            pd.reach
        };
        let reach = pd.reach;
        let mut collision: Option<([f64; 3], f64)> = None;
        let mut certify = |fixed: crate::geom::Handle,
                           lo: [f64; 3],
                           hi: [f64; 3],
                           two: bool,
                           collision: &mut Option<([f64; 3], f64)>,
                           error: &mut Option<String>|
         -> Certified {
            certify_min_focused(
                lo,
                hi,
                KERNEL_CONTACT_MM,
                |_, bound, v| v - bound,
                |h, c| {
                    if two {
                        reach * h[0] + rho_z * h[1]
                    } else if is_ball {
                        let phi_max = c[0] + h[0];
                        reach * (h[0] + phi_max * h[1]) + rho_z * h[2]
                    } else {
                        reach * radius(h, c)
                    }
                },
                |p| {
                    let r = if two {
                        ball_pose(p[0], 0.0, p[1])
                    } else {
                        pose_of(p)
                    };
                    let v = (|| -> Result<f64, String> {
                        let posed =
                            turn_in_joint(backend, pd.moving, w, &r).map_err(|e| e.to_string())?;
                        let d = backend
                            .separation(posed, fixed)
                            .map_err(|e| e.to_string())?;
                        if d < KERNEL_CONTACT_MM {
                            let v = backend
                                .common_volume(posed, fixed)
                                .map_err(|e| e.to_string())?;
                            if v > crate::insertion::MOTION_CLEARANCE_ALLOWANCE {
                                collision.get_or_insert((*p, v));
                            }
                        }
                        Ok(d)
                    })();
                    let _ = backend.arena_truncate(mark);
                    match v {
                        Ok(d) => d,
                        Err(e) => {
                            error.get_or_insert(e);
                            f64::NAN
                        }
                    }
                },
                KERNEL_FREE_BUDGET,
            )
        };
        // The hull first (the designed mating pair, two angles); a miss there falls back
        // to the whole part over all three — never a weaker verdict.
        let via_hull = match (hull_set, pd.fixed == s_h) {
            (Some((hull, rest)), true) => {
                let (tilt_hi, _) = match spec.range {
                    JointRange::Ball { tilt, twist } => (tilt, twist),
                    JointRange::Hinge { .. } => (0.0, 0.0),
                };
                let mut ghost = None;
                let mut herr = None;
                let c_hull = certify(
                    hull,
                    [0.0, 0.0, 0.0],
                    [tilt_hi, std::f64::consts::TAU, 0.0],
                    true,
                    &mut ghost,
                    &mut herr,
                );
                match (c_hull, herr) {
                    (Certified::Pass { worst: wh, .. }, None) => match rest {
                        None => Some(Certified::Pass {
                            lower_bound: wh,
                            worst: wh,
                            at: [0.0; 3],
                        }),
                        Some(rest) => {
                            let c_rest = certify(rest, lo, hi, false, &mut collision, &mut error);
                            match c_rest {
                                Certified::Pass { worst: wr, .. } => Some(Certified::Pass {
                                    lower_bound: wh.min(wr),
                                    worst: wh.min(wr),
                                    at: [0.0; 3],
                                }),
                                other => Some(other),
                            }
                        }
                    },
                    _ => None,
                }
            }
            _ => None,
        };
        let cert = match via_hull {
            Some(c @ Certified::Pass { .. }) => c,
            Some(c @ Certified::Fail { .. }) if collision.is_some() => c,
            _ => certify(pd.fixed, lo, hi, false, &mut collision, &mut error),
        };
        match cert {
            Certified::Pass { worst, .. } => worst_pass = worst_pass.min(worst),
            Certified::Fail { at, value } => match collision {
                Some((p, v)) => {
                    return ProofLine::fail(
                        "E0734",
                        Some(-v),
                        format!(
                            "NOT FREE: at {} {} collides with the other part ({}mm³ overlap) \
                             inside the operating range ({})",
                            words(&p),
                            pd.what,
                            num(v),
                            spec.range.describe()
                        ),
                        "give the parts more room around the joint (move the bodies away from \
                         the joint centre) or reduce the operating range"
                            .to_string(),
                    );
                }
                None => {
                    touch.get_or_insert((at, value));
                }
            },
            Certified::Indeterminate { worst, evaluated } => {
                if undecided.is_none_or(|u| worst < u.0) {
                    undecided = Some((worst, evaluated, pd));
                }
            }
        }
    }
    if let Some(e) = error {
        return unmeasured(e);
    }
    if let Some((at, value)) = touch {
        return ProofLine::indeterminate(
            format!(
                "a body touches the other part at {} ({}mm apart) — contact is not a proven \
                 clearance",
                words(&at),
                num(value)
            ),
            "leave a clearance around the joint".to_string(),
        );
    }
    if let Some((worst, evaluated, pd)) = undecided {
        return ProofLine::indeterminate(
            format!(
                "the free motion of {} ({}–{}mm from the joint centre) could not be certified \
                 within {evaluated} poses (closest approach {}mm)",
                pd.what,
                num(pd.r_lo),
                num(pd.reach),
                num(worst)
            ),
            "leave more clearance around the joint or narrow the operating range".to_string(),
        );
    }
    ProofLine::pass(
        Some(worst_pass),
        format!(
            "the parts' bodies keep a clearance over the whole operating set ({}; closest \
             sampled {}mm; certified by kernel distances)",
            spec.range.describe(),
            num(worst_pass)
        ),
    )
}

/// B17: the largest distance of `h`'s material from the joint `Z` axis of `w` (the mover's
/// own axis at the neutral pose), from its exact box in the joint frame — an upper bound
/// (`None` on a kernel failure).
fn axis_distance(
    backend: &mut impl crate::geom::GeometryBackend,
    h: crate::geom::Handle,
    w: &Transform,
) -> Option<f64> {
    let local = apply_transform(backend, h, &w.inverse()).ok()?;
    let b = tight_box(backend, local)?;
    let x = b.min[0].abs().max(b.max[0].abs());
    let y = b.min[1].abs().max(b.max[1].abs());
    Some(x.hypot(y))
}

/// B17: a lock collar's sound AXISYMMETRIC hull in the world — its tube (bore to outer
/// radius, bottom to top, LOCKED; the pockets only remove material), a hair larger.
fn collar_hull(
    backend: &mut impl crate::geom::GeometryBackend,
    ld: &crate::joint_lock::LockDims,
    w: &Transform,
) -> Option<crate::geom::Handle> {
    let e = 0.01;
    let z0 = ld.z_collar_bottom - e;
    let z1 = ld.z_collar[2] + e;
    let outer = backend.cylinder(2.0 * (ld.r_outer + e), z1 - z0).ok()?;
    let inner = backend
        .cylinder(2.0 * (ld.r_bore - e).max(1e-3), z1 - z0 + 2.0)
        .ok()?;
    let inner = backend.translate(inner, 0.0, 0.0, -1.0).ok()?;
    let tube = backend.cut(outer, inner).ok()?;
    let tube = backend.translate(tube, 0.0, 0.0, z0).ok()?;
    apply_transform(backend, tube, w).ok()
}

/// A moving piece the swept envelopes could not clear, for the certified sampling.
struct Pending {
    moving: crate::geom::Handle,
    fixed: crate::geom::Handle,
    /// The piece's reach from the joint centre (its Lipschitz constant, mm / rad).
    reach: f64,
    /// The inner radius its material is known to lie beyond (for the message).
    r_lo: f64,
    what: &'static str,
}

impl Pending {
    fn piece(piece: Piece, fixed: crate::geom::Handle, what: &'static str) -> Pending {
        Pending {
            moving: piece.h,
            fixed,
            reach: piece.r_hi,
            r_lo: piece.r_lo,
            what,
        }
    }
}

/// The RECEIVER feature's clear height (joint frame, mm): no point of the mover lying at
/// `z ≥` it at the neutral pose meets the receiver feature at ANY pose of the operating
/// set. The receiver feature (the builder's, intact) lies in the hull `r ≤
/// receiver_width / 2, −receiver_bottom ≤ z ≤ lip_top` (ball: a cylinder about `Z`;
/// hinge: a box in the `YZ` section). A mover point `p` posed by `R` satisfies `(R p)·n =
/// p_z` with `n = R e_z`, so it is clear when `p_z` exceeds the hull's support
/// `max_q q·n` over every `n` the set reaches: a ball's `n` lies within the tilt `σ` of
/// `Z` (`max_{θ ≤ σ} lip_top cos θ + R sin θ`, closed form — the twist keeps `n`); a
/// hinge's `n = Rx(α) Z` over `[lo, hi]` (sampled every `range / 2048` with the support's
/// Lipschitz slack, so the maximum is an upper bound). The builder places the mover's
/// attachment plane `j.mover_top` exactly `2 × running_clearance` above it for a ball.
pub fn receiver_clear_height(spec: &JointSpec) -> f64 {
    let dm = &spec.dims;
    if let (Some(ts), JointRange::Ball { tilt, .. }) = (spec.tongue(), spec.range) {
        // A tongue's seat lies wholly at `Z ≤ 0` (above the mounting face): its mounting
        // corners, turned by the play.
        let r = ts.dims.half_x.hypot(ts.dims.half_y);
        return r * tilt.sin();
    }
    let r = dm.receiver_width / 2.0;
    // W5c: a locked socket's collar (as wide as its flange) tops the hooks.
    let top = spec
        .lock()
        .map_or(dm.lip_top, |l| dm.lip_top.max(l.dims.z_collar[2]));
    match spec.range {
        JointRange::Ball { tilt, .. } => {
            let th = tilt.min(r.atan2(top));
            top * th.cos() + r * th.sin()
        }
        JointRange::Hinge { lo, hi } => {
            let support = |a: f64| -> f64 {
                let (s, c) = a.sin_cos();
                let z = if c >= 0.0 {
                    dm.lip_top * c
                } else {
                    -dm.receiver_bottom * c
                };
                r * s.abs() + z
            };
            let n = 2048usize;
            let step = (hi - lo) / n as f64;
            let lip = r.hypot(dm.lip_top.max(dm.receiver_bottom));
            (0..=n)
                .map(|k| support(lo + step * k as f64))
                .fold(f64::NEG_INFINITY, f64::max)
                + lip * step.abs() / 2.0
        }
    }
}

/// The joint `z` the mover's body is split at: the receiver feature's clear height plus the
/// contact allowance.
fn clear_plane(spec: &JointSpec) -> Option<f64> {
    let h0 = receiver_clear_height(spec) + 2.0 * KERNEL_CONTACT_MM;
    h0.is_finite().then_some(h0)
}

/// Split the mover's rest `body` at the receiver feature's clear height ([`clear_plane`]) into
/// what lies below and above — each `None` when it holds no material (measured) or is not
/// `wanted`. `None` on any kernel failure (the caller keeps the whole body).
fn split_at_height(
    backend: &mut impl crate::geom::GeometryBackend,
    spec: &JointSpec,
    w: &Transform,
    body: crate::geom::Handle,
    wanted: [bool; 2],
) -> Option<[Option<crate::geom::Handle>; 2]> {
    let h0 = clear_plane(spec)?;
    let bb = backend.measure_bbox(body).ok()?;
    let big = reach_from(w.trans, &bb) + h0.abs() + 1.0;
    let half = backend.box3(2.0 * big, 2.0 * big, big).ok()?;
    let half = backend.translate(half, -big, -big, h0).ok()?;
    let half = apply_transform(backend, half, w).ok()?;
    let v = backend.volume(body).ok()?;
    let c = backend.common_volume(body, half).ok()?;
    let above = if wanted[1] && c > 1e-9 {
        Some(backend.intersect(body, half).ok()?)
    } else {
        None
    };
    let below = if wanted[0] && v - c > 1e-9 {
        Some(backend.cut(body, half).ok()?)
    } else {
        None
    };
    Some([below, above])
}

/// [`certify_min`] searched BEST-FIRST (branch and bound): the box with the smallest sound
/// lower bound is refined next (ties in creation order — deterministic), so a
/// counterexample anywhere in the set is reached within the budget instead of after
/// everything the depth-first order visits before it. The verdict semantics are identical: a box
/// is accepted only when its sound lower bound clears the threshold, a sample below it is
/// a counterexample, the budget is a box count. (For a PASS the set of evaluated boxes is
/// the same as the depth-first search's; only FAIL / INDETERMINATE can arrive sooner.)
pub fn certify_min_focused(
    lo: [f64; 3],
    hi: [f64; 3],
    threshold: f64,
    mut lower: impl FnMut(&[f64; 3], f64, f64) -> f64,
    radius: impl Fn(&[f64; 3], &[f64; 3]) -> f64,
    mut f: impl FnMut(&[f64; 3]) -> f64,
    budget: usize,
) -> Certified {
    #[derive(PartialEq)]
    struct Key(f64, usize);
    impl Eq for Key {}
    impl PartialOrd for Key {
        fn partial_cmp(&self, o: &Self) -> Option<std::cmp::Ordering> {
            Some(self.cmp(o))
        }
    }
    impl Ord for Key {
        // A max-heap: the SMALLEST priority (then the earliest box) is the greatest.
        fn cmp(&self, o: &Self) -> std::cmp::Ordering {
            o.0.total_cmp(&self.0).then(o.1.cmp(&self.1))
        }
    }
    // The boxes by creation index; the heap orders their keys (unique indices).
    let mut boxes: Vec<([f64; 3], [f64; 3])> = vec![(lo, hi)];
    let mut heap: std::collections::BinaryHeap<Key> = std::collections::BinaryHeap::new();
    heap.push(Key(f64::NEG_INFINITY, 0));
    let mut evaluated = 0usize;
    let mut proven = f64::INFINITY;
    let threshold_lo = threshold - 1e-9 * threshold.abs().max(1.0);
    let mut worst = f64::INFINITY;
    let mut worst_at = lo;
    while let Some(Key(_, i)) = heap.pop() {
        let Some(&(a, b)) = boxes.get(i) else {
            return Certified::Indeterminate { worst, evaluated };
        };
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
        if v < threshold_lo {
            return Certified::Fail { value: v, at: c };
        }
        let rho = radius(&h, &c);
        let bound = lower(&c, rho, v);
        if bound >= threshold_lo {
            proven = proven.min(bound);
            continue;
        }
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
            return Certified::Indeterminate { worst, evaluated };
        }
        let mut b1 = b;
        b1[best] = c[best];
        let mut a2 = a;
        a2[best] = c[best];
        // Branch and bound: the children inherit this box's sound lower bound (theirs is
        // no smaller); the least-certain box is refined first.
        boxes.push((a, b1));
        heap.push(Key(bound, boxes.len() - 1));
        boxes.push((a2, b));
        heap.push(Key(bound, boxes.len() - 1));
    }
    Certified::Pass {
        lower_bound: if proven.is_finite() { proven } else { worst },
        worst,
        at: worst_at,
    }
}

// ---------------------------------------------------------------------------
// The per-joint report (what `datum assembly` prints and the pre-write gate enforces)
// ---------------------------------------------------------------------------

/// One joint's full verdict: the analytic proofs and the kernel proofs.
#[derive(Clone, Debug)]
pub struct JointRow {
    /// The site (parts, names, manufacturing).
    pub site: JointSite,
    /// A short label (`ball snap Ø10mm`).
    pub label: String,
    /// The operating range in words.
    pub range: String,
    /// The required hold (N) and whether it was given (vs the default).
    pub hold: (f64, bool),
    /// The analytic proofs.
    pub analytic: AnalyticProof,
    /// The kernel proofs.
    pub kernel: KernelProof,
    /// The jointed assembly's insertion verdict for this joint's parts (the assembly
    /// motion its `assembleable` proof assumes: a snap push, a keyed turn and push) —
    /// `None` until [`JointReport::apply_insertion`] folds it in. `E0737` when one of
    /// the joint's parts cannot be put in place.
    pub assembly: Option<ProofLine>,
    /// W5c: a locked joint joined WITHOUT its collar (UNLOCKED: elastic hold only).
    pub locked_unjoined: bool,
}

impl JointRow {
    /// The joined status of every proof of the joint (the insertion verdict included,
    /// once applied).
    pub fn status(&self) -> Status {
        let s = worst(
            worst(
                worst(self.analytic.status(), self.kernel.intact.status),
                self.kernel.attached.status,
            ),
            worst(
                self.kernel.cross_check.status,
                self.kernel.free_bodies.status,
            ),
        );
        match &self.assembly {
            Some(l) => worst(s, l.status),
            None => s,
        }
    }

    /// Whether a joint feature is NOT ATTACHED to its part (`E0740` / `E0741`): the
    /// feature pair may be retained, but the part does not hold its feature.
    pub fn detached(&self) -> bool {
        self.kernel.attached.status == Status::Fail
    }

    /// Whether the joint's features are NOT the builder's in their parts (feature
    /// integrity FAIL, `E0736` / `E0739`): no beam-model verdict and no certified
    /// insertion interference may stand on such geometry.
    pub fn altered(&self) -> bool {
        self.kernel.intact.status == Status::Fail
    }
}

/// Every joint's verdict (D13: run before any file is written).
#[derive(Clone, Debug, Default)]
pub struct JointReport {
    /// One row per `joint(...)`, in connector order.
    pub rows: Vec<JointRow>,
    /// Builder features built into a part but never joined (`W0723`): nothing about
    /// them is proven, so each counts as INDETERMINATE for the exit code and the
    /// pre-write gate (decision: exit 3, nothing written unless `--allow-indeterminate`).
    pub unjoined: Vec<UnjoinedFeature>,
    /// The deliverables the rows were proven in ([`deliverable_graphs`]; a row's
    /// [`JointSite::scope`] indexes it, and its `receiver` / `mover` are that graph's
    /// members). A jointed deliverable's insertion order is solved over its graph, on
    /// the design scoped to it ([`scoped_design`], [`JointReport::apply_insertion_in`]).
    pub scopes: Vec<JointScope>,
}

/// A builder feature fused (or cut) into a part but never passed to `joint(...)`.
#[derive(Clone, Debug, PartialEq)]
pub struct UnjoinedFeature {
    /// `ball` / `socket` / `pin` / `barrel`.
    pub feature: &'static str,
    /// The builder's label (`ball snap Ø10mm`).
    pub label: String,
    /// Its `W0723` warning (reported by `check`; the gate does not repeat it).
    pub diagnostic: Diagnostic,
}

impl JointReport {
    /// Whether the design has nothing to prove: no joint and no unjoined builder feature.
    pub fn is_empty(&self) -> bool {
        self.rows.is_empty() && self.unjoined.is_empty()
    }

    /// The joined status (`Pass` for no joints): an unjoined builder feature is
    /// INDETERMINATE — its joint is not proven in this design.
    pub fn status(&self) -> Status {
        let s = self
            .rows
            .iter()
            .fold(Status::Pass, |s, r| worst(s, r.status()));
        if self.unjoined.is_empty() {
            s
        } else {
            worst(s, Status::Indeterminate)
        }
    }

    /// One verdict line per unjoined builder feature (the gate's and the table's).
    pub fn unjoined_lines(&self) -> Vec<String> {
        self.unjoined
            .iter()
            .map(|u| {
                format!(
                    "unjoined `{}` of a {}: INDETERMINATE — built into a part but never joined \
                     with `joint(...)`: the joint is not proven in this design [W0723]",
                    u.feature, u.label
                )
            })
            .collect()
    }

    /// `(passed, failed, indeterminate)` joint counts.
    pub fn counts(&self) -> (usize, usize, usize) {
        let mut c = (0, 0, 0);
        for r in &self.rows {
            match r.status() {
                Status::Pass => c.0 += 1,
                Status::Fail => c.1 += 1,
                Status::Indeterminate => c.2 += 1,
            }
        }
        c
    }

    /// Fold the jointed assembly's INSERTION verdict (the collision-free order the
    /// joints' `assembleable` proofs assume) into every row: a joint one of whose parts
    /// could not be put in place (blocked: `E0737`; unmeasured: INDETERMINATE) — or
    /// every joint, when the order names no part — is no longer a PASS, so its line in
    /// the gate and the table never reads PASS while the write is refused.
    pub fn apply_insertion(&mut self, order: &crate::insertion::InsertionOrder) {
        self.apply(order, None);
    }

    /// [`Self::apply_insertion`] for ONE deliverable: `order` was solved over
    /// `self.scopes[scope]`, so it applies to that deliverable's rows only.
    pub fn apply_insertion_in(&mut self, order: &crate::insertion::InsertionOrder, scope: usize) {
        self.apply(order, Some(scope));
    }

    /// The part of this report about ONE deliverable (`datum assembly` per emitted
    /// assembly): the rows proven in the deliverable `root` (`None`: every row), and —
    /// when `with_unjoined` — the unjoined builder features (design-wide; shown once).
    /// [`Self::scopes`] is kept whole, so the rows' scope indices stay valid.
    pub fn for_deliverable(&self, root: Option<ShapeId>, with_unjoined: bool) -> JointReport {
        let rows = self
            .rows
            .iter()
            .filter(|r| {
                root.is_none() || self.scopes.get(r.site.scope).map(|s| s.root) == Some(root)
            })
            .cloned()
            .collect();
        JointReport {
            rows,
            unjoined: if with_unjoined {
                self.unjoined.clone()
            } else {
                Vec::new()
            },
            scopes: self.scopes.clone(),
        }
    }

    /// The kernel proofs of every row, in row order — what [`report_for_with`] takes back
    /// as precomputed (the gate-verdict cache).
    pub fn kernel_proofs(&self) -> Vec<KernelProof> {
        self.rows.iter().map(|r| r.kernel.clone()).collect()
    }

    /// The deliverables (indices into [`Self::scopes`]) that hold at least one joint
    /// whose two parts are members — the ones an insertion order is solved for.
    pub fn jointed_scopes(&self) -> Vec<usize> {
        let mut out: Vec<usize> = self
            .rows
            .iter()
            .filter(|r| r.site.receiver.is_some() && r.site.mover.is_some())
            .map(|r| r.site.scope)
            .collect();
        out.sort_unstable();
        out.dedup();
        out
    }

    fn apply(&mut self, order: &crate::insertion::InsertionOrder, scope: Option<usize>) {
        let verdict = if order.has_no_order() {
            Status::Fail
        } else if order.is_indeterminate() {
            Status::Indeterminate
        } else {
            Status::Pass
        };
        for r in &mut self.rows {
            if scope.is_some_and(|g| g != r.site.scope) {
                continue;
            }
            let involved = order.blocked.is_empty()
                || [
                    r.site.receiver,
                    r.site.mover,
                    r.site.lock.as_ref().and_then(|l| l.member),
                ]
                .iter()
                .flatten()
                .any(|m| order.blocked.contains(m));
            // A ride's chain that cannot be put together is reported by its own code
            // (E0763–E0767), not as a blocked joint motion.
            let chain_code: Option<&'static str> = order
                .chain_diagnostics
                .iter()
                .find(|d| d.severity == crate::Severity::Error)
                .and_then(|d| d.code.as_deref())
                .and_then(|c| {
                    ["E0763", "E0764", "E0765", "E0766", "E0767"]
                        .into_iter()
                        .find(|x| *x == c)
                });
            r.assembly = Some(match verdict {
                Status::Fail if involved && chain_code.is_some() => ProofLine::fail(
                    chain_code.unwrap_or("E0737"),
                    None,
                    format!("the ride's chain cannot be put together: {}", order.detail),
                    "see the chain's assembly errors".to_string(),
                ),
                Status::Fail if involved => ProofLine::fail(
                    "E0737",
                    None,
                    format!(
                        "the jointed parts cannot be put together: {} — the joint's assembly \
                         motion (the snap push / the keyed turn and push) is blocked",
                        order.detail
                    ),
                    "clear the joint's assembly path, or reorder / split the parts".to_string(),
                ),
                Status::Indeterminate if involved => ProofLine::indeterminate(
                    format!("the insertion order is INDETERMINATE: {}", order.detail),
                    String::new(),
                ),
                _ => ProofLine::pass(
                    None,
                    "the joint's parts go together (a collision-free insertion order places \
                     both)"
                        .to_string(),
                ),
            });
        }
    }

    /// The diagnostics of the KERNEL proofs (the analytic ones are reported by
    /// `check`): an error per FAIL, a `W0721` warning per INDETERMINATE. (The insertion
    /// verdict's `E0737` is reported once by the caller that computed the order.)
    pub fn kernel_diagnostics(&self) -> Vec<Diagnostic> {
        let mut out = Vec::new();
        for r in &self.rows {
            let head = format!(
                "{} joint `{}` ⟵ `{}`",
                r.label, r.site.names.0, r.site.names.1
            );
            for l in [
                &r.kernel.intact,
                &r.kernel.attached,
                &r.kernel.cross_check,
                &r.kernel.free_bodies,
            ] {
                match l.status {
                    Status::Fail => out.push(error(
                        l.code,
                        format!("{head}: {}. Fix: {}", l.detail, l.fix),
                        r.site.span,
                    )),
                    Status::Indeterminate => out.push(
                        Diagnostic::warning(
                            format!(
                                "{head}: kernel proof INDETERMINATE — {}{}",
                                l.detail,
                                if l.fix.is_empty() {
                                    String::new()
                                } else {
                                    format!(" ({})", l.fix)
                                }
                            ),
                            r.site.span,
                        )
                        .with_code("W0721"),
                    ),
                    Status::Pass => {}
                }
            }
        }
        out
    }

    /// The per-joint proof table (deterministic text).
    pub fn render_table(&self) -> String {
        let mut t = String::new();
        if self.is_empty() {
            return t;
        }
        t.push_str("Joint proofs (worst-case tolerances):\n");
        for line in self.unjoined_lines() {
            t.push_str(&format!("  {line}\n"));
        }
        for (i, r) in self.rows.iter().enumerate() {
            t.push_str(&format!(
                "  joint #{i} {} `{}` ⟵ `{}` ({})\n",
                r.label, r.site.names.0, r.site.names.1, r.range
            ));
            let mut lines: Vec<(&str, &ProofLine)> = Vec::new();
            if let Some(s) = &r.analytic.setup {
                lines.push(("setup", s));
            }
            lines.push(("assembleable", &r.analytic.assembleable));
            lines.push(("retained", &r.analytic.retained));
            lines.push(("free", &r.analytic.free));
            if let Some(l) = &r.analytic.lock {
                lines.push(("lock", l));
            }
            lines.push(("intact", &r.kernel.intact));
            lines.push(("attached", &r.kernel.attached));
            lines.push(("cross-check", &r.kernel.cross_check));
            lines.push(("free bodies", &r.kernel.free_bodies));
            if let Some(a) = &r.assembly {
                lines.push(("assembly", a));
            }
            for (name, l) in lines {
                t.push_str(&format!(
                    "    {name:<13} {:<13} {}\n",
                    l.status.tag(),
                    l.detail
                ));
            }
            if r.altered() && r.analytic.snap.is_some() {
                t.push_str(&format!(
                    "    {:<13} NOT PROVEN — the feature was altered (see `intact`) vs {}N required\n",
                    "hold",
                    num(r.hold.0)
                ));
            } else if let Some(ln) = r.analytic.locked.filter(|_| r.analytic.lock.is_some()) {
                t.push_str(&format!(
                    "    {:<13} LOCKED pull-out ≥ {}N proven (by strength: {} first) vs {}N \
                     required{}; with the collar open (unlocked) ≥ {}N (elastic); the collar's \
                     detent holds ≥ {}N\n",
                    "hold",
                    num(ln.locked.capacity),
                    ln.locked.mode,
                    num(r.hold.0),
                    if r.hold.1 {
                        ""
                    } else {
                        " (default, not derived from loads)"
                    },
                    num(ln.elastic),
                    num(ln.detent.hold)
                ));
            } else if let Some(sn) = &r.analytic.snap {
                let spec_hold = r.hold;
                let unlocked = if r.locked_unjoined {
                    " — UNLOCKED: the collar is not joined, elastic hold only [W0724]"
                } else {
                    ""
                };
                t.push_str(&format!(
                    "    {:<13} pull-out ≥ {}N proven vs {}N required{}{unlocked}\n",
                    "hold",
                    num(sn.pullout_force),
                    num(spec_hold.0),
                    if spec_hold.1 {
                        ""
                    } else {
                        " (default, not derived from loads)"
                    }
                ));
            }
            if let Some(reach) = &r.analytic.reach {
                t.push_str(&format!(
                    "    {:<13} the neck meets the rim at {}°: {}\n",
                    "reach",
                    deg(reach.stop),
                    match &reach.escape {
                        Some(e) =>
                            format!("NOT retained everywhere it can go — comes apart when {e}"),
                        None =>
                            "retained at every reachable tilt (prying past the stop is not covered)"
                                .to_string(),
                    }
                ));
            }
            let retention = match (&r.analytic.escape, r.status()) {
                (_, Status::Fail) if r.detached() => {
                    "NOT PROVEN — a joint feature is not attached to its part (see `attached`)"
                        .to_string()
                }
                (_, Status::Fail) => "NOT PROVEN".to_string(),
                (Some(e), _) => format!(
                    "CONDITIONAL — comes apart if {} (retention lost {}, {}° past the range) [W0720]",
                    e.pose,
                    e.lost,
                    deg(e.distance.max(0.0))
                ),
                (None, Status::Indeterminate) => "NOT PROVEN (indeterminate)".to_string(),
                (None, Status::Pass) => match r.analytic.reach.as_ref().and_then(|x| x.escape.as_ref()) {
                    Some(e) => format!("CONDITIONAL — comes apart when {e} [W0720]"),
                    None if r.analytic.tongue.is_some() => {
                        "UNCONDITIONAL (tongue snap, LOCKED by its own geometry: retained by \
                         strength)"
                            .to_string()
                    }
                    None if r.analytic.lock.is_some() => {
                        "UNCONDITIONAL (snap, LOCKED by its collar: retained by the hooks' \
                         strength)"
                            .to_string()
                    }
                    None if r.locked_unjoined => {
                        "UNCONDITIONAL (snap) — but UNLOCKED: elastic hold only [W0724]".to_string()
                    }
                    None => "UNCONDITIONAL (snap)".to_string(),
                },
            };
            t.push_str(&format!("    {:<13} {retention}\n", "retention"));
        }
        let (p, f, i) = self.counts();
        t.push_str(&format!(
            "joint proofs: {} joint(s) — {p} passed, {f} failed, {i} indeterminate\n",
            self.rows.len()
        ));
        t
    }
}

/// RUN every proof of every joint of `design` (analytic + kernel) — the D13 gate's
/// work. Kernel-free designs (no `joint(...)`) return an empty report at once.
pub fn report(design: &Design, backend: &mut impl crate::geom::GeometryBackend) -> JointReport {
    report_with(design, backend, KernelOptions::default())
}

/// [`report`] with explicit [`KernelOptions`] (the memo switch).
pub fn report_with(
    design: &Design,
    backend: &mut impl crate::geom::GeometryBackend,
    options: KernelOptions,
) -> JointReport {
    report_for(design, &[], backend, options)
}

/// [`report_with`] over the EMITTED deliverables `roots` (the `emit`s' shapes, in emit
/// order — see [`deliverable_graphs`]): every joint is proven inside the deliverable that
/// holds it, against that deliverable's own lowering and connector solve. No roots is the
/// design's inferred root ([`report_with`]).
pub fn report_for(
    design: &Design,
    roots: &[ShapeId],
    backend: &mut impl crate::geom::GeometryBackend,
    options: KernelOptions,
) -> JointReport {
    report_for_with(design, roots, backend, options, None)
}

/// [`report_for`] with the KERNEL proofs optionally PRECOMPUTED (the CLI's gate-verdict
/// cache: the kernel proofs of this very design, in joint-row order, as a previous run
/// produced them — [`JointReport::kernel_proofs`]). The analytic proofs always run (they
/// are cheap); precomputed kernel proofs are used only when they are one per joint, for
/// the same connectors in the same order — anything else proves the kernel half afresh.
pub fn report_for_with(
    design: &Design,
    roots: &[ShapeId],
    backend: &mut impl crate::geom::GeometryBackend,
    options: KernelOptions,
    precomputed: Option<Vec<KernelProof>>,
) -> JointReport {
    if design.joints.is_empty() {
        return JointReport::default();
    }
    let scopes = deliverables(design, roots);
    let graphs: Vec<crate::assembly::AssemblyGraph> =
        scopes.iter().map(|(_, g)| g.clone()).collect();
    let unjoined = unjoined_report(design, &graphs);
    let report_scopes: Vec<JointScope> = scopes
        .iter()
        .map(|(root, graph)| JointScope {
            root: *root,
            graph: graph.clone(),
        })
        .collect();
    if !design.connectors.iter().any(|c| c.kind.joint().is_some()) {
        return JointReport {
            rows: Vec::new(),
            unjoined,
            scopes: report_scopes,
        };
    }
    let t_all = Stamp::now();
    let analytic: Vec<(JointSite, AnalyticProof)> = joint_sites_over(design, &graphs)
        .into_iter()
        .filter_map(|site| {
            let spec = design.joints.get(site.joint)?;
            let p = prove_analytic(spec, &site);
            Some((site, p))
        })
        .collect();
    // The kernel proofs, deliverable by deliverable (each lowered and solved once); an
    // unjoined joint (no members) is proven in scope 0, where it reads INDETERMINATE.
    let mut kernel: Vec<Option<KernelProof>> = vec![None; analytic.len()];
    let reuse = precomputed.filter(|ks| {
        ks.len() == analytic.len()
            && ks
                .iter()
                .zip(&analytic)
                .all(|(k, (site, _))| k.connector == site.connector)
    });
    if let Some(ks) = reuse {
        kernel = ks.into_iter().map(Some).collect();
    }
    for (gi, (root, graph)) in scopes.iter().enumerate() {
        let idx: Vec<usize> = (0..analytic.len())
            .filter(|&i| analytic[i].0.scope == gi && kernel[i].is_none())
            .collect();
        if idx.is_empty() {
            continue;
        }
        let part: Vec<(JointSite, AnalyticProof)> =
            idx.iter().map(|&i| analytic[i].clone()).collect();
        // The deliverable's own lowering and solve: a design scoped to it.
        let scoped = scoped_design(design, *root);
        let solved = crate::assembly::solve(&scoped, graph);
        let proofs = prove_kernel(&scoped, graph, &solved, &part, backend, options);
        for (i, k) in idx.into_iter().zip(proofs) {
            kernel[i] = Some(k);
        }
    }
    profile("joint report (analytic + kernel, all joints)", t_all);
    let mut rows = Vec::new();
    for ((site, a), k) in analytic.into_iter().zip(kernel) {
        let Some(k) = k else {
            continue;
        };
        let Some(spec) = design.joints.get(site.joint) else {
            continue;
        };
        // REVIEW 9: an altered feature (intact FAIL) voids every analytic verdict — the
        // beam model, the retention and free-motion proofs describe the BUILDER's
        // features, not these parts.
        let a = if k.intact.status == Status::Fail {
            a.voided(&k.intact)
        } else {
            a
        };
        let locked_unjoined = spec.lock().is_some() && site.lock.is_none();
        rows.push(JointRow {
            label: spec.label(),
            range: spec.range.describe(),
            hold: (spec.hold, spec.hold_set),
            site,
            analytic: a,
            kernel: k,
            assembly: None,
            locked_unjoined,
        });
    }
    JointReport {
        rows,
        unjoined,
        scopes: report_scopes,
    }
}

/// `design` scoped to the deliverable `root` ([`Design::scoped_to`]); `None` is the
/// design itself (its inferred root).
pub fn scoped_design(design: &Design, root: Option<ShapeId>) -> std::borrow::Cow<'_, Design> {
    match root {
        Some(r) if crate::history::assembly_root(design) != Some(r) => {
            std::borrow::Cow::Owned(design.scoped_to(r))
        }
        _ => std::borrow::Cow::Borrowed(design),
    }
}

/// One deliverable the joint proofs ran in ([`JointReport::scopes`]).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct JointScope {
    /// The deliverable's shape (an `emit`'s); `None` for the design's inferred root.
    pub root: Option<ShapeId>,
    /// Its connector graph (the members the scope's rows index).
    pub graph: crate::assembly::AssemblyGraph,
}

/// The CERTIFIED INTERFERENCE region of a snap joint (OV3), in WORLD coordinates for
/// the joint frame `w`: the inner rim of the receiver's hooks, `deflection` deep (the
/// proven worst-case finger deflection), over the hooks' height. Inserting the feature
/// may pass through receiver material ONLY inside it, only along the joint axis; the
/// insertion solver carves exactly this region out of the receiver for the joint pair,
/// so every other overlap (deeper, elsewhere, another part) is still a collision.
/// `None` for a keyed joint.
pub fn certified_region(
    spec: &JointSpec,
    deflection: f64,
    w: &Transform,
    backend: &mut impl crate::geom::GeometryBackend,
) -> Option<crate::geom::Handle> {
    if !(spec.style.is_snap() && deflection.is_finite() && deflection > 0.0) {
        return None;
    }
    if let Some(ts) = spec.tongue() {
        let tol = size_tolerance(&spec.sizing);
        let local = crate::joint_tongue::certified_region(backend, &ts.dims, tol)?;
        return apply_transform(backend, local, w).ok();
    }
    let dm = &spec.dims;
    let ro = dm.opening / 2.0;
    let eps = 0.05;
    let z0 = dm.hook_z - deflection - eps;
    let h = dm.lip_top + eps - z0;
    let local = match spec.kind {
        JointKind::Ball => {
            let outer = backend.cylinder(2.0 * (ro + deflection), h).ok()?;
            let inner = backend.cylinder(2.0 * (ro - eps), h + 2.0).ok()?;
            let inner = backend.translate(inner, 0.0, 0.0, -1.0).ok()?;
            let ring = backend.cut(outer, inner).ok()?;
            backend.translate(ring, 0.0, 0.0, z0).ok()?
        }
        JointKind::Hinge | JointKind::Tongue => {
            let len = dm.length + 2.0;
            let thick = deflection + eps;
            let a = backend.box3(len, thick, h).ok()?;
            let a = backend.translate(a, -len / 2.0, ro - eps, z0).ok()?;
            let b = backend.box3(len, thick, h).ok()?;
            let b = backend
                .translate(b, -len / 2.0, -ro - deflection, z0)
                .ok()?;
            backend.fuse(a, b).ok()?
        }
    };
    apply_transform(backend, local, w).ok()
}

/// The worst-case finger deflection of a snap joint for size tolerances `tm` / `tr`.
pub fn snap_deflection(spec: &JointSpec, tm: f64, tr: f64) -> f64 {
    if let Some(ts) = spec.tongue() {
        // The arms' outward flex while the tongue passes.
        let td = &ts.dims;
        return (td.hook + tr / 2.0) - (td.arm_gap - (tr + tm) / 2.0).max(0.0);
    }
    ((spec.dims.d + tm) - (spec.dims.opening - tr)) / 2.0
}

/// The worst-case snap finger numbers of `spec` ([`snap_numbers_with`]) with the forces
/// of the fingers that actually bear: a locked socket's hook fingers only (its pawls never
/// touch the ball; a peg's key slots hold nothing) — what an insertion press adds up.
pub fn snap_force_numbers(spec: &JointSpec, tm: f64, tr: f64, e: f64) -> FingerNumbers {
    if let Some(ts) = spec.tongue() {
        let n = crate::joint_tongue::tongue_numbers(
            &ts.dims,
            crate::joint_tongue::TongueTol { tm, tr },
            e,
            &crate::joint_tongue::TongueMats {
                recv: crate::joint_lock::StrengthProps::weakest_filament(),
                mover: crate::joint_lock::StrengthProps::weakest_filament(),
                recv_across: true,
                mover_across: false,
            },
        );
        return FingerNumbers {
            deflection: n.deflection,
            strain: n.strain,
            insertion: n.insertion,
            pullout: n.capacity,
        };
    }
    match spec.lock() {
        Some(l) => crate::joint_lock::hook_snap_numbers(&spec.dims, &l.dims, tm, tr, e),
        None => snap_numbers_with(&spec.dims, spec.kind, tm, tr, e),
    }
}

/// W5c — the LOCK SLIDE of a locked joint's collar, for the insertion-order search: the
/// collar member, its withdrawal (DOWN the joint axis to its parked position — it is
/// captive, so it never leaves the socket), the travel, the receiver member, and the two
/// members whose snap the LOCKED collar blocks (the joint's receiver and mover: the
/// fingers cannot spread while it is locked, so it must be slid down — "removed" — before
/// either is withdrawn; reversed: ball first, then lock).
#[derive(Clone, Debug, PartialEq)]
pub struct LockSlide {
    /// The collar's member.
    pub lock: usize,
    /// Its withdrawal direction (world): `−Z` of the joint frame.
    pub axis: [f64; 3],
    /// The slide length to the parked position (mm).
    pub travel: f64,
    /// The receiver member (its detent region is carved for the slide).
    pub receiver: usize,
    /// The members whose withdrawal the locked collar blocks.
    pub blocks: [usize; 2],
    /// The joint's world frame (for the certified detent region).
    pub frame: Transform,
    /// Index into [`Design::joints`].
    pub joint: usize,
}

/// Every joined lock collar's slide (see [`LockSlide`]), in connector order.
pub fn lock_slides(
    design: &Design,
    graph: &crate::assembly::AssemblyGraph,
    solved: &crate::assembly::SolveResult,
) -> Vec<LockSlide> {
    let mut out = Vec::new();
    for site in joint_sites(design, graph) {
        let (Some(ls), Some(rm), Some(mm)) = (&site.lock, site.receiver, site.mover) else {
            continue;
        };
        let Some(lm) = ls.member else { continue };
        let Some(spec) = design.joints.get(site.joint) else {
            continue;
        };
        let Some(lk) = spec.lock() else { continue };
        let Some(conn) = design.connectors.get(site.connector) else {
            continue;
        };
        let Some(w) = crate::assembly::world_interface_frame(design, graph, solved, conn.a, rm)
        else {
            continue;
        };
        let z = w.z_axis();
        out.push(LockSlide {
            lock: lm,
            axis: [-z[0], -z[1], -z[2]],
            travel: lk.dims.travel,
            receiver: rm,
            blocks: [rm, mm],
            frame: w,
            joint: site.joint,
        });
    }
    out
}

/// The receiver `recv` (world handle) with a locked joint's CERTIFIED DETENT region
/// carved out: the collar's slide may pass through the pawls' bumps only there.
pub fn carve_detent(
    spec: &JointSpec,
    w: &Transform,
    recv: crate::geom::Handle,
    backend: &mut impl crate::geom::GeometryBackend,
) -> Option<crate::geom::Handle> {
    let lk = spec.lock()?;
    let region = crate::joint_lock::detent_region(backend, &spec.dims, &lk.dims)?;
    let region = apply_transform(backend, region, w).ok()?;
    backend.cut(recv, region).ok()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pipeline::compile;

    fn apply(r: &[[f64; 3]; 3], p: [f64; 3]) -> [f64; 3] {
        [
            r[0][0] * p[0] + r[0][1] * p[1] + r[0][2] * p[2],
            r[1][0] * p[0] + r[1][1] * p[1] + r[1][2] * p[2],
            r[2][0] * p[0] + r[2][1] * p[1] + r[2][2] * p[2],
        ]
    }

    /// B17: the free-motion certifier's two refinements are sound. (1) Over a pose box a
    /// point moves at most `|p| · (h_φ + φ_max · h_ψ) + ρ_z · h_τ` (`ρ_z` its distance from
    /// the mover's axis); (2) `swing(φ, ψ) · Rz(τ) = Rz(ψ) · swing(φ, 0) · Rz(τ − ψ)`, so
    /// against a hull symmetric about `Z` only `φ` and `τ − ψ` matter, and over the reduced
    /// box a point moves at most `|p| · h_φ + ρ_z · h_τ'`. Checked on a deterministic grid.
    #[test]
    fn the_free_motion_bounds_by_the_axis_distance_and_the_hull_symmetry_are_sound() {
        let pts: [[f64; 3]; 5] = [
            [4.5, 0.0, 15.0],
            [8.0, 3.0, 13.5],
            [0.5, -6.0, 16.0],
            [12.0, 9.0, 14.0],
            [2.0, 2.0, -9.0],
        ];
        let mut k = 0usize;
        for &p in &pts {
            let r = (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]).sqrt();
            let rz = p[0].hypot(p[1]);
            for c in [[0.2, 1.0, 0.4], [0.05, 4.0, -1.1], [0.4, 2.5, 0.0]] {
                for h in [[0.05, 0.3, 0.2], [0.1, 1.0, 0.6], [0.02, 0.1, 1.3]] {
                    let rc = ball_pose(c[0], c[1], c[2]);
                    let qc = apply(&rc, p);
                    let phi_max = c[0] + h[0];
                    let bound3 = r * (h[0] + phi_max * h[1]) + rz * h[2];
                    let bound2 = r * h[0] + rz * h[2];
                    let rc2 = ball_pose(c[0], 0.0, c[2]);
                    let qc2 = apply(&rc2, p);
                    for s in [-1.0, -0.5, 0.0, 0.5, 1.0] {
                        for t in [-1.0, 0.0, 1.0] {
                            for u in [-1.0, -0.3, 0.3, 1.0] {
                                k += 1;
                                let x = [c[0] + s * h[0], c[1] + t * h[1], c[2] + u * h[2]];
                                let q = apply(&ball_pose(x[0], x[1], x[2]), p);
                                let d = ((q[0] - qc[0]).powi(2)
                                    + (q[1] - qc[1]).powi(2)
                                    + (q[2] - qc[2]).powi(2))
                                .sqrt();
                                assert!(d <= bound3 + 1e-9, "3D {p:?} {c:?} {h:?} {x:?}");
                                // The symmetry: the same point posed through Rz(ψ)·swing(φ,0)·Rz(τ−ψ).
                                let a = Transform::rotation(0.0, 0.0, 1.0, x[1]).expect("rot").rot;
                                let q2 = apply(&matmul(&a, &ball_pose(x[0], 0.0, x[2] - x[1])), p);
                                for i in 0..3 {
                                    assert!((q[i] - q2[i]).abs() < 1e-9, "symmetry {x:?}");
                                }
                                // The reduced (ψ = 0) box.
                                let y = [c[0] + s * h[0], 0.0, c[2] + u * h[2]];
                                let q3 = apply(&ball_pose(y[0], 0.0, y[2]), p);
                                let d2 = ((q3[0] - qc2[0]).powi(2)
                                    + (q3[1] - qc2[1]).powi(2)
                                    + (q3[2] - qc2[2]).powi(2))
                                .sqrt();
                                assert!(d2 <= bound2 + 1e-9, "2D {p:?} {c:?} {h:?} {y:?}");
                            }
                        }
                    }
                }
            }
        }
        assert!(k > 1000);
    }

    /// Numbers in `0..1`, the same in every run.
    pub(super) struct Sampler(pub(super) u64);

    impl Sampler {
        pub(super) fn unit(&mut self) -> f64 {
            self.0 = self
                .0
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1_442_695_040_888_963_407);
            (self.0 >> 11) as f64 / (1u64 << 53) as f64
        }

        pub(super) fn within(&mut self, lo: f64, hi: f64) -> f64 {
            lo + (hi - lo) * self.unit()
        }
    }

    /// What a mesh proof ([`Envelope::clear_by_mesh`]) takes from an envelope, checked against
    /// the points `swept` a piece really reaches: every one lies in the region; the distance is
    /// a lower bound (no point is said to be further from the region than from any of its
    /// points); and the region is connected — `path(q, t)` leads from `q` (`t = 0`) to the
    /// witness (`t = 1`) inside it.
    fn check_envelope(
        envelope: &impl Envelope,
        swept: &[[f64; 3]],
        path: impl Fn([f64; 3], f64) -> [f64; 3],
        sampler: &mut Sampler,
    ) {
        let apart = |p: [f64; 3], q: [f64; 3]| {
            ((p[0] - q[0]).powi(2) + (p[1] - q[1]).powi(2) + (p[2] - q[2]).powi(2)).sqrt()
        };
        let witness = envelope.witness();
        for &q in swept.iter().chain([&witness]) {
            let d = envelope.distance(q);
            assert!(d <= 1e-9, "{q:?} is {d} mm outside the region");
            assert!(apart(path(q, 0.0), q) < 1e-6, "the path starts at {q:?}");
            assert!(
                apart(path(q, 1.0), witness) < 1e-6,
                "and ends at the witness"
            );
            for k in 0..=16 {
                let at = path(q, f64::from(k) / 16.0);
                let d = envelope.distance(at);
                assert!(
                    d <= 1e-9,
                    "the path from {q:?} leaves the region at {at:?}: {d}"
                );
            }
        }
        for k in 0..60 {
            // Far away, and close to a point of the region, where the bound is tight.
            let near = swept[k % swept.len()];
            let size = if k % 2 == 0 { 60.0 } else { 3.0 };
            let p = near.map(|x| x + sampler.within(-size, size));
            let d = envelope.distance(p);
            for &q in swept.iter().chain([&witness]) {
                assert!(d <= apart(p, q) + 1e-9, "{p:?} is not {d} mm from {q:?}");
            }
        }
    }

    /// Straight in radius, elevation and azimuth to `to` = `(r, el, az)`; the azimuths counted
    /// from `start`.
    fn spherical_path(q: [f64; 3], to: [f64; 3], start: f64, t: f64) -> [f64; 3] {
        use std::f64::consts::TAU;
        let rho = q[0].hypot(q[1]);
        let mut turn = (q[1].atan2(q[0]) - start).rem_euclid(TAU);
        if turn > TAU - 1e-6 {
            turn = 0.0; // on the start edge, a rounding error before it
        }
        let from = [rho.hypot(q[2]), q[2].atan2(rho), start + turn];
        let [r, el, az]: [f64; 3] = std::array::from_fn(|k| from[k] + (to[k] - from[k]) * t);
        [
            r * el.cos() * az.cos(),
            r * el.cos() * az.sin(),
            r * el.sin(),
        ]
    }

    // Value: protects=a mesh proves a moving piece free only over what the piece really sweeps: every pose of the operating set lies in the envelope, its distance never overstates, and the region is connected (one witness decides the side); fails_when=an envelope's distance exceeds the true distance (an arc for a chord, a missing tilt or azimuth margin) or the region leaves out a pose; why_new=the envelopes' distances are new, before only their kernel solids were measured; seam=none; no_claim=the kernel solids of the envelopes
    #[test]
    fn every_envelope_holds_the_sweep_and_never_overstates_its_distance() {
        use std::f64::consts::{PI, TAU};
        let (_, ball) = proof_of(&ball_src("process fdm;", "10mm, 20deg, 30deg, keyed", ""));
        let (_, hinge) = proof_of(&hinge_src(
            "process fdm;",
            "8mm, 12mm, -30deg, 30deg, keyed",
            "",
        ));
        let range = |tilt: f64, twist: f64| JointRange::Ball { tilt, twist };
        let cases = [
            (&ball.joints[0], range(0.35, 0.5)),
            (&ball.joints[0], range(0.44, TAU)),
            (&ball.joints[0], range(0.0, 1.6)),
            (&ball.joints[0], range(0.9, 0.0)),
            (&hinge.joints[0], JointRange::Hinge { lo: -0.5, hi: 0.5 }),
            (&hinge.joints[0], JointRange::Hinge { lo: 0.2, hi: 2.9 }),
        ];
        let mut sampler = Sampler(0x5eed);
        let mut caps = 0;
        for (spec, range) in cases {
            let spec = JointSpec {
                range,
                ..spec.clone()
            };
            for _ in 0..150 {
                let centre: [f64; 3] = std::array::from_fn(|_| sampler.within(-25.0, 25.0));
                let half: [f64; 3] = std::array::from_fn(|_| sampler.within(0.1, 6.0));
                let bb = crate::geom::BBox {
                    min: std::array::from_fn(|k| centre[k] - half[k]),
                    max: std::array::from_fn(|k| centre[k] + half[k]),
                };
                let reach = reach_from([0.0; 3], &bb);
                // Points of the piece (its corners among them), each at a pose of the set (the
                // extremes among them), in the twist frame.
                let mut swept = Vec::new();
                for k in 0..48usize {
                    let mut extreme = |bit: usize, lo: f64, hi: f64| match k {
                        0..16 if k & bit == 0 => lo,
                        0..16 => hi,
                        _ => sampler.within(lo, hi),
                    };
                    let p = [
                        extreme(1, bb.min[0], bb.max[0]),
                        extreme(2, bb.min[1], bb.max[1]),
                        extreme(4, bb.min[2], bb.max[2]),
                    ];
                    let pose = match range {
                        JointRange::Ball { tilt, twist } => {
                            let tw = twist.min(PI);
                            let (phi, tau) = (extreme(8, 0.0, tilt), extreme(8, -tw, tw));
                            ball_pose(phi, sampler.within(0.0, TAU), tau)
                        }
                        JointRange::Hinge { lo, hi } => {
                            let turn = Transform::rotation(0.0, 0.0, 1.0, extreme(8, lo, hi));
                            turn.expect("a turn about the pin").rot
                        }
                    };
                    swept.push(apply(&pose, p));
                }
                let sector = SweptSector::of(&spec, [0.0, reach], &bb);
                let to = [
                    (sector.r_in + sector.r_out) / 2.0,
                    (sector.el_lo + sector.el_hi) / 2.0,
                    sector.start + sector.span / 2.0,
                ];
                let path = |q, t| spherical_path(q, to, sector.start, t);
                check_envelope(&sector, &swept, path, &mut sampler);
                if let Some(cap) = HalfspaceCap::of(&spec, reach, &bb) {
                    caps += 1;
                    // Out along the direction `n` of the cone that `q` lies furthest along, then
                    // with `n` to the axis: each half-space's part of the ball is convex.
                    let mid = (cap.h + cap.reach) / 2.0;
                    let path = |q: [f64; 3], t: f64| {
                        let az = q[1].atan2(q[0]);
                        let tilt = q[0].hypot(q[1]).atan2(q[2]).min(cap.tilt);
                        let out = |tilt: f64| {
                            [
                                mid * tilt.sin() * az.cos(),
                                mid * tilt.sin() * az.sin(),
                                mid * tilt.cos(),
                            ]
                        };
                        if t <= 0.5 {
                            let n = out(tilt);
                            std::array::from_fn(|k| q[k] + (n[k] - q[k]) * 2.0 * t)
                        } else {
                            out(tilt * 2.0 * (1.0 - t))
                        }
                    };
                    check_envelope(&cap, &swept, path, &mut sampler);
                }
            }
        }
        assert!(caps > 100, "{caps}");
    }

    fn codes(r: &crate::pipeline::CompileResult) -> Vec<String> {
        r.diagnostics
            .iter()
            .filter_map(|d| d.code.clone())
            .collect()
    }

    /// A two-part ball joint source: the receiver `a` (socket on a plate) and the
    /// mover `b` (ball hanging from a plate above), `extra` statements before `emit`.
    pub(super) fn ball_src(process: &str, args: &str, extra: &str) -> String {
        format!(
            "fn main() {{
                {process}
                let j = ball_joint({args});
                let sock = move(j.socket, 0mm, 0mm, j.receiver_bottom);
                let a = fuse(move(box(40mm, 40mm, 4mm), -20mm, -20mm, -4mm), sock);
                let ball = move(j.ball, 0mm, 0mm, j.receiver_bottom);
                let b = fuse(move(box(40mm, 40mm, 4mm), -20mm, -20mm, j.receiver_bottom + j.mover_top), ball);
                joint(sock, ball);
                {extra}
                emit assembly(a, b);
            }}"
        )
    }

    pub(super) fn hinge_src(process: &str, args: &str, extra: &str) -> String {
        format!(
            "fn main() {{
                {process}
                let j = hinge_joint({args});
                let barrel = move(j.barrel, 0mm, 0mm, j.receiver_bottom);
                let a = fuse(move(box(40mm, 40mm, 4mm), -20mm, -20mm, -4mm), barrel);
                let pin = move(j.pin, 0mm, 0mm, j.receiver_bottom);
                let b = fuse(move(box(40mm, 40mm, 4mm), -20mm, -20mm, j.receiver_bottom + j.mover_top), pin);
                joint(barrel, pin);
                {extra}
                emit assembly(a, b);
            }}"
        )
    }

    /// The analytic proof of the design's only joint.
    pub(super) fn proof_of(src: &str) -> (AnalyticProof, crate::ir::Design) {
        let r = crate::pipeline::compile_up_to(src, crate::pipeline::Phase::Eval);
        assert!(!r.has_errors(), "{:?}", r.diagnostics);
        let design = r
            .design
            .clone()
            .or_else(|| compile(src).design)
            .expect("design");
        let graph = crate::assembly::build_graph(&design);
        let sites = joint_sites(&design, &graph);
        assert_eq!(sites.len(), 1);
        let p = prove_analytic(&design.joints[0], &sites[0]);
        (p, design)
    }

    #[test]
    fn every_style_sizes_builds_and_proves_at_the_design_settings() {
        for (src, keyed) in [
            (
                ball_src("process fdm;", "10mm, 20deg, 30deg, keyed", ""),
                true,
            ),
            (
                ball_src(
                    "process fdm;",
                    "10mm, 25deg, 360deg, snap, pla",
                    "a.material = pla;",
                ),
                false,
            ),
            (
                hinge_src("process fdm;", "8mm, 12mm, -30deg, 30deg, keyed", ""),
                true,
            ),
            (
                hinge_src(
                    "process fdm;",
                    "10mm, 12mm, -90deg, 90deg, snap, pla",
                    "a.material = pla;",
                ),
                false,
            ),
        ] {
            let r = compile(&src);
            assert!(r.accepted(), "{src}\n{:?}", r.diagnostics);
            let c = codes(&r);
            assert_eq!(c.contains(&"W0720".to_string()), keyed, "{c:?}");
            let d = r.design.expect("design");
            assert_eq!(d.joints.len(), 1);
            let graph = crate::assembly::build_graph(&d);
            let sites = joint_sites(&d, &graph);
            let p = prove_analytic(&d.joints[0], &sites[0]);
            assert_eq!(p.status(), Status::Pass, "{p:#?}");
            // The two parts are fully accounted for: the joint's freedom is intended.
            let solved = crate::assembly::solve(&d, &graph);
            assert!(!crate::assembly::loose_parts(&d, &graph, &solved).has_loose());
        }
    }

    #[test]
    fn fits_grow_with_the_running_clearance() {
        let (_, a) = proof_of(&ball_src("process fdm;", "10mm, 20deg, 30deg, keyed", ""));
        let (_, b) = proof_of(&ball_src(
            "process fdm { running_clearance: 0.4mm };",
            "10mm, 20deg, 30deg, keyed",
            "",
        ));
        let (da, db) = (a.joints[0].dims, b.joints[0].dims);
        assert!(
            (db.cavity_d - da.cavity_d - 0.2).abs() < 1e-9,
            "{da:?} {db:?}"
        );
        assert!((da.flats - db.flats - 0.2).abs() < 1e-9);
    }

    #[test]
    fn a_thin_dip_between_samples_is_found_not_stepped_over() {
        // A steep, narrow notch at x = 0.3712 (width 2e-3): a 9-point grid misses it.
        let f = |p: &[f64; 3]| 1.0 - 2.0 * (1.0 - (p[0] - 0.3712).abs() / 1e-3).max(0.0);
        let grid_min = (0..9)
            .map(|i| f(&[i as f64 / 8.0, 0.0, 0.0]))
            .fold(f64::INFINITY, f64::min);
        assert!(grid_min >= 0.5, "the naive grid must miss the dip");
        let v = certify_min(
            [0.0; 3],
            [1.0, 0.0, 0.0],
            0.5,
            |_, rho, v| v - 2000.0 * rho,
            |h, _| h[0],
            f,
            100_000,
        );
        assert!(
            matches!(v, Certified::Fail { at, .. } if (at[0] - 0.3712).abs() < 1e-3),
            "{v:?}"
        );
        // The same smooth function without the notch is PROVEN.
        let g = |p: &[f64; 3]| 1.0 + 0.1 * p[0];
        let v = certify_min(
            [0.0; 3],
            [1.0, 0.0, 0.0],
            0.5,
            |_, rho, v| v - 0.1 * rho,
            |h, _| h[0],
            g,
            1000,
        );
        assert!(matches!(v, Certified::Pass { .. }), "{v:?}");
    }

    #[test]
    fn keyed_hinge_retention_flips_exactly_at_the_loss_angle() {
        let (p, d) = proof_of(&hinge_src(
            "process fdm;",
            "8mm, 12mm, -30deg, 30deg, keyed",
            "",
        ));
        assert_eq!(p.retained.status, Status::Pass);
        let spec = &d.joints[0];
        let graph = crate::assembly::build_graph(&d);
        let site = &joint_sites(&d, &graph)[0];
        // The loss half-angle from the escape report: just inside passes, just outside fails.
        let e = p.escape.expect("keyed escape");
        let lost = std::f64::consts::FRAC_PI_6 + e.distance;
        for (hi, ok) in [(lost - 1e-4, true), (lost + 1e-4, false)] {
            let mut s = spec.clone();
            s.range = JointRange::Hinge { lo: -hi, hi };
            let q = prove_analytic(&s, site);
            assert_eq!(
                q.retained.status == Status::Pass,
                ok,
                "hi={hi} {:#?}",
                q.retained
            );
            if !ok {
                assert_eq!(q.retained.code, "E0730");
            }
        }
    }

    #[test]
    fn worst_case_tolerance_flips_free_and_retained() {
        // A receiver printed less accurately than the joint was sized for: the ball
        // binds once the two parts' tolerances exceed twice the running clearance.
        // Sized at ±0.2mm with a 0.3mm running clearance: the mover (±0.2) and the
        // receiver together may eat 2 × 0.3mm — the receiver flips at ±0.4mm.
        for (tol, free) in [("0.39mm", true), ("0.41mm", false)] {
            let src = ball_src(
                "process fdm;",
                "10mm, 20deg, 30deg, keyed",
                &format!("a.process = fdm {{ xy_tolerance: {tol} }};"),
            );
            let (p, _) = proof_of(&src);
            assert_eq!(p.free.status == Status::Pass, free, "{tol}: {:#?}", p.free);
            if !free {
                assert_eq!(p.free.code, "E0733");
                let r = compile(&src);
                assert!(codes(&r).contains(&"E0733".to_string()));
            }
        }
    }

    #[test]
    fn a_keyed_ball_with_a_full_twist_is_e0731() {
        let r = compile(&ball_src("process fdm;", "10mm, 20deg, 360deg, keyed", ""));
        assert!(
            codes(&r).contains(&"E0731".to_string()),
            "{:?}",
            r.diagnostics
        );
        let msg = &r
            .diagnostics
            .iter()
            .find(|d| d.code.as_deref() == Some("E0731"))
            .unwrap()
            .message;
        assert!(
            msg.contains("twisted 90° about the neck") && msg.contains("snap"),
            "{msg}"
        );
        let r = compile(&hinge_src(
            "process fdm;",
            "5mm, 12mm, 0deg, 360deg, keyed",
            "",
        ));
        assert!(
            codes(&r).contains(&"E0731".to_string()),
            "{:?}",
            r.diagnostics
        );
    }

    #[test]
    fn the_keyed_warning_names_the_escape_pose_and_its_distance() {
        let r = compile(&ball_src("process fdm;", "10mm, 20deg, 30deg, keyed", ""));
        let w = r
            .diagnostics
            .iter()
            .find(|d| d.code.as_deref() == Some("W0720"))
            .expect("W0720");
        assert!(
            w.message
                .contains("comes apart if twisted 90° about the neck"),
            "{}",
            w.message
        );
        assert!(w.message.contains("past the"), "{}", w.message);
        // A snap joint is unconditional: no W0720.
        let r = compile(&ball_src(
            "process fdm;",
            "10mm, 20deg, 360deg, snap, pla",
            "a.material = pla;",
        ));
        assert!(!codes(&r).contains(&"W0720".to_string()));
    }

    #[test]
    fn snap_over_strain_and_missing_material_are_e_codes() {
        // Fingers half as long as sized: four times the bending strain → E0728.
        let (_, d) = proof_of(&ball_src(
            "process fdm;",
            "10mm, 20deg, 360deg, snap, pla",
            "a.material = pla;",
        ));
        let graph = crate::assembly::build_graph(&d);
        let site = &joint_sites(&d, &graph)[0];
        let mut spec = d.joints[0].clone();
        spec.dims.finger_len /= 2.0;
        let p = prove_analytic(&spec, site);
        assert_eq!(p.assembleable.code, "E0728", "{:#?}", p.assembleable);
        assert!(
            p.assembleable.detail.contains("permissible") && p.assembleable.detail.contains("pla"),
            "{}",
            p.assembleable.detail
        );
        // No material on the socket part: E0726 with the fix.
        let r = compile(&ball_src(
            "process fdm;",
            "10mm, 20deg, 360deg, snap, pla",
            "",
        ));
        let d = r
            .diagnostics
            .iter()
            .find(|d| d.code.as_deref() == Some("E0726"))
            .expect("E0726");
        assert!(d.message.contains("a.material = petg;"), "{}", d.message);
        // A metal has no permissible snap strain: indeterminate, never a pass.
        let r = compile(&ball_src(
            "",
            "10mm, 20deg, 360deg, snap, pla",
            "a.process = fdm; b.process = fdm; a.material = aluminium_6061;",
        ));
        let c = codes(&r);
        assert!(
            c.contains(&"W0721".to_string()) || c.contains(&"E0708".to_string()),
            "{c:?}"
        );
    }

    #[test]
    fn no_fdm_process_is_e0725() {
        let r = compile(&ball_src("", "10mm, 20deg, 30deg, keyed", ""));
        assert!(
            codes(&r).contains(&"E0725".to_string()),
            "{:?}",
            r.diagnostics
        );
    }

    #[test]
    fn builder_and_connector_errors_are_localized() {
        let bad = [
            (
                "process fdm; let j = ball_joint(10mm, 95deg, 30deg, keyed); emit j.socket;",
                "E0720",
            ),
            (
                "process fdm; let j = ball_joint(10mm, 20deg, 30deg, clip); emit j.socket;",
                "E0721",
            ),
            (
                "process fdm; let j = ball_joint(2mm, 20deg, 30deg, keyed); emit j.socket;",
                "E0722",
            ),
            (
                "process fdm; let j = ball_joint(10mm, 80deg, 30deg, keyed); emit j.socket;",
                "E0722",
            ),
            (
                "process fdm; let j = ball_joint(10mm, 20deg, 30deg, keyed, petg); emit j.socket;",
                "E0720",
            ),
            (
                "process fdm; let j = hinge_joint(5mm, 12mm, 10deg, 10deg, snap); emit j.barrel;",
                "E0720",
            ),
            (
                "process fdm; let j = ball_joint(10mm, 20deg, 30deg, keyed); emit j.pin;",
                "E0724",
            ),
            (
                "process fdm; let j = ball_joint(10mm, 20deg, 30deg, keyed); \
                 let a = fuse(box(1mm, 1mm, 1mm), j.socket); joint(a, j.ball); emit a;",
                "E0723",
            ),
            (
                "process fdm; let j = ball_joint(10mm, 20deg, 30deg, keyed); \
                 let k = ball_joint(10mm, 20deg, 30deg, keyed); joint(j.socket, k.ball); \
                 emit j.socket;",
                "E0723",
            ),
            (
                "process fdm; let j = ball_joint(10mm, 20deg, 30deg, keyed); \
                 joint(j.ball, move(j.ball, 1mm, 0mm, 0mm)); emit j.socket;",
                "E0723",
            ),
        ];
        for (body, code) in bad {
            let r = compile(&format!("fn main() {{ {body} }}"));
            assert!(
                codes(&r).contains(&code.to_string()),
                "{body}: {:?}",
                r.diagnostics
            );
        }
    }

    #[test]
    fn a_tilt_too_large_names_the_largest_feasible_tilt() {
        let r = compile("fn main() { process fdm; let j = ball_joint(10mm, 80deg, 30deg, snap); emit j.socket; }");
        let d = r
            .diagnostics
            .iter()
            .find(|d| d.code.as_deref() == Some("E0722"))
            .expect("E0722");
        assert!(
            d.message.contains("reduce the tilt to at most"),
            "{}",
            d.message
        );
    }

    #[test]
    fn the_focused_certifier_proves_what_the_depth_first_one_proves_and_finds_dips_sooner() {
        // f(x) = |x - 0.731| + 0.002 on [0, 1] (1-Lipschitz): both prove f >= 0.001.
        let f = |p: &[f64; 3]| (p[0] - 0.731).abs() + 0.002;
        let lower = |_: &[f64; 3], rho: f64, v: f64| v - rho;
        let radius = |h: &[f64; 3], _: &[f64; 3]| h[0];
        let (lo, hi) = ([0.0, 0.0, 0.0], [1.0, 0.0, 0.0]);
        let a = certify_min(lo, hi, 0.001, lower, radius, f, 100_000);
        let b = certify_min_focused(lo, hi, 0.001, lower, radius, f, 100_000);
        let (Certified::Pass { worst: wa, .. }, Certified::Pass { worst: wb, .. }) = (a, b) else {
            panic!("{a:?} / {b:?}");
        };
        assert_eq!(wa, wb, "the same boxes are evaluated for a PASS");
        // A long near miss on [0, 0.5) (deep refinement everywhere) before a dip below the
        // threshold at 0.9: the depth-first search certifies the whole near miss first; the
        // best-first one refines the least-certain box first and reaches the dip.
        let g = |p: &[f64; 3]| {
            if p[0] < 0.5 {
                1e-4 + 0.01 * (p[0] - 0.25).abs()
            } else {
                (p[0] - 0.9).abs() - 1e-3
            }
        };
        let count = |focused: bool| -> usize {
            let mut n = 0usize;
            let r = if focused {
                certify_min_focused(
                    lo,
                    hi,
                    0.0,
                    lower,
                    radius,
                    |p| {
                        n += 1;
                        g(p)
                    },
                    10_000,
                )
            } else {
                certify_min(
                    lo,
                    hi,
                    0.0,
                    lower,
                    radius,
                    |p| {
                        n += 1;
                        g(p)
                    },
                    10_000,
                )
            };
            assert!(matches!(r, Certified::Fail { .. }), "{r:?}");
            n
        };
        assert!(
            count(true) < count(false),
            "{} >= {}",
            count(true),
            count(false)
        );
    }

    #[test]
    fn swing_twist_inverts_ball_pose_and_the_range_margin_signs() {
        for &(p, q, t) in &[(0.3, 1.0, -0.4), (0.0, 0.0, 0.7), (1.2, -2.0, 2.5)] {
            let (a, b, c) = swing_twist(&ball_pose(p, q, t));
            assert!((a - p).abs() < 1e-9 && (c - t).abs() < 1e-9, "{a} {b} {c}");
            if p > 0.0 {
                assert!((b - q).abs() < 1e-9);
            }
        }
        let (_, d) = proof_of(&ball_src("process fdm;", "10mm, 20deg, 30deg, keyed", ""));
        let spec = &d.joints[0];
        assert!(range_margin(spec, &ball_pose(0.3, 0.5, 0.2)) > 0.0);
        assert!(range_margin(spec, &ball_pose(0.4, 0.5, 0.2)) < 0.0);
        assert!(range_margin(spec, &ball_pose(0.1, 0.5, 0.6)) < 0.0);
    }

    #[test]
    fn absurd_sizes_are_rejected_fast_and_sizing_is_fuel_metered() {
        // Review 3: these used to spin for a minute outside the fuel budget.
        let t = Stamp::now();
        for body in [
            "process fdm; let j = ball_joint(1000000000000000mm, 45deg, 60deg, keyed); emit j.socket;",
            "process fdm; let j = ball_joint(1000000mm, 20deg, 360deg, snap, petg, 1000000000000N); emit j.socket;",
            "process fdm; let j = ball_joint(10mm, 20deg, 360deg, snap, pla, 1000000000000N); emit j.socket;",
        ] {
            let r = compile(&format!("fn main() {{ {body} }}"));
            assert!(codes(&r).contains(&"E0720".to_string()), "{body}: {:?}", r.diagnostics);
        }
        // The largest allowed size still finishes quickly (bounded search).
        let r = compile(
            "fn main() { process fdm; let j = ball_joint(500mm, 20deg, 360deg, snap, pla, 10000N); emit j.socket; }",
        );
        assert!(!r.diagnostics.is_empty() || r.accepted());
        assert!(t.elapsed().as_secs() < 20, "sizing took {:?}", t.elapsed());
        // Every sizing step is charged: a tiny budget is E0300, never a hang.
        let req = JointRequest {
            kind: JointKind::Ball,
            d: 10.0,
            width: 0.0,
            range: JointRange::Ball {
                tilt: 0.3,
                twist: 3.2,
            },
            style: JointStyle::Snap { repeated: false },
            material: crate::material::material_by_ident("pla"),
            hold: None,
            max_insert: None,
        };
        let mut fuel = 3;
        let e = size_joint(&req, &FdmSettings::defaults(), &mut fuel).unwrap_err();
        assert_eq!(e.code, "E0300");
    }

    #[test]
    fn the_hook_moment_and_friction_raise_the_insertion_strain_and_sizing_keeps_margins() {
        let (p, d) = proof_of(&ball_src(
            "process fdm;",
            "10mm, 20deg, 360deg, snap, pla",
            "a.material = pla;",
        ));
        assert_eq!(p.status(), Status::Pass, "{p:#?}");
        let spec = &d.joints[0];
        let tol = size_tolerance(&spec.sizing);
        let e = crate::material::material_by_ident("pla")
            .unwrap()
            .mechanical
            .youngs_modulus
            .value;
        let f = snap_numbers_with(&spec.dims, spec.kind, tol, tol, e);
        // The plain cantilever strain 3δc/L² (no hook moment, no friction, no axial term).
        let (_, c, _) = section_worst(&spec.dims, spec.kind, tol, true);
        let l = spec.dims.finger_len - tol;
        let plain = 3.0 * f.deflection * c / (l * l);
        assert!(
            f.strain > plain * 1.01,
            "moment + friction must raise it: {} vs {plain}",
            f.strain
        );
        // Sized WITH margins at the design settings.
        let eps = design_strain(spec.style, spec.sized_for).unwrap();
        assert!(
            f.strain <= SIZING_STRAIN_MARGIN * eps + 1e-12,
            "{} > 0.8 × {eps}",
            f.strain
        );
        assert!(
            f.pullout >= SIZING_HOLD_MARGIN * spec.hold - 1e-12,
            "{} < 1.25 × {}",
            f.pullout,
            spec.hold
        );
        // Re-review: the insertion force keeps its margin too (it used to size to 49.4 N
        // of 50 N).
        assert!(
            f.insertion <= SIZING_INSERT_MARGIN * spec.max_insert + 1e-9,
            "{} > 0.8 × {}",
            f.insertion,
            spec.max_insert
        );
        // Unnamed material: the insertion bound must hold for the STIFFEST filament (the
        // softest made a PLA print fail E0729 at check). With the defaults no geometry
        // keeps every margin for every filament: E0722 asks for the material.
        let r = compile(&ball_src(
            "process fdm;",
            "10mm, 20deg, 360deg, snap",
            "a.material = pla;",
        ));
        let e0722 = r
            .diagnostics
            .iter()
            .find(|x| x.code.as_deref() == Some("E0722"))
            .expect("E0722 for an unnamed-material snap ball");
        assert!(
            e0722.message.contains("name the fingers' material") && e0722.message.contains("≤ 40N"),
            "{}",
            e0722.message
        );
    }

    #[test]
    fn a_hanging_snap_joint_on_the_default_hold_warns_and_a_set_hold_does_not() {
        let r = compile(&ball_src(
            "process fdm;",
            "10mm, 20deg, 360deg, snap, pla",
            "a.material = pla;",
        ));
        assert!(r.accepted(), "{:?}", r.diagnostics);
        assert!(
            codes(&r).contains(&"W0722".to_string()),
            "{:?}",
            r.diagnostics
        );
        let r = compile(&ball_src(
            "process fdm;",
            "10mm, 20deg, 360deg, snap, pla, 0.4N",
            "a.material = pla;",
        ));
        assert!(
            !codes(&r).contains(&"W0722".to_string()),
            "{:?}",
            r.diagnostics
        );
    }

    #[test]
    fn features_built_in_but_never_joined_are_reported() {
        let one = "fn main() { process fdm; let j = ball_joint(10mm, 20deg, 30deg, keyed); \
                   let a = fuse(box(30mm, 30mm, 4mm), move(j.socket, 15mm, 15mm, 4mm + j.receiver_bottom)); emit a; }";
        let r = compile(one);
        assert!(
            codes(&r).contains(&"W0723".to_string()),
            "{:?}",
            r.diagnostics
        );
        // Decision (re-review): an unjoined feature's joint is NOT PROVEN in this design —
        // INDETERMINATE for the exit code and the pre-write gate (no kernel needed).
        let d = r.design.expect("design");
        let rep = report(&d, &mut crate::geom::StubBackend::new());
        assert!(rep.rows.is_empty());
        assert!(!rep.is_empty());
        assert_eq!(rep.unjoined.len(), 1, "{rep:?}");
        assert_eq!(rep.unjoined[0].feature, "socket");
        assert_eq!(rep.status(), Status::Indeterminate);
        assert!(
            rep.render_table()
                .contains("unjoined `socket` of a ball keyed Ø10mm: INDETERMINATE"),
            "{}",
            rep.render_table()
        );
        // A ball placed in its socket (glued parts put the two centres together) but
        // never joined: a clear mating pair.
        let both = "struct Pad { w: Length }
                    fn main() { process fdm; let j = ball_joint(10mm, 20deg, 30deg, keyed); \
                    let a = fuse(box(30mm, 30mm, 4mm), move(j.socket, 15mm, 15mm, 4mm + j.receiver_bottom)); \
                    let b = fuse(move(box(30mm, 30mm, 3mm), 0mm, 0mm, 4mm + j.receiver_bottom + j.mover_top), \
                                 move(j.ball, 15mm, 15mm, 4mm + j.receiver_bottom)); \
                    let la = move(box(1mm, 1mm, 1mm), 0mm, 0mm, 4mm); \
                    provide(a.top, Pad { w: 1mm }, move(box(1mm, 1mm, 1mm), 0mm, 0mm, 0mm)); \
                    provide(b.bottom, Pad { w: 1mm }, move(box(1mm, 1mm, 1mm), 0mm, 0mm, 0mm)); \
                    glue(a.top, b.bottom); \
                    emit assembly(a, b); }";
        let r = compile(both);
        assert!(
            codes(&r).contains(&"E0738".to_string()),
            "{:?}",
            r.diagnostics
        );
        // A joined pair is neither.
        let r = compile(&ball_src("process fdm;", "10mm, 20deg, 30deg, keyed", ""));
        let c = codes(&r);
        assert!(
            !c.contains(&"W0723".to_string()) && !c.contains(&"E0738".to_string()),
            "{c:?}"
        );
    }

    #[test]
    fn retention_is_checked_up_to_the_physical_stop() {
        // Snap: a sphere is retained alike at every tilt up to the stop.
        let (p, _) = proof_of(&ball_src(
            "process fdm;",
            "10mm, 20deg, 360deg, snap, pla",
            "a.material = pla;",
        ));
        let reach = p.reach.expect("a ball has a reach");
        assert!(
            reach.stop > 20f64.to_radians() && reach.escape.is_none(),
            "{reach:?}"
        );
        // Keyed with NO operating tilt: the neck can still tilt in its slot up to the
        // stop; retention is certified over those reachable tilts too (here it holds —
        // tilting turns the flats' normal out of the slot's narrow direction).
        let src = ball_src("process fdm;", "10mm, 0deg, 45deg, keyed", "");
        let (p, d) = proof_of(&src);
        let reach = p.reach.clone().expect("a ball has a reach");
        assert!(
            reach.stop > 10f64.to_radians() && reach.escape.is_none(),
            "{reach:?}"
        );
        // (Tilting a flatted ball only turns its flats' normal OUT of the slot's narrow
        // direction, so the reachable tilt adds no escape; the twist — physically
        // unlimited — is the keyed escape W0720 always reports.)
        let r = compile(&src);
        assert!(codes(&r).contains(&"W0720".to_string()));
        let _ = d;
    }

    #[test]
    fn the_joint_spec_is_deterministic() {
        let src = ball_src(
            "process fdm;",
            "10mm, 25deg, 360deg, snap, pla",
            "a.material = pla;",
        );
        let a = format!("{:?}", compile(&src).design);
        let b = format!("{:?}", compile(&src).design);
        assert_eq!(a, b);
    }

    /// The B4 repro (W7 contract §9): a jointed assembly plus a second deliverable.
    /// `ball_at` is where the ball part is MODELLED (the joint places it); `emits` the
    /// statements after the joint.
    fn two_emits(ball_at: &str, emits: &str) -> String {
        // (`ball_at` is the ball feature as placed before it is fused into `k`.)
        format!(
            "fn main() {{ process fdm;
                let j = ball_joint(14mm, 20deg, 90deg, snap, pla, 0.25N, 50N);
                let s = move(j.socket, 30mm, 20mm, 8mm + j.receiver_bottom);
                let plate = fuse(box(60mm, 40mm, 8mm), s);
                let ball = {ball_at};
                let k = fuse(move(box(30mm, 12mm, 5mm), -15mm, -6mm, j.mover_top), ball);
                joint(s, ball);
                {emits}
            }}"
        )
    }

    #[test]
    fn a_second_emit_keeps_every_joint_proven_in_its_own_deliverable() {
        // B4: the inferred root (the LAST unconsumed shape) was the only graph, so a
        // second `emit` made the jointed assembly's joint `E0723`.
        let one = two_emits(
            "j.ball",
            "let c = assembly(plate, k); c.material = pla; emit c;",
        );
        for src in [
            two_emits(
                "j.ball",
                "let c = assembly(plate, k); c.material = pla; emit c; \
                 emit cylinder(10mm, 10mm, datum_z());",
            ),
            // The other deliverable built (and emitted) first.
            two_emits(
                "j.ball",
                "let pin = cylinder(10mm, 10mm, datum_z()); emit pin; \
                 let c = assembly(plate, k); c.material = pla; emit c; \
                 emit cylinder(4mm, 4mm, datum_z());",
            ),
        ] {
            let r = compile(&src);
            assert!(r.accepted(), "{:?}", r.diagnostics);
            assert!(
                !codes(&r).contains(&"E0723".to_string()),
                "{:?}",
                r.diagnostics
            );
            let d = r.design.as_ref().unwrap();
            let roots: Vec<ShapeId> = r.emits.iter().filter_map(|e| e.shape).collect();
            let graphs = deliverable_graphs(d, &roots);
            let sites = joint_sites_over(d, &graphs);
            assert_eq!(sites.len(), 1);
            let site = &sites[0];
            assert!(site.receiver.is_some() && site.mover.is_some(), "{site:?}");
            assert_eq!(site.names, ("plate".to_string(), "k".to_string()));
            // Proven exactly like the single-deliverable design.
            let single = compile(&one);
            let sd = single.design.as_ref().unwrap();
            let ssite = &joint_sites(sd, &crate::assembly::build_graph(sd))[0];
            let spec = &d.joints[site.joint];
            assert_eq!(
                prove_analytic(spec, site),
                prove_analytic(&sd.joints[ssite.joint], ssite)
            );
            assert_eq!(site.receiver_axis, ssite.receiver_axis);
            // Its deliverable's graph places the jointed assembly like the single one.
            let g = &graphs[site.scope];
            let solved = crate::assembly::solve(d, g);
            let ssolved = crate::assembly::solve(sd, &crate::assembly::build_graph(sd));
            assert_eq!(solved.placements, ssolved.placements);
        }
    }

    #[test]
    fn a_joint_placed_by_its_connector_in_an_earlier_emit_is_solved_in_that_deliverable() {
        // The ball part is modelled at the origin; the joint places it under the socket.
        let src = two_emits(
            "j.ball",
            "let c = assembly(plate, k); c.material = pla; emit c; \
             emit cylinder(10mm, 10mm, datum_z());",
        );
        let r = compile(&src);
        assert!(r.accepted(), "{:?}", r.diagnostics);
        let d = r.design.as_ref().unwrap();
        let roots: Vec<ShapeId> = r.emits.iter().filter_map(|e| e.shape).collect();
        // The design's inferred root is the trailing cylinder; scoped to `c` it is `c`.
        let c = roots[0];
        assert_ne!(crate::history::assembly_root(d), Some(c));
        let scoped = scoped_design(d, Some(c));
        assert_eq!(crate::history::assembly_root(&scoped), Some(c));
        let g = crate::assembly::build_graph(&scoped);
        assert_eq!(g, crate::assembly::build_graph_for(d, c));
        let solved = crate::assembly::solve(&scoped, &g);
        let k = solved.placement(1).expect("the ball part is placed");
        // Moved up onto the socket (30, 20, 8 + receiver_bottom) from the origin.
        assert!(
            (k.trans[0] - 30.0).abs() < 1e-9 && (k.trans[1] - 20.0).abs() < 1e-9,
            "{k:?}"
        );
        // Unscoped (`None`) is the design itself.
        assert_eq!(format!("{:?}", scoped_design(d, None)), format!("{d:?}"));
    }

    #[test]
    fn joint_features_in_two_separate_deliverables_are_unjoined() {
        // The socket's part and the ball's part are emitted on their own: no deliverable
        // holds both, so the joint joins nothing — still `E0723`.
        let src = two_emits(
            "j.ball",
            "plate.material = pla; k.material = pla; emit plate; emit k;",
        );
        let r = compile(&src);
        assert!(
            codes(&r).contains(&"E0723".to_string()),
            "{:?}",
            r.diagnostics
        );
    }

    #[test]
    fn the_print_orientation_decides_whether_snap_fingers_bend_across_layers() {
        // W7 B7: the fingers' strain is across layers unless the joint axis lies in the
        // receiver's layer plane — normal to its print orientation (`print_up`).
        let proof = |extra: &str| {
            proof_of(&ball_src(
                "process fdm;",
                "10mm, 20deg, 360deg, snap, pla",
                &format!("a.material = pla; {extra}"),
            ))
            .0
        };
        let flat = proof("");
        let upside_down = proof("a.print_up = (0, 0, -1);");
        let on_its_side = proof("a.print_up = (1, 0, 0);");
        let layer = |p: &AnalyticProof| p.assembleable.detail.clone();
        assert!(layer(&flat).contains("across layers"), "{}", layer(&flat));
        assert_eq!(
            upside_down, flat,
            "turning it over keeps the layers across the fingers"
        );
        assert!(
            layer(&on_its_side).contains("in the layer plane"),
            "{}",
            layer(&on_its_side)
        );
        // In the layer plane the permissible strain carries no Z knockdown.
        let (a, b) = (flat.snap.unwrap(), on_its_side.snap.unwrap());
        assert!(
            b.permissible > a.permissible,
            "{} vs {}",
            b.permissible,
            a.permissible
        );
        assert_eq!(a.strain, b.strain);
    }

    #[test]
    fn a_second_emit_still_checks_an_earlier_deliverables_located_frames() {
        // B4 (same root cause): `check`'s located-frame consistency (E0365 — a bolt
        // pattern whose second hole is 0.5mm off) ran over the LAST deliverable only.
        let src = |extra: &str| {
            format!(
                "struct Hole {{ d: Length }}
                fn main() {{ emit plates(); {extra} }}
                fn plates() -> Part {{
                    let axis: Axis = datum_z();
                    let base = box(60.0mm, 30.0mm, 6.0mm);
                    let h1 = move(cylinder(3.0mm, 1.0mm, axis), 10.0mm, 15.0mm, 6.0mm);
                    let h2 = move(cylinder(3.0mm, 1.0mm, axis), 50.0mm, 15.0mm, 6.0mm);
                    provide(base.h1, Hole {{ d: 3.0mm }}, h1);
                    provide(base.h2, Hole {{ d: 3.0mm }}, h2);
                    let lid = box(60.0mm, 30.0mm, 2.0mm);
                    let k1 = move(cylinder(3.0mm, 1.0mm, axis), 10.0mm, 15.0mm, 0.0mm);
                    let k2 = move(cylinder(3.0mm, 1.0mm, axis), 49.5mm, 15.0mm, 0.0mm);
                    provide(lid.h1, Hole {{ d: 3.0mm }}, k1);
                    provide(lid.h2, Hole {{ d: 3.0mm }}, k2);
                    bolt(base.h1, lid.h1, cap_screw(M3, 10));
                    bolt(base.h2, lid.h2, cap_screw(M3, 10));
                    return assembly(base, lid);
                }}"
            )
        };
        let e0365 = |r: &crate::pipeline::CompileResult| {
            r.diagnostics
                .iter()
                .filter(|d| d.code.as_deref() == Some("E0365"))
                .count()
        };
        let alone = compile(&src(""));
        assert_eq!(e0365(&alone), 1, "{:?}", alone.diagnostics);
        let two = compile(&src("emit box(1mm, 1mm, 1mm);"));
        assert_eq!(e0365(&two), 1, "{:?}", two.diagnostics);
        assert!(!two.accepted());
    }
}
