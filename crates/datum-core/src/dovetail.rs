//! DOVETAILS — a part too big for the printer, split in two and joined again rigidly:
//! `dovetail_joint(neck, depth, height [, angle [, hold [, fit]]])` and
//! `joint(socket, tail)`.
//!
//! GEOMETRY. The builder frame (what `d.tail` / `d.socket` are modelled in): origin on the
//! SEAM (the plane where the two halves meet) at the BOTTOM of the plate, `+x` across the
//! seam into the socket half (the tail sticks out along `+x`), `y` along the seam, `+z` up
//! through the plate (`0 ≤ z ≤ height`). The tail goes IN along `−z` (it is pushed down into
//! its socket) and would come back OUT along `+z`.
//!
//!  - the TAIL (`d.tail`, fuse it into the tail half): a trapezoid `neck` wide at the seam,
//!    widening by `angle` per flank to its tip at `x = depth`, `height` tall; its two neck
//!    corners rounded by a root fillet (radius [`DovetailDims::root_r`]) and extended
//!    [`ROOT_EXTENSION_MM`] back into the tail half (`x < 0`) so it fuses solidly. Its bottom
//!    edge along both flanks and the tip is CHAMFERED at 45° by the ledge size `s`.
//!  - the SOCKET (`d.socket`, cut it from the socket half): the tail grown by the per-side
//!    FIT in the plane (an exact offset: the fillets become reliefs, the tip corners mitred),
//!    through the plate (`−1 ≤ z ≤ height + 1`), MINUS a 45° LEDGE along its two flanks and
//!    its end at the bottom: the material the tail's chamfer lands on. That ledge is the STOP
//!    at the end of the insertion; at 45° it prints without support with the socket half
//!    `+z` up (its slope faces up) or down (a 45° overhang), and so does the tail's chamfer.
//!
//! The halves meet on the seam plane `x = 0` (the socket half recessed by the fit round the
//! socket's mouth); seated, the tail's chamfer rests on the ledge, every other face of it
//! clears the socket by the fit.
//!
//! KINEMATICS. A dovetail holds the pull apart across the seam (`−x`: the flanks undercut
//! the socket's), the slide along the seam (`y`), both tilts and the spin (the long flank
//! contact), and the push further in (`−z`, the ledge). The ONE free motion is the slide
//! back out along `+z` — a screw / bolt between the halves must hold it, so a split part is
//! "slide the tail in, then screw". `datum assembly`'s DOF analysis sees exactly that
//! ([`crate::ir::ConnectorKind::Dovetail`]: five hard rows, the `+z` a lift-out claim).
//!
//! PROOFS (worst case within each part's RESOLVED tolerance, material and print
//! orientation — analytic in `datum check`, measured on the built geometry in
//! `datum assembly`):
//!  1. RETAINED — the tail cannot be pulled out across the seam: its tip (`− tm`) is wider
//!     than the socket's narrowest section (`+ tr`, the gaps, the fillet relief) by the
//!     retention margin per side (`E0795`); measured: the tail pulled apart past its play
//!     meets the socket half's material.
//!  2. FIT — a sliding fit that assembles after printing: the tightest gap per side
//!     `fit − (tm + tr)/2 ≥ ` [`MIN_GAP_MM`] (not jammed), the nominal fit at most the
//!     process' `running_clearance` (not loose beyond the process' own sliding fit), and
//!     the chamfer overlaps the ledge by a line width at worst case (it cannot drop past
//!     its stop) (`E0796`); measured: seated, the tail clears the socket half; lifted off
//!     the ledge and pushed sideways by most of the fit it still clears; pushed past the
//!     seated depth it meets the ledge.
//!  3. STRENGTH — the tail carries the pull-apart force `hold` (`1.25 ×` at 70 % of the
//!     tabulated strength, the joints' rule): its neck in tension with the root fillet's
//!     `K_t`, its ears in shear (interlayer, the weakest), the flanks' bearing under the
//!     wedge force `hold / (2 sin angle)` (`E0797`).
//!  4. PRINTABLE — every face of the tail / socket in each part's `print_up`: no overhang
//!     beyond the process' `max_overhang`; a flat face looking down only on the bed
//!     (measured: the part's lowest point along `print_up`) (`E0798`).
//!
//! The kernel also checks that the features are really there (`E0799`): the tail intact in its
//! part AND ATTACHED to it — the half is one piece of material and the tail shares a face with
//! the rest of it over at least its neck section (`neck × (height − ledge)`, the section proof 3
//! loads); a tail fused in across a gap is wholly material of the half yet falls off — and
//! nothing of the socket half left in the socket.
//!
//! THE LAP VARIANT — `lap_dovetail(neck, depth, height [, angle [, hold [, fit]]] [,
//! supported])`: the dovetails of a STACKED LAP JOINT. Along the seam half A keeps the upper
//! layer of the plate and half B the lower one; the two layers lie on each other (the lap) and
//! a tail of each layer reaches past the lap into the other half's full-thickness region: A's
//! upper tail into a socket in B's upper half, B's lower tail (the same features turned 180°
//! about the seam's `y`) into a socket in A's lower half. No ledge, no chamfer, no fillet:
//!  - the TAIL is the plain trapezoid, `0 ≤ z ≤ height` (the layer), reaching
//!    [`ROOT_EXTENSION_MM`] back into its layer; its neck corners stay SHARP (the printed
//!    re-entrant corner: the strength proof takes the stress concentration of a sharp notch,
//!    [`LAP_KT_Q`]);
//!  - the SOCKET is the tail grown by the fit (mitred at the tip), a POCKET from `z = 0` up
//!    through the layer's top (`z ≤ height + 1`): its FLOOR at `z = 0` is the lap plane — the
//!    insertion STOP is the lap face (the top layer resting on the bottom one, the tail on the
//!    floor in the same plane).
//!
//! The DOF model is the ledge variant's ([`crate::ir::ConnectorKind::Dovetail`]): everything but
//! the lift back out; both opposed dovetails of a lap leave the SAME lift (A off B), which the
//! screws through both layers hold. Printability: in an upright upper-layer half the tail's flat
//! bottom (and in the lower dovetail the socket's ceiling) looks DOWN above the bed — a stacked
//! lap needs support under its upper layer unless that half prints upside down. `supported`
//! says the halves are printed with support there: the proof then names those faces "on
//! support" instead of failing (`E0798`).
//!
//! Determinism: everything is a `Vec` in connector / dovetail order; no hashing.

use crate::assembly::{AssemblyGraph, SolveResult, Transform};
use crate::diag::{Diagnostic, Label};
use crate::discharge::Status;
use crate::geom::{
    BBox, GeometryBackend, GeometryResult, Handle, PairMeasure, PairQuery, VolumeArea,
};
use crate::ir::{ConnectorKind, Design, PartManufacturing, ShapeId};
use crate::joint::{arc_mid, clean_outline, num, OPt, ProofLine};
use crate::joint_lock::{stress_concentration, StrengthProps, LOCK_ALLOWABLE, LOCK_STRENGTH_SF};
use crate::process::FdmSettings;
use crate::span::Span;
use crate::units::Quantity;
use std::collections::{BTreeMap, BTreeSet};

// ---------------------------------------------------------------------------
// Constants (documented engineering choices)
// ---------------------------------------------------------------------------

/// The default flank angle (degrees): 14° ≈ a 1:4 slope. An FDM tail of 8–12 mm depth gets
/// an undercut of 2–3 mm per side — well beyond the printed tolerances and the retention
/// margin — while the wedge force on the flanks stays `hold / (2 sin 14°) ≈ 2.1 × hold`.
/// The woodworker's 1:6–1:8 (7–9.5°) relies on fits a printer does not hold.
pub const DEFAULT_ANGLE_DEG: f64 = 14.0;
/// The flattest flank angle accepted (degrees).
pub const MIN_ANGLE_DEG: f64 = 5.0;
/// The steepest flank angle accepted (degrees): beyond it the tail's ears are thin wedges.
pub const MAX_ANGLE_DEG: f64 = 30.0;
/// The pull-apart force a tail is proven for when `hold` is not given (N) — NOT derived
/// from any load (`W0787` says so).
pub const DEFAULT_HOLD_N: f64 = 50.0;
/// The tightest per-side gap a printed sliding fit may have at worst case (mm): the same
/// close-fit margin the snap pegs' key fins use ([`crate::joint_lock::PEG_FIT_MM`]).
pub const MIN_GAP_MM: f64 = crate::joint_lock::PEG_FIT_MM;
/// How far the tail reaches back into its own half (mm), so it fuses into it solidly.
pub const ROOT_EXTENSION_MM: f64 = 1.0;
/// The smallest root-fillet radius (mm).
pub const MIN_ROOT_RADIUS_MM: f64 = 1.0;
/// The smallest stop ledge (mm).
pub const MIN_LEDGE_MM: f64 = 1.0;
/// The smallest depth / height of a lap dovetail's tail (mm).
pub const MIN_LAP_MM: f64 = 1.0;
/// The notch ratio `r / neck` a lap tail's SHARP printed neck corner is taken at: the floor
/// of [`stress_concentration`] (`K_t` ≈ 6) — a concave printed corner has no radius to count on.
pub const LAP_KT_Q: f64 = 0.01;
/// How far a lap tail is lifted off its floor in the measured sideways-slide check (mm).
const LAP_LIFT_MM: f64 = 0.1;
/// The largest length a dovetail takes (mm).
const MAX_LENGTH_MM: f64 = 500.0;
/// The largest force (N).
const MAX_FORCE_N: f64 = 10_000.0;
/// The largest explicit fit (mm per side).
const MAX_FIT_MM: f64 = 2.0;
/// A measured overlap (mm³) at or below which two solids are clear: the insertion sweep's
/// allowance ([`crate::insertion::MOTION_CLEARANCE_ALLOWANCE`]).
const CLEAR_MM3: f64 = crate::insertion::MOTION_CLEARANCE_ALLOWANCE;
/// The share of the fit the tail is pushed sideways by in the measured slide check.
const SLIDE_SHARE: f64 = 0.8;

// ---------------------------------------------------------------------------
// The derived geometry and the record
// ---------------------------------------------------------------------------

/// The derived geometry of a dovetail (mm / rad, the builder frame).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DovetailDims {
    /// The tail's width at the seam (the neck) — the request.
    pub neck: f64,
    /// How far the tail reaches across the seam — the request.
    pub depth: f64,
    /// The plate's (and the tail's) height — the request.
    pub height: f64,
    /// The flank angle from the `x` axis (rad).
    pub angle: f64,
    /// The per-side fit (the socket's in-plane offset from the tail).
    pub fit: f64,
    /// The stop ledge's size: the 45° chamfer's leg.
    pub ledge: f64,
    /// The neck corners' root-fillet radius.
    pub root_r: f64,
    /// How far the tail reaches back into its own half.
    pub ext: f64,
    /// The LAP variant (`lap_dovetail`): no ledge, no chamfer, no fillet (`ledge` and
    /// `root_r` are 0); the socket is a pocket whose floor at `z = 0` is the stop.
    pub lap: bool,
}

impl DovetailDims {
    /// The tail's half-width at its tip.
    pub fn tip_half(&self) -> f64 {
        self.neck / 2.0 + self.depth * self.angle.tan()
    }
    /// Where the root fillet meets the flank (`x`).
    pub fn fillet_reach(&self) -> f64 {
        self.root_r * (1.0 + self.angle.sin())
    }
    /// Where the root fillet meets the seam (`|y|`).
    pub fn root_half(&self) -> f64 {
        self.neck / 2.0 + self.root_r * (1.0 + self.angle.sin()) / self.angle.cos()
    }
    /// The straight flank's length (fillet to tip).
    pub fn flank_len(&self) -> f64 {
        (self.depth - self.fillet_reach()).max(0.0) / self.angle.cos()
    }
    /// The width of the flank contact above the chamfer.
    pub fn bearing_h(&self) -> f64 {
        (self.height - self.ledge).max(0.0)
    }
}

/// One `dovetail_joint(...)`: its geometry, the proven load and the two features.
#[derive(Clone, Debug, PartialEq)]
pub struct DovetailSpec {
    /// The derived geometry.
    pub dims: DovetailDims,
    /// The pull-apart force one tail must carry (N).
    pub hold: f64,
    /// Whether `hold` was given (else [`DEFAULT_HOLD_N`], `W0787`).
    pub hold_set: bool,
    /// Whether the fit was given (else derived from the design-level tolerance).
    pub fit_set: bool,
    /// `lap_dovetail(…, supported)`: the halves are printed with SUPPORT under a flat face
    /// of the features that looks down above the bed (the printable proof names it instead
    /// of failing).
    pub supported: bool,
    /// The tail (`d.tail`), in the builder frame.
    pub tail: ShapeId,
    /// The socket cutter (`d.socket`), in the builder frame.
    pub socket: ShapeId,
    /// The `dovetail_joint(...)` call.
    pub span: Span,
}

/// What the author wrote in `dovetail_joint(...)` (canonical units: mm, rad, N).
#[derive(Clone, Copy, Debug)]
pub struct DovetailRequest {
    pub neck: f64,
    pub depth: f64,
    pub height: f64,
    pub angle: Option<f64>,
    pub hold: Option<f64>,
    pub fit: Option<f64>,
    /// `lap_dovetail` (else `dovetail_joint`).
    pub lap: bool,
}

/// The worst-case size tolerance of a part (± on a printed size).
fn size_tol(s: &FdmSettings) -> f64 {
    crate::joint::size_tolerance(s)
}

/// Validate a request and derive its geometry from the design-level FDM settings `s`
/// (`E0793` naming the limit when it is not a dovetail that can be built).
pub fn size(r: &DovetailRequest, s: &FdmSettings) -> Result<DovetailDims, String> {
    let len = |v: f64, what: &str| -> Result<f64, String> {
        if !(v.is_finite() && v > 0.0 && v <= MAX_LENGTH_MM) {
            return Err(format!(
                "the dovetail's {what} must be a length in (0, {}mm], found {}mm",
                num(MAX_LENGTH_MM),
                num(v)
            ));
        }
        Ok(v)
    };
    let neck = len(r.neck, "neck width (argument 1)")?;
    let depth = len(r.depth, "depth (argument 2)")?;
    let height = len(r.height, "height (argument 3)")?;
    let angle = r.angle.unwrap_or(DEFAULT_ANGLE_DEG.to_radians());
    if !(angle.is_finite()
        && angle >= MIN_ANGLE_DEG.to_radians() - 1e-12
        && angle <= MAX_ANGLE_DEG.to_radians() + 1e-12)
    {
        return Err(format!(
            "the flank angle must lie in [{}°, {}°] (default {}° ≈ 1:4), found {}°",
            num(MIN_ANGLE_DEG),
            num(MAX_ANGLE_DEG),
            num(DEFAULT_ANGLE_DEG),
            num(angle.to_degrees())
        ));
    }
    if let Some(h) = r.hold {
        if !(h.is_finite() && h > 0.0 && h <= MAX_FORCE_N) {
            return Err(format!(
                "the pull-apart force `hold` must lie in (0, {}N], found {}N",
                num(MAX_FORCE_N),
                num(h)
            ));
        }
    }
    let tol = size_tol(s);
    let lw = s.line_width.value;
    let fit = match r.fit {
        Some(f) => {
            if !(f.is_finite() && (0.0..=MAX_FIT_MM).contains(&f)) {
                return Err(format!(
                    "the per-side fit must lie in [0, {}mm], found {}mm",
                    num(MAX_FIT_MM),
                    num(f)
                ));
            }
            f
        }
        None => tol + MIN_GAP_MM,
    };
    if r.lap {
        // The lap variant: a plain trapezoid, no ledge, no fillet.
        for (v, what) in [
            (depth, "depth (argument 2)"),
            (height, "height (argument 3)"),
        ] {
            if v < MIN_LAP_MM - 1e-9 {
                return Err(format!(
                    "the lap dovetail's {what} is {}mm, below the {}mm a printed tail needs",
                    num(v),
                    num(MIN_LAP_MM)
                ));
            }
        }
        return Ok(DovetailDims {
            neck,
            depth,
            height,
            angle,
            fit,
            ledge: 0.0,
            root_r: 0.0,
            ext: ROOT_EXTENSION_MM,
            lap: true,
        });
    }
    let ledge = (tol + 2.0 * lw).max(MIN_LEDGE_MM);
    let root_r = (2.0 * lw).max(MIN_ROOT_RADIUS_MM).max(2.0 * fit);
    let dims = DovetailDims {
        neck,
        depth,
        height,
        angle,
        fit,
        ledge,
        root_r,
        ext: ROOT_EXTENSION_MM,
        lap: false,
    };
    if height < 3.0 * ledge - 1e-9 {
        return Err(format!(
            "the dovetail is {}mm tall; its 45° stop ledge needs {}mm, so the plate must be at \
             least 3 × that = {}mm tall",
            num(height),
            num(ledge),
            num(3.0 * ledge)
        ));
    }
    // The straight flank must be at least as long as the stop ledge is wide after the root
    // fillet: else nothing of the flank bears.
    let reach = dims.fillet_reach();
    if depth < reach + ledge - 1e-9 {
        return Err(format!(
            "the tail is {}mm deep; its root fillets (r = {}mm) reach {}mm along it, so it \
             must be at least {}mm deep for a straight flank to bear",
            num(depth),
            num(root_r),
            num(reach),
            num(reach + ledge)
        ));
    }
    Ok(dims)
}

// ---------------------------------------------------------------------------
// Geometry
// ---------------------------------------------------------------------------

/// One edge of the nominal tail outline in counter-clockwise order: its start point and
/// unit direction (the outward normal is the direction turned a quarter clockwise) and
/// length.
#[derive(Clone, Copy, Debug)]
struct Edge {
    a: (f64, f64),
    t: (f64, f64),
    len: f64,
}

impl Edge {
    fn normal(&self) -> (f64, f64) {
        (self.t.1, -self.t.0)
    }
}

/// The three chamfered / ledged edges of the nominal trapezoid: the lower flank, the tip,
/// the upper flank (counter-clockwise).
fn edges(d: &DovetailDims) -> [Edge; 3] {
    let (c, s) = (d.angle.cos(), d.angle.sin());
    let (w2, tw2) = (d.neck / 2.0, d.tip_half());
    let fl = d.depth / c;
    [
        Edge {
            a: (0.0, -w2),
            t: (c, -s),
            len: fl,
        },
        Edge {
            a: (d.depth, -tw2),
            t: (0.0, 1.0),
            len: 2.0 * tw2,
        },
        Edge {
            a: (d.depth, tw2),
            t: (-c, -s),
            len: fl,
        },
    ]
}

/// The in-plane outward normals of the three edges (lower flank, tip, upper flank).
pub fn edge_normals(d: &DovetailDims) -> [[f64; 2]; 3] {
    let e = edges(d);
    [
        [e[0].normal().0, e[0].normal().1],
        [e[1].normal().0, e[1].normal().1],
        [e[2].normal().0, e[2].normal().1],
    ]
}

/// The tail's outline (counter-clockwise, `(x, y)`): the extension, the root fillets, the
/// flanks and the tip.
fn tail_outline(d: &DovetailDims) -> Vec<OPt> {
    let (c, s) = (d.angle.cos(), d.angle.sin());
    let (r, yc, tw2) = (d.root_r, d.root_half(), d.tip_half());
    let cl = (r, -yc);
    let cu = (r, yc);
    let t2l = (r * (1.0 + s), -(yc - r * c));
    let t2u = (r * (1.0 + s), yc - r * c);
    clean_outline(&[
        ((-d.ext, -yc), None),
        ((0.0, -yc), Some(arc_mid(cl, (0.0, -yc), t2l))),
        (t2l, None),
        ((d.depth, -tw2), None),
        ((d.depth, tw2), None),
        (t2u, Some(arc_mid(cu, t2u, (0.0, yc)))),
        ((0.0, yc), None),
        ((-d.ext, yc), None),
    ])
}

/// The socket's outline: the tail's grown by the fit (exact on the fillets and the seam
/// corners, mitred at the tip), reaching 1 mm back over the seam.
fn socket_outline(d: &DovetailDims) -> Vec<OPt> {
    let (c, s) = (d.angle.cos(), d.angle.sin());
    let (r, yc, f) = (d.root_r, d.root_half(), d.fit);
    let ytip = d.neck / 2.0 + (f + (d.depth + f) * s) / c;
    let cl = (r, -yc);
    let cu = (r, yc);
    let rr = r - f;
    let t2l = (r + rr * s, -(yc - rr * c));
    let t2u = (r + rr * s, yc - rr * c);
    let arc = |c0: (f64, f64), p: (f64, f64), q: (f64, f64)| {
        if rr > 1e-9 {
            Some(arc_mid(c0, p, q))
        } else {
            None
        }
    };
    clean_outline(&[
        ((-1.0, -(yc + f)), None),
        ((f, -(yc + f)), None),
        ((f, -yc), arc(cl, (f, -yc), t2l)),
        (t2l, None),
        ((d.depth + f, -ytip), None),
        ((d.depth + f, ytip), None),
        (t2u, arc(cu, t2u, (f, yc))),
        ((f, yc), None),
        ((f, yc + f), None),
        ((-1.0, yc + f), None),
    ])
}

/// A lap tail's outline (counter-clockwise): the back extension, the sharp neck corners,
/// the flanks and the tip.
fn lap_tail_outline(d: &DovetailDims) -> Vec<OPt> {
    let (w2, tw2) = (d.neck / 2.0, d.tip_half());
    clean_outline(&[
        ((-d.ext, -w2), None),
        ((0.0, -w2), None),
        ((d.depth, -tw2), None),
        ((d.depth, tw2), None),
        ((0.0, w2), None),
        ((-d.ext, w2), None),
    ])
}

/// A lap socket's outline: the tail's grown by the fit (the flanks and the tip offset, the
/// corners mitred), reaching 1 mm back over the seam at the mouth's width.
fn lap_socket_outline(d: &DovetailDims) -> Vec<OPt> {
    let (c, s, f) = (d.angle.cos(), d.angle.sin(), d.fit);
    let ym = d.neck / 2.0 + f / c;
    let ytip = d.neck / 2.0 + (f + (d.depth + f) * s) / c;
    clean_outline(&[
        ((-1.0, -ym), None),
        ((0.0, -ym), None),
        ((d.depth + f, -ytip), None),
        ((d.depth + f, ytip), None),
        ((0.0, ym), None),
        ((-1.0, ym), None),
    ])
}

/// Build both features as IR shapes in the builder frame. Returns `(tail, socket)`.
pub fn build(design: &mut Design, d: &DovetailDims, span: Span) -> (ShapeId, ShapeId) {
    let mut ir = crate::joint::Ir {
        design,
        span,
        axis: None,
    };
    if d.lap {
        // The tail: the layer-high trapezoid; the socket: its grown outline as a pocket from
        // the floor (z = 0, the lap plane) up through the layer's top.
        let tail = prism(&mut ir, &lap_tail_outline(d), 0.0, d.height);
        let socket = prism(&mut ir, &lap_socket_outline(d), 0.0, d.height + 1.0);
        return (tail, socket);
    }
    // A (u, z) triangle (u the outward distance from an edge) extruded along that edge,
    // reaching `reach` beyond both of its ends.
    let reach = d.depth + 2.0 * d.tip_half() + d.ext + 5.0;
    let (s, f) = (d.ledge, d.fit);
    let u_far = d.fillet_reach() / d.angle.cos() + 1.0;
    let es = edges(d);
    // The tail: the prism minus the 45° chamfer under every edge (z < u + s).
    let body = prism(&mut ir, &tail_outline(d), 0.0, d.height);
    let chamfer = [(-s - 1.0, -1.0), (u_far, -1.0), (u_far, s + u_far)];
    let cuts: Vec<ShapeId> = es
        .iter()
        .map(|e| along(&mut ir, e, &chamfer, reach))
        .collect();
    let cut_tool = ir.fuse(&cuts);
    let tail = ir.cut(body, cut_tool);
    // The socket: the grown prism through the plate minus the 45° ledge under every edge
    // (the material the chamfer lands on: z ≤ u + s, u ≤ fit).
    let void = prism(&mut ir, &socket_outline(d), -1.0, d.height + 1.0);
    let ledge = [(f, -1.0), (f, s + f), (-s - 1.0, -1.0)];
    let keeps: Vec<ShapeId> = es
        .iter()
        .map(|e| along(&mut ir, e, &ledge, reach))
        .collect();
    let keep = ir.fuse(&keeps);
    let socket = ir.cut(void, keep);
    (tail, socket)
}

/// An `(x, y)` outline extruded along `+z` from `z0` to `z1`.
fn prism(ir: &mut crate::joint::Ir<'_>, pts: &[OPt], z0: f64, z1: f64) -> ShapeId {
    let p = ir.outline(pts);
    let axis = ir.z_axis();
    let e = crate::geom_stub::extrude(ir.design, p, Quantity::mm(z1 - z0), axis, ir.span);
    if z0 == 0.0 {
        e
    } else {
        ir.mv(e, 0.0, 0.0, z0)
    }
}

/// A `(u, z)` triangle (`u` the outward distance from edge `e`) extruded along that edge,
/// `reach` beyond both of its ends.
fn along(ir: &mut crate::joint::Ir<'_>, e: &Edge, tri: &[(f64, f64)], reach: f64) -> ShapeId {
    // `extrude_x` runs a (y, z) profile along +x; turned by the edge's direction, its +y is
    // the edge's INWARD normal, so a point at outward distance u has y = −u.
    let prof: Vec<(f64, f64)> = tri.iter().map(|&(u, z)| (-u, z)).collect();
    let bar = ir.extrude_x(&prof, -reach, e.len + reach);
    let phi = e.t.1.atan2(e.t.0);
    let turned = if phi.abs() < 1e-15 {
        bar
    } else {
        ir.rot(bar, [0.0, 0.0, 1.0], phi)
    };
    ir.mv(turned, e.a.0, e.a.1, 0.0)
}

/// Trace a `joint()` operand back to a dovetail feature through `move` / `rotate` only:
/// `Some((dovetail, is_tail))`.
pub fn trace_feature(design: &Design, shape: ShapeId) -> Option<(usize, bool)> {
    if design.dovetails.is_empty() {
        return None;
    }
    let mut cur = shape;
    for _ in 0..=design.shapes.len() {
        for (k, d) in design.dovetails.iter().enumerate() {
            if d.tail == cur {
                return Some((k, true));
            }
            if d.socket == cur {
                return Some((k, false));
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

// ---------------------------------------------------------------------------
// Sites: where each `joint(socket, tail)` sits in the assembly
// ---------------------------------------------------------------------------

/// One `joint(socket, tail)` of a dovetail, resolved against the deliverable graph.
#[derive(Clone, Debug)]
pub struct DovetailSite {
    /// Index into [`Design::connectors`].
    pub connector: usize,
    /// Index into [`Design::dovetails`].
    pub dovetail: usize,
    /// The deliverable graph the connector was found in (index of the graphs passed).
    pub scope: usize,
    /// The socket half's member, if the connector is in a graph.
    pub socket_member: Option<usize>,
    /// The tail half's member.
    pub tail_member: Option<usize>,
    /// Display names `(socket half, tail half)`.
    pub names: (String, String),
    /// The socket half's resolved manufacturing.
    pub socket_mfg: PartManufacturing,
    /// The tail half's resolved manufacturing.
    pub tail_mfg: PartManufacturing,
    /// The builder frame in the socket half's own frame, if derivable.
    pub socket_frame: Option<Transform>,
    /// The builder frame in the tail half's own frame, if derivable.
    pub tail_frame: Option<Transform>,
    /// The `joint(...)` call.
    pub span: Span,
}

/// Every dovetail connector of the design, in connector order, resolved in the first of
/// `graphs` that holds it (a connector in none of them reads scope 0, no members).
pub fn sites_over(design: &Design, graphs: &[AssemblyGraph]) -> Vec<DovetailSite> {
    let resolver = design.manufacturing_resolver();
    let names: Vec<Vec<String>> = graphs
        .iter()
        .map(|g| crate::assembly::member_display_names(design, g))
        .collect();
    let mut out = Vec::new();
    for (ci, conn) in design.connectors.iter().enumerate() {
        let ConnectorKind::Dovetail { dovetail } = conn.kind else {
            continue;
        };
        let found = graphs
            .iter()
            .enumerate()
            .find_map(|(gi, g)| g.edges.iter().find(|e| e.connector == ci).map(|e| (gi, e)));
        let scope = found.map(|(gi, _)| gi).unwrap_or(0);
        let empty = AssemblyGraph::default();
        let graph = graphs.get(scope).unwrap_or(&empty);
        let (sm, tm) = match found {
            Some((_, e)) => (Some(e.a), Some(e.b)),
            None => (None, None),
        };
        let shape_of = |m: Option<usize>, iface: usize| -> ShapeId {
            m.and_then(|m| graph.parts.get(m).map(|p| p.shape))
                .or_else(|| design.interfaces.get(iface).map(|i| i.face.shape))
                .unwrap_or(ShapeId(0))
        };
        let (ss, ts) = (shape_of(sm, conn.a), shape_of(tm, conn.b));
        let no_names = Vec::new();
        let nm = names.get(scope).unwrap_or(&no_names);
        let name = |m: Option<usize>, fallback: &str| -> String {
            m.and_then(|m| nm.get(m).cloned())
                .unwrap_or_else(|| fallback.to_string())
        };
        let frame = |iface: usize, shape: ShapeId| {
            crate::assembly::interface_member_frame(design, iface, shape)
                .ok()
                .flatten()
        };
        out.push(DovetailSite {
            connector: ci,
            dovetail,
            scope,
            socket_member: sm,
            tail_member: tm,
            names: (name(sm, "the socket half"), name(tm, "the tail half")),
            socket_mfg: resolver.part(ss),
            tail_mfg: resolver.part(ts),
            socket_frame: frame(conn.a, ss),
            tail_frame: frame(conn.b, ts),
            span: conn.span,
        });
    }
    out
}

// ---------------------------------------------------------------------------
// The analytic proofs
// ---------------------------------------------------------------------------

/// The worst-case numbers of one dovetail site.
#[derive(Clone, Debug, PartialEq)]
pub struct DovetailNumbers {
    /// The tail half's size tolerance (± on a size).
    pub tm: f64,
    /// The socket half's size tolerance.
    pub tr: f64,
    /// The undercut per side at worst case: the tail's tip beyond the socket's narrowest
    /// section.
    pub undercut: f64,
    /// The retention margin it must reach (2 line widths).
    pub margin: f64,
    /// The tightest per-side gap.
    pub gap_min: f64,
    /// The loosest per-side gap.
    pub gap_max: f64,
    /// The running clearance the nominal fit may not exceed.
    pub running: f64,
    /// The chamfer's overlap on the ledge per side at worst case.
    pub stop: f64,
    /// The line width the stop must overlap by.
    pub line_width: f64,
    /// The worst-case pull-apart play (mm, across the seam before the flanks bear).
    pub pull_play: f64,
    /// The worst-case slide play along the seam (± mm).
    pub slide_play: f64,
    /// The worst-case twist play about the insertion axis (rad, one tail alone).
    pub twist_play: f64,
    /// The neck's tension capacity (N).
    pub neck: f64,
    /// The ears' shear capacity (N).
    pub ears: f64,
    /// The flanks' bearing capacity (N).
    pub bearing: f64,
    /// The governing capacity (N) and its mode.
    pub capacity: f64,
    pub mode: &'static str,
    /// The root fillet's stress concentration.
    pub kt: f64,
    /// Which material the strength read (`pla`, or the weakest filament).
    pub material: String,
}

/// The four analytic proofs of one site.
#[derive(Clone, Debug, PartialEq)]
pub struct AnalyticProof {
    pub retained: ProofLine,
    pub fit: ProofLine,
    pub strength: ProofLine,
    pub printable: ProofLine,
    pub numbers: DovetailNumbers,
}

impl AnalyticProof {
    /// The worst status of the four.
    pub fn status(&self) -> Status {
        [&self.retained, &self.fit, &self.strength, &self.printable]
            .iter()
            .fold(Status::Pass, |a, l| crate::joint::worst(a, l.status))
    }
}

fn fdm_of(m: &PartManufacturing, sizing: &FdmSettings) -> FdmSettings {
    m.fdm.unwrap_or(*sizing)
}

fn strength_of(m: &PartManufacturing) -> (StrengthProps, String) {
    match m.material {
        Some(mat) => (StrengthProps::of(mat), mat.ident.to_string()),
        None => (
            StrengthProps::weakest_filament(),
            "the weakest FDM filament (no material set)".to_string(),
        ),
    }
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn unit(v: [f64; 3]) -> [f64; 3] {
    let n = dot(v, v).sqrt();
    if n > 0.0 {
        [v[0] / n, v[1] / n, v[2] / n]
    } else {
        v
    }
}

/// Whether direction `d` (builder frame) lies in the layer plane of a part whose builder
/// frame is `frame` and whose build direction is `up`; unknown frame: `false` (the
/// across-layer strength, conservative).
fn in_layer(frame: Option<&Transform>, up: [f64; 3], d: [f64; 3]) -> bool {
    match frame {
        Some(f) => dot(unit(f.apply_dir(d)), unit(up)).abs() < 1e-6,
        None => false,
    }
}

/// The stress concentration at a tail's neck of width `w`: the root fillet's, or — a lap
/// tail's SHARP printed corner — the floor of the notch formula ([`LAP_KT_Q`]).
fn neck_kt(d: &DovetailDims, w: f64) -> f64 {
    if d.lap {
        stress_concentration(LAP_KT_Q * w, w)
    } else {
        stress_concentration(d.root_r, w)
    }
}

/// The design-level FDM settings the dovetail was sized with (the fallback of a part made
/// by no FDM process).
pub fn sizing_settings(design: &Design) -> FdmSettings {
    design
        .default_manufacturing()
        .fdm
        .unwrap_or_else(FdmSettings::defaults)
}

/// RUN the analytic proofs of one site (worst case, each part's resolved settings).
pub fn prove_analytic(design: &Design, spec: &DovetailSpec, site: &DovetailSite) -> AnalyticProof {
    let d = &spec.dims;
    let sizing = sizing_settings(design);
    let (fm, fr) = (
        fdm_of(&site.tail_mfg, &sizing),
        fdm_of(&site.socket_mfg, &sizing),
    );
    let (tm, tr) = (size_tol(&fm), size_tol(&fr));
    let (sn, cs, tn) = (d.angle.sin(), d.angle.cos(), d.angle.tan());
    let lw = fm.line_width.value.max(fr.line_width.value);
    let margin = 2.0 * lw;
    let half_sum = (tm + tr) / 2.0;
    // (1) the tip against the socket's narrowest section (where the root relief ends).
    let undercut = (d.depth - d.fillet_reach()) * tn - d.fit / cs - half_sum;
    // (2) the fit.
    let gap_min = d.fit - half_sum;
    let gap_max = d.fit + half_sum;
    let running = fm.running_clearance.value.min(fr.running_clearance.value);
    let stop = d.ledge - half_sum;
    let pull_play = gap_max / sn;
    let slide_play = gap_max / cs;
    let twist_play = (2.0 * gap_max / d.flank_len().max(1e-6)).atan();
    // (3) strength.
    let (sm, mat_m) = strength_of(&site.tail_mfg);
    let (sr, _) = strength_of(&site.socket_mfg);
    let up_m = site.tail_mfg.print_up;
    let up_r = site.socket_mfg.print_up;
    let pull_in_layer = in_layer(site.tail_frame.as_ref(), up_m, [1.0, 0.0, 0.0]);
    let s_neck = if pull_in_layer {
        sm.sigma_xy
    } else {
        sm.sigma_z
    };
    let hb = d.bearing_h();
    let a_neck = d.neck * hb;
    let kt = neck_kt(d, d.neck);
    let neck = LOCK_ALLOWABLE * s_neck * a_neck / kt;
    let ears = LOCK_ALLOWABLE * sm.tau * 2.0 * d.depth * hb;
    // The flank normals lie in the builder's x–y plane: in-layer for a part printed with
    // its builder z along print_up.
    let flat_m = site
        .tail_frame
        .as_ref()
        .is_some_and(|f| dot(unit(f.apply_dir([0.0, 0.0, 1.0])), unit(up_m)).abs() > 1.0 - 1e-6);
    let flat_r = site
        .socket_frame
        .as_ref()
        .is_some_and(|f| dot(unit(f.apply_dir([0.0, 0.0, 1.0])), unit(up_r)).abs() > 1.0 - 1e-6);
    let bear_s = (if flat_m { sm.sigma_xy } else { sm.sigma_z }).min(if flat_r {
        sr.sigma_xy
    } else {
        sr.sigma_z
    });
    let bearing = LOCK_ALLOWABLE * bear_s * 2.0 * d.flank_len() * hb * sn;
    let modes = [
        (
            neck,
            if d.lap {
                "the neck (tension, sharp-corner K_t)"
            } else {
                "the neck (tension, root fillet K_t)"
            },
        ),
        (ears, "the ears (shear)"),
        (bearing, "the flanks (bearing)"),
    ];
    let (capacity, mode) =
        modes
            .iter()
            .copied()
            .fold((f64::INFINITY, ""), |a, b| if b.0 < a.0 { b } else { a });
    let numbers = DovetailNumbers {
        tm,
        tr,
        undercut,
        margin,
        gap_min,
        gap_max,
        running,
        stop,
        line_width: lw,
        pull_play,
        slide_play,
        twist_play,
        neck,
        ears,
        bearing,
        capacity,
        mode,
        kt,
        material: mat_m,
    };
    let retained = if undercut >= margin - 1e-9 {
        ProofLine::pass(
            Some(undercut - margin),
            format!(
                "the tip overlaps the socket's narrowest section by {}mm per side at worst case \
                 (≥ {}mm margin): it cannot be pulled out across the seam",
                num(undercut),
                num(margin)
            ),
        )
    } else {
        ProofLine::fail(
            "E0795",
            Some(undercut - margin),
            format!(
                "the tail can be PULLED OUT across the seam: at worst case its tip overlaps the \
                 socket's narrowest section by only {}mm per side (tail −{}mm, socket +{}mm, fit \
                 {}mm), below the {}mm retention margin",
                num(undercut),
                num(tm),
                num(tr),
                num(d.fit),
                num(margin)
            ),
            format!(
                "make the tail deeper (≥ {}mm at this angle) or the flank angle steeper",
                num(d.fillet_reach() + (margin + d.fit / cs + half_sum) / tn)
            ),
        )
    };
    let fit = if gap_min < MIN_GAP_MM - 1e-9 {
        ProofLine::fail(
            "E0796",
            Some(gap_min - MIN_GAP_MM),
            format!(
                "the fit JAMS: at worst case (tail +{}mm, socket −{}mm) a {}mm fit leaves {}mm \
                 per side, below the {}mm a printed sliding fit needs",
                num(tm),
                num(tr),
                num(d.fit),
                num(gap_min),
                num(MIN_GAP_MM)
            ),
            format!(
                "use a fit of at least {}mm per side (or leave it out: it is derived from the \
                 process tolerance)",
                num(half_sum + MIN_GAP_MM)
            ),
        )
    } else if d.fit > running + 1e-9 {
        ProofLine::fail(
            "E0796",
            Some(running - d.fit),
            format!(
                "the fit is TOO LOOSE: {}mm per side is more than the process' running \
                 clearance {}mm (its own sliding fit); at worst case {}mm per side, the halves \
                 rattle {}mm apart and ±{}mm along the seam",
                num(d.fit),
                num(running),
                num(gap_max),
                num(pull_play),
                num(slide_play)
            ),
            if half_sum + MIN_GAP_MM <= running + 1e-9 {
                format!(
                    "use a fit between {}mm and {}mm per side (or leave it out)",
                    num(half_sum + MIN_GAP_MM),
                    num(running)
                )
            } else {
                format!(
                    "the process cannot make this sliding fit: its tolerance needs {}mm per side, \
                     more than its running clearance {}mm — tighten `xy_tolerance` / \
                     `z_tolerance` or raise `running_clearance`",
                    num(half_sum + MIN_GAP_MM),
                    num(running)
                )
            },
        )
    } else if !d.lap && stop < lw - 1e-9 {
        ProofLine::fail(
            "E0796",
            Some(stop - lw),
            format!(
                "the tail can DROP PAST its stop: at worst case its chamfer overlaps the {}mm \
                 ledge by {}mm per side, less than a line width ({}mm)",
                num(d.ledge),
                num(stop),
                num(lw)
            ),
            "print both halves at the tolerance the dovetail was sized for (or size it with \
             that process: `process fdm { … }` before `dovetail_joint`)"
                .to_string(),
        )
    } else {
        let seat = if d.lap {
            "seats on its floor, the lap plane (the stop is the lap face)".to_string()
        } else {
            format!(
                "seats on its 45° ledge ({}mm overlap ≥ a line width)",
                num(stop)
            )
        };
        ProofLine::pass(
            Some(gap_min - MIN_GAP_MM),
            format!(
                "sliding fit {}mm per side: {}–{}mm at worst case (≥ {}mm, nominal ≤ running \
                 clearance {}mm); {seat}; play before the screws: {}mm apart, ±{}mm along the \
                 seam, ±{}° twist",
                num(d.fit),
                num(gap_min),
                num(gap_max),
                num(MIN_GAP_MM),
                num(running),
                num(pull_play),
                num(slide_play),
                num(twist_play.to_degrees())
            ),
        )
    };
    let need = LOCK_STRENGTH_SF * spec.hold;
    let default_note = if spec.hold_set {
        ""
    } else {
        " (default, not derived from loads)"
    };
    let corner = if d.lap { " (sharp corner)" } else { "" };
    let strength = if capacity >= need - 1e-9 {
        ProofLine::pass(
            Some(capacity - need),
            format!(
                "carries the pull-apart {}N{default_note}: capacity {}N ≥ {} × {}N ({}, {}; \
                 neck {}N with K_t {}{corner}, ears {}N, flanks {}N; safety factor {} on the \
                 tabulated strength)",
                num(spec.hold),
                num(capacity),
                num(LOCK_STRENGTH_SF),
                num(spec.hold),
                mode,
                numbers.material,
                num(neck),
                num(kt),
                num(ears),
                num(bearing),
                num(capacity / LOCK_ALLOWABLE / spec.hold)
            ),
        )
    } else {
        ProofLine::fail(
            "E0797",
            Some(capacity - need),
            format!(
                "the tail is TOO WEAK for the pull-apart {}N{default_note}: {} carries only {}N \
                 < {} × {}N (70 % of {}'s tabulated strength; neck {}N with K_t {}, ears {}N, \
                 flanks {}N)",
                num(spec.hold),
                mode,
                num(capacity),
                num(LOCK_STRENGTH_SF),
                num(spec.hold),
                numbers.material,
                num(neck),
                num(kt),
                num(ears),
                num(bearing)
            ),
            {
                // The neck width whose tension capacity (its K_t grows with it) carries the
                // load: a bounded bisection (the capacity rises with the width).
                let cap = |w: f64| LOCK_ALLOWABLE * s_neck * w * hb / neck_kt(d, w);
                let (mut lo, mut hi) = (d.neck, (d.neck * 4.0).max(10.0));
                for _ in 0..8 {
                    if cap(hi) >= need {
                        break;
                    }
                    hi *= 4.0;
                }
                for _ in 0..60 {
                    let mid = 0.5 * (lo + hi);
                    if cap(mid) >= need {
                        hi = mid;
                    } else {
                        lo = mid;
                    }
                }
                let neck_hint = if neck < need && cap(hi) >= need {
                    format!("widen the neck to ≥ {}mm, ", num(hi))
                } else {
                    String::new()
                };
                format!(
                    "{neck_hint}make the plate taller, use more tails (each carries its own \
                     `hold`) or a stronger material"
                )
            },
        )
    };
    let printable = printable_analytic(spec, site);
    AnalyticProof {
        retained,
        fit,
        strength,
        printable,
        numbers,
    }
}

/// One face of a feature: its outward normal (builder frame), what it is, and — for a
/// flat face — its height `z` in the builder frame.
struct Face {
    normal: [f64; 3],
    what: &'static str,
    flat_z: Option<f64>,
}

/// The faces of the tail (`is_tail`) or of the socket half round the socket.
fn faces(d: &DovetailDims, is_tail: bool) -> Vec<Face> {
    let h = std::f64::consts::FRAC_1_SQRT_2;
    let names = ["a flank", "the tip", "a flank"];
    let mut out = Vec::new();
    if d.lap {
        // The lap variant: vertical walls, the tail's flat bottom and top, the socket's
        // flat floor (the lap plane, looking up into the pocket).
        for (k, n) in edge_normals(d).iter().enumerate() {
            let sign = if is_tail { 1.0 } else { -1.0 };
            out.push(Face {
                normal: [sign * n[0], sign * n[1], 0.0],
                what: if is_tail { names[k] } else { "a socket wall" },
                flat_z: None,
            });
        }
        if is_tail {
            out.push(Face {
                normal: [0.0, 0.0, -1.0],
                what: "the tail's lap face",
                flat_z: Some(0.0),
            });
            out.push(Face {
                normal: [0.0, 0.0, 1.0],
                what: "the tail's outer face",
                flat_z: Some(d.height),
            });
        } else {
            out.push(Face {
                normal: [0.0, 0.0, 1.0],
                what: "the socket's lap face",
                flat_z: Some(0.0),
            });
        }
        return out;
    }
    for (k, n) in edge_normals(d).iter().enumerate() {
        let (nx, ny) = (n[0], n[1]);
        if is_tail {
            out.push(Face {
                normal: [nx, ny, 0.0],
                what: names[k],
                flat_z: None,
            });
            out.push(Face {
                normal: [nx * h, ny * h, -h],
                what: "the 45° chamfer under the tail",
                flat_z: None,
            });
        } else {
            out.push(Face {
                normal: [-nx, -ny, 0.0],
                what: "a socket wall",
                flat_z: None,
            });
            out.push(Face {
                normal: [-nx * h, -ny * h, h],
                what: "the 45° stop ledge",
                flat_z: None,
            });
        }
    }
    if is_tail {
        out.push(Face {
            normal: [0.0, 0.0, -1.0],
            what: "the tail's flat bottom",
            flat_z: Some(0.0),
        });
        out.push(Face {
            normal: [0.0, 0.0, 1.0],
            what: "the tail's flat top",
            flat_z: Some(d.height),
        });
    }
    out
}

/// The process' overhang limit for a part (rad), `None` when it is not printed.
fn overhang_limit(m: &PartManufacturing) -> Option<f64> {
    match m.process {
        Some(p) => p.params().get("max_overhang").map(|q| q.value),
        // No process named: the dovetail was sized for FDM.
        None => crate::process::BuiltinProcess::Fdm
            .params()
            .get("max_overhang")
            .map(|q| q.value),
    }
}

/// The flat faces of one part that look straight DOWN in its print orientation (they must
/// lie on the bed): `(z in the builder frame, what)`.
fn bed_faces(
    d: &DovetailDims,
    is_tail: bool,
    frame: &Transform,
    up: [f64; 3],
) -> Vec<(f64, &'static str)> {
    faces(d, is_tail)
        .into_iter()
        .filter_map(|f| {
            let down = -dot(unit(frame.apply_dir(f.normal)), unit(up));
            (down > 1.0 - 1e-6)
                .then_some(f.flat_z.map(|z| (z, f.what)))
                .flatten()
        })
        .collect()
}

/// Proof 4, analytic: no face of either feature overhangs beyond its part's process limit;
/// a flat face looking down is claimed on the bed (`datum assembly` measures it).
fn printable_analytic(spec: &DovetailSpec, site: &DovetailSite) -> ProofLine {
    let d = &spec.dims;
    let mut notes = Vec::new();
    let mut bed = Vec::new();
    for (is_tail, mfg, frame, who) in [
        (
            true,
            &site.tail_mfg,
            site.tail_frame.as_ref(),
            &site.names.1,
        ),
        (
            false,
            &site.socket_mfg,
            site.socket_frame.as_ref(),
            &site.names.0,
        ),
    ] {
        let Some(limit) = overhang_limit(mfg) else {
            notes.push(format!("`{who}` is not printed"));
            continue;
        };
        let Some(frame) = frame else {
            return ProofLine::indeterminate(
                format!("the dovetail's frame in `{who}` could not be derived"),
                "place the feature with `move` / `rotate` only, inside the part it is fused \
                 into / cut from"
                    .to_string(),
            );
        };
        let up = unit(mfg.print_up);
        for f in faces(d, is_tail) {
            let down = -dot(unit(frame.apply_dir(f.normal)), up);
            if down <= 1e-9 {
                continue;
            }
            if down > 1.0 - 1e-6 && f.flat_z.is_some() {
                bed.push(format!("{} of `{who}`", f.what));
                continue;
            }
            let over = down.clamp(-1.0, 1.0).asin();
            if over > limit + 1e-9 {
                return ProofLine::fail(
                    "E0798",
                    Some(limit - over),
                    format!(
                        "`{who}` does not print in its stated orientation (print_up ({}, {}, {})): \
                         {} overhangs {}° from vertical, beyond the process' {}°",
                        num(mfg.print_up[0]),
                        num(mfg.print_up[1]),
                        num(mfg.print_up[2]),
                        f.what,
                        num(over.to_degrees()),
                        num(limit.to_degrees())
                    ),
                    "print both halves with the dovetail's +z (the plate's normal) along \
                     `print_up` (either way up), or rotate the features so they are"
                        .to_string(),
                );
            }
        }
        notes.push(format!(
            "`{who}`: every face within {}° of vertical",
            num(limit.to_degrees())
        ));
    }
    let bed_note = if bed.is_empty() {
        String::new()
    } else if spec.supported {
        format!(
            "; on the bed or ON SUPPORT (`supported`; measured by `datum assembly`): {}",
            bed.join(", ")
        )
    } else {
        format!(
            "; on the bed (measured by `datum assembly`): {}",
            bed.join(", ")
        )
    };
    ProofLine::pass(None, format!("{}{bed_note}", notes.join("; ")))
}

/// The check-phase diagnostics of every dovetail: each failed analytic proof (its E-code at
/// the `joint(...)` call, the builder labelled), `W0787` for a proof on the default hold,
/// `W0788` for a dovetail never joined.
pub fn analytic_diagnostics(design: &Design, graphs: &[AssemblyGraph]) -> Vec<Diagnostic> {
    let mut out = Vec::new();
    if design.dovetails.is_empty() {
        return out;
    }
    let sites = sites_over(design, graphs);
    for (k, spec) in design.dovetails.iter().enumerate() {
        if !sites.iter().any(|s| s.dovetail == k) {
            out.push(
                Diagnostic::warning(
                    "this dovetail is never joined: pass its placed features to \
                     `joint(socket, tail)` — none of its proofs run",
                    spec.span,
                )
                .with_code("W0788"),
            );
        } else if !spec.hold_set {
            out.push(
                Diagnostic::warning(
                    format!(
                        "the dovetail's strength is proven for the default pull-apart force \
                         {}N, which is not derived from any load: pass the real one \
                         (`dovetail_joint(neck, depth, height, angle, hold)`)",
                        num(DEFAULT_HOLD_N)
                    ),
                    spec.span,
                )
                .with_code("W0787"),
            );
        }
    }
    for site in &sites {
        let Some(spec) = design.dovetails.get(site.dovetail) else {
            continue;
        };
        if site.socket_member.is_none()
            || site.tail_member.is_none()
            || site.socket_member == site.tail_member
        {
            out.push(
                Diagnostic::error(
                    "this dovetail joins nothing: its placed `d.socket` must be cut from one \
                     part and its placed `d.tail` fused into ANOTHER, both members of one \
                     emitted assembly",
                    site.span,
                )
                .with_code("E0794")
                .with_label(Label::new(spec.span, "the dovetail")),
            );
            continue;
        }
        let p = prove_analytic(design, spec, site);
        for line in [&p.retained, &p.fit, &p.strength, &p.printable] {
            if line.status == Status::Fail {
                out.push(
                    Diagnostic::error(format!("{} — {}", line.detail, line.fix), site.span)
                        .with_code(line.code)
                        .with_label(Label::new(spec.span, "the dovetail")),
                );
            }
        }
    }
    out
}

// ---------------------------------------------------------------------------
// The kernel proofs (`datum assembly`)
// ---------------------------------------------------------------------------

/// The measured proofs of one site.
#[derive(Clone, Debug, PartialEq)]
pub struct KernelProof {
    /// The tail is in its part and attached to it (one piece, fused over at least its neck
    /// section), nothing of the socket half in the socket (`E0799`).
    pub intact: ProofLine,
    /// Pulled apart past its play, the tail meets the socket half (`E0795`).
    pub pulled: ProofLine,
    /// Seated it clears; lifted off the ledge and pushed sideways it clears; pushed past
    /// its seat it meets the ledge (`E0796`).
    pub fit: ProofLine,
    /// The flat faces claimed on the bed are (`E0798`).
    pub bed: ProofLine,
}

impl KernelProof {
    fn all(line: ProofLine) -> KernelProof {
        KernelProof {
            intact: line.clone(),
            pulled: line.clone(),
            fit: line.clone(),
            bed: line,
        }
    }
    /// The worst status of the four.
    pub fn status(&self) -> Status {
        [&self.intact, &self.pulled, &self.fit, &self.bed]
            .iter()
            .fold(Status::Pass, |a, l| crate::joint::worst(a, l.status))
    }
}

/// One dovetail's analytic and measured proofs.
#[derive(Clone, Debug)]
pub struct DovetailRow {
    pub site: DovetailSite,
    pub label: String,
    pub analytic: AnalyticProof,
    pub kernel: KernelProof,
}

/// Every dovetail of one deliverable.
#[derive(Clone, Debug, Default)]
pub struct DovetailReport {
    pub rows: Vec<DovetailRow>,
}

impl DovetailReport {
    pub fn is_empty(&self) -> bool {
        self.rows.is_empty()
    }
    /// The worst status over every proof.
    pub fn status(&self) -> Status {
        self.rows.iter().fold(Status::Pass, |a, r| {
            crate::joint::worst(
                crate::joint::worst(a, r.analytic.status()),
                r.kernel.status(),
            )
        })
    }
    /// The proof table.
    pub fn render_table(&self) -> String {
        let mut out = String::new();
        for (i, r) in self.rows.iter().enumerate() {
            out.push_str(&format!(
                "dovetail #{} {} — `{}` into `{}`:\n",
                i + 1,
                r.label,
                r.site.names.1,
                r.site.names.0
            ));
            let lines = [
                ("retained", &r.analytic.retained),
                ("  measured", &r.kernel.pulled),
                ("fit", &r.analytic.fit),
                ("  measured", &r.kernel.fit),
                ("strength", &r.analytic.strength),
                ("printable", &r.analytic.printable),
                ("  measured", &r.kernel.bed),
                ("intact", &r.kernel.intact),
            ];
            for (name, l) in lines {
                let code = if l.status == Status::Fail && !l.code.is_empty() {
                    format!(" [{}]", l.code)
                } else {
                    String::new()
                };
                out.push_str(&format!(
                    "  {name:<10} {}{code}: {}\n",
                    l.status.tag(),
                    l.detail
                ));
            }
        }
        out
    }
    /// The KERNEL proofs' failures and undecided ones as diagnostics (the analytic ones
    /// are `datum check`'s).
    pub fn kernel_diagnostics(&self, design: &Design) -> Vec<Diagnostic> {
        let mut out = Vec::new();
        for r in &self.rows {
            let builder = design.dovetails.get(r.site.dovetail).map(|s| s.span);
            for l in [
                &r.kernel.intact,
                &r.kernel.pulled,
                &r.kernel.fit,
                &r.kernel.bed,
            ] {
                let d = match l.status {
                    Status::Fail => {
                        Diagnostic::error(format!("{} — {}", l.detail, l.fix), r.site.span)
                            .with_code(l.code)
                    }
                    Status::Indeterminate => Diagnostic::warning(
                        format!("dovetail proof not decided: {}", l.detail),
                        r.site.span,
                    )
                    .with_code("W0789"),
                    Status::Pass => continue,
                };
                out.push(match builder {
                    Some(b) => d.with_label(Label::new(b, "the dovetail")),
                    None => d,
                });
            }
        }
        out
    }
}

/// How [`report_with`] makes the kernel measurements of the dovetails' proofs. The report is
/// the same either way, bit for bit: every measurement is a pure function of the shapes it
/// reads.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Measuring {
    /// Every site's common volumes at once ([`GeometryBackend::pair_queries`]:
    /// independent queries, answered in order, each exactly as the serial call answers it —
    /// a backend may run them concurrently), and each half's own measurements (its volume,
    /// face area and pieces of material, its lowest point along `print_up`) made once per
    /// report however many tails and sockets it carries. What [`report`] runs.
    #[default]
    Batched,
    /// Every measurement made one by one where its proof reads it, site after site, nothing
    /// kept between sites: the reference [`Measuring::Batched`] is tested against.
    Serial,
}

/// RUN every dovetail's analytic and kernel proofs in ONE deliverable: `design` scoped to
/// it, `graph` its graph, `solved` its solve. With the dependency-free stub every
/// measurement is INDETERMINATE — never a pass.
pub fn report(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    backend: &mut impl GeometryBackend,
) -> DovetailReport {
    report_with(design, graph, solved, backend, Measuring::Batched)
}

/// [`report`] with an explicit [`Measuring`]: [`Measuring::Batched`] (the default) or
/// [`Measuring::Serial`] (the reference).
pub fn report_with(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    backend: &mut impl GeometryBackend,
    measuring: Measuring,
) -> DovetailReport {
    let sites: Vec<DovetailSite> = sites_over(design, std::slice::from_ref(graph))
        .into_iter()
        .filter(|s| {
            s.tail_member.is_some() && s.socket_member.is_some() && s.tail_member != s.socket_member
        })
        .collect();
    if sites.is_empty() {
        return DovetailReport::default();
    }
    let t_step = crate::profile::Stamp::now();
    let lowered = crate::geom::lower_with_placements_with_warnings(design, backend);
    crate::ride_assembly::note("  dovetails: the geometry", t_step);
    let batched = measuring == Measuring::Batched;
    let mut parts = PartMeasures::new(batched);
    // Every site's analytic proof and what its kernel proofs measure, in site order (the
    // reference measures and finishes each site before it plans the next).
    let t_step = crate::profile::Stamp::now();
    let mut planned = Vec::with_capacity(sites.len());
    for site in sites {
        let Some(spec) = design.dovetails.get(site.dovetail) else {
            continue;
        };
        let analytic = prove_analytic(design, spec, &site);
        let plan = match &lowered {
            Ok(l) => match plan_kernel(
                design,
                graph,
                solved,
                backend,
                &l.placements,
                spec,
                &site,
                &analytic,
            ) {
                Planned::Measure(plan) if !batched => {
                    let measured = measure_sites(backend, &[&plan], &mut parts)
                        .into_iter()
                        .next()
                        .unwrap_or(SiteMeasures {
                            volumes: [None; OVERLAPS],
                            rest: None,
                        });
                    Planned::Done(Box::new(finish_kernel(
                        design, graph, backend, spec, &site, &analytic, &plan, measured, &mut parts,
                    )))
                }
                plan => plan,
            },
            Err(diags) => Planned::Done(Box::new(KernelProof::all(ProofLine::indeterminate(
                format!(
                    "the assembly could not be built: {}",
                    diags
                        .first()
                        .map(|d| d.message.as_str())
                        .unwrap_or("unknown")
                ),
                String::new(),
            )))),
        };
        planned.push((site, spec, analytic, plan));
    }
    // The common volumes and cuts of every site left to measure, all at once.
    let to_measure: Vec<&KernelPlan> = planned
        .iter()
        .filter_map(|(_, _, _, p)| match p {
            Planned::Measure(plan) => Some(&**plan),
            Planned::Done(_) => None,
        })
        .collect();
    crate::ride_assembly::note(
        &format!("  dovetails: {} sites planned", planned.len()),
        t_step,
    );
    let t_step = crate::profile::Stamp::now();
    let measured = measure_sites(backend, &to_measure, &mut parts);
    if !to_measure.is_empty() {
        crate::ride_assembly::note(
            &format!(
                "  dovetails: {} sites' common volumes, cuts and measures at once",
                to_measure.len()
            ),
            t_step,
        );
    }
    let mut measured = measured.into_iter();
    let t_step = crate::profile::Stamp::now();
    let mut rows = Vec::with_capacity(planned.len());
    for (site, spec, analytic, plan) in planned {
        let kernel = match plan {
            Planned::Done(kernel) => *kernel,
            Planned::Measure(plan) => {
                let site_measures = measured.next().unwrap_or(SiteMeasures {
                    volumes: [None; OVERLAPS],
                    rest: None,
                });
                finish_kernel(
                    design,
                    graph,
                    backend,
                    spec,
                    &site,
                    &analytic,
                    &plan,
                    site_measures,
                    &mut parts,
                )
            }
        };
        let d = &spec.dims;
        rows.push(DovetailRow {
            label: format!(
                "{}{}mm neck × {}mm deep × {}mm, {}°, fit {}mm",
                if d.lap { "lap, " } else { "" },
                num(d.neck),
                num(d.depth),
                num(d.height),
                num(d.angle.to_degrees()),
                num(d.fit)
            ),
            site,
            analytic,
            kernel,
        });
    }
    crate::ride_assembly::note("  dovetails: the proofs finished", t_step);
    DovetailReport { rows }
}

/// Each half's OWN measurements, kept for the report when `keep` (the batched report): its
/// volume, face area and pieces of material (keyed by its placed handle, alive for the whole
/// report — a placed tail's volume and area are kept the same way), and its tight box built
/// on its own (keyed by its shape). A half carrying several tails and sockets is measured
/// once. Every entry is a pure function of what it is keyed by — the same shape measured
/// again gives the same value (or the same error) — so a kept value is the one a new
/// measurement would give, whether it was measured on its own or in a batch
/// ([`GeometryBackend::shape_measures`]). Without `keep` every call measures.
struct PartMeasures {
    keep: bool,
    volume: BTreeMap<Handle, GeometryResult<f64>>,
    area: BTreeMap<Handle, GeometryResult<f64>>,
    pieces: BTreeMap<Handle, GeometryResult<usize>>,
    bed_box: BTreeMap<ShapeId, Option<BBox>>,
}

impl PartMeasures {
    fn new(keep: bool) -> Self {
        PartMeasures {
            keep,
            volume: BTreeMap::new(),
            area: BTreeMap::new(),
            pieces: BTreeMap::new(),
            bed_box: BTreeMap::new(),
        }
    }

    /// [`GeometryBackend::volume`] of the half `h`.
    fn volume(&mut self, backend: &mut impl GeometryBackend, h: Handle) -> GeometryResult<f64> {
        if !self.keep {
            return backend.volume(h);
        }
        self.volume
            .entry(h)
            .or_insert_with(|| backend.volume(h))
            .clone()
    }

    /// [`GeometryBackend::surface_area`] of the half `h`.
    fn area(&mut self, backend: &mut impl GeometryBackend, h: Handle) -> GeometryResult<f64> {
        if !self.keep {
            return backend.surface_area(h);
        }
        self.area
            .entry(h)
            .or_insert_with(|| backend.surface_area(h))
            .clone()
    }

    /// [`GeometryBackend::connected_pieces`] of the half `h`.
    fn pieces(&mut self, backend: &mut impl GeometryBackend, h: Handle) -> GeometryResult<usize> {
        if !self.keep {
            return backend.connected_pieces(h);
        }
        self.pieces
            .entry(h)
            .or_insert_with(|| backend.connected_pieces(h))
            .clone()
    }

    /// The TIGHT box of the half `shape` built on its own (unplaced), `None` when it cannot
    /// be built or measured — [`bed_proof`]'s bed.
    fn bed_box(
        &mut self,
        design: &Design,
        backend: &mut impl GeometryBackend,
        shape: ShapeId,
        up: [f64; 3],
    ) -> Option<BBox> {
        let mut measure = || {
            let (mut h, _) = crate::geom::lower_shape_to(design, backend, shape).ok()?;
            if let Some((axis, angle)) = crate::process::print_rotation(up) {
                h = backend.rotate(h, axis[0], axis[1], axis[2], angle).ok()?;
            }
            backend.measure_bbox_tight(h).ok()
        };
        if !self.keep {
            return measure();
        }
        *self.bed_box.entry(shape).or_insert_with(measure)
    }
}

/// The common volumes of a site's kernel proofs, by their index in
/// [`KernelPlan::overlaps`]: the tail with its own half (`INSIDE`), the socket cutter with the
/// socket half (`LEFT_IN_SOCKET`), and the tail against the socket half pulled apart across
/// the seam, seated, lifted and slid either way along the seam, pushed past its seat.
const INSIDE: usize = 0;
const LEFT_IN_SOCKET: usize = 1;
const PULLED: usize = 2;
const SEATED: usize = 3;
const SLID_LEFT: usize = 4;
const SLID_RIGHT: usize = 5;
const PUSHED: usize = 6;
const OVERLAPS: usize = 7;

/// What one site's kernel proofs measure ([`plan_kernel`]).
struct KernelPlan {
    tm: usize,
    sm: usize,
    tail: Handle,
    tail_part: Handle,
    /// How far the tail is pulled apart across the seam (mm).
    delta: f64,
    /// How far the tail is pushed past its seat (mm), and what stops it there.
    push_by: f64,
    stop_what: &'static str,
    /// The operands of each common volume (by the indices above); `None` when the tail
    /// could not be moved there (that measurement fails).
    overlaps: [Option<(Handle, Handle)>; OVERLAPS],
}

/// A site's kernel proofs: decided without measuring (a half or a feature could not be
/// built), or what they measure.
enum Planned {
    Done(Box<KernelProof>),
    Measure(Box<KernelPlan>),
}

/// `h` moved by `shift` (itself for no shift), `None` when the kernel cannot move it.
fn moved(backend: &mut impl GeometryBackend, h: Handle, shift: [f64; 3]) -> Option<Handle> {
    if shift == [0.0; 3] {
        Some(h)
    } else {
        backend.translate(h, shift[0], shift[1], shift[2]).ok()
    }
}

/// A site's kernel measurements made before its proofs are decided ([`finish_kernel`]).
struct SiteMeasures {
    /// The common volumes, by the indices of [`KernelPlan::overlaps`]; `None`: not measured.
    volumes: [Option<f64>; OVERLAPS],
    /// What cutting the tail from its half leaves of the half, measured ([`tail_attached`]
    /// reads it): `None` when the proof makes that cut itself, where it reads it.
    rest: Option<GeometryResult<VolumeArea>>,
}

/// The measurements of every plan, in plan order, each common volume `None` when the kernel
/// could not measure it: all at once for the batched report (`parts.keep`) — the common
/// volumes through [`GeometryBackend::pair_queries`], the halves left by cutting each tail
/// from its own through [`GeometryBackend::cut_measures`], and the volume and face area of
/// every tail and of every half a tail is cut from through
/// [`GeometryBackend::shape_measures`] (kept in `parts`) — else one
/// [`GeometryBackend::common_volume`] after the other (and nothing else: the proofs measure
/// it). The same values either way (`pair_queries` answers each query exactly as that call,
/// `cut_measures` each pair exactly as [`crate::geom::cut_measure_serial`], which is what
/// the proof calls, `shape_measures` each shape exactly as `volume` and `surface_area`).
fn measure_sites(
    backend: &mut impl GeometryBackend,
    plans: &[&KernelPlan],
    parts: &mut PartMeasures,
) -> Vec<SiteMeasures> {
    let mut out: Vec<SiteMeasures> = plans
        .iter()
        .map(|_| SiteMeasures {
            volumes: [None; OVERLAPS],
            rest: None,
        })
        .collect();
    if !parts.keep {
        for (row, plan) in out.iter_mut().zip(plans) {
            for (slot, operands) in row.volumes.iter_mut().zip(&plan.overlaps) {
                *slot = operands.and_then(|(a, b)| backend.common_volume(a, b).ok());
            }
        }
        return out;
    }
    let mut queries = Vec::new();
    let mut slots = Vec::new();
    for (p, plan) in plans.iter().enumerate() {
        for (k, operands) in plan.overlaps.iter().enumerate() {
            if let Some((a, b)) = *operands {
                queries.push(PairQuery {
                    a,
                    a_at: None,
                    b,
                    b_at: None,
                    measure: PairMeasure::CommonVolume,
                });
                slots.push((p, k));
            }
        }
    }
    if !queries.is_empty() {
        let answers = backend.pair_queries(&queries);
        for ((p, k), answer) in slots.into_iter().zip(answers) {
            out[p].volumes[k] = answer.first.ok();
        }
    }
    // Every site's cut, whether or not its proof comes to read it (a tail found not to lie in
    // its half never does): a pure measurement, made for nothing at worst.
    let cuts: Vec<(Handle, Handle)> = plans.iter().map(|p| (p.tail_part, p.tail)).collect();
    for (row, rest) in out.iter_mut().zip(backend.cut_measures(&cuts)) {
        row.rest = Some(rest);
    }
    // Every half a tail is cut from and every tail, once each (in first-seen order), unless
    // already kept.
    let mut seen = BTreeSet::new();
    let shapes: Vec<Handle> = plans
        .iter()
        .flat_map(|p| [p.tail_part, p.tail])
        .filter(|h| {
            seen.insert(*h) && !(parts.volume.contains_key(h) && parts.area.contains_key(h))
        })
        .collect();
    for (h, m) in shapes.iter().zip(backend.shape_measures(&shapes)) {
        parts.volume.insert(*h, m.volume);
        parts.area.insert(*h, m.area);
    }
    out
}

/// THE TAIL'S ATTACHMENT to its half, measured (part of `intact`, `E0799`), once the tail is
/// proven to lie in its part. Containment alone proves nothing: a tail fused into its half
/// across a gap is still wholly material of the half (the kernel keeps the separate solids as
/// one compound) — and printed it falls off. Attached means all three:
///  1. the tail shares a FACE with the rest of its part: the contact area
///     `(A(tail) + A(rest) − A(part)) / 2` (exact face areas, `rest = part \ tail` — the
///     retained joints' attachment measure) is not zero;
///  2. the part is ONE piece of material
///     ([`crate::geom::GeometryBackend::connected_pieces`]): the piece the tail sits on is the
///     half's body, not a stray piece it happens to touch;
///  3. that contact is at least the tail's NECK SECTION `neck × (height − ledge)` — the section
///     the strength proof loads; across less the tail breaks off its root before its neck
///     carries `hold`.
///
/// `Ok(Ok(how))` attached, `Ok(Err(line))` the FAIL, `Err(why)` not measured — INDETERMINATE,
/// never a pass. `measured`: the rest of the part (`cut(part, tail)`) measured ahead
/// ([`GeometryBackend::cut_measures`]), or `None` to measure it here
/// ([`crate::geom::cut_measure_serial`]); no kernel shape made here outlives the call.
#[allow(clippy::too_many_arguments)]
fn tail_attached(
    backend: &mut impl GeometryBackend,
    tail: Handle,
    part: Handle,
    inside: f64,
    d: &DovetailDims,
    who: &str,
    measured: Option<GeometryResult<VolumeArea>>,
    parts: &mut PartMeasures,
) -> Result<Result<String, ProofLine>, String> {
    let need = d.neck * d.bearing_h();
    let mark = backend.arena_mark();
    let res = (|| -> Result<Result<String, ProofLine>, String> {
        let e = |e: crate::geom::GeometryError| e.to_string();
        let vp = parts.volume(backend, part).map_err(e)?;
        // The rest of the part: an empty difference may surface as a kernel error — the part
        // is then the tail alone, which only the volumes may say.
        let measured =
            measured.unwrap_or_else(|| crate::geom::cut_measure_serial(backend, part, tail));
        // The rest and the tail's share (`inside`) must add up to the part, or the cut is not
        // trusted: a boolean that kept or dropped the tail is off by its volume.
        let adds_up = |vr: f64, vp: f64| {
            (vr + inside - vp).abs() <= CLEAR_MM3.max(1e-3 * inside).max(1e-6 * vp)
        };
        let trusted =
            matches!(&measured, Ok(VolumeArea { volume: Ok(vr), .. }) if adds_up(*vr, vp));
        // The kernel can fail on a large part, or cut it wrong, far from the tail. Clip the
        // part around the whole tail and repeat the same checks locally.
        // The clip faces are disjoint from the tail and cancel from the
        // area difference. Always count pieces on the complete part.
        let (region, vp, measured) = match measured {
            _ if !trusted && vp - inside > CLEAR_MM3 => {
                let b = backend.measure_bbox(tail).map_err(e)?;
                let [x, y, z] = b.min;
                let [a, b, c] = b.max;
                let block = backend
                    .box3(a - x + 2.0, b - y + 2.0, c - z + 2.0)
                    .map_err(e)?;
                let clip = backend
                    .translate(block, x - 1.0, y - 1.0, z - 1.0)
                    .map_err(e)?;
                let region = backend.intersect(part, clip).map_err(e)?;
                let local = backend.common_volume(region, tail).map_err(e)?;
                if !local.is_finite() || (local - inside).abs() > CLEAR_MM3 {
                    return Err(format!(
                        "the local cut of `{who}` did not preserve the tail"
                    ));
                }
                let volume = backend.volume(region).map_err(e)?;
                if !(volume > inside + CLEAR_MM3 && volume <= vp + CLEAR_MM3) {
                    return Err(format!(
                        "the neighbourhood of the tail in `{who}` is inconsistent"
                    ));
                }
                (
                    region,
                    volume,
                    crate::geom::cut_measure_serial(backend, region, tail),
                )
            }
            other => (part, vp, other),
        };
        let rest = match measured {
            Ok(VolumeArea { volume, area }) => {
                let vr = volume.map_err(e)?;
                if !adds_up(vr, vp) {
                    return Err(format!(
                        "the rest of `{who}` measured inconsistently ({}mm³ + the tail's {}mm³ ≠ \
                         {}mm³)",
                        num(vr),
                        num(inside),
                        num(vp)
                    ));
                }
                if region != part && vr <= CLEAR_MM3 {
                    return Err(format!(
                        "the cut around the tail of `{who}` left no material"
                    ));
                }
                (vr > CLEAR_MM3).then_some(area)
            }
            Err(_) if region == part && vp - inside <= CLEAR_MM3 => None,
            Err(x) => return Err(x.to_string()),
        };
        let Some(rest_area) = rest else {
            // The part IS the tail: nothing to attach to — one piece, or not measured.
            let pieces = parts.pieces(backend, part).map_err(e)?;
            return if pieces == 1 {
                Ok(Ok(
                    "which is the tail alone (one piece, nothing else to attach to)".to_string(),
                ))
            } else {
                Err(format!(
                    "`{who}` is the tail alone yet measures {pieces} pieces of material"
                ))
            };
        };
        let af = parts.area(backend, tail).map_err(e)?;
        let ar = rest_area.map_err(e)?;
        let ap = if region == part {
            parts.area(backend, part).map_err(e)?
        } else {
            // Temporary handles are truncated below and must never enter the memo.
            backend.surface_area(region).map_err(e)?
        };
        let contact = (af + ar - ap) / 2.0;
        // Round-off of three exact face areas; a contact outside [0, min(A_tail, A_rest)] is an
        // inconsistent measurement (slivers), never a number to trust.
        let slack = 1e-6 * (af + ar + ap).max(1.0);
        if !(contact.is_finite() && contact >= -slack && contact <= af.min(ar) + slack) {
            return Err(format!(
                "the tail's contact area with the rest of `{who}` measured inconsistently ({}mm²)",
                num(contact)
            ));
        }
        let contact = contact.max(0.0);
        if contact <= slack {
            return Ok(Err(ProofLine::fail(
                "E0799",
                Some(contact - need),
                format!(
                    "NOT ATTACHED: the tail is material of `{who}` but shares no face with the \
                     rest of it (a gap, or contact only along an edge or at a point) — printed, \
                     it falls off its half"
                ),
                "fuse the placed `d.tail` into the tail half with the half's seam face on the \
                 builder's x = 0 plane: the tail's root reaches 1 mm back over the seam into the \
                 half's material"
                    .to_string(),
            )));
        }
        let pieces = parts.pieces(backend, part).map_err(e)?;
        if pieces == 0 {
            return Err(format!("`{who}` measures no piece of material"));
        }
        if pieces > 1 {
            return Ok(Err(ProofLine::fail(
                "E0799",
                None,
                format!(
                    "NOT ATTACHED: `{who}` is {pieces} separate pieces of material — the tail \
                     touches the rest of it over {}mm², but the piece it sits on is not proven to \
                     be the half's body; printed, a separate piece falls off",
                    num(contact)
                ),
                "fuse the placed `d.tail` into the body of the tail half (its root reaching back \
                 over the seam into the half's material) and remove any stray piece"
                    .to_string(),
            )));
        }
        if contact + slack < need * (1.0 - 1e-6) {
            return Ok(Err(ProofLine::fail(
                "E0799",
                Some(contact - need),
                format!(
                    "NOT ATTACHED: the tail is fused to the rest of `{who}` over only {}mm² — less \
                     than its neck section {}mm² ({}mm neck × {}mm), the section the strength \
                     proof loads: it breaks off at its root first",
                    num(contact),
                    num(need),
                    num(d.neck),
                    num(d.bearing_h())
                ),
                "let the half's material meet the seam (the builder's x = 0 plane) over the \
                 tail's whole root — its full width and height — so the root's 1 mm back over \
                 the seam lies in it"
                    .to_string(),
            )));
        }
        Ok(Ok(format!(
            "fused to the rest of it over {}mm² (≥ its neck section {}mm²), one piece",
            num(contact),
            num(need)
        )))
    })();
    let _ = backend.arena_truncate(mark);
    res
}

/// What a site's kernel proofs measure ([`finish_kernel`] decides them): its placed features
/// and halves, and the operands of its common volumes — the tail moved to each place the
/// proofs look at. A site whose halves or features cannot be built is decided here
/// (INDETERMINATE).
#[allow(clippy::too_many_arguments)]
fn plan_kernel(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    backend: &mut impl GeometryBackend,
    placements: &crate::geom::Placements,
    spec: &DovetailSpec,
    site: &DovetailSite,
    analytic: &AnalyticProof,
) -> Planned {
    let undecided = |why: &str| {
        Planned::Done(Box::new(KernelProof::all(ProofLine::indeterminate(
            why.to_string(),
            String::new(),
        ))))
    };
    let (Some(sm), Some(tm)) = (site.socket_member, site.tail_member) else {
        return undecided("the dovetail's halves are not members of this assembly");
    };
    let Some(conn) = design.connectors.get(site.connector) else {
        return undecided("no connector");
    };
    let member_handle = |m: usize| {
        graph
            .parts
            .get(m)
            .and_then(|p| crate::geom::placement_of(placements, p.shape))
    };
    let (Some(socket_part), Some(tail_part)) = (member_handle(sm), member_handle(tm)) else {
        return undecided("a half could not be built");
    };
    let tail = crate::joint::world_feature(design, graph, solved, backend, tm, conn.b);
    let cutter = crate::joint::world_feature(design, graph, solved, backend, sm, conn.a);
    let (Some(tail), Some(cutter)) = (tail, cutter) else {
        return undecided("the placed tail / socket could not be built");
    };
    // The builder frame in the world (the tail's side; the two coincide when solved).
    let Some(world) = crate::assembly::world_interface_frame(design, graph, solved, conn.b, tm)
    else {
        return undecided("the dovetail's frame could not be derived");
    };
    let dir = |v: [f64; 3]| world.apply_dir(v);
    let scale = |v: [f64; 3], k: f64| [v[0] * k, v[1] * k, v[2] * k];
    let add = |a: [f64; 3], b: [f64; 3]| [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
    let d = &spec.dims;
    let n = &analytic.numbers;

    // PULLED: past the worst-case play (midway to where it would pass).
    let first = d.fit / d.angle.sin();
    let pass_through = d.depth - d.fillet_reach();
    let delta = (0.5 * (first + pass_through)).max(n.pull_play.min(pass_through));
    // FIT: seated; lifted off the ledge and pushed sideways by most of the fit (both ways);
    // pushed half the ledge further in. The lap variant has no ledge: lifted a little off its
    // floor; pushed half a millimetre into the floor.
    let (lift_by, push_by, stop_what) = if d.lap {
        (LAP_LIFT_MM, (0.5f64).min(0.5 * d.height), "its floor")
    } else {
        (d.ledge + d.fit, 0.5 * d.ledge, "the ledge")
    };
    let lift = scale(dir([0.0, 0.0, 1.0]), lift_by);
    let side = |sign: f64| {
        add(
            lift,
            scale(dir([0.0, 1.0, 0.0]), sign * SLIDE_SHARE * d.fit),
        )
    };
    let against_socket =
        |h: Option<Handle>| -> Option<(Handle, Handle)> { h.map(|h| (h, socket_part)) };
    let mut overlaps = [None; OVERLAPS];
    overlaps[INSIDE] = Some((tail, tail_part));
    overlaps[LEFT_IN_SOCKET] = Some((cutter, socket_part));
    overlaps[PULLED] = against_socket(moved(backend, tail, scale(dir([-1.0, 0.0, 0.0]), delta)));
    overlaps[SEATED] = Some((tail, socket_part));
    overlaps[SLID_LEFT] = against_socket(moved(backend, tail, side(-1.0)));
    overlaps[SLID_RIGHT] = against_socket(moved(backend, tail, side(1.0)));
    overlaps[PUSHED] = against_socket(moved(backend, tail, scale(dir([0.0, 0.0, -1.0]), push_by)));
    Planned::Measure(Box::new(KernelPlan {
        tm,
        sm,
        tail,
        tail_part,
        delta,
        push_by,
        stop_what,
        overlaps,
    }))
}

/// A site's kernel proofs from its plan and what was measured for it ahead of them.
#[allow(clippy::too_many_arguments)]
fn finish_kernel(
    design: &Design,
    graph: &AssemblyGraph,
    backend: &mut impl GeometryBackend,
    spec: &DovetailSpec,
    site: &DovetailSite,
    analytic: &AnalyticProof,
    plan: &KernelPlan,
    measured: SiteMeasures,
    parts: &mut PartMeasures,
) -> KernelProof {
    let d = &spec.dims;
    let n = &analytic.numbers;
    let SiteMeasures { volumes, rest } = measured;
    let KernelPlan {
        tm,
        sm,
        tail,
        tail_part,
        delta,
        push_by,
        stop_what,
        ..
    } = *plan;

    // INTACT: the tail inside its part AND fused to the rest of it (one piece, over at least
    // its neck section); nothing of the socket half inside the socket.
    let intact = match (
        parts.volume(backend, tail).ok(),
        volumes[INSIDE],
        volumes[LEFT_IN_SOCKET],
    ) {
        (Some(v), Some(inside), Some(left)) => {
            let lost = (v - inside).max(0.0);
            let allow = (1e-3 * v).max(CLEAR_MM3);
            if lost > allow {
                ProofLine::fail(
                    "E0799",
                    Some(allow - lost),
                    format!(
                        "{}mm³ of the tail ({}mm³) is not material of `{}`: it is not fused into \
                         it whole (or cut away later)",
                        num(lost),
                        num(v),
                        site.names.1
                    ),
                    "fuse the placed `d.tail` into the tail half, with the half's seam face on the \
                     builder's x = 0 plane"
                        .to_string(),
                )
            } else if left > CLEAR_MM3 {
                ProofLine::fail(
                    "E0799",
                    Some(CLEAR_MM3 - left),
                    format!(
                        "{}mm³ of `{}` is left inside the socket: the tail cannot go in",
                        num(left),
                        site.names.0
                    ),
                    "cut the placed `d.socket` from the socket half LAST (nothing fused over it \
                     afterwards)"
                        .to_string(),
                )
            } else {
                // Contained is not attached: a tail fused in across a gap is still wholly
                // material of its half (a compound of separate solids) — and falls off.
                match tail_attached(
                    backend,
                    tail,
                    tail_part,
                    inside,
                    d,
                    &site.names.1,
                    rest,
                    parts,
                ) {
                    Ok(Ok(how)) => ProofLine::pass(
                        None,
                        format!(
                            "the tail ({}mm³) is material of `{}`, {how}; the socket is empty in \
                             `{}`",
                            num(v),
                            site.names.1,
                            site.names.0
                        ),
                    ),
                    Ok(Err(line)) => line,
                    Err(why) => ProofLine::indeterminate(
                        format!(
                            "the tail is material of `{}`, but its attachment to the rest of it \
                             is not measured: {why}",
                            site.names.1
                        ),
                        String::new(),
                    ),
                }
            }
        }
        _ => ProofLine::indeterminate("the features could not be measured".into(), String::new()),
    };

    // PULLED: past the worst-case play (midway to where it would pass), the tail meets the
    // socket half.
    let pulled = match volumes[PULLED] {
        Some(v) if v > CLEAR_MM3 => ProofLine::pass(
            Some(v),
            format!(
                "pulled {}mm apart across the seam (worst-case play {}mm) the tail meets `{}` \
                 ({}mm³)",
                num(delta),
                num(n.pull_play),
                site.names.0,
                num(v)
            ),
        ),
        Some(v) => ProofLine::fail(
            "E0795",
            Some(v - CLEAR_MM3),
            format!(
                "MEASURED: pulled {}mm apart across the seam the tail meets nothing of `{}`: the \
                 halves come apart",
                num(delta),
                site.names.0
            ),
            "the socket half has no material beside the socket's flanks: keep the socket inside \
             the half (its mouth on the seam, its flanks and tip in material)"
                .to_string(),
        ),
        None => ProofLine::indeterminate(
            "the pulled tail could not be measured".into(),
            String::new(),
        ),
    };

    // FIT: seated it clears; lifted off the ledge and pushed sideways by most of the fit it
    // clears (both ways); pushed half the ledge further in it meets the ledge (the lap
    // variant: lifted a little off its floor; pushed half a millimetre into the floor).
    let fit = match (
        volumes[SEATED],
        volumes[SLID_LEFT],
        volumes[SLID_RIGHT],
        volumes[PUSHED],
    ) {
        (Some(a), Some(b), Some(c), Some(p)) => {
            if a > CLEAR_MM3 {
                ProofLine::fail(
                    "E0796",
                    Some(CLEAR_MM3 - a),
                    format!(
                        "MEASURED: seated, the tail overlaps `{}` by {}mm³ — it jams",
                        site.names.0,
                        num(a)
                    ),
                    "cut the socket half with the placed `d.socket` of the SAME dovetail, at the \
                     tail's place"
                        .to_string(),
                )
            } else if b.max(c) > CLEAR_MM3 {
                ProofLine::fail(
                    "E0796",
                    Some(CLEAR_MM3 - b.max(c)),
                    format!(
                        "MEASURED: lifted off {stop_what} and pushed {}mm along the seam the tail \
                         overlaps `{}` by {}mm³ — the built socket is tighter than its fit",
                        num(SLIDE_SHARE * d.fit),
                        site.names.0,
                        num(b.max(c))
                    ),
                    "keep other material of the socket half out of the socket's outline"
                        .to_string(),
                )
            } else if p <= CLEAR_MM3 {
                ProofLine::fail(
                    "E0796",
                    Some(p - CLEAR_MM3),
                    format!(
                        "MEASURED: pushed {}mm past its seat the tail meets nothing of `{}` \
                         ({stop_what}): nothing stops the insertion",
                        num(push_by),
                        site.names.0
                    ),
                    if d.lap {
                        "the socket half must keep its lower layer under the socket (the floor on \
                         the builder's z = 0 plane, the lap plane)"
                            .to_string()
                    } else {
                        "the socket half must have material under the socket (its bottom on the \
                         builder's z = 0 plane)"
                            .to_string()
                    },
                )
            } else {
                ProofLine::pass(
                    None,
                    format!(
                        "seated it clears `{}`; lifted off {stop_what} it slides ±{}mm along the \
                         seam freely; pushed {}mm further it meets {stop_what} ({}mm³)",
                        site.names.0,
                        num(SLIDE_SHARE * d.fit),
                        num(push_by),
                        num(p)
                    ),
                )
            }
        }
        _ => ProofLine::indeterminate("the fit could not be measured".into(), String::new()),
    };

    // BED: every flat face claimed on the bed lies at its part's lowest point along
    // print_up.
    let bed = bed_proof(design, graph, backend, spec, site, tm, sm, parts);
    KernelProof {
        intact,
        pulled,
        fit,
        bed,
    }
}

/// Proof 4, measured: a flat face of a feature looking down in its part's print orientation
/// lies at that part's lowest point along `print_up` (on the bed).
#[allow(clippy::too_many_arguments)]
fn bed_proof(
    design: &Design,
    graph: &AssemblyGraph,
    backend: &mut impl GeometryBackend,
    spec: &DovetailSpec,
    site: &DovetailSite,
    tm: usize,
    sm: usize,
    parts: &mut PartMeasures,
) -> ProofLine {
    let mut shown = Vec::new();
    for (is_tail, member, mfg, frame, who) in [
        (
            true,
            tm,
            &site.tail_mfg,
            site.tail_frame.as_ref(),
            &site.names.1,
        ),
        (
            false,
            sm,
            &site.socket_mfg,
            site.socket_frame.as_ref(),
            &site.names.0,
        ),
    ] {
        let Some(frame) = frame else {
            return ProofLine::indeterminate(
                format!("the dovetail's frame in `{who}` could not be derived"),
                String::new(),
            );
        };
        let up = unit(mfg.print_up);
        let claims = bed_faces(&spec.dims, is_tail, frame, up);
        if claims.is_empty() || overhang_limit(mfg).is_none() {
            continue;
        }
        // Measure the actual unplaced print after the same rotation used for STL.
        // Projecting an axis-aligned box would place the bed below a tilted part.
        let Some(shape) = graph.parts.get(member).map(|p| p.shape) else {
            continue;
        };
        // The TIGHT box: the bed is the part's real lowest point. The conservative box
        // (`measure_bbox`) boxes B-spline control poles, so a printed thread cut from the
        // bed face (a leg screwed in from below) put the "bed" below the part and every
        // flush tail "above the bed".
        let bb = parts.bed_box(design, backend, shape, up);
        let Some(bb) = bb else {
            return ProofLine::indeterminate(
                format!("`{who}` could not be measured"),
                String::new(),
            );
        };
        let lowest = bb.min[2];
        for (z, what) in claims {
            let p = frame.apply([0.0, 0.0, z]);
            let level = dot(p, up);
            if level > lowest + 0.01 {
                if spec.supported {
                    shown.push(format!(
                        "{what} of `{who}` {}mm above the bed: printed ON SUPPORT",
                        num(level - lowest)
                    ));
                    continue;
                }
                return ProofLine::fail(
                    "E0798",
                    Some(lowest - level),
                    format!(
                        "{what} of `{who}` looks straight down {}mm above the bed (the part's \
                         lowest point along print_up) — an unsupported flat overhang",
                        num(level - lowest)
                    ),
                    if spec.dims.lap {
                        "print the half the other way up (its layer's top on the bed), or print \
                         it with support there and say so: `lap_dovetail(…, supported)`"
                            .to_string()
                    } else {
                        "put the plate's bottom on the builder's z = 0 plane (the tail flush with \
                         it), or print the half the other way up"
                            .to_string()
                    },
                );
            }
            shown.push(format!("{what} of `{who}` on the bed"));
        }
    }
    ProofLine::pass(
        None,
        if shown.is_empty() {
            "no flat face looks down".to_string()
        } else {
            shown.join("; ")
        },
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    fn req(neck: f64, depth: f64, height: f64) -> DovetailRequest {
        DovetailRequest {
            neck,
            depth,
            height,
            angle: None,
            hold: None,
            fit: None,
            lap: false,
        }
    }

    #[test]
    fn defaults_derive_from_the_process() {
        let s = FdmSettings::defaults();
        let d = size(&req(12.0, 10.0, 6.0), &s).expect("sizes");
        // fit = tolerance 0.2 + 0.05; ledge = 0.2 + 2 × 0.45; root radius 1 mm.
        assert!((d.fit - 0.25).abs() < 1e-12, "{d:?}");
        assert!((d.ledge - 1.1).abs() < 1e-12, "{d:?}");
        assert!((d.root_r - 1.0).abs() < 1e-12, "{d:?}");
        assert!((d.angle.to_degrees() - DEFAULT_ANGLE_DEG).abs() < 1e-9);
    }

    #[test]
    fn bad_requests_name_the_limit() {
        let s = FdmSettings::defaults();
        assert!(size(&req(0.0, 10.0, 6.0), &s).unwrap_err().contains("neck"));
        assert!(size(&req(12.0, 10.0, 3.0), &s).unwrap_err().contains("3 ×"));
        assert!(size(&req(12.0, 2.0, 6.0), &s).unwrap_err().contains("deep"));
        let mut r = req(12.0, 10.0, 6.0);
        r.angle = Some(40f64.to_radians());
        assert!(size(&r, &s).unwrap_err().contains("flank angle"));
    }

    #[test]
    fn a_lap_dovetail_has_no_ledge_no_fillet_and_a_sharp_corner() {
        let s = FdmSettings::defaults();
        let mut r = req(10.0, 6.0, 5.0);
        r.lap = true;
        let d = size(&r, &s).expect("sizes");
        assert!(d.lap && d.ledge == 0.0 && d.root_r == 0.0, "{d:?}");
        // No ledge: the bearing is the whole layer; the neck's K_t is the sharp notch's.
        assert!((d.bearing_h() - 5.0).abs() < 1e-12);
        assert!((neck_kt(&d, d.neck) - stress_concentration(0.1, 10.0)).abs() < 1e-12);
        // A 2 mm layer is fine for a lap (the ledge variant needs 3 ledges)...
        let mut low = req(10.0, 6.0, 2.0);
        low.lap = true;
        assert!(size(&low, &s).is_ok());
        assert!(size(&req(10.0, 6.0, 2.0), &s).is_err());
        // ...a sub-millimetre one is not.
        low.height = 0.5;
        assert!(size(&low, &s).unwrap_err().contains("lap dovetail"));
        // The socket's tip corner lies the fit off both offset lines, its mouth the fit off
        // the flanks.
        let k = lap_socket_outline(&d);
        assert_eq!(k.len(), 6);
        let n = edge_normals(&d)[2];
        let (x, y) = k[3].0;
        let dist = (x - 0.0) * n[0] + (y - d.neck / 2.0) * n[1];
        assert!((dist - d.fit).abs() < 1e-9, "{dist}");
        let (x, y) = k[4].0;
        let dist = (x - 0.0) * n[0] + (y - d.neck / 2.0) * n[1];
        assert!((dist - d.fit).abs() < 1e-9, "{dist}");
    }

    #[test]
    fn the_outlines_are_closed_and_the_socket_grows_by_the_fit() {
        let s = FdmSettings::defaults();
        let d = size(&req(12.0, 10.0, 6.0), &s).expect("sizes");
        let t = tail_outline(&d);
        let k = socket_outline(&d);
        assert_eq!(t.len(), 8);
        assert_eq!(k.len(), 10);
        // The socket's tip corner lies the fit off both offset lines.
        let (x, y) = k[5].0;
        assert!((x - (d.depth + d.fit)).abs() < 1e-12);
        let n = edge_normals(&d)[2];
        let dist = (x - 0.0) * n[0] + (y - d.neck / 2.0) * n[1];
        assert!((dist - d.fit).abs() < 1e-9, "{dist}");
    }
}
