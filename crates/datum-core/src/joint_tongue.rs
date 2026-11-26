//! W5d (conveyor B12): the TONGUE SNAP — a compact, rigid, positively retained attachment
//! of a flat-printed part (a paddle) to a plate (a chain link):
//! `tongue_joint(t, plate, snap_locked [, material [, hold [, max_insert]]])`.
//!
//! GEOMETRY. The builder frame (what `j.tongue` / `j.seat` / `j.slot` are modelled in, the
//! natural one): origin on the receiver's MOUNTING face (the underside of the receiving
//! plate), `+z` UP into the receiver, `x` the tongue's thickness `t`, `y` its width. Heights
//! `u` are measured up from the mounting face. (The JOINT frame of the proofs is that frame
//! turned half a turn about `x`: its `+Z` points down, out of the receiver's opening — the
//! side the tongue comes from — like every other joint.)
//!
//!  - the TONGUE (`j.tongue`, the moving part's feature): a plate `t` × `width` from the
//!    mounting face up to `tongue_top`, with ONE through-hole (along `x`) near its top. The
//!    moving part's body attaches below the mounting face (`j.mover_top` = 0); print it lying
//!    flat (its `x` the build direction): every feature is in its layer plane.
//!  - the SEAT (`j.seat`, the receiving part's): a base block as thick as the receiving plate
//!    (`plate`) with a close-fitting slot through it; two ARMS (at ±x) standing on it, each
//!    with an inward HOOK at its top (a 30° lead-in below, a flat top flush with the arm's
//!    top); two POSTS (at ±y) whose C-shaped grooves guide the tongue's two edges and whose
//!    45° CEILINGS stop it from above. Print it with `+z` up.
//!  - `j.slot`: the passage through the receiving plate — cut it FIRST, then fuse the seat:
//!    `let link = fuse(cut(plate, slot), seat);` (a plate left in the passage is `E0739`).
//!
//! ASSEMBLY: push the tongue up through the slot; its top edge cams both hooks outward (the
//! arms flex), the hooks click into the hole. There is no lock part.
//!
//! WHY IT IS LOCKED — by its own geometry. A pull on the tongue presses the hole's top on
//! the hooks' FLAT tops: the arms carry it in COMPRESSION, and the hooks' inboard load bends
//! each arm INWARD — into the hole, against the tongue (which props it) — never outward. No
//! load the joint carries can open an arm (friction is not needed: the contact is flat and
//! the bending engages), so it is retained by STRENGTH: the arms (compression + bending, the
//! tongue's prop credited only as far as the worst-case gap lets it close), the hooks
//! (interlayer shear, bending), the tongue's bar over the hole and its side bars, the bearing
//! — each at [`crate::joint_lock::LOCK_ALLOWABLE`] of the tabulated strength with `K_t`,
//! against [`crate::joint_lock::LOCK_STRENGTH_SF`] × `hold` carried by ONE hook (the
//! tongue may sit against one arm). Pushed up, the tongue's top stops on the posts' ceilings
//! (a flat contact, rigid); sideways and in every rotation it stops in the grooves — its
//! FIT PLAY (`W0725`), the operating set every proof covers.
//!
//! The proofs, sizing and geometry here; the joint report / kernel / insertion machinery
//! (joint.rs) dispatches on [`crate::joint::JointKind::Tongue`].

use crate::ir::{Design, ShapeId};
use crate::joint::{
    arc_mid, clean_outline, num, pct, shell, size_tolerance, AnalyticProof, JointBuildError,
    JointDims, JointRange, JointSpec, OPt, ProofLine, MU_MAX,
};
use crate::joint_lock::{
    stress_concentration, StrengthProps, LOCK_ALLOWABLE, LOCK_STRENGTH_SF, PEG_FIT_MM,
};
use crate::material::Material;
use crate::process::FdmSettings;
use crate::span::Span;

// ---------------------------------------------------------------------------
// Constants (documented engineering choices, not fit dimensions)
// ---------------------------------------------------------------------------

/// The hooks' lead-in from the insertion axis (their underside): gentle (the axial push is
/// `(tan α + μ)/(1 − μ tan α)` × the arms' spring force) and printable (60° from the bed).
pub const TONGUE_LEAD_DEG: f64 = 30.0;

/// The overtravel past the seated position the hooks need to click into the hole (mm),
/// beyond the parts' height tolerances.
pub const TONGUE_SNAP_OVERTRAVEL_MM: f64 = 0.05;

/// The thickest arm the sizing tries, in shell depths.
pub const TONGUE_ARM_CAP_SHELLS: f64 = 6.0;

/// The widest arm the sizing tries, in shell depths.
pub const TONGUE_WIDTH_CAP_SHELLS: f64 = 14.0;

/// The longest arm the sizing tries (mm).
pub const TONGUE_ARM_LEN_CAP_MM: f64 = 80.0;

// ---------------------------------------------------------------------------
// The derived geometry
// ---------------------------------------------------------------------------

/// The derived geometry of a tongue snap (mm / rad, the builder frame: heights `u` above the
/// mounting face, `x` the tongue's thickness, `y` its width). Every value derives from the
/// request and the design-level FDM settings.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TongueDims {
    /// The tongue's thickness (along `x`) — the request.
    pub t: f64,
    /// The tongue's width (along `y`).
    pub width: f64,
    /// The tongue's top.
    pub tongue_top: f64,
    /// The hole's width (along `y`), its top corners rounded by [`Self::hole_r`].
    pub hole_w: f64,
    /// The hole's bottom.
    pub hole_lo: f64,
    /// The hole's top (= the hooks' tops when seated).
    pub hole_hi: f64,
    /// The hole's top-corner radius.
    pub hole_r: f64,
    /// The tongue's side bars beside the hole (along `y`).
    pub side: f64,
    /// The receiver's base block height (the receiving plate's thickness) — the request.
    pub plate: f64,
    /// The close sliding fit of the tongue in the slot and the grooves, per side.
    pub fit: f64,
    /// The arms' inner faces' clearance to the tongue, per side.
    pub arm_gap: f64,
    /// The arms' thickness (along `x`).
    pub arm_t: f64,
    /// The arms' width (along `y`).
    pub arm_w: f64,
    /// The hooks' width (along `y`, centred on the arms').
    pub hook_w: f64,
    /// The arms' length: their root (the base block's top) to their top (= the hooks' tops).
    pub arm_len: f64,
    /// The radius of the arms' outer root fillets.
    pub root_r: f64,
    /// The hooks' protrusion from the arms' inner faces (along `x`).
    pub hook: f64,
    /// The hooks' height at the arms' faces (the lead-in + a vertical land at the tip).
    pub hook_h: f64,
    /// The posts' lips' overlap onto the tongue's edges (along `y`).
    pub lip: f64,
    /// The posts' back-wall thickness (along `y`).
    pub post_wall: f64,
    /// The lips' thickness (along `x`).
    pub lip_wall: f64,
    /// The ceilings' lowest line (at the lips' inner edges): the up-stop.
    pub ceiling: f64,
    /// The receiver's top.
    pub top: f64,
    /// The nominal gap from the seated tongue's top up to the ceilings.
    pub up_play: f64,
    /// The arms' outward flex while the tongue passes (worst case).
    pub flex: f64,
    /// The worst-case fit play: tilt about `y` (pitch), about `x` (roll), twist about `z`.
    pub play: [f64; 3],
    /// The receiver's material half-extent along `x` (the arms or the lips).
    pub half_x: f64,
    /// The receiver's half-extent along `y` (the posts).
    pub half_y: f64,
}

impl TongueDims {
    /// The hooks' tops (the arms' tops).
    pub fn hook_top(&self) -> f64 {
        self.plate + self.arm_len
    }
    /// The arms' inner faces (`|x|`).
    pub fn arm_in(&self) -> f64 {
        self.t / 2.0 + self.arm_gap
    }
    /// The arms' outer faces (`|x|`).
    pub fn arm_out(&self) -> f64 {
        self.arm_in() + self.arm_t
    }
    /// The slot's / grooves' half-extents (`x`, `y`).
    pub fn slot_half(&self) -> (f64, f64) {
        (self.t / 2.0 + self.fit, self.width / 2.0 + self.fit)
    }
    /// The hooks' lead-in height (`hook / tan α`).
    pub fn lead_h(&self) -> f64 {
        self.hook / TONGUE_LEAD_DEG.to_radians().tan()
    }
    /// The envelope the receiving part must keep free around the seat (`|x|`): the arms and
    /// their outward flex, plus the running clearance.
    pub fn keep_out_x(&self, rc: f64) -> f64 {
        (self.arm_out() + self.flex + rc).max(self.half_x)
    }
}

/// A tongue joint's extension of its [`JointSpec`]: the derived geometry and the shapes the
/// author sees — `[j.tongue, j.seat, j.slot]`, the builder frame (`+z` up into the seat: the
/// joint-frame features [`JointSpec::mover`] / [`JointSpec::receiver`] turned half a turn
/// about `x`, so a feature placed from them traces back to the joint feature).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TongueSpec {
    /// The derived geometry.
    pub dims: TongueDims,
    /// `[tongue, seat, slot]` in the builder frame.
    pub views: [ShapeId; 3],
}

/// What the author wrote in `tongue_joint(...)` (canonical units).
#[derive(Clone, Copy, Debug)]
pub struct TongueRequest {
    /// The tongue's thickness (mm).
    pub t: f64,
    /// The receiving plate's thickness (mm).
    pub plate: f64,
    /// The material it is sized for (`None`: the weakest / most demanding filament).
    pub material: Option<&'static Material>,
    /// The required hold (N).
    pub hold: Option<f64>,
    /// The largest hand insertion force (N).
    pub max_insert: Option<f64>,
}

// ---------------------------------------------------------------------------
// The worst-case numbers (sizing and proof share them)
// ---------------------------------------------------------------------------

/// The tolerances one tongue proof works with (±, on a size): the tongue's and the seat's.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TongueTol {
    /// The mover (tongue).
    pub tm: f64,
    /// The receiver (seat).
    pub tr: f64,
}

/// The materials and print orientations one tongue proof works with.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TongueMats {
    /// The seat's.
    pub recv: StrengthProps,
    /// The tongue's.
    pub mover: StrengthProps,
    /// The arms bend across the seat's layers (its `z` is its build direction).
    pub recv_across: bool,
    /// The tongue's bar / side bars are loaded across its layers (it is NOT printed flat).
    pub mover_across: bool,
}

/// The worst-case numbers of a tongue snap.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TongueNumbers {
    /// The deeper hook's overlap on the hole's top (mm, worst case).
    pub overlap: f64,
    /// The arms' outward flex while the tongue passes (mm, upper bound).
    pub deflection: f64,
    /// The arms' bending strain while the tongue passes (upper bound).
    pub strain: f64,
    /// The push that snaps the tongue in (N, upper bound).
    pub insertion: f64,
    /// The proven locked pull-out (N, lower bound): the smallest mode capacity.
    pub capacity: f64,
    /// The mode that breaks first.
    pub mode: &'static str,
    /// The arms' capacity (compression + bending, propped by the tongue) (N).
    pub arm: f64,
    /// The hooks' capacity (shear, bending) (N).
    pub hook: f64,
    /// The tongue's bar over the hole and its side bars (N).
    pub bar: f64,
    /// The bearing of the hook on the hole's top (N).
    pub bearing: f64,
    /// The worst-case fit play: pitch, roll, twist (rad).
    pub play: [f64; 3],
    /// The axial play, seated to the ceilings (mm, upper bound).
    pub axial: f64,
    /// The overtravel left for the hooks to click in under the ceilings (mm, lower bound).
    pub snap_room: f64,
    /// The hole's bottom below the hooks at the up-stop (mm, lower bound): an upward push
    /// stops on the ceilings before the hole's edge reaches the hooks' lead-ins.
    pub hole_room: f64,
    /// The hooks' tips' clearance to each other inside the hole (mm, lower bound).
    pub tip_room: f64,
    /// The hooks' side clearance to the hole's sides over the whole fit play — the tongue
    /// shifted and twisted to its worst (mm, lower bound).
    pub side_room: f64,
}

/// The hooks' lead-in push factor `(tan α + μ)/(1 − μ tan α)` (insertion upper bound).
fn lead_factor() -> f64 {
    let ta = TONGUE_LEAD_DEG.to_radians().tan();
    (ta + MU_MAX) / (1.0 - MU_MAX * ta)
}

/// The arm's worst stress (MPa) under a pull `p` on ONE hook: compression + the hooks'
/// inboard bending moment `M0 = p e` (bending the arm INTO the hole). Between the tongue's
/// prop (the arm meets the tongue's face just below the hole, once the worst-case gap
/// closes) and the hook the moment is `M0`; at the root it is `M0 − R u_p` with the prop's
/// reaction `R ∈ [R_min, 1.5 M0 / u_p]` (propped cantilever under an end moment; `R_min` at
/// the widest gap and the stiffest arm — the least relief), so `|M_root| ≤ max(M0 − R_min u_p,
/// M0 / 2)`. `K_t` of the rounded root at the root, of a taper as wide as the arm above.
fn arm_stress(td: &TongueDims, t: TongueTol, e_recv: f64, p: f64) -> f64 {
    let b = (td.arm_t - t.tr).max(1e-6);
    let w = (td.arm_w - t.tr).max(1e-6);
    let a = b * w;
    let i_min = w * b.powi(3) / 12.0;
    let i_max = (td.arm_w + t.tr) * (td.arm_t + t.tr).powi(3) / 12.0;
    let c = b / 2.0;
    let e = (td.arm_t + t.tr) / 2.0 + td.hook + t.tr / 2.0;
    let m0 = p * e;
    let u_p = (td.hole_lo - td.plate - t.tm / 2.0).max(1e-6);
    let c_p = td.arm_gap + (t.tr + t.tm) / 2.0;
    let r_min = (1.5 * m0 / u_p - 3.0 * e_recv * i_max * c_p / u_p.powi(3)).max(0.0);
    let m_root = (m0 - r_min * u_p).max(0.5 * m0);
    let s_root = p / a + stress_concentration(td.root_r, b) * m_root * c / i_min;
    let s_top = p / a + stress_concentration(b, b) * m0 * c / i_min;
    s_root.max(s_top)
}

/// The largest pull (N) one hook carries before the arm reaches `allow` at ANY load on the
/// way (the arm's stress is not monotone in the pull — the prop engages), found by a
/// deterministic scan and bisection.
fn arm_capacity(td: &TongueDims, t: TongueTol, e_recv: f64, allow: f64) -> f64 {
    const STEPS: usize = 400;
    let hi = 2.0e4;
    let mut last_ok = 0.0;
    for k in 1..=STEPS {
        let p = hi * (k as f64 / STEPS as f64).powi(3);
        if arm_stress(td, t, e_recv, p) > allow {
            let (mut lo, mut up) = (last_ok, p);
            for _ in 0..50 {
                let mid = 0.5 * (lo + up);
                if arm_stress(td, t, e_recv, mid) > allow {
                    up = mid;
                } else {
                    lo = mid;
                }
            }
            return lo;
        }
        last_ok = p;
    }
    hi
}

/// THE WORST-CASE NUMBERS of a tongue snap for the parts' tolerances, materials and print
/// orientations (see the module docs). `e_recv` is the seat material's modulus.
pub fn tongue_numbers(
    td: &TongueDims,
    t: TongueTol,
    e_recv: f64,
    mats: &TongueMats,
) -> TongueNumbers {
    let sum = (t.tr + t.tm) / 2.0;
    // The deeper hook: on the side with the smaller clearance (≤ half the widest gap).
    let overlap = (td.hook - t.tr / 2.0) - (td.arm_gap + sum);
    let deflection = (td.hook + t.tr / 2.0) - (td.arm_gap - sum).max(0.0);
    let l_min = (td.arm_len - t.tr).max(1e-6);
    let strain = 1.5 * (td.arm_t + t.tr) * deflection / (l_min * l_min);
    let i_max = (td.arm_w + t.tr) * (td.arm_t + t.tr).powi(3) / 12.0;
    let insertion = 2.0 * lead_factor() * 3.0 * e_recv * i_max * deflection / l_min.powi(3);
    let pick = |across: bool, p: &StrengthProps| if across { p.sigma_z } else { p.sigma_xy };
    // Arms (bending along the seat's z: across its layers when printed upright).
    let arm = arm_capacity(
        td,
        t,
        e_recv,
        LOCK_ALLOWABLE * pick(mats.recv_across, &mats.recv),
    );
    // Hooks: the root (the arm's face) in interlayer shear; bending in the layer plane
    // (the hook's top is flush with the arm's top: no notch on its tension side).
    let hw = (td.hook_w - t.tr).max(1e-6);
    let hh = (td.hook_h - t.tr).max(1e-6);
    let tau = mats.recv.tau;
    let hook_shear = LOCK_ALLOWABLE * tau * hw * hh;
    let hook_sigma = if mats.recv_across {
        mats.recv.sigma_xy
    } else {
        mats.recv.sigma_z
    };
    let hook_bend = LOCK_ALLOWABLE * hook_sigma * hw * hh * hh
        / (6.0 * stress_concentration(hh, hh) * (td.hook + t.tr / 2.0));
    let hook = hook_shear.min(hook_bend);
    // The tongue's bar over the hole (a beam over the hole, the hook's load at mid-span —
    // conservative) and its two side bars (tension), K_t of the hole's rounded corners.
    let tt = (td.t - t.tm).max(1e-6);
    let hb = (td.tongue_top - td.hole_hi - t.tm).max(1e-6);
    let span = td.hole_w + t.tm;
    let s_m = pick(mats.mover_across, &mats.mover);
    let bar_bend = LOCK_ALLOWABLE * s_m * tt * hb * hb
        / (6.0 * stress_concentration(td.hole_r, hb) * span / 4.0);
    let side = (td.side - t.tm).max(1e-6);
    let bar_side = LOCK_ALLOWABLE * s_m * 2.0 * side * tt / stress_concentration(td.hole_r, side);
    let bar = bar_bend.min(bar_side);
    // Bearing of the hook on the hole's top over the worst overlap (compression: the
    // weaker of the two faces' tensile strengths, a lower bound).
    let bear_s = pick(mats.mover_across, &mats.mover).min(mats.recv.sigma_z);
    let bearing = LOCK_ALLOWABLE * bear_s * hw * overlap.max(0.0);
    let modes = [
        (arm, "the arms (compression + bending)"),
        (hook, "the hooks (shear / bending)"),
        (bar, "the tongue's bar over the hole"),
        (bearing, "the hook's bearing on the hole"),
    ];
    let (capacity, mode) =
        modes
            .iter()
            .copied()
            .fold((f64::INFINITY, ""), |a, b| if b.0 < a.0 { b } else { a });
    // The fit play (rigid stops: the base slot + the grooves over the tongue's height; the
    // grooves' lips at the tongue's edges for the twist).
    let gap = 2.0 * td.fit + t.tr + t.tm;
    let h = (td.tongue_top - t.tm).max(1e-6);
    let play = [
        (gap / h).atan(),
        (gap / h).atan(),
        (gap / (td.width - t.tm).max(1e-6)).atan(),
    ];
    let axial = td.up_play + t.tr + t.tm;
    let snap_room = td.up_play - (t.tr + t.tm) - TONGUE_SNAP_OVERTRAVEL_MM;
    let hole_room = (td.hook_top() - td.hook_h) - (td.hole_lo + axial);
    let tip_room = 2.0 * (td.arm_in() - td.hook) - (t.tr + t.tm);
    let side_room = (td.hole_w - td.hook_w - (t.tr + t.tm)) / 2.0
        - td.hole_r
        - (td.fit + (t.tr + t.tm) / 2.0)
        - (td.t / 2.0 + t.tm / 2.0) * play[2].sin();
    TongueNumbers {
        overlap,
        deflection,
        strain,
        insertion,
        capacity: if overlap > 0.0 { capacity } else { 0.0 },
        mode,
        arm,
        hook,
        bar,
        bearing,
        play,
        axial,
        snap_room,
        hole_room,
        tip_room,
        side_room,
    }
}

// ---------------------------------------------------------------------------
// Sizing
// ---------------------------------------------------------------------------

/// SIZE a tongue snap from the request and the design-level FDM settings: the hooks from
/// the retention margin and the fits, the arms (width, thickness, length) from the locked
/// strength (`LOCK_STRENGTH_SF × hold` on one hook) and the insertion strain and force,
/// the tongue's bars and the posts. `E0720` for a bad argument, `E0722` (with the limit and
/// the fix) when no printable geometry works.
pub fn size_tongue(
    r: &TongueRequest,
    s: &FdmSettings,
    fuel: &mut u64,
) -> Result<(JointDims, TongueDims), JointBuildError> {
    let num_ok = |v: f64| v.is_finite() && v > 0.0;
    if !num_ok(r.t) || !num_ok(r.plate) {
        return Err(crate::joint::bad_arg(format!(
            "`tongue_joint` needs a positive tongue thickness and plate thickness, found {}mm / \
             {}mm",
            num(r.t),
            num(r.plate)
        )));
    }
    for (what, v) in [("hold", r.hold), ("max_insert", r.max_insert)] {
        if let Some(v) = v {
            if !num_ok(v) {
                return Err(crate::joint::bad_arg(format!(
                    "`tongue_joint`'s `{what}` must be a positive force, found {}N",
                    num(v)
                )));
            }
        }
    }
    let tol = size_tolerance(s);
    let rc = s.running_clearance.value;
    let gpi = s.print_in_place_clearance.value;
    let sd = shell(s);
    let m = crate::joint::retention_margin(s) / 2.0;
    let hold = r.hold.unwrap_or(crate::joint::DEFAULT_HOLD_N);
    let max_insert = r.max_insert.unwrap_or(crate::joint::MAX_INSERTION_FORCE_N);
    let eps = crate::joint::design_strain(
        crate::joint::JointStyle::Snap { repeated: false },
        r.material,
    )
    .ok_or_else(|| {
        crate::joint::infeasible(
            "no permissible snap strain is tabulated for the sizing material".into(),
        )
    })?;
    let (props, e_hi) = match r.material {
        Some(mat) => {
            let p = StrengthProps::of(mat);
            (p, p.e)
        }
        None => (
            StrengthProps::weakest_filament(),
            crate::joint_lock::stiffest_filament_e(),
        ),
    };
    let mats = TongueMats {
        recv: props,
        mover: props,
        recv_across: true,
        mover_across: false,
    };
    let tols = TongueTol { tm: tol, tr: tol };
    let fit = tol + PEG_FIT_MM;
    let arm_gap = fit;
    // The deeper hook keeps the margin on the hole's top at the worst-case clearance.
    let hook = m + 1.5 * tol + arm_gap;
    let flex = (hook + tol / 2.0) - (arm_gap - tol).max(0.0);
    if r.t < 2.0 * (hook - arm_gap) + 2.0 * rc + tol || r.t < 2.0 * sd {
        return Err(crate::joint::infeasible(format!(
            "a {}mm tongue is too thin for this process: both hooks ({}mm each, into one hole) \
             need at least {}mm; use a thicker tongue or a finer process",
            num(r.t),
            num(hook - arm_gap),
            num((2.0 * (hook - arm_gap) + 2.0 * rc + tol).max(2.0 * sd))
        )));
    }
    if r.plate < sd {
        return Err(crate::joint::infeasible(format!(
            "a {}mm receiving plate is thinner than one shell ({}mm): the seat's base block \
             would not carry its arms",
            num(r.plate),
            num(sd)
        )));
    }
    let lead_h = hook / TONGUE_LEAD_DEG.to_radians().tan();
    let up_play = TONGUE_SNAP_OVERTRAVEL_MM + 3.0 * tol;
    let lip = sd;
    let post_wall = 1.5 * sd;
    let lip_wall = 1.5 * sd;
    let hole_r = gpi;
    let side = (1.5 * sd).max(lip + rc - fit - hole_r);
    let hold_s = LOCK_STRENGTH_SF * hold;
    let insert_s = crate::joint::SIZING_INSERT_MARGIN * max_insert;
    let eps_s = crate::joint::SIZING_STRAIN_MARGIN * eps;
    let w_cap = TONGUE_WIDTH_CAP_SHELLS * sd;
    let a_cap = TONGUE_ARM_CAP_SHELLS * sd;
    let pick = |p: &StrengthProps, across: bool| if across { p.sigma_z } else { p.sigma_xy };
    let mut best_fail: Option<String> = None;
    let mut best: Option<(f64, f64, TongueDims)> = None;
    let mut w = 2.0 * sd;
    while w <= w_cap + 1e-9 {
        // The hooks (centred on the arms, as wide as their bearing needs): their height for
        // interlayer shear and bending.
        let bear = props.sigma_xy.min(props.sigma_z);
        let hook_w = (hold_s / (LOCK_ALLOWABLE * bear * m) + tol + 0.02)
            .max(2.0 * sd)
            .min(w);
        let hw = hook_w - tol;
        let mut hh = lead_h;
        loop {
            crate::joint::spend(fuel)?;
            let shear = LOCK_ALLOWABLE * props.tau * hw * (hh - tol);
            let bend = LOCK_ALLOWABLE * props.sigma_xy * hw * (hh - tol).powi(2)
                / (6.0 * stress_concentration(hh - tol, hh - tol) * (hook + tol / 2.0));
            if shear.min(bend) >= hold_s || hh > 10.0 * sd {
                break;
            }
            hh += 0.05;
        }
        // The hole: the hooks' width + its rounded corners + the tongue's worst shift in its
        // grooves, the sizes' tolerances and its twist (≤ 8.6°) — the hooks never bind on
        // its sides.
        let side_m = (fit + tol) + tol + (r.t / 2.0 + tol / 2.0) * 0.15 + 0.05;
        let hole_w = hook_w + 2.0 * (hole_r + side_m);
        // As wide as the hole and its side bars need, and wide enough that the arms fit
        // between the posts' lips (with the running clearance).
        let width = (hole_w + 2.0 * side).max(w + 2.0 * (lip + rc));
        // The tongue's bar over the hole.
        let mut hb = 2.0 * sd;
        loop {
            crate::joint::spend(fuel)?;
            let cap = LOCK_ALLOWABLE * pick(&props, false) * (r.t - tol) * (hb - tol).powi(2)
                / (6.0 * stress_concentration(hole_r, hb - tol) * (hole_w + tol) / 4.0);
            if cap >= hold_s || hb > 10.0 * sd {
                break;
            }
            hb += 0.05;
        }
        let mut b = 2.0 * sd;
        while b <= a_cap + 1e-9 {
            crate::joint::spend(fuel)?;
            // The shortest arm whose strain and insertion force pass.
            let l_strain = (1.5 * (b + tol) * flex / eps_s).sqrt() + tol;
            let i_max = (w + tol) * (b + tol).powi(3) / 12.0;
            let l_force = (2.0 * lead_factor() * 3.0 * e_hi * i_max * flex / insert_s).cbrt() + tol;
            let len = l_strain.max(l_force).max(lead_h + 2.0 * sd);
            if len > TONGUE_ARM_LEN_CAP_MM {
                best_fail.get_or_insert_with(|| {
                    format!(
                        "its arms would need to be {}mm long (insertion strain / force) — longer \
                         than {}mm",
                        num(len),
                        num(TONGUE_ARM_LEN_CAP_MM)
                    )
                });
                b += 0.05;
                continue;
            }
            let hook_top = r.plate + len;
            let hole_lo = hook_top - hh - up_play - 2.0 * tol - 0.1;
            let tongue_top = hook_top + hb;
            let ceiling = tongue_top + up_play;
            let top = ceiling + lip + fit + post_wall;
            let td = TongueDims {
                t: r.t,
                width,
                tongue_top,
                hole_w,
                hole_lo,
                hole_hi: hook_top,
                hole_r,
                side: (width - hole_w) / 2.0,
                plate: r.plate,
                fit,
                arm_gap,
                arm_t: b,
                arm_w: w,
                hook_w,
                arm_len: len,
                root_r: gpi,
                hook,
                hook_h: hh,
                lip,
                post_wall,
                lip_wall,
                ceiling,
                top,
                up_play,
                flex,
                play: [0.0; 3],
                half_x: (r.t / 2.0 + arm_gap + b).max(r.t / 2.0 + fit + lip_wall),
                half_y: width / 2.0 + fit + post_wall,
            };
            if hole_lo - r.plate < 2.0 * sd {
                b += 0.05;
                continue;
            }
            let n = tongue_numbers(&td, tols, e_hi, &mats);
            if n.capacity >= hold_s {
                // The thinnest arm of this width that passes; the best width overall is the
                // most COMPACT seat — the smallest circle round its footprint (the keep-out
                // along x, the width along y) — then the lowest.
                let area = td.keep_out_x(rc).hypot(td.half_y);
                let better = best.as_ref().is_none_or(|(a, top, _)| {
                    area < a - 1e-9 || ((area - a).abs() <= 1e-9 && td.top < *top)
                });
                if better {
                    best = Some((area, td.top, TongueDims { play: n.play, ..td }));
                }
                break;
            }
            if b + 0.05 > a_cap + 1e-9 {
                best_fail = Some(format!(
                    "{}mm × {}mm arms prove only ≥ {}N locked ({} first), less than {} × the \
                     {}N hold",
                    num(w),
                    num(b),
                    num(n.capacity),
                    n.mode,
                    num(LOCK_STRENGTH_SF),
                    num(hold)
                ));
            }
            b += 0.05;
        }
        w += 0.1;
    }
    if let Some((_, _, td)) = best {
        let dims = JointDims {
            d: r.t,
            cavity_d: 0.0,
            opening: td.width,
            length: 2.0 * td.half_x,
            flats: 0.0,
            flat_angle: 0.0,
            neck_d: 0.0,
            lip_top: td.top,
            hook_z: td.hook_top(),
            mover_top: 0.0,
            receiver_bottom: td.top,
            receiver_width: 2.0 * td.half_y,
            cheek_gap: 0.0,
            fingers: 2,
            finger_t: td.arm_t,
            finger_len: td.arm_len,
            finger_ri: td.arm_in(),
            finger_half_angle: 0.0,
            finger_b: td.arm_w,
            finger_root: r.plate,
            slit: 0.0,
            sized_strain: eps,
        };
        return Ok((dims, td));
    }
    Err(crate::joint::infeasible(format!(
        "no tongue snap of {}mm sizes for a {}N hold at ≤ {}N insertion with this material and \
         process: {}; use a stronger material, a lower hold or a higher `max_insert`",
        num(r.t),
        num(hold),
        num(max_insert),
        best_fail.unwrap_or_else(|| "no arm passes".to_string())
    )))
}

// ---------------------------------------------------------------------------
// Geometry
// ---------------------------------------------------------------------------

/// Build a sized tongue snap's three shapes `(tongue, seat, slot)` — the JOINT-frame features
/// (opening `+Z`, i.e. the builder frame turned half a turn about `x`) and the slot cutter
/// in the same frame. The caller exposes them turned back (`j.tongue` etc. are the builder
/// frame: `+z` up into the seat).
pub fn build_tongue(
    design: &mut Design,
    s: &FdmSettings,
    td: &TongueDims,
    span: Span,
) -> (ShapeId, ShapeId, ShapeId) {
    let mut ir = crate::joint::Ir {
        design,
        span,
        axis: None,
    };
    let sd = shell(s);
    let eps = 0.1 * sd;
    // The builder frame (u up); the joint frame is it turned half a turn about x: (x, y, u)
    // → (x, −y, −u). Everything is symmetric in y, so a (y, u) profile maps to (y, −u).
    let z = |u: f64| -u;
    let (sx, sy) = td.slot_half();
    // --- the tongue: a plate with one hole, extruded along x.
    let w2 = td.width / 2.0;
    let outline = [
        (-w2, z(0.0)),
        (w2, z(0.0)),
        (w2, z(td.tongue_top)),
        (-w2, z(td.tongue_top)),
    ];
    let plate = ir.extrude_x(&outline, -td.t / 2.0, td.t / 2.0);
    let hw2 = td.hole_w / 2.0;
    // The two top corners rounded: EXACT quarter circles of `hole_r` (true cylinders once
    // extruded), centred `hole_r` in from the sides and below the top.
    let hr = td.hole_r.max(0.0);
    let cu = td.hole_hi - hr;
    let corner = |c: (f64, f64), p: (f64, f64), q: (f64, f64)| {
        let (c, p, q) = ((c.0, z(c.1)), (p.0, z(p.1)), (q.0, z(q.1)));
        [(p, (hr > 0.0).then(|| arc_mid(c, p, q))), (q, None)]
    };
    let mut hole_pts: Vec<OPt> = vec![((-hw2, z(td.hole_lo)), None), ((hw2, z(td.hole_lo)), None)];
    hole_pts.extend(corner((hw2 - hr, cu), (hw2, cu), (hw2 - hr, td.hole_hi)));
    hole_pts.extend(corner((-hw2 + hr, cu), (-hw2 + hr, td.hole_hi), (-hw2, cu)));
    let hole = ir.extrude_x_outline(
        &clean_outline(&hole_pts),
        -td.t / 2.0 - 1.0,
        td.t / 2.0 + 1.0,
    );
    let tongue = ir.cut(plate, hole);
    // --- the seat: the base block with its slot.
    let base = ir.boxed(
        (-td.half_x, td.half_x),
        (-td.half_y, td.half_y),
        (z(td.plate), z(0.0)),
    );
    let slot_box = ir.boxed((-sx, sx), (-sy, sy), (z(td.plate + 1.0), z(-1.0)));
    let base = ir.cut(base, slot_box);
    // The arms (+x one; the −x one turned half a turn about z): an (x, u) profile extruded
    // along y. Inner face at `arm_in`, outer at `arm_out`, the hook on top (flush), the
    // outer root rounded by `root_r`.
    let (xi, xo) = (td.arm_in(), td.arm_out());
    let top_u = td.hook_top();
    let land = (td.hook_h - td.lead_h()).max(0.0);
    // The outer root: an EXACT quarter circle of `root_r` (a true cylinder once extruded)
    // from the plate's top round to the arm's outer face, centred `(xo + r, plate + r)`.
    let r = td.root_r.max(0.0);
    let (r0, r1) = ((xo + r, td.plate), (xo, td.plate + r));
    let root_arc = (r > 0.0).then(|| arc_mid((xo + r, td.plate + r), r0, r1));
    let arm_pts: Vec<OPt> = vec![
        ((xi, td.plate - eps), None),
        ((xo + r, td.plate - eps), None),
        (r0, root_arc),
        (r1, None),
        ((xo, top_u), None),
        ((xi, top_u), None),
    ];
    // The hook (narrower, centred): its flat top flush with the arm's, a vertical land at
    // the tip, the lead-in back to the arm's face; it overlaps the arm a little (one solid).
    let mut hook_pts = vec![(xi + eps, top_u), (xi - td.hook, top_u)];
    if land > 1e-3 {
        hook_pts.push((xi - td.hook, top_u - land));
    }
    hook_pts.push((xi, top_u - td.hook_h));
    hook_pts.push((xi + eps, top_u - td.hook_h));
    // (x, u) → the profile's (y, z) of `extrude_x` after a quarter turn about z: x_joint =
    // −y_profile (see below), so the profile carries (−x, z(u)).
    let flip = |(x, u): (f64, f64)| (-x, z(u));
    let prof: Vec<OPt> = arm_pts
        .iter()
        .map(|&(p, through)| (flip(p), through.map(flip)))
        .collect();
    let body = ir.extrude_x_outline(&clean_outline(&prof), -td.arm_w / 2.0, td.arm_w / 2.0);
    let hprof: Vec<(f64, f64)> = hook_pts.iter().map(|&(x, u)| (-x, z(u))).collect();
    let hook = ir.extrude_x(&hprof, -td.hook_w / 2.0, td.hook_w / 2.0);
    let arm = ir.fuse(&[body, hook]);
    // extrude_x runs along +x; a quarter turn about z turns it to run along y and maps the
    // profile's y to −x.
    let arm_a = ir.rot(arm, [0.0, 0.0, 1.0], std::f64::consts::FRAC_PI_2);
    let arm_b = ir.rot(arm_a, [0.0, 0.0, 1.0], std::f64::consts::PI);
    // The posts (+y one; the −y one turned half a turn about z): a block minus its groove,
    // whose ceiling rises 45° from the lips' inner edges to the back wall.
    let y_in = w2 - td.lip;
    let x_p = td.t / 2.0 + td.fit + td.lip_wall;
    let post = ir.boxed(
        (-x_p, x_p),
        (y_in, td.half_y),
        (z(td.top), z(td.plate - eps)),
    );
    let groove_pts = [
        (y_in - 1.0, z(td.plate - 1.0)),
        (sy, z(td.plate - 1.0)),
        (sy, z(td.ceiling + (sy - y_in))),
        (y_in, z(td.ceiling)),
        (y_in - 1.0, z(td.ceiling)),
    ];
    let groove = ir.extrude_x(&groove_pts, -sx, sx);
    let post_a = ir.cut(post, groove);
    let post_b = ir.rot(post_a, [0.0, 0.0, 1.0], std::f64::consts::PI);
    let seat = ir.fuse(&[base, arm_a, arm_b, post_a, post_b]);
    // --- the slot to cut from the receiving plate (its thickness only: the seat's arms,
    // hooks and ceilings stand above it).
    let slot = ir.boxed((-sx, sx), (-sy, sy), (z(td.plate + eps), z(-1.0)));
    (tongue, seat, slot)
}

// ---------------------------------------------------------------------------
// The analytic proofs
// ---------------------------------------------------------------------------

/// The analytic proofs of a tongue snap at its site: `assembleable` (the arms' strain and
/// the snap push, `E0728` / `E0729`), `retained` (the deeper hook's overlap `E0730`; the
/// locked pull-out by strength `E0743`), `free` (rigid within its fit play; the hooks' tips
/// clear inside the hole, `E0733`) and `lock` — the joint's own locking geometry: the arms
/// in compression bending INTO the hole, the hooks' room to click in under the ceilings and
/// the up-stop before the hole's edge reaches them (`E0744`), and the printability claim
/// (INDETERMINATE, `W0721`, for a seat not printed `+z` up or a tongue not printed flat).
#[allow(clippy::too_many_arguments)]
pub fn prove_tongue(
    spec: &JointSpec,
    ts: &TongueSpec,
    tm: f64,
    tr: f64,
    recv_mat: &'static Material,
    mover_mat: Option<&'static Material>,
    recv_across: bool,
    seat_upright: bool,
    tongue_flat: bool,
    rname: &str,
) -> AnalyticProof {
    let td = &ts.dims;
    let tol = TongueTol { tm, tr };
    let mats = TongueMats {
        recv: StrengthProps::of(recv_mat),
        mover: mover_mat
            .map(StrengthProps::of)
            .unwrap_or_else(StrengthProps::weakest_filament),
        recv_across,
        mover_across: !tongue_flat,
    };
    let e_recv = recv_mat.mechanical.youngs_modulus.value;
    let n = tongue_numbers(td, tol, e_recv, &mats);
    let m_side = crate::joint::retention_margin(&spec.sizing) / 2.0;
    let permissible = recv_mat
        .snap_strain(false, recv_across)
        .map(|q| q.value)
        .unwrap_or(0.0);
    let proof_load = LOCK_STRENGTH_SF * spec.hold;
    let snap = crate::joint::SnapNumbers {
        deflection: n.deflection,
        strain: n.strain,
        permissible,
        insertion_force: n.insertion,
        pullout_force: n.capacity,
    };
    let assembleable =
        if n.strain.is_nan() || n.strain > permissible * (1.0 + 1e-9) {
            ProofLine::fail(
                "E0728",
                Some(permissible - n.strain),
                format!(
                    "the arms of `{rname}` bend {} while the tongue passes — more than the {} \
                 permissible snap strain ({}, {})",
                    pct(n.strain),
                    pct(permissible),
                    recv_mat.ident,
                    if recv_across {
                        "across layers"
                    } else {
                        "in the layer plane"
                    }
                ),
                "print the seat with its arms in the layer plane, use a material with a higher \
             permissible strain, or size the joint with the same settings"
                    .to_string(),
            )
        } else if n.insertion > spec.max_insert * (1.0 + 1e-9) {
            ProofLine::fail(
                "E0729",
                Some(spec.max_insert - n.insertion),
                format!(
                    "snapping the tongue in needs up to {}N, more than `max_insert` {}N",
                    num(n.insertion),
                    num(spec.max_insert)
                ),
                "use a softer material for the seat, or raise `max_insert`".to_string(),
            )
        } else {
            ProofLine::pass(
                Some(permissible - n.strain),
                format!(
                "2 arms: strain {} ≤ {} permissible ({}, {}, assembled once); insertion ≤ {}N ≤ \
                 {}N (flex {}mm)",
                pct(n.strain),
                pct(permissible),
                recv_mat.ident,
                if recv_across { "across layers" } else { "in the layer plane" },
                num(n.insertion),
                num(spec.max_insert),
                num(n.deflection)
            ),
            )
        };
    let retained = if n.overlap < m_side - crate::joint::EXACT_EPS {
        ProofLine::fail(
            "E0730",
            Some(n.overlap - m_side),
            format!(
                "NOT RETAINED: the deeper hook overlaps the hole's top by only {}mm (worst case) \
                 — needs ≥ {}mm",
                num(n.overlap),
                num(m_side)
            ),
            "the parts are printed less accurately than the joint was sized for: lower their \
             tolerances, or size the joint with the same settings"
                .to_string(),
        )
    } else if n.capacity < proof_load * (1.0 - 1e-9) {
        ProofLine::fail(
            "E0743",
            Some(n.capacity - proof_load),
            format!(
                "LOCKED HOLD TOO WEAK: {} break at {}N (proven lower bound, by strength at {}% \
                 of the tabulated strength, K_t included, one hook bearing), less than {} × \
                 the required {}N{}",
                n.mode,
                num(n.capacity),
                num(100.0 * LOCK_ALLOWABLE),
                num(LOCK_STRENGTH_SF),
                num(spec.hold),
                crate::joint::hold_note(spec)
            ),
            "use a stronger material, a thicker tongue or a lower required hold; print the \
             seat with its arms in the layer plane"
                .to_string(),
        )
    } else {
        ProofLine::pass(
            Some(n.capacity - proof_load),
            format!(
                "LOCKED (its own geometry): the deeper hook overlaps the hole's top by {}mm ≥ {}mm; \
                 pull-out ≥ {}N by strength ({} first; arms ≥ {}N, hooks ≥ {}N, bar ≥ {}N, \
                 bearing ≥ {}N; {}% of the tabulated strength with K_t, one hook bearing) ≥ {} × \
                 {}N required{}",
                num(n.overlap),
                num(m_side),
                num(n.capacity),
                n.mode,
                num(n.arm),
                num(n.hook),
                num(n.bar),
                num(n.bearing),
                num(100.0 * LOCK_ALLOWABLE),
                num(LOCK_STRENGTH_SF),
                num(spec.hold),
                crate::joint::hold_note(spec)
            ),
        )
    };
    let free = if n.side_room < -crate::joint::EXACT_EPS {
        ProofLine::fail(
            "E0733",
            Some(n.side_room),
            format!(
                "the hooks reach the sides of the tongue's hole within its fit play ({}mm, worst \
                 case: the tongue shifted and twisted in its grooves) — they would bind or miss \
                 the hole",
                num(n.side_room)
            ),
            "lower the parts' tolerances, or size the joint with the same settings".to_string(),
        )
    } else if n.tip_room < -crate::joint::EXACT_EPS {
        ProofLine::fail(
            "E0733",
            Some(n.tip_room),
            format!(
                "the two hooks' tips meet inside the tongue's hole ({}mm, worst case)",
                num(n.tip_room)
            ),
            "use a thicker tongue, or lower the parts' tolerances".to_string(),
        )
    } else {
        ProofLine::pass(
            Some(n.tip_room.min(n.side_room)),
            format!(
                "RIGID within its fit play: pitch ≤ {}°, roll ≤ {}°, twist ≤ ±{}°, axial ≤ {}mm \
                 (the slot and the posts' grooves, the hooks and the ceilings — every motion \
                 stops on a rigid face); the hooks clear the hole's sides by {}mm and each other \
                 by {}mm",
                crate::joint::deg(n.play[0]),
                crate::joint::deg(n.play[1]),
                crate::joint::deg(n.play[2]),
                num(n.axial),
                num(n.side_room),
                num(n.tip_room)
            ),
        )
    };
    let lock = if n.snap_room < -crate::joint::EXACT_EPS {
        ProofLine::fail(
            "E0744",
            Some(n.snap_room),
            format!(
                "the posts' ceilings stop the tongue before its hole clears the hooks ({}mm, \
                 worst case): it cannot click in",
                num(n.snap_room)
            ),
            "lower the parts' tolerances, or size the joint with the same settings".to_string(),
        )
    } else if n.hole_room < -crate::joint::EXACT_EPS {
        ProofLine::fail(
            "E0744",
            Some(n.hole_room),
            format!(
                "pushed up to the ceilings, the hole's bottom edge reaches the hooks' lead-ins \
                 ({}mm, worst case): it could cam the arms open",
                num(n.hole_room)
            ),
            "lower the parts' tolerances, or size the joint with the same settings".to_string(),
        )
    } else if !(seat_upright && tongue_flat) {
        ProofLine::indeterminate(
            "the tongue snap's printability (the hooks' lead-ins 60° and the ceilings 45° from \
             the bed, no flat overhang) holds for a seat printed `+z` up and a tongue printed \
             flat; this seat or tongue is printed in another orientation"
                .to_string(),
            "print the seat with the joint's `+z` up (its `print_up`) and the tongue lying flat"
                .to_string(),
        )
    } else {
        ProofLine::pass(
            Some(n.snap_room.min(n.hole_room)),
            format!(
                "LOCKED by its own geometry: a pull compresses the arms and the hooks' inboard \
                 load bends them INTO the hole (the tongue props them) — no load opens them, no \
                 lock part; clicks in with {}mm to spare under the ceilings, which stop an upward \
                 push {}mm before the hole's edge reaches the hooks; printable (lead-ins 60°, \
                 ceilings 45° from the bed, no flat overhang)",
                num(n.snap_room),
                num(n.hole_room)
            ),
        )
    };
    AnalyticProof {
        setup: None,
        assembleable,
        retained,
        free,
        escape: None,
        snap: Some(snap),
        reach: None,
        lock: Some(lock),
        locked: None,
        tongue: Some(n),
    }
}

/// The joint range a tongue snap's proofs cover: its worst-case FIT PLAY (tilt = the larger
/// of pitch and roll, twist ±).
pub fn play_range(td: &TongueDims) -> JointRange {
    JointRange::Ball {
        tilt: td.play[0].max(td.play[1]),
        twist: td.play[2],
    }
}

// ---------------------------------------------------------------------------
// Kernel helpers (joint frame: +Z out of the opening, heights at −Z)
// ---------------------------------------------------------------------------

/// The space no OTHER material of the receiving part may occupy (joint frame): the tongue's
/// passage (the slot and the grooves, from below the mounting face — the insertion path —
/// up to the ceilings), the arms' outward flex room, and the hooks' room above the hole.
pub fn keep_out_receiver(
    backend: &mut impl crate::geom::GeometryBackend,
    td: &TongueDims,
    rc: f64,
) -> Option<Vec<crate::geom::Handle>> {
    let (sx, sy) = td.slot_half();
    let boxed = |backend: &mut _, x: (f64, f64), y: (f64, f64), u: (f64, f64)| {
        let h =
            crate::geom::GeometryBackend::box3(backend, x.1 - x.0, y.1 - y.0, u.1 - u.0).ok()?;
        // u → Z = −u: the box spans Z ∈ [−u1, −u0].
        crate::geom::GeometryBackend::translate(backend, h, x.0, y.0, -u.1).ok()
    };
    let path = td.tongue_top;
    let mut out = Vec::new();
    // The passage (below the mounting face: the insertion path, as long as the tongue).
    out.push(boxed(backend, (-sx, sx), (-sy, sy), (-path, td.ceiling))?);
    // The arms' flex room (outside each arm, over its length).
    let xo = td.arm_out();
    let w = td.arm_w / 2.0 + rc;
    for s in [1.0, -1.0] {
        let (a, b) = if s > 0.0 {
            (xo + 1e-3, xo + td.flex + rc)
        } else {
            (-(xo + td.flex + rc), -(xo + 1e-3))
        };
        out.push(boxed(
            backend,
            (a, b),
            (-w, w),
            (td.plate + td.root_r + 1e-3, td.hook_top() + rc),
        )?);
    }
    Some(out)
}

/// The space no OTHER material of the moving part may occupy (joint frame): the seat's
/// whole envelope above the mounting face (the moving part's body stays below it).
pub fn keep_out_mover(
    backend: &mut impl crate::geom::GeometryBackend,
    td: &TongueDims,
    rc: f64,
) -> Option<Vec<crate::geom::Handle>> {
    let x = td.keep_out_x(rc);
    let y = td.half_y + rc;
    let h = crate::geom::GeometryBackend::box3(backend, 2.0 * x, 2.0 * y, td.top + rc).ok()?;
    let h = crate::geom::GeometryBackend::translate(backend, h, -x, -y, -(td.top + rc)).ok()?;
    Some(vec![h])
}

/// The CERTIFIED insertion interference (joint frame): the hooks, which the tongue's faces
/// cam aside (the arms flex) while it passes — the receiving part's only material its
/// withdrawal may sweep through.
pub fn certified_region(
    backend: &mut impl crate::geom::GeometryBackend,
    td: &TongueDims,
    tol: f64,
) -> Option<crate::geom::Handle> {
    let xi = td.arm_in();
    let w = td.hook_w / 2.0 + tol;
    let u0 = td.hook_top() - td.hook_h - tol;
    let u1 = td.hook_top() + tol;
    let mut parts = Vec::new();
    for s in [1.0, -1.0] {
        let (a, b) = if s > 0.0 {
            (xi - td.hook - tol, xi + 1e-3)
        } else {
            (-(xi + 1e-3), -(xi - td.hook - tol))
        };
        let h = crate::geom::GeometryBackend::box3(backend, b - a, 2.0 * w, u1 - u0).ok()?;
        parts.push(crate::geom::GeometryBackend::translate(backend, h, a, -w, -u1).ok()?);
    }
    let first = parts[0];
    crate::geom::GeometryBackend::fuse(backend, first, parts[1]).ok()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::discharge::Status;
    use crate::joint::{joint_sites, prove_analytic};
    use crate::pipeline::compile;

    fn pla() -> &'static Material {
        crate::material::material_by_ident("pla").expect("pla")
    }

    fn codes(r: &crate::pipeline::CompileResult) -> Vec<String> {
        r.diagnostics
            .iter()
            .filter_map(|d| d.code.clone())
            .collect()
    }

    fn sized(t: f64, hold: f64, max_insert: f64) -> (JointDims, TongueDims) {
        let mut fuel = u64::MAX;
        size_tongue(
            &TongueRequest {
                t,
                plate: 5.0,
                material: Some(pla()),
                hold: Some(hold),
                max_insert: Some(max_insert),
            },
            &FdmSettings::defaults(),
            &mut fuel,
        )
        .expect("sizes")
    }

    /// The conveyor's paddle on an A link in miniature: a 5 mm plate (the link's base, its
    /// underside at z = 0) carrying the seat, and a paddle (a stem, then a pusher) on the
    /// tongue, printed lying flat.
    fn paddle(builder: &str, extra: &str) -> String {
        format!(
            "fn main() {{
                process fdm;
                let j = {builder};
                let plate = move(box(40mm, 14mm, 5mm), -20mm, -7mm, 0mm);
                let seat = j.seat;
                let link = fuse(cut(plate, j.slot), seat);
                link.material = pla;
                let t = j.tongue;
                let stem = move(box(5mm, 3mm, 4mm), -2.5mm, -1.5mm, -4mm);
                let pusher = move(box(5mm, 20mm, 16mm), -2.5mm, -10mm, -20mm);
                let paddle = fuse(pusher, stem, t);
                paddle.material = pla;
                paddle.print_up = (1, 0, 0);
                {extra}
                joint(seat, t);
                emit assembly(link, paddle);
            }}"
        )
    }

    const B12: &str = "tongue_joint(5mm, 5mm, snap_locked, pla, 26N, 50N)";

    fn proof(src: &str) -> (AnalyticProof, crate::ir::Design) {
        let r = compile(src);
        let d = r
            .design
            .clone()
            .unwrap_or_else(|| panic!("{:?}", r.diagnostics));
        let graph = crate::assembly::build_graph(&d);
        let sites = joint_sites(&d, &graph);
        assert_eq!(sites.len(), 1, "{:?}", r.diagnostics);
        (prove_analytic(&d.joints[0], &sites[0]), d)
    }

    #[test]
    fn the_conveyors_paddle_tongue_sizes_into_the_reserved_envelope() {
        // B12: a 5 mm paddle, a 5 mm chain-link base, 26 N hold, ≤ 50 N per snap.
        let (dm, td) = sized(5.0, 26.0, 50.0);
        let n = tongue_numbers(
            &td,
            TongueTol { tm: 0.2, tr: 0.2 },
            pla().mechanical.youngs_modulus.value,
            &TongueMats {
                recv: StrengthProps::of(pla()),
                mover: StrengthProps::of(pla()),
                recv_across: true,
                mover_across: false,
            },
        );
        assert!(n.capacity >= 1.25 * 26.0, "{n:?}");
        assert!(n.insertion <= 50.0, "{n:?}");
        // The conveyor's keep-out: |y| ≤ 6, |x| ≤ 6.86 (the arms' flex room included).
        assert!(td.half_y <= 6.0, "{td:?}");
        assert!(td.keep_out_x(0.3) <= 6.86, "{td:?}");
        assert_eq!(dm.mover_top, 0.0);
        // Rigid within a small play.
        assert!(
            n.play[0] < 2.5f64.to_radians() && n.play[2] < 8f64.to_radians(),
            "{n:?}"
        );
    }

    #[test]
    fn the_paddle_tongue_proves_locked_rigid_and_holds_every_dof() {
        let s = paddle(B12, "");
        let r = compile(&s);
        assert!(r.accepted(), "{:?}", r.diagnostics);
        // Only the honest fit-play note.
        assert_eq!(codes(&r), vec!["W0725".to_string()], "{:?}", r.diagnostics);
        let (p, d) = proof(&s);
        assert_eq!(p.status(), Status::Pass, "{p:#?}");
        let n = p.tongue.expect("tongue numbers");
        assert!(n.capacity >= 1.25 * 26.0 && n.insertion <= 50.0, "{n:?}");
        assert!(
            p.retained.detail.contains("LOCKED"),
            "{}",
            p.retained.detail
        );
        assert!(p.free.detail.contains("RIGID"), "{}", p.free.detail);
        let lock = p.lock.expect("lock line");
        assert!(
            lock.detail.contains("bends them INTO the hole"),
            "{}",
            lock.detail
        );
        // A rigid attachment: every DOF removed, nothing loose.
        assert!(d
            .connectors
            .iter()
            .any(|c| matches!(c.kind, crate::ir::ConnectorKind::Peg { .. })));
        let graph = crate::assembly::build_graph(&d);
        let solved = crate::assembly::solve(&d, &graph);
        assert!(!crate::assembly::loose_parts(&d, &graph, &solved).has_loose());
        assert!(d.joints[0].label().starts_with("tongue snap_locked"));
    }

    #[test]
    fn a_tongue_printed_on_its_edge_is_indeterminate_and_a_weak_seat_is_e0743() {
        // Not printed flat: the printability claim does not cover it (W0721).
        let (p, _) = proof(&paddle(B12, "paddle.print_up = (0, 0, 1);"));
        assert_eq!(
            p.lock.as_ref().map(|l| l.status),
            Some(Status::Indeterminate)
        );
        // Sized for PLA at 26 N, the seat's link printed in weaker ABS: the arms break first.
        let (p, _) = proof(&paddle(B12, "link.material = abs;"));
        assert_eq!(p.retained.code, "E0743", "{:#?}", p.retained);
        assert!(
            p.retained.detail.contains("by strength"),
            "{}",
            p.retained.detail
        );
    }

    #[test]
    fn tongue_sizing_and_style_failures() {
        // A tongue is locked by its geometry: `snap` is E0721.
        let r = compile(&paddle("tongue_joint(5mm, 5mm, snap, pla, 26N, 50N)", ""));
        assert!(
            codes(&r).contains(&"E0721".to_string()),
            "{:?}",
            r.diagnostics
        );
        // Too thin for its two hooks: E0722.
        let r = compile(&paddle(
            "tongue_joint(1.5mm, 5mm, snap_locked, pla, 26N, 50N)",
            "",
        ));
        assert!(
            codes(&r).contains(&"E0722".to_string()),
            "{:?}",
            r.diagnostics
        );
        // A hold no arm reaches at the insertion limit: E0722 naming the limit.
        let r = compile(&paddle(
            "tongue_joint(5mm, 5mm, snap_locked, pla, 400N, 50N)",
            "",
        ));
        assert!(
            codes(&r).contains(&"E0722".to_string()),
            "{:?}",
            r.diagnostics
        );
        // Wrong argument types: E0720.
        let r = compile(&paddle("tongue_joint(5mm, 5deg, snap_locked)", ""));
        assert!(
            codes(&r).contains(&"E0720".to_string()),
            "{:?}",
            r.diagnostics
        );
        // A field it does not have: E0724.
        let r = compile(
            "fn main() { process fdm; let j = tongue_joint(5mm, 5mm, snap_locked); emit j.lock; }",
        );
        assert!(
            codes(&r).contains(&"E0724".to_string()),
            "{:?}",
            r.diagnostics
        );
    }

    /// The Pareto points the conveyor chooses from (PLA, 5 mm plate): the tongue's thickness
    /// and hold vs the seat's envelope, the snap push and the play — every one proven.
    /// Printed for the report (`cargo test … tongue_pareto -- --nocapture`).
    #[test]
    fn tongue_pareto_points_all_prove() {
        for (t, hold, max_insert) in [
            (5.0, 26.0, 50.0),
            (4.0, 26.0, 50.0),
            (6.0, 26.0, 50.0),
            (5.0, 13.0, 50.0),
            (5.0, 40.0, 50.0),
            (5.0, 26.0, 30.0),
        ] {
            let b = format!("tongue_joint({t}mm, 5mm, snap_locked, pla, {hold}N, {max_insert}N)");
            let (p, d) = proof(&paddle(&b, ""));
            assert_eq!(p.status(), Status::Pass, "{b}: {p:#?}");
            let n = p.tongue.expect("tongue");
            let td = d.joints[0].tongue().expect("tongue").dims;
            eprintln!(
                "t {t} hold {hold}N max_insert {max_insert}N: locked ≥ {:.1}N ({}), insertion ≤ \
                 {:.1}N, seat |x| ≤ {:.2} (keep-out {:.2}) |y| ≤ {:.2} height {:.1} mm, tongue \
                 {:.1} × {:.1} mm, arms {:.2} × {:.2} × {:.1}, play pitch {:.2}° twist {:.2}° axial \
                 {:.2} mm",
                n.capacity,
                n.mode,
                n.insertion,
                td.half_x,
                td.keep_out_x(0.3),
                td.half_y,
                td.top,
                td.width,
                td.tongue_top,
                td.arm_t,
                td.arm_w,
                td.arm_len,
                n.play[0].to_degrees(),
                n.play[2].to_degrees(),
                n.axial
            );
        }
    }
}
