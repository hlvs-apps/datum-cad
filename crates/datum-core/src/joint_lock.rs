//! POSITIVELY LOCKED SNAP JOINTS (W5c) — `ball_joint(…, snap_locked, …)` and the rigid
//! snap peg `peg_joint(…)`: a ball snaps into its socket SOFTLY (an elastic snap, as
//! [`crate::joint`]'s `snap`), then a LOCK COLLAR slid up over the finger tips stops the
//! fingers from spreading, so the ball is retained by the hooks' STRENGTH (bending of the
//! finger roots across the layers, shear of the hook ledges) instead of their stiffness.
//!
//! ## Why
//!
//! An elastic snap's proven pull-out is a small fraction of its insertion force (the
//! fingers ride a single hook edge at worst-case tolerances): a Ø14 PLA snap ball reaches
//! ~1 N at ≤ 80 N of insertion. A chain lifted by one link needs ~24 N per joint. Locking
//! the fingers decouples the two: insertion stays a soft snap, retention is a strength.
//!
//! ## The design (one builder, every number derived from the print process)
//!
//! The receiver (`j.socket`) is the snap socket of [`crate::joint`] with three changes:
//!
//!  - its hook OPENING is smaller by the collar's worst-case gap on both sides, so the
//!    ball is still retained by the margin when the locked fingers are pushed out against
//!    the collar;
//!  - every third finger position is a DETENT PAWL instead of a hook finger: a finger
//!    without a hook (it never touches the ball), bonded to the rigid seat (the cup) below
//!    `pawl_root` and free above it (the cup is notched behind it so it can flex inward),
//!    carrying a DETENT BUMP (a 30° lead-in underneath, a 45° top) and above it a STOP
//!    LEDGE (a flat, ≤ 1 mm underside — rigid from below — and a 30° lead-in on top);
//!  - the base is a FLANGE as wide as the collar (the collar's parking floor).
//!
//! The lock (`j.lock`, its own printed part — a plain ring, printed flat with no overhang
//! and its hoop in the layer plane) is a tube whose bore fits over the finger tips with
//! the running clearance, with a POCKET over each pawl. It is CAPTIVE from the moment it is
//! parked: it is pushed down over the finger tips BEFORE the ball (the pawls flex inward
//! over their 30° / 45° tops; the hook fingers never flex — the bore clears them) and can
//! then neither come back up (the pawls' flat ledges catch its bottom band) nor fall off
//! the bottom (the flange). Order of assembly: PARK the collar (pre-assembly), SNAP the
//! ball in (the parked collar is clear of the spreading fingers — proven), then LOCK: slide
//! the collar up until its bottom band clicks over the detent bumps and stops at the
//! ledges. Locked, the band is trapped between the bumps (below: an elastic detent proven
//! to hold ≥ [`LOCK_INCIDENTAL_N`]) and the ledges (above: rigid); the bore covers the
//! finger tips, whose outer top corners bear on its cylinder — a RADIAL contact, so the
//! fingers' outward push makes no force along the axis (nothing pushes the collar off).
//! A peg (`peg_joint`) is the same locked ball socket with three of the special positions
//! left EMPTY as key slots and three radial KEY FINS on the peg (at 120°): every rotation
//! is blocked, so the joint is rigid.
//!
//! ## Why a loose (captive) collar and not a print-in-place one
//!
//! A collar printed in place around the socket would float over its parking floor on a
//! `print_in_place_clearance` air gap: its first layer is a ring printed onto nothing — an
//! unsupported overhang FDM cannot print. The loose collar prints flat (no overhang at all,
//! its hoop — the load path — in the strongest direction) and is captive anyway once
//! parked. The detent needs an elastic element that deflects into FREE space: the hook
//! fingers cannot (the seated ball blocks their inward motion within the tolerance stack),
//! so dedicated pawls do it.
//!
//! Every value is a closed-form, worst-case bound at each part's resolved tolerance; see
//! [`locked_numbers`], [`detent_numbers`] and [`prove_lock`].

use crate::discharge::Status;
use crate::ir::{Design, ShapeId};
use crate::joint::{
    deg, num, pct, retention_margin, section_worst, shell, size_tolerance, snap_numbers_with,
    FingerNumbers, Ir, JointBuildError, JointDims, JointKind, JointRange, JointRequest, JointSpec,
    ProofLine, MU_MAX, SECANT_FACTOR,
};
use crate::material::Material;
use crate::process::FdmSettings;
use crate::span::Span;

// ---------------------------------------------------------------------------
// Constants (documented engineering choices, not fit dimensions)
// ---------------------------------------------------------------------------

/// The fraction of the hook fingers that carry a locked pull (the strength proof divides
/// the pull by `LOCK_LOAD_SHARE × hook fingers`) [estimated]: the hooks are printed in
/// the same layers, so their heights match; the in-plane scatter of the hook edges is
/// taken up by the fingers' bending compliance before any finger reaches its strength —
/// half of them bearing is the conservative reading.
pub const LOCK_LOAD_SHARE: f64 = 0.5;

/// The incidental axial load (N) the collar's detent must hold against [estimated: ≈ 200
/// times the weight of a Ø14 joint's collar — a knock or a brushing finger; the collar is
/// not a handle]. The fingers' own push on the locked collar is radial (no axial part), so
/// nothing else acts on it.
pub const LOCK_INCIDENTAL_N: f64 = 0.8;

/// The largest push (as a fraction of the joint's `max_insert`) that sliding the collar
/// into its locked position may need [estimated: the collar is pushed with the fingertips
/// after the snap, about half a thumb press].
pub const LOCK_PUSH_FRACTION: f64 = 0.5;

/// The radial growth of the collar under the locked hold that the hook opening is sized
/// for (mm); the hoop proof bounds the real growth against it.
pub const LOCK_HOOP_ALLOWANCE_MM: f64 = 0.05;

/// The lead-in of the detent bump's underside and the stop ledge's top, from the joint
/// axis (30°: printable as an overhang, and a gentle cam).
pub const LOCK_LEAD_DEG: f64 = 30.0;

/// The detent bump's top face (the HOLD face), from the joint axis.
pub const LOCK_HOLD_DEG: f64 = 45.0;

/// The collar overlaps the finger tips over this many shell depths.
pub const LOCK_BAND_SHELLS: f64 = 2.0;

/// The fewest finger positions of a locked socket (a third are pawls / key slots).
pub const LOCK_POSITIONS_MIN: u32 = 12;

/// The fewest finger positions of a peg's socket (three key slots + three pawls).
pub const PEG_POSITIONS_MIN: u32 = 18;

/// The most finger positions a locked socket gets.
pub const LOCK_POSITIONS_MAX: u32 = 24;

// ---------------------------------------------------------------------------
// The spec extension carried in the IR
// ---------------------------------------------------------------------------

/// What a joint spec carries beyond the elastic builders ([`JointSpec::ext`]). Empty
/// (`Default`) for every `keyed` / `snap` / `snap_repeated` joint, so their IR dump is
/// unchanged.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct JointExt {
    /// The lock of a `snap_locked` ball joint / a peg.
    pub lock: Option<LockSpec>,
    /// A rigid snap PEG (`peg_joint`): key fins in key slots, no free rotation.
    pub peg: bool,
}

impl JointExt {
    /// Whether nothing is carried (an elastic joint).
    pub fn is_empty(&self) -> bool {
        self.lock.is_none() && !self.peg
    }
}

/// The lock of a locked joint: its derived dimensions and the collar feature shape (in
/// the joint frame, in its LOCKED position).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LockSpec {
    /// The derived lock geometry.
    pub dims: LockDims,
    /// The collar feature (`j.lock`).
    pub shape: ShapeId,
}

/// The derived geometry of a locked socket and its collar (mm / rad, joint frame, the
/// collar LOCKED). Every value derives from the request and the sizing settings.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LockDims {
    /// Finger positions around the socket (= [`JointDims::fingers`]).
    pub positions: u32,
    /// Hook fingers (they hold the ball).
    pub hook_fingers: u32,
    /// Detent pawls.
    pub pawls: u32,
    /// Peg key slots (empty positions, a key fin each). 0 for a ball.
    pub key_slots: u32,
    /// The collar bore's radial gap over the finger tips (design).
    pub gap: f64,
    /// The pawls' bonded root (`z`): below it a pawl is fused to the cup.
    pub pawl_root: f64,
    /// The radius the cup is notched to behind each pawl (above `pawl_root`).
    pub notch_r: f64,
    /// The cup rim `z`.
    pub cup_z: f64,
    /// The crest radius of the pawls' detent bumps and stop ledges.
    pub r_bump: f64,
    /// The detent bump: underside start (at the finger face), crest bottom, crest top,
    /// top (at the finger face).
    pub z_bump: [f64; 4],
    /// The stop ledge: flat underside, crest top, top of the pawl (at the finger face).
    pub z_ledge: [f64; 3],
    /// The collar's bore = its bottom band's inner radius (`r_o + gap`).
    pub r_bore: f64,
    /// The pockets' radius (over the pawls).
    pub r_pocket: f64,
    /// The pockets' angular half-width (rad).
    pub pocket_half: f64,
    /// The collar's outer radius (= the flange's).
    pub r_outer: f64,
    /// The collar (LOCKED): bottom, band top (= pockets' bottom), top.
    pub z_collar: [f64; 3],
    /// The flange top (`z`): the collar's parking floor.
    pub z_flange: f64,
    /// The collar's slide from its open (parked) position up to the locked one.
    pub travel: f64,
    /// Peg key fins: thickness, outer radius, bottom `z`. All 0 for a ball.
    pub fin: [f64; 3],
}

impl LockDims {
    /// The `z` of the centre of the detent bump's crest (the pawl's load point).
    pub fn bump_crest(&self) -> f64 {
        (self.z_bump[1] + self.z_bump[2]) / 2.0
    }
    /// The pawls' free length (bonded root to the bump crest).
    pub fn pawl_len(&self) -> f64 {
        self.bump_crest() - self.pawl_root
    }
    /// The collar's height.
    pub fn collar_height(&self) -> f64 {
        self.z_collar[2] - self.z_collar[0]
    }
    /// Whether position `k` is a pawl.
    pub fn is_pawl(&self, k: u32, peg: bool) -> bool {
        special_kind(k, peg) == Some(Special::Pawl)
    }
    /// Whether position `k` is a key slot (a peg's).
    pub fn is_key(&self, k: u32, peg: bool) -> bool {
        special_kind(k, peg) == Some(Special::Key)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Special {
    Pawl,
    Key,
}

/// Every third position is special: all pawls for a ball; key slots and pawls
/// alternating for a peg (key slots at `k ≡ 0 mod 6`, at 120° with 18 positions).
fn special_kind(k: u32, peg: bool) -> Option<Special> {
    if !k.is_multiple_of(3) {
        return None;
    }
    if peg && k.is_multiple_of(6) {
        Some(Special::Key)
    } else {
        Some(Special::Pawl)
    }
}

/// The centre angle of finger position `k` (rad, from `+X`).
pub fn position_angle(k: u32, n: u32) -> f64 {
    std::f64::consts::TAU * k as f64 / n.max(1) as f64
}

/// The half-angle of one finger's ring segment (the gap between neighbours is the slit
/// width at the finger's inner radius).
pub fn finger_half_angle(dm: &JointDims) -> f64 {
    std::f64::consts::PI / dm.fingers.max(1) as f64 - (dm.slit / 2.0) / dm.finger_ri
}

// ---------------------------------------------------------------------------
// Material numbers
// ---------------------------------------------------------------------------

/// The strength / stiffness numbers a lock proof reads from a material (MPa).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StrengthProps {
    /// Across-layer tensile strength.
    pub sigma_z: f64,
    /// In-plane tensile strength.
    pub sigma_xy: f64,
    /// Interlayer shear strength.
    pub tau: f64,
    /// Young's modulus.
    pub e: f64,
}

impl StrengthProps {
    /// The material's own numbers.
    pub fn of(m: &Material) -> StrengthProps {
        let k = m.mechanical;
        StrengthProps {
            sigma_z: k.tensile_strength_z.value,
            sigma_xy: k.tensile_strength_xy.value,
            tau: k.interlayer_shear_strength.value,
            e: k.youngs_modulus.value,
        }
    }
    /// The weakest FDM filament in every field (an unnamed material at sizing).
    pub fn weakest_filament() -> StrengthProps {
        let mut out = StrengthProps {
            sigma_z: f64::INFINITY,
            sigma_xy: f64::INFINITY,
            tau: f64::INFINITY,
            e: f64::INFINITY,
        };
        for m in crate::material::MATERIALS
            .iter()
            .filter(|m| m.fdm_filament())
        {
            let p = StrengthProps::of(m);
            out.sigma_z = out.sigma_z.min(p.sigma_z);
            out.sigma_xy = out.sigma_xy.min(p.sigma_xy);
            out.tau = out.tau.min(p.tau);
            out.e = out.e.min(p.e);
        }
        out
    }
}

/// The stiffest FDM filament's Young's modulus (the insertion / engagement UPPER bounds
/// of an unnamed material).
fn stiffest_filament_e() -> f64 {
    crate::material::MATERIALS
        .iter()
        .filter(|m| m.fdm_filament())
        .map(|m| m.mechanical.youngs_modulus.value)
        .fold(0.0, f64::max)
}

// ---------------------------------------------------------------------------
// The locked retention (strength) and the elastic numbers of the hook fingers
// ---------------------------------------------------------------------------

/// The worst-case LOCKED numbers of a locked socket.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LockedNumbers {
    /// The proven locked pull-out capacity (N): the smallest of the mode capacities.
    pub capacity: f64,
    /// The limiting mode.
    pub mode: &'static str,
    /// Mode capacities (N): finger root (bending + tension), hook ledge shear, collar
    /// hoop, neck tension.
    pub root: f64,
    /// Hook ledge shear capacity (N).
    pub ledge: f64,
    /// Collar hoop capacity (N).
    pub hoop: f64,
    /// Neck tension capacity (N).
    pub neck: f64,
    /// The worst-case radial gap the locked fingers can open by (mm), hoop growth at
    /// the required hold included.
    pub gap: f64,
    /// The ball's overhang over the opening with the fingers pushed out to the collar
    /// (mm, on the diameter, worst case).
    pub overlap: f64,
    /// The collar's radial growth at the required hold (mm).
    pub growth: f64,
}

/// The tolerances one locked proof works with: the mover's, the receiver's and the
/// lock's size tolerance (±, on a size).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LockTol {
    /// Mover (ball / peg).
    pub tm: f64,
    /// Receiver (socket).
    pub tr: f64,
    /// Lock (collar).
    pub tl: f64,
}

/// The materials and print orientations one locked proof works with.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LockMats {
    /// The receiver's (fingers, pawls).
    pub recv: StrengthProps,
    /// The collar's.
    pub lock: StrengthProps,
    /// The mover's (the neck).
    pub mover: StrengthProps,
    /// The fingers bend / pull across the receiver's layers (its joint axis has a
    /// vertical component in its print frame).
    pub across: bool,
    /// The collar's hoop crosses its layers (its axis is not vertical in its print).
    pub lock_across: bool,
}

/// The collar's hoop section that carries the locked fingers' push (mm²), worst case:
/// the wall outside the pockets over the height above the band.
fn hoop_area(ld: &LockDims, tl: f64) -> f64 {
    let t = (ld.r_outer - ld.r_pocket - tl).max(0.0);
    let h = (ld.z_collar[2] - ld.z_collar[1] - tl).max(0.0);
    t * h
}

/// THE LOCKED RETENTION of a locked socket, worst case (every size at its worst within
/// its part's tolerance), per newton of pull:
///
///  - GEOMETRY: with the collar locked the hook fingers can spread only by the collar's
///    gap (`gap + (tl + tr)/2` + the collar's hoop growth); the ball (at −tol) must still
///    overhang that opening (at +tol) by the margin — checked by the caller.
///  - FINGER ROOT (across layers when the joint axis is vertical in the receiver's
///    print): the pull, shared by [`LOCK_LOAD_SHARE`] of the hook fingers, loads each
///    finger in tension `F` at the hook edge, which sits `e` inside the finger centroid,
///    and radially by `F / tan α'` (the sphere's contact normal at the edge, α' its
///    latitude, worst-case smallest) reacted by the collar at the finger's top corner
///    `Δz` above the edge. The root carries `F/A + M c / I` with `M` the largest of
///    `F e_max − (F/tan α'_max) Δz_min` and `(F/tan α'_min) Δz_max − F e_min` (thin
///    section, ring segment).
///  - HOOK LEDGE SHEAR: `F` over the ledge's section at the edge (height × arc) against
///    the interlayer shear strength.
///  - COLLAR HOOP: the fingers' total radial push `P / tan α'_min` as a ring load —
///    hoop tension `P / (2π tan α'_min)` over the wall outside the pockets.
///  - NECK: the pull over the thin neck, across layers.
///
/// `capacity` is the smallest mode capacity (each linear in the pull). A finger section
/// or geometry outside the model reads `0`.
pub fn locked_numbers(
    dm: &JointDims,
    ld: &LockDims,
    t: LockTol,
    hold: f64,
    mats: &LockMats,
) -> LockedNumbers {
    let n_h = ld.hook_fingers.max(1) as f64;
    let per = 1.0 / (LOCK_LOAD_SHARE * n_h);
    let a_hoop = hoop_area(ld, t.tl);
    let r_min = (dm.d - t.tm) / 2.0;
    let rho_lo = (dm.opening - t.tr) / 2.0;
    let r_max = (dm.d + t.tm) / 2.0;
    // The contact latitude at its smallest: the fingers out against the collar (with the
    // full hoop allowance), the ball small. Then the real hoop growth at `hold`.
    let tan_at = |gap: f64| -> Option<f64> {
        let rho = (dm.opening + t.tr) / 2.0 + gap;
        (r_min > rho).then(|| (r_min * r_min - rho * rho).sqrt() / rho)
    };
    let gap0 = ld.gap + (t.tl + t.tr) / 2.0;
    let tan_bound = tan_at(gap0 + LOCK_HOOP_ALLOWANCE_MM).or_else(|| tan_at(gap0));
    let hoop_allow = if mats.lock_across {
        mats.lock.sigma_z
    } else {
        mats.lock.sigma_xy
    };
    let growth = match tan_bound {
        Some(tn) if a_hoop > 0.0 && mats.lock.e > 0.0 => {
            let sigma = hold / (std::f64::consts::TAU * tn * a_hoop);
            sigma / mats.lock.e * ld.r_bore
        }
        _ => f64::INFINITY,
    };
    let gap = gap0 + growth;
    let overlap = (dm.d - t.tm) - (dm.opening + t.tr) - 2.0 * gap;
    let zero = LockedNumbers {
        capacity: 0.0,
        mode: "the ball passes the locked opening",
        root: 0.0,
        ledge: 0.0,
        hoop: 0.0,
        neck: 0.0,
        gap,
        overlap,
        growth,
    };
    let Some(tan_min) = tan_at(gap) else {
        return zero;
    };
    let tan_max = if r_max > rho_lo && rho_lo > 0.0 {
        (r_max * r_max - rho_lo * rho_lo).sqrt() / rho_lo
    } else {
        return zero;
    };
    // Finger root.
    let (i_min, c, a_min) = section_worst(dm, JointKind::Ball, t.tr, false);
    let e_max = (dm.finger_ri + (dm.finger_t + t.tr) / 2.0) - (dm.opening - t.tr) / 2.0;
    let e_min = ((dm.finger_ri + (dm.finger_t - t.tr) / 2.0) - (dm.opening + t.tr) / 2.0).max(0.0);
    let dz = dm.lip_top - dm.hook_z;
    let (dz_min, dz_max) = ((dz - t.tr).max(0.0), dz + t.tr);
    let m = (per * e_max - per / tan_max * dz_min)
        .max(per / tan_min * dz_max - per * e_min)
        .max(0.0);
    let s_root = per / a_min.max(1e-12) + m * c / i_min.max(1e-12);
    let root_allow = if mats.across {
        mats.recv.sigma_z
    } else {
        mats.recv.sigma_xy
    };
    let root = root_allow / s_root;
    // Hook ledge shear at the edge.
    let h_e = (dm.lip_top - dm.hook_z - t.tr).max(0.0);
    let w_e =
        (2.0 * rho_lo * std::f64::consts::PI / dm.fingers.max(1) as f64 - dm.slit - t.tr).max(0.0);
    let ledge = if h_e * w_e > 0.0 {
        mats.recv.tau * h_e * w_e / per
    } else {
        0.0
    };
    // Collar hoop.
    let hoop = if a_hoop > 0.0 {
        hoop_allow * std::f64::consts::TAU * tan_min * a_hoop
    } else {
        0.0
    };
    // Neck tension (across layers: conservative for any print orientation).
    let neck_d = (dm.neck_d - t.tm).max(0.0);
    let neck = mats.mover.sigma_z * std::f64::consts::PI * neck_d * neck_d / 4.0;
    let modes = [
        (root, "the finger roots (bending + tension)"),
        (ledge, "the hook ledges (shear)"),
        (hoop, "the collar's hoop"),
        (neck, "the neck (tension)"),
    ];
    let (capacity, mode) =
        modes
            .iter()
            .copied()
            .fold((f64::INFINITY, ""), |a, b| if b.0 < a.0 { b } else { a });
    LockedNumbers {
        capacity: if overlap > 0.0 { capacity } else { 0.0 },
        mode,
        root,
        ledge,
        hoop,
        neck,
        gap,
        overlap,
        growth,
    }
}

/// The hook fingers' elastic snap numbers of a locked socket ([`snap_numbers_with`] with
/// the forces of the HOOK fingers only — the pawls never touch the ball, the key slots
/// hold nothing).
pub fn hook_snap_numbers(dm: &JointDims, ld: &LockDims, tm: f64, tr: f64, e: f64) -> FingerNumbers {
    let mut f = snap_numbers_with(dm, JointKind::Ball, tm, tr, e);
    let share = ld.hook_fingers as f64 / dm.fingers.max(1) as f64;
    f.insertion *= share;
    f.pullout *= share;
    f
}

/// The largest closing-moment ratio `λ = k e / L` of the snap model while the ball
/// passes (it fills out the fingers' deflection curve toward the root).
fn closing_ratio(dm: &JointDims, tm: f64, tr: f64) -> f64 {
    let l_min = (dm.finger_len - tr).max(1e-6);
    let ecc = ((dm.finger_ri + (dm.finger_t + tr) / 2.0) - (dm.opening - tr) / 2.0).max(0.0);
    let (rmax, romin) = ((dm.d + tm) / 2.0, ((dm.opening - tr) / 2.0).max(1e-6));
    let tan_first = (rmax * rmax - romin * romin).max(0.0).sqrt() / romin;
    if MU_MAX * tan_first >= 1.0 {
        return f64::INFINITY;
    }
    let k = (MU_MAX + tan_first) / (1.0 - MU_MAX * tan_first);
    k * ecc / l_min
}

/// The fingers' outward deflection at height `z` while the ball passes the hooks (upper
/// bound): `δ x² (3 − x − 3λ) / (2 − 3λ)`, `x` = the height above the root over the beam
/// length — the tip force with the largest closing moment fills the curve out most.
fn snap_deflection_at(dm: &JointDims, tm: f64, tr: f64, z: f64) -> f64 {
    let delta = ((dm.d + tm) - (dm.opening - tr)) / 2.0;
    let l_min = (dm.finger_len - tr).max(1e-6);
    let x = ((z - dm.finger_root + tr) / l_min).clamp(0.0, 1.0);
    let lam = closing_ratio(dm, tm, tr);
    if !(lam.is_finite() && 3.0 * lam < 1.8) {
        return delta;
    }
    (delta * x * x * (3.0 - x - 3.0 * lam) / (2.0 - 3.0 * lam)).clamp(0.0, delta)
}

// ---------------------------------------------------------------------------
// The detent pawls
// ---------------------------------------------------------------------------

/// The worst-case numbers of the collar's detent (the pawls).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DetentNumbers {
    /// Lower bound of the force that pulls the locked collar down over the bumps (N).
    pub hold: f64,
    /// Upper bound of the push that slides the collar up into the lock (N).
    pub engage: f64,
    /// Upper bound of the push that parks the collar (down over the bumps, N).
    pub park: f64,
    /// Upper bound of the pawls' bending strain (passing the bumps).
    pub strain: f64,
    /// The smallest radial room left inside a fully flexed pawl (mm, ≥ 0 to pass).
    pub room: f64,
    /// The bumps' interference with the collar's band: smallest and largest (mm).
    pub interference: (f64, f64),
}

/// The DETENT of a locked socket, worst case: each pawl is a ring-segment cantilever
/// (the fingers' section) from its bonded root to the bump crest, flexed INWARD by the
/// bump's interference with the collar's band. HOLD (lower bound): frictionless on the
/// 45° top face, the thin / long pawl, the secant modulus, the axial force's moment
/// ignored (it stiffens the pawl here: ignoring it is the lower bound). ENGAGE / PARK
/// (upper bounds): the thick / short pawl, friction `μ ≤` [`MU_MAX`] on the 30° lead-in
/// (engage, collar up) / the 45° top (park, collar down), the moment ignored (it softens
/// the pawl here: ignoring it is the upper bound). The strain adds the axial part.
/// `room`: the flexed pawl's inner face must stay clear of the cavity (the ball's
/// envelope) and of the notched cup.
pub fn detent_numbers(
    dm: &JointDims,
    ld: &LockDims,
    tr: f64,
    tl: f64,
    e: f64,
    e_hi: f64,
) -> DetentNumbers {
    let n_p = ld.pawls as f64;
    let i_min = ld.r_bump - ld.r_bore - (tr + tl) / 2.0;
    let i_max = ld.r_bump - ld.r_bore + (tr + tl) / 2.0;
    let (i_lo, c_hi, a_hi) = {
        let (_, c, a) = section_worst(dm, JointKind::Ball, tr, true);
        let (i, _, _) = section_worst(dm, JointKind::Ball, tr, false);
        (i, c, a)
    };
    let (i_hi, _, _) = section_worst(dm, JointKind::Ball, tr, true);
    let l = ld.pawl_len();
    let (l_min, l_max) = ((l - tr).max(1e-6), l + tr);
    let k_lo = 3.0 * e * SECANT_FACTOR * i_lo / l_max.powi(3);
    let k_hi = 3.0 * e_hi * i_hi / l_min.powi(3);
    let tan_hold = LOCK_HOLD_DEG.to_radians().tan();
    let tan_lead = LOCK_LEAD_DEG.to_radians().tan();
    let cam = |tn: f64| -> f64 {
        if MU_MAX * tn >= 1.0 {
            f64::INFINITY
        } else {
            (MU_MAX + tn) / (1.0 - MU_MAX * tn)
        }
    };
    let hold = (n_p * tan_hold * k_lo * i_min).max(0.0);
    let p_hi = k_hi * i_max.max(0.0);
    let engage = n_p * cam(tan_lead) * p_hi;
    let park = n_p * cam(tan_hold) * p_hi;
    let strain =
        3.0 * i_max.max(0.0) * c_hi / (l_min * l_min) + cam(tan_hold) * p_hi / (e_hi * a_hi);
    let face = dm.finger_ri - tr / 2.0 - i_max.max(0.0);
    let room = (face - (dm.cavity_d / 2.0 + tr / 2.0)).min(face - (ld.notch_r + tr / 2.0));
    DetentNumbers {
        hold,
        engage,
        park,
        strain,
        room,
        interference: (i_min, i_max),
    }
}

// ---------------------------------------------------------------------------
// Sizing
// ---------------------------------------------------------------------------

/// The pieces of a locked socket that depend only on the request + settings and the
/// hook-finger thickness / length (shared by sizing and geometry).
#[allow(clippy::too_many_arguments)]
fn lock_layout(
    s: &FdmSettings,
    dm: &JointDims,
    positions: u32,
    pawls: u32,
    keys: u32,
    pawl_len: f64,
    hold: f64,
    lock: StrengthProps,
    peg: bool,
) -> LockDims {
    let rc = s.running_clearance.value;
    let tol = size_tolerance(s);
    let lw = s.line_width.value;
    let sd = shell(s);
    let r_o = dm.finger_ri + dm.finger_t;
    let r_bore = r_o + rc;
    let r_bump = r_bore + lw + tol;
    let r_pocket = r_bump + rc;
    // The collar (LOCKED): its band overlaps the finger tips by LOCK_BAND_SHELLS shells,
    // its top covers the fingers' top corners at every rattle position.
    let band_top = dm.lip_top - LOCK_BAND_SHELLS * sd;
    let t_band = 1.5 * sd;
    let band_bottom = band_top - t_band;
    let top = dm.lip_top + 2.0 * tol + lw;
    // The stop ledge just above the band, the detent bump just below it.
    let lead = 1.0 / LOCK_LEAD_DEG.to_radians().tan();
    let ledge_under = band_top + tol;
    let ledge_crest = ledge_under + lw;
    let pawl_top = ledge_crest + (r_bump - r_o) * lead;
    let bump_top = band_bottom - tol + (r_bore - r_o);
    let bump_crest_top = bump_top - (r_bump - r_o) / LOCK_HOLD_DEG.to_radians().tan();
    let bump_crest_bottom = bump_crest_top - lw;
    let bump_under = bump_crest_bottom - (r_bump - r_o) * lead;
    let crest = (bump_crest_bottom + bump_crest_top) / 2.0;
    let pawl_root = (crest - pawl_len).max(dm.finger_root);
    // The collar's wall: two shells at least, and thick enough for the hoop at the hold.
    let h_wall = top - band_top;
    let cup_z = cup_rim(dm, s);
    let dm_probe_tan = {
        let r_min = (dm.d - tol) / 2.0;
        let rho = (dm.opening + tol) / 2.0 + rc + tol + LOCK_HOOP_ALLOWANCE_MM;
        if r_min > rho {
            (r_min * r_min - rho * rho).sqrt() / rho
        } else {
            1e-3
        }
    };
    // Hoop tension per unit wall thickness at `hold` (N/mm): the wall must carry it at the
    // collar's in-plane strength and grow by at most the allowance the opening is sized for.
    let t_hoop = hold / (std::f64::consts::TAU * dm_probe_tan * (h_wall - tol).max(1e-3));
    let t_strength = t_hoop / lock.sigma_xy.max(1e-9);
    let t_growth = t_hoop * r_bore / (lock.e.max(1e-9) * LOCK_HOOP_ALLOWANCE_MM);
    let t_wall = sd.max(t_strength).max(t_growth) + tol;
    let r_outer = r_pocket + t_wall;
    // The pocket over a pawl: the pawl's angular half-width at its crest + the clearance.
    let half = std::f64::consts::PI / positions as f64 - (dm.slit / 2.0) / dm.finger_ri;
    let pocket_half = half + rc / r_bump;
    let fin = if peg {
        // A radial plate through the key slot: as thick as the slot is wide at the
        // hook edge less a running fit each side, out to inside the finger ring.
        let alpha = std::f64::consts::PI / positions as f64 + (dm.slit / 2.0) / dm.finger_ri;
        let w = 2.0 * ((dm.opening - tol) / 2.0 * alpha.sin() - rc - tol);
        [w, r_o - rc, cup_z + s.print_in_place_clearance.value + tol]
    } else {
        [0.0; 3]
    };
    let notch_r = dm.finger_ri - (r_bump - r_bore + tol) - tol - lw;
    LockDims {
        positions,
        hook_fingers: positions - pawls - keys,
        pawls,
        key_slots: keys,
        gap: rc,
        pawl_root,
        notch_r,
        cup_z,
        r_bump,
        z_bump: [bump_under, bump_crest_bottom, bump_crest_top, bump_top],
        z_ledge: [ledge_under, ledge_crest, pawl_top],
        r_bore,
        r_pocket,
        pocket_half,
        r_outer,
        z_collar: [band_bottom, band_top, top],
        z_flange: dm.finger_root,
        travel: 0.0,
        fin,
    }
}

/// The cup rim `z` of a snap socket (the rim must not touch the hooks' 45° underside —
/// the same rule as [`crate::joint::build_features`]).
pub fn cup_rim(dm: &JointDims, s: &FdmSettings) -> f64 {
    let gpi = s.print_in_place_clearance.value;
    let r_cup = dm.cavity_d / 2.0 + shell(s);
    let ro_hook = dm.opening / 2.0;
    (dm.hook_z + ro_hook - r_cup - std::f64::consts::SQRT_2 * gpi - 1e-3).min(0.0)
}

/// SIZE a locked ball socket / peg from the request and the design-level settings: the
/// opening, the finger layout, the hook fingers' thickness (from the LOCKED strength) and
/// length (from the insertion strain and force), the pawls, the collar and its travel.
/// `E0722` (with the limiting number and the fix) when no printable geometry works.
pub fn size_locked(
    r: &JointRequest,
    s: &FdmSettings,
    peg: bool,
    fuel: &mut u64,
) -> Result<(JointDims, LockDims), JointBuildError> {
    crate::joint::validate_request(r)?;
    if r.kind != JointKind::Ball {
        return Err(crate::joint::bad_arg(
            "a locked snap (`snap_locked`) is built for ball joints and pegs; use `snap` for a \
             hinge"
                .to_string(),
        ));
    }
    let what = if peg { "peg" } else { "locked snap ball" };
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
    // The opening: the ball at −tol still overhangs it, with the fingers pushed out to the
    // collar (its gap + tolerances + the hoop allowance), by the margin.
    let gap_worst = rc + tol + LOCK_HOOP_ALLOWANCE_MM;
    let opening = d - 2.0 * tol - m - 2.0 * gap_worst;
    if opening <= 2.0 * lw || opening / 2.0 <= rr / std::f64::consts::SQRT_2 {
        return Err(crate::joint::infeasible(format!(
            "a Ø{}mm {what} is too small for this process: its locked hook opening would be \
             Ø{}mm (Ø − 2 × tolerance − margin − 2 × the collar's worst-case gap {}mm), narrower \
             than the validated edge contact (> Ø/√2 = {}mm); use a larger ball (from about \
             Ø{}mm) or a finer process",
            num(d),
            num(opening),
            num(gap_worst),
            num(d / std::f64::consts::SQRT_2),
            num((2.0 * tol + m + 2.0 * gap_worst) / (1.0 - 1.0 / std::f64::consts::SQRT_2) + 0.5)
        )));
    }
    let ro_hook = opening / 2.0;
    let hook_z = (rcav * rcav - ro_hook * ro_hook).sqrt();
    let z_top = hook_z + 1.5 * sd;
    let r_cup = rcav + sd;
    let r_i = r_cup + gpi;
    let slit = (2.0 * gpi).max(lw);
    let min_n = if peg {
        PEG_POSITIONS_MIN
    } else {
        LOCK_POSITIONS_MIN
    };
    let mut n = (std::f64::consts::TAU * r_i / crate::joint::FINGER_ARC_MM).floor() as u32;
    n -= n % 6;
    let n = n.clamp(min_n, LOCK_POSITIONS_MAX);
    let arc = 2.0 * r_i * (std::f64::consts::PI / n as f64) - slit;
    if arc < 2.0 * sd {
        return Err(crate::joint::infeasible(format!(
            "a Ø{}mm {what} is too small for a locked socket: its {} finger positions would \
             be {}mm wide (needs at least two shells, {}mm); use a larger ball",
            num(d),
            n,
            num(arc),
            num(2.0 * sd)
        )));
    }
    let specials = n / 3;
    let (keys, pawls) = if peg {
        (specials / 2, specials - specials / 2)
    } else {
        (0, specials)
    };
    let tilt = match r.range {
        JointRange::Ball { tilt, .. } => tilt,
        JointRange::Hinge { .. } => 0.0,
    };
    let n_max = crate::joint::neck_for_tilt(ro_hook, z_top, tilt, tol, rc);
    let neck = n_max.min(crate::joint::NECK_MAX_FRACTION * d);
    let n_min = (crate::joint::NECK_MIN_FRACTION * d).max(2.0 * sd);
    if neck < n_min {
        return Err(crate::joint::infeasible(crate::joint::tilt_message(
            r,
            neck,
            n_min,
            |t| {
                crate::joint::neck_for_tilt(ro_hook, z_top, t, tol, rc)
                    .min(crate::joint::NECK_MAX_FRACTION * d)
                    >= n_min
            },
        )));
    }
    let eps = crate::joint::design_strain(
        crate::joint::JointStyle::Snap { repeated: false },
        r.material,
    )
    .ok_or_else(|| {
        crate::joint::infeasible(
            "no permissible snap strain is tabulated for the sizing material".into(),
        )
    })?;
    let (props, e_lo, e_hi) = match r.material {
        Some(mat) => {
            let p = StrengthProps::of(mat);
            (p, p.e, p.e)
        }
        None => {
            let p = StrengthProps::weakest_filament();
            (p, p.e, stiffest_filament_e())
        }
    };
    let mats = LockMats {
        recv: props,
        lock: props,
        mover: props,
        across: true,
        lock_across: false,
    };
    let hold = r.hold.unwrap_or(crate::joint::DEFAULT_HOLD_N);
    let max_insert = r.max_insert.unwrap_or(crate::joint::MAX_INSERTION_FORCE_N);
    let tols = LockTol {
        tm: tol,
        tr: tol,
        tl: tol,
    };
    let mut dims = JointDims {
        d,
        cavity_d,
        opening,
        length: 0.0,
        flats: d,
        flat_angle: 0.0,
        neck_d: neck,
        lip_top: z_top,
        hook_z,
        mover_top: 0.0,
        receiver_bottom: 0.0,
        receiver_width: 0.0,
        cheek_gap: 0.0,
        fingers: n,
        finger_t: sd,
        finger_len: 2.0 * sd + tol,
        finger_ri: r_i,
        finger_half_angle: 0.0,
        finger_b: 0.0,
        finger_root: hook_z - (2.0 * sd + tol),
        slit,
        sized_strain: eps,
    };
    let eps_s = crate::joint::SIZING_STRAIN_MARGIN * eps;
    let hold_s = crate::joint::SIZING_HOLD_MARGIN * hold;
    let insert_s = crate::joint::SIZING_INSERT_MARGIN * max_insert;
    let push_s = crate::joint::SIZING_INSERT_MARGIN * LOCK_PUSH_FRACTION * max_insert;
    let incidental_s = crate::joint::SIZING_HOLD_MARGIN * LOCK_INCIDENTAL_N;
    let l_cap = crate::joint::FINGER_LENGTH_CAP_D * d + 10.0;
    let t_cap = crate::joint::FINGER_THICKNESS_CAP_SHELLS * sd;
    let layout = |dm: &JointDims, pawl_len: f64| -> LockDims {
        lock_layout(s, dm, n, pawls, keys, pawl_len, hold_s, props, peg)
    };
    // 1. The thinnest hook fingers whose LOCKED strength holds 1.25 × hold.
    let mut t = sd;
    let mut best = 0.0_f64;
    loop {
        crate::joint::spend(fuel)?;
        dims.finger_t = t;
        let ld = layout(&dims, 0.0);
        let ln = locked_numbers(&dims, &ld, tols, hold_s, &mats);
        // The neck and the collar do not depend on the fingers: only the finger modes
        // decide the thickness.
        let fingers_cap = ln.root.min(ln.ledge);
        best = best.max(ln.capacity);
        if ln.overlap < m - crate::joint::EXACT_EPS {
            return Err(crate::joint::infeasible(format!(
                "a Ø{}mm {what} cannot be retained by its collar: the ball overhangs the locked \
                 opening by only {}mm (needs {}mm); use a larger ball or a finer process",
                num(d),
                num(ln.overlap),
                num(m)
            )));
        }
        if ln.neck < hold_s {
            return Err(crate::joint::infeasible(format!(
                "a Ø{}mm {what}'s Ø{}mm neck carries at most {}N across layers, less than the \
                 {}N (1.25 × hold) the lock is sized for: reduce the tilt (a thicker neck), \
                 use a larger ball, or lower the required hold",
                num(d),
                num(neck),
                num(ln.neck),
                num(hold_s)
            )));
        }
        if fingers_cap >= hold_s {
            break;
        }
        t = ((t + 0.01) * 100.0).round() / 100.0;
        if t > t_cap {
            return Err(crate::joint::infeasible(format!(
                "a Ø{}mm {what}'s hooks cannot hold {}N by strength: with fingers up to {}mm \
                 thick they break at {}N (proven, across layers); lower the required hold, use \
                 a larger ball or a stronger material",
                num(d),
                num(hold),
                num(t_cap),
                num(best / crate::joint::SIZING_HOLD_MARGIN)
            )));
        }
    }
    // 2. For that thickness (thickening while the pawls cannot work), the SHORTEST
    //    fingers that press in within the strain and force limits, and pawls whose
    //    detent holds the incidental load within theirs.
    let t_strength = t;
    loop {
        dims.finger_t = t;
        let mut len = 2.0 * sd + tol;
        let mut found = None;
        while len <= l_cap {
            crate::joint::spend(fuel)?;
            dims.finger_len = len;
            dims.finger_root = hook_z - len;
            let f = hook_snap_numbers(&dims, &layout(&dims, 0.0), tol, tol, e_lo);
            let ins = f.insertion * e_hi / e_lo;
            if f.strain.is_finite() && f.strain <= eps_s && ins <= insert_s {
                found = Some(len);
                break;
            }
            len *= 1.03;
        }
        let Some(len) = found else {
            return Err(crate::joint::infeasible(format!(
                "a Ø{}mm {what} cannot press in by hand within the {} permissible snap strain \
                 and {}N ({}% of `max_insert` {}N kept as margin) with {}mm-thick fingers up to \
                 {}mm long: raise `max_insert`, lower the hold (thinner fingers) or use a larger \
                 ball",
                num(d),
                pct(eps),
                num(insert_s),
                num(100.0 * crate::joint::SIZING_INSERT_MARGIN),
                num(max_insert),
                num(t),
                num(l_cap)
            )));
        };
        dims.finger_len = len;
        dims.finger_root = hook_z - len;
        // The pawls: the LONGEST (softest) whose detent still holds 1.25 × incidental.
        let probe = layout(&dims, 0.0);
        let crest = probe.bump_crest();
        let full = crest - dims.finger_root;
        let (i_lo, _, _) = section_worst(&dims, JointKind::Ball, tol, false);
        let i_min = probe.r_bump - probe.r_bore - tol;
        let k_need =
            incidental_s / (pawls as f64 * LOCK_HOLD_DEG.to_radians().tan() * i_min.max(1e-9));
        let l_hold = (3.0 * e_lo * SECANT_FACTOR * i_lo / k_need).cbrt() - tol;
        let pawl_len = l_hold.min(full);
        let ld = layout(&dims, pawl_len);
        let dn = detent_numbers(&dims, &ld, tol, tol, e_lo, e_hi);
        let pawl_ok = dn.hold >= incidental_s * (1.0 - 1e-9)
            && dn.strain <= eps_s
            && dn.engage <= push_s
            && dn.park <= insert_s
            && dn.room >= 0.0
            && ld.pawl_root <= ld.cup_z - sd;
        if pawl_ok {
            let mut ld = ld;
            // 3. The parked collar: low enough that the spreading hook fingers clear it.
            let h_c = ld.collar_height();
            let open_gap = tol;
            // (Sized with the strain margin's head-room, like every other bound.)
            let clear = crate::joint::SIZING_STRAIN_MARGIN * (rc - tol);
            let mut s_ok = 0.0;
            let step = (len / 400.0).max(0.01);
            while s_ok < len
                && snap_deflection_at(&dims, tol, tol, dims.finger_root + s_ok + step) < clear
            {
                s_ok += step;
            }
            let z_flange = (dims.finger_root + s_ok - h_c - open_gap).min(dims.finger_root);
            ld.z_flange = z_flange;
            ld.travel = ld.z_collar[0] - (z_flange + open_gap);
            let z_bb = z_flange - 2.0 * sd;
            dims.receiver_bottom = -z_bb;
            dims.receiver_width = 2.0 * ld.r_outer;
            dims.finger_half_angle = finger_half_angle(&dims);
            dims.mover_top = ld.z_collar[2] * tilt.cos() + ld.r_outer * tilt.sin() + 2.0 * rc;
            return Ok((dims, ld));
        }
        t = ((t + 0.01) * 100.0).round() / 100.0;
        if t > t_cap {
            return Err(crate::joint::infeasible(format!(
                "a Ø{}mm {what}'s collar detent cannot be sized: {} pawls on {}mm-thick fingers \
                 (from {}mm, the hooks' strength) either hold less than {}N against the \
                 collar's {}N incidental load or bend more than the permissible strain while \
                 the collar passes; use a larger ball or a stiffer material",
                num(d),
                pawls,
                num(t),
                num(t_strength),
                num(incidental_s),
                num(LOCK_INCIDENTAL_N)
            )));
        }
    }
}

// ---------------------------------------------------------------------------
// Geometry (IR nodes in the joint frame)
// ---------------------------------------------------------------------------

/// Build the three features of a sized locked joint in the joint frame: `(mover,
/// receiver, lock)` — the ball (+ key fins for a peg), the locked socket, the collar in
/// its LOCKED position.
pub fn build_locked(
    design: &mut Design,
    s: &FdmSettings,
    dm: &JointDims,
    ld: &LockDims,
    peg: bool,
    span: Span,
) -> (ShapeId, ShapeId, ShapeId) {
    let mut ir = Ir {
        design,
        span,
        axis: None,
    };
    let sd = shell(s);
    let n = dm.fingers;
    let pitch = std::f64::consts::TAU / n as f64;
    let half = finger_half_angle(dm);
    let r_i = dm.finger_ri;
    let r_o = r_i + dm.finger_t;
    let rcav = dm.cavity_d / 2.0;
    let r_cup = rcav + sd;
    let ro_hook = dm.opening / 2.0;
    let root = dm.finger_root;
    let z_h = dm.hook_z;
    let z_top = dm.lip_top;
    let ch = 0.5 * sd;
    let z_u = z_h - (r_i - ro_hook);
    let z_bb = -dm.receiver_bottom;
    let eps = 0.1 * sd;
    // A sector `[−a, a]` of a profile, turned to centre on position `k`.
    let place = |ir: &mut Ir, solid: ShapeId, a: f64, k: u32| -> ShapeId {
        let ang = position_angle(k, n) - a;
        if ang.abs() < 1e-15 {
            solid
        } else {
            ir.rot(solid, [0.0, 0.0, 1.0], ang)
        }
    };
    // Mover: ball + neck (+ three radial key fins for a peg).
    let ball = ir.sphere(dm.d);
    let neck = ir.cyl(dm.neck_d, dm.mover_top);
    let mut mparts = vec![ball, neck];
    if peg {
        let [w, fr, fz] = ld.fin;
        for k in (0..n).filter(|&k| ld.is_key(k, true)) {
            let plate = ir.boxed((0.0, fr), (-w / 2.0, w / 2.0), (fz, dm.mover_top));
            let placed = place(&mut ir, plate, 0.0, k);
            mparts.push(placed);
        }
    }
    let mover = ir.fuse(&mparts);
    // Receiver: the flange + base core + cup, minus the cavity, notched behind each pawl.
    let base = ir.revolve(&clean(&[
        (0.0, z_bb),
        (ld.r_outer, z_bb),
        (ld.r_outer, ld.z_flange),
        (r_o, ld.z_flange),
        (r_o, root),
        (r_cup, root),
        (r_cup, ld.cup_z),
        (0.0, ld.cup_z),
    ]));
    let cavity = ir.sphere(dm.cavity_d);
    let mut body = ir.cut(base, cavity);
    let mut notches = Vec::new();
    for k in (0..n).filter(|&k| ld.is_pawl(k, peg)) {
        let a = half;
        let sector = ir.revolve_part(
            &[
                (ld.notch_r, ld.pawl_root),
                (r_cup + gpi_half(s), ld.pawl_root),
                (r_cup + gpi_half(s), ld.cup_z + 1.0),
                (ld.notch_r, ld.cup_z + 1.0),
            ],
            2.0 * a,
        );
        notches.push(place(&mut ir, sector, a, k));
    }
    if !notches.is_empty() {
        let tool = ir.fuse(&notches);
        body = ir.cut(body, tool);
    }
    let mut parts = vec![body];
    // Hook fingers: ring segments from the root (embedded in the base) to the hooks.
    let finger = [
        (r_i, root - eps),
        (r_o, root - eps),
        (r_o, z_top),
        (ro_hook + ch, z_top),
        (ro_hook, z_top - ch),
        (ro_hook, z_h),
        (r_i, z_u),
    ];
    // Pawls: no hook; bonded to the cup up to `pawl_root`; detent bump + stop ledge.
    let rb = ld.r_bump;
    let [b0, b1, b2, bt] = ld.z_bump;
    let [l0, l1, lt] = ld.z_ledge;
    let pawl = [
        (r_cup - eps, root - eps),
        (r_o, root - eps),
        (r_o, b0),
        (rb, b1),
        (rb, b2),
        (r_o, bt),
        (r_o, l0),
        (rb, l0),
        (rb, l1),
        (r_o, lt),
        (r_i, lt),
        (r_i, ld.pawl_root),
        (r_cup - eps, ld.pawl_root),
    ];
    for k in 0..n {
        let solid = if ld.is_key(k, peg) {
            continue;
        } else if ld.is_pawl(k, peg) {
            ir.revolve_part(&pawl, 2.0 * half)
        } else {
            ir.revolve_part(&finger, 2.0 * half)
        };
        parts.push(place(&mut ir, solid, half, k));
    }
    let receiver = ir.fuse(&parts);
    // Lock: a tube over the finger tips with a pocket over each pawl.
    let [zc0, zc1, zc2] = ld.z_collar;
    let tube = ir.revolve(&[
        (ld.r_bore, zc0),
        (ld.r_outer, zc0),
        (ld.r_outer, zc2),
        (ld.r_bore, zc2),
    ]);
    let mut pockets = Vec::new();
    for k in (0..n).filter(|&k| ld.is_pawl(k, peg)) {
        let a = ld.pocket_half;
        let sector = ir.revolve_part(
            &[
                (ld.r_bore - eps, zc1),
                (ld.r_pocket, zc1),
                (ld.r_pocket, zc2 + 1.0),
                (ld.r_bore - eps, zc2 + 1.0),
            ],
            2.0 * a,
        );
        pockets.push(place(&mut ir, sector, a, k));
    }
    let lock = if pockets.is_empty() {
        tube
    } else {
        let tool = ir.fuse(&pockets);
        ir.cut(tube, tool)
    };
    let _ = pitch;
    (mover, receiver, lock)
}

/// A polygon without repeated consecutive vertices (a zero-length edge is not a wire).
fn clean(pts: &[(f64, f64)]) -> Vec<(f64, f64)> {
    let mut out: Vec<(f64, f64)> = Vec::with_capacity(pts.len());
    for &p in pts {
        if let Some(&q) = out.last() {
            if (p.0 - q.0).abs() < 1e-9 && (p.1 - q.1).abs() < 1e-9 {
                continue;
            }
        }
        out.push(p);
    }
    if out.len() > 1 {
        let (a, b) = (out[0], out[out.len() - 1]);
        if (a.0 - b.0).abs() < 1e-9 && (a.1 - b.1).abs() < 1e-9 {
            out.pop();
        }
    }
    out
}

/// Half the print-in-place clearance (the notch reaches into the cup–finger gap).
fn gpi_half(s: &FdmSettings) -> f64 {
    s.print_in_place_clearance.value / 2.0
}

// ---------------------------------------------------------------------------
// The analytic lock proofs
// ---------------------------------------------------------------------------

/// Everything the lock proof computed (for the report and the hold line).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LockProofNumbers {
    /// The locked retention.
    pub locked: LockedNumbers,
    /// The detent.
    pub detent: DetentNumbers,
    /// The elastic (unlocked) pull-out of the hook fingers (N, lower bound).
    pub elastic: f64,
    /// Whether the collar is joined (locked) in this design.
    pub engaged: bool,
}

/// THE LOCK PROOF of a locked joint (`None` lines when it is unlocked): returns the
/// lock line and the locked retention line. Every bound at the parts' resolved
/// tolerances (`t`), materials and print orientations (`mats`).
///
/// LOCK: (1) the parked collar clears the spreading hook fingers while the ball snaps
/// in; (2) the collar's band fits between the bumps and the ledges (it can reach and
/// keep its locked position — no jam); (3) the detent holds ≥ [`LOCK_INCIDENTAL_N`];
/// (4) sliding it into the lock needs ≤ [`LOCK_PUSH_FRACTION`] × `max_insert` and
/// parking it ≤ `max_insert`, with the pawls' strain within the permissible snap strain
/// and their flexed inner faces clear of the ball and the cup; (5) the stop ledges and
/// the flange overlap the band by the margin (the stop is a flat face — rigid; the collar
/// is captive); (6) the collar's bore covers the finger tops at every rattle position
/// (the fingers' push is radial — no axial unlock force); (7) the collar clears the neck
/// at every reachable tilt (the neck meets the socket rim first).
///
/// RETAINED (locked): the ball overhangs the opening pushed out to the collar by the
/// margin (`E0730`) and the locked capacity is at least the hold (`E0743`).
#[allow(clippy::too_many_arguments)]
pub fn prove_lock(
    spec: &JointSpec,
    ld: &LockDims,
    t: LockTol,
    mats: &LockMats,
    recv_mat: &'static Material,
    margin: f64,
    stop_tilt: Option<f64>,
    rname: &str,
) -> (ProofLine, ProofLine, LockProofNumbers) {
    let dm = &spec.dims;
    let lw_margin = margin / 2.0;
    let locked = locked_numbers(dm, ld, t, spec.hold, mats);
    let e_recv = recv_mat.mechanical.youngs_modulus.value;
    let detent = detent_numbers(dm, ld, t.tr, t.tl, e_recv, e_recv);
    let elastic = hook_snap_numbers(dm, ld, t.tm, t.tr, e_recv).pullout;
    let numbers = LockProofNumbers {
        locked,
        detent,
        elastic,
        engaged: true,
    };
    let fail = |msg: String, fix: &str, margin: Option<f64>| -> ProofLine {
        ProofLine::fail(
            "E0744",
            margin,
            format!("LOCK NOT PROVEN: {msg}"),
            fix.to_string(),
        )
    };
    // (1) The parked collar vs the spreading hook fingers.
    let open_top = ld.z_flange + t.tr + ld.collar_height();
    let parked_clear = (ld.r_bore - t.tl / 2.0)
        - (dm.finger_ri + dm.finger_t + t.tr / 2.0)
        - snap_deflection_at(dm, t.tm, t.tr, open_top);
    // (2) The band between the bumps and the ledges.
    let bump_at_band = ld.z_bump[3] - (ld.r_bore - (dm.finger_ri + dm.finger_t));
    let slack = (ld.z_ledge[0] - bump_at_band) - (ld.z_collar[1] - ld.z_collar[0]) - (t.tr + t.tl);
    // (6) The bore covers the finger tops even with the collar sitting lowest.
    let low = (ld.z_collar[0] - bump_at_band) + (t.tr + t.tl) / 2.0;
    let cover = (ld.z_collar[2] - t.tl / 2.0 - low) - (dm.lip_top + t.tr / 2.0);
    // (7) The collar vs the neck at the physical tilt stop.
    let neck_clear = stop_tilt.map(|phi| {
        let z = ld.z_collar[2] + t.tl / 2.0;
        (ld.r_bore - t.tl / 2.0) - (z * phi.tan() + (dm.neck_d + t.tm) / (2.0 * phi.cos()))
    });
    let push_limit = LOCK_PUSH_FRACTION * spec.max_insert;
    let permissible = recv_mat
        .snap_strain(false, mats.across)
        .map(|q| q.value)
        .unwrap_or(0.0);
    let (i_min, _) = detent.interference;
    let lock_line = if slack.is_nan() || slack < -crate::joint::EXACT_EPS {
        fail(
            format!(
                "the collar's band does not fit between the pawls' detent bumps and stop ledges \
                 ({}mm, worst case): the collar cannot reach its locked position",
                num(slack)
            ),
            "the collar or the socket is printed less accurately than the joint was sized for: \
             lower their tolerances (or size the joint with the same settings)",
            Some(slack),
        )
    } else if parked_clear.is_nan() || parked_clear < -crate::joint::EXACT_EPS {
        fail(
            format!(
                "the parked collar touches the hook fingers of `{rname}` while the ball snaps in \
                 ({}mm clearance at its top, worst case): the snap would be braced",
                num(parked_clear)
            ),
            "the parts are printed less accurately than the joint was sized for: lower their \
             tolerances, or size the joint with the same settings",
            Some(parked_clear),
        )
    } else if i_min < lw_margin - crate::joint::EXACT_EPS {
        fail(
            format!(
                "the pawls' bumps and ledges overlap the collar's band by only {}mm (worst case; \
                 needs {}mm): the stop and the detent do not bear reliably",
                num(i_min),
                num(lw_margin)
            ),
            "lower the parts' tolerances, or size the joint with the same settings",
            Some(i_min - lw_margin),
        )
    } else if detent.hold < LOCK_INCIDENTAL_N * (1.0 - 1e-9) {
        fail(
            format!(
                "the collar's detent holds only ≥ {}N (proven lower bound) against the {}N \
                 incidental load — the collar could be knocked out of its lock",
                num(detent.hold),
                num(LOCK_INCIDENTAL_N)
            ),
            "use a stiffer material for the socket, or a larger joint",
            Some(detent.hold - LOCK_INCIDENTAL_N),
        )
    } else if detent.strain.is_nan() || detent.strain > permissible * (1.0 + 1e-9) {
        fail(
            format!(
                "the detent pawls of `{rname}` bend {} while the collar passes — more than the {} \
                 permissible snap strain",
                pct(detent.strain),
                pct(permissible)
            ),
            "print the socket with its joint axis in the layer plane, use a material with a \
             higher permissible strain, or a larger joint",
            Some(permissible - detent.strain),
        )
    } else if detent.engage > push_limit {
        fail(
            format!(
                "sliding the collar into its lock needs up to {}N, more than {}N ({}% of \
                 `max_insert`)",
                num(detent.engage),
                num(push_limit),
                num(100.0 * LOCK_PUSH_FRACTION)
            ),
            "use a softer material for the socket, or raise `max_insert`",
            Some(push_limit - detent.engage),
        )
    } else if detent.park > spec.max_insert {
        fail(
            format!(
                "parking the collar (pushing it down over the pawls) needs up to {}N, more than \
                 `max_insert` {}N",
                num(detent.park),
                num(spec.max_insert)
            ),
            "use a softer material for the socket, or raise `max_insert`",
            Some(spec.max_insert - detent.park),
        )
    } else if detent.room < -crate::joint::EXACT_EPS {
        fail(
            format!(
                "a flexed detent pawl reaches the ball / the cup ({}mm room, worst case)",
                num(detent.room)
            ),
            "lower the socket's tolerance, or size the joint with the same settings",
            Some(detent.room),
        )
    } else if cover < -crate::joint::EXACT_EPS {
        fail(
            format!(
                "the collar's bore does not cover the finger tops at every rattle position ({}mm, \
                 worst case): the fingers' push could slide it off",
                num(cover)
            ),
            "lower the parts' tolerances, or size the joint with the same settings",
            Some(cover),
        )
    } else if neck_clear.is_some_and(|c| c < -crate::joint::EXACT_EPS) {
        fail(
            format!(
                "the neck reaches the collar's bore before the socket rim stops it ({}mm)",
                num(neck_clear.unwrap_or(0.0))
            ),
            "reduce the tilt, or lower the parts' tolerances",
            neck_clear,
        )
    } else {
        ProofLine::pass(
            Some(parked_clear.min(slack).min(cover)),
            format!(
                "collar parked clear of the snap ({}mm); slides {}mm into its lock with ≤ {}N \
                 (≤ {}N); detent holds ≥ {}N ≥ {}N incidental; pawls bend {} ≤ {}; parked with \
                 ≤ {}N; stop ledges flat + flange (captive, overlap {}mm ≥ {}mm); bore covers the \
                 finger tops ({}mm: radial contact, no axial unlock force)",
                num(parked_clear),
                num(ld.travel),
                num(detent.engage),
                num(push_limit),
                num(detent.hold),
                num(LOCK_INCIDENTAL_N),
                pct(detent.strain),
                pct(permissible),
                num(detent.park),
                num(i_min),
                num(lw_margin),
                num(cover)
            ),
        )
    };
    let retained = if locked.overlap < margin - crate::joint::EXACT_EPS {
        ProofLine::fail(
            "E0730",
            Some(locked.overlap - margin),
            format!(
                "NOT RETAINED when locked: with the fingers pushed out to the collar ({}mm gap, \
                 worst case) the ball overhangs the opening by only {}mm — needs ≥ {}mm",
                num(locked.gap),
                num(locked.overlap),
                num(margin)
            ),
            "the parts are printed less accurately than the joint was sized for: lower the \
             parts' tolerances, or size the joint with the same settings"
                .to_string(),
        )
    } else if locked.capacity < spec.hold * (1.0 - 1e-9) {
        ProofLine::fail(
            "E0743",
            Some(locked.capacity - spec.hold),
            format!(
                "LOCKED HOLD TOO WEAK: {} break at {}N (proven lower bound, by strength), less \
                 than the required {}N{}",
                locked.mode,
                num(locked.capacity),
                num(spec.hold),
                crate::joint::hold_note(spec)
            ),
            "use a stronger material, a larger joint, or a lower required hold; print the \
             socket with its joint axis in the layer plane (the finger roots then pull along \
             the layers)"
                .to_string(),
        )
    } else {
        ProofLine::pass(
            Some(locked.capacity - spec.hold),
            format!(
                "LOCKED: overhang {}mm ≥ {}mm with the fingers out to the collar ({}mm gap); \
                 pull-out ≥ {}N by strength ({} first) ≥ {}N required{}; unlocked (elastic) ≥ \
                 {}N",
                num(locked.overlap),
                num(margin),
                num(locked.gap),
                num(locked.capacity),
                locked.mode,
                num(spec.hold),
                crate::joint::hold_note(spec),
                num(elastic)
            ),
        )
    };
    (lock_line, retained, numbers)
}

/// The peg's RIGID proof: the three key fins (at 120°) block every rotation and each
/// clears its slot's walls (worst case). Returns the line (a FAIL is `E0733`).
pub fn prove_peg_keys(dm: &JointDims, ld: &LockDims, t: LockTol) -> ProofLine {
    let [w, fr, _] = ld.fin;
    let alpha = std::f64::consts::PI / dm.fingers as f64 + (dm.slit / 2.0) / dm.finger_ri;
    let rho = (dm.opening - t.tr) / 2.0;
    let side = rho * alpha.sin() - t.tr / 2.0 - (w + t.tm) / 2.0;
    // The rotation that closes the loosest slot at its innermost bearing radius (the
    // fins and the slots' walls first meet there).
    let rho_hi = (dm.opening + t.tr) / 2.0;
    let play = ((rho_hi * alpha.sin() + t.tr / 2.0) - (w - t.tm) / 2.0).max(0.0) / rho_hi.max(1e-6);
    let _ = fr;
    if side < -crate::joint::EXACT_EPS {
        ProofLine::fail(
            "E0733",
            Some(side),
            format!(
                "NOT FREE: the peg's key fins bind in their slots ({}mm side clearance, worst case)",
                num(side)
            ),
            "the parts are printed less accurately than the joint was sized for: raise \
             `running_clearance` or lower the parts' tolerances"
                .to_string(),
        )
    } else {
        ProofLine::pass(
            Some(side),
            format!(
                "RIGID: {} key fins ({}mm thick, at 120°) sit in their slots with {}mm side \
                 clearance — every rotation is blocked (play ≤ {}° about the axis)",
                ld.key_slots,
                num(w),
                num(side),
                deg(play.atan())
            ),
        )
    }
}

/// The status of a lock line pair (`lock`, `retained`).
pub fn lock_status(lock: &ProofLine, retained: &ProofLine) -> Status {
    crate::joint::worst(lock.status, retained.status)
}

// ---------------------------------------------------------------------------
// Kernel helpers
// ---------------------------------------------------------------------------

/// The collar's TRAVEL ENVELOPE in the joint frame: the annulus it sweeps from its open
/// (parked) position to its locked one, plus the running clearance — the space no other
/// material of either jointed part may occupy (`E0742`).
pub fn lock_envelope(
    backend: &mut impl crate::geom::GeometryBackend,
    dm: &JointDims,
    ld: &LockDims,
    c: f64,
) -> Option<crate::geom::Handle> {
    let r_in = dm.finger_ri + dm.finger_t;
    let z0 = ld.z_flange;
    let z1 = ld.z_collar[2] + c;
    let outer = backend.cylinder(2.0 * (ld.r_outer + c), z1 - z0).ok()?;
    let inner = backend.cylinder(2.0 * r_in, z1 - z0 + 2.0).ok()?;
    let inner = backend.translate(inner, 0.0, 0.0, -1.0).ok()?;
    let ring = backend.cut(outer, inner).ok()?;
    backend.translate(ring, 0.0, 0.0, z0).ok()
}

/// The CERTIFIED DETENT REGION (joint frame): the pawls' bumps, where the collar's band
/// passes them (the only receiver material the collar's slide may pass through).
pub fn detent_region(
    backend: &mut impl crate::geom::GeometryBackend,
    dm: &JointDims,
    ld: &LockDims,
) -> Option<crate::geom::Handle> {
    let r_in = dm.finger_ri + dm.finger_t + 1e-3;
    let z0 = ld.z_bump[0] - 0.05;
    let z1 = ld.z_bump[3] + 0.05;
    let outer = backend.cylinder(2.0 * (ld.r_bump + 0.05), z1 - z0).ok()?;
    let inner = backend.cylinder(2.0 * r_in, z1 - z0 + 2.0).ok()?;
    let inner = backend.translate(inner, 0.0, 0.0, -1.0).ok()?;
    let ring = backend.cut(outer, inner).ok()?;
    backend.translate(ring, 0.0, 0.0, z0).ok()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::joint::{joint_sites, prove_analytic, AnalyticProof};
    use crate::pipeline::compile;

    fn codes(r: &crate::pipeline::CompileResult) -> Vec<String> {
        r.diagnostics
            .iter()
            .filter_map(|d| d.code.clone())
            .collect()
    }

    /// A locked joint between a socket part `a` (a plate with the socket on top), a ball /
    /// peg part `b` (a plate above it) and the collar `lk` (its own part): `builder` is the
    /// builder call, `mover` its mover field (`ball` / `peg`), `join` the `joint(...)`.
    fn src(builder: &str, mover: &str, extra: &str, join: &str) -> String {
        format!(
            "fn main() {{
                process fdm;
                let j = {builder};
                let sock = move(j.socket, 0mm, 0mm, j.receiver_bottom);
                let a = fuse(move(box(40mm, 40mm, 4mm), -20mm, -20mm, -4mm), sock);
                a.material = pla;
                let m = move(j.{mover}, 0mm, 0mm, j.receiver_bottom);
                let b = fuse(move(box(40mm, 40mm, 4mm), -20mm, -20mm, j.receiver_bottom + j.mover_top), m);
                b.material = pla;
                let lk = move(j.lock, 0mm, 0mm, j.receiver_bottom);
                lk.material = pla;
                {extra}
                {join}
                emit assembly(a, b, lk);
            }}"
        )
    }

    fn ball(args: &str, extra: &str, join: &str) -> String {
        src(&format!("ball_joint({args})"), "ball", extra, join)
    }

    const CHAIN: &str = "14mm, 20deg, 90deg, snap_locked, pla, 23.8N, 50N";

    fn proof(src: &str) -> (AnalyticProof, crate::ir::Design) {
        let r = compile(src);
        let d = r.design.clone().expect("design");
        let graph = crate::assembly::build_graph(&d);
        let sites = joint_sites(&d, &graph);
        assert_eq!(sites.len(), 1, "{:?}", r.diagnostics);
        (prove_analytic(&d.joints[0], &sites[0]), d)
    }

    #[test]
    fn the_chain_joint_holds_the_handling_load_locked_and_presses_in_softly() {
        let s = ball(CHAIN, "", "joint(sock, m, lk);");
        let r = compile(&s);
        assert!(r.accepted(), "{:?}", r.diagnostics);
        assert!(codes(&r).is_empty(), "{:?}", r.diagnostics);
        let (p, d) = proof(&s);
        assert_eq!(p.status(), Status::Pass, "{p:#?}");
        let n = p.locked.expect("locked numbers");
        // The user's requirement: lifting the 1.2 kg chain by one link (23.8 N per joint).
        assert!(n.locked.capacity >= 23.8, "{n:?}");
        // …while one snap presses in by hand (≤ 50 N), the socket a sensible depth.
        let sn = p.snap.expect("snap numbers");
        assert!(sn.insertion_force <= 50.0, "{sn:?}");
        let dm = d.joints[0].dims;
        assert!(dm.receiver_bottom < 25.0, "{dm:?}");
        // The elastic hold alone is the weak one (why the lock exists).
        assert!(n.elastic < 2.0, "{n:?}");
        assert!(n.detent.hold >= LOCK_INCIDENTAL_N, "{n:?}");
        // Free with the collar in place, and the collar's own proof.
        assert_eq!(p.free.status, Status::Pass);
        assert_eq!(p.lock.as_ref().map(|l| l.status), Some(Status::Pass));
        // Fully accounted for: the joint's rotations are intended, the collar is held.
        let graph = crate::assembly::build_graph(&d);
        let solved = crate::assembly::solve(&d, &graph);
        assert!(!crate::assembly::loose_parts(&d, &graph, &solved).has_loose());
    }

    /// The Pareto points the conveyor chooses from (Ø14 PLA): locked hold vs the
    /// per-snap insertion vs the socket depth. Every one is proven; printed for the
    /// report (`cargo test … pareto -- --nocapture`).
    #[test]
    fn pareto_points_of_the_chain_joint_all_prove() {
        let mut rows = Vec::new();
        for (hold, max_insert) in [
            (23.8, 50.0),
            (23.8, 40.0),
            (30.0, 50.0),
            (50.0, 50.0),
            (23.8, 30.0),
        ] {
            let s = ball(
                &format!("14mm, 20deg, 90deg, snap_locked, pla, {hold}N, {max_insert}N"),
                "",
                "joint(sock, m, lk);",
            );
            let (p, d) = proof(&s);
            assert_eq!(p.status(), Status::Pass, "{hold} {max_insert}: {p:#?}");
            let dm = d.joints[0].dims;
            let n = p.locked.expect("locked");
            let sn = p.snap.expect("snap");
            assert!(n.locked.capacity >= hold && sn.insertion_force <= max_insert);
            rows.push(format!(
                "hold {hold}N / max_insert {max_insert}N: locked ≥ {:.1}N, insertion ≤ {:.1}N, \
                 elastic ≥ {:.2}N, socket depth {:.2} / width {:.2} / mover_top {:.2} mm, \
                 travel {:.1} mm, detent ≥ {:.2}N, lock push ≤ {:.1}N, park ≤ {:.1}N",
                n.locked.capacity,
                sn.insertion_force,
                n.elastic,
                dm.receiver_bottom,
                dm.receiver_width,
                dm.mover_top,
                d.joints[0].lock().map_or(0.0, |l| l.dims.travel),
                n.detent.hold,
                n.detent.engage,
                n.detent.park
            ));
        }
        for r in rows {
            eprintln!("{r}");
        }
    }

    #[test]
    fn an_unlocked_collar_reports_the_elastic_hold_only() {
        // Joined WITHOUT the collar: the elastic snap must hold 23.8 N on its own — it
        // cannot (E0732), and the joint says it is unlocked (W0724).
        let s = ball(CHAIN, "", "joint(sock, m);");
        let r = compile(&s);
        let c = codes(&r);
        assert!(c.contains(&"W0724".to_string()), "{c:?}");
        assert!(c.contains(&"E0732".to_string()), "{c:?}");
        let (p, _) = proof(&s);
        assert!(p.lock.is_none());
        assert_eq!(p.retained.code, "E0732");
        // With a hold the elastic snap does reach, the unlocked joint passes — as an
        // elastic snap, with the W0724 note.
        let s = ball(
            "14mm, 20deg, 90deg, snap_locked, pla, 0.1N, 50N",
            "",
            "joint(sock, m);",
        );
        let r = compile(&s);
        assert!(r.accepted(), "{:?}", r.diagnostics);
        assert!(codes(&r).contains(&"W0724".to_string()));
    }

    #[test]
    fn a_collar_printed_too_coarse_cannot_reach_its_lock_e0744() {
        // The collar's band no longer fits between the bumps and the ledges.
        let s = ball(
            CHAIN,
            "lk.process = fdm { xy_tolerance: 0.35mm };",
            "joint(sock, m, lk);",
        );
        let (p, _) = proof(&s);
        let l = p.lock.expect("lock line");
        assert_eq!(l.code, "E0744", "{l:#?}");
        assert!(
            l.detail.contains("cannot reach its locked position"),
            "{}",
            l.detail
        );
    }

    #[test]
    fn a_hook_too_weak_for_the_hold_is_e0743() {
        let (p, d) = proof(&ball(CHAIN, "", "joint(sock, m, lk);"));
        let capacity = p.locked.expect("locked").locked.capacity;
        // The same geometry asked to hold more than its hooks can by strength.
        let mut spec = d.joints[0].clone();
        spec.hold = 1.2 * capacity;
        let graph = crate::assembly::build_graph(&d);
        let sites = joint_sites(&d, &graph);
        let q = prove_analytic(&spec, &sites[0]);
        assert_eq!(q.retained.code, "E0743", "{:#?}", q.retained);
        assert!(
            q.retained.detail.contains("by strength"),
            "{}",
            q.retained.detail
        );
        // And in a design: sized for PLA at 30 N, the socket printed in weaker ABS.
        let s = ball(
            "14mm, 20deg, 90deg, snap_locked, pla, 30N, 50N",
            "a.material = abs;",
            "joint(sock, m, lk);",
        );
        let c = codes(&compile(&s));
        assert!(c.contains(&"E0743".to_string()), "{c:?}");
    }

    #[test]
    fn sizing_failures_are_e0722_and_a_hinge_cannot_be_locked() {
        // Too small for a locked socket at the default process.
        let c = codes(&compile(&ball(
            "5mm, 20deg, 90deg, snap_locked, pla, 23.8N, 50N",
            "",
            "joint(sock, m, lk);",
        )));
        assert!(c.contains(&"E0722".to_string()), "{c:?}");
        // A hold no hook reaches by strength.
        let c = codes(&compile(&ball(
            "14mm, 20deg, 90deg, snap_locked, pla, 2000N, 50N",
            "",
            "joint(sock, m, lk);",
        )));
        assert!(c.contains(&"E0722".to_string()), "{c:?}");
        // `snap_locked` is for balls and pegs.
        let r = compile(
            "fn main() { process fdm; let j = hinge_joint(10mm, 12mm, -30deg, 30deg, snap_locked, \
             pla); emit j.barrel; }",
        );
        assert!(
            codes(&r).contains(&"E0721".to_string()),
            "{:?}",
            r.diagnostics
        );
        // A peg is always locked.
        let r =
            compile("fn main() { process fdm; let j = peg_joint(14mm, snap, pla); emit j.peg; }");
        assert!(
            codes(&r).contains(&"E0721".to_string()),
            "{:?}",
            r.diagnostics
        );
    }

    #[test]
    fn joint_lock_operand_errors_are_e0723() {
        // The collar of another builder.
        let s = ball(
            CHAIN,
            "let j2 = ball_joint(14mm, 20deg, 90deg, snap_locked, pla, 23.8N, 50N); \
             let other = move(j2.lock, 0mm, 0mm, j.receiver_bottom);",
            "joint(sock, m, other);",
        );
        assert!(codes(&compile(&s)).contains(&"E0723".to_string()));
        // A third operand that is not a collar.
        let s = ball(CHAIN, "", "joint(sock, m, sock);");
        assert!(codes(&compile(&s)).contains(&"E0723".to_string()));
        // The collar fused into the socket's part (not its own member).
        let s = format!(
            "fn main() {{
                process fdm;
                let j = ball_joint({CHAIN});
                let sock = move(j.socket, 0mm, 0mm, j.receiver_bottom);
                let lk = move(j.lock, 0mm, 0mm, j.receiver_bottom);
                let a = fuse(move(box(40mm, 40mm, 4mm), -20mm, -20mm, -4mm), sock, lk);
                a.material = pla;
                let m = move(j.ball, 0mm, 0mm, j.receiver_bottom);
                let b = fuse(move(box(40mm, 40mm, 4mm), -20mm, -20mm, j.receiver_bottom + j.mover_top), m);
                b.material = pla;
                joint(sock, m, lk);
                emit assembly(a, b);
            }}"
        );
        assert!(codes(&compile(&s)).contains(&"E0723".to_string()));
    }

    #[test]
    fn a_rigid_peg_proves_and_removes_every_dof() {
        let s = src(
            "peg_joint(14mm, snap_locked, pla, 10N, 50N)",
            "peg",
            "",
            "joint(sock, m, lk);",
        );
        let r = compile(&s);
        assert!(r.accepted(), "{:?}", r.diagnostics);
        assert!(codes(&r).is_empty(), "{:?}", r.diagnostics);
        let (p, d) = proof(&s);
        assert_eq!(p.status(), Status::Pass, "{p:#?}");
        assert!(p.free.detail.contains("RIGID"), "{}", p.free.detail);
        let spec = &d.joints[0];
        assert!(spec.ext.peg);
        assert_eq!(spec.lock().map(|l| l.dims.key_slots), Some(3));
        assert!(spec.label().starts_with("peg snap_locked"));
        // A peg removes all six DOF: nothing is loose and nothing is "intended free".
        let graph = crate::assembly::build_graph(&d);
        let solved = crate::assembly::solve(&d, &graph);
        assert!(!crate::assembly::loose_parts(&d, &graph, &solved).has_loose());
        assert!(d
            .connectors
            .iter()
            .any(|c| matches!(c.kind, crate::ir::ConnectorKind::Peg { .. })));
    }

    #[test]
    fn a_peg_whose_fins_bind_is_e0733() {
        // The peg printed far less accurately than the joint was sized for: its key fins
        // jam in their slots (and the ball no longer clears its cavity).
        let s = src(
            "peg_joint(14mm, snap_locked, pla, 10N, 50N)",
            "peg",
            "b.process = fdm { xy_tolerance: 0.8mm };",
            "joint(sock, m, lk);",
        );
        let (p, _) = proof(&s);
        assert_eq!(p.free.code, "E0733", "{:#?}", p.free);
    }

    #[test]
    fn one_builder_serves_two_joints_each_with_its_own_collar() {
        let s = format!(
            "fn main() {{
                process fdm;
                let j = ball_joint({CHAIN});
                let z = 4mm + j.receiver_bottom;
                let s1 = move(j.socket, -16mm, 0mm, z);
                let s2 = move(j.socket, 16mm, 0mm, z);
                let a = fuse(move(box(64mm, 26mm, 4mm), -32mm, -13mm, 0mm), s1, s2);
                a.material = pla;
                let b1 = move(j.ball, -16mm, 0mm, z);
                let h1 = fuse(move(box(26mm, 26mm, 3mm), -29mm, -13mm, z + j.mover_top), b1);
                h1.material = pla;
                let b2 = move(j.ball, 16mm, 0mm, z);
                let h2 = fuse(move(box(26mm, 26mm, 3mm), 3mm, -13mm, z + j.mover_top), b2);
                h2.material = pla;
                let l1 = move(j.lock, -16mm, 0mm, z);
                l1.material = pla;
                let l2 = move(j.lock, 16mm, 0mm, z);
                l2.material = pla;
                joint(s1, b1, l1);
                joint(s2, b2, l2);
                emit assembly(a, h1, h2, l1, l2);
            }}"
        );
        let r = compile(&s);
        assert!(r.accepted() && codes(&r).is_empty(), "{:?}", r.diagnostics);
        let d = r.design.expect("design");
        let graph = crate::assembly::build_graph(&d);
        let sites = joint_sites(&d, &graph);
        assert_eq!(sites.len(), 2);
        let members: Vec<Option<usize>> = sites
            .iter()
            .map(|s| s.lock.as_ref().and_then(|l| l.member))
            .collect();
        assert!(
            members[0].is_some() && members[0] != members[1],
            "{members:?}"
        );
        for site in &sites {
            let p = prove_analytic(&d.joints[site.joint], site);
            assert_eq!(p.status(), Status::Pass, "{p:#?}");
        }
        let solved = crate::assembly::solve(&d, &graph);
        let slides = crate::joint::lock_slides(&d, &graph, &solved);
        assert_eq!(slides.len(), 2);
        assert_ne!(slides[0].lock, slides[1].lock);
    }

    #[test]
    fn the_print_orientation_decides_the_locked_strength_and_the_collars_hoop() {
        // W7 B7 `print_up`: the finger roots pull ACROSS the socket's layers unless its joint
        // axis lies in its layer plane; the collar's hoop lies in ITS layer plane only when
        // its axis is its build direction.
        let n = |extra: &str| {
            let (p, _) = proof(&ball(CHAIN, extra, "joint(sock, m, lk);"));
            assert_eq!(p.status(), Status::Pass, "{extra}: {p:#?}");
            p.locked.expect("locked").locked
        };
        let flat = n("");
        let socket_on_its_side = n("a.print_up = (1, 0, 0);");
        let collar_on_its_side = n("lk.print_up = (1, 0, 0);");
        let collar_upside_down = n("lk.print_up = (0, 0, -1);");
        // Along the layers the roots are stronger (XY vs Z strength).
        assert!(
            socket_on_its_side.root > flat.root * 1.2,
            "{socket_on_its_side:?} {flat:?}"
        );
        // A collar printed on its side: its hoop crosses layers — weaker.
        assert!(
            collar_on_its_side.hoop < flat.hoop,
            "{collar_on_its_side:?} {flat:?}"
        );
        // Upside down its axis is still its build direction: the hoop stays in-plane.
        assert_eq!(collar_upside_down.hoop, flat.hoop);
    }

    #[test]
    fn the_spec_extension_is_absent_from_an_elastic_joints_dump() {
        let r = compile(
            "fn main() { process fdm; let j = ball_joint(10mm, 20deg, 30deg, keyed); emit j.ball; }",
        );
        let d = r.design.expect("design");
        let dump = format!("{:?}", d.joints[0]);
        assert!(!dump.contains("ext"), "{dump}");
        let r = compile(&ball(CHAIN, "", "joint(sock, m, lk);"));
        let dump = format!("{:?}", r.design.expect("design").joints[0]);
        assert!(dump.contains("ext") && dump.contains("LockDims"), "{dump}");
    }
}
