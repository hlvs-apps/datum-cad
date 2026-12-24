//! MECHANISM joints — `pivot`, `slide`, `rail`, `rest` — and their joint coordinates.
//!
//! A mechanism joint is a located connector (two mate frames, like `glue` / `nest`) that
//! leaves a MOTION free on purpose. The motion is described by JOINT COORDINATES; at
//! coordinate `0` the two mate frames coincide (the MODELED pose — how the parts were
//! drawn):
//!
//! | kind    | coordinates | motion `K(q)` of the second operand's frame in the first's |
//! |---------|-------------|-------------------------------------------------------------|
//! | `pivot` | `θ` (rad)   | `Rz(θ)` — the hub turns about the axle's `+Z`              |
//! | `slide` | `s` (mm)    | `Tz(s)` — the carriage travels along the guide's `+Z`      |
//! | `rail`  | `s` (mm)    | `Tz(s)`                                                     |
//! | `rest`  | `x, y, θ`   | `Tx(x) · Ty(y) · Rz(θ)` — sliding on / turning on the support |
//!
//! A joint's pose is its `at` value (a DRIVER of the mechanism) or, without one, `0`;
//! the loop solver (`solve_coordinates`) moves the coordinates of the joints inside a
//! closed loop so every loop-closing connector is satisfied.
//!
//! Everything here is kernel-free, deterministic (fixed operation order, `Vec`s only)
//! and total (every loop is bounded).

use crate::assembly::Transform;
use crate::diag::{Diagnostic, Label};
use crate::ir::{ConnectorKind, Design, DofSet, MechKind};
use crate::path_rail::ON_RACK_MM;

/// The number of joint coordinates of a mechanism joint kind.
pub fn coordinate_count(kind: MechKind) -> usize {
    match kind {
        MechKind::Pivot
        | MechKind::Flexure { .. }
        | MechKind::Slide
        | MechKind::Rail
        | MechKind::PathRail { .. } => 1,
        MechKind::Rest => 3,
    }
}

/// The POSE coordinates of mechanism joint `j`: its `at` value, else `0` (the modeled
/// pose). A rest is always at its modeled in-plane pose.
pub fn pose_value(design: &Design, j: usize) -> Vec<f64> {
    let Some(spec) = design.mech_joints.get(j) else {
        return Vec::new();
    };
    let n = coordinate_count(spec.kind);
    let mut q = vec![0.0; n];
    if let (Some(at), Some(slot)) = (spec.at, q.first_mut()) {
        if spec.kind != MechKind::Rest {
            *slot = at;
        }
    }
    q
}

/// The motion `K(q)` of mechanism joint `j` at coordinates `q`: the transform from the
/// first operand's mate frame to the second's (see the module table). A missing or
/// short coordinate vector reads as `0` (the modeled pose).
pub fn joint_motion(design: &Design, j: usize, q: &[f64]) -> Transform {
    let Some(spec) = design.mech_joints.get(j) else {
        return Transform::IDENTITY;
    };
    let at = |i: usize| q.get(i).copied().unwrap_or(0.0);
    match spec.kind {
        MechKind::Pivot => rot_z_transform(at(0)),
        MechKind::Flexure { .. } => crate::spring::flexure::for_joint(design, j)
            .map_or(Transform::IDENTITY, |hinge| hinge.motion(at(0))),
        MechKind::Slide | MechKind::Rail => Transform::translation(0.0, 0.0, at(0)),
        MechKind::PathRail { rail } => design
            .path_rails
            .get(rail)
            .map_or(Transform::IDENTITY, |r| r.motion(at(0))),
        MechKind::Rest => {
            Transform::translation(at(0), at(1), 0.0).compose(&rot_z_transform(at(2)))
        }
    }
}

/// The SHOWN value of joint `j`'s first coordinate `v`: a `rail_along`'s absolute arc length
/// (its coordinate is the travel from the modeled pose), every other joint's `v` itself.
pub fn shown_value(design: &Design, j: usize, v: f64) -> f64 {
    match design.mech_joints.get(j).map(|m| m.kind) {
        Some(MechKind::PathRail { rail }) => design.path_rails.get(rail).map_or(v, |r| r.shown(v)),
        _ => v,
    }
}

/// A pure rotation by `angle` radians about `+Z`.
pub fn rot_z_transform(angle: f64) -> Transform {
    let (s, c) = angle.sin_cos();
    Transform {
        rot: [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]],
        trans: [0.0, 0.0, 0.0],
    }
}

/// How far a loop-closing connector is from closed: the second operand's WORLD mate frame
/// `got` against the frame the first operand's side demands, `want = W_a ∘ K` (`K` the
/// connector's own motion — identity for a rigid kind; for a mechanism joint the free
/// motion is excluded by comparing only the CONSTRAINED directions).
///
/// Returns `(offset_mm, angle_rad)`:
/// - rigid kinds (a printed screw, a bond): the full origin offset and the full relative
///   rotation angle;
/// - `pivot`: the origin offset and the tilt between the two `+Z` axes (the turn is free);
/// - `slide`: the offset PERPENDICULAR to the axis (the travel is free) and the axis tilt;
/// - `rail`: as `slide`, plus the turn about the axis;
/// - `rest`: the offset ALONG the support normal (in-plane sliding is free) and the tilt
///   between the normals.
///
/// A relative rotation that is no proper rotation ([`Transform::axis_angle`] is `None`) has
/// no angle to read: it is `f64::INFINITY` (the loop never reads closed), never `0`.
pub fn closure_residual(kind: ConnectorKind, want: &Transform, got: &Transform) -> (f64, f64) {
    let d = [
        got.trans[0] - want.trans[0],
        got.trans[1] - want.trans[1],
        got.trans[2] - want.trans[2],
    ];
    let z = want.z_axis();
    let along = d[0] * z[0] + d[1] * z[1] + d[2] * z[2];
    let full = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
    let lateral = (full * full - along * along).max(0.0).sqrt();
    let zg = got.z_axis();
    let tilt = (z[0] * zg[0] + z[1] * zg[1] + z[2] * zg[2])
        .clamp(-1.0, 1.0)
        .acos();
    let Some((_, rel_angle)) = want.inverse().compose(got).axis_angle() else {
        return (full, f64::INFINITY);
    };
    match kind {
        ConnectorKind::Pivot { .. } => (full, tilt),
        ConnectorKind::Slide { .. } => (lateral, tilt),
        ConnectorKind::Rail { .. } => (lateral, tilt.max(rel_angle)),
        ConnectorKind::Rest { .. } => (along.abs(), tilt),
        _ => (full, rel_angle),
    }
}

/// Trace a `screw(...)` operand back to the printed-thread feature it was placed from,
/// through `move` / `rotate` only: its index in [`Design::threads`].
pub fn trace_thread(design: &Design, shape: crate::ir::ShapeId) -> Option<usize> {
    let mut cur = shape;
    for _ in 0..=design.shapes.len() {
        if let Some(k) = design.threads.iter().position(|t| t.shape == cur) {
            return Some(k);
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

/// The diameter (mm) of interface `iface` for a fit check: its signature's `d: Length` field
/// when it has one (`Sitz { d: 7mm }`), else its locator's when that is a cylinder.
pub fn interface_diameter(design: &Design, iface: usize) -> Option<f64> {
    let i = design.interfaces.get(iface)?;
    if let crate::ir::Signature::Generic { fields, .. } = &i.signature {
        if let Some(q) = fields.get("d") {
            if q.dim == crate::units::Dimension::Length {
                return Some(q.value);
            }
        }
    }
    locator_diameter(design, iface)
}

/// The diameter (mm) of interface `iface`'s LOCATOR when it is a cylinder (through
/// `move` / `rotate`): a bore cutter, a pin, a guide rod. `None` otherwise.
pub fn locator_diameter(design: &Design, iface: usize) -> Option<f64> {
    let loc = design.interfaces.get(iface)?.locator?;
    let base = crate::history::strip_rigid_transforms(design, loc);
    match &design.shapes.get(base.0)?.kind {
        crate::ir::ShapeKind::Cylinder { diameter, .. } => Some(diameter.value),
        _ => None,
    }
}

/// The ENGAGED LENGTH of interface `iface` along its own frame's `+Z`: the axial extent
/// (`z0, z1`) of its LOCATOR solid in the frame (a pin's / guide's locator spans the
/// length a hub / carriage can ride on — a marker disc fused to a longer cylinder keeps the
/// disc's frame). `None` when the locator cannot be traced. This is the DECLARED length: the
/// slide-off proofs also bound it by the finished pin / guide and bore
/// (`retention::rod_engagement`), since a locator longer than the real pin proves nothing.
pub fn engaged_span(design: &Design, iface: usize) -> Option<(f64, f64)> {
    let i = design.interfaces.get(iface)?;
    let loc = i.locator?;
    let f = Transform::from_frame(&i.frame?);
    let bands = turn_envelope_bands(design, loc, &f).ok()?;
    let z0 = bands.iter().map(|b| b.z0).fold(f64::INFINITY, f64::min);
    let z1 = bands.iter().map(|b| b.z1).fold(f64::NEG_INFINITY, f64::max);
    (z0.is_finite() && z1.is_finite()).then_some((z0, z1))
}

/// How far (mm) the second operand of mechanism connector `ci` (the hub / carriage) can slide
/// along `dir` (`+1` = along the guide's `+Z`, `-1` = against it) before it leaves its pin /
/// guide: the overlap of the two locators' engaged spans, at the joint's coordinate `q` (a
/// slide's / rail's travel shifts the carriage). `None` when a span is unknown.
pub fn disengage_travel(design: &Design, ci: usize, q: f64, dir: f64) -> Option<f64> {
    let conn = design.connectors.get(ci)?;
    let (g0, g1) = engaged_span(design, conn.a)?;
    let (c0, c1) = engaged_span(design, conn.b)?;
    let shift = match conn.kind {
        ConnectorKind::Slide { .. } | ConnectorKind::Rail { .. } => q,
        _ => 0.0,
    };
    let (c0, c1) = (c0 + shift, c1 + shift);
    Some(if dir > 0.0 { g1 - c0 } else { c1 - g0 }.max(0.0))
}

/// The kernel-free CHECK-phase diagnostics of the mechanism joints: `W0770` for a pivot /
/// slide / rail whose radial play (half the diameter difference of its two locator
/// cylinders) is below the process's `running_clearance` (it may bind when printed).
pub fn check_diagnostics(design: &Design) -> Vec<crate::diag::Diagnostic> {
    let mut out = Vec::new();
    if design.mech_joints.is_empty() {
        return out;
    }
    let m = &design.manufacturing;
    let mut fdm = crate::process::FdmSettings::defaults();
    if m.default_process.as_deref() == Some("fdm") {
        fdm.apply(&m.default_settings);
    } else {
        return out;
    }
    let rc = fdm.running_clearance.value;
    for spec in &design.mech_joints {
        let Some((outer, inner)) = spec.fit else {
            continue;
        };
        let play = (outer - inner) / 2.0;
        if play + 1e-9 < rc {
            out.push(
                crate::diag::Diagnostic::warning(
                    format!(
                        "this `{}` has {:.3}mm radial play (bore Ø{:.3}mm on Ø{:.3}mm), below \
                         the process running clearance {:.3}mm: printed, it may bind. Open the \
                         bore or calibrate `running_clearance` with a coupon",
                        spec.kind.form(),
                        play,
                        outer,
                        inner,
                        rc
                    ),
                    spec.span,
                )
                .with_code("W0770"),
            );
        }
    }
    out
}

// ---------------------------------------------------------------------------
// The loop solver: joint coordinates that close every loop
// ---------------------------------------------------------------------------

/// The characteristic length (mm) that weighs a rotation residual against a position
/// residual (an angle error of 1e-3 rad counts like 0.01 mm).
const ROT_SCALE_MM: f64 = 10.0;
/// Driver ramp: the drivers move from the modeled pose to their `at` in this many steps
/// (continuation, so the solver follows the mechanism instead of jumping branches).
const RAMP_STEPS: usize = 8;
/// Gauss-Newton / Levenberg-Marquardt iterations per ramp step (a hard bound: total).
const MAX_ITERATIONS: usize = 60;
/// Converged when every position residual is below this (mm) and every scaled rotation
/// residual too.
const CONVERGED_MM: f64 = 1e-9;
/// Finite-difference step of the Jacobian (mm or rad).
const FD_STEP: f64 = 1e-7;

/// A pose override for one joint coordinate: `(joint, component, value)` — the motion
/// sweep fixes a driver at each sampled value this way.
pub type CoordOverride = (usize, usize, f64);

/// The result of [`solve_pose`].
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PoseSolution {
    /// The coordinates per mechanism joint (see [`crate::assembly::SolveResult::coords`]).
    pub coords: Vec<Vec<f64>>,
    /// The number of free (solved) coordinates.
    pub unknowns: usize,
    /// The number of closure equations.
    pub equations: usize,
    /// The rank of the closure Jacobian at the solution (`unknowns − rank` free motions
    /// remain with every driver fixed).
    pub rank: usize,
    /// The largest residual left in mm. Rotations use a 10 mm arm for the
    /// geometric solve and a 1 mm arm for spring statics.
    pub residual: f64,
    /// Whether the solver converged (`residual` below `CONVERGED_MM`·10³). A loop that
    /// does not close is reported by `frame_diagnostics` (E0776) from the placement.
    pub converged: bool,
    /// A spring statics failure at this pose, when a force balance was requested.
    pub statics_diagnostic: Option<crate::diag::Diagnostic>,
}

/// One tree edge of the fast walk.
#[derive(Clone, Debug)]
struct TreeEdge {
    connector: usize,
    parent: usize,
    child: usize,
    from_is_a: bool,
    /// For a mechanism joint: `(joint, from_is_a, F_parent, F_child)`; otherwise the fixed
    /// relative transform the regular walk derived.
    motion: EdgeMotion,
    /// Populated only by the statics walk.
    virtual_mate: Option<VirtualMate>,
}

#[derive(Clone, Debug)]
struct VirtualMate {
    parent_frame: Transform,
    start: usize,
    axes: &'static [VirtualAxis],
}

#[derive(Clone, Copy, Debug)]
enum VirtualAxis {
    Lift,
    NestLift,
    TiltX,
    TiltY,
    Spin,
}

impl VirtualAxis {
    fn motion(self, value: f64) -> Transform {
        let (s, c) = value.sin_cos();
        match self {
            Self::Lift | Self::NestLift => Transform::translation(0.0, 0.0, value),
            Self::TiltX => Transform {
                rot: [[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]],
                trans: [0.0; 3],
            },
            Self::TiltY => Transform {
                rot: [[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]],
                trans: [0.0; 3],
            },
            Self::Spin => rot_z_transform(value),
        }
    }
}

#[derive(Clone, Debug)]
enum EdgeMotion {
    Joint {
        joint: usize,
        from_is_a: bool,
        f_from: Transform,
        f_to: Transform,
    },
    Fixed(Transform),
}

/// One loop-closing connector of the fast walk.
#[derive(Clone, Debug)]
struct CutEdge {
    connector: usize,
    kind: ConnectorKind,
    member_a: usize,
    member_b: usize,
    f_a: Transform,
    f_b: Transform,
    /// A rigid connector's own twist (a bayonet's lock), inverted: `E = K⁻¹·W_a⁻¹·W_b`.
    k_inv: Transform,
    /// The mechanism joint this cut is (index into [`Design::mech_joints`]), if any.
    joint: Option<usize>,
    /// A cut mechanism joint's driver value (its `at`, or the override that fixes it —
    /// see [`solve_pose`]), checked as an extra equation.
    at: Option<f64>,
    hinge: Option<crate::spring::flexure::Hinge>,
    /// A loop-closing `rail_along`: its error is read past the travel its frames show
    /// (the projection onto its path), or past its driver.
    path: Option<crate::path_rail::PathRailSpec>,
}

impl CutEdge {
    fn error(&self, a: &Transform, b: &Transform) -> Transform {
        let e = self.k_inv.compose(&a.inverse()).compose(b);
        if let Some(path) = &self.path {
            let u = self.at.unwrap_or_else(|| path.coordinate(&e, e.trans[2]));
            return path.motion(u).inverse().compose(&e);
        }
        if let Some(hinge) = self.hinge {
            let q = self.at.unwrap_or_else(|| e.rot[1][0].atan2(e.rot[0][0]));
            hinge.motion(q).inverse().compose(&e)
        } else {
            e
        }
    }
}

/// The precomputed walk of one assembly graph: tree edges in visit order and the cuts.
#[derive(Clone, Debug)]
struct FastWalk {
    n: usize,
    tree: Vec<TreeEdge>,
    cuts: Vec<CutEdge>,
    /// The `rack_drive`s: each a pivot coordinate set by a `rail_along`'s
    /// ([`Coupling`]), applied before every placement.
    couplings: Vec<Coupling>,
}

/// A `rack_drive` in the walk: pivot `pivot`'s coordinate is the turn that rolls its pinion
/// on the rack as `rail_along` joint `rail` travels (`sign` read from the modeled pose,
/// [`crate::path_rail::drive_geometry`]).
#[derive(Clone, Debug)]
struct Coupling {
    drive: usize,
    rail: usize,
    pivot: usize,
    sign: f64,
}

/// The rolling sense of every `rack_drive` of `design` whose geometry reads in the placed
/// pose `solved` (the modeled one: every coordinate `0`), as `(drive, sign)`. A drive whose
/// geometry cannot be read is left out (its pinion stays at its modeled angle; the check's
/// `E0526` names why).
fn drive_signs(
    design: &Design,
    graph: &crate::assembly::AssemblyGraph,
    solved: &crate::assembly::SolveResult,
) -> Vec<(usize, f64)> {
    design
        .rack_drives
        .iter()
        .enumerate()
        .filter_map(|(k, d)| {
            let (rail, pose) = drive_pose(design, graph, solved, d).ok()?;
            let g = crate::path_rail::drive_geometry(d, rail, &pose)?;
            Some((k, g.sign))
        })
        .collect()
}

/// The rolling sense of every `rack_drive` of `design` whose geometry can be read, as `(drive,
/// sign)`: what [`crate::path_rail::RackDrive::turn`] takes to say how far its pinion turns.
pub(crate) fn rack_signs(
    design: &Design,
    graph: &crate::assembly::AssemblyGraph,
) -> Vec<(usize, f64)> {
    if design.rack_drives.is_empty() {
        return Vec::new();
    }
    let zero: Vec<Vec<f64>> = design
        .mech_joints
        .iter()
        .map(|m| vec![0.0; coordinate_count(m.kind)])
        .collect();
    let (modeled, _) = crate::assembly::walk_with(design, graph, &zero);
    drive_signs(design, graph, &modeled)
}

/// The world frames a `rack_drive`'s geometry is read from in a placed pose (see
/// [`crate::path_rail::DrivePose`]), with its `rail_along`; `Err` says why they cannot be
/// read.
pub(crate) fn drive_pose<'d>(
    design: &'d Design,
    graph: &crate::assembly::AssemblyGraph,
    solved: &crate::assembly::SolveResult,
    d: &crate::path_rail::RackDrive,
) -> Result<
    (
        &'d crate::path_rail::PathRailSpec,
        crate::path_rail::DrivePose,
    ),
    String,
> {
    use crate::assembly::{path_transform, world_interface_frame};
    let Some(MechKind::PathRail { rail }) = design.mech_joints.get(d.rail_joint).map(|m| m.kind)
    else {
        return Err("its rail is not a `rail_along`".into());
    };
    let spec = design
        .path_rails
        .get(rail)
        .ok_or("its rail_along is missing")?;
    let edge_of = |joint: usize| {
        graph.edges.iter().find(|e| {
            design
                .connectors
                .get(e.connector)
                .and_then(|c| c.kind.mech_joint())
                == Some(joint)
        })
    };
    let re = edge_of(d.rail_joint).ok_or("its `rail_along` is not in this assembly")?;
    let rc = &design.connectors[re.connector];
    let (wa, wb) = (
        world_interface_frame(design, graph, solved, rc.a, re.a),
        world_interface_frame(design, graph, solved, rc.b, re.b),
    );
    let (Some(wa), Some(wb)) = (wa, wb) else {
        return Err("the `rail_along`'s frames are not placed".into());
    };
    let guess = solved
        .coords
        .get(d.rail_joint)
        .and_then(|q| q.first().copied())
        .unwrap_or(0.0);
    let u = spec.coordinate(&wa.inverse().compose(&wb), guess);
    let s = spec.shown(u);
    let track = graph.parts.get(re.a).ok_or("no track member")?;
    let to_rack = path_transform(design, track.shape, d.rack).map_err(|_| {
        "the rack is not part of the part the `rail_along`'s track is in".to_string()
    })?;
    let to_track = path_transform(design, track.shape, spec.track)
        .map_err(|e| format!("the track cannot be carried into its part: {e}"))?;
    let agree = to_rack
        .rot
        .iter()
        .flatten()
        .zip(to_track.rot.iter().flatten())
        .all(|(a, b)| (a - b).abs() <= 1e-9)
        && to_rack
            .trans
            .iter()
            .zip(&to_track.trans)
            .all(|(a, b)| (a - b).abs() <= 1e-6);
    if !agree {
        return Err(
            "the rack is moved differently from the `rail_along`'s track solid, so it is not \
             laid along the path the carriage travels"
                .into(),
        );
    }
    let place = solved.placement(re.a).ok_or("the track is not placed")?;
    let frame = spec.frame(s).ok_or("the path frame is undefined there")?;
    let rack_frame = place.compose(&to_rack).compose(&frame);
    let pe = edge_of(d.pivot_joint).ok_or("the pinion's `pivot` is not in this assembly")?;
    let pc = &design.connectors[pe.connector];
    let pinion = if d.pinion_is_hub { pe.b } else { pe.a };
    let pm = graph.parts.get(pinion).ok_or("no pinion member")?;
    let to_gear = path_transform(design, pm.shape, d.gear)
        .map_err(|_| "the gear is not part of the pinion's part".to_string())?;
    let gear_frame = solved
        .placement(pinion)
        .ok_or("the pinion is not placed")?
        .compose(&to_gear);
    let pivot_frame = world_interface_frame(design, graph, solved, pc.a, pe.a)
        .ok_or("the pinion's `pivot` frame is not placed")?;
    Ok((
        spec,
        crate::path_rail::DrivePose {
            rack_frame,
            gear_frame,
            pivot_frame,
            s,
        },
    ))
}

impl Coupling {
    /// Set the driven pivot's coordinate in `q` from its rail's.
    fn apply(&self, design: &Design, q: &mut [Vec<f64>]) {
        let (Some(d), Some(MechKind::PathRail { rail })) = (
            design.rack_drives.get(self.drive),
            design.mech_joints.get(self.rail).map(|m| m.kind),
        ) else {
            return;
        };
        let Some(spec) = design.path_rails.get(rail) else {
            return;
        };
        let u = q
            .get(self.rail)
            .and_then(|v| v.first().copied())
            .unwrap_or(0.0);
        if let Some(slot) = q.get_mut(self.pivot).and_then(|v| v.first_mut()) {
            *slot = d.turn(spec, u, self.sign);
        }
    }
}

impl FastWalk {
    fn build(
        design: &Design,
        graph: &crate::assembly::AssemblyGraph,
        base: &[Vec<f64>],
    ) -> FastWalk {
        let n = graph.parts.len();
        let (solved, parent) = crate::assembly::walk_with(design, graph, base);
        // Visit order = BFS order of the regular walk: a member after its parent. Derive
        // it by depth (the parent chain length), ties in member order.
        let mut depth = vec![usize::MAX; n];
        if n > 0 {
            depth[0] = 0;
        }
        for _ in 0..n {
            let mut changed = false;
            for m in 0..n {
                if depth[m] != usize::MAX {
                    continue;
                }
                let Some(ei) = parent[m] else { continue };
                let e = &graph.edges[ei];
                let p = if e.a == m { e.b } else { e.a };
                if depth[p] != usize::MAX {
                    depth[m] = depth[p] + 1;
                    changed = true;
                }
            }
            if !changed {
                break;
            }
        }
        let mut order: Vec<usize> = (1..n).filter(|&m| depth[m] != usize::MAX).collect();
        order.sort_by_key(|&m| (depth[m], m));
        let mut tree = Vec::new();
        for m in order {
            let Some(ei) = parent[m] else { continue };
            let e = &graph.edges[ei];
            let p = if e.a == m { e.b } else { e.a };
            let conn = &design.connectors[e.connector];
            let motion = match conn.kind.mech_joint() {
                Some(j) => {
                    let from_is_a = e.a == p;
                    let (i_from, i_to) = if from_is_a {
                        (conn.a, conn.b)
                    } else {
                        (conn.b, conn.a)
                    };
                    let f_from = crate::assembly::interface_member_frame(
                        design,
                        i_from,
                        graph.parts[p].shape,
                    );
                    let f_to =
                        crate::assembly::interface_member_frame(design, i_to, graph.parts[m].shape);
                    match (f_from, f_to) {
                        (Ok(Some(f_from)), Ok(Some(f_to))) => EdgeMotion::Joint {
                            joint: j,
                            from_is_a,
                            f_from,
                            f_to,
                        },
                        _ => EdgeMotion::Fixed(relative(&solved, p, m)),
                    }
                }
                None => EdgeMotion::Fixed(relative(&solved, p, m)),
            };
            tree.push(TreeEdge {
                connector: e.connector,
                parent: p,
                child: m,
                from_is_a: e.a == p,
                motion,
                virtual_mate: None,
            });
        }
        let mut cuts = Vec::new();
        for &ci in &solved.redundant_connectors {
            let conn = &design.connectors[ci];
            if !crate::assembly::connector_is_located(design, conn) || conn.kind.ride().is_some() {
                continue;
            }
            let Some(e) = graph.edges.iter().find(|e| e.connector == ci) else {
                continue;
            };
            let fa =
                crate::assembly::interface_member_frame(design, conn.a, graph.parts[e.a].shape);
            let fb =
                crate::assembly::interface_member_frame(design, conn.b, graph.parts[e.b].shape);
            let (Ok(Some(f_a)), Ok(Some(f_b))) = (fa, fb) else {
                continue;
            };
            let k_inv = if conn.kind.mech_joint().is_some() {
                Transform::IDENTITY
            } else {
                crate::assembly::located_twist(design, conn, &[]).inverse()
            };
            let at = conn
                .kind
                .mech_joint()
                .and_then(|j| design.mech_joints.get(j))
                .filter(|m| m.kind != MechKind::Rest)
                .and_then(|m| m.at);
            cuts.push(CutEdge {
                connector: ci,
                kind: conn.kind,
                member_a: e.a,
                member_b: e.b,
                f_a,
                f_b,
                k_inv,
                joint: conn.kind.mech_joint(),
                at,
                hinge: conn
                    .kind
                    .mech_joint()
                    .and_then(|j| crate::spring::flexure::for_joint(design, j)),
                path: match conn.kind.mech_joint().map(|j| design.mech_joints[j].kind) {
                    Some(MechKind::PathRail { rail }) => design.path_rails.get(rail).cloned(),
                    _ => None,
                },
            });
        }
        let couplings = if design.rack_drives.is_empty() {
            Vec::new()
        } else {
            drive_signs(design, graph, &solved)
                .into_iter()
                .map(|(k, sign)| Coupling {
                    drive: k,
                    rail: design.rack_drives[k].rail_joint,
                    pivot: design.rack_drives[k].pivot_joint,
                    sign,
                })
                .collect()
        };
        FastWalk {
            n,
            tree,
            cuts,
            couplings,
        }
    }

    /// Member placements at coordinates `q`.
    fn place(&self, design: &Design, q: &[Vec<f64>]) -> Vec<Option<Transform>> {
        self.place_with_virtual(design, q, &[])
    }

    fn place_with_virtual(
        &self,
        design: &Design,
        q: &[Vec<f64>],
        virtual_q: &[f64],
    ) -> Vec<Option<Transform>> {
        let mut p: Vec<Option<Transform>> = vec![None; self.n];
        if self.n > 0 {
            p[0] = Some(Transform::IDENTITY);
        }
        let coupled;
        let q = if self.couplings.is_empty() {
            q
        } else {
            let mut c = q.to_vec();
            self.couple(design, &mut c);
            coupled = c;
            &coupled[..]
        };
        for e in &self.tree {
            Self::place_edge(design, e, q, virtual_q, &mut p);
        }
        p
    }

    /// Set every `rack_drive`n pivot's coordinate in `q` from its rail's.
    fn couple(&self, design: &Design, q: &mut [Vec<f64>]) {
        for c in &self.couplings {
            c.apply(design, q);
        }
    }

    /// Place one tree edge's child from its parent's placement in `p` (left unplaced when
    /// the parent is): the one step of [`Self::place_with_virtual`], shared with the
    /// statics walk's incremental samples so both compute the same numbers.
    fn place_edge(
        design: &Design,
        e: &TreeEdge,
        q: &[Vec<f64>],
        virtual_q: &[f64],
        p: &mut [Option<Transform>],
    ) {
        {
            let Some(pp) = p[e.parent] else { return };
            let rel = match &e.motion {
                EdgeMotion::Fixed(t) => *t,
                EdgeMotion::Joint {
                    joint,
                    from_is_a,
                    f_from,
                    f_to,
                } => {
                    let k = joint_motion(
                        design,
                        *joint,
                        q.get(*joint).map(|v| v.as_slice()).unwrap_or(&[]),
                    );
                    let k = if *from_is_a { k } else { k.inverse() };
                    f_from.compose(&k).compose(&f_to.inverse())
                }
            };
            let rel = if let Some(mate) = &e.virtual_mate {
                let values = virtual_q.get(mate.start..).unwrap_or_default();
                let mut motion = Transform::IDENTITY;
                let mut moved = false;
                for (&axis, &value) in mate.axes.iter().zip(values) {
                    if value != 0.0 {
                        motion = motion.compose(&axis.motion(value));
                        moved = true;
                    }
                }
                if moved {
                    let motion = if e.from_is_a {
                        motion
                    } else {
                        motion.inverse()
                    };
                    mate.parent_frame
                        .compose(&motion)
                        .compose(&mate.parent_frame.inverse())
                        .compose(&rel)
                } else {
                    rel
                }
            } else {
                rel
            };
            p[e.child] = Some(pp.compose(&rel));
        }
    }

    /// The closure residual vector at coordinates `q` (mm; rotations scaled).
    fn residuals(&self, design: &Design, q: &[Vec<f64>]) -> Vec<f64> {
        let p = self.place(design, q);
        let mut r = Vec::new();
        for c in &self.cuts {
            Self::cut_residuals(c, &p, &mut r);
        }
        r
    }

    /// Append one cut's closure residuals at placements `p` to `r`; `false` (nothing
    /// appended) when one of its members is unplaced.
    fn cut_residuals(c: &CutEdge, p: &[Option<Transform>], r: &mut Vec<f64>) -> bool {
        let (Some(pa), Some(pb)) = (p[c.member_a], p[c.member_b]) else {
            return false;
        };
        let wa = pa.compose(&c.f_a);
        let wb = pb.compose(&c.f_b);
        let e = c.error(&wa, &wb);
        constrained_components(c.kind, &e, c.at, r);
        true
    }

    /// What the coordinates of mechanism joint `joint` move: the tree edges they turn and
    /// every edge below them (in walk order), and the cuts with a member among their
    /// children — every residual they can change.
    fn reach(&self, joint: usize) -> CoordinateReach {
        let mut moved = vec![false; self.n];
        let mut edges = Vec::new();
        for (k, e) in self.tree.iter().enumerate() {
            let turns = matches!(e.motion, EdgeMotion::Joint { joint: j, .. } if j == joint);
            if turns || moved.get(e.parent).copied().unwrap_or(false) {
                if let Some(m) = moved.get_mut(e.child) {
                    *m = true;
                }
                edges.push(k);
            }
        }
        let at = |m: usize| moved.get(m).copied().unwrap_or(false);
        let cuts = (0..self.cuts.len())
            .filter(|&c| at(self.cuts[c].member_a) || at(self.cuts[c].member_b))
            .collect();
        CoordinateReach { edges, cuts }
    }
}

/// A residual row that can carry an observable constraint effort.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum StaticsConstraint {
    Closure,
    Driver { joint: usize, component: usize },
    NestLift { connector: usize },
    UnmodeledReaction { connector: usize },
}

/// The ordinary mechanism spanning tree and cut equations, augmented with
/// prescribed coordinates and virtual motions for suspect seated reactions.
pub(crate) struct StaticsWalk {
    walk: FastWalk,
    pub coordinates: Vec<(usize, usize)>,
    pub drivers: Vec<(usize, usize, f64)>,
    pub virtual_count: usize,
    /// Per coordinate (joint coordinates, then virtual ones): what it can move.
    reach: Vec<CoordinateReach>,
}

impl StaticsWalk {
    pub fn new(
        design: &Design,
        graph: &crate::assembly::AssemblyGraph,
        overrides: &[CoordOverride],
        source: crate::span::Span,
    ) -> Result<Self, Diagnostic> {
        // The geometric walk seats legacy mates as rigid transforms. Reject
        // freedoms without a statics coordinate or a seated reaction check.
        for edge in &graph.edges {
            let Some(conn) = design.connectors.get(edge.connector) else {
                continue;
            };
            let modeled = conn.kind.mech_joint().is_some()
                || matches!(
                    conn.kind,
                    ConnectorKind::Nested
                        | ConnectorKind::Dovetail { .. }
                        | ConnectorKind::Bolted { .. }
                        | ConnectorKind::BoltedWithWasher { .. }
                );
            let fixed = conn.removed_dof() == DofSet::ALL
                && conn.intended_free == DofSet::EMPTY
                && conn.kind.ride().is_none();
            if !modeled && !fixed {
                return Err(Diagnostic::error(
                    format!(
                        "spring statics cannot model the free motion of a {} connector",
                        conn.kind.name()
                    ),
                    conn.span,
                )
                .with_code("E0841")
                .with_label(Label::new(source, "statics declared here")));
            }
        }
        let modeled = design
            .mech_joints
            .iter()
            .map(|m| vec![0.0; coordinate_count(m.kind)])
            .collect::<Vec<_>>();
        let mut walk = FastWalk::build(design, graph, &modeled);
        let mut coordinates = Vec::new();
        let mut drivers = Vec::new();
        let driver = |joint, component, default| {
            overrides
                .iter()
                .rev()
                .find(|&&(j, c, _)| (j, c) == (joint, component))
                .map(|&(_, _, v)| v)
                .or(default)
        };
        let mut virtual_count = 0;
        for edge in &mut walk.tree {
            if let Some(conn) = design.connectors.get(edge.connector) {
                use VirtualAxis::*;
                let axes: &[_] = match conn.kind {
                    ConnectorKind::Nested => &[NestLift, Spin],
                    ConnectorKind::Rest { .. } => &[Lift, TiltX, TiltY],
                    ConnectorKind::Dovetail { .. } => &[Lift],
                    ConnectorKind::Slide { .. }
                    | ConnectorKind::Bolted { .. }
                    | ConnectorKind::BoltedWithWasher { .. } => &[Spin],
                    _ => &[],
                };
                if !axes.is_empty() {
                    let iface = if edge.from_is_a { conn.a } else { conn.b };
                    let frame = graph.parts.get(edge.parent).and_then(|p| {
                        crate::assembly::interface_member_frame(design, iface, p.shape)
                            .ok()
                            .flatten()
                    });
                    let Some(parent_frame) = frame else {
                        return Err(Diagnostic::error(
                            "spring statics requires a located connector frame",
                            conn.span,
                        )
                        .with_code("E0841")
                        .with_label(Label::new(source, "statics declared here")));
                    };
                    edge.virtual_mate = Some(VirtualMate {
                        parent_frame,
                        start: virtual_count,
                        axes,
                    });
                    virtual_count += axes.len();
                }
            }
            let EdgeMotion::Joint { joint, .. } = edge.motion else {
                continue;
            };
            let Some(spec) = design.mech_joints.get(joint) else {
                continue;
            };
            for c in 0..coordinate_count(spec.kind) {
                if coordinates.contains(&(joint, c)) {
                    continue;
                }
                coordinates.push((joint, c));
                if spec.kind != MechKind::Rest {
                    if let Some(target) = driver(joint, c, spec.at) {
                        drivers.push((joint, c, target));
                    }
                }
            }
        }
        for cut in &mut walk.cuts {
            if let Some(j) = cut.joint {
                if design
                    .mech_joints
                    .get(j)
                    .is_some_and(|s| s.kind != MechKind::Rest)
                {
                    cut.at = driver(j, 0, cut.at);
                }
            }
        }
        let reach = (0..coordinates.len() + virtual_count)
            .map(|i| {
                let turns = |e: &TreeEdge| match (coordinates.get(i), &e.motion) {
                    (Some(&(j, _)), EdgeMotion::Joint { joint, .. }) => *joint == j,
                    (None, _) => e.virtual_mate.as_ref().is_some_and(|m| {
                        let v = i - coordinates.len();
                        (m.start..m.start + m.axes.len()).contains(&v)
                    }),
                    _ => false,
                };
                let mut moved = vec![false; walk.n];
                let mut edges = Vec::new();
                for (k, e) in walk.tree.iter().enumerate() {
                    if turns(e) || moved.get(e.parent).copied().unwrap_or(false) {
                        if let Some(m) = moved.get_mut(e.child) {
                            *m = true;
                        }
                        edges.push(k);
                    }
                }
                let at = |m: usize| moved.get(m).copied().unwrap_or(false);
                let cuts = (0..walk.cuts.len())
                    .filter(|&c| at(walk.cuts[c].member_a) || at(walk.cuts[c].member_b))
                    .collect();
                CoordinateReach { edges, cuts }
            })
            .collect();
        Ok(Self {
            walk,
            coordinates,
            drivers,
            virtual_count,
            reach,
        })
    }

    pub fn placements(
        &self,
        design: &Design,
        q: &[Vec<f64>],
        virtual_q: &[f64],
    ) -> Vec<Option<Transform>> {
        self.walk.place_with_virtual(design, q, virtual_q)
    }

    /// Also validate the true constrained angles. The small-angle residual
    /// alone can vanish at an inadmissible half turn.
    pub fn closes(&self, placements: &[Option<Transform>]) -> bool {
        self.walk.cuts.iter().all(|c| {
            let a = placements.get(c.member_a).copied().flatten();
            let b = placements.get(c.member_b).copied().flatten();
            let (Some(a), Some(b)) = (a, b) else {
                return false;
            };
            let want = a.compose(&c.f_a).compose(&c.k_inv.inverse());
            let got = b.compose(&c.f_b);
            let (position, angle) = if c.hinge.is_some() || c.path.is_some() {
                closure_residual(c.kind, &Transform::IDENTITY, &c.error(&want, &got))
            } else {
                closure_residual(c.kind, &want, &got)
            };
            position <= 1e-3 && angle <= 1e-6
        })
    }

    pub fn constraints(
        &self,
        q: &[Vec<f64>],
        p: &[Option<Transform>],
        virtual_q: &[f64],
    ) -> Vec<(StaticsConstraint, f64)> {
        self.constraints_with_layout(q, p, virtual_q).0
    }

    /// [`Self::constraints`] with where each cut's rows are (`None`: a member is unplaced,
    /// so it has none) — the layout an incremental sample ([`Self::delta`]) rewrites.
    pub fn constraints_with_layout(
        &self,
        q: &[Vec<f64>],
        p: &[Option<Transform>],
        virtual_q: &[f64],
    ) -> (Vec<(StaticsConstraint, f64)>, ConstraintLayout) {
        let mut out = Vec::new();
        let mut rows = Vec::new();
        let mut cuts = Vec::with_capacity(self.walk.cuts.len());
        for c in &self.walk.cuts {
            let start = out.len();
            let placed = Self::cut_rows(c, p, &mut rows, &mut out);
            cuts.push(placed.then_some((start, out.len() - start)));
        }
        let tail = out.len();
        self.tail_rows(q, virtual_q, &mut out);
        (out, ConstraintLayout { cuts, tail })
    }

    /// The driver rows and the virtual mates' rows, after the cuts' (their count depends
    /// only on the walk's structure).
    fn tail_rows(
        &self,
        q: &[Vec<f64>],
        virtual_q: &[f64],
        out: &mut Vec<(StaticsConstraint, f64)>,
    ) {
        for &(joint, component, at) in &self.drivers {
            if let Some(value) = q.get(joint).and_then(|row| row.get(component)) {
                out.push((StaticsConstraint::Driver { joint, component }, value - at));
            }
        }
        for edge in &self.walk.tree {
            let Some(mate) = &edge.virtual_mate else {
                continue;
            };
            let values = virtual_q.get(mate.start..).unwrap_or_default();
            for (&axis, &value) in mate.axes.iter().zip(values) {
                let connector = edge.connector;
                let kind = match axis {
                    VirtualAxis::NestLift => StaticsConstraint::NestLift { connector },
                    _ => StaticsConstraint::UnmodeledReaction { connector },
                };
                out.push((kind, value));
            }
        }
    }

    /// The rows of one cut at placements `p`, appended to `out`; `false` (nothing
    /// appended) when one of its members is unplaced.
    fn cut_rows(
        c: &CutEdge,
        p: &[Option<Transform>],
        rows: &mut Vec<f64>,
        out: &mut Vec<(StaticsConstraint, f64)>,
    ) -> bool {
        {
            let a = p.get(c.member_a).copied().flatten();
            let b = p.get(c.member_b).copied().flatten();
            let (Some(a), Some(b)) = (a, b) else {
                return false;
            };
            let e = c.error(&a.compose(&c.f_a), &b.compose(&c.f_b));
            rows.clear();
            constrained_components(c.kind, &e, c.at, rows);
            for (i, &v) in rows.iter().enumerate() {
                let (kind, scale) = match (c.kind, c.joint, i) {
                    (ConnectorKind::Nested, _, 2) => (
                        StaticsConstraint::NestLift {
                            connector: c.connector,
                        },
                        1.0,
                    ),
                    (ConnectorKind::Dovetail { .. }, _, 2) => (
                        StaticsConstraint::UnmodeledReaction {
                            connector: c.connector,
                        },
                        1.0,
                    ),
                    (ConnectorKind::Nested, _, 5)
                    | (
                        ConnectorKind::Bolted { .. } | ConnectorKind::BoltedWithWasher { .. },
                        _,
                        5,
                    )
                    | (ConnectorKind::Rest { .. }, _, _) => (
                        StaticsConstraint::UnmodeledReaction {
                            connector: c.connector,
                        },
                        if i == 0 { 1.0 } else { ROT_SCALE_MM },
                    ),
                    (
                        ConnectorKind::Pivot { .. } | ConnectorKind::Flexure { .. },
                        Some(joint),
                        5,
                    ) => (
                        StaticsConstraint::Driver {
                            joint,
                            component: 0,
                        },
                        ROT_SCALE_MM,
                    ),
                    (ConnectorKind::Slide { .. }, Some(joint), 4)
                    | (ConnectorKind::Rail { .. }, Some(joint), 5) => (
                        StaticsConstraint::Driver {
                            joint,
                            component: 0,
                        },
                        1.0,
                    ),
                    _ => {
                        let rotational = match c.kind {
                            ConnectorKind::Slide { .. } | ConnectorKind::Rail { .. } => i >= 2,
                            _ => i >= 3,
                        };
                        (
                            StaticsConstraint::Closure,
                            if rotational { ROT_SCALE_MM } else { 1.0 },
                        )
                    }
                };
                out.push((kind, v / scale));
            }
        }
        true
    }

    /// The members coordinate `index` (a joint coordinate of [`Self::coordinates`], or past
    /// them a virtual one) moves: the children of the tree edges below the edges it turns.
    pub fn moved_by(&self, index: usize) -> impl Iterator<Item = usize> + '_ {
        self.reach
            .get(index)
            .into_iter()
            .flat_map(|r| r.edges.iter().map(|&e| self.walk.tree[e].child))
    }

    /// Whether the rows of [`Self::constraints`] can depend on coordinate `index` (a joint
    /// coordinate of [`Self::coordinates`], or past them a virtual one), or it can move one
    /// of the `watched` members: it is virtual (its own row), a driver (its own row), or it
    /// moves a member of a loop-closing cut or a watched one. A coordinate for which this is
    /// `false` moves only members no row reads — every row and every watched member's
    /// placement is the same, bit for bit, whatever its value (a placement is composed
    /// along the tree path from the root, and such a coordinate turns no edge on the path to
    /// any of them).
    pub fn observes(&self, index: usize, watched: &[bool]) -> bool {
        let Some(&(joint, component)) = self.coordinates.get(index) else {
            return true;
        };
        let Some(reach) = self.reach.get(index) else {
            return true;
        };
        self.drivers
            .iter()
            .any(|&(j, c, _)| (j, c) == (joint, component))
            || !reach.cuts.is_empty()
            || reach.edges.iter().any(|&e| {
                self.walk
                    .tree
                    .get(e)
                    .is_none_or(|edge| watched.get(edge.child).copied().unwrap_or(true))
            })
    }

    /// The placements and constraints after coordinate `index` (a joint coordinate of
    /// [`Self::coordinates`], or past them a virtual one) alone moved from the sample
    /// `base_p` / `base_rows` was taken at: `q` / `virtual_q` are the moved coordinates.
    /// Only the members below the edges that coordinate turns are placed again, and only
    /// the cuts between them measured again — the very computation of a full walk
    /// ([`Self::placements`], [`Self::constraints`]) for every number it can change, and
    /// the base's number for every other, so the result is identical to a full sample.
    pub fn delta(
        &self,
        design: &Design,
        q: &[Vec<f64>],
        virtual_q: &[f64],
        index: usize,
        (base_p, base_rows, layout): DeltaBase<'_>,
    ) -> (Vec<Option<Transform>>, Vec<(StaticsConstraint, f64)>) {
        let mut p = base_p.to_vec();
        let mut out = base_rows.to_vec();
        let Some(reach) = self.reach.get(index) else {
            return (
                self.placements(design, q, virtual_q),
                self.constraints(q, base_p, virtual_q),
            );
        };
        for &e in &reach.edges {
            FastWalk::place_edge(design, &self.walk.tree[e], q, virtual_q, &mut p);
        }
        let mut rows = Vec::new();
        let mut cut_out = Vec::new();
        for &ci in &reach.cuts {
            let (Some(c), Some(Some((start, len)))) = (self.walk.cuts.get(ci), layout.cuts.get(ci))
            else {
                continue;
            };
            cut_out.clear();
            Self::cut_rows(c, &p, &mut rows, &mut cut_out);
            if cut_out.len() == *len {
                out[*start..start + len].copy_from_slice(&cut_out);
            }
        }
        out.truncate(layout.tail);
        self.tail_rows(q, virtual_q, &mut out);
        (p, out)
    }
}

/// A full statics sample a one-coordinate move starts from ([`StaticsWalk::delta`]): its
/// placements, its constraint rows and where they are.
pub(crate) type DeltaBase<'a> = (
    &'a [Option<Transform>],
    &'a [(StaticsConstraint, f64)],
    &'a ConstraintLayout,
);

/// Where a statics sample's constraint rows are: each cut's `(start, count)` (`None`:
/// unplaced, no rows), then from `tail` on the driver and virtual-mate rows.
#[derive(Clone, Debug, Default)]
pub(crate) struct ConstraintLayout {
    cuts: Vec<Option<(usize, usize)>>,
    tail: usize,
}

/// What one statics coordinate can move: the tree edges to place again (in walk order:
/// the subtrees below the edges it turns) and the cuts with a member among them.
#[derive(Clone, Debug, Default)]
struct CoordinateReach {
    edges: Vec<usize>,
    cuts: Vec<usize>,
}

/// The relative transform `P[a]⁻¹·P[b]` of two placed members (identity if unplaced).
fn relative(solved: &crate::assembly::SolveResult, a: usize, b: usize) -> Transform {
    match (solved.placement(a), solved.placement(b)) {
        (Some(pa), Some(pb)) => pa.inverse().compose(&pb),
        _ => Transform::IDENTITY,
    }
}

/// Append the constrained components of a closure error `e = W_a⁻¹·W_b` (the second
/// frame seen from the first) for a connector of `kind`: what must be zero for the loop
/// to close (positions in mm, rotations × `ROT_SCALE_MM`). A cut joint with a pose `at`
/// also pins its coordinate.
fn constrained_components(kind: ConnectorKind, e: &Transform, at: Option<f64>, out: &mut Vec<f64>) {
    let p = e.trans;
    let m = &e.rot;
    let l = ROT_SCALE_MM;
    let tilt = [m[0][2] * l, m[1][2] * l];
    let spin = (m[1][0] - m[0][1]) / 2.0 * l;
    match kind {
        ConnectorKind::Flexure { .. } => {
            out.extend_from_slice(&[p[0], p[1], p[2], tilt[0], tilt[1]]);
            if at.is_some() {
                out.push(m[1][0].atan2(m[0][0]) * l);
            }
        }
        ConnectorKind::Pivot { .. } => {
            out.extend_from_slice(&[p[0], p[1], p[2], tilt[0], tilt[1]]);
            if let Some(a) = at {
                let th = m[1][0].atan2(m[0][0]);
                out.push(wrap_angle(th - a) * l);
            }
        }
        ConnectorKind::Slide { .. } => {
            out.extend_from_slice(&[p[0], p[1], tilt[0], tilt[1]]);
            if let Some(a) = at {
                out.push(p[2] - a);
            }
        }
        ConnectorKind::Rail { .. } => {
            out.extend_from_slice(&[p[0], p[1], tilt[0], tilt[1], spin]);
            if let Some(a) = at {
                out.push(p[2] - a);
            }
        }
        ConnectorKind::Rest { .. } => out.extend_from_slice(&[p[2], tilt[0], tilt[1]]),
        _ => {
            let rv = [
                (m[2][1] - m[1][2]) / 2.0 * l,
                (m[0][2] - m[2][0]) / 2.0 * l,
                (m[1][0] - m[0][1]) / 2.0 * l,
            ];
            out.extend_from_slice(&[p[0], p[1], p[2], rv[0], rv[1], rv[2]]);
        }
    }
}

/// An angle wrapped into `(−π, π]`.
fn wrap_angle(a: f64) -> f64 {
    let t = std::f64::consts::TAU;
    let mut x = a % t;
    if x <= -std::f64::consts::PI {
        x += t;
    } else if x > std::f64::consts::PI {
        x -= t;
    }
    x
}

/// The ACTUAL coordinate values of every mechanism joint in a solved placement: a tree
/// joint's from `solved.coords`; a loop-closing (cut) joint's read back from its two
/// world frames (`E = W_a⁻¹·W_b`: a pivot's turn `atan2(E₁₀, E₀₀)`, a slide's / rail's
/// travel `E.z`, a rest's `(x, y, turn)`). `None` for a joint whose frames are unplaced.
pub fn joint_values(
    design: &Design,
    graph: &crate::assembly::AssemblyGraph,
    solved: &crate::assembly::SolveResult,
) -> Vec<Option<Vec<f64>>> {
    let mut out: Vec<Option<Vec<f64>>> = vec![None; design.mech_joints.len()];
    for e in &graph.edges {
        let Some(conn) = design.connectors.get(e.connector) else {
            continue;
        };
        let Some(j) = conn.kind.mech_joint() else {
            continue;
        };
        let (Some(wa), Some(wb)) = (
            crate::assembly::world_interface_frame(design, graph, solved, conn.a, e.a),
            crate::assembly::world_interface_frame(design, graph, solved, conn.b, e.b),
        ) else {
            continue;
        };
        let m = wa.inverse().compose(&wb);
        let th = m.rot[1][0].atan2(m.rot[0][0]);
        out[j] = Some(match design.mech_joints[j].kind {
            MechKind::Pivot | MechKind::Flexure { .. } => vec![th],
            MechKind::Slide | MechKind::Rail => vec![m.trans[2]],
            MechKind::PathRail { rail } => {
                let guess = solved
                    .coords
                    .get(j)
                    .and_then(|q| q.first().copied())
                    .unwrap_or(m.trans[2]);
                match design.path_rails.get(rail) {
                    Some(r) => vec![r.coordinate(&m, guess)],
                    None => vec![m.trans[2]],
                }
            }
            MechKind::Rest => vec![m.trans[0], m.trans[1], th],
        });
    }
    out
}

/// `E0777` for every ranged joint whose solved coordinate lies outside its range (a
/// dependent joint the drivers push past its stop), with the value.
pub fn range_diagnostics(
    design: &Design,
    graph: &crate::assembly::AssemblyGraph,
    solved: &crate::assembly::SolveResult,
) -> Vec<crate::diag::Diagnostic> {
    let mut out = Vec::new();
    if design.mech_joints.is_empty() {
        return out;
    }
    // A rest holds by the part's weight: its support must face UP (the ground's +Z) within
    // 45°, else nothing keeps the part on it. That the solved part really TOUCHES its
    // support is measured with the kernel (`retention::prove_retention`, E0786): coincident
    // locator frames say nothing about where the solids are.
    for e in &graph.edges {
        let Some(conn) = design.connectors.get(e.connector) else {
            continue;
        };
        let ConnectorKind::Rest { joint } = conn.kind else {
            continue;
        };
        let Some(w) = crate::assembly::world_interface_frame(design, graph, solved, conn.a, e.a)
        else {
            continue;
        };
        let up = w.z_axis()[2];
        if up < std::f64::consts::FRAC_1_SQRT_2 - 1e-9 {
            if let Some(spec) = design.mech_joints.get(joint) {
                out.push(
                    crate::diag::Diagnostic::error(
                        format!(
                            "this `rest` support faces {:.1}° away from up (the ground's +Z): \
                             a part only set down stays on a support that faces up within 45°. \
                             Fasten it (`screw`, `glue`, …) or turn the support's locator so its \
                             +Z points up out of the support",
                            up.clamp(-1.0, 1.0).acos().to_degrees()
                        ),
                        spec.span,
                    )
                    .with_code("E0775"),
                );
            }
        }
    }
    for (j, v) in joint_values(design, graph, solved).into_iter().enumerate() {
        let spec = &design.mech_joints[j];
        let (Some(v), Some((lo, hi))) = (v, spec.range) else {
            continue;
        };
        let x = v[0];
        // A pivot's turn is compared modulo a full turn, nearest to the range.
        let x = if spec.kind == MechKind::Pivot {
            let mid = (lo + hi) / 2.0;
            mid + wrap_angle(x - mid)
        } else {
            x
        };
        if x < lo - 1e-7 || x > hi + 1e-7 {
            let show = |v: f64| {
                if spec.kind.is_angular() {
                    format!("{:.3}°", v.to_degrees())
                } else if matches!(spec.kind, MechKind::PathRail { .. }) {
                    format!("s = {:.4}mm", shown_value(design, j, v))
                } else {
                    format!("{v:.4}mm")
                }
            };
            out.push(
                crate::diag::Diagnostic::error(
                    format!(
                        "in this pose the `{}` is at {}, outside its range {} .. {}: the other \
                         joints of its loop push it past its stop",
                        spec.kind.form(),
                        show(x),
                        show(lo),
                        show(hi)
                    ),
                    spec.span,
                )
                .with_code("E0777"),
            );
        }
    }
    out
}

/// The `rack_drive`s that no EMITTED deliverable couples (pipeline, beside
/// [`crate::ride::emitted_diagnostics`]): a drive whose `rail_along` and `pivot` an emitted
/// assembly holds only one of (a part the other joins is another deliverable's, or left
/// out), while no emitted assembly holds both, is `E0526` — the carriage's travel would turn
/// the pinion nowhere. Another deliverable that reuses some of the machine's parts beside the
/// whole machine is a partial view, not a split; an assembly that is built but never emitted
/// couples nothing. `graphs`: one per emitted root, nested sub-assemblies flattened.
/// Deterministic (drive order, then graph order).
pub(crate) fn split_drive_diagnostics(
    design: &Design,
    graphs: &[crate::assembly::AssemblyGraph],
) -> Vec<Diagnostic> {
    let mut out = Vec::new();
    for d in &design.rack_drives {
        let holds = |graph: &crate::assembly::AssemblyGraph, joint: usize| {
            graph.edges.iter().any(|e| {
                design
                    .connectors
                    .get(e.connector)
                    .and_then(|c| c.kind.mech_joint())
                    == Some(joint)
            })
        };
        if graphs
            .iter()
            .any(|g| holds(g, d.rail_joint) && holds(g, d.pivot_joint))
        {
            continue;
        }
        let Some(rail_in) =
            graphs.iter().find_map(
                |g| match (holds(g, d.rail_joint), holds(g, d.pivot_joint)) {
                    (true, false) => Some(true),
                    (false, true) => Some(false),
                    _ => None,
                },
            )
        else {
            continue;
        };
        let (held, missing) = if rail_in {
            ("its `rail_along`", "the pinion's `pivot`")
        } else {
            ("the pinion's `pivot`", "its `rail_along`")
        };
        let span_of = |j: usize| design.mech_joints.get(j).map(|m| m.span);
        let mut diag = Diagnostic::error(
            format!(
                "`rack_drive`: this assembly holds {held} but not {missing} (a part it joins is \
                 emitted as another deliverable, or left out of this one), and no emitted \
                 assembly holds both, so the carriage's travel turns the pinion nowhere: the \
                 `rail_along` and the `pivot` of a `rack_drive` must be in the same assembly — \
                 emit the track, the carriage and the pinion in one `assembly(..)`"
            ),
            d.span,
        )
        .with_code("E0526");
        for (j, what) in [
            (d.rail_joint, "the `rail_along`"),
            (d.pivot_joint, "the `pivot`"),
        ] {
            if let Some(s) = span_of(j) {
                diag = diag.with_label(Label::new(s, what));
            }
        }
        out.push(diag);
    }
    out
}

/// The check of every `rack_drive` whose rail and pivot are in `graph`, in the placed pose
/// `solved` ([`crate::path_rail::drive_geometry`]): `E0526` when the pinion is not on the
/// rack's pitch line (its axis across the rack, on its pivot's axis, its centre at the pitch
/// point's `s`, each within [`ON_RACK_MM`] at the pinion's size; its centre the pitch radius
/// (+ half a module at most, − a quarter, its flanks clear of the rack's) from the pitch line, its face over
/// the rack's) or the carriage's range takes it off the rack's teeth
/// ([`crate::path_rail::RackDrive::off_teeth`]), `E0527` when its teeth do not mesh the
/// rack's in phase (a tooth further off the middle of its gap than the backlash its centre
/// offset leaves). A drive with only ONE of its rail and pivot in `graph` is left to the
/// pipeline's check over every emitted deliverable ([`split_drive_diagnostics`]: `E0526`
/// when no emitted assembly holds both).
pub fn rack_drive_diagnostics(
    design: &Design,
    graph: &crate::assembly::AssemblyGraph,
    solved: &crate::assembly::SolveResult,
) -> Vec<Diagnostic> {
    let mut out = Vec::new();
    for d in &design.rack_drives {
        let present = |joint: usize| {
            graph.edges.iter().any(|e| {
                design
                    .connectors
                    .get(e.connector)
                    .and_then(|c| c.kind.mech_joint())
                    == Some(joint)
            })
        };
        let bad = |msg: String| {
            Diagnostic::error(format!("`rack_drive`: {msg}"), d.span).with_code("E0526")
        };
        match (present(d.rail_joint), present(d.pivot_joint)) {
            (false, false) => continue,
            (true, true) => {}
            // Only one of them: the drive cannot couple in this graph — a partial view, or a
            // drive coupled nowhere. Which one depends on EVERY emitted deliverable, so the
            // pipeline decides it ([`split_drive_diagnostics`]): never skipped silently.
            (_, _) => continue,
        }
        let (rail, pose) = match drive_pose(design, graph, solved, d) {
            Ok(x) => x,
            Err(why) => {
                out.push(bad(why));
                continue;
            }
        };
        let Some(g) = crate::path_rail::drive_geometry(d, rail, &pose) else {
            out.push(bad(format!(
                "the rack's pitch line cannot be evaluated at s = {:.4}mm",
                pose.s
            )));
            continue;
        };
        let m = d.module;
        let r = d.pitch_radius();
        // An angle counts by how far it moves the gear's farthest point.
        let (axis_mm, pivot_mm) = (g.axis_tilt * d.reach(), g.pivot_tilt * d.reach());
        if axis_mm > ON_RACK_MM {
            out.push(bad(format!(
                "the pinion's axis is {:.4}° off the rack's face-width direction (across the \
                 rack, perpendicular to its pitch line and to its teeth), {axis_mm:.4}mm at its \
                 teeth: they would not run along the rack's — turn the pinion so its axis lies \
                 along the rack's face width (within {ON_RACK_MM}mm)",
                g.axis_tilt.to_degrees()
            )));
            continue;
        }
        if pivot_mm > ON_RACK_MM || g.pivot_off > ON_RACK_MM {
            out.push(bad(format!(
                "the gear does not turn about its `pivot`: its axis is {:.4}° ({pivot_mm:.4}mm at \
                 its teeth) and {:.4}mm off the pivot's — the pivot's frames must sit on the \
                 gear's axis (within {ON_RACK_MM}mm)",
                g.pivot_tilt.to_degrees(),
                g.pivot_off
            )));
            continue;
        }
        if g.along.abs() > ON_RACK_MM {
            out.push(bad(format!(
                "the pinion's centre is {:.4}mm along the path from the rack's pitch point at the \
                 carriage's s = {:.4}mm: put the pinion at the same s as the pitch point (x, y, \
                 0) the rack was laid with",
                g.along, g.s
            )));
            continue;
        }
        if g.offset.abs() > 0.5 * m + 1e-9 {
            out.push(bad(format!(
                "the pinion's pitch circle (radius {r:.4}mm = module · teeth / 2) is {:.4}mm \
                 {} the rack's pitch line at s = {:.4}mm: its centre must sit the pitch radius \
                 from the pitch line along the teeth's direction (dx, dy), plus at most {:.4}mm \
                 (half a module) of backlash offset",
                g.offset.abs(),
                if g.offset > 0.0 { "clear of" } else { "into" },
                g.s,
                0.5 * m
            )));
            continue;
        }
        // A tooth reaches a module past the pitch line, a gap a quarter of one further.
        if -g.offset > 0.25 * m + ON_RACK_MM {
            out.push(bad(format!(
                "the pinion is pressed into the rack at s = {:.4}mm: its pitch circle reaches \
                 {:.4}mm past the rack's pitch line, more than the {:.4}mm (a quarter of the \
                 module) between the tips and the roots, so its teeth would cut into the rack's \
                 root whatever the backlash — move its centre away from the rack",
                g.s,
                -g.offset,
                0.25 * m
            )));
            continue;
        }
        if -g.backlash > 2.0 * ON_RACK_MM {
            out.push(bad(format!(
                "the pinion is pressed into the rack at s = {:.4}mm: its pitch circle reaches \
                 {:.4}mm past the rack's pitch line, so its flanks overlap the rack teeth's by \
                 {:.4}mm (the rack's own backlash of {:.4}mm counted) — move its centre away from \
                 the rack, or give `rack_along` more backlash",
                g.s, -g.offset, -g.backlash, d.rack_backlash
            )));
            continue;
        }
        if g.face_overlap <= 0.0 {
            out.push(bad(format!(
                "the pinion's face misses the rack's by {:.4}mm across the rack (its face width \
                 runs along the pinion's axis): move the pinion along its axis over the rack",
                -g.face_overlap
            )));
            continue;
        }
        // The pinion must stay on the rack's teeth over the carriage's whole range (the phase
        // below extrapolates the tooth pattern past the rack's ends).
        let rail_joint = design.mech_joints.get(d.rail_joint);
        if let Some((lo, hi)) = rail_joint
            .and_then(|m| m.range)
            .map(|(a, b)| (rail.shown(a), rail.shown(b)))
        {
            let half = d.pitch() / 2.0;
            let off = match d.off_teeth(rail, &g, lo, hi) {
                None => None,
                Some(crate::path_rail::OffTeeth::Unreadable { s }) => Some(format!(
                    "the rack's pitch line cannot be evaluated at s = {s:.4}mm"
                )),
                Some(crate::path_rail::OffTeeth::Off {
                    past_last: true,
                    edge,
                    ..
                }) => Some(format!(
                    "the carriage's range s = {lo:.4}mm .. {hi:.4}mm takes the pinion past the \
                     rack's last tooth (at s = {:.4}mm): {} its contact passes the middle of the \
                     gap after that tooth, where the rack ends (half a tooth pitch, {half:.4}mm, \
                     past it), and the range runs on to s = {hi:.4}mm — lay the rack's teeth \
                     over the whole travel (`rack_along`'s s0 .. s1) or end the `rail_along`'s \
                     range by s = {edge:.4}mm",
                    d.rack_s1,
                    if edge <= lo + 1e-9 {
                        format!("from the range's start s = {lo:.4}mm")
                    } else {
                        format!("at s = {edge:.4}mm")
                    },
                )),
                Some(crate::path_rail::OffTeeth::Off {
                    past_last: false,
                    by,
                    edge,
                    ..
                }) => Some(format!(
                    "the carriage's range s = {lo:.4}mm .. {hi:.4}mm takes the pinion before the \
                     rack's first tooth (at s = {:.4}mm): at the range's start its contact lies \
                     {by:.4}mm of rolling before that tooth, more than half a tooth pitch \
                     ({half:.4}mm, the middle of the gap before it, where the rack ends), and {} \
                     — lay the rack's teeth over the whole travel (`rack_along`'s s0 .. s1) or \
                     start the `rail_along`'s range at s = {edge:.4}mm",
                    d.rack_s0,
                    if edge >= hi - 1e-9 {
                        "never reaches the rack inside the range".to_string()
                    } else {
                        format!("reaches the rack only at s = {edge:.4}mm")
                    },
                )),
                Some(crate::path_rail::OffTeeth::Shifted { excess, end, off }) => Some(format!(
                    "the rack goes all round its loop, but its teeth do not close: its last tooth \
                     (at s = {:.4}mm) stands {excess:.4}mm of rolling more than a tooth pitch \
                     before its first, so each lap shifts them by that against the pinion's. Over \
                     the carriage's range s = {lo:.4}mm .. {hi:.4}mm a rack tooth comes to sit \
                     {off:.4}mm off the middle of the pinion's gap (toward s = {end:.4}mm), more \
                     than the {:.4}mm the backlash leaves — size the loop so its pitch line rolls \
                     a whole number of tooth pitches a lap, leave more backlash, or keep the range \
                     to fewer laps",
                    d.rack_s1,
                    0.5 * g.backlash
                )),
            };
            if let Some(msg) = off {
                let mut diag = bad(msg);
                if let Some(m) = rail_joint {
                    diag = diag.with_label(Label::new(m.span, "the carriage's range"));
                }
                out.push(diag);
            }
        }
        if g.phase.abs() > g.play() {
            let pitch = d.pitch();
            out.push(
                Diagnostic::error(
                    format!(
                        "`rack_drive`: the pinion meshes the rack out of phase at s = {:.4}mm: a \
                         rack tooth sits {:.4}mm ({:.3} of a tooth pitch) off the middle of the \
                         pinion's gap, more than the {:.4}mm the backlash leaves{} — turn the \
                         pinion {:.4}° about its axis (or move the rack's first tooth s0 by \
                         {:.4}mm)",
                        g.s,
                        g.phase.abs(),
                        g.phase.abs() / pitch,
                        0.5 * g.backlash,
                        if g.phase.abs() > 0.35 * pitch {
                            ": a tooth on a tooth"
                        } else {
                            ""
                        },
                        (g.phase / r).to_degrees(),
                        g.phase
                    ),
                    d.span,
                )
                .with_code("E0527"),
            );
        }
    }
    out
}

/// Every mechanism joint's coordinates, filled from `coords` where given and the pose
/// value otherwise.
pub fn full_coords(design: &Design, coords: &[Vec<f64>]) -> Vec<Vec<f64>> {
    (0..design.mech_joints.len())
        .map(|j| match coords.get(j) {
            Some(q) if q.len() == coordinate_count(design.mech_joints[j].kind) => q.clone(),
            _ => pose_value(design, j),
        })
        .collect()
}

/// SOLVE the mechanism's joint coordinates for one pose: every joint with an `at` (and
/// every `overrides` entry) is a DRIVER held at its value; every other coordinate of a
/// spanning-tree joint is moved so every loop-closing connector closes. The drivers are
/// ramped from the modeled pose in `RAMP_STEPS` steps (continuation); each step runs a
/// damped Gauss-Newton (Levenberg-Marquardt) with a finite-difference Jacobian and a
/// dense in-crate solver. Bounded (`MAX_ITERATIONS` per step), deterministic.
pub fn solve_pose(
    design: &Design,
    graph: &crate::assembly::AssemblyGraph,
    overrides: &[CoordOverride],
) -> PoseSolution {
    if crate::spring_statics::requested(design) {
        match crate::spring_statics::solve(design, graph, overrides) {
            Ok(Some(result)) => return result.pose,
            Ok(None) => {}
            Err(diagnostic) => {
                // Keep the actual geometric closure for diagnostics when
                // the physical equilibrium cannot be placed.
                let mut pose = solve_geometric_pose(design, graph, overrides);
                pose.converged = false;
                pose.statics_diagnostic = Some(diagnostic);
                return pose;
            }
        }
    }
    solve_geometric_pose(design, graph, overrides)
}

pub(crate) fn solve_geometric_pose(
    design: &Design,
    graph: &crate::assembly::AssemblyGraph,
    overrides: &[CoordOverride],
) -> PoseSolution {
    let nj = design.mech_joints.len();
    // The target pose of the drivers; the start = the modeled pose (0).
    let mut target = full_coords(design, &[]);
    let mut fixed: Vec<Vec<bool>> = (0..nj)
        .map(|j| {
            let spec = &design.mech_joints[j];
            let n = coordinate_count(spec.kind);
            vec![spec.at.is_some() && spec.kind != MechKind::Rest; n]
        })
        .collect();
    for &(j, c, v) in overrides {
        if let (Some(t), Some(f)) = (
            target.get_mut(j).and_then(|q| q.get_mut(c)),
            fixed.get_mut(j).and_then(|q| q.get_mut(c)),
        ) {
            *t = v;
            *f = true;
        }
    }
    let zero: Vec<Vec<f64>> = (0..nj)
        .map(|j| vec![0.0; coordinate_count(design.mech_joints[j].kind)])
        .collect();
    let walk = FastWalk::build(design, graph, &zero);
    // A `rack_drive`n pivot is no unknown: its coordinate follows its rail's.
    for c in &walk.couplings {
        if let Some(f) = fixed.get_mut(c.pivot).and_then(|v| v.first_mut()) {
            *f = true;
        }
        if let Some(t) = target.get_mut(c.pivot).and_then(|v| v.first_mut()) {
            *t = 0.0;
        }
    }
    // The unknowns: every not-fixed coordinate of a TREE mechanism joint.
    let mut unknowns: Vec<(usize, usize)> = Vec::new();
    for e in &walk.tree {
        if let EdgeMotion::Joint { joint, .. } = e.motion {
            for (c, &is_fixed) in fixed[joint].iter().enumerate() {
                if !is_fixed && !unknowns.contains(&(joint, c)) {
                    unknowns.push((joint, c));
                }
            }
        }
    }
    let mut q = zero.clone();
    // Cut joints with an `at` read it from their own equation; pin the fixed tree ones.
    let set_drivers = |q: &mut Vec<Vec<f64>>, s: f64| {
        for j in 0..nj {
            for c in 0..q[j].len() {
                if fixed[j][c] {
                    q[j][c] = target[j][c] * s;
                }
            }
        }
    };
    let mut sol = PoseSolution {
        unknowns: unknowns.len(),
        ..PoseSolution::default()
    };
    // A loop-closing (cut) joint is not a tree coordinate: its driver — its `at`, or the
    // override that fixes it (the motion sweep drives a ranged joint that may close a
    // loop) — is the extra equation of its cut. A rest has no driver.
    let cut_driver: Vec<Option<f64>> = walk
        .cuts
        .iter()
        .map(|cut| {
            let j = cut.joint?;
            if design.mech_joints.get(j)?.kind == MechKind::Rest {
                return None;
            }
            match (fixed.get(j)?.first(), target.get(j)?.first()) {
                (Some(true), Some(&v)) => Some(v),
                _ => None,
            }
        })
        .collect();
    // What each unknown moves, for the Jacobian's columns.
    let reach: Vec<CoordinateReach> = unknowns.iter().map(|&(j, _)| walk.reach(j)).collect();
    let mut walk_cuts_at = walk.clone();
    let ramp = if target.iter().flatten().any(|v| *v != 0.0) {
        RAMP_STEPS
    } else {
        1
    };
    for step in 1..=ramp {
        let s = step as f64 / ramp as f64;
        set_drivers(&mut q, s);
        // A cut joint's driver is ramped as well.
        for (c, driver) in walk_cuts_at.cuts.iter_mut().zip(cut_driver.iter()) {
            c.at = driver.map(|a| a * s);
        }
        if unknowns.is_empty() {
            continue;
        }
        levenberg_marquardt(design, &walk_cuts_at, &mut q, (&unknowns, &reach));
    }
    // Judged with every driver at its full value (the last ramp step's equations).
    let r = walk_cuts_at.residuals(design, &q);
    sol.equations = r.len();
    sol.residual = r.iter().fold(0.0_f64, |m, v| m.max(v.abs()));
    sol.converged = sol.residual <= CONVERGED_MM * 1e3;
    if !unknowns.is_empty() && !r.is_empty() {
        let jac = jacobian(design, &walk_cuts_at, &q, (&unknowns, &reach), &r);
        sol.rank = numeric_rank(&jac, r.len(), unknowns.len());
    }
    // Keep the overrides' / drivers' exact values (not ramped float noise).
    set_drivers(&mut q, 1.0);
    let _ = &mut target;
    walk.couple(design, &mut q);
    sol.coords = q;
    sol
}

/// The forward-difference Jacobian (row-major, `m × n`) of the residuals `r0` at `q`
/// (`walk.residuals(q)`), each unknown with its [`FastWalk::reach`].
///
/// A column moves one unknown: only the edges it reaches are placed again and only the
/// cuts it reaches measured again — the very computation of a full walk for every residual
/// it can change; every other residual is `r0`'s own, whose difference `(r − r) / h` is the
/// `+0` the column starts at. So a finite `r0` gives the full walk's Jacobian bit for bit
/// (a non-finite one, whose differences are NaN, takes the full walks).
fn jacobian(
    design: &Design,
    walk: &FastWalk,
    q: &[Vec<f64>],
    (unknowns, reach): (&[(usize, usize)], &[CoordinateReach]),
    r0: &[f64],
) -> Vec<f64> {
    let (m, n) = (r0.len(), unknowns.len());
    let mut jac = vec![0.0; m * n];
    let mut qq = q.to_vec();
    if reach.len() == n && r0.iter().all(|v| v.is_finite()) {
        let p0 = walk.place(design, q);
        // Where each cut's residuals are in `r0` (`None`: unplaced, none).
        let mut layout = Vec::with_capacity(walk.cuts.len());
        let mut rows = Vec::new();
        for c in &walk.cuts {
            let start = rows.len();
            let placed = FastWalk::cut_residuals(c, &p0, &mut rows);
            layout.push(placed.then_some((start, rows.len() - start)));
        }
        if rows.len() == m {
            let mut p = p0.clone();
            let mut cut = Vec::new();
            for (k, (&(j, c), reach)) in unknowns.iter().zip(reach).enumerate() {
                if reach.cuts.is_empty() {
                    continue;
                }
                let Some(saved) = qq.get(j).and_then(|v| v.get(c)).copied() else {
                    continue;
                };
                qq[j][c] = saved + FD_STEP;
                for &e in &reach.edges {
                    FastWalk::place_edge(design, &walk.tree[e], &qq, &[], &mut p);
                }
                for &ci in &reach.cuts {
                    let (Some(edge), Some(Some((start, len)))) =
                        (walk.cuts.get(ci), layout.get(ci))
                    else {
                        continue;
                    };
                    cut.clear();
                    if FastWalk::cut_residuals(edge, &p, &mut cut) && cut.len() == *len {
                        for (i, v) in cut.iter().enumerate() {
                            jac[(start + i) * n + k] = (v - r0[start + i]) / FD_STEP;
                        }
                    }
                }
                for &e in &reach.edges {
                    let child = walk.tree[e].child;
                    p[child] = p0[child];
                }
                qq[j][c] = saved;
            }
            // Debug builds check every column against the full walks.
            debug_assert!(
                jac.iter()
                    .zip(&jacobian(design, walk, q, (unknowns, &[]), r0))
                    .all(|(a, b)| a.to_bits() == b.to_bits()),
                "an incremental loop-solver Jacobian differs"
            );
            return jac;
        }
    }
    for (k, &(j, c)) in unknowns.iter().enumerate() {
        let saved = qq[j][c];
        qq[j][c] = saved + FD_STEP;
        let r1 = walk.residuals(design, &qq);
        qq[j][c] = saved;
        for i in 0..m.min(r1.len()) {
            jac[i * n + k] = (r1[i] - r0[i]) / FD_STEP;
        }
    }
    jac
}

/// Damped Gauss-Newton on the unknown coordinates (in place). Bounded.
fn levenberg_marquardt(
    design: &Design,
    walk: &FastWalk,
    q: &mut [Vec<f64>],
    (unknowns, reach): (&[(usize, usize)], &[CoordinateReach]),
) {
    let n = unknowns.len();
    let mut r = walk.residuals(design, q);
    let mut cost: f64 = r.iter().map(|v| v * v).sum();
    let mut lambda = 1e-6;
    for _ in 0..MAX_ITERATIONS {
        if r.iter().all(|v| v.abs() <= CONVERGED_MM) {
            return;
        }
        let m = r.len();
        let jac = jacobian(design, walk, q, (unknowns, reach), &r);
        // Normal equations: (JᵀJ + λ·diag(JᵀJ) + ε) Δ = −Jᵀr.
        let mut jtj = vec![0.0; n * n];
        let mut jtr = vec![0.0; n];
        for i in 0..m {
            let row = &jac[i * n..(i + 1) * n];
            for a in 0..n {
                if row[a] == 0.0 {
                    continue;
                }
                jtr[a] += row[a] * r[i];
                for b in 0..n {
                    jtj[a * n + b] += row[a] * row[b];
                }
            }
        }
        let mut improved = false;
        for _ in 0..12 {
            let mut a = jtj.clone();
            for d in 0..n {
                a[d * n + d] += lambda * jtj[d * n + d] + 1e-12;
            }
            let rhs: Vec<f64> = jtr.iter().map(|v| -v).collect();
            let Some(delta) = solve_dense(&a, &rhs, n) else {
                lambda *= 10.0;
                continue;
            };
            let mut trial = q.to_vec();
            for (k, &(j, c)) in unknowns.iter().enumerate() {
                trial[j][c] += delta[k];
            }
            let rt = walk.residuals(design, &trial);
            let ct: f64 = rt.iter().map(|v| v * v).sum();
            if ct.is_finite() && ct < cost {
                for (dst, src) in q.iter_mut().zip(trial) {
                    *dst = src;
                }
                r = rt;
                cost = ct;
                lambda = (lambda / 10.0).max(1e-12);
                improved = true;
                break;
            }
            lambda *= 10.0;
        }
        if !improved {
            return;
        }
    }
}

/// Solve the dense `n × n` system `a·x = b` (Gaussian elimination, partial pivoting).
/// `None` when singular.
pub(crate) fn solve_dense(a: &[f64], b: &[f64], n: usize) -> Option<Vec<f64>> {
    let mut m = a.to_vec();
    let mut x = b.to_vec();
    for col in 0..n {
        let mut piv = col;
        for row in (col + 1)..n {
            if m[row * n + col].abs() > m[piv * n + col].abs() {
                piv = row;
            }
        }
        if m[piv * n + col].abs() < 1e-300 {
            return None;
        }
        if piv != col {
            for k in 0..n {
                m.swap(col * n + k, piv * n + k);
            }
            x.swap(col, piv);
        }
        let d = m[col * n + col];
        for row in (col + 1)..n {
            let f = m[row * n + col] / d;
            if f == 0.0 {
                continue;
            }
            for k in col..n {
                m[row * n + k] -= f * m[col * n + k];
            }
            x[row] -= f * x[col];
        }
    }
    for col in (0..n).rev() {
        let mut v = x[col];
        for k in (col + 1)..n {
            v -= m[col * n + k] * x[k];
        }
        x[col] = v / m[col * n + col];
        if !x[col].is_finite() {
            return None;
        }
    }
    Some(x)
}

/// The numeric rank of a row-major `m × n` matrix (Gaussian elimination with full
/// column pivot search per step; tolerance relative to the largest entry).
fn numeric_rank(a: &[f64], m: usize, n: usize) -> usize {
    let mut w = a.to_vec();
    let scale = w.iter().fold(0.0_f64, |s, v| s.max(v.abs()));
    if scale == 0.0 {
        return 0;
    }
    let tol = scale * 1e-7;
    let mut rank = 0;
    let mut used = vec![false; m];
    for col in 0..n {
        let mut best = None;
        let mut best_v = tol;
        for row in 0..m {
            if !used[row] && w[row * n + col].abs() > best_v {
                best_v = w[row * n + col].abs();
                best = Some(row);
            }
        }
        let Some(p) = best else { continue };
        used[p] = true;
        rank += 1;
        for row in 0..m {
            if row == p {
                continue;
            }
            let f = w[row * n + col] / w[p * n + col];
            if f == 0.0 {
                continue;
            }
            for k in col..n {
                w[row * n + k] -= f * w[p * n + k];
            }
        }
    }
    rank
}

// ---------------------------------------------------------------------------
// The CHECK VIEW: conservative, cheap geometry for the assembly checks
// ---------------------------------------------------------------------------

/// The design the assembly CHECKS run on (collision, insertion, motion, access) when it
/// has printed threads or screws — the same IR with:
///
/// - every `printed_thread` lowered as its MAJOR-diameter cylinder and every
///   `printed_thread_hole` cutter as its ROOT-diameter cylinder (one pitch outside the
///   entry to the depth). Both make the parts SUPERSETS of their real material (the
///   screw is never thinner, the hole never wider), so every collision / clearance
///   verdict is conservative — and helical B-splines are not booleaned hundreds of times.
///   A screw's engagement is proven analytically (`screw`), not by these cylinders.
/// - every SCREWED part (the part of a `screw` that turns, [`screwed_members`]: the thread
///   side unless `turning(…)` says otherwise) replaced, after lowering, by its
///   TURN ENVELOPE (`turn_envelope_bands`): its final angle is not controlled (a hex
///   head stops anywhere), so it is checked at every angle at once.
///
/// The view keeps its deliverable explicit (`scope_root`), since rewritten thread
/// subtrees leave unreferenced nodes behind. Real geometry (exports, the retention
/// proofs) never uses it. Of the obligations, only the two forms a superset cannot pass
/// optimistically are measured on it — a lower bound on a clearance (`clearance(a, b) >=
/// x`) and an upper bound on a pair's interference (`interference(a, b) <= v`),
/// [`crate::discharge::conservative_on_check_view`]; every other obligation (volume /
/// mass / weight, FEM, the opposite bounds) is measured on the real parts
/// ([`crate::discharge::discharge_with_check_view`]). A design with no printed thread is
/// returned unchanged (byte-identical checks).
pub fn check_view(design: &Design) -> Design {
    view(design, false)
}

/// The SUBSET check view for the RETENTION proofs (is a part STOPPED by another one?):
/// supersets would be optimistic there, so every `printed_thread` lowers as its ROOT
/// cylinder up to where its tip chamfer cuts below the root, every `printed_thread_hole`
/// cutter as its MAJOR cylinder (one pitch outside the entry to the depth) fused with its
/// 45° entry countersink, and every screwed part as its TURN CORE (the material it keeps at
/// every angle, [`turn_core_bands`]) — each a subset of the real part, so a part proven
/// stopped by them is stopped by the real ones.
pub fn retention_view(design: &Design) -> Design {
    view(design, true)
}

fn view(design: &Design, subset: bool) -> Design {
    if design.threads.is_empty() {
        return design.clone();
    }
    let root = crate::history::assembly_root(design);
    let mut d = design.clone();
    d.scope_root = d.scope_root.or(root);
    d.check_view = true;
    d.view_subset = subset;
    for t in &design.threads {
        let r = crate::printed_thread::feature_radii(t);
        let q = crate::units::Quantity::mm;
        match t.kind {
            crate::ir::ThreadKind::Screw => {
                // The subset stops where the tip chamfer cuts below the root radius.
                let (rr, len) = if subset {
                    (r.bottom, screw_core_length(t))
                } else {
                    (r.major, t.length)
                };
                if let Some(s) = d.shapes.get_mut(t.shape.0) {
                    s.kind = crate::ir::ShapeKind::Cylinder {
                        diameter: q(2.0 * rr),
                        height: q(len),
                    };
                    s.inputs.clear();
                }
            }
            crate::ir::ThreadKind::Hole => {
                if subset {
                    // The real cutter less its groove: the major-diameter rod one pitch
                    // outside the entry to the depth AND the 45° entry countersink —
                    // a superset of the real cutter (the part keeps less).
                    if let Some((rod, csk)) = hole_rod_and_countersink(&d, t, &r) {
                        if let Some(s) = d.shapes.get_mut(t.shape.0) {
                            s.inputs = vec![rod, csk];
                        }
                        continue;
                    }
                }
                // Reuse the builder's first child (a smaller id: inputs stay ordered) as
                // the cylinder, and turn the root into a translate one pitch outward.
                let Some(child) = d
                    .shapes
                    .get(t.shape.0)
                    .and_then(|s| s.inputs.first().copied())
                else {
                    continue;
                };
                // A cutter whose construction is not the builder's: on the subset view one
                // cylinder that holds the countersink too (its radius is at most major +
                // pitch).
                let rr = if subset { r.major + t.pitch } else { r.bottom };
                if let Some(c) = d.shapes.get_mut(child.0) {
                    c.kind = crate::ir::ShapeKind::Cylinder {
                        diameter: q(2.0 * rr),
                        height: q(t.length + t.pitch),
                    };
                    c.inputs.clear();
                }
                if let Some(s) = d.shapes.get_mut(t.shape.0) {
                    s.kind = crate::ir::ShapeKind::Translate {
                        dx: q(0.0),
                        dy: q(0.0),
                        dz: q(-t.pitch),
                    };
                    s.inputs = vec![child];
                }
            }
        }
    }
    d
}

/// How far along a printed SCREW thread (from its start, mm) its material reaches out to the
/// root radius all around: up to where the 45° tip chamfer of `printed_thread::build` cuts
/// below it (the tip face is `0.1 · pitch` inside the root, so the last `0.1 · pitch` is
/// thinner). The subset views keep the root cylinder only this far.
fn screw_core_length(t: &crate::ir::ThreadFeature) -> f64 {
    (t.length - 0.1 * t.pitch).max(0.0)
}

/// The rod and the entry countersink of a printed HOLE cutter as `printed_thread::build`
/// records it: `fuse(cut(rod, groove), countersink)`, the rod the major-diameter cylinder from
/// one pitch outside the entry to the depth, the countersink the 45° cone from radius
/// `major + pitch` one pitch outside the entry down into the hole. `None` when the IR is not
/// that construction.
fn hole_rod_and_countersink(
    d: &Design,
    t: &crate::ir::ThreadFeature,
    r: &crate::printed_thread::Radii,
) -> Option<(crate::ir::ShapeId, crate::ir::ShapeId)> {
    use crate::ir::ShapeKind as K;
    let near = |a: f64, b: f64| (a - b).abs() <= 1e-9 * (1.0 + b.abs());
    let root = d.shapes.get(t.shape.0)?;
    let (K::Fuse, [threaded, csk]) = (&root.kind, root.inputs.as_slice()) else {
        return None;
    };
    let cut = d.shapes.get(threaded.0)?;
    let (K::Cut, Some(&rod)) = (&cut.kind, cut.inputs.first()) else {
        return None;
    };
    let lowered_from = |id: crate::ir::ShapeId| -> Option<&crate::ir::Shape> {
        let s = d.shapes.get(id.0)?;
        match s.kind {
            K::Translate { dx, dy, dz }
                if dx.value == 0.0 && dy.value == 0.0 && near(dz.value, -t.pitch) =>
            {
                d.shapes.get(s.inputs.first()?.0)
            }
            _ => None,
        }
    };
    match lowered_from(rod)?.kind {
        K::Cylinder { diameter, height }
            if near(diameter.value, 2.0 * r.major) && near(height.value, t.length + t.pitch) => {}
        _ => return None,
    }
    match lowered_from(*csk)?.kind {
        K::Cone { base_diameter, .. } if near(base_diameter.value, 2.0 * (r.major + t.pitch)) => {}
        _ => return None,
    }
    Some((rod, *csk))
}

/// One coaxial band of a turn envelope, in the thread frame: radius `r` over `z0..z1`,
/// empty inside `r_in` (`0`: a solid band; a nut's band keeps its threaded bore empty).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EnvelopeBand {
    pub z0: f64,
    pub z1: f64,
    pub r: f64,
    pub r_in: f64,
}

/// The TURN ENVELOPE of the solid `member` about the axis `frame` (a transform in the
/// member's own coordinates whose `+Z` is the turn axis): coaxial bands that together
/// contain every point the solid sweeps when it turns about that axis. Traced from the IR,
/// conservatively:
///
/// - `cylinder` / `cone` / `sphere` / an `extrude` of a rect, regular or polygon profile
///   whose axis is parallel to the turn axis: exactly its largest distance from the axis
///   (a vertex of the polygon, the rim of the disc) over its axial extent;
/// - any other placement of those, and a `box`: the box of its corners (the radial
///   distance is convex, so its maximum over a box is at a corner);
/// - `cut` / `shell` / `bore_hole`: the base (they only remove material) — a `cut` by a
///   `printed_thread_hole` cutter on the turn axis also keeps the hole's minor bore empty
///   (the cutter holds it at every angle: a nut turned on a stud never sweeps through the
///   stud); `intersect`: the first operand's bands, each clipped to the span and radius
///   every other operand's own bands hold ([`clip_bands`]) — the intersection lies inside
///   each of them, so a shape cut down out of a tall helper body is bounded where it
///   really is, not over the helper's whole length; `fuse` / `union`: every operand; a
///   fillet / chamfer: its base, each band grown by the radius along the axis (a concave
///   fillet adds material next to a step) and its kept-empty bore shrunk by it;
/// - a `printed_thread`: its major cylinder; a `printed_thread_hole` cutter: its major
///   cylinder and, one pitch outside its entry, its countersink's widest radius.
///
/// Anything else (a sweep, a loft, an import, a pattern, a mirror) cannot be bounded
/// here: `Err` with the reason, and the caller reports the turn as unchecked.
pub fn turn_envelope_bands(
    design: &Design,
    member: crate::ir::ShapeId,
    frame: &Transform,
) -> Result<Vec<EnvelopeBand>, String> {
    let bands = envelope_bands(design, member, frame, None)?;
    if bands.is_empty() {
        return Err("it has no solid primitive".into());
    }
    Ok(bands)
}

/// [`turn_envelope_bands`] with the subtree `exclude` (every occurrence of that shape in
/// the construction) left out — empty when nothing else is left.
fn envelope_bands(
    design: &Design,
    member: crate::ir::ShapeId,
    frame: &Transform,
    exclude: Option<crate::ir::ShapeId>,
) -> Result<Vec<EnvelopeBand>, String> {
    let to_axis = frame.inverse();
    let cap = 4 * design.shapes.len() + 16;
    let mut budget = cap;
    let mut bands = trace_envelope(
        design,
        member,
        Transform::IDENTITY,
        0.0,
        &to_axis,
        exclude,
        &mut budget,
        0,
    )?;
    // Each band is a kernel cylinder (and a cut, for a kept-empty bore) when the view is
    // built: bore splits may not multiply that work past the trace's own budget.
    if bands.len() > cap {
        return Err("its turn envelope splits into too many bands".into());
    }
    // Deterministic order (by z, then radius) — the trace order is a stack's.
    bands.sort_by(|a, b| {
        a.z0.total_cmp(&b.z0)
            .then(a.z1.total_cmp(&b.z1))
            .then(a.r.total_cmp(&b.r))
            .then(a.r_in.total_cmp(&b.r_in))
    });
    Ok(bands)
}

/// The bore a `cut` tool keeps empty at every angle about the turn axis: `(z0, z1, r)` in
/// the axis frame when the tool is a `printed_thread_hole` cutter (through `move` /
/// `rotate`) on the turn axis — its minor bore over its depth, where the cutter is solid
/// (the rod inside its groove's bottom). `None` for any other tool.
fn thread_hole_bore(
    design: &Design,
    tool: crate::ir::ShapeId,
    local: Transform,
    to_axis: &Transform,
) -> Option<(f64, f64, f64)> {
    use crate::ir::ShapeKind as K;
    let (mut id, mut local) = (tool, local);
    for _ in 0..=design.shapes.len() {
        if let Some(t) = design.threads.iter().find(|t| t.shape == id) {
            if t.kind != crate::ir::ThreadKind::Hole {
                return None;
            }
            let r = crate::printed_thread::feature_radii(t).bottom;
            let g = to_axis.compose(&local);
            let (z0, z1) = coaxial_span(&g, 0.0, t.length)?;
            // `coaxial_span` admits a tiny tilt / offset: shrink the bore by the cutter
            // axis's worst drift from the turn axis over its depth (plus a margin), so the
            // kept-empty bore is never wider than the cutter really is at every angle.
            let drift = [g.apply([0.0, 0.0, 0.0]), g.apply([0.0, 0.0, t.length])]
                .iter()
                .map(|c| (c[0] * c[0] + c[1] * c[1]).sqrt())
                .fold(0.0, f64::max);
            return Some((z0, z1, r - drift - 1e-4));
        }
        let shape = design.shapes.get(id.0)?;
        let next = *shape.inputs.first()?;
        local = match shape.kind {
            K::Translate { dx, dy, dz } => {
                local.compose(&Transform::translation(dx.value, dy.value, dz.value))
            }
            K::Rotate { ax, ay, az, angle } => local.compose(&Transform::rotation(
                ax.value,
                ay.value,
                az.value,
                angle.value,
            )?),
            _ => return None,
        };
        id = next;
    }
    None
}

/// `bands` with the bore `(z0, z1, r)` kept empty: each band split at the bore's ends, its
/// part along the bore emptied inside `r` (dropped when the bore holds all of it).
fn empty_bore(bands: Vec<EnvelopeBand>, (z0, z1, r): (f64, f64, f64)) -> Vec<EnvelopeBand> {
    const EPS: f64 = 1e-9;
    let mut out = Vec::with_capacity(bands.len() + 2);
    for b in bands {
        let (lo, hi) = (b.z0.max(z0), b.z1.min(z1));
        if hi - lo <= EPS || r <= b.r_in {
            out.push(b);
            continue;
        }
        if lo - b.z0 > EPS {
            out.push(EnvelopeBand { z1: lo, ..b });
        }
        if r < b.r - EPS {
            out.push(EnvelopeBand {
                z0: lo,
                z1: hi,
                r_in: r,
                ..b
            });
        }
        if b.z1 - hi > EPS {
            out.push(EnvelopeBand { z0: hi, ..b });
        }
    }
    out
}

/// One band `(z0, z1, r)` that holds every band of `bands` — whatever material they bound
/// lies inside it. `None` for no bands at all: they bound nothing, so they bound no
/// INTERSECTION either (the caller then leaves that operand out instead of emptying the
/// intersection on a trace that found no primitive).
fn bands_bound(bands: &[EnvelopeBand]) -> Option<(f64, f64, f64)> {
    let mut it = bands.iter();
    let first = it.next()?;
    let (mut z0, mut z1, mut r) = (first.z0, first.z1, first.r);
    for b in it {
        z0 = z0.min(b.z0);
        z1 = z1.max(b.z1);
        r = r.max(b.r);
    }
    Some((z0, z1, r))
}

/// `bands` clipped to the bound `(z0, z1, r)`: each band cut down to that span and radius,
/// dropped when nothing of it is left (its radius down inside its own kept-empty bore
/// included: the band then holds no material the bound keeps). Still a SUPERSET of an
/// intersection both bound.
fn clip_bands(bands: Vec<EnvelopeBand>, (z0, z1, r): (f64, f64, f64)) -> Vec<EnvelopeBand> {
    const EPS: f64 = 1e-9;
    bands
        .into_iter()
        .filter_map(|b| {
            let band = EnvelopeBand {
                z0: b.z0.max(z0),
                z1: b.z1.min(z1),
                r: b.r.min(r),
                r_in: b.r_in,
            };
            (band.z1 - band.z0 > EPS && band.r - band.r_in > EPS).then_some(band)
        })
        .collect()
}

/// How many on-axis thread-hole cuts may nest in one turned part ([`trace_envelope`]
/// recurses once per nested one); deeper is untraced (`W0771`), never a stack overflow.
const MAX_BORE_NESTING: usize = 32;

/// The envelope bands of the subtree `root` placed by `local` (member coordinates), its
/// bands grown by `grow` (the fillets above it), in the axis frame `to_axis`. `depth`: how
/// many on-axis thread-hole cuts enclose `root` ([`MAX_BORE_NESTING`]).
#[allow(clippy::too_many_arguments)]
fn trace_envelope(
    design: &Design,
    root: crate::ir::ShapeId,
    local: Transform,
    grow: f64,
    to_axis: &Transform,
    exclude: Option<crate::ir::ShapeId>,
    budget: &mut usize,
    depth: usize,
) -> Result<Vec<EnvelopeBand>, String> {
    use crate::ir::ShapeKind as K;
    if depth > MAX_BORE_NESTING {
        return Err("its threaded holes are nested too deeply to trace".into());
    }
    let mut bands: Vec<EnvelopeBand> = Vec::new();
    // (shape, its transform into member coordinates, the axial growth from fillets)
    let mut stack: Vec<(crate::ir::ShapeId, Transform, f64)> = vec![(root, local, grow)];
    while let Some((id, local, grow)) = stack.pop() {
        if *budget == 0 {
            return Err("the construction tree is too large to trace".into());
        }
        *budget -= 1;
        if Some(id) == exclude {
            continue;
        }
        let shape = design
            .shapes
            .get(id.0)
            .ok_or("a shape that was never built")?;
        let g = to_axis.compose(&local);
        let mut push_band = |z0: f64, z1: f64, r: f64| {
            bands.push(EnvelopeBand {
                z0: z0.min(z1) - grow,
                z1: z0.max(z1) + grow,
                r,
                r_in: 0.0,
            })
        };
        // A printed screw thread: its major cylinder (in its own builder frame). A hole
        // cutter: its major cylinder from one pitch outside the entry to the depth, and above
        // the entry its 45° countersink (radius up to major + pitch).
        if let Some(t) = design.threads.iter().find(|t| t.shape == id) {
            let r = crate::printed_thread::feature_radii(t).major;
            if t.kind == crate::ir::ThreadKind::Hole {
                let (a, b, rr) = disc_band(&g, r + t.pitch, -t.pitch, 0.0);
                push_band(a, b, rr);
            }
            let (a, b, rr) = disc_band(&g, r, 0.0, t.length);
            push_band(a, b, rr);
            continue;
        }
        let inputs = &shape.inputs;
        match &shape.kind {
            K::Translate { dx, dy, dz } => {
                let t = local.compose(&Transform::translation(dx.value, dy.value, dz.value));
                if let Some(&i) = inputs.first() {
                    stack.push((i, t, grow));
                }
            }
            K::Rotate { ax, ay, az, angle } => {
                let r = Transform::rotation(ax.value, ay.value, az.value, angle.value)
                    .ok_or("a rotate with a zero axis")?;
                if let Some(&i) = inputs.first() {
                    stack.push((i, local.compose(&r), grow));
                }
            }
            K::Cylinder { diameter, height } => {
                let (a, b, r) = disc_band(&g, diameter.value / 2.0, 0.0, height.value);
                push_band(a, b, r);
            }
            K::Cone {
                base_diameter,
                top_diameter,
                height,
            } => {
                let r = base_diameter.value.max(top_diameter.value) / 2.0;
                let (a, b, rr) = disc_band(&g, r, 0.0, height.value);
                push_band(a, b, rr);
            }
            K::Sphere { diameter } => {
                let c = g.apply([0.0, 0.0, 0.0]);
                let r = diameter.value / 2.0;
                push_band(c[2] - r, c[2] + r, (c[0] * c[0] + c[1] * c[1]).sqrt() + r);
            }
            K::Box { dx, dy, dz } => {
                let (x, y, z) = (dx.value, dy.value, dz.value);
                let (a, b, r) = corner_band(&g, &box_corners([0.0, 0.0, 0.0], [x, y, z]));
                push_band(a, b, r);
            }
            K::Extrude { profile, height } => {
                let h = height.value;
                let prof = design
                    .profiles
                    .get(profile.0)
                    .ok_or("a profile that was never built")?;
                match prof {
                    crate::ir::Profile::Circle { d } => {
                        let (a, b, r) = disc_band(&g, d.value / 2.0, 0.0, h);
                        push_band(a, b, r);
                    }
                    crate::ir::Profile::Rect { .. }
                    | crate::ir::Profile::Regular { .. }
                    | crate::ir::Profile::Polygon { .. } => {
                        let pts = crate::geom::profile_polygon(prof, shape.span)
                            .map_err(|d| d.message)?;
                        let mut corners = Vec::with_capacity(2 * pts.len());
                        for (x, y) in pts {
                            corners.push([x, y, 0.0]);
                            corners.push([x, y, h]);
                        }
                        let (a, b, r) = corner_band(&g, &corners);
                        push_band(a, b, r);
                    }
                    crate::ir::Profile::Text(text) => {
                        let b = text.bounds().ok_or("a text without letters")?;
                        let corners = box_corners([b.min.0, b.min.1, 0.0], [b.max.0, b.max.1, h]);
                        let (a, b, r) = corner_band(&g, &corners);
                        push_band(a, b, r);
                    }
                    _ => return Err("an extrude of a profile whose outline is not traced".into()),
                }
            }
            K::Union | K::Fuse => {
                for &i in inputs {
                    stack.push((i, local, grow));
                }
            }
            K::Cut | K::CutOpt => {
                // A thread hole cut on the turn axis keeps its bore empty in the base's bands
                // (the fillets above shrink it by their growth: they may fill a corner next
                // to it); every other tool only removes material.
                let Some(&base) = inputs.first() else {
                    continue;
                };
                let bores: Vec<(f64, f64, f64)> = inputs
                    .iter()
                    .skip(1)
                    .filter_map(|&tool| thread_hole_bore(design, tool, local, to_axis))
                    .map(|(z0, z1, r)| (z0 + grow, z1 - grow, r - grow))
                    .filter(|&(z0, z1, r)| z1 > z0 && r > 0.0)
                    .collect();
                if bores.is_empty() {
                    stack.push((base, local, grow));
                    continue;
                }
                let mut sub = trace_envelope(
                    design,
                    base,
                    local,
                    grow,
                    to_axis,
                    exclude,
                    budget,
                    depth + 1,
                )?;
                for bore in bores {
                    sub = empty_bore(sub, bore);
                }
                bands.extend(sub);
            }
            K::Intersect => {
                let Some(&base) = inputs.first() else {
                    continue;
                };
                // An intersection lies inside EVERY operand, not only the first: each
                // further operand's own envelope bounds it too ([`bands_bound`]), so the
                // first operand's bands are clipped to those bounds. Taking the first
                // operand alone is sound but can be wildly loose — a tall helper box
                // intersected down to a 2 mm block would otherwise bound the block over
                // the helper's whole length. An operand the tracer cannot bound (or whose
                // trace is empty: no bound at all) simply does not clip.
                let clips: Vec<(f64, f64, f64)> = if depth >= MAX_BORE_NESTING {
                    Vec::new()
                } else {
                    inputs
                        .iter()
                        .skip(1)
                        .filter_map(|&other| {
                            let traced = trace_envelope(
                                design,
                                other,
                                local,
                                grow,
                                to_axis,
                                exclude,
                                budget,
                                depth + 1,
                            );
                            bands_bound(traced.ok()?.as_slice())
                        })
                        .collect()
                };
                if clips.is_empty() {
                    stack.push((base, local, grow));
                    continue;
                }
                let mut sub = trace_envelope(
                    design,
                    base,
                    local,
                    grow,
                    to_axis,
                    exclude,
                    budget,
                    depth + 1,
                )?;
                for clip in clips {
                    sub = clip_bands(sub, clip);
                }
                bands.extend(sub);
            }
            K::BoreHole { .. } | K::Shell { .. } => {
                if let Some(&i) = inputs.first() {
                    stack.push((i, local, grow));
                }
            }
            K::Fillet { radius } | K::FilletIn { radius } | K::FilletEdges { radius, .. } => {
                if let Some(&i) = inputs.first() {
                    stack.push((i, local, grow + radius.value));
                }
            }
            K::Chamfer { distance }
            | K::ChamferIn { distance }
            | K::ChamferEdges { distance, .. } => {
                if let Some(&i) = inputs.first() {
                    stack.push((i, local, grow + distance.value));
                }
            }
            other => {
                return Err(format!(
                    "it contains a `{}` the envelope tracer cannot bound",
                    shape_kind_label(other)
                ))
            }
        }
    }
    Ok(bands)
}

/// The TURN CORE of the solid `member` about the axis `frame`: material it keeps at EVERY
/// angle of a turn about that axis — a subset of the solid (the retention proofs use it: a
/// part stopped by the core is stopped by the solid at any angle). Returned as `(keep,
/// remove)`: the core is the union of the `keep` bands minus the union of the `remove`
/// bands. Traced from the IR:
///
/// - a coaxial `cylinder` keeps its radius; a coaxial, centred `extrude` of a regular
///   profile its inscribed radius (a hex head: half its width across flats); a coaxial
///   circle extrude its radius — anything else keeps nothing (an omission only shrinks a
///   subset);
/// - `fuse` / `union`: every operand; `cut(a, b, …)`: `a`'s core minus the turn ENVELOPES
///   of the tools — nothing when a tool cannot be bounded; `bore_hole`: its blank's core
///   minus the coaxial bore — nothing when the bore is not on the turn axis; `intersect`,
///   patterns, sweeps …: nothing;
/// - a fillet / chamfer of radius `r`: its base's bands shortened by `r` at both ends;
/// - a `printed_thread`: its root cylinder up to where its tip chamfer cuts below the root.
pub fn turn_core_bands(
    design: &Design,
    member: crate::ir::ShapeId,
    frame: &Transform,
) -> (Vec<EnvelopeBand>, Vec<EnvelopeBand>) {
    use crate::ir::ShapeKind as K;
    let to_axis = frame.inverse();
    let mut keep: Vec<EnvelopeBand> = Vec::new();
    let mut remove: Vec<EnvelopeBand> = Vec::new();
    let mut stack: Vec<(crate::ir::ShapeId, Transform, f64)> =
        vec![(member, Transform::IDENTITY, 0.0)];
    let mut budget = 4 * design.shapes.len() + 16;
    while let Some((id, local, shrink)) = stack.pop() {
        if budget == 0 {
            break;
        }
        budget -= 1;
        let Some(shape) = design.shapes.get(id.0) else {
            continue;
        };
        let g = to_axis.compose(&local);
        let mut keep_disc = |r: f64, z0: f64, z1: f64| {
            if let Some((a, b)) = coaxial_span(&g, z0, z1) {
                let (a, b) = (a + shrink, b - shrink);
                if b > a {
                    keep.push(EnvelopeBand {
                        z0: a,
                        z1: b,
                        r,
                        r_in: 0.0,
                    });
                }
            }
        };
        if let Some(t) = design.threads.iter().find(|t| t.shape == id) {
            if t.kind == crate::ir::ThreadKind::Screw {
                let r = crate::printed_thread::feature_radii(t).bottom;
                keep_disc(r, 0.0, screw_core_length(t));
            }
            continue;
        }
        let inputs = &shape.inputs;
        match &shape.kind {
            K::Translate { dx, dy, dz } => {
                if let Some(&i) = inputs.first() {
                    stack.push((
                        i,
                        local.compose(&Transform::translation(dx.value, dy.value, dz.value)),
                        shrink,
                    ));
                }
            }
            K::Rotate { ax, ay, az, angle } => {
                if let (Some(r), Some(&i)) = (
                    Transform::rotation(ax.value, ay.value, az.value, angle.value),
                    inputs.first(),
                ) {
                    stack.push((i, local.compose(&r), shrink));
                }
            }
            K::Cylinder { diameter, height } => keep_disc(diameter.value / 2.0, 0.0, height.value),
            K::Extrude { profile, height } => {
                let r = match design.profiles.get(profile.0) {
                    Some(crate::ir::Profile::Circle { d }) => Some(d.value / 2.0),
                    Some(crate::ir::Profile::Regular { across_flats, .. }) => {
                        Some(across_flats.value / 2.0)
                    }
                    _ => None,
                };
                if let Some(r) = r {
                    keep_disc(r, 0.0, height.value);
                }
            }
            K::Union | K::Fuse => {
                for &i in inputs {
                    stack.push((i, local, shrink));
                }
            }
            K::Cut | K::CutOpt => {
                // The tools' turn envelopes, in the same axis frame — checked BEFORE the
                // base is traced: a tool we cannot bound could remove anything, so this
                // subtree keeps nothing (its base is never pushed).
                let tool_frame = local.inverse().compose(frame);
                let mut tools = Vec::new();
                let mut bounded = true;
                for &tool in inputs.iter().skip(1) {
                    // Removed SOLID: a band's empty bore would leave material in a subset.
                    match turn_envelope_bands(design, tool, &tool_frame) {
                        Ok(b) => {
                            tools.extend(b.into_iter().map(|b| EnvelopeBand { r_in: 0.0, ..b }))
                        }
                        Err(_) => {
                            bounded = false;
                            break;
                        }
                    }
                }
                if let (true, Some(&i)) = (bounded, inputs.first()) {
                    remove.extend(tools);
                    stack.push((i, local, shrink));
                }
            }
            K::BoreHole { bore } => {
                // `inputs[1]` is the bore's AXIS datum, not a cutter: the kernel drills a
                // coaxial Ø`bore` along the blank's own `+Z` through its origin, over the
                // blank's `+Z` extent plus a margin (`geom::lower_bore_hole`). Removed as that
                // band when the bore axis IS the turn axis; otherwise (or with an unknown
                // extent) this subtree keeps nothing.
                let cutter = inputs.first().and_then(|&blank| {
                    let (z0, z1) = crate::history::shape_z_interval(design, blank)?;
                    let margin = 1.0_f64.max((z1 - z0) * 0.1);
                    let (a, b) = coaxial_span(&g, z0 - margin, z1 + margin)?;
                    Some((blank, a, b))
                });
                if let Some((blank, a, b)) = cutter {
                    remove.push(EnvelopeBand {
                        z0: a,
                        z1: b,
                        r: bore.value / 2.0,
                        r_in: 0.0,
                    });
                    stack.push((blank, local, shrink));
                }
            }
            K::Fillet { radius } | K::FilletIn { radius } | K::FilletEdges { radius, .. } => {
                if let Some(&i) = inputs.first() {
                    stack.push((i, local, shrink + radius.value));
                }
            }
            K::Chamfer { distance }
            | K::ChamferIn { distance }
            | K::ChamferEdges { distance, .. } => {
                if let Some(&i) = inputs.first() {
                    stack.push((i, local, shrink + distance.value));
                }
            }
            // anything else keeps nothing (a subset by omission)
            _ => {}
        }
    }
    let ord = |a: &EnvelopeBand, b: &EnvelopeBand| {
        a.z0.total_cmp(&b.z0)
            .then(a.z1.total_cmp(&b.z1))
            .then(a.r.total_cmp(&b.r))
    };
    keep.sort_by(ord);
    remove.sort_by(ord);
    (keep, remove)
}

/// The axial span `z0..z1` (local `+Z`) of a placement `g` in the axis frame, when its axis
/// IS the turn axis (parallel and through it); `None` otherwise.
fn coaxial_span(g: &Transform, z0: f64, z1: f64) -> Option<(f64, f64)> {
    let dir = g.apply_dir([0.0, 0.0, 1.0]);
    if dir[2].abs() < 1.0 - 1e-9 {
        return None;
    }
    let c0 = g.apply([0.0, 0.0, z0]);
    let c1 = g.apply([0.0, 0.0, z1]);
    if (c0[0] * c0[0] + c0[1] * c0[1]).sqrt() > 1e-6 {
        return None;
    }
    Some((c0[2].min(c1[2]), c0[2].max(c1[2])))
}

/// A short label of a shape kind for a diagnostic.
fn shape_kind_label(k: &crate::ir::ShapeKind) -> String {
    let dbg = format!("{k:?}");
    dbg.split([' ', '{', '('])
        .next()
        .unwrap_or("shape")
        .to_lowercase()
}

/// The band of a disc of radius `r` swept along its local `+Z` from `z0` to `z1`, placed
/// by `g` into the axis frame: exact when its axis is parallel to the turn axis (radius
/// = the centre's offset + `r`), else the band of its bounding box's corners.
fn disc_band(g: &Transform, r: f64, z0: f64, z1: f64) -> (f64, f64, f64) {
    let dir = g.apply_dir([0.0, 0.0, 1.0]);
    if dir[2].abs() >= 1.0 - 1e-9 {
        let c0 = g.apply([0.0, 0.0, z0]);
        let c1 = g.apply([0.0, 0.0, z1]);
        let off = (c0[0] * c0[0] + c0[1] * c0[1]).sqrt();
        return (c0[2].min(c1[2]), c0[2].max(c1[2]), off + r);
    }
    corner_band(g, &box_corners([-r, -r, z0], [r, r, z1]))
}

/// The 8 corners of the axis-aligned box `lo..hi`.
fn box_corners(lo: [f64; 3], hi: [f64; 3]) -> Vec<[f64; 3]> {
    let mut v = Vec::with_capacity(8);
    for &x in &[lo[0], hi[0]] {
        for &y in &[lo[1], hi[1]] {
            for &z in &[lo[2], hi[2]] {
                v.push([x, y, z]);
            }
        }
    }
    v
}

/// The band containing the convex hull of `points` (local coordinates) placed by `g`:
/// the largest radial distance of a point and the axial extent.
fn corner_band(g: &Transform, points: &[[f64; 3]]) -> (f64, f64, f64) {
    let mut z0 = f64::INFINITY;
    let mut z1 = f64::NEG_INFINITY;
    let mut r: f64 = 0.0;
    for p in points {
        let w = g.apply(*p);
        z0 = z0.min(w[2]);
        z1 = z1.max(w[2]);
        r = r.max((w[0] * w[0] + w[1] * w[1]).sqrt());
    }
    (z0, z1, r)
}

/// The parts of a design that TURN in a `screw` (their final angle is not controlled):
/// `(member index, its thread interface, connector)` — per `screw` connector whose parts are
/// assembly members, the thread's part (the default), the hole's part (`turning(hole)`: a
/// nut on a stud) or both (`turning(hole, thread)`), the thread's first.
pub fn screwed_members(
    design: &Design,
    graph: &crate::assembly::AssemblyGraph,
) -> Vec<(usize, usize, usize)> {
    let mut out = Vec::new();
    for e in &graph.edges {
        let Some(conn) = design.connectors.get(e.connector) else {
            continue;
        };
        let Some(k) = conn.kind.screw() else {
            continue;
        };
        let turns = design
            .screws
            .get(k)
            .map_or(crate::ir::ScrewTurning::Thread, crate::ir::ScrewSpec::turns);
        // `conn.a` is the hole interface, `conn.b` the thread's; `e.a` / `e.b` their members
        // (edges keep operand order).
        if turns.thread() {
            out.push((e.b, conn.b, e.connector));
        }
        if turns.hole() {
            out.push((e.a, conn.a, e.connector));
        }
    }
    out
}

/// `W0772` (warning, kernel-free): a `screw` that declares no `turning(…)` while its
/// THREAD's part — the one the assembly views turn by default — is HELD against turning and
/// its HOLE's part is not: a nut screwed onto a fixed stud. Held = the ground part, or fixed
/// to it through connectors that each hold all six DOF (a panel mount, a bond, a lock …;
/// never a screw — its angle is the uncontrolled one — nor a ride link, which travels).
/// Only a hint: the default stays what is checked; `turning(hole)` turns the nut,
/// `turning(thread)` confirms the default and silences it. The mirror case — `turning(hole)`
/// on a HELD hole part while the thread's part is free, so the part that really turns is
/// never swept — gets the same hint (`turning(hole, thread)` silences it). Once per screw,
/// across the deliverable `graphs`.
pub fn screw_turning_hints(
    design: &Design,
    graphs: &[crate::assembly::AssemblyGraph],
) -> Vec<crate::diag::Diagnostic> {
    let mut out = Vec::new();
    if design.screws.is_empty() {
        return out;
    }
    let mut hinted: Vec<usize> = Vec::new();
    for g in graphs {
        let held = held_against_turning(design, g);
        let names = crate::assembly::member_display_names(design, g);
        let name = |m: usize| {
            names
                .get(m)
                .cloned()
                .unwrap_or_else(|| format!("part #{m}"))
        };
        for e in &g.edges {
            let Some(conn) = design.connectors.get(e.connector) else {
                continue;
            };
            let Some(spec) = conn.kind.screw().and_then(|k| design.screws.get(k)) else {
                continue;
            };
            if hinted.contains(&e.connector) {
                continue;
            }
            // (the part this screw turns, the other part); `turning(thread)` / `turning(hole,
            // thread)` are explicit and checked as written.
            let (turned, other) = match spec.turning {
                None => (e.b, e.a),
                Some(crate::ir::ScrewTurning::Hole) => (e.a, e.b),
                Some(_) => continue,
            };
            let (Some(Some(why)), Some(None)) = (held.get(turned), held.get(other)) else {
                continue;
            };
            hinted.push(e.connector);
            let (turned_name, other_name) = (name(turned), name(other));
            let why = match why {
                None => format!("`{turned_name}` is the ground part (the assembly's first member)"),
                Some(kind) => {
                    format!("`{turned_name}` is fixed to the ground part (by its {kind})")
                }
            };
            let message = if spec.turning.is_none() {
                format!(
                    "this `screw` turns the thread's part `{turned_name}` (the default), but {why} \
                     and cannot turn, while the hole's part `{other_name}` is not held against \
                     turning: if `{other_name}` is the part that turns (a nut on a stud), name the \
                     placed hole cutter as the third argument, `screw(hole, thread, \
                     turning(hole))` — the assembly checks then sweep `{other_name}` through every \
                     angle instead of `{turned_name}` (`turning(thread)` confirms the default and \
                     silences this)"
                )
            } else {
                format!(
                    "this `screw` turns the hole's part `{turned_name}` (`turning(hole)`), but {why} \
                     and cannot turn, while the thread's part `{other_name}` is not held against \
                     turning: the assembly checks never sweep `{other_name}` through its angles — \
                     if it is the part that turns (a screw into a fixed part), drop `turning(hole)`, \
                     or write `turning(hole, thread)` to sweep both (which silences this)"
                )
            };
            out.push(crate::diag::Diagnostic::warning(message, spec.span).with_code("W0772"));
        }
    }
    out
}

/// Per member of `g`: `Some(how)` when it is held against turning — `Some(None)` the ground
/// part, `Some(Some(kind))` fixed to it through connectors that each hold all six DOF (no
/// screw, no ride link), `kind` naming the last one; `None` otherwise.
fn held_against_turning(
    design: &Design,
    g: &crate::assembly::AssemblyGraph,
) -> Vec<Option<Option<&'static str>>> {
    let n = g.parts.len();
    let mut held: Vec<Option<Option<&'static str>>> = vec![None; n];
    if n == 0 {
        return held;
    }
    held[0] = Some(None);
    let mut stack = vec![0usize];
    while let Some(m) = stack.pop() {
        for e in &g.edges {
            let Some(c) = design.connectors.get(e.connector) else {
                continue;
            };
            let rigid = c.kind.screw().is_none()
                && c.kind.ride().is_none()
                && c.kind.removed_dof() == crate::ir::DofSet::ALL
                && c.intended_free == crate::ir::DofSet::EMPTY;
            if !rigid {
                continue;
            }
            let other = if e.a == m {
                e.b
            } else if e.b == m {
                e.a
            } else {
                continue;
            };
            if other < n && held[other].is_none() {
                held[other] = Some(Some(c.kind.name()));
                stack.push(other);
            }
        }
    }
    held
}

/// A SCREWED part an assembly view could not turn (`W0771`): the check view could not
/// bound its turn envelope, or the retention view could not build its turn core. Its placed
/// handle stays the real part at its modeled angle — neither a superset nor a subset of
/// the part at every angle — so no verdict of the view that reads it may pass on it: its
/// collision / motion pairs, the insertion order, its retention claims (and the claims it
/// would stop), the fastener accesses and the obligations that read it are INDETERMINATE.
#[derive(Clone, Debug, PartialEq)]
pub struct UntracedTurn {
    /// The screwed part's member index (of the view's assembly graph).
    pub member: usize,
    /// Its shape.
    pub shape: crate::ir::ShapeId,
    /// Its display name ([`crate::assembly::member_display_names`]).
    pub name: String,
    /// Why it could not be turned.
    pub why: String,
    /// `true` on the retention (subset) view: its turn CORE; else its turn ENVELOPE.
    pub core: bool,
}

impl UntracedTurn {
    /// How the part was measured, for a verdict's detail line (names the part and `W0771`).
    pub fn note(&self) -> String {
        let what = if self.core {
            "turn core"
        } else {
            "turn envelope"
        };
        format!(
            "screwed part #{} `{}` stands at its modeled angle only (its {what} cannot be built: \
             {}; W0771)",
            self.member, self.name, self.why
        )
    }

    /// The `W0771` warning, at the screwed part's construction.
    pub fn warning(&self, design: &Design) -> crate::diag::Diagnostic {
        let consequence = if self.core {
            "it is not counted as a stop, and neither its own retention nor a claim it would \
             hold is proven (INDETERMINATE)"
        } else {
            "its collisions, its moving pairs, the insertion order, the fastener accesses and \
             the obligations that read it are checked at the modeled angle only and left \
             INDETERMINATE, never passed"
        };
        let what = if self.core {
            "turn core"
        } else {
            "turn envelope"
        };
        crate::diag::Diagnostic::warning(
            format!(
                "the {what} of screwed part #{} `{}` cannot be built ({}): {consequence}",
                self.member, self.name, self.why
            ),
            design
                .shapes
                .get(self.shape.0)
                .map(|s| s.span)
                .unwrap_or(crate::span::Span::new(0, 0)),
        )
        .with_code("W0771")
    }
}

/// The [`UntracedTurn`] note of whichever of `members` is untraced (the first), if any.
pub fn untraced_note(untraced: &[UntracedTurn], members: &[usize]) -> Option<String> {
    untraced
        .iter()
        .find(|u| members.contains(&u.member))
        .map(UntracedTurn::note)
}

/// Replace every SCREWED member's placed handle by its turn envelope (`check_view`
/// designs only; its turn core on the retention view). Returns the members whose envelope
/// / core could not be traced — they stay at their modeled angle (`W0771`, see
/// [`UntracedTurn`]).
pub fn substitute_turn_envelopes(
    design: &Design,
    backend: &mut impl crate::geom::GeometryBackend,
    placements: &mut crate::geom::Placements,
) -> Vec<UntracedTurn> {
    let mut untraced = Vec::new();
    if !design.check_view || design.screws.is_empty() {
        return untraced;
    }
    let graph = crate::assembly::build_graph(design);
    let solved = crate::assembly::solve(design, &graph);
    let names = crate::assembly::member_display_names(design, &graph);
    let core = design.view_subset;
    for (member, iface, _) in screwed_members(design, &graph) {
        let Some(part) = graph.parts.get(member) else {
            continue;
        };
        let skip = |why: String| UntracedTurn {
            member,
            shape: part.shape,
            name: names
                .get(member)
                .cloned()
                .unwrap_or_else(|| format!("part #{member}")),
            why,
            core,
        };
        let frame = match crate::assembly::interface_member_frame(design, iface, part.shape) {
            Ok(Some(f)) => f,
            _ => {
                untraced.push(skip("its thread frame cannot be derived".into()));
                continue;
            }
        };
        let Some(world) =
            crate::assembly::world_interface_frame(design, &graph, &solved, iface, member)
        else {
            untraced.push(skip(
                "its thread's solved world frame cannot be derived".into(),
            ));
            continue;
        };
        if design.view_subset {
            // The retention view: the turn CORE (a subset).
            let (keep, remove) = turn_core_bands(design, part.shape, &frame);
            let built = (|| -> crate::geom::GeometryResult<Option<crate::geom::Handle>> {
                if keep.is_empty() {
                    return Ok(None);
                }
                let k = build_bands(backend, &keep, &world)?;
                if remove.is_empty() {
                    return Ok(Some(k));
                }
                let r = build_bands(backend, &remove, &world)?;
                Ok(Some(backend.cut(k, r)?))
            })();
            match built {
                Ok(Some(h)) => {
                    for slot in placements.iter_mut().filter(|(s, _)| *s == part.shape) {
                        slot.1 = h;
                    }
                }
                // Nothing kept at every angle: the part's own geometry stays — at its modeled
                // angle it may stop what the part at another angle would not, so the
                // retention proofs never count it (W0771).
                Ok(None) => untraced.push(skip("nothing of it is kept at every angle".into())),
                Err(e) => untraced.push(skip(format!("the kernel failed: {}", e.message))),
            }
            continue;
        }
        let bands = match turn_envelope_bands(design, part.shape, &frame) {
            Ok(b) => b,
            Err(why) => {
                untraced.push(skip(why));
                continue;
            }
        };
        match build_bands(backend, &bands, &world) {
            Ok(h) => {
                for slot in placements.iter_mut().filter(|(s, _)| *s == part.shape) {
                    slot.1 = h;
                }
            }
            Err(e) => untraced.push(skip(format!("the kernel failed: {}", e.message))),
        }
    }
    untraced
}

/// Build envelope `bands` (in an axis frame) as one solid placed at `world`.
pub fn build_bands(
    backend: &mut impl crate::geom::GeometryBackend,
    bands: &[EnvelopeBand],
    world: &Transform,
) -> crate::geom::GeometryResult<crate::geom::Handle> {
    let mut parts = Vec::with_capacity(bands.len());
    for b in bands {
        let h = (b.z1 - b.z0).max(1e-3);
        let c = backend.cylinder(2.0 * b.r.max(1e-3), h)?;
        let c = if b.r_in > 1e-6 {
            // The empty bore, a little longer than the band (no coplanar end faces).
            let bore = backend.cylinder(2.0 * b.r_in, h + 0.02)?;
            let bore = backend.translate(bore, 0.0, 0.0, -0.01)?;
            backend.cut(c, bore)?
        } else {
            c
        };
        parts.push(backend.translate(c, 0.0, 0.0, b.z0)?);
    }
    let solid = if parts.len() == 1 {
        parts[0]
    } else {
        backend.fuse_many(&parts)?
    };
    place(backend, solid, world)
}

/// Place a handle by a rigid transform (rotation first, then translation). A transform whose
/// rotation is no proper rotation ([`Transform::axis_angle`] is `None`: non-finite, not
/// orthonormal, or a reflection — a half turn is a proper rotation and is placed) is an
/// error, never placed unrotated.
pub fn place(
    backend: &mut impl crate::geom::GeometryBackend,
    h: crate::geom::Handle,
    tf: &Transform,
) -> crate::geom::GeometryResult<crate::geom::Handle> {
    let Some((axis, angle)) = tf.axis_angle() else {
        return Err(crate::geom::GeometryError::new(
            "a placement is not a proper rotation (non-finite or non-orthonormal matrix)",
        ));
    };
    backend.locate(h, axis, angle, tf.trans)
}

/// The THREAD ZONE of `screw` connector `ci` in world coordinates: a cylinder on the
/// screw's major diameter (+0.05 mm) from one pitch outside the hole's entry to its
/// depth. A screw and its hole part may overlap ONLY inside it (the engaged threads), and
/// there only by the screw's thread ([`thread_exemption`]); anything outside is a collision
/// (a shoulder too long, a head sunk into the part).
pub fn thread_zone(
    design: &Design,
    graph: &crate::assembly::AssemblyGraph,
    solved: &crate::assembly::SolveResult,
    backend: &mut impl crate::geom::GeometryBackend,
    ci: usize,
) -> Option<crate::geom::Handle> {
    let conn = design.connectors.get(ci)?;
    let spec = design.screws.get(conn.kind.screw()?)?;
    let hole = design.threads.get(spec.hole)?;
    let edge = graph.edges.iter().find(|e| e.connector == ci)?;
    let world = crate::assembly::world_interface_frame(design, graph, solved, conn.a, edge.a)?;
    let r = thread_zone_radius(design, ci)?;
    let c = backend.cylinder(2.0 * r, hole.length + hole.pitch).ok()?;
    let c = backend.translate(c, 0.0, 0.0, -hole.pitch).ok()?;
    place(backend, c, &world).ok()
}

/// How far (mm) inside the hole's minor bore the [`thread_exemption`] stops: the thread's
/// core within it is checked against the hole part like any material.
const THREAD_CORE_MARGIN_MM: f64 = 0.05;
/// The radial margin (mm) around the screw's other material that the [`thread_exemption`]
/// leaves out.
const REST_MARGIN_MM: f64 = 0.05;

/// The material of the SCREWED part of `screw` connector `ci` besides its thread feature:
/// the part's turn-envelope bands ([`turn_envelope_bands`]) in its thread frame (`+Z` into
/// the hole, `z = 0` at the hole's entry once screwed in), with the placed thread operand
/// left out — empty when the part is its thread alone. `Err` when it cannot be bounded.
pub fn screw_rest_bands(
    design: &Design,
    graph: &crate::assembly::AssemblyGraph,
    ci: usize,
) -> Result<Vec<EnvelopeBand>, String> {
    let conn = design.connectors.get(ci).ok_or("no such connector")?;
    let spec = conn
        .kind
        .screw()
        .and_then(|k| design.screws.get(k))
        .ok_or("not a printed screw")?;
    let edge = graph
        .edges
        .iter()
        .find(|e| e.connector == ci)
        .ok_or("the screw joins no assembly member")?;
    let part = graph
        .parts
        .get(edge.b)
        .ok_or("the screwed part is no assembly member")?;
    let frame = match crate::assembly::interface_member_frame(design, conn.b, part.shape) {
        Ok(Some(f)) => f,
        _ => return Err("its thread frame cannot be derived".into()),
    };
    envelope_bands(design, part.shape, &frame, Some(spec.thread_shape))
}

/// Where a `screw` connector's screw and hole part may overlap ([`thread_exemption`]).
#[derive(Clone, Debug)]
pub struct ThreadExemption {
    /// The [`thread_zone`] (world).
    pub zone: crate::geom::Handle,
    /// The zone without the thread's core (inside the hole's minor bore, less
    /// [`THREAD_CORE_MARGIN_MM`]) and without every place the screw's other material
    /// ([`screw_rest_bands`]) takes on its way in along the axis (world, fixed to the hole
    /// part): only the screw's THREAD teeth meet the hole's thread there.
    pub region: crate::geom::Handle,
    /// `Some(why)` when the screw's other material cannot be bounded: `region` then keeps
    /// the whole zone ring, and an overlap inside it is NOT proven to be the thread's.
    pub unbounded: Option<String>,
    /// `region` is the screw's way OUT (and across): its other material passes everything
    /// below its top. Moving DEEPER into the hole it passes everything above its bottom
    /// instead — this is the zone without the core and without those places (world, fixed to
    /// the hole part; `region` itself when the screw has no other material). `None`: nothing
    /// of the zone is exempt that way (that material covers the whole zone ring, or the
    /// region could not be built) — the screw is judged against the whole hole part.
    pub deeper: Option<crate::geom::Handle>,
}

/// The overlap a `screw` connector `ci` justifies: its screw and hole part may overlap only
/// where the screw's THREAD feature meets the hole's thread — inside the [`thread_zone`],
/// outside the hole's minor bore (the thread's core meets nothing of a hole that is really
/// bored), and never where the screw's OTHER material is (a groove filled up, a collar fused
/// onto the thread) or passes on its way in along the axis. `None` when it cannot be built.
/// A screw withdrawn DEEPER through its hole has its own region ([`ThreadExemption::deeper`]):
/// its other material then passes the zone above it, not below it.
pub fn thread_exemption(
    design: &Design,
    graph: &crate::assembly::AssemblyGraph,
    solved: &crate::assembly::SolveResult,
    backend: &mut impl crate::geom::GeometryBackend,
    ci: usize,
) -> Option<ThreadExemption> {
    let conn = design.connectors.get(ci)?;
    let spec = design.screws.get(conn.kind.screw()?)?;
    let hole = design.threads.get(spec.hole)?;
    let edge = graph.edges.iter().find(|e| e.connector == ci)?;
    let hole_frame = crate::assembly::world_interface_frame(design, graph, solved, conn.a, edge.a)?;
    let zone = thread_zone(design, graph, solved, backend, ci)?;
    // The zone spans `-pitch .. depth`; every tool reaches 1 mm past it at the entry.
    let start = -hole.pitch - 1.0;
    let r_in =
        (crate::printed_thread::feature_radii(hole).bottom - THREAD_CORE_MARGIN_MM).max(1e-3);
    let core = backend
        .cylinder(2.0 * r_in, hole.length + hole.pitch + 2.0)
        .ok()?;
    let core = backend.translate(core, 0.0, 0.0, start).ok()?;
    let core = place(backend, core, &hole_frame).ok()?;
    let mut tools = vec![core];
    let end = hole.length + 1.0;
    // The deeper way: `Ok(spans)` of the other material's passage (radius, from z), `Err(())`
    // when it covers the whole zone ring.
    let mut deeper: Result<Vec<(f64, f64)>, ()> = Ok(Vec::new());
    let mut thread_frame = None;
    let unbounded = match screw_rest_bands(design, graph, ci) {
        Ok(bands) => {
            // The rest is placed where the screw is (its own thread frame).
            let frame =
                crate::assembly::world_interface_frame(design, graph, solved, conn.b, edge.b)?;
            let mut rest = Vec::new();
            for b in bands.iter().filter(|b| b.z1 > -hole.pitch + 1e-6) {
                // It goes in along +Z: it passes everything below its top.
                let top = b.z1.min(end);
                let c = backend
                    .cylinder(2.0 * (b.r + REST_MARGIN_MM), top - start)
                    .ok()?;
                rest.push(backend.translate(c, 0.0, 0.0, start).ok()?);
            }
            if !rest.is_empty() {
                let r = if rest.len() == 1 {
                    rest[0]
                } else {
                    backend.fuse_many(&rest).ok()?
                };
                tools.push(place(backend, r, &frame).ok()?);
            }
            // Deeper (+Z) it passes everything above its bottom, up to the zone's end.
            let zone_r = thread_zone_radius(design, ci).unwrap_or(f64::INFINITY);
            let coincide = frames_coincide(&frame, &hole_frame);
            for b in &bands {
                let from = b.z0.max(start);
                if from >= end {
                    continue;
                }
                let r = b.r + REST_MARGIN_MM;
                if coincide && r >= zone_r && from <= -hole.pitch {
                    deeper = Err(());
                    break;
                }
                if let Ok(spans) = deeper.as_mut() {
                    spans.push((r, from));
                }
            }
            thread_frame = Some(frame);
            None
        }
        Err(why) => Some(why),
    };
    let tool = if tools.len() == 1 {
        tools[0]
    } else {
        backend.fuse_many(&tools).ok()?
    };
    let region = backend.cut(zone, tool).ok()?;
    let deeper = match (deeper, thread_frame) {
        // No other material (or it cannot be bounded: `region` keeps the whole ring).
        (Ok(spans), _) if spans.is_empty() => Some(region),
        (Ok(spans), Some(frame)) => (|| -> crate::geom::GeometryResult<crate::geom::Handle> {
            let mut rest = Vec::with_capacity(spans.len());
            for (r, from) in spans {
                let c = backend.cylinder(2.0 * r, end - from)?;
                rest.push(backend.translate(c, 0.0, 0.0, from)?);
            }
            let r = if rest.len() == 1 {
                rest[0]
            } else {
                backend.fuse_many(&rest)?
            };
            let r = place(backend, r, &frame)?;
            let tool = backend.fuse_many(&[core, r])?;
            backend.cut(zone, tool)
        })()
        .ok(),
        _ => None,
    };
    Some(ThreadExemption {
        zone,
        region,
        unbounded,
        deeper,
    })
}

/// The radius (mm) of `screw` connector `ci`'s [`thread_zone`].
fn thread_zone_radius(design: &Design, ci: usize) -> Option<f64> {
    let spec = design
        .screws
        .get(design.connectors.get(ci)?.kind.screw()?)?;
    let (hole, thread) = (
        design.threads.get(spec.hole)?,
        design.threads.get(spec.thread)?,
    );
    Some(
        crate::printed_thread::feature_radii(thread)
            .major
            .max(crate::printed_thread::feature_radii(hole).bottom)
            + 0.05,
    )
}

/// Whether two placed frames are the same (within 1 nm and 1e-9 per rotation entry).
fn frames_coincide(a: &Transform, b: &Transform) -> bool {
    (0..3).all(|i| {
        (a.trans[i] - b.trans[i]).abs() <= 1e-6
            && (0..3).all(|j| (a.rot[i][j] - b.rot[i][j]).abs() <= 1e-9)
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn residual_ignores_each_joints_free_motion() {
        let want = Transform::IDENTITY;
        // A slide's travel and spin are free; a lateral shift is not.
        let travelled = Transform::translation(0.0, 0.0, 7.0).compose(&rot_z_transform(0.4));
        assert!(closure_residual(ConnectorKind::Slide { joint: 0 }, &want, &travelled).0 < 1e-12);
        let shifted = Transform::translation(0.5, 0.0, 7.0);
        assert!(
            (closure_residual(ConnectorKind::Slide { joint: 0 }, &want, &shifted).0 - 0.5).abs()
                < 1e-12
        );
        // A rail also holds the spin.
        assert!(closure_residual(ConnectorKind::Rail { joint: 0 }, &want, &travelled).1 > 0.39);
        // A pivot's turn is free, its axial position is not.
        assert!(
            closure_residual(
                ConnectorKind::Pivot { joint: 0 },
                &want,
                &rot_z_transform(1.0)
            )
            .0 < 1e-12
        );
        assert!(
            (closure_residual(ConnectorKind::Pivot { joint: 0 }, &want, &travelled).0 - 7.0).abs()
                < 1e-12
        );
        // A rest may slide and turn in its plane, not sink.
        let moved = Transform::translation(3.0, -2.0, 0.0).compose(&rot_z_transform(0.3));
        assert!(closure_residual(ConnectorKind::Rest { joint: 0 }, &want, &moved).0 < 1e-12);
        assert!(
            (closure_residual(
                ConnectorKind::Rest { joint: 0 },
                &want,
                &Transform::translation(0.0, 0.0, -0.2)
            )
            .0 - 0.2)
                .abs()
                < 1e-12
        );
        // A rigid connection compares everything.
        assert!(
            closure_residual(
                ConnectorKind::Screw { screw: 0 },
                &want,
                &rot_z_transform(0.1)
            )
            .1 > 0.09
        );
    }

    /// A transform whose rotation is no proper rotation (scaled: not orthonormal).
    fn not_a_rotation() -> Transform {
        Transform {
            rot: [[2.0, 0.0, 0.0], [0.0, 0.5, 0.0], [0.0, 0.0, 1.0]],
            trans: [1.0, 2.0, 3.0],
        }
    }

    // Value: protects=a placement or a closure whose rotation is no proper rotation is never
    // read as the identity — `place` refuses it and the closure residual is infinite (the loop
    // never reads closed), while a half turn (axis read from the diagonal) is still placed;
    // fails_when=`axis_angle() == None` falls back to `(+Z, 0)`, so an envelope / core / thread
    // zone is built unrotated and a rigid loop with a garbage rotation reads 0 rad apart;
    // why_new=no test fed a non-orthonormal transform to either; seam=none; no_claim=how such a
    // transform arises (the solver keeps rotations orthonormal)
    /// A hex-head bolt (`printed_thread(6mm, 1mm, 5mm)` under a shoulder) screwed into a
    /// printed hole of a block (`mechanism_assembly.rs`' `SCREW`).
    const SCREW: &str = r#"
        struct Axle { d: Length }
        fn main() {
            process fdm;
            let hole = move(rotate(printed_thread_hole(6mm, 1mm, 8mm), 1, 0, 0, 180deg), 10mm, 10mm, 12mm);
            let block = cut(box(20mm, 20mm, 12mm), hole);
            let thread = printed_thread(6mm, 1mm, 5mm);
            let shoulder = move(cylinder(7mm, 4.2mm, datum_z()), 0mm, 0mm, -4.2mm);
            let bolt = fuse(move(extrude(regular_profile(6, 10mm), 4mm, datum_z()), 0mm, 0mm, -8.2mm), shoulder, thread);
            screw(hole, thread);
            let demo = assembly(block, bolt);
            emit demo;
        }
    "#;

    /// The `(kind, translate dz, input)` of a translated primitive.
    fn translated(d: &Design, id: crate::ir::ShapeId) -> (crate::ir::ShapeKind, f64) {
        let s = &d.shapes[id.0];
        let crate::ir::ShapeKind::Translate { dz, .. } = s.kind else {
            panic!("not a translate: {:?}", s.kind);
        };
        (d.shapes[s.inputs[0].0].kind.clone(), dz.value)
    }

    // Value: protects=the retention (SUBSET) view keeps no material the real parts lack: a
    // screw's root cylinder and core end where the 45° tip chamfer cuts below the root
    // (length − 0.1·pitch), a hole cutter keeps its entry countersink, and a hole cutter's turn
    // envelope holds that countersink; fails_when=the screw stays a root cylinder over its full
    // length and the hole cutter a bare major cylinder (the countersink's ring of the part, out
    // to major + pitch above the entry, stays material), so a stop can be credited on material
    // the real parts do not have; why_new=the subset view was only checked to be thinner
    // radially; seam=the cutter's IR (`printed_thread::build`); no_claim=the kernel booleans
    #[test]
    fn the_subset_view_keeps_neither_the_screw_tip_nor_the_hole_countersink() {
        use crate::ir::{ShapeKind as K, ThreadKind};
        let r = crate::pipeline::compile(SCREW);
        assert!(r.accepted(), "{:?}", r.diagnostics);
        let d = r.design.unwrap();
        let screw = d
            .threads
            .iter()
            .find(|t| t.kind == ThreadKind::Screw)
            .unwrap()
            .clone();
        let hole = d
            .threads
            .iter()
            .find(|t| t.kind == ThreadKind::Hole)
            .unwrap()
            .clone();
        let rs =
            crate::printed_thread::radii(crate::printed_thread::Kind::Screw, screw.d, screw.pitch);
        let rh =
            crate::printed_thread::radii(crate::printed_thread::Kind::Hole, hole.d, hole.pitch);
        let near = |a: f64, b: f64| (a - b).abs() < 1e-9;

        let sub = retention_view(&d);
        let K::Cylinder { diameter, height } = sub.shapes[screw.shape.0].kind else {
            panic!("{:?}", sub.shapes[screw.shape.0].kind);
        };
        assert!(
            near(diameter.value, 2.0 * rs.bottom) && near(height.value, 4.9),
            "{diameter:?} {height:?}"
        );
        let root = &sub.shapes[hole.shape.0];
        assert_eq!(root.kind, K::Fuse);
        assert_eq!(root.inputs.len(), 2);
        match translated(&sub, root.inputs[0]) {
            (K::Cylinder { diameter, height }, dz) => {
                assert!(
                    near(diameter.value, 2.0 * rh.major)
                        && near(height.value, 9.0)
                        && near(dz, -1.0)
                )
            }
            other => panic!("{other:?}"),
        }
        match translated(&sub, root.inputs[1]) {
            (K::Cone { base_diameter, .. }, dz) => {
                assert!(near(base_diameter.value, 2.0 * (rh.major + 1.0)) && near(dz, -1.0))
            }
            other => panic!("{other:?}"),
        }
        // The superset check view keeps the screw's full length.
        let sup = check_view(&d);
        let K::Cylinder { height, .. } = sup.shapes[screw.shape.0].kind else {
            panic!()
        };
        assert!(near(height.value, 5.0));

        // The bolt's turn core ends 0.1 mm before its thread does; the hole cutter's turn
        // envelope holds the countersink above the entry.
        let g = crate::assembly::build_graph(&d);
        let (keep, _) = turn_core_bands(&d, g.parts[1].shape, &Transform::IDENTITY);
        let top = keep.iter().map(|b| b.z1).fold(f64::NEG_INFINITY, f64::max);
        assert!(near(top, 4.9), "{keep:?}");
        let env = turn_envelope_bands(&d, hole.shape, &Transform::IDENTITY).expect("traceable");
        assert!(
            env.iter()
                .any(|b| b.z0 <= -1.0 + 1e-9 && b.r >= rh.major + 1.0 - 1e-9),
            "{env:?}"
        );
    }

    /// A printed M8 hex nut turned onto a stud fused onto a block (`turning(hole)`). The
    /// block also carries a guide block bounded as an `intersect` whose FIRST operand is a
    /// 400 mm helper body — the block itself sits 10 mm below the stud, 2 mm high
    /// (`hardware/hochhaus-verschalung`'s `pf_bodenfuehrung`, a feature 100 mm from the
    /// stud, is built that way).
    const NUT_ON_INTERSECTED_STUD: &str = r#"
        fn main() {
            process fdm;
            let thread = printed_thread(8mm, 1.25mm, 5mm);
            let helper = move(box(12mm, 12mm, 400mm), -6mm, -6mm, -200mm);
            let limit = move(box(12mm, 12mm, 2mm), -6mm, -6mm, -12mm);
            let stud = fuse(move(box(20mm, 20mm, 12mm), -10mm, -10mm, -12mm), intersect(helper, limit),
                            move(cylinder(6.6mm, 0.22mm, datum_z()), 0mm, 0mm, -0.21mm), thread);
            let hole = printed_thread_hole(8mm, 1.25mm, 5mm);
            let nut = cut(extrude(regular_profile(6, 13mm), 4mm, datum_z()), hole);
            screw(hole, thread, turning(hole));
            let demo = assembly(stud, nut);
            emit demo;
        }
    "#;

    // Value: protects=an `intersect` is bounded where its operands MEET, so a body cut out of a
    // tall helper does not put the screwed part's material over the whole thread zone (the
    // thread-zone exemption is then cut away to nothing and the engaged thread of a seated
    // printed pair reads as a hard collision); fails_when=`K::Intersect` is traced through its
    // first operand alone — the 400 mm helper then bounds the 2 mm guide block over its whole
    // length and a band wider than the zone reaches past the hole's entry; why_new=no test
    // traced an envelope through an `intersect` whose first operand is far larger than the
    // result; seam=none (pure IR tracing); no_claim=the exact envelope of an intersection (each
    // operand only bounds the result)
    #[test]
    fn an_intersects_envelope_is_bounded_where_its_operands_meet() {
        let r = crate::pipeline::compile(NUT_ON_INTERSECTED_STUD);
        assert!(r.accepted(), "{:?}", r.diagnostics);
        let d = r.design.unwrap();
        let g = crate::assembly::build_graph(&d);
        let zone_r = thread_zone_radius(&d, 0).expect("a printed screw");
        let bands = screw_rest_bands(&d, &g, 0).expect("the stud's part is bounded");
        // Nothing of the stud's part besides its thread stands inside the thread zone above
        // the hole's entry: the block ends at the entry, the neck is thinner than the zone,
        // and the guide block is bounded 10 mm below it.
        assert!(
            bands
                .iter()
                .all(|b| b.z1 <= 1e-6 || b.r < zone_r - REST_MARGIN_MM),
            "{bands:?} (zone radius {zone_r})"
        );
        // It is still bounded where it really is: the guide block's own band.
        assert!(
            bands
                .iter()
                .any(|b| (b.z0 + 12.0).abs() < 1e-6 && (b.z1 + 10.0).abs() < 1e-6),
            "{bands:?}"
        );
    }

    #[test]
    fn a_rotation_that_is_no_rotation_is_never_the_identity() {
        use crate::geom::{GeometryBackend, StubBackend};
        let mut b = StubBackend::new();
        let c = b.cylinder(4.0, 2.0).expect("stub cylinder");
        let err = place(&mut b, c, &not_a_rotation()).expect_err("a scaled matrix is refused");
        assert!(
            err.message.contains("not a proper rotation"),
            "{}",
            err.message
        );
        let half = Transform::rotation(1.0, 0.0, 0.0, std::f64::consts::PI).expect("half turn");
        assert!(half.axis_angle().is_some());
        assert!(
            place(&mut b, c, &half).is_ok(),
            "a half turn is a proper rotation"
        );
        let want = Transform::IDENTITY;
        for kind in [
            ConnectorKind::Screw { screw: 0 },
            ConnectorKind::Glued,
            ConnectorKind::Pivot { joint: 0 },
            ConnectorKind::Slide { joint: 0 },
            ConnectorKind::Rail { joint: 0 },
            ConnectorKind::Rest { joint: 0 },
        ] {
            let (_, ang) = closure_residual(kind, &want, &not_a_rotation());
            assert!(ang.is_infinite(), "{kind:?}: {ang}");
        }
        // A real half turn keeps its angle.
        let (_, ang) = closure_residual(ConnectorKind::Glued, &want, &half);
        assert!((ang - std::f64::consts::PI).abs() < 1e-9, "{ang}");
    }

    /// A parallelogram four-bar (`mechanism_assembly.rs`' `FOURBAR`): two cranks on ground
    /// pins, a coupler on their far pins — the fourth pivot closes the loop.
    const FOURBAR: &str = r#"
        struct Pin { d: Length }
        fn crank() -> (Solid, Solid, Solid) {
            let bore = move(cylinder(6.4mm, 5mm, datum_z()), 0mm, 0mm, -0.5mm);
            let pin = move(rotate(cylinder(6mm, 4mm, datum_z()), 0, 0, 1, -90deg), 30mm, 0mm, 4mm);
            let bar = cut(move(box(40mm, 10mm, 4mm), -5mm, -5mm, 0mm), bore);
            return (fuse(bar, pin), bore, pin);
        }
        fn main() {
            process fdm;
            let pin1 = rotate(cylinder(6mm, 9mm, datum_z()), 0, 0, 1, 90deg);
            let pin2 = move(rotate(cylinder(6mm, 9mm, datum_z()), 0, 0, 1, 90deg), 40mm, 0mm, 0mm);
            let base = fuse(move(box(60mm, 20mm, 3mm), -10mm, -10mm, -3mm), pin1, pin2);
            let (k1, b1, p1) = crank();
            let (k2, b2, p2) = crank();
            let c1 = move(cylinder(6.4mm, 5mm, datum_z()), 0mm, 0mm, -0.5mm);
            let c2 = move(cylinder(6.4mm, 5mm, datum_z()), 40mm, 0mm, -0.5mm);
            let koppel = cut(cut(move(box(50mm, 10mm, 4mm), -5mm, -5mm, 0mm), c1), c2);
            pivot(provide(base.pin1, Pin { d: 6mm }, pin1), provide(k1.bore, Pin { d: 6.4mm }, b1));
            pivot(provide(base.pin2, Pin { d: 6mm }, pin2), provide(k2.bore, Pin { d: 6.4mm }, b2));
            pivot(provide(k1.pin, Pin { d: 6mm }, p1), provide(koppel.b1, Pin { d: 6.4mm }, c1));
            pivot(provide(k2.pin, Pin { d: 6mm }, p2), provide(koppel.b2, Pin { d: 6.4mm }, c2));
            let linkage = assembly(base, k1, k2, koppel);
            emit linkage;
        }
    "#;

    // Value: protects=the loop solver's Jacobian, whose columns re-place only the edges their
    // unknown reaches and re-measure only the cuts it reaches, is the full walks' forward
    // differences bit for bit — at the modeled pose and at open, perturbed poses;
    // fails_when=a column misses an edge or a cut its unknown moves, keeps a placement of an
    // earlier column, or writes a residual at the wrong row; why_new=the incremental columns
    // are new; seam=none; no_claim=the solve's convergence (`mechanism_assembly.rs`)
    #[test]
    fn the_incremental_loop_jacobian_is_the_full_walks_bit_for_bit() {
        let r = crate::pipeline::compile(FOURBAR);
        assert!(r.accepted(), "{:?}", r.diagnostics);
        let d = r.design.unwrap();
        let g = crate::assembly::build_graph(&d);
        let zero: Vec<Vec<f64>> = d
            .mech_joints
            .iter()
            .map(|j| vec![0.0; coordinate_count(j.kind)])
            .collect();
        let walk = FastWalk::build(&d, &g, &zero);
        assert!(!walk.cuts.is_empty(), "the four-bar closes a loop");
        let mut unknowns = Vec::new();
        for e in &walk.tree {
            if let EdgeMotion::Joint { joint, .. } = e.motion {
                for c in 0..coordinate_count(d.mech_joints[joint].kind) {
                    if !unknowns.contains(&(joint, c)) {
                        unknowns.push((joint, c));
                    }
                }
            }
        }
        let reach: Vec<_> = unknowns.iter().map(|&(j, _)| walk.reach(j)).collect();
        let bits = |v: &[f64]| v.iter().map(|x| x.to_bits()).collect::<Vec<_>>();
        for turn in [0.0, 0.3, -1.1] {
            let mut q = zero.clone();
            for (k, &(j, c)) in unknowns.iter().enumerate() {
                q[j][c] = turn * (k as f64 + 1.0) / 3.0;
            }
            let r0 = walk.residuals(&d, &q);
            assert!(r0.iter().all(|v| v.is_finite()));
            let fast = jacobian(&d, &walk, &q, (&unknowns, &reach), &r0);
            let full = jacobian(&d, &walk, &q, (&unknowns, &[]), &r0);
            assert_eq!(bits(&fast), bits(&full), "turn {turn}");
            assert!(fast.iter().any(|v| *v != 0.0), "turn {turn}");
        }
    }
}
