//! The JOINTS of a lowered deliverable (`docs/targets/JOINTS.md`): every occurrence datum's
//! solve places is a [`Joint`] against the occurrence that placed it, so the model computes
//! every pose at any parameter point ([`crate::model::EvaluatedModel::poses`]).
//!
//! - **Order and ground**: [`datum_core::assembly::solve_with_parents`] — the same walk as
//!   `assembly::solve` (ground = member 0); each member's PARENT EDGE is its joint, the
//!   joints listed base-first. A connector that closes a loop is no joint (`W0940` when the
//!   loop holds a free motion). Bolted fasteners and panel nuts are rigid joints on the member
//!   they are mounted on.
//! - **Frames** ([`SymFrame`], model expressions): a located interface's frame from its
//!   (tracked) frame slots, carried into its member through the `move` / `rotate` chain on
//!   the way ([`iface_frame`]); a legacy `+Z` stack `T(0, 0, h)` with `h` the base member's
//!   height slot ([`datum_core::history::shape_height_slot`]); a gear mesh `T(cd, 0, 0)` with
//!   the centre distance from the two gears' module / teeth slots (or the explicit one); a
//!   panel nut the hole's frame moved `−t` (the connector's tracked panel thickness).
//! - **Motion**: `K = F_base⁻¹ ∘ P_base⁻¹ ∘ P_placed ∘ F_placed` from datum's SOLVED poses at
//!   the default point, read as the joint's turn and travel about / along its axis; a twist
//!   outside that form is folded into `F_base` as a constant. A bayonet's lock angle keeps its
//!   slot's expression. So every joint reproduces datum's pose at the default point by
//!   construction.
//! - **The check** ([`check_poses`]): the design re-run with each free parameter moved,
//!   re-solved by datum, against the poses the joints give at that point — every occurrence
//!   that does not follow is `W0920` (its frames are constants or measured: a mechanism
//!   driver, a loop solution, a ride, a fastener's measured seat, a nut's measured top).

use std::collections::BTreeMap;

use datum_core::assembly::{
    build_graph_for, connector_is_located, member_display_names, solve_with_parents, AssemblyGraph,
    SolveResult, Transform,
};
use datum_core::diag::Diagnostic;
use datum_core::geom::GeometryBackend;
use datum_core::ir::{ConnectorKind, Design, Dof as IrDof, DofSet, ShapeId, ShapeKind, Signature};
use datum_core::param::slots::{ConnectorField, Coord, InterfaceField, ShapeField, Slot};
use datum_core::param::Func;
use datum_core::span::Span;
use datum_core::units::{Dimension, Quantity};

use super::assembly::{AssemblyPlan, Placed, Source};
use super::cx::{internal, LowerCx};
use crate::model::{
    axis_unit, Axis, ExprId, Joint, JointKind, JointLimits, MateFrame, Node, OccPath,
};

/// A rigid frame of MODEL expressions: the row-major rotation (scalars) and the origin (mm).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SymFrame {
    pub rot: [[ExprId; 3]; 3],
    pub origin: [ExprId; 3],
}

/// Expression arithmetic on a lowering's model arena that folds exact identities and
/// constants (`x · 1`, `x + 0`, `0 · x`, a constant operation), so a frame that does not move
/// stays a constant and a moved one reads like the source (`w / 4`, not `0 + 1 · (w / 4)`).
struct Sx<'c, 'a, B: GeometryBackend> {
    cx: &'c mut LowerCx<'a, B>,
}

fn err(e: impl std::fmt::Display) -> Diagnostic {
    internal(format!("a joint expression: {e}"), Span::new(0, 0))
}

impl<B: GeometryBackend> Sx<'_, '_, B> {
    fn konst(&self, id: ExprId) -> Option<Quantity> {
        match self.cx.builder.model().arena.get(id).map(|n| &n.node) {
            Some(Node::Const(q)) => Some(*q),
            _ => None,
        }
    }

    fn value(&self, id: ExprId) -> f64 {
        self.cx
            .builder
            .model()
            .arena
            .value(id)
            .map(|q| q.value)
            .unwrap_or(f64::NAN)
    }

    fn c(&mut self, v: f64, dim: Dimension) -> Result<ExprId, Diagnostic> {
        self.cx.constant(Quantity::new(v, dim))
    }

    fn is(&self, id: ExprId, v: f64) -> bool {
        self.konst(id).is_some_and(|q| q.value == v)
    }

    fn is_unit(&self, id: ExprId) -> bool {
        self.konst(id)
            .is_some_and(|q| q.value == 1.0 && q.dim.is_scalar_like())
    }

    fn add(&mut self, a: ExprId, b: ExprId) -> Result<ExprId, Diagnostic> {
        if self.is(b, 0.0) {
            return Ok(a);
        }
        if self.is(a, 0.0) {
            return Ok(b);
        }
        if let (Some(x), Some(y)) = (self.konst(a), self.konst(b)) {
            let q = x.checked_add(y).map_err(|e| err(e.message))?;
            return self.cx.constant(q);
        }
        self.cx.builder.arena().add(a, b).map_err(err)
    }

    fn sub(&mut self, a: ExprId, b: ExprId) -> Result<ExprId, Diagnostic> {
        if self.is(b, 0.0) {
            return Ok(a);
        }
        if let (Some(x), Some(y)) = (self.konst(a), self.konst(b)) {
            let q = x.checked_sub(y).map_err(|e| err(e.message))?;
            return self.cx.constant(q);
        }
        self.cx.builder.arena().sub(a, b).map_err(err)
    }

    fn mul(&mut self, a: ExprId, b: ExprId) -> Result<ExprId, Diagnostic> {
        if self.is_unit(a) {
            return Ok(b);
        }
        if self.is_unit(b) {
            return Ok(a);
        }
        let dim = |s: &Self, id: ExprId| {
            s.cx.builder
                .model()
                .arena
                .get(id)
                .map(|n| n.dim)
                .unwrap_or(Dimension::Dimensionless)
        };
        if self.is(a, 0.0) || self.is(b, 0.0) {
            let d = dim(self, a)
                .combine_mul(dim(self, b))
                .ok_or_else(|| err("a product's dimension"))?;
            return self.c(0.0, d);
        }
        if let (Some(x), Some(y)) = (self.konst(a), self.konst(b)) {
            let q = x.checked_mul(y).map_err(|e| err(e.message))?;
            return self.cx.constant(q);
        }
        self.cx.builder.arena().mul(a, b).map_err(err)
    }

    fn div(&mut self, a: ExprId, b: ExprId) -> Result<ExprId, Diagnostic> {
        if self.is_unit(b) {
            return Ok(a);
        }
        if let (Some(x), Some(y)) = (self.konst(a), self.konst(b)) {
            let q = x.checked_div(y).map_err(|e| err(e.message))?;
            return self.cx.constant(q);
        }
        self.cx.builder.arena().div(a, b).map_err(err)
    }

    fn neg(&mut self, a: ExprId) -> Result<ExprId, Diagnostic> {
        if let Some(x) = self.konst(a) {
            return self.cx.constant(Quantity::new(-x.value, x.dim));
        }
        self.cx.builder.arena().neg(a).map_err(err)
    }

    fn call(&mut self, f: Func, a: ExprId) -> Result<ExprId, Diagnostic> {
        let id = self.cx.builder.arena().call(f, &[a]).map_err(err)?;
        if self.konst(a).is_some() {
            let q = self
                .cx
                .builder
                .model()
                .arena
                .value(id)
                .ok_or_else(|| err("a constant call"))?;
            return self.cx.constant(q);
        }
        Ok(id)
    }

    // -- frames -------------------------------------------------------------

    fn identity(&mut self) -> Result<SymFrame, Diagnostic> {
        self.constant_frame(&Transform::IDENTITY)
    }

    fn constant_frame(&mut self, t: &Transform) -> Result<SymFrame, Diagnostic> {
        let z = self.c(0.0, Dimension::Dimensionless)?;
        let mut rot = [[z; 3]; 3];
        for (r, row) in rot.iter_mut().enumerate() {
            for (c, cell) in row.iter_mut().enumerate() {
                *cell = self.c(t.rot[r][c], Dimension::Dimensionless)?;
            }
        }
        let mut origin = [z; 3];
        for (k, o) in origin.iter_mut().enumerate() {
            *o = self.c(t.trans[k], Dimension::Length)?;
        }
        Ok(SymFrame { rot, origin })
    }

    fn translation(&mut self, t: [ExprId; 3]) -> Result<SymFrame, Diagnostic> {
        let mut f = self.identity()?;
        f.origin = t;
        Ok(f)
    }

    /// `a ∘ b`.
    fn compose(&mut self, a: &SymFrame, b: &SymFrame) -> Result<SymFrame, Diagnostic> {
        let mut out = *a;
        for r in 0..3 {
            for col in 0..3 {
                let mut sum = self.c(0.0, Dimension::Dimensionless)?;
                for k in 0..3 {
                    let p = self.mul(a.rot[r][k], b.rot[k][col])?;
                    sum = self.add(sum, p)?;
                }
                out.rot[r][col] = sum;
            }
            let mut sum = a.origin[r];
            for k in 0..3 {
                let p = self.mul(a.rot[r][k], b.origin[k])?;
                sum = self.add(sum, p)?;
            }
            out.origin[r] = sum;
        }
        Ok(out)
    }

    /// The rotation by `angle` about `(ax, ay, az)` (Rodrigues, like
    /// `assembly::Transform::rotation`).
    fn rotation(&mut self, axis: [ExprId; 3], angle: ExprId) -> Result<SymFrame, Diagnostic> {
        let sq: Vec<ExprId> = axis
            .iter()
            .map(|&a| self.mul(a, a))
            .collect::<Result<_, _>>()?;
        let s2 = self.add(sq[0], sq[1])?;
        let s3 = self.add(s2, sq[2])?;
        let n = self.call(Func::Sqrt, s3)?;
        let x = self.div(axis[0], n)?;
        let y = self.div(axis[1], n)?;
        let z = self.div(axis[2], n)?;
        let s = self.call(Func::Sin, angle)?;
        let co = self.call(Func::Cos, angle)?;
        let one = self.c(1.0, Dimension::Dimensionless)?;
        let t = self.sub(one, co)?;
        let u = [x, y, z];
        let mut rot = [[t; 3]; 3];
        // R = c I + s [u]× + t u uᵀ.
        let skew = [
            [None, Some((2, -1.0)), Some((1, 1.0))],
            [Some((2, 1.0)), None, Some((0, -1.0))],
            [Some((1, -1.0)), Some((0, 1.0)), None],
        ];
        for r in 0..3 {
            for col in 0..3 {
                let uu = self.mul(u[r], u[col])?;
                let mut e = self.mul(uu, t)?;
                if r == col {
                    e = self.add(co, e)?;
                }
                if let Some((k, sign)) = skew[r][col] {
                    let us = self.mul(u[k], s)?;
                    e = if sign > 0.0 {
                        self.add(e, us)?
                    } else {
                        self.sub(e, us)?
                    };
                }
                rot[r][col] = e;
            }
        }
        let zero = self.c(0.0, Dimension::Length)?;
        Ok(SymFrame {
            rot,
            origin: [zero; 3],
        })
    }

    /// The frame's value at the default point.
    fn eval(&self, f: &SymFrame) -> Transform {
        let mut t = Transform::IDENTITY;
        for r in 0..3 {
            for c in 0..3 {
                t.rot[r][c] = self.value(f.rot[r][c]);
            }
            t.trans[r] = self.value(f.origin[r]);
        }
        t
    }

    fn mate(&self, f: &SymFrame) -> MateFrame {
        MateFrame {
            origin: f.origin,
            z: [f.rot[0][2], f.rot[1][2], f.rot[2][2]],
            x: [f.rot[0][0], f.rot[1][0], f.rot[2][0]],
        }
    }
}

fn shape_slot(shape: ShapeId, field: ShapeField) -> Slot {
    Slot::Shape { shape, field }
}

/// The transform carrying `target`'s coordinates into `member`'s — datum's
/// `assembly::path_transform` as expressions (the first operand that reaches `target` at each
/// step; datum checks they agree). `None` where datum's has no single frame (a pattern, a
/// mirror on the way) or `target` is not under `member`.
fn sym_path<B: GeometryBackend>(
    sx: &mut Sx<'_, '_, B>,
    member: ShapeId,
    target: ShapeId,
) -> Result<Option<SymFrame>, Diagnostic> {
    let design = sx.cx.design();
    if member == target {
        return sx.identity().map(Some);
    }
    if target.0 > member.0 || member.0 >= design.shapes.len() {
        return Ok(None);
    }
    let mut reach: Vec<Option<SymFrame>> = vec![None; member.0 - target.0 + 1];
    reach[0] = Some(sx.identity()?);
    for id in (target.0 + 1)..=member.0 {
        let shape = &design.shapes[id];
        let Some(t) = shape.inputs.iter().find_map(|i| {
            i.0.checked_sub(target.0)
                .and_then(|i| reach.get(i).copied().flatten())
        }) else {
            continue;
        };
        let sid = ShapeId(id);
        reach[id - target.0] = match &shape.kind {
            ShapeKind::Translate { .. } => {
                let d = [
                    sx.cx.slot_expr(&shape_slot(sid, ShapeField::Dx))?,
                    sx.cx.slot_expr(&shape_slot(sid, ShapeField::Dy))?,
                    sx.cx.slot_expr(&shape_slot(sid, ShapeField::Dz))?,
                ];
                let tr = sx.translation(d)?;
                Some(sx.compose(&tr, &t)?)
            }
            ShapeKind::Rotate { .. } => {
                let axis = [
                    sx.cx.slot_expr(&shape_slot(sid, ShapeField::Ax))?,
                    sx.cx.slot_expr(&shape_slot(sid, ShapeField::Ay))?,
                    sx.cx.slot_expr(&shape_slot(sid, ShapeField::Az))?,
                ];
                let angle = sx.cx.slot_expr(&shape_slot(sid, ShapeField::Angle))?;
                let r = sx.rotation(axis, angle)?;
                Some(sx.compose(&r, &t)?)
            }
            ShapeKind::LinearPattern { .. }
            | ShapeKind::CircularPattern { .. }
            | ShapeKind::Mirror { .. } => return Ok(None),
            _ => Some(t),
        };
    }
    Ok(reach[member.0 - target.0])
}

/// The mate frame of interface `iface` in the coordinates of member shape `member`, as
/// expressions: its frame slots (tracked where its locator's numbers are), carried through
/// the member's `move` / `rotate` chain. `None` for an un-located interface or a frame datum
/// cannot carry into the member (`E0364`).
pub fn iface_frame<B: GeometryBackend>(
    cx: &mut LowerCx<'_, B>,
    iface: usize,
    member: ShapeId,
) -> Result<Option<SymFrame>, Diagnostic> {
    let design = cx.design();
    let Some(i) = design.interfaces.get(iface) else {
        return Ok(None);
    };
    if i.frame.is_none() {
        return Ok(None);
    }
    let slot = |field: InterfaceField| Slot::Interface {
        interface: iface,
        field,
    };
    let xyz = [Coord::X, Coord::Y, Coord::Z];
    let mut sx = Sx { cx };
    let z0 = sx.c(0.0, Dimension::Length)?;
    let mut origin = [z0; 3];
    for (k, c) in xyz.into_iter().enumerate() {
        origin[k] = sx.cx.slot_expr(&slot(InterfaceField::FrameOrigin(c)))?;
    }
    let mut rot = [[z0; 3]; 3];
    for (r, row) in rot.iter_mut().enumerate() {
        for (c, cell) in row.iter_mut().enumerate() {
            *cell = sx.cx.slot_expr(&slot(InterfaceField::FrameRotation {
                row: r as u8,
                col: c as u8,
            }))?;
        }
    }
    let local = SymFrame { rot, origin };
    if i.face.shape == member {
        return Ok(Some(local));
    }
    match sym_path(&mut sx, member, i.face.shape)? {
        Some(p) => sx.compose(&p, &local).map(Some),
        None => Ok(None),
    }
}

/// The joint kind of datum's INTENDED freedoms, `None` when no kind expresses them.
pub fn joint_kind(free: DofSet) -> Option<JointKind> {
    let axis_of = |d: IrDof| match d {
        IrDof::Tx | IrDof::Rx => Axis::X,
        IrDof::Ty | IrDof::Ry => Axis::Y,
        IrDof::Tz | IrDof::Rz => Axis::Z,
    };
    let t: Vec<Axis> = [IrDof::Tx, IrDof::Ty, IrDof::Tz]
        .into_iter()
        .filter(|d| free.contains(*d))
        .map(axis_of)
        .collect();
    let r: Vec<Axis> = [IrDof::Rx, IrDof::Ry, IrDof::Rz]
        .into_iter()
        .filter(|d| free.contains(*d))
        .map(axis_of)
        .collect();
    match (t.as_slice(), r.as_slice()) {
        ([], []) => Some(JointKind::Rigid),
        ([], [a]) => Some(JointKind::Revolute { axis: *a }),
        ([a], []) => Some(JointKind::Slider { axis: *a }),
        ([a], [b]) if a == b => Some(JointKind::Cylindrical { axis: *a }),
        ([a, b], [n]) if a != n && b != n => Some(JointKind::Planar { normal: *n }),
        ([], [_, _, _]) => Some(JointKind::Ball),
        _ => None,
    }
}

/// `x` with float noise below `1e-12` (relative to `scale`) set to 0.
fn clean(x: f64, scale: f64) -> f64 {
    if x.abs() <= 1e-12 * scale.max(1.0) {
        0.0
    } else {
        x
    }
}

/// What one joint is made from, before its motion is read off the solved poses.
struct Spec {
    name: String,
    kind: JointKind,
    base: OccPath,
    placed: OccPath,
    p_base: Transform,
    p_placed: Transform,
    fb: SymFrame,
    fp: SymFrame,
    /// An expression for the turn, when the motion's turn is a slot (a bayonet's lock):
    /// `(expression, its value)`.
    angle: Option<(ExprId, f64)>,
    /// The free coordinate's range `(lo, hi)` in the joint's orientation.
    limits: Option<(f64, f64)>,
    /// A turning joint's coordinate at the pose as datum declared / solved it (the driver's
    /// `at`, the loop solver's value), in the joint's orientation: the turn read off the
    /// pose is only its principal angle (a full-turn pivot at 360° reads 0°).
    turn: Option<f64>,
    connector: Option<usize>,
    note: String,
    /// The frames' source names (`[base, placed]`, [`Joint::labels`]).
    labels: [String; 2],
}

/// The source name of interface `idx` ([`Joint::labels`]): the face it is provided on, with
/// its index among the interfaces of that face (in declaration order — a loop's index) when
/// the face carries several (located repeats: `auflage_3`).
fn iface_label(design: &Design, idx: usize) -> String {
    let Some(i) = design.interfaces.get(idx) else {
        return String::new();
    };
    let same: Vec<usize> = design
        .interfaces
        .iter()
        .enumerate()
        .filter(|(_, j)| j.face == i.face)
        .map(|(k, _)| k)
        .collect();
    // A printed screw's interfaces are named by a design-wide counter (`screw7_hole`): its
    // role only, `#` asking the target to number it within its part.
    if let Some(role) = i
        .face
        .name
        .strip_prefix("screw")
        .and_then(|r| r.split_once('_'))
        .filter(|(n, _)| !n.is_empty() && n.bytes().all(|b| b.is_ascii_digit()))
        .map(|(_, role)| role)
    {
        return format!("{role}#");
    }
    match same.iter().position(|&k| k == idx) {
        Some(n) if same.len() > 1 => format!("{}_{n}", i.face.name),
        _ => i.face.name.clone(),
    }
}

/// Build `spec` into a [`Joint`]: the motion `K` read off the solved poses (see the module
/// docs).
fn build<B: GeometryBackend>(sx: &mut Sx<'_, '_, B>, mut spec: Spec) -> Result<Joint, Diagnostic> {
    let fb = sx.eval(&spec.fb);
    let fp = sx.eval(&spec.fp);
    let k = fb
        .inverse()
        .compose(&spec.p_base.inverse())
        .compose(&spec.p_placed)
        .compose(&fp);
    let a = axis_unit(spec.kind.axis());
    let ka = k.apply_dir(a);
    let about_axis = (0..3).all(|i| (ka[i] - a[i]).abs() <= 1e-9);
    let scale = k.trans.iter().fold(1.0f64, |m, v| m.max(v.abs()));
    let dot = |p: [f64; 3], q: [f64; 3]| p[0] * q[0] + p[1] * q[1] + p[2] * q[2];
    // The turn about the axis and the travel along it, when `K` is such a motion: a
    // perpendicular unit `u`, `v = a × u`, the turn the angle of `K u` in (u, v).
    let coordinates = about_axis.then(|| {
        let u = match spec.kind.axis() {
            Axis::X => [0.0, 1.0, 0.0],
            Axis::Y => [0.0, 0.0, 1.0],
            Axis::Z => [1.0, 0.0, 0.0],
        };
        let v = [
            a[1] * u[2] - a[2] * u[1],
            a[2] * u[0] - a[0] * u[2],
            a[0] * u[1] - a[1] * u[0],
        ];
        let ku = k.apply_dir(u);
        (clean(dot(ku, v).atan2(dot(ku, u)), 1.0), dot(k.trans, a))
    });
    // The turn datum placed the joint at, when the pose's principal angle is it (up to
    // whole turns): the range is relative to THAT turn (360° in 0° … 360° is at the upper
    // stop, never at 0°).
    let coordinates = coordinates.map(|(theta, along)| match spec.turn {
        Some(t) if matches!(spec.kind, JointKind::Revolute { .. }) && t.is_finite() => {
            let k = ((t - theta) / std::f64::consts::TAU).round();
            let lifted = theta + k * std::f64::consts::TAU;
            if (lifted - t).abs() <= 1e-9 * t.abs().max(1.0) {
                (t, along)
            } else {
                (theta, along)
            }
        }
        _ => (theta, along),
    });
    let (angle, offset) = match coordinates {
        // About z (every target's joint turns about / moves along its frames' z): the turn
        // and travel are the joint's; a travel across the axis (a rest's in-plane pose, a
        // member off the legacy stack axis) belongs to the base frame, a constant shift.
        Some((theta, along)) if spec.kind.axis() == Axis::Z => {
            let perp = [
                clean(k.trans[0] - along * a[0], scale),
                clean(k.trans[1] - along * a[1], scale),
                clean(k.trans[2] - along * a[2], scale),
            ];
            if perp != [0.0; 3] {
                let shift =
                    sx.constant_frame(&Transform::translation(perp[0], perp[1], perp[2]))?;
                spec.fb = sx.compose(&spec.fb, &shift)?;
            }
            (theta, clean(along, scale))
        }
        // Another axis (a hinge turns about x), or a twist that is no motion of this kind:
        // the whole twist is held in the base frame as a constant, the joint's coordinate
        // 0 at the exported pose (its range moved with it).
        _ => {
            let mut kk = k;
            for (row, t) in kk.rot.iter_mut().zip(kk.trans.iter_mut()) {
                for v in row.iter_mut() {
                    *v = clean(*v, 1.0);
                }
                *t = clean(*t, scale);
            }
            let twist = sx.constant_frame(&kk)?;
            spec.fb = sx.compose(&spec.fb, &twist)?;
            spec.note
                .push_str("; its twist at the pose is held in the base frame");
            if let (Some((theta, along)), Some((lo, hi))) = (coordinates, spec.limits) {
                // A turn relative to the pose's turn INSIDE the range (not its principal
                // angle: 250° … 290° at 270° is −20° … 20°, never 340° … 380°).
                let at = match spec.kind {
                    JointKind::Revolute { .. } => crate::model::turn_within(theta, lo, hi),
                    _ => along,
                };
                spec.limits = Some((lo - at, hi - at));
            }
            spec.angle = None;
            (0.0, 0.0)
        }
    };
    let angle = match spec.angle {
        Some((e, v)) if (v - angle).abs() <= 1e-9 => e,
        _ => sx.c(angle, Dimension::Angle)?,
    };
    let offset = sx.c(offset, Dimension::Length)?;
    let limits = match (spec.limits, spec.kind.limited()) {
        (Some((lo, hi)), Some(kind)) => {
            let dim = if kind == crate::model::ValueKind::Angle {
                Dimension::Angle
            } else {
                Dimension::Length
            };
            Some(JointLimits {
                lo: sx.c(lo, dim)?,
                hi: sx.c(hi, dim)?,
            })
        }
        _ => None,
    };
    Ok(Joint {
        name: spec.name,
        kind: spec.kind,
        base: spec.base,
        placed: spec.placed,
        frame_base: sx.mate(&spec.fb),
        frame_placed: sx.mate(&spec.fp),
        angle,
        offset,
        limits,
        connector: spec.connector,
        note: spec.note,
        anchors: [None, None],
        labels: spec.labels,
    })
}

/// The centre distance of a gear mesh as an expression: the explicit one (its slot), else
/// `(m_a z_a + m_b z_b) / 2` from the two gear interfaces' slots (datum's
/// `gear_center_distance`); `None` when neither is readable.
fn gear_cd<B: GeometryBackend>(
    sx: &mut Sx<'_, '_, B>,
    connector: usize,
) -> Result<Option<ExprId>, Diagnostic> {
    let design = sx.cx.design();
    let conn = &design.connectors[connector];
    if conn.cd_override.is_some() {
        return sx
            .cx
            .slot_expr(&Slot::Connector {
                connector,
                field: ConnectorField::CenterDistance,
            })
            .map(Some);
    }
    let gear = |i: usize| {
        matches!(
            design.interfaces.get(i).map(|f| &f.signature),
            Some(Signature::GearMesh { module, .. }) if module.dim == Dimension::Length
        )
    };
    if !(gear(conn.a) && gear(conn.b)) {
        return Ok(None);
    }
    let field = |interface: usize, field: InterfaceField| Slot::Interface { interface, field };
    let ma = sx.cx.slot_expr(&field(conn.a, InterfaceField::Module))?;
    let za = sx.cx.slot_expr(&field(conn.a, InterfaceField::Teeth))?;
    let mb = sx.cx.slot_expr(&field(conn.b, InterfaceField::Module))?;
    let zb = sx.cx.slot_expr(&field(conn.b, InterfaceField::Teeth))?;
    let pa = sx.mul(ma, za)?;
    let pb = sx.mul(mb, zb)?;
    let s = sx.add(pa, pb)?;
    let two = sx.c(2.0, Dimension::Count)?;
    sx.div(s, two).map(Some)
}

/// The legacy `+Z` stack offset of member shape `m` (`T(0, 0, h)`): its height slot's
/// expression, `0` where datum reads no height.
fn stack<B: GeometryBackend>(sx: &mut Sx<'_, '_, B>, m: ShapeId) -> Result<SymFrame, Diagnostic> {
    let design = sx.cx.design();
    let zero = sx.c(0.0, Dimension::Length)?;
    let h = match datum_core::history::shape_height_slot(design, m) {
        Some(slot) => sx.cx.slot_expr(&slot)?,
        None => zero,
    };
    sx.translation([zero, zero, h])
}

/// The default-point poses, solve and names a deliverable's joints are made from.
struct Solved {
    graph: AssemblyGraph,
    solved: SolveResult,
    parents: Vec<Option<usize>>,
    /// The planned occurrence of each member.
    member_occ: Vec<Option<usize>>,
    names: Vec<String>,
}

/// Build the joints of the planned deliverable into `cx`'s model (see the module docs):
/// `paths[i]` is the model occurrence of `plan.occurrences[i]`.
pub fn lower_joints<B: GeometryBackend>(
    cx: &mut LowerCx<'_, B>,
    plan: &AssemblyPlan,
    paths: &[OccPath],
) -> Result<(), Vec<Diagnostic>> {
    if plan.single {
        return Ok(());
    }
    let design: &Design = cx.design();
    let graph = build_graph_for(design, plan.root);
    let (solved, parents) = solve_with_parents(design, &graph);
    let names = member_display_names(design, &graph);
    let mut member_occ = vec![None; graph.parts.len()];
    for (oi, occurrence) in plan.occurrences.iter().enumerate() {
        if let Placed::Member(member) = occurrence.placed {
            if let Some(slot) = member_occ.get_mut(member) {
                slot.get_or_insert(oi);
            }
        }
    }
    let s = Solved {
        graph,
        solved,
        parents,
        member_occ,
        names,
    };
    let mut sx = Sx { cx };
    let one = |d: Diagnostic| vec![d];
    // Members, base first: each one's parent edge places it.
    let n = s.graph.parts.len();
    let mut done = vec![false; n];
    done[0] = true;
    let mut order: Vec<usize> = Vec::new();
    for _ in 0..n {
        let mut progress = false;
        for m in 0..n {
            if done[m] {
                continue;
            }
            let Some(ei) = s.parents[m] else { continue };
            let e = &s.graph.edges[ei];
            let base = if e.a == m { e.b } else { e.a };
            if done[base] {
                done[m] = true;
                order.push(m);
                progress = true;
            }
        }
        if !progress {
            break;
        }
    }
    let mut kind_of: BTreeMap<usize, JointKind> = BTreeMap::new();
    for m in order {
        let Some(ei) = s.parents[m] else { continue };
        let joint = member_joint(&mut sx, plan, paths, &s, m, ei).map_err(one)?;
        kind_of.insert(ei, joint.kind);
        sx.cx.builder.joint(joint);
    }
    // The hardware, rigid on the member it is mounted on.
    for (oi, occ) in plan.occurrences.iter().enumerate() {
        let joint = match occ.placed {
            Placed::Member(_) | Placed::Spring(_) => continue,
            Placed::Fastener(c) => fastener_joint(&mut sx, plan, paths, &s, oi, c),
            Placed::Nut(c) => nut_joint(&mut sx, plan, paths, &s, oi, c),
        }
        .map_err(one)?;
        if let Some(j) = joint {
            sx.cx.builder.joint(j);
        }
    }
    let closers = loop_warnings(&mut sx, &s, &kind_of);
    // The loop joints: every connector that closes a loop that moves, between two members
    // no placing joint — nor an earlier loop joint — connects already (a target refuses a
    // second joint on a pair: Fusion's "A joint in system exists for the provided input",
    // measured 2026-12-04 on the split bottom plate, whose two halves four dovetails join).
    for c in closers {
        let Some(ei) = edge_of(&s, c) else { continue };
        let e = s.graph.edges[ei];
        let (Some(a), Some(b)) = (s.member_occ[e.a], s.member_occ[e.b]) else {
            continue;
        };
        let (Some(pa), Some(pb)) = (paths.get(a), paths.get(b)) else {
            continue;
        };
        let m = sx.cx.builder.model();
        let paired = m
            .joints
            .iter()
            .chain(&m.loop_joints)
            .any(|j| (j.base == *pa && j.placed == *pb) || (j.base == *pb && j.placed == *pa));
        if paired {
            continue;
        }
        let joint = loop_joint(&mut sx, plan, paths, &s, ei).map_err(one)?;
        sx.cx.builder.loop_joint(joint);
    }
    if sx.cx.anchor_joints {
        anchor_joints(sx.cx, plan, paths);
    }
    Ok(())
}

/// The joint of connector edge `ei` that closes a loop: between its two members (`a` the
/// base), its motion read off the solved poses (it holds at the model's pose), no limits.
fn loop_joint<B: GeometryBackend>(
    sx: &mut Sx<'_, '_, B>,
    plan: &AssemblyPlan,
    paths: &[OccPath],
    s: &Solved,
    ei: usize,
) -> Result<Joint, Diagnostic> {
    let design = sx.cx.design();
    let e = s.graph.edges[ei];
    let conn = &design.connectors[e.connector];
    let missing = || internal("a loop joint's member has no occurrence", conn.span);
    let (base, p_base) = s.member_occ[e.a]
        .and_then(|oi| at(plan, paths, oi))
        .ok_or_else(missing)?;
    let (placed, p_placed) = s.member_occ[e.b]
        .and_then(|oi| at(plan, paths, oi))
        .ok_or_else(missing)?;
    let located = connector_is_located(design, conn) && conn.kind.ride().is_none();
    let (fb, fp) = match located {
        true => match (
            iface_frame(sx.cx, conn.a, s.graph.parts[e.a].shape)?,
            iface_frame(sx.cx, conn.b, s.graph.parts[e.b].shape)?,
        ) {
            (Some(a), Some(b)) => (a, b),
            _ => (sx.identity()?, sx.identity()?),
        },
        false => (sx.identity()?, sx.identity()?),
    };
    // A travel along a curved path (`rail_along`) is no straight slider: rigid at its pose.
    let kind = if matches!(conn.kind, ConnectorKind::PathRail { .. }) {
        JointKind::Rigid
    } else {
        joint_kind(conn.intended_free).unwrap_or(JointKind::Rigid)
    };
    let note = format!(
        "{} `{}` → `{}` (closes a loop)",
        conn.kind.name(),
        s.names.get(e.a).map(String::as_str).unwrap_or("?"),
        s.names.get(e.b).map(String::as_str).unwrap_or("?")
    );
    build(
        sx,
        Spec {
            name: format!(
                "{} (loop {ei})",
                placed_name(plan, paths, s.member_occ[e.b])
            ),
            kind,
            base,
            placed,
            p_base,
            p_placed,
            fb,
            fp,
            angle: None,
            limits: None,
            turn: None,
            connector: Some(ei),
            note,
            labels: [iface_label(design, conn.a), iface_label(design, conn.b)],
        },
    )
}

/// Every joint frame (placing and loop joints) anchored on its part's geometry where an
/// edge or a face of datum's own build matches it (`super::anchor`).
fn anchor_joints<B: GeometryBackend>(
    cx: &mut LowerCx<'_, B>,
    plan: &AssemblyPlan,
    paths: &[OccPath],
) {
    // The model component of each plan component (through the occurrences).
    let mut shape_of: BTreeMap<usize, ShapeId> = BTreeMap::new();
    for (oi, occ) in plan.occurrences.iter().enumerate() {
        let Some(path) = paths.get(oi) else { continue };
        let Some(mc) = cx.builder.model().occurrence(path).map(|o| o.component.0) else {
            continue;
        };
        if let Some(Source::Made(sh) | Source::Reference(sh)) =
            plan.components.get(occ.component).map(|c| &c.source)
        {
            shape_of.entry(mc).or_insert(*sh);
        }
    }
    let val = |cx: &LowerCx<'_, B>, v: [ExprId; 3]| -> [f64; 3] {
        v.map(|id| {
            cx.builder
                .model()
                .arena
                .value(id)
                .map_or(f64::NAN, |q| q.value)
        })
    };
    let mut candidates = BTreeMap::new();
    for list in [false, true] {
        let n = if list {
            cx.builder.model().loop_joints.len()
        } else {
            cx.builder.model().joints.len()
        };
        for k in 0..n {
            let m = cx.builder.model();
            let j = if list {
                &m.loop_joints[k]
            } else {
                &m.joints[k]
            };
            let sides = [
                (j.base.clone(), j.frame_base),
                (j.placed.clone(), j.frame_placed),
            ];
            let kind = j.kind;
            let mut anchors = [None, None];
            for (side, (path, frame)) in sides.into_iter().enumerate() {
                let Some(mc) = cx.builder.model().occurrence(&path).map(|o| o.component.0) else {
                    continue;
                };
                let Some(&sh) = shape_of.get(&mc) else {
                    continue;
                };
                if let std::collections::btree_map::Entry::Vacant(slot) = candidates.entry(sh) {
                    let span = cx
                        .design()
                        .shapes
                        .get(sh.0)
                        .map_or(Span::new(0, 0), |x| x.span);
                    // A part datum cannot describe (an internal / external edge) anchors
                    // nothing: its frames are placed by their numbers.
                    slot.insert(cx.anchor_candidates(sh, span).ok());
                }
                let Some(Some(candidates)) = candidates.get(&sh) else {
                    continue;
                };
                let (o, z) = (val(cx, frame.origin), val(cx, frame.z));
                anchors[side] = candidates.pick(kind, o, z);
            }
            let m = cx.builder.model_mut();
            let j = if list {
                &mut m.loop_joints[k]
            } else {
                &mut m.joints[k]
            };
            j.anchors = anchors;
        }
    }
}

/// A planned occurrence's model path and default pose.
fn at(plan: &AssemblyPlan, paths: &[OccPath], oi: usize) -> Option<(OccPath, Transform)> {
    Some((paths.get(oi)?.clone(), plan.occurrences.get(oi)?.pose))
}

fn member_joint<B: GeometryBackend>(
    sx: &mut Sx<'_, '_, B>,
    plan: &AssemblyPlan,
    paths: &[OccPath],
    s: &Solved,
    m: usize,
    ei: usize,
) -> Result<Joint, Diagnostic> {
    let design = sx.cx.design();
    let e = s.graph.edges[ei];
    let conn = &design.connectors[e.connector];
    let from = if e.a == m { e.b } else { e.a };
    let from_is_a = e.a == from;
    let missing = || internal("a joint's member has no occurrence", conn.span);
    let (base, p_base) = s.member_occ[from]
        .and_then(|oi| at(plan, paths, oi))
        .ok_or_else(missing)?;
    let (placed, p_placed) = s.member_occ[m]
        .and_then(|oi| at(plan, paths, oi))
        .ok_or_else(missing)?;
    let shape = |k: usize| s.graph.parts[k].shape;
    let (i_from, i_to) = if from_is_a {
        (conn.a, conn.b)
    } else {
        (conn.b, conn.a)
    };
    let mut note = format!(
        "{} `{}` → `{}`",
        conn.kind.name(),
        s.names.get(from).map(String::as_str).unwrap_or("?"),
        s.names.get(m).map(String::as_str).unwrap_or("?")
    );
    let located = connector_is_located(design, conn) && conn.kind.ride().is_none();
    let (fb, fp) = if located {
        match (
            iface_frame(sx.cx, i_from, shape(from))?,
            iface_frame(sx.cx, i_to, shape(m))?,
        ) {
            (Some(a), Some(b)) => (a, b),
            _ => (sx.identity()?, sx.identity()?),
        }
    } else {
        match conn.kind {
            ConnectorKind::Bolted { .. }
            | ConnectorKind::BoltedWithWasher { .. }
            | ConnectorKind::FaceMate => (stack(sx, shape(from))?, sx.identity()?),
            ConnectorKind::GearMesh => match gear_cd(sx, e.connector)? {
                Some(cd) => {
                    let zero = sx.c(0.0, Dimension::Length)?;
                    (sx.translation([cd, zero, zero])?, sx.identity()?)
                }
                None => (sx.identity()?, sx.identity()?),
            },
            _ => (sx.identity()?, sx.identity()?),
        }
    };
    if matches!(conn.kind, ConnectorKind::Flexure { .. }) {
        let span = conn.span;
        sx.cx.diagnostics.push(
            Diagnostic::warning(
                "living hinge is frozen at its solved angle and curved translation",
                span,
            )
            .with_code("W0920"),
        );
        let relative = p_base.inverse().compose(&p_placed);
        let fb = sx.constant_frame(&relative)?;
        let fp = sx.identity()?;
        return build(
            sx,
            Spec {
                name: placed_name(plan, paths, s.member_occ[m]),
                kind: JointKind::Rigid,
                base,
                placed,
                p_base,
                p_placed,
                fb,
                fp,
                angle: None,
                limits: None,
                turn: None,
                connector: Some(ei),
                note: "living hinge at its solved pose".into(),
                labels: [iface_label(design, conn.a), iface_label(design, conn.b)],
            },
        );
    }
    // A travel along a curved path (`rail_along`) is no straight slider: no joint kind of the
    // target expresses it (W0941, rigid at its pose).
    let free_kind = if matches!(conn.kind, ConnectorKind::PathRail { .. }) {
        None
    } else {
        joint_kind(conn.intended_free)
    };
    let kind = match free_kind {
        Some(k) => k,
        None => {
            sx.cx.diagnostics.push(
                Diagnostic::warning(
                    format!(
                        "the `{}` connector between `{}` and `{}` leaves a motion free that no \
                         joint kind expresses (free: {}): it is exported as a RIGID joint at its \
                         pose",
                        conn.kind.name(),
                        s.names.get(from).map(String::as_str).unwrap_or("?"),
                        s.names.get(m).map(String::as_str).unwrap_or("?"),
                        conn.intended_free
                            .iter()
                            .map(|d| format!("{d:?}"))
                            .collect::<Vec<_>>()
                            .join(" ")
                    ),
                    conn.span,
                )
                .with_code("W0941"),
            );
            JointKind::Rigid
        }
    };
    // A bayonet's lock is a slot of its own: the joint's turn keeps its expression.
    let angle = match conn.kind {
        ConnectorKind::Bayonet { lock_angle } => {
            let e = sx.cx.slot_expr(&Slot::Connector {
                connector: e.connector,
                field: ConnectorField::LockAngle,
            })?;
            if from_is_a {
                Some((e, lock_angle))
            } else {
                Some((sx.neg(e)?, -lock_angle))
            }
        }
        _ => None,
    };
    // A mechanism joint's declared range, in the joint's orientation.
    let limits = conn
        .kind
        .mech_joint()
        .and_then(|j| design.mech_joints.get(j))
        .and_then(|j| j.range)
        .map(|(lo, hi)| if from_is_a { (lo, hi) } else { (-hi, -lo) });
    // The coordinate datum placed a mechanism joint at, in the joint's orientation.
    let turn = conn
        .kind
        .mech_joint()
        .and_then(|j| s.solved.coords.get(j))
        .and_then(|q| q.first())
        .map(|&q| if from_is_a { q } else { -q });
    if let Some(j) = conn.kind.mech_joint() {
        let at = design.mech_joints.get(j).and_then(|j| j.at);
        if let Some(q) = s.solved.coords.get(j).and_then(|q| q.first()) {
            note.push_str(&format!(
                "; {} coordinate {} at the pose{}",
                design.mech_joints[j].kind.form(),
                q,
                if at.is_some() {
                    " (its driver `at`)"
                } else {
                    ""
                }
            ));
        }
    }
    build(
        sx,
        Spec {
            name: placed_name(plan, paths, s.member_occ[m]),
            kind,
            base,
            placed,
            p_base,
            p_placed,
            fb,
            fp,
            angle,
            limits,
            turn,
            connector: Some(ei),
            note,
            labels: [iface_label(design, i_from), iface_label(design, i_to)],
        },
    )
}

/// The `/`-joined member name of a planned occurrence.
fn placed_name(plan: &AssemblyPlan, _paths: &[OccPath], oi: Option<usize>) -> String {
    oi.and_then(|i| plan.occurrences.get(i))
        .map(|o| o.path.join("/"))
        .unwrap_or_default()
}

fn edge_of(s: &Solved, connector: usize) -> Option<usize> {
    s.graph.edges.iter().position(|e| e.connector == connector)
}

/// A bolted fastener: rigid on the member its head bears on — a legacy bolt on the member
/// whose top is the stack's top (`T(0, 0, h)` of it), a located one on the base side's
/// interface frame (its seat, measured on the clamped part, a constant).
fn fastener_joint<B: GeometryBackend>(
    sx: &mut Sx<'_, '_, B>,
    plan: &AssemblyPlan,
    paths: &[OccPath],
    s: &Solved,
    oi: usize,
    connector: usize,
) -> Result<Option<Joint>, Diagnostic> {
    let design = sx.cx.design();
    let Some(ei) = edge_of(s, connector) else {
        return Ok(None);
    };
    let e = s.graph.edges[ei];
    let conn = &design.connectors[connector];
    let Some((placed, p_placed)) = at(plan, paths, oi) else {
        return Ok(None);
    };
    let (member, fb) = if connector_is_located(design, conn) {
        match iface_frame(sx.cx, conn.a, s.graph.parts[e.a].shape)? {
            Some(f) => (e.a, f),
            None => (e.a, sx.identity()?),
        }
    } else {
        // The head sits on the higher top of the two clamped members (datum's
        // `fastener_pose`): that member's stack top.
        let top = |m: usize| -> f64 {
            let z = s.solved.placement(m).map(|t| t.trans[2]).unwrap_or(0.0);
            let h = datum_core::history::shape_height_slot(design, s.graph.parts[m].shape)
                .and_then(|slot| datum_core::param::slots::slot_value(design, &slot))
                .map(|q| q.value)
                .unwrap_or(0.0);
            z + h
        };
        let m = if top(e.a) > top(e.b) { e.a } else { e.b };
        (m, stack(sx, s.graph.parts[m].shape)?)
    };
    let Some((base, p_base)) = s.member_occ[member].and_then(|i| at(plan, paths, i)) else {
        return Ok(None);
    };
    let fp = sx.identity()?;
    let note = format!(
        "fastener of bolted connector[{ei}] on `{}`",
        s.names.get(member).map(String::as_str).unwrap_or("?")
    );
    build(
        sx,
        Spec {
            name: placed_name(plan, paths, Some(oi)),
            kind: JointKind::Rigid,
            base,
            placed,
            p_base,
            p_placed,
            fb,
            fp,
            angle: None,
            limits: None,
            turn: None,
            connector: None,
            note,
            labels: [
                iface_label(design, if member == e.a { conn.a } else { conn.b }),
                conn.kind.name().to_string(),
            ],
        },
    )
    .map(Some)
}

/// A panel nut: rigid on the panel member — the hole's frame moved `−t` along its `+Z` (the
/// panel thickness, tracked), the nut's top (measured) the joint's travel.
fn nut_joint<B: GeometryBackend>(
    sx: &mut Sx<'_, '_, B>,
    plan: &AssemblyPlan,
    paths: &[OccPath],
    s: &Solved,
    oi: usize,
    connector: usize,
) -> Result<Option<Joint>, Diagnostic> {
    let design = sx.cx.design();
    let Some(ei) = edge_of(s, connector) else {
        return Ok(None);
    };
    let e = s.graph.edges[ei];
    let conn = &design.connectors[connector];
    let Some((placed, p_placed)) = at(plan, paths, oi) else {
        return Ok(None);
    };
    let Some((base, p_base)) = s.member_occ[e.a].and_then(|i| at(plan, paths, i)) else {
        return Ok(None);
    };
    let fb = match iface_frame(sx.cx, conn.a, s.graph.parts[e.a].shape)? {
        Some(hole) => {
            let t = sx.cx.slot_expr(&Slot::Connector {
                connector,
                field: ConnectorField::PanelThickness,
            })?;
            let zero = sx.c(0.0, Dimension::Length)?;
            let down = sx.neg(t)?;
            let shift = sx.translation([zero, zero, down])?;
            sx.compose(&hole, &shift)?
        }
        None => sx.identity()?,
    };
    let fp = sx.identity()?;
    let note = format!(
        "panel nut of panel_mount connector[{ei}] on `{}`",
        s.names.get(e.a).map(String::as_str).unwrap_or("?")
    );
    build(
        sx,
        Spec {
            name: placed_name(plan, paths, Some(oi)),
            kind: JointKind::Rigid,
            base,
            placed,
            p_base,
            p_placed,
            fb,
            fp,
            angle: None,
            limits: None,
            turn: None,
            connector: None,
            note,
            labels: [format!("{}_nut", iface_label(design, conn.a)), "nut".into()],
        },
    )
    .map(Some)
}

/// `W0940` for every loop-closing connector whose loop holds a free motion: the target's
/// joints form a tree, so the loop is not kept closed there.
fn loop_warnings<B: GeometryBackend>(
    sx: &mut Sx<'_, '_, B>,
    s: &Solved,
    kind_of: &BTreeMap<usize, JointKind>,
) -> Vec<usize> {
    let design = sx.cx.design();
    let mut moving_loops = Vec::new();
    for &c in &s.solved.redundant_connectors {
        let Some(ei) = edge_of(s, c) else { continue };
        let e = s.graph.edges[ei];
        // The tree path between the two members: each one's parent chain.
        let chain = |mut m: usize| -> Vec<usize> {
            let mut out = Vec::new();
            for _ in 0..=s.graph.parts.len() {
                let Some(pe) = s.parents.get(m).copied().flatten() else {
                    break;
                };
                out.push(pe);
                let pe = s.graph.edges[pe];
                m = if pe.a == m { pe.b } else { pe.a };
            }
            out
        };
        let (ca, cb) = (chain(e.a), chain(e.b));
        let path: Vec<usize> = ca
            .iter()
            .filter(|x| !cb.contains(x))
            .chain(cb.iter().filter(|x| !ca.contains(x)))
            .copied()
            .collect();
        let moving: Vec<&'static str> = path
            .iter()
            .filter_map(|pe| kind_of.get(pe))
            .filter(|k| **k != JointKind::Rigid)
            .map(|k| k.name())
            .collect();
        let own =
            joint_kind(design.connectors[c].intended_free).is_some_and(|k| k != JointKind::Rigid);
        if moving.is_empty() && !own {
            continue;
        }
        moving_loops.push(c);
        let conn = &design.connectors[c];
        sx.cx.diagnostics.push(
            Diagnostic::warning(
                format!(
                    "the `{}` connector between `{}` and `{}` closes a loop that moves ({}): it \
                     places no part — the target's placing joints form a tree — and is exported \
                     as a LOOP joint at its solved pose; a target that does not solve loops \
                     opens the loop when it moves",
                    conn.kind.name(),
                    s.names.get(e.a).map(String::as_str).unwrap_or("?"),
                    s.names.get(e.b).map(String::as_str).unwrap_or("?"),
                    if moving.is_empty() {
                        "the connector's own freedom".to_string()
                    } else {
                        format!(
                            "{} joint{}",
                            moving.join(", "),
                            if moving.len() == 1 { "" } else { "s" }
                        )
                    }
                ),
                conn.span,
            )
            .with_code("W0940"),
        );
    }
    moving_loops
}

/// One re-run of the deliverable with one parameter moved: its name, its moved value and
/// datum's plan there (solved poses).
#[derive(Clone, Debug)]
pub struct MovedPlan {
    pub param: String,
    pub value: Quantity,
    pub plan: AssemblyPlan,
}

fn close(a: f64, b: f64) -> bool {
    let d = (a - b).abs();
    d <= 1e-9 || d <= datum_core::param::check::REL_TOL * a.abs().max(b.abs())
}

fn same_pose(a: &Transform, b: &Transform) -> bool {
    a.rot
        .iter()
        .flatten()
        .zip(b.rot.iter().flatten())
        .chain(a.trans.iter().zip(b.trans.iter()))
        .all(|(x, y)| close(*x, *y))
}

/// THE POSE CHECK (see the module docs): at the default point every occurrence's joint pose
/// must be datum's solved pose (else an internal error); at every moved point, each one that
/// differs from datum's re-solved pose is `W0920` — with a fixed number naming the
/// parameters — never a silently stale pose.
pub fn check_poses<B: GeometryBackend>(
    cx: &mut LowerCx<'_, B>,
    plan: &AssemblyPlan,
    paths: &[OccPath],
    moved: &[MovedPlan],
) -> Result<(), Vec<Diagnostic>> {
    if plan.single {
        return Ok(());
    }
    let model = cx.builder.model();
    let default = model.default_point();
    let ev = model.evaluate(&default);
    if !ev.issues.is_empty() {
        let l: Vec<String> = ev
            .issues
            .iter()
            .map(|i| format!("{}: {}", i.site, i.error))
            .collect();
        return Err(vec![internal(
            format!("the joints do not evaluate: {}", l.join("; ")),
            Span::new(0, 0),
        )]);
    }
    let poses: BTreeMap<_, _> = ev.poses.iter().map(|p| (&p.path, p)).collect();
    for (oi, occ) in plan.occurrences.iter().enumerate() {
        let got = paths.get(oi).and_then(|p| poses.get(p).copied());
        if !got.is_some_and(|g| same_pose(&g.pose, &occ.pose)) {
            return Err(vec![internal(
                format!(
                    "the joint pose of `{}` is not datum's solved pose at the default point ({:?} vs {:?})",
                    occ.path.join("/"),
                    got.map(|g| g.pose),
                    occ.pose
                ),
                Span::new(0, 0),
            )]);
        }
    }
    let mut follows_not: Vec<Vec<String>> = vec![Vec::new(); plan.occurrences.len()];
    for mp in moved {
        let same_structure = mp.plan.occurrences.len() == plan.occurrences.len()
            && mp
                .plan
                .occurrences
                .iter()
                .zip(&plan.occurrences)
                .all(|(a, b)| a.path == b.path && a.placed == b.placed);
        if !same_structure && !mp.plan.occurrences.is_empty() {
            // Another structure: the parameter is structural (reported as such).
            continue;
        }
        let free = matches!(
            model.param(&mp.param).map(|p| p.role),
            Some(crate::model::ParamRole::Free { .. })
        );
        let ev = free.then(|| {
            let mut point = default.clone();
            point.insert(mp.param.clone(), mp.value);
            model.evaluate(&point)
        });
        let poses = ev.as_ref().filter(|e| e.is_valid()).map(|e| {
            e.poses
                .iter()
                .map(|p| (&p.path, p))
                .collect::<BTreeMap<_, _>>()
        });
        for (oi, occ) in plan.occurrences.iter().enumerate() {
            let datum = mp.plan.occurrences.get(oi).map(|o| o.pose);
            let ok = match (&poses, datum) {
                (Some(poses), Some(d)) => paths
                    .get(oi)
                    .and_then(|p| poses.get(p))
                    .is_some_and(|g| same_pose(&g.pose, &d)),
                // Datum could not plan the moved run, or the model does not hold there: a
                // pose that moved in datum (every pose, without a plan) cannot be confirmed.
                _ => datum.is_some_and(|d| same_pose(&d, &occ.pose)),
            };
            if !ok && !follows_not[oi].contains(&mp.param) {
                follows_not[oi].push(mp.param.clone());
            }
        }
    }
    let design = cx.design();
    for (oi, params) in follows_not.iter().enumerate() {
        if params.is_empty() {
            continue;
        }
        let occ = &plan.occurrences[oi];
        let full = occ.path.join("/");
        let names: Vec<String> = params.iter().map(|n| format!("`{n}`")).collect();
        let span = match occ.placed {
            Placed::Member(_) | Placed::Nut(_) => match plan.components[occ.component].source {
                Source::Made(s) | Source::Reference(s) | Source::LeafHost(s) => {
                    design.shapes.get(s.0).map(|s| s.span)
                }
                Source::Purchased(p) => design.standard_parts.get(p).map(|p| p.span),
                Source::DeformedElement(ref p) => {
                    design.spring_sites.get(p.site().0).map(|s| s.span)
                }
            },
            Placed::Fastener(c) => design.connectors.get(c).map(|c| c.span),
            Placed::Spring(s) => design.spring_sites.get(s.0).map(|s| s.span),
        }
        .unwrap_or(Span::new(0, 0));
        let base = paths.get(oi).and_then(|p| {
            cx.builder
                .model()
                .joints
                .iter()
                .find(|j| j.placed == *p)
                .and_then(|j| {
                    crate::model::walk_occurrences(
                        cx.builder.model(),
                        crate::model::MAX_OCCURRENCES,
                    )
                    .into_iter()
                    .find(|(q, _, _)| *q == j.base)
                    .map(|(_, n, _)| n)
                })
        });
        cx.diagnostics.push(
            Diagnostic::warning(
                format!(
                    "the pose of `{full}` depends on parameter{} {} but its joint does not \
                     follow {} (a frame or a motion of it is computed or measured, not an \
                     expression): it is exported at its solved pose at export{} — a change of {} \
                     does not move it like datum: re-export",
                    if names.len() == 1 { "" } else { "s" },
                    names.join(", "),
                    if names.len() == 1 { "it" } else { "them" },
                    match &base {
                        Some(b) => format!(" relative to `{b}`"),
                        None => String::new(),
                    },
                    if names.len() == 1 { "it" } else { "them" }
                ),
                span,
            )
            .with_code("W0920"),
        );
        let d: Vec<&str> = params.iter().map(String::as_str).collect();
        cx.builder.fixed(
            &format!("occurrence {full}"),
            &d,
            "a solved assembly pose its joint does not follow (held at export)",
        );
    }
    Ok(())
}

/// The MOTION checks (`docs/targets/JOINTS.md` §6): for every re-plan in `motions`, the
/// motion values of the DRIVING joints (a placing joint whose connector is a mechanism joint
/// with its `at`: datum's driver) that reach it from the exported pose, and datum's solved
/// pose of every occurrence there. A re-plan of another structure is an error: the check
/// cannot be stated.
pub fn motion_checks<B: GeometryBackend>(
    cx: &mut LowerCx<'_, B>,
    plan: &AssemblyPlan,
    paths: &[OccPath],
    motions: &[MovedPlan],
) -> Result<(), Vec<Diagnostic>> {
    if plan.single || motions.is_empty() {
        return Ok(());
    }
    let design = cx.design();
    let graph = build_graph_for(design, plan.root);
    let model = cx.builder.model();
    let val = |id: ExprId| model.arena.value(id).map_or(f64::NAN, |q| q.value);
    let frame = |f: &MateFrame| {
        crate::model::frame_transform(f.origin.map(val), f.z.map(val), f.x.map(val))
    };
    let mut checks = Vec::new();
    for mp in motions {
        let same = mp.plan.occurrences.len() == plan.occurrences.len()
            && mp
                .plan
                .occurrences
                .iter()
                .zip(&plan.occurrences)
                .all(|(a, b)| a.path == b.path && a.placed == b.placed);
        if !same {
            return Err(vec![Diagnostic::error(
                format!(
                    "the motion check at `{} = {}` cannot be stated: datum's plan there is another \
                     structure (or fails) — pick a value inside the mechanism's range",
                    mp.param,
                    datum_core::ir::format_quantity(&mp.value)
                ),
                Span::new(0, 0),
            )
            .with_code("E0927")]);
        }
        let pose_of = |p: &OccPath| {
            paths
                .iter()
                .position(|q| q == p)
                .and_then(|oi| mp.plan.occurrences.get(oi))
                .map(|o| o.pose)
        };
        let mut drives = Vec::new();
        // The driving joint may close a loop (the Verschalung's yoke slide with its `at`, once
        // the split head made another leg's slide the yoke's placing joint, 2026-12-04): a
        // loop joint drives the same way.
        for j in model.joints.iter().chain(&model.loop_joints) {
            let driven = j
                .connector
                .and_then(|ei| graph.edges.get(ei))
                .and_then(|e| design.connectors.get(e.connector))
                .and_then(|c| c.kind.mech_joint())
                .and_then(|m| design.mech_joints.get(m))
                .is_some_and(|m| m.at.is_some());
            if !driven {
                continue;
            }
            let (Ok(fb), Ok(fp), Some(pb), Some(pp)) = (
                frame(&j.frame_base),
                frame(&j.frame_placed),
                pose_of(&j.base),
                pose_of(&j.placed),
            ) else {
                continue;
            };
            let k = fb
                .inverse()
                .compose(&pb.inverse())
                .compose(&pp)
                .compose(&fp);
            let a = crate::model::axis_unit(j.kind.axis());
            let delta = match j.kind {
                JointKind::Slider { .. } | JointKind::Cylindrical { .. } => {
                    k.trans[0] * a[0] + k.trans[1] * a[1] + k.trans[2] * a[2] - val(j.offset)
                }
                JointKind::Revolute { .. } => {
                    let u = match j.kind.axis() {
                        Axis::X => [0.0, 1.0, 0.0],
                        Axis::Y => [0.0, 0.0, 1.0],
                        Axis::Z => [1.0, 0.0, 0.0],
                    };
                    let v = [
                        a[1] * u[2] - a[2] * u[1],
                        a[2] * u[0] - a[0] * u[2],
                        a[0] * u[1] - a[1] * u[0],
                    ];
                    let ku = k.apply_dir(u);
                    let th = (ku[0] * v[0] + ku[1] * v[1] + ku[2] * v[2])
                        .atan2(ku[0] * u[0] + ku[1] * u[1] + ku[2] * u[2]);
                    let d = th - val(j.angle);
                    (d + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU)
                        - std::f64::consts::PI
                }
                _ => continue,
            };
            if delta.abs() > 1e-12 {
                drives.push((j.name.clone(), delta));
            }
        }
        let poses = paths
            .iter()
            .zip(&mp.plan.occurrences)
            .map(|(p, o)| (p.clone(), o.pose))
            .collect();
        checks.push(crate::model::MotionCheck {
            param: mp.param.clone(),
            value: mp.value,
            drives,
            poses,
        });
    }
    for c in checks {
        cx.builder.motion(c);
    }
    Ok(())
}
