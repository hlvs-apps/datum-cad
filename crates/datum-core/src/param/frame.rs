//! The TRACKED mate frame of a located interface (parametric export, Phase 6).
//!
//! `provide(face, sig, locator)` reads its frame from the locator's construction history
//! ([`crate::history::construction_frame`]): the identity carried through every `move` /
//! `rotate` on the way to the locator's primitive. That walk is a builtin's own computation,
//! so its twelve numbers used to be bound UNTRACKED. [`frame_sources`] replays the SAME walk
//! on the tracked numbers of those `move` / `rotate` slots — [`Transform::compose`] and
//! [`Transform::rotation`] operation for operation, in their order — so each result's
//! expression reproduces the stored frame number BIT FOR BIT at the recorded point (the
//! caller binds it only then; anything else stays untracked, exactly as before).
//!
//! Only exact identities are folded (they hold at every parameter point, not just the
//! recorded one): `x · 1 = x`, `x + 0 = x`, `0 + x = x`, `x · 0 = 0` (every IR number is
//! finite). Everything else is a node built by [`ParamState::combine`], which re-checks its
//! value against the evaluator's float operation.
//!
//! [`Transform::compose`]: crate::assembly::Transform::compose
//! [`Transform::rotation`]: crate::assembly::Transform::rotation

use super::slots::{ShapeField, Slot};
use super::{ExprId, Op, ParamState, Sym};
use crate::ir::{Design, ShapeId, ShapeKind};
use crate::units::{Dimension, Quantity};

/// A number with its tracking.
type Num = (Quantity, Sym<ExprId>);

fn konst(v: f64, dim: Dimension) -> Num {
    (Quantity::new(v, dim), Sym::Const)
}

fn is_const(n: &Num, v: f64) -> bool {
    n.1 == Sym::Const && n.0.value == v
}

/// A constant scalar `1` (a ratio or a count): multiplying by it keeps the other operand,
/// value AND dimension (a scalar keeps a dimensioned operand's; two scalars are one group).
fn is_unit(n: &Num) -> bool {
    is_const(n, 1.0) && n.0.dim.is_scalar_like()
}

/// The tracked arithmetic of one frame walk.
struct Calc<'s> {
    st: &'s mut ParamState,
}

impl Calc<'_> {
    fn add(&mut self, a: Num, b: Num) -> Option<Num> {
        // A folded result is the OTHER OPERAND itself: its quantity keeps the dimension its
        // expression node records (a combine re-checks that).
        let q = a.0.checked_add(b.0).ok()?;
        if is_const(&b, 0.0) && q.value.to_bits() == a.0.value.to_bits() {
            return Some(a);
        }
        if is_const(&a, 0.0) && q.value.to_bits() == b.0.value.to_bits() {
            return Some(b);
        }
        Some((q, self.st.combine(Op::Add, &[a, b], q)))
    }

    fn sub(&mut self, a: Num, b: Num) -> Option<Num> {
        let q = a.0.checked_sub(b.0).ok()?;
        if is_const(&b, 0.0) && q.value.to_bits() == a.0.value.to_bits() {
            return Some(a);
        }
        Some((q, self.st.combine(Op::Sub, &[a, b], q)))
    }

    fn mul(&mut self, a: Num, b: Num) -> Option<Num> {
        let q = a.0.checked_mul(b.0).ok()?;
        if is_unit(&a) && q.value.to_bits() == b.0.value.to_bits() {
            return Some(b);
        }
        if is_unit(&b) && q.value.to_bits() == a.0.value.to_bits() {
            return Some(a);
        }
        if is_const(&a, 0.0) || is_const(&b, 0.0) {
            return Some((q, Sym::Const));
        }
        Some((q, self.st.combine(Op::Mul, &[a, b], q)))
    }

    fn div(&mut self, a: Num, b: Num) -> Option<Num> {
        let q = a.0.checked_div(b.0).ok()?;
        if is_unit(&b) && q.value.to_bits() == a.0.value.to_bits() {
            return Some(a);
        }
        Some((q, self.st.combine(Op::Div, &[a, b], q)))
    }

    fn call(&mut self, f: super::Func, a: Num) -> Option<Num> {
        let q = match crate::units::math_builtin(f.builtin_name(), &[a.0])? {
            Ok(q) => q,
            Err(_) => return None,
        };
        Some((q, self.st.combine(Op::Call(f), &[a], q)))
    }
}

/// A tracked rigid transform (row-major rotation, translation in mm).
#[derive(Clone, Copy)]
struct Tf {
    rot: [[Num; 3]; 3],
    trans: [Num; 3],
}

impl Tf {
    fn identity() -> Tf {
        let d =
            |r: usize, c: usize| konst(if r == c { 1.0 } else { 0.0 }, Dimension::Dimensionless);
        Tf {
            rot: [
                [d(0, 0), d(0, 1), d(0, 2)],
                [d(1, 0), d(1, 1), d(1, 2)],
                [d(2, 0), d(2, 1), d(2, 2)],
            ],
            trans: [konst(0.0, Dimension::Length); 3],
        }
    }
}

/// `a ∘ b` exactly as [`crate::assembly::Transform::compose`] computes it.
fn compose(c: &mut Calc<'_>, a: &Tf, b: &Tf) -> Option<Tf> {
    let mut out = *a;
    for r in 0..3 {
        for col in 0..3 {
            let mut sum = konst(0.0, Dimension::Dimensionless);
            for k in 0..3 {
                let p = c.mul(a.rot[r][k], b.rot[k][col])?;
                sum = c.add(sum, p)?;
            }
            out.rot[r][col] = sum;
        }
    }
    for r in 0..3 {
        let mut sum = a.trans[r];
        for k in 0..3 {
            let p = c.mul(a.rot[r][k], b.trans[k])?;
            sum = c.add(sum, p)?;
        }
        out.trans[r] = sum;
    }
    Some(out)
}

/// [`crate::assembly::Transform::rotation`] on tracked numbers (`None` where it is `None`).
fn rotation(c: &mut Calc<'_>, ax: Num, ay: Num, az: Num, angle: Num) -> Option<Tf> {
    let xx = c.mul(ax, ax)?;
    let yy = c.mul(ay, ay)?;
    let zz = c.mul(az, az)?;
    let s2 = c.add(xx, yy)?;
    let s3 = c.add(s2, zz)?;
    let n = c.call(super::Func::Sqrt, s3)?;
    if !(n.0.value.is_finite() && n.0.value > 1e-12 && angle.0.value.is_finite()) {
        return None;
    }
    let x = c.div(ax, n)?;
    let y = c.div(ay, n)?;
    let z = c.div(az, n)?;
    let s = c.call(super::Func::Sin, angle)?;
    let co = c.call(super::Func::Cos, angle)?;
    let t = c.sub(konst(1.0, Dimension::Dimensionless), co)?;
    // c + x * x * t, x * y * t - z * s, x * z * t + y * s, … — the same expression
    // trees (left to right) as `Transform::rotation`.
    let prod3 = |c: &mut Calc<'_>, a: Num, b: Num, t: Num| -> Option<Num> {
        let ab = c.mul(a, b)?;
        c.mul(ab, t)
    };
    let r00 = {
        let p = prod3(c, x, x, t)?;
        c.add(co, p)?
    };
    let r01 = {
        let p = prod3(c, x, y, t)?;
        let q = c.mul(z, s)?;
        c.sub(p, q)?
    };
    let r02 = {
        let p = prod3(c, x, z, t)?;
        let q = c.mul(y, s)?;
        c.add(p, q)?
    };
    let r10 = {
        let p = prod3(c, y, x, t)?;
        let q = c.mul(z, s)?;
        c.add(p, q)?
    };
    let r11 = {
        let p = prod3(c, y, y, t)?;
        c.add(co, p)?
    };
    let r12 = {
        let p = prod3(c, y, z, t)?;
        let q = c.mul(x, s)?;
        c.sub(p, q)?
    };
    let r20 = {
        let p = prod3(c, z, x, t)?;
        let q = c.mul(y, s)?;
        c.sub(p, q)?
    };
    let r21 = {
        let p = prod3(c, z, y, t)?;
        let q = c.mul(x, s)?;
        c.add(p, q)?
    };
    let r22 = {
        let p = prod3(c, z, z, t)?;
        c.add(co, p)?
    };
    Some(Tf {
        rot: [[r00, r01, r02], [r10, r11, r12], [r20, r21, r22]],
        trans: [konst(0.0, Dimension::Length); 3],
    })
}

/// The stored number of `shape`'s `field` with its binding (untracked when unbound).
fn slot_num(st: &ParamState, shape: ShapeId, field: ShapeField, q: Quantity) -> Num {
    let sym = st
        .sym_of(&Slot::Shape { shape, field })
        .unwrap_or(Sym::Untracked);
    (q, sym)
}

/// The twelve numbers of `locator`'s construction frame — origin `x y z`, then the rotation
/// row by row, the order [`crate::param::slots`] visits a frame in — each with its tracking:
/// the walk of [`crate::history::construction_frame`] replayed on the tracked `move` /
/// `rotate` numbers. `None` when the walk does not give a frame (the caller then binds the
/// frame untracked, as the builtin's own derivation). The caller still compares every number
/// with the stored frame bit for bit before binding it.
pub(crate) fn frame_sources(
    st: &mut ParamState,
    design: &Design,
    locator: ShapeId,
) -> Option<[Num; 12]> {
    let mut acc = Tf::identity();
    let mut cur = locator;
    let mut guard = design.shapes.len() + 1;
    loop {
        if guard == 0 {
            return None;
        }
        guard -= 1;
        let s = design.shapes.get(cur.0)?;
        match &s.kind {
            ShapeKind::Translate { dx, dy, dz } => {
                let mut t = Tf::identity();
                t.trans = [
                    slot_num(st, cur, ShapeField::Dx, *dx),
                    slot_num(st, cur, ShapeField::Dy, *dy),
                    slot_num(st, cur, ShapeField::Dz, *dz),
                ];
                acc = compose(&mut Calc { st: &mut *st }, &acc, &t)?;
            }
            ShapeKind::Rotate {
                ax, ay, az, angle, ..
            } => {
                let nums = [
                    slot_num(st, cur, ShapeField::Ax, *ax),
                    slot_num(st, cur, ShapeField::Ay, *ay),
                    slot_num(st, cur, ShapeField::Az, *az),
                    slot_num(st, cur, ShapeField::Angle, *angle),
                ];
                let mut c = Calc { st: &mut *st };
                let r = rotation(&mut c, nums[0], nums[1], nums[2], nums[3])?;
                acc = compose(&mut c, &acc, &r)?;
            }
            ShapeKind::Union
            | ShapeKind::LinearPattern { .. }
            | ShapeKind::CircularPattern { .. }
            | ShapeKind::ImportedAssembly { .. }
            | ShapeKind::Mirror { .. } => return None,
            ShapeKind::Axis
            | ShapeKind::Cylinder { .. }
            | ShapeKind::Cone { .. }
            | ShapeKind::Box { .. }
            | ShapeKind::Revolve { .. }
            | ShapeKind::SurfacePatch { .. }
            | ShapeKind::Sphere { .. }
            | ShapeKind::RevolveProfile { .. }
            | ShapeKind::Extrude { .. }
            | ShapeKind::Sweep { .. }
            | ShapeKind::SweepSections { .. }
            | ShapeKind::Loft { .. }
            | ShapeKind::Stitch
            | ShapeKind::Thicken { .. }
            | ShapeKind::TrimSurface { .. }
            | ShapeKind::PlacedLoft { .. }
            | ShapeKind::Gear { .. }
            | ShapeKind::ImportedSolid { .. }
            | ShapeKind::Opaque => break,
            _ => {}
        }
        match s.inputs.first() {
            Some(&next) => cur = next,
            None => break,
        }
    }
    let t = acc.trans;
    let r = acc.rot;
    Some([
        t[0], t[1], t[2], r[0][0], r[0][1], r[0][2], r[1][0], r[1][1], r[1][2], r[2][0], r[2][1],
        r[2][2],
    ])
}
