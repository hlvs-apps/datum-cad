//! FOLDS: fewer, larger Fusion features for what no parameter moves.
//!
//! datum builds a placed primitive as the primitive at its origin and then one move per
//! `move` / `rotate` of the source (a box, a translation, a turn about Z, another
//! translation …). When none of those numbers follows a parameter the writer emits the
//! primitive ONCE at its final pose, and a run of moves of the same bodies as ONE move:
//!
//! - a `box` / `cylinder` whose moves keep its axis vertical (a turn about Z, a half turn
//!   about a horizontal axis) becomes one sketch at its final footprint and one extrude
//!   from its final bottom ([`Plan::placed`]);
//! - a frozen body is built directly at its final pose (its exact B-rep turned and moved
//!   as it is read, [`Plan::frozen`]);
//! - any other run of constant moves of the same bodies is one free move by the composed
//!   transform ([`Plan::merged`]).
//!
//! A move is absorbed only across features that touch none of its bodies (the timeline's
//! order between independent bodies does not change their geometry), and only while every
//! number of it is a constant: anything a parameter drives stays the feature it was.

use std::collections::{BTreeMap, BTreeSet};

use crate::model::*;

/// A rigid motion `p ↦ r p + t` (mm), row-major.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Rigid {
    pub r: [[f64; 3]; 3],
    pub t: [f64; 3],
}

impl Rigid {
    pub const ID: Rigid = Rigid {
        r: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
        t: [0.0; 3],
    };

    /// `self` after `first`: `p ↦ self(first(p))`.
    pub fn after(&self, first: &Rigid) -> Rigid {
        let mut r = [[0.0; 3]; 3];
        for (i, row) in r.iter_mut().enumerate() {
            for (j, v) in row.iter_mut().enumerate() {
                *v = (0..3).map(|k| self.r[i][k] * first.r[k][j]).sum();
            }
        }
        Rigid {
            r,
            t: self.apply(first.t),
        }
    }

    pub fn apply(&self, p: [f64; 3]) -> [f64; 3] {
        let mut o = self.t;
        for (i, v) in o.iter_mut().enumerate() {
            *v += (0..3).map(|k| self.r[i][k] * p[k]).sum::<f64>();
        }
        o
    }

    /// Whether it keeps the Z axis vertical (`+Z ↦ ±Z`).
    pub fn vertical(&self) -> bool {
        self.r[2][2].abs() > 1.0 - 1e-12 && self.r[0][2].abs() < 1e-12 && self.r[1][2].abs() < 1e-12
    }

    /// A turn by `angle` (rad) about the unit `axis` through the origin.
    pub fn rotation(axis: [f64; 3], angle: f64) -> Rigid {
        let n = (axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]).sqrt();
        let k = [axis[0] / n, axis[1] / n, axis[2] / n];
        let (s, c) = angle.sin_cos();
        let mut r = [[0.0; 3]; 3];
        for (i, row) in r.iter_mut().enumerate() {
            for (j, v) in row.iter_mut().enumerate() {
                let id = if i == j { 1.0 } else { 0.0 };
                *v = c * id + (1.0 - c) * k[i] * k[j];
            }
        }
        r[0][1] -= s * k[2];
        r[0][2] += s * k[1];
        r[1][0] += s * k[2];
        r[1][2] -= s * k[0];
        r[2][0] -= s * k[1];
        r[2][1] += s * k[0];
        // Exact quarter turns: round-off below 1e-15 is a zero.
        for row in &mut r {
            for v in row.iter_mut() {
                if v.abs() < 1e-15 {
                    *v = 0.0;
                }
            }
        }
        Rigid { r, t: [0.0; 3] }
    }
}

/// What the writer folds in one component (feature indices).
#[derive(Debug, Default)]
pub(super) struct Plan {
    /// A primitive built at its final pose: the composed motion of the moves it absorbed.
    pub placed: BTreeMap<usize, Rigid>,
    /// A frozen body built at its final pose.
    pub frozen: BTreeMap<usize, Rigid>,
    /// The FIRST move of a run of moves of the same bodies, emitted as one move by the
    /// composed motion.
    pub merged: BTreeMap<usize, Rigid>,
    /// Moves absorbed into a feature before them (emit nothing).
    pub skip: BTreeSet<usize>,
}

/// Every body slot a feature reads or writes (`None`: it may touch any — a feature pattern).
fn touches(kind: &FeatureKind) -> Option<Vec<BodyId>> {
    Some(match kind {
        FeatureKind::Sketch(_) => Vec::new(),
        FeatureKind::SurfacePatch { body, .. }
        | FeatureKind::Primitive { body, .. }
        | FeatureKind::Fillet { body, .. }
        | FeatureKind::Chamfer { body, .. }
        | FeatureKind::Shell { body, .. }
        | FeatureKind::Mirror { body, .. } => vec![*body],
        FeatureKind::Frozen(f) => vec![f.body],
        FeatureKind::Hole(h) => vec![h.body],
        // A thread finds its face among every body: it may touch any.
        FeatureKind::Thread(_) => return None,
        FeatureKind::Extrude { op, .. }
        | FeatureKind::Revolve { op, .. }
        | FeatureKind::Sweep { op, .. }
        | FeatureKind::Loft { op, .. } => vec![op.body()],
        FeatureKind::Stitch { sheets, body } => sheets.iter().copied().chain([*body]).collect(),
        FeatureKind::Thicken { sheet, body, .. } => vec![*sheet, *body],
        FeatureKind::Combine { target, tools, .. } => {
            tools.iter().copied().chain([*target]).collect()
        }
        FeatureKind::Move { bodies, .. } => bodies.clone(),
        FeatureKind::Pattern {
            of: PatternOf::Bodies(b),
            ..
        } => vec![*b],
        FeatureKind::Pattern { .. } => return None,
    })
}

/// The folds of component `comp`. `motion` is a constant move's rigid motion (`None`: a
/// parameter drives it, or it is no move); `constant` whether a primitive's own sizes are.
pub(super) fn plan(
    comp: &Component,
    motion: &dyn Fn(&Motion) -> Option<Rigid>,
    constant: &dyn Fn(&Primitive) -> bool,
) -> Plan {
    let mut p = Plan::default();
    let feats = &comp.features;
    // The constant moves after feature `i` of exactly `bodies`, across features that touch
    // none of them: their indices and composed motion.
    let run = |i: usize, bodies: &[BodyId], skip: &BTreeSet<usize>| -> (Vec<usize>, Rigid) {
        let mut taken = Vec::new();
        let mut m = Rigid::ID;
        for (j, f) in feats.iter().enumerate().skip(i + 1) {
            if skip.contains(&j) {
                continue;
            }
            if let FeatureKind::Move {
                bodies: b,
                motion: mo,
            } = &f.kind
            {
                if b.as_slice() == bodies {
                    match motion(mo) {
                        Some(r) => {
                            m = r.after(&m);
                            taken.push(j);
                            continue;
                        }
                        None => break,
                    }
                }
            }
            match touches(&f.kind) {
                Some(t) if !t.iter().any(|b| bodies.contains(b)) => {}
                _ => break,
            }
        }
        (taken, m)
    };
    for (i, f) in feats.iter().enumerate() {
        if p.skip.contains(&i) {
            continue;
        }
        match &f.kind {
            FeatureKind::Primitive { shape, body }
                if matches!(shape, Primitive::Box { .. } | Primitive::Cylinder { .. })
                    && constant(shape) =>
            {
                let (taken, m) = run(i, &[*body], &p.skip);
                if !taken.is_empty() && m.vertical() {
                    p.skip.extend(taken);
                    p.placed.insert(i, m);
                }
            }
            FeatureKind::Frozen(fz) => {
                let (taken, m) = run(i, &[fz.body], &p.skip);
                if !taken.is_empty() {
                    p.skip.extend(taken);
                    p.frozen.insert(i, m);
                }
            }
            FeatureKind::Move { bodies, motion: mo } if motion(mo).is_some() => {
                let (taken, m) = run(i, bodies, &p.skip);
                if !taken.is_empty() {
                    let first = motion(mo).unwrap_or(Rigid::ID);
                    p.skip.extend(taken);
                    p.merged.insert(i, m.after(&first));
                }
            }
            _ => {}
        }
    }
    p
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: [f64; 3], b: [f64; 3]) -> bool {
        (0..3).all(|i| (a[i] - b[i]).abs() < 1e-12)
    }

    #[test]
    fn composed_motions_apply_in_order() {
        let tr = |t: [f64; 3]| Rigid { t, ..Rigid::ID };
        let turn = Rigid::rotation([0.0, 0.0, 1.0], std::f64::consts::FRAC_PI_2);
        // move by (1, 0, 0), then turn a quarter about Z: (0, 0, 0) ↦ (0, 1, 0)
        let m = turn.after(&tr([1.0, 0.0, 0.0]));
        assert!(close(m.apply([0.0; 3]), [0.0, 1.0, 0.0]));
        assert!(m.vertical());
        let flip = Rigid::rotation([1.0, 0.0, 0.0], std::f64::consts::PI);
        assert!(flip.vertical());
        assert!(close(flip.apply([0.0, 0.0, 1.0]), [0.0, 0.0, -1.0]));
        assert!(!Rigid::rotation([1.0, 0.0, 0.0], 0.3).vertical());
    }
}
