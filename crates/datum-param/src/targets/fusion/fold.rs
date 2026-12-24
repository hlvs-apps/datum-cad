//! FOLDS: fewer, larger Fusion features.
//!
//! datum builds a placed body at its origin and then one move per `move` / `rotate` of the
//! source (a box, a translation, a turn about Z, another translation …). Every item of a
//! Fusion timeline makes every later change slower (FUSION.md §13.7), so the writer builds a
//! body where it ends up:
//!
//! - a run of moves is one constant turn and then one offset, each component of it a constant
//!   plus expressions ([`Placed`]) — a move by a parameter included, a turn by one not;
//! - a constant `box` / `cylinder` whose moves are constant and keep its axis vertical becomes
//!   one sketch at its final footprint and one extrude ([`Plan::placed`]);
//! - any other `box` / `cylinder`, a new extrude or a new revolve takes the offset into its
//!   sketch's coordinates and its start ([`Plan::seated`]), on another coordinate plane when
//!   the turn takes its plane to one;
//! - a frozen body is built directly at its final pose (its exact B-rep turned and moved
//!   as it is read, [`Plan::frozen`]);
//! - what is left of a run is one move, or a turn and a translation ([`Plan::merged`]);
//! - constant upright `box` / `cylinder` tools of one join or cut that share their height range
//!   and whose footprints lie apart are one sketch and one extrude ([`Plan::prisms`]);
//! - a chain of joins (or of cuts) of one body is one combine with every tool, at the last
//!   one's place ([`Plan::tools`]). Not of intersections: with several tools Fusion keeps
//!   what lies in ANY of them.
//!
//! A move is absorbed only across features that touch none of its bodies (the timeline's
//! order between independent bodies does not change their geometry), and only when that
//! leaves fewer features. Everything a parameter drives still follows it.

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

/// A length (mm): a constant plus multiples of expressions.
#[derive(Clone, Debug, Default, PartialEq)]
pub(super) struct Sum {
    pub c: f64,
    pub terms: Vec<(f64, ExprId)>,
}

impl Sum {
    pub fn constant(c: f64) -> Sum {
        Sum {
            c,
            terms: Vec::new(),
        }
    }

    pub fn of(id: ExprId) -> Sum {
        Sum {
            c: 0.0,
            terms: vec![(1.0, id)],
        }
    }

    /// `self += k · o`.
    pub fn add(&mut self, k: f64, o: &Sum) {
        self.c += k * o.c;
        for &(q, id) in &o.terms {
            match self.terms.iter_mut().find(|(_, i)| *i == id) {
                Some((c, _)) => *c += k * q,
                None => self.terms.push((k * q, id)),
            }
        }
        self.terms.retain(|(c, _)| *c != 0.0);
    }

    /// Its value when no parameter moves it.
    pub fn fixed(&self) -> Option<f64> {
        self.terms.is_empty().then_some(self.c)
    }

    /// A zero no parameter moves (a constant sum's round-off is one).
    pub fn is_zero(&self) -> bool {
        self.terms.is_empty() && self.c.abs() < 1e-12
    }
}

/// A turn's entry without its round-off: a factor `0.9999999999999999` is 1.
fn whole(v: f64) -> f64 {
    let q = v.round();
    if (v - q).abs() < 1e-12 {
        q
    } else {
        v
    }
}

/// `p ↦ r p + t`: a constant turn, then an offset a parameter may drive.
#[derive(Clone, Debug, PartialEq)]
pub(super) struct Placed {
    pub r: [[f64; 3]; 3],
    pub t: [Sum; 3],
}

impl From<Rigid> for Placed {
    fn from(m: Rigid) -> Placed {
        Placed {
            r: m.r,
            t: m.t.map(Sum::constant),
        }
    }
}

impl Placed {
    /// `self` after `first`.
    pub fn after(&self, first: &Placed) -> Placed {
        let m = self.split().0.after(&first.split().0);
        let mut t = m.t.map(Sum::constant);
        for (i, s) in t.iter_mut().enumerate() {
            s.terms.clone_from(&self.t[i].terms);
            for (k, o) in first.t.iter().enumerate() {
                // (round-off of a turn is no dependence)
                if self.r[i][k].abs() > 1e-13 {
                    let only = Sum {
                        c: 0.0,
                        terms: o.terms.clone(),
                    };
                    s.add(whole(self.r[i][k]), &only);
                }
            }
        }
        Placed { r: m.r, t }
    }

    /// The rigid motion when no parameter drives it.
    pub fn rigid(&self) -> Option<Rigid> {
        let [x, y, z] = &self.t;
        Some(Rigid {
            r: self.r,
            t: [x.fixed()?, y.fixed()?, z.fixed()?],
        })
    }

    /// Its constant part, and what a translation after it adds.
    fn split(&self) -> (Rigid, Placed) {
        let rest = |s: &Sum| Sum {
            c: 0.0,
            terms: s.terms.clone(),
        };
        (
            Rigid {
                r: self.r,
                t: [self.t[0].c, self.t[1].c, self.t[2].c],
            },
            Placed {
                r: Rigid::ID.r,
                t: [rest(&self.t[0]), rest(&self.t[1]), rest(&self.t[2])],
            },
        )
    }

    pub fn turns(&self) -> bool {
        self.r != Rigid::ID.r
    }

    /// Where the turn takes the direction `v`.
    pub fn dir(&self, v: [f64; 3]) -> [f64; 3] {
        Rigid {
            r: self.r,
            t: [0.0; 3],
        }
        .apply(v)
    }

    /// The offset along the unit direction `v`.
    pub fn along(&self, v: [f64; 3]) -> Sum {
        let mut out = Sum::default();
        for (k, o) in v.iter().zip(&self.t) {
            if *k != 0.0 {
                out.add(*k, o);
            }
        }
        out
    }

    /// Whether it keeps the Z axis vertical (`+Z ↦ ±Z`).
    pub fn vertical(&self) -> bool {
        Rigid {
            r: self.r,
            t: [0.0; 3],
        }
        .vertical()
    }

    /// With the turn's entries exactly 0 / ±1, when it takes every coordinate axis to one.
    fn squared(&self) -> Option<Placed> {
        let mut r = self.r;
        for v in r.iter_mut().flatten() {
            let q = v.round();
            if (*v - q).abs() > 1e-12 {
                return None;
            }
            // (never -0)
            *v = q + 0.0;
        }
        Some(Placed {
            r,
            t: self.t.clone(),
        })
    }

    /// How many features it takes as moves.
    fn cost(&self) -> usize {
        match self.rigid() {
            Some(_) => 1,
            None => 1 + usize::from(self.turns()),
        }
    }
}

/// Is `v` a coordinate axis: its index and sign.
pub(super) fn axis(v: [f64; 3]) -> Option<(usize, f64)> {
    let k = (0..3).find(|&i| v[i].abs() == 1.0)?;
    (0..3).all(|i| i == k || v[i] == 0.0).then_some((k, v[k]))
}

/// What the writer folds in one component (feature indices).
#[derive(Debug, Default)]
pub(super) struct Plan {
    /// A constant primitive built at its final pose: the composed motion of the moves it
    /// absorbed.
    pub placed: BTreeMap<usize, Rigid>,
    /// A primitive, a new extrude or a new revolve built where its moves take it.
    pub seated: BTreeMap<usize, Placed>,
    /// The profile sketch of a seated extrude / revolve, drawn there.
    pub sketches: BTreeMap<usize, Placed>,
    /// A frozen body built at its final pose.
    pub frozen: BTreeMap<usize, Rigid>,
    /// The FIRST move of a run of moves of the same bodies, emitted as one move by the
    /// composed motion (as a turn and a translation when a parameter drives a turned one).
    pub merged: BTreeMap<usize, Placed>,
    /// The first of several prisms built as one feature: every one of them, itself first.
    pub prisms: BTreeMap<usize, Vec<usize>>,
    /// The bodies of the others: no slot of their own, the combine finds them in the first's.
    pub shared: BTreeSet<usize>,
    /// The LAST combine of a chain: the tools of the ones before it, then its own.
    pub tools: BTreeMap<usize, Vec<BodyId>>,
    /// Moves absorbed into a feature before them and combines absorbed into one after them
    /// (emit nothing).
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

/// How a component's numbers read.
pub(super) struct Numbers<'a> {
    /// A move's motion (`None`: a parameter turns it).
    pub motion: &'a dyn Fn(&Motion) -> Option<Placed>,
    /// Whether a parameter drives an expression.
    pub varies: &'a dyn Fn(ExprId) -> bool,
    pub value: &'a dyn Fn(ExprId) -> f64,
    /// A sum as one expression (`None`: too long).
    pub text: &'a dyn Fn(&Sum) -> Option<String>,
}

impl Numbers<'_> {
    fn of(&self, id: ExprId) -> Sum {
        if (self.varies)(id) {
            Sum::of(id)
        } else {
            Sum::constant((self.value)(id))
        }
    }

    fn fits(&self, m: &Placed) -> bool {
        m.t.iter().all(|s| (self.text)(s).is_some())
    }
}

/// An upright `box` / `cylinder` with a fixed footprint, at its place.
#[derive(Clone, Debug, PartialEq)]
pub(super) struct Prism {
    /// The footprint: a polygon `[u0, v0, u1, v1, …]`, or a circle `[x, y, d]`.
    pub foot: Vec<f64>,
    /// Its bottom and its height.
    pub z0: Sum,
    pub h: Sum,
}

impl Prism {
    /// `shape` built where `m` takes it, when it is one.
    pub fn of(shape: &Primitive, m: &Placed, n: &Numbers) -> Option<Prism> {
        let (sides, height) = match *shape {
            Primitive::Box { x, y, z } => (vec![x, y], z),
            Primitive::Cylinder { diameter, height } => (vec![diameter], height),
            _ => return None,
        };
        if !m.vertical() || sides.iter().any(|id| (n.varies)(*id)) {
            return None;
        }
        let at = Rigid {
            r: m.r,
            t: [m.t[0].fixed()?, m.t[1].fixed()?, 0.0],
        };
        let size: Vec<f64> = sides.iter().map(|id| (n.value)(*id)).collect();
        let foot = match size[..] {
            [x, y] => [[0.0, 0.0], [x, 0.0], [x, y], [0.0, y]]
                .iter()
                .map(|c| at.apply([c[0], c[1], 0.0]))
                .flat_map(|p| [p[0], p[1]])
                .collect(),
            _ => {
                let c = at.apply([0.0; 3]);
                vec![c[0], c[1], size[0]]
            }
        };
        let h = n.of(height);
        let mut z0 = m.t[2].clone();
        if m.r[2][2] < 0.0 {
            z0.add(-1.0, &h);
        }
        Some(Prism { foot, z0, h })
    }

    /// The footprint's box: `[u min, v min, u max, v max]`.
    fn bounds(&self) -> [f64; 4] {
        if let [x, y, d] = self.foot[..] {
            return [x - d / 2.0, y - d / 2.0, x + d / 2.0, y + d / 2.0];
        }
        self.foot.chunks(2).fold(
            [f64::MAX, f64::MAX, f64::MIN, f64::MIN],
            |[a, b, c, d], p| [a.min(p[0]), b.min(p[1]), c.max(p[0]), d.max(p[1])],
        )
    }

    /// Whether the footprints' boxes lie apart: drawn in one sketch, each is a profile.
    fn apart(&self, o: &Prism) -> bool {
        let (a, b) = (self.bounds(), o.bounds());
        let gap = 1e-3;
        a[2] + gap < b[0] || b[2] + gap < a[0] || a[3] + gap < b[1] || b[3] + gap < a[1]
    }
}

/// The most vertices a fixed polygon may have to be dimensioned for an offset a parameter
/// drives (two dimensions each).
const MAX_DIMENSIONED: usize = 16;

/// Whether `sketch` can be drawn moved by (`du`, `dv`) in its plane.
fn drawable(sketch: &Sketch, du: &Sum, dv: &Sum) -> bool {
    let fixed = du.fixed().is_some() && dv.fixed().is_some();
    if sketch.letters.is_some() {
        return fixed;
    }
    sketch.curves.iter().all(|c| match c {
        Curve::Circle { .. } | Curve::Rect { .. } => true,
        Curve::Polygon { vertices } => fixed || vertices.len() <= MAX_DIMENSIONED,
        Curve::Ellipse { .. } | Curve::Outline { .. } => fixed,
        Curve::Chain { .. } | Curve::Spline { .. } | Curve::Helix { .. } => false,
    })
}

/// The `(u, v)` axes of a coordinate plane.
pub(super) fn base_axes(b: BasePlane) -> ([f64; 3], [f64; 3]) {
    match b {
        BasePlane::XY => ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0]),
        BasePlane::XZ => ([1.0, 0.0, 0.0], [0.0, 0.0, 1.0]),
        BasePlane::YZ => ([0.0, 1.0, 0.0], [0.0, 0.0, 1.0]),
    }
}

/// The profile sketch of `feats[i]` when only that feature reads it.
fn own_profile(feats: &[Feature], i: usize, profile: FeatureId) -> Option<&Sketch> {
    let reads = |k: &FeatureKind| match k {
        FeatureKind::Extrude { profile: p, .. } | FeatureKind::Revolve { profile: p, .. } => {
            *p == profile
        }
        FeatureKind::Sweep {
            profile: p, path, ..
        } => *p == profile || *path == profile,
        FeatureKind::Loft { sections, .. } => sections.contains(&profile),
        FeatureKind::Sketch(Sketch {
            plane: SketchPlane::PathStart { path },
            ..
        }) => *path == profile,
        _ => false,
    };
    if feats
        .iter()
        .enumerate()
        .any(|(j, f)| j != i && reads(&f.kind))
    {
        return None;
    }
    match &feats.get(profile.0)?.kind {
        FeatureKind::Sketch(s) => Some(s),
        _ => None,
    }
}

/// Feature `feats[i]` built where `m` takes it: the motion with an exact turn, or `None` when
/// it cannot be (its moves stay).
fn seat(feats: &[Feature], i: usize, m: &Placed, n: &Numbers) -> Option<Placed> {
    // A shape drawn on a base plane, taken to another one: where its sketch then lies.
    let drawn = |plane: BasePlane, sketch: &Sketch| -> Option<Placed> {
        let q = m.squared()?;
        let (u, v) = base_axes(plane);
        drawable(sketch, &q.along(q.dir(u)), &q.along(q.dir(v))).then_some(q)
    };
    let out = match &feats[i].kind {
        FeatureKind::Primitive {
            shape: shape @ (Primitive::Box { .. } | Primitive::Cylinder { .. }),
            ..
        } => {
            // A fixed footprint is drawn where it ends up, at any angle about Z.
            match Prism::of(shape, m, n) {
                Some(_) => m.clone(),
                None => m.squared()?,
            }
        }
        FeatureKind::Extrude {
            profile,
            op: BodyOp::New(_),
            ..
        } => {
            let s = own_profile(feats, i, *profile)?;
            match s.plane {
                SketchPlane::Base(b) => drawn(b, s)?,
                SketchPlane::Offset { base, .. } if !m.turns() => drawn(base, s)?,
                _ => return None,
            }
        }
        FeatureKind::Revolve {
            profile,
            axis,
            op: BodyOp::New(_),
            ..
        } => {
            let s = own_profile(feats, i, *profile)?;
            let SketchPlane::Base(b) = s.plane else {
                return None;
            };
            let q = drawn(b, s)?;
            // Only along its axis: a revolve turns about a coordinate axis.
            let a = q.dir(match axis {
                Axis::X => [1.0, 0.0, 0.0],
                Axis::Y => [0.0, 1.0, 0.0],
                Axis::Z => [0.0, 0.0, 1.0],
            });
            if (0..3).any(|k| a[k] == 0.0 && !q.t[k].is_zero()) {
                return None;
            }
            q
        }
        _ => return None,
    };
    n.fits(&out).then_some(out)
}

/// The next combine of the same target and operation as `feats[i]` (whose tools are `own` when
/// it took some already), across features that touch neither its target nor its tools: its
/// index and the tools of both.
fn chained(feats: &[Feature], i: usize, own: Option<&Vec<BodyId>>) -> Option<(usize, Vec<BodyId>)> {
    let FeatureKind::Combine {
        target,
        tools,
        op: op @ (CombineOp::Join | CombineOp::Cut),
        keep_tools: false,
    } = &feats[i].kind
    else {
        return None;
    };
    let mut all = own.unwrap_or(tools).clone();
    for (j, f) in feats.iter().enumerate().skip(i + 1) {
        if let FeatureKind::Combine {
            target: t,
            tools: more,
            op: o,
            keep_tools: false,
        } = &f.kind
        {
            if t == target && o == op && !more.iter().any(|b| all.contains(b)) {
                all.extend(more);
                return Some((j, all));
            }
        }
        if touches(&f.kind)?
            .iter()
            .any(|b| b == target || all.contains(b))
        {
            return None;
        }
    }
    None
}

/// The folds of component `comp`. `constant`: whether a primitive's own sizes are.
pub(super) fn plan(comp: &Component, n: &Numbers, constant: &dyn Fn(&Primitive) -> bool) -> Plan {
    let mut p = Plan::default();
    let feats = &comp.features;
    // The moves after feature `i` of exactly `bodies`, across features that touch none of
    // them: their indices and motions.
    let run = |i: usize, bodies: &[BodyId], skip: &BTreeSet<usize>| -> Vec<(usize, Placed)> {
        let mut taken = Vec::new();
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
                    match (n.motion)(mo) {
                        Some(r) => {
                            taken.push((j, r));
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
        taken
    };
    let compose = |ms: &[(usize, Placed)]| -> Placed {
        ms.iter()
            .fold(Placed::from(Rigid::ID), |m, (_, r)| r.after(&m))
    };
    // What a run costs as moves of their own.
    let cost = |ms: &[(usize, Placed)]| match ms {
        [] => 0,
        _ => compose(ms).cost().min(ms.len()),
    };
    for (i, f) in feats.iter().enumerate() {
        if p.skip.contains(&i) {
            continue;
        }
        let body = match &f.kind {
            FeatureKind::Primitive { body, .. } => *body,
            FeatureKind::Frozen(fz) => fz.body,
            FeatureKind::Extrude {
                op: BodyOp::New(b), ..
            }
            | FeatureKind::Revolve {
                op: BodyOp::New(b), ..
            } => *b,
            FeatureKind::Combine { .. } => {
                if let Some((j, tools)) = chained(feats, i, p.tools.get(&i)) {
                    p.tools.remove(&i);
                    p.tools.insert(j, tools);
                    p.skip.insert(i);
                }
                continue;
            }
            FeatureKind::Move { bodies, motion: mo } => {
                let Some(first) = (n.motion)(mo) else {
                    continue;
                };
                let mut ms = vec![(i, first)];
                ms.extend(run(i, bodies, &p.skip));
                let m = compose(&ms);
                if m.cost() < ms.len() && n.fits(&m) {
                    p.skip.extend(ms[1..].iter().map(|(j, _)| *j));
                    p.merged.insert(i, m);
                }
                continue;
            }
            _ => continue,
        };
        let ms = run(i, &[body], &p.skip);
        let frozen = matches!(f.kind, FeatureKind::Frozen(_));
        // The longest start of the run whose absorption leaves the fewest features.
        let mut best = (cost(&ms), 0, None);
        for k in (1..=ms.len()).rev() {
            let m = compose(&ms[..k]);
            let left = cost(&ms[k..]);
            if left < best.0 {
                let at = if frozen {
                    m.rigid().map(Placed::from)
                } else {
                    seat(feats, i, &m, n)
                };
                if at.is_some() {
                    best = (left, k, at);
                }
            }
        }
        if let (_, k, Some(m)) = best {
            p.skip.extend(ms[..k].iter().map(|(j, _)| *j));
            match (&f.kind, m.rigid()) {
                (FeatureKind::Frozen(_), Some(r)) => {
                    p.frozen.insert(i, r);
                }
                (FeatureKind::Primitive { shape, .. }, Some(r))
                    if constant(shape) && r.vertical() =>
                {
                    p.placed.insert(i, r);
                }
                (
                    FeatureKind::Extrude { profile, .. } | FeatureKind::Revolve { profile, .. },
                    _,
                ) => {
                    p.sketches.insert(profile.0, m.clone());
                    p.seated.insert(i, m);
                }
                _ => {
                    p.seated.insert(i, m);
                }
            }
        } else if frozen && cost(&ms) > 1 {
            // The constant part of a driven run, one translation left by the parameters.
            let (r, rest) = compose(&ms).split();
            if n.fits(&rest) {
                p.skip.extend(ms[1..].iter().map(|(j, _)| *j));
                p.frozen.insert(i, r);
                p.merged.insert(ms[0].0, rest);
            }
        }
    }
    share_prisms(feats, n, &mut p);
    p
}

/// A prism tool: the feature that makes it, its body, the prism.
type Tool = (usize, BodyId, Prism);

/// Constant prisms that are tools of the same join or cut, share their height range and lie
/// apart, built as one feature at the first one's place: every tool of such a combine is
/// joined with (or cut from) the target, however many bodies a slot holds.
fn share_prisms(feats: &[Feature], n: &Numbers, p: &mut Plan) {
    // The prism body `b` is made as, when nothing but the combine at `end` reads it.
    let prism = |b: BodyId, end: usize, p: &Plan| -> Option<(usize, Prism)> {
        let mut made = None;
        for (i, f) in feats.iter().enumerate().take(end) {
            if p.skip.contains(&i) {
                continue;
            }
            match &f.kind {
                FeatureKind::Primitive { shape, body } if *body == b => {
                    let m = p.seated.get(&i).cloned();
                    let m = m.or_else(|| p.placed.get(&i).map(|r| (*r).into()));
                    made = Some((i, Prism::of(shape, &m.unwrap_or(Rigid::ID.into()), n)?));
                }
                k => {
                    if touches(k).is_some_and(|t| t.contains(&b)) {
                        return None;
                    }
                }
            }
        }
        made
    };
    for (end, f) in feats.iter().enumerate() {
        let FeatureKind::Combine {
            tools,
            op: CombineOp::Join | CombineOp::Cut,
            keep_tools: false,
            ..
        } = &f.kind
        else {
            continue;
        };
        if p.skip.contains(&end) {
            continue;
        }
        let tools = p.tools.get(&end).unwrap_or(tools).clone();
        let mut groups: Vec<(String, Vec<Tool>)> = Vec::new();
        let mut made: Vec<_> = tools
            .iter()
            .filter_map(|b| prism(*b, end, p).map(|(i, q)| (i, *b, q)))
            .collect();
        made.sort_by_key(|(i, ..)| *i);
        for (i, b, q) in made {
            let (Some(z0), Some(h)) = ((n.text)(&q.z0), (n.text)(&q.h)) else {
                continue;
            };
            let key = format!("{z0} | {h}");
            // (a thread or a pattern in between may lie on any body: none is made before it)
            let near = |first: usize| feats[first..i].iter().all(|f| touches(&f.kind).is_some());
            let fits = |(k, g): &&mut (String, Vec<Tool>)| {
                *k == key && near(g[0].0) && g.iter().all(|(_, _, o)| q.apart(o))
            };
            match groups.iter_mut().find(fits) {
                Some((_, g)) => g.push((i, b, q)),
                None => groups.push((key, vec![(i, b, q)])),
            }
        }
        for (_, g) in groups.iter().filter(|(_, g)| g.len() > 1) {
            p.prisms
                .insert(g[0].0, g.iter().map(|(i, ..)| *i).collect());
            p.skip.extend(g[1..].iter().map(|(i, ..)| *i));
            p.shared.extend(g[1..].iter().map(|(_, b, _)| b.0));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use datum_core::units::Quantity;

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

    type Pose = (&'static str, [&'static str; 4]);

    /// A part with one body made by `make`, then moved by `moves` (`("move", [x, y, z, ""])` or
    /// `("turn", [axis x, y, z, angle])`), with the parameters `w` and `a`.
    fn part(
        w: f64,
        make: &dyn Fn(&mut ModelBuilder, ComponentId, BodyId),
        moves: &[Pose],
    ) -> ParamModel {
        let mut b = ModelBuilder::new("part");
        b.param("w", Quantity::mm(w)).unwrap();
        b.param("a", Quantity::rad(0.5)).unwrap();
        let c = b.component("part", ComponentRole::Made);
        let body = b.body(c, "body");
        make(&mut b, c, body);
        for (i, (kind, [x, y, z, q])) in moves.iter().enumerate() {
            let v = b.v3(x, y, z).unwrap();
            let motion = match *kind {
                "move" => Motion::Translate { offset: v },
                _ => Motion::Rotate {
                    axis: v,
                    angle: b.e(q).unwrap(),
                },
            };
            let bodies = vec![body];
            b.feature(c, &format!("m{i}"), FeatureKind::Move { bodies, motion });
        }
        b.model().clone()
    }

    fn a_box(b: &mut ModelBuilder, c: ComponentId, body: BodyId) {
        let [x, y, z] = b.v3("10mm", "5mm", "3mm").unwrap();
        let shape = Primitive::Box { x, y, z };
        b.feature(c, "box", FeatureKind::Primitive { shape, body });
    }

    fn value(m: &ParamModel, id: ExprId) -> f64 {
        m.default_value(id).unwrap().value
    }

    fn varies(m: &ParamModel, id: ExprId) -> bool {
        !m.arena.reads(id).is_empty()
    }

    fn motion(m: &ParamModel, mo: &Motion) -> Option<Placed> {
        let of = |id: ExprId| match varies(m, id) {
            true => Sum::of(id),
            false => Sum::constant(value(m, id)),
        };
        match mo {
            Motion::Translate { offset } => Some(Placed {
                r: Rigid::ID.r,
                t: offset.map(of),
            }),
            Motion::Rotate { axis, angle } => (!varies(m, *angle))
                .then(|| Rigid::rotation(axis.map(|i| value(m, i)), value(m, *angle)).into()),
        }
    }

    fn folds(m: &ParamModel) -> Plan {
        let n = Numbers {
            motion: &|mo| motion(m, mo),
            varies: &|id| varies(m, id),
            value: &|id| value(m, id),
            text: &|s| Some(format!("{s:?}")),
        };
        let sizes = |p: &Primitive| match *p {
            Primitive::Box { x, y, z } => ![x, y, z].iter().any(|i| varies(m, *i)),
            _ => false,
        };
        plan(&m.components[0], &n, &sizes)
    }

    /// Where every move of the part takes `p`, one after the other.
    fn moved(m: &ParamModel, mut p: [f64; 3]) -> [f64; 3] {
        for f in &m.components[0].features {
            if let FeatureKind::Move { motion, .. } = &f.kind {
                p = match motion {
                    Motion::Translate { offset } => [0, 1, 2].map(|k| p[k] + value(m, offset[k])),
                    Motion::Rotate { axis, angle } => {
                        Rigid::rotation(axis.map(|i| value(m, i)), value(m, *angle)).apply(p)
                    }
                };
            }
        }
        p
    }

    fn at(m: &ParamModel, q: &Placed, p: [f64; 3]) -> [f64; 3] {
        let t = [0, 1, 2].map(|k| {
            let s = &q.t[k];
            s.c + s.terms.iter().map(|(c, id)| c * value(m, *id)).sum::<f64>()
        });
        Rigid { r: q.r, t }.apply(p)
    }

    /// Where the part's first feature is built.
    fn built_at(p: &Plan) -> Placed {
        let fixed = p.placed.get(&0).map(|r| Placed::from(*r));
        p.seated.get(&0).cloned().or(fixed).unwrap()
    }

    // The placement IS the moves, whatever value the parameter has: the design a fold changes
    // is the timeline, never the geometry.
    #[test]
    fn a_folded_run_takes_a_point_where_its_moves_take_it() {
        let runs: [&[Pose]; 5] = [
            &[("move", ["2mm", "-3mm", "w", ""])],
            &[
                ("move", ["w", "0mm", "1mm", ""]),
                ("turn", ["0mm", "1mm", "0mm", "90deg"]),
                ("move", ["1mm", "w / 2", "-w", ""]),
            ],
            &[
                ("move", ["0mm", "0mm", "w - 4mm", ""]),
                ("turn", ["0mm", "0mm", "1mm", "30deg"]),
                ("turn", ["1mm", "0mm", "0mm", "180deg"]),
            ],
            &[
                ("turn", ["1mm", "0mm", "0mm", "90deg"]),
                ("turn", ["0mm", "0mm", "1mm", "-90deg"]),
                ("move", ["w", "w", "w", ""]),
            ],
            &[
                ("move", ["w", "0mm", "0mm", ""]),
                ("turn", ["0mm", "0mm", "1mm", "180deg"]),
                ("move", ["w", "0mm", "0mm", ""]),
            ],
        ];
        for (k, run) in runs.iter().enumerate() {
            for w in [7.0, 40.0] {
                let m = part(w, &a_box, run);
                let p = folds(&m);
                assert_eq!(p.skip.len(), run.len(), "run {k}: every move is absorbed");
                let q = &built_at(&p);
                for c in [[0.0; 3], [10.0, 5.0, 3.0], [1.0, 2.0, 0.5]] {
                    assert!(close(at(&m, q, c), moved(&m, c)), "run {k}, w {w}");
                }
            }
        }
        // w to the right, turned half round, w to the right again: no parameter is left
        let m = part(7.0, &a_box, runs[4]);
        assert!(built_at(&folds(&m)).t.iter().all(Sum::is_zero));
    }

    #[test]
    fn a_move_stays_where_the_body_cannot_be_built_at_its_place() {
        let kept = |m: &ParamModel| {
            let p = folds(m);
            (p.skip.len(), p.seated.len(), p.merged.len())
        };
        // a turn a parameter drives
        let turn: Pose = ("turn", ["0mm", "0mm", "1mm", "a"]);
        assert_eq!(kept(&part(7.0, &a_box, &[turn])), (0, 0, 0));
        // what comes before it is folded
        let first: Pose = ("move", ["0mm", "0mm", "w", ""]);
        assert_eq!(kept(&part(7.0, &a_box, &[first, turn])), (1, 1, 0));
        // a slanted box: its two moves stay a turn and a translation at most
        let slant: Pose = ("turn", ["1mm", "0mm", "0mm", "30deg"]);
        let m = part(7.0, &a_box, &[slant, first, first]);
        assert_eq!(kept(&m), (2, 0, 1));
        assert_eq!(folds(&m).merged[&1].cost(), 2);
        // a pattern of features may touch any body: nothing is taken across it
        let patterned = |b: &mut ModelBuilder, c: ComponentId, body: BodyId| {
            a_box(b, c, body);
            let of = PatternOf::Features(vec![FeatureId(0)]);
            let layout = PatternLayout::Linear {
                direction: Axis::X,
                count: b.c(Quantity::count(2.0)).unwrap(),
                spacing: b.e("20mm").unwrap(),
            };
            b.feature(c, "any body", FeatureKind::Pattern { of, layout });
        };
        assert_eq!(kept(&part(7.0, &patterned, &[first])), (0, 0, 0));
    }

    #[test]
    fn a_revolve_follows_only_along_its_axis_and_a_shared_sketch_stays() {
        let ring = |shared: bool| {
            move |b: &mut ModelBuilder, c: ComponentId, body: BodyId| {
                let corner = b.p2("4mm", "0mm").unwrap();
                let [width, height, _] = b.v3("2mm", "3mm", "0mm").unwrap();
                let curves = vec![Curve::Rect {
                    corner,
                    width,
                    height,
                }];
                let profile = b.sketch(c, "s", SketchPlane::Base(BasePlane::XZ), curves);
                let angle = b.e("360deg").unwrap();
                let axis = Axis::Z;
                let op = BodyOp::New(body);
                b.feature(
                    c,
                    "ring",
                    FeatureKind::Revolve {
                        profile,
                        axis,
                        angle,
                        op,
                    },
                );
                if shared {
                    let op = BodyOp::New(b.body(c, "other"));
                    b.feature(
                        c,
                        "again",
                        FeatureKind::Revolve {
                            profile,
                            axis,
                            angle,
                            op,
                        },
                    );
                }
            }
        };
        let up: Pose = ("move", ["0mm", "0mm", "w", ""]);
        let aside: Pose = ("move", ["w", "0mm", "0mm", ""]);
        let p = folds(&part(7.0, &ring(false), &[up]));
        assert_eq!((p.skip.len(), p.sketches.len()), (1, 1));
        assert!(folds(&part(7.0, &ring(false), &[aside])).skip.is_empty());
        assert!(folds(&part(7.0, &ring(true), &[up])).skip.is_empty());
    }

    // Value: protects=a chain of joins or cuts is one combine with every tool — never across a
    // feature that changes the target or a tool, never of intersections (target ∩ (b ∪ c)).
    #[test]
    fn a_chain_of_combines_is_one_with_every_tool() {
        let combines = |ops: &[CombineOp], between: bool| {
            let mut b = ModelBuilder::new("part");
            let c = b.component("part", ComponentRole::Made);
            let target = b.body(c, "target");
            a_box(&mut b, c, target);
            for (i, op) in ops.iter().enumerate() {
                let tool = b.body(c, &format!("tool {i}"));
                a_box(&mut b, c, tool);
                if between && i > 0 {
                    let radius = b.e("1mm").unwrap();
                    let kind = FeatureKind::Fillet {
                        body: target,
                        edges: EdgeSelection::All,
                        radius,
                    };
                    b.feature(c, &format!("fillet {i}"), kind);
                }
                let kind = FeatureKind::Combine {
                    target,
                    tools: vec![tool],
                    op: *op,
                    keep_tools: false,
                };
                b.feature(c, &format!("combine {i}"), kind);
            }
            let p = folds(b.model());
            let tools: Vec<usize> = p.tools.values().map(Vec::len).collect();
            (p.skip.len(), tools)
        };
        use CombineOp::{Cut, Intersect, Join};
        assert_eq!(combines(&[Join, Join, Join], false), (2, vec![3]));
        assert_eq!(combines(&[Join, Join, Cut, Cut], false), (2, vec![2, 2]));
        assert_eq!(combines(&[Intersect, Intersect], false), (0, vec![]));
        assert_eq!(combines(&[Cut, Cut], true), (0, vec![]));
    }

    // Value: protects=prisms are one feature only as tools of the SAME join or cut, with the
    // same bottom and height, and with footprints apart (touching or overlapping ones cut each
    // other's profiles in one sketch); fails_when=any of these is not asked.
    #[test]
    fn prisms_of_one_height_range_that_lie_apart_are_one_feature() {
        // box 10 × 5 × 3 tools, each moved to `at`, all in one combine
        let shared = |at: &[[&str; 3]], op: CombineOp| {
            let mut b = ModelBuilder::new("part");
            b.param("w", Quantity::mm(7.0)).unwrap();
            let c = b.component("part", ComponentRole::Made);
            let target = b.body(c, "target");
            a_box(&mut b, c, target);
            let mut tools = Vec::new();
            for (i, [x, y, z]) in at.iter().enumerate() {
                let tool = b.body(c, &format!("tool {i}"));
                a_box(&mut b, c, tool);
                let offset = b.v3(x, y, z).unwrap();
                let kind = FeatureKind::Move {
                    bodies: vec![tool],
                    motion: Motion::Translate { offset },
                };
                b.feature(c, &format!("move {i}"), kind);
                tools.push(tool);
            }
            let kind = FeatureKind::Combine {
                target,
                tools,
                op,
                keep_tools: false,
            };
            b.feature(c, "combine", kind);
            let p = folds(b.model());
            let sizes: Vec<usize> = p.prisms.values().map(Vec::len).collect();
            assert_eq!(p.shared.len(), sizes.iter().map(|n| n - 1).sum::<usize>());
            sizes
        };
        use CombineOp::{Cut, Intersect, Join};
        let row = [
            ["0mm", "0mm", "w"],
            ["20mm", "0mm", "w"],
            ["40mm", "0mm", "w"],
        ];
        assert_eq!(shared(&row, Join), [3]);
        assert_eq!(shared(&row, Cut), [3]);
        assert_eq!(shared(&row, Intersect), [0; 0]);
        // side by side: their edges would lie on each other
        let touching = [["0mm", "0mm", "w"], ["10mm", "0mm", "w"]];
        assert_eq!(shared(&touching, Join), [0; 0]);
        // the same number today, another one when w changes
        let level = [["0mm", "0mm", "w"], ["20mm", "0mm", "7mm"]];
        assert_eq!(shared(&level, Join), [0; 0]);
        // two that overlap each find a partner
        let pairs = [
            ["0mm", "0mm", "w"],
            ["5mm", "0mm", "w"],
            ["20mm", "0mm", "w"],
            ["25mm", "0mm", "w"],
        ];
        assert_eq!(shared(&pairs, Join), [2, 2]);
    }
}
