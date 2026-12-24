//! [`ModelBuilder`]: build a [`ParamModel`] by hand (tests, docs) — and the helpers a
//! lowering from datum's IR shares ([`ParamModel::derive_ranges`]).
//!
//! Expressions may be written as text ([`ModelBuilder::e`]): numbers with an optional
//! unit (`mm`, `cm`, `m`, `in`, `deg`, `rad`; none = a count), parameter names, `+ - * /`,
//! unary `-`, parentheses and the math functions of [`Func`] (`sin(a)`, `max(a, b)`).

use std::fmt;

use datum_core::param::ExprError;

use super::validate::ModelError;
use super::*;

/// Why a builder call failed.
#[derive(Clone, Debug, PartialEq)]
pub enum BuildError {
    /// An expression could not be built at the default point (a division by zero, a
    /// dimension mismatch, …).
    Expr(ExprError),
    /// Expression text that does not parse.
    Parse {
        text: String,
        at: usize,
        message: String,
    },
    /// A name that is no parameter (or no math function).
    Unknown(String),
    /// A parameter declared twice.
    Duplicate(String),
    /// The finished model breaks a rule.
    Invalid(Vec<ModelError>),
}

impl fmt::Display for BuildError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            BuildError::Expr(e) => write!(f, "{e}"),
            BuildError::Parse { text, at, message } => {
                write!(f, "`{text}` at byte {at}: {message}")
            }
            BuildError::Unknown(n) => write!(f, "`{n}` is no parameter"),
            BuildError::Duplicate(n) => write!(f, "parameter `{n}` declared twice"),
            BuildError::Invalid(errs) => {
                let lines: Vec<String> = errs.iter().map(|e| e.to_string()).collect();
                write!(f, "invalid model: {}", lines.join("; "))
            }
        }
    }
}

impl From<ExprError> for BuildError {
    fn from(e: ExprError) -> Self {
        BuildError::Expr(e)
    }
}

/// A point in one component's build to return to ([`ModelBuilder::mark`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BuilderMark {
    pub component: ComponentId,
    pub features: usize,
    pub bodies: usize,
    pub fixed: usize,
}

/// Builds a [`ParamModel`]; [`Self::finish`] derives the ranges and validates it.
#[derive(Clone, Debug)]
pub struct ModelBuilder {
    m: ParamModel,
}

impl ModelBuilder {
    pub fn new(name: &str) -> Self {
        ModelBuilder {
            m: ParamModel {
                name: name.to_string(),
                arena: ExprArena::new(),
                params: Vec::new(),
                guards: Vec::new(),
                components: Vec::new(),
                occurrences: Vec::new(),
                connectors: Vec::new(),
                joints: Vec::new(),
                loop_joints: Vec::new(),
                motions: Vec::new(),
                fixed: Vec::new(),
                threads: ThreadMode::None,
            },
        }
    }

    /// Record a number held fixed although it depends on `depends_on`.
    pub fn fixed(&mut self, site: &str, depends_on: &[&str], note: &str) {
        self.m.fixed.push(FixedNumber {
            site: site.to_string(),
            depends_on: depends_on.iter().map(|s| s.to_string()).collect(),
            note: note.to_string(),
        });
    }

    /// The model's arena (to build expression nodes directly).
    pub fn arena(&mut self) -> &mut ExprArena {
        &mut self.m.arena
    }

    /// The model so far.
    pub fn model(&self) -> &ParamModel {
        &self.m
    }

    /// The model so far, to annotate what was added (a joint's anchors).
    pub fn model_mut(&mut self) -> &mut ParamModel {
        &mut self.m
    }

    /// A FREE parameter with its default; returns its leaf.
    pub fn param(&mut self, name: &str, default: Quantity) -> Result<ExprId, BuildError> {
        if self.m.param(name).is_some() {
            return Err(BuildError::Duplicate(name.to_string()));
        }
        let leaf = self.m.arena.param(name, default)?;
        self.m.params.push(Parameter {
            name: name.to_string(),
            dim: default.dim,
            default,
            role: ParamRole::Free { leaf },
            structural: false,
            range: ParamRange::default(),
            comment: String::new(),
            description: None,
            group: None,
            declared_at: None,
        });
        Ok(leaf)
    }

    /// A DERIVED parameter computed by the expression `text`; returns its expression.
    pub fn derived(&mut self, name: &str, text: &str) -> Result<ExprId, BuildError> {
        let expr = self.e(text)?;
        self.derived_expr(name, expr)
    }

    /// A DERIVED parameter computed by `expr`.
    pub fn derived_expr(&mut self, name: &str, expr: ExprId) -> Result<ExprId, BuildError> {
        if self.m.param(name).is_some() {
            return Err(BuildError::Duplicate(name.to_string()));
        }
        let default = self
            .m
            .arena
            .value(expr)
            .ok_or(BuildError::Expr(ExprError::UnknownNode(expr)))?;
        self.m.params.push(Parameter {
            name: name.to_string(),
            dim: default.dim,
            default,
            role: ParamRole::Derived { expr },
            structural: false,
            range: ParamRange::default(),
            comment: String::new(),
            description: None,
            group: None,
            declared_at: None,
        });
        Ok(expr)
    }

    /// Set a parameter's DESCRIPTION (the author's `///` doc comment) and its group's.
    pub fn describe(
        &mut self,
        name: &str,
        description: Option<&str>,
        group: Option<&str>,
        declared_at: Option<datum_core::span::Span>,
    ) -> Result<(), BuildError> {
        let p = self
            .m
            .params
            .iter_mut()
            .find(|p| p.name == name)
            .ok_or_else(|| BuildError::Unknown(name.to_string()))?;
        p.description = description.map(str::to_string);
        p.group = group.map(str::to_string);
        p.declared_at = declared_at;
        Ok(())
    }

    /// Set a parameter's comment.
    pub fn comment(&mut self, name: &str, comment: &str) -> Result<(), BuildError> {
        let p = self
            .m
            .params
            .iter_mut()
            .find(|p| p.name == name)
            .ok_or_else(|| BuildError::Unknown(name.to_string()))?;
        p.comment = comment.to_string();
        Ok(())
    }

    /// Set a parameter's DECLARED dimension (a `Dimensionless` parameter whose default is
    /// a bare number runs as a `Count`: its default keeps that dimension).
    pub fn declared_dim(&mut self, name: &str, dim: Dimension) -> Result<(), BuildError> {
        let p = self
            .m
            .params
            .iter_mut()
            .find(|p| p.name == name)
            .ok_or_else(|| BuildError::Unknown(name.to_string()))?;
        p.dim = dim;
        Ok(())
    }

    /// Record a guard as it is (the lowering translates datum's guards).
    pub fn push_guard(&mut self, guard: ModelGuard) {
        self.m.guards.push(guard);
    }

    /// Rename body slot `b` of component `c` (no-op for an unknown slot).
    pub fn rename_body(&mut self, c: ComponentId, b: BodyId, name: &str) {
        if let Some(slot) = self
            .m
            .components
            .get_mut(c.0)
            .and_then(|comp| comp.bodies.get_mut(b.0))
        {
            *slot = name.to_string();
        }
    }

    /// The current lengths of component `c`'s features and bodies and of the fixed
    /// numbers — what [`Self::truncate`] returns to.
    pub fn mark(&self, c: ComponentId) -> BuilderMark {
        let comp = self.m.components.get(c.0);
        BuilderMark {
            component: c,
            features: comp.map_or(0, |c| c.features.len()),
            bodies: comp.map_or(0, |c| c.bodies.len()),
            fixed: self.m.fixed.len(),
        }
    }

    /// Drop every feature, body slot and fixed number added since `mark` (expression
    /// nodes stay: an unreferenced node changes nothing).
    pub fn truncate(&mut self, mark: &BuilderMark) {
        if let Some(comp) = self.m.components.get_mut(mark.component.0) {
            comp.features.truncate(mark.features);
            comp.bodies.truncate(mark.bodies);
        }
        self.m.fixed.truncate(mark.fixed);
    }

    /// Mark a parameter structural.
    pub fn structural(&mut self, name: &str) -> Result<(), BuildError> {
        let p = self
            .m
            .params
            .iter_mut()
            .find(|p| p.name == name)
            .ok_or_else(|| BuildError::Unknown(name.to_string()))?;
        p.structural = true;
        Ok(())
    }

    /// A constant.
    pub fn c(&mut self, q: Quantity) -> Result<ExprId, BuildError> {
        Ok(self.m.arena.constant(q)?)
    }

    /// The constant `0 mm`.
    pub fn zero(&mut self) -> Result<ExprId, BuildError> {
        self.c(Quantity::mm(0.0))
    }

    /// The expression `text` (see the module docs).
    pub fn e(&mut self, text: &str) -> Result<ExprId, BuildError> {
        let mut p = Parser {
            text,
            pos: 0,
            m: &mut self.m,
        };
        let id = p.expr()?;
        p.skip_ws();
        if p.pos != text.len() {
            return Err(p.error("unexpected text"));
        }
        Ok(id)
    }

    /// A sketch point from two expression texts.
    pub fn p2(&mut self, u: &str, v: &str) -> Result<P2, BuildError> {
        Ok(P2 {
            u: self.e(u)?,
            v: self.e(v)?,
        })
    }

    /// A model-space vector from three expression texts.
    pub fn v3(&mut self, x: &str, y: &str, z: &str) -> Result<V3, BuildError> {
        Ok([self.e(x)?, self.e(y)?, self.e(z)?])
    }

    /// The guard `lhs op rhs`, recorded with the outcome it has at the default point.
    pub fn guard(&mut self, lhs: &str, op: CmpOp, rhs: &str) -> Result<(), BuildError> {
        let cond = Cond {
            op,
            lhs: self.e(lhs)?,
            rhs: self.e(rhs)?,
        };
        let (a, b) = (
            self.m
                .arena
                .value(cond.lhs)
                .unwrap_or(Quantity::mm(f64::NAN)),
            self.m
                .arena
                .value(cond.rhs)
                .unwrap_or(Quantity::mm(f64::NAN)),
        );
        let outcome = op.holds(a, b).ok_or_else(|| {
            BuildError::Expr(ExprError::Arithmetic(format!(
                "cannot compare `{lhs}` with `{rhs}`"
            )))
        })?;
        self.m.guards.push(ModelGuard {
            cond,
            outcome,
            structural: false,
            note: format!("{lhs} {} {rhs}", op.symbol()),
            span: None,
        });
        Ok(())
    }

    /// A new component.
    pub fn component(&mut self, name: &str, role: ComponentRole) -> ComponentId {
        self.m.components.push(Component {
            name: name.to_string(),
            role,
            bodies: Vec::new(),
            features: Vec::new(),
            occurrences: Vec::new(),
            expect: None,
        });
        ComponentId(self.m.components.len() - 1)
    }

    /// Record what datum's kernel built for component `c` ([`Component::expect`]).
    pub fn expect(&mut self, c: ComponentId, expect: Option<PartExpect>) {
        if let Some(comp) = self.m.components.get_mut(c.0) {
            // The thread features lowered into it so far (they end its feature list).
            let threads = comp
                .features
                .iter()
                .filter(|f| matches!(f.kind, FeatureKind::Thread(_)))
                .count();
            comp.expect = expect.map(|e| PartExpect { threads, ..e });
        }
    }

    /// A new body slot of component `c`.
    pub fn body(&mut self, c: ComponentId, name: &str) -> BodyId {
        match self.m.components.get_mut(c.0) {
            Some(comp) => {
                comp.bodies.push(name.to_string());
                BodyId(comp.bodies.len() - 1)
            }
            // An unknown component: an id no slot has (validation reports the use).
            None => BodyId(usize::MAX),
        }
    }

    /// Append a feature to component `c`.
    pub fn feature(&mut self, c: ComponentId, name: &str, kind: FeatureKind) -> FeatureId {
        match self.m.components.get_mut(c.0) {
            Some(comp) => {
                comp.features.push(Feature {
                    name: name.to_string(),
                    kind,
                });
                FeatureId(comp.features.len() - 1)
            }
            None => FeatureId(usize::MAX),
        }
    }

    /// A sketch feature on `plane`.
    pub fn sketch(
        &mut self,
        c: ComponentId,
        name: &str,
        plane: SketchPlane,
        curves: Vec<Curve>,
    ) -> FeatureId {
        self.feature(c, name, FeatureKind::Sketch(Sketch::new(plane, curves)))
    }

    /// A profile sketch of several filled areas on `plane`, each its outer boundary and its
    /// holes.
    pub fn sketch_areas(
        &mut self,
        c: ComponentId,
        name: &str,
        plane: SketchPlane,
        areas: Vec<Vec<Curve>>,
    ) -> FeatureId {
        self.feature(c, name, FeatureKind::Sketch(Sketch::of_areas(plane, areas)))
    }

    /// The identity placement.
    pub fn identity(&mut self) -> Result<Placement, BuildError> {
        let z = self.zero()?;
        Ok(Placement {
            rotation: Rotation::Identity,
            translation: [z, z, z],
        })
    }

    /// A placement translated by three expression texts (no rotation).
    pub fn at(&mut self, x: &str, y: &str, z: &str) -> Result<Placement, BuildError> {
        Ok(Placement {
            rotation: Rotation::Identity,
            translation: self.v3(x, y, z)?,
        })
    }

    /// An occurrence of `component` in `parent` (`None`: the root).
    pub fn occurrence(
        &mut self,
        parent: Option<ComponentId>,
        name: &str,
        component: ComponentId,
        placement: Placement,
    ) {
        let occ = Occurrence {
            name: name.to_string(),
            component,
            placement,
        };
        match parent {
            None => self.m.occurrences.push(occ),
            Some(p) => {
                if let Some(c) = self.m.components.get_mut(p.0) {
                    c.occurrences.push(occ);
                }
            }
        }
    }

    /// A connector.
    pub fn connector(&mut self, c: Connector) {
        self.m.connectors.push(c);
    }

    /// A joint (after the one placing its base).
    pub fn joint(&mut self, j: Joint) {
        self.m.joints.push(j);
    }

    /// Add a motion check ([`ParamModel::motions`]).
    pub fn motion(&mut self, m: MotionCheck) {
        self.m.motions.push(m);
    }

    /// Add a joint that closes a loop ([`ParamModel::loop_joints`]).
    pub fn loop_joint(&mut self, j: Joint) {
        self.m.loop_joints.push(j);
    }

    /// Derive the ranges, validate, and return the model.
    pub fn finish(mut self) -> Result<ParamModel, BuildError> {
        self.m.derive_ranges();
        self.m.validate().map_err(BuildError::Invalid)?;
        Ok(self.m)
    }
}

impl ParamModel {
    /// Fill every parameter's [`ParamRange`] from the guards of the form
    /// `parameter op constant` (either side), keeping the tightest bound. A guard between
    /// two parameters stays a guard only.
    pub fn derive_ranges(&mut self) {
        for p in &mut self.params {
            p.range = ParamRange::default();
        }
        let leaf_of = |m: &ParamModel, id: ExprId| match m.arena.get(id).map(|n| &n.node) {
            Some(Node::Param { name, .. }) => Some(name.clone()),
            _ => None,
        };
        let const_of = |m: &ParamModel, id: ExprId| match m.arena.get(id).map(|n| &n.node) {
            Some(Node::Const(q)) => Some(*q),
            _ => None,
        };
        let mut bounds: Vec<(String, bool, Bound)> = Vec::new();
        for g in &self.guards {
            // The relation that HOLDS (the outcome false negates it).
            let op = match (g.cond.op, g.outcome) {
                (op, true) => op,
                (CmpOp::Lt, false) => CmpOp::Ge,
                (CmpOp::Le, false) => CmpOp::Gt,
                (CmpOp::Gt, false) => CmpOp::Le,
                (CmpOp::Ge, false) => CmpOp::Lt,
                _ => continue,
            };
            let (name, c, op) = match (
                leaf_of(self, g.cond.lhs),
                const_of(self, g.cond.rhs),
                const_of(self, g.cond.lhs),
                leaf_of(self, g.cond.rhs),
            ) {
                (Some(n), Some(c), _, _) => (n, c, op),
                (_, _, Some(c), Some(n)) => (
                    n,
                    c,
                    match op {
                        CmpOp::Lt => CmpOp::Gt,
                        CmpOp::Le => CmpOp::Ge,
                        CmpOp::Gt => CmpOp::Lt,
                        CmpOp::Ge => CmpOp::Le,
                        other => other,
                    },
                ),
                _ => continue,
            };
            let (is_max, inclusive) = match op {
                CmpOp::Lt => (true, false),
                CmpOp::Le => (true, true),
                CmpOp::Gt => (false, false),
                CmpOp::Ge => (false, true),
                _ => continue,
            };
            bounds.push((
                name,
                is_max,
                Bound {
                    value: c,
                    inclusive,
                },
            ));
        }
        for (name, is_max, b) in bounds {
            let Some(p) = self.params.iter_mut().find(|p| p.name == name) else {
                continue;
            };
            let slot = if is_max {
                &mut p.range.max
            } else {
                &mut p.range.min
            };
            let tighter = match slot {
                None => true,
                Some(old) => {
                    let (a, o) = (b.value.value, old.value.value);
                    if is_max {
                        a < o || (a == o && !b.inclusive)
                    } else {
                        a > o || (a == o && !b.inclusive)
                    }
                }
            };
            if tighter {
                *slot = Some(b);
            }
        }
    }
}

/// The expression-text parser (precedence climbing, iterative over the operators).
struct Parser<'a> {
    text: &'a str,
    pos: usize,
    m: &'a mut ParamModel,
}

/// The most nested parentheses / unary signs one text may hold (keeps the parser's
/// recursion bounded).
const MAX_DEPTH: usize = 64;

impl<'a> Parser<'a> {
    fn error(&self, message: &str) -> BuildError {
        BuildError::Parse {
            text: self.text.to_string(),
            at: self.pos,
            message: message.to_string(),
        }
    }

    fn skip_ws(&mut self) {
        while self
            .text
            .as_bytes()
            .get(self.pos)
            .is_some_and(|b| b.is_ascii_whitespace())
        {
            self.pos += 1;
        }
    }

    fn peek(&mut self) -> Option<u8> {
        self.skip_ws();
        self.text.as_bytes().get(self.pos).copied()
    }

    fn expr(&mut self) -> Result<ExprId, BuildError> {
        self.expr_at(0)
    }

    fn expr_at(&mut self, depth: usize) -> Result<ExprId, BuildError> {
        let mut lhs = self.term(depth)?;
        while let Some(op @ (b'+' | b'-')) = self.peek() {
            self.pos += 1;
            let rhs = self.term(depth)?;
            lhs = if op == b'+' {
                self.m.arena.add(lhs, rhs)?
            } else {
                self.m.arena.sub(lhs, rhs)?
            };
        }
        Ok(lhs)
    }

    fn term(&mut self, depth: usize) -> Result<ExprId, BuildError> {
        let mut lhs = self.unary(depth)?;
        while let Some(op @ (b'*' | b'/')) = self.peek() {
            self.pos += 1;
            let rhs = self.unary(depth)?;
            lhs = if op == b'*' {
                self.m.arena.mul(lhs, rhs)?
            } else {
                self.m.arena.div(lhs, rhs)?
            };
        }
        Ok(lhs)
    }

    fn unary(&mut self, depth: usize) -> Result<ExprId, BuildError> {
        if depth > MAX_DEPTH {
            return Err(self.error("nested too deeply"));
        }
        if self.peek() == Some(b'-') {
            self.pos += 1;
            if self.peek().is_some_and(|b| b.is_ascii_digit() || b == b'.') {
                let q = self.number()?;
                return Ok(self.m.arena.constant(Quantity::new(-q.value, q.dim))?);
            }
            let a = self.unary(depth + 1)?;
            return Ok(self.m.arena.neg(a)?);
        }
        self.atom(depth)
    }

    fn ident(&mut self) -> Option<&'a str> {
        self.skip_ws();
        let start = self.pos;
        let text = self.text;
        let bytes = text.as_bytes();
        while bytes
            .get(self.pos)
            .is_some_and(|b| b.is_ascii_alphanumeric() || *b == b'_')
        {
            self.pos += 1;
        }
        let end = self.pos;
        (end > start).then(|| &text[start..end])
    }

    fn number(&mut self) -> Result<Quantity, BuildError> {
        self.skip_ws();
        let start = self.pos;
        let bytes = self.text.as_bytes();
        while bytes
            .get(self.pos)
            .is_some_and(|b| b.is_ascii_digit() || *b == b'.')
        {
            self.pos += 1;
        }
        if bytes
            .get(self.pos)
            .is_some_and(|b| *b == b'e' || *b == b'E')
            && bytes
                .get(self.pos + 1)
                .is_some_and(|b| b.is_ascii_digit() || *b == b'-' || *b == b'+')
        {
            self.pos += 2;
            while bytes.get(self.pos).is_some_and(|b| b.is_ascii_digit()) {
                self.pos += 1;
            }
        }
        let v: f64 = self.text[start..self.pos]
            .parse()
            .map_err(|_| self.error("not a number"))?;
        let save = self.pos;
        let q = match self.ident() {
            None => Quantity::count(v),
            Some("mm") => Quantity::mm(v),
            Some("cm") => Quantity::mm(v * 10.0),
            Some("m") => Quantity::mm(v * 1000.0),
            Some("in") => Quantity::mm(v * 25.4),
            Some("deg") => Quantity::rad(v.to_radians()),
            Some("rad") => Quantity::rad(v),
            Some(_) => {
                self.pos = save;
                return Err(self.error("unknown unit"));
            }
        };
        Ok(q)
    }

    fn atom(&mut self, depth: usize) -> Result<ExprId, BuildError> {
        match self.peek() {
            Some(b'(') => {
                self.pos += 1;
                let e = self.expr_at(depth + 1)?;
                if self.peek() != Some(b')') {
                    return Err(self.error("expected `)`"));
                }
                self.pos += 1;
                Ok(e)
            }
            Some(b) if b.is_ascii_digit() || b == b'.' => {
                let q = self.number()?;
                Ok(self.m.arena.constant(q)?)
            }
            Some(b) if b.is_ascii_alphabetic() || b == b'_' => {
                let name = self.ident().unwrap_or_default().to_string();
                if self.peek() == Some(b'(') {
                    self.pos += 1;
                    let func = Func::from_builtin(&name).ok_or(BuildError::Unknown(name))?;
                    let mut args = vec![self.expr_at(depth + 1)?];
                    while self.peek() == Some(b',') {
                        self.pos += 1;
                        args.push(self.expr_at(depth + 1)?);
                    }
                    if self.peek() != Some(b')') {
                        return Err(self.error("expected `)`"));
                    }
                    self.pos += 1;
                    if args.len() != func.arity() {
                        return Err(self.error("wrong number of arguments"));
                    }
                    return Ok(self.m.arena.call(func, &args)?);
                }
                match self.m.param(&name).map(|p| p.role) {
                    Some(ParamRole::Free { leaf }) => Ok(leaf),
                    Some(ParamRole::Derived { expr }) => Ok(expr),
                    None => Err(BuildError::Unknown(name)),
                }
            }
            _ => Err(self.error("expected a number, a name or `(`")),
        }
    }
}
