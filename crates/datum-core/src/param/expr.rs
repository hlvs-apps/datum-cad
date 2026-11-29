//! The parametric EXPRESSION GRAPH: a hash-consed arena of dimensioned expressions over
//! the part function's parameters ([`ExprArena`]).
//!
//! Every node is created AFTER its operands, so an operand's [`ExprId`] is always smaller
//! than its user's: the arena is a DAG in topological order, with no cycle possible.
//! Structurally equal nodes are interned once (the key of a constant is its `f64` BITS,
//! so `0.0` and `-0.0` stay distinct and nothing is merged that is not bit-identical).
//! The index is a [`BTreeMap`] — never a `HashMap` (the determinism invariant).
//!
//! Each node stores its [`Dimension`] and its VALUE at the parameter point the arena was
//! built at, computed by the very [`Quantity`] operations the evaluator uses
//! (`checked_add` … and [`crate::units::math_builtin`]). [`ExprArena::evaluate`] at
//! another point re-runs those same operations, so at the recorded point it reproduces
//! every stored value bit for bit.
//!
//! The arena is OCCT-free and has no notion of the evaluator: the evaluator decides
//! what to track ([`crate::param`]); this module only builds, evaluates and prints.

use std::collections::{BTreeMap, BTreeSet};
use std::fmt;

use crate::units::{math_builtin, Dimension, MathError, Quantity};

/// A handle to one node of an [`ExprArena`] (its index).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct ExprId(u32);

impl ExprId {
    /// The node's index into [`ExprArena::nodes`].
    pub fn index(self) -> usize {
        self.0 as usize
    }
}

/// The math functions an expression may CALL: the datum math builtins every target CAD
/// program can express. A datum math builtin outside this set (`atan2`, `hypot`) is never
/// a node — a value computed by one from a parameter is untracked.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Func {
    Sin,
    Cos,
    Tan,
    Asin,
    Acos,
    Sqrt,
    Min,
    Max,
}

impl Func {
    /// Every function, in declaration order.
    pub const ALL: [Func; 8] = [
        Func::Sin,
        Func::Cos,
        Func::Tan,
        Func::Asin,
        Func::Acos,
        Func::Sqrt,
        Func::Min,
        Func::Max,
    ];

    /// The function a datum math builtin name denotes, if it is one of [`Func::ALL`].
    pub fn from_builtin(name: &str) -> Option<Func> {
        Func::ALL.into_iter().find(|f| f.builtin_name() == name)
    }

    /// The datum builtin this function is (`sin`, …, `max`) — also its printed name.
    pub fn builtin_name(self) -> &'static str {
        match self {
            Func::Sin => "sin",
            Func::Cos => "cos",
            Func::Tan => "tan",
            Func::Asin => "asin",
            Func::Acos => "acos",
            Func::Sqrt => "sqrt",
            Func::Min => "min",
            Func::Max => "max",
        }
    }

    /// How many arguments it takes.
    pub fn arity(self) -> usize {
        match self {
            Func::Min | Func::Max => 2,
            _ => 1,
        }
    }
}

/// One expression node. Operands are [`ExprId`]s of EARLIER nodes of the same arena.
#[derive(Clone, Debug, PartialEq)]
pub enum Node {
    /// A parameter of the part function, by name.
    Param {
        name: String,
        dim: Dimension,
    },
    /// A constant (a literal, a loop index, a value independent of every parameter).
    Const(Quantity),
    Add(ExprId, ExprId),
    Sub(ExprId, ExprId),
    Mul(ExprId, ExprId),
    Div(ExprId, ExprId),
    Neg(ExprId),
    /// A math function call ([`Func`]); `args.len() == func.arity()`.
    Call {
        func: Func,
        args: Vec<ExprId>,
    },
}

impl Node {
    /// Call `f` on every operand, left to right.
    pub fn for_each_operand(&self, mut f: impl FnMut(ExprId)) {
        match self {
            Node::Param { .. } | Node::Const(_) => {}
            Node::Add(a, b) | Node::Sub(a, b) | Node::Mul(a, b) | Node::Div(a, b) => {
                f(*a);
                f(*b);
            }
            Node::Neg(a) => f(*a),
            Node::Call { args, .. } => args.iter().for_each(|a| f(*a)),
        }
    }
}

/// A node with its dimension and its value at the arena's recorded parameter point.
#[derive(Clone, Debug, PartialEq)]
pub struct ExprNode {
    pub node: Node,
    pub dim: Dimension,
    /// The value at the parameter values the arena was built at (what the evaluator
    /// computed there, bit for bit).
    pub value: Quantity,
}

/// The canonical identity of a node, for hash-consing: operands by id, a constant by its
/// `f64` bits and dimension.
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum NodeKey {
    Param(String),
    Const(u64, Dimension),
    Add(ExprId, ExprId),
    Sub(ExprId, ExprId),
    Mul(ExprId, ExprId),
    Div(ExprId, ExprId),
    Neg(ExprId),
    Call(Func, Vec<ExprId>),
}

/// Why an expression could not be built or evaluated.
#[derive(Clone, Debug, PartialEq)]
pub enum ExprError {
    /// An id that names no node of this arena.
    UnknownNode(ExprId),
    /// The arena cannot hold another node (more than `u32::MAX`).
    Full,
    /// A parameter re-declared with another dimension or value.
    ParamRedeclared(String),
    /// [`ExprArena::evaluate`] was not given a value for this parameter.
    MissingParam(String),
    /// The value given for a parameter has the wrong dimension.
    ParamDimension {
        name: String,
        expected: Dimension,
        found: Dimension,
    },
    /// The value given for a parameter is not finite.
    NonFiniteParam(String),
    /// An operation failed at the evaluated point, exactly as the evaluator's would: a
    /// dimension mismatch, a division by zero, a non-finite result, a math domain error.
    Arithmetic(String),
}

impl fmt::Display for ExprError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            ExprError::UnknownNode(id) => write!(f, "no expression node #{}", id.index()),
            ExprError::Full => f.write_str("the expression arena is full"),
            ExprError::ParamRedeclared(n) => {
                write!(f, "parameter `{n}` declared twice with different values")
            }
            ExprError::MissingParam(n) => write!(f, "no value for parameter `{n}`"),
            ExprError::ParamDimension {
                name,
                expected,
                found,
            } => write!(
                f,
                "parameter `{name}` is a {} but was given a {}",
                expected.type_name(),
                found.type_name()
            ),
            ExprError::NonFiniteParam(n) => {
                write!(f, "parameter `{n}` was given a non-finite value")
            }
            ExprError::Arithmetic(m) => f.write_str(m),
        }
    }
}

/// The four binary operations.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Binary {
    Add,
    Sub,
    Mul,
    Div,
}

/// `a op b` exactly as the evaluator computes it.
fn apply_binary(op: Binary, a: Quantity, b: Quantity) -> Result<Quantity, ExprError> {
    match op {
        Binary::Add => a.checked_add(b),
        Binary::Sub => a.checked_sub(b),
        Binary::Mul => a.checked_mul(b),
        Binary::Div => a.checked_div(b),
    }
    .map_err(|e| ExprError::Arithmetic(e.message))
}

/// `-a` exactly as the evaluator computes it.
fn apply_neg(a: Quantity) -> Quantity {
    Quantity::new(-a.value, a.dim)
}

/// `func(args)` through the evaluator's own math table.
fn apply_call(func: Func, args: &[Quantity]) -> Result<Quantity, ExprError> {
    match math_builtin(func.builtin_name(), args) {
        Some(Ok(q)) => Ok(q),
        Some(Err(MathError::Domain(m) | MathError::Signature(m))) => Err(ExprError::Arithmetic(m)),
        None => Err(ExprError::Arithmetic(format!(
            "`{}` is not a math builtin",
            func.builtin_name()
        ))),
    }
}

/// How many characters [`ExprArena::display`] prints before it stops with `…` (a DAG
/// with sharing can print exponentially long as a tree).
pub const DISPLAY_LIMIT: usize = 4096;

/// The hash-consed expression arena (see the module docs).
#[derive(Clone, Default, PartialEq)]
pub struct ExprArena {
    nodes: Vec<ExprNode>,
    index: BTreeMap<NodeKey, ExprId>,
}

/// Renders the nodes only (the hash-cons index is derived from them).
impl fmt::Debug for ExprArena {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("ExprArena")
            .field("nodes", &self.nodes)
            .finish()
    }
}

impl ExprArena {
    /// An empty arena.
    pub fn new() -> Self {
        ExprArena::default()
    }

    /// The number of nodes.
    pub fn len(&self) -> usize {
        self.nodes.len()
    }

    /// Whether the arena holds no node.
    pub fn is_empty(&self) -> bool {
        self.nodes.is_empty()
    }

    /// Every node, in creation (= topological) order.
    pub fn nodes(&self) -> &[ExprNode] {
        &self.nodes
    }

    /// Every node's id, in creation order (index-aligned with [`Self::nodes`]).
    pub fn ids(&self) -> impl Iterator<Item = ExprId> {
        (0..self.nodes.len() as u32).map(ExprId)
    }

    /// The node `id` names, if any.
    pub fn get(&self, id: ExprId) -> Option<&ExprNode> {
        self.nodes.get(id.index())
    }

    /// The value of node `id` at the recorded parameter point.
    pub fn value(&self, id: ExprId) -> Option<Quantity> {
        self.get(id).map(|n| n.value)
    }

    /// Intern `node` under `key`: the existing id when an equal node exists, else a new
    /// node holding `value`.
    fn intern(&mut self, key: NodeKey, node: Node, value: Quantity) -> Result<ExprId, ExprError> {
        if let Some(&id) = self.index.get(&key) {
            return Ok(id);
        }
        let id = ExprId(u32::try_from(self.nodes.len()).map_err(|_| ExprError::Full)?);
        self.nodes.push(ExprNode {
            node,
            dim: value.dim,
            value,
        });
        self.index.insert(key, id);
        Ok(id)
    }

    fn operand(&self, id: ExprId) -> Result<Quantity, ExprError> {
        self.value(id).ok_or(ExprError::UnknownNode(id))
    }

    /// The parameter `name`, bound to `value` at the recorded point. Declaring it again
    /// with the same value returns the same node; with another value or dimension it is
    /// [`ExprError::ParamRedeclared`].
    pub fn param(&mut self, name: &str, value: Quantity) -> Result<ExprId, ExprError> {
        if let Some(&id) = self.index.get(&NodeKey::Param(name.to_string())) {
            return match self.value(id) {
                Some(v) if same_quantity(v, value) => Ok(id),
                _ => Err(ExprError::ParamRedeclared(name.to_string())),
            };
        }
        self.intern(
            NodeKey::Param(name.to_string()),
            Node::Param {
                name: name.to_string(),
                dim: value.dim,
            },
            value,
        )
    }

    /// The constant `q`.
    pub fn constant(&mut self, q: Quantity) -> Result<ExprId, ExprError> {
        self.intern(NodeKey::Const(q.value.to_bits(), q.dim), Node::Const(q), q)
    }

    fn binary(&mut self, op: Binary, a: ExprId, b: ExprId) -> Result<ExprId, ExprError> {
        let value = apply_binary(op, self.operand(a)?, self.operand(b)?)?;
        let (key, node) = match op {
            Binary::Add => (NodeKey::Add(a, b), Node::Add(a, b)),
            Binary::Sub => (NodeKey::Sub(a, b), Node::Sub(a, b)),
            Binary::Mul => (NodeKey::Mul(a, b), Node::Mul(a, b)),
            Binary::Div => (NodeKey::Div(a, b), Node::Div(a, b)),
        };
        self.intern(key, node, value)
    }

    /// `a + b` (an error when it fails at the recorded point, as the evaluator's would).
    pub fn add(&mut self, a: ExprId, b: ExprId) -> Result<ExprId, ExprError> {
        self.binary(Binary::Add, a, b)
    }

    /// `a - b`.
    pub fn sub(&mut self, a: ExprId, b: ExprId) -> Result<ExprId, ExprError> {
        self.binary(Binary::Sub, a, b)
    }

    /// `a * b`.
    pub fn mul(&mut self, a: ExprId, b: ExprId) -> Result<ExprId, ExprError> {
        self.binary(Binary::Mul, a, b)
    }

    /// `a / b`.
    pub fn div(&mut self, a: ExprId, b: ExprId) -> Result<ExprId, ExprError> {
        self.binary(Binary::Div, a, b)
    }

    /// `-a`.
    pub fn neg(&mut self, a: ExprId) -> Result<ExprId, ExprError> {
        let value = apply_neg(self.operand(a)?);
        self.intern(NodeKey::Neg(a), Node::Neg(a), value)
    }

    /// `func(args)`.
    pub fn call(&mut self, func: Func, args: &[ExprId]) -> Result<ExprId, ExprError> {
        let qs = args
            .iter()
            .map(|&a| self.operand(a))
            .collect::<Result<Vec<_>, _>>()?;
        let value = apply_call(func, &qs)?;
        self.intern(
            NodeKey::Call(func, args.to_vec()),
            Node::Call {
                func,
                args: args.to_vec(),
            },
            value,
        )
    }

    /// The value of `id` with the parameters bound to `params` (by name). Evaluates the
    /// DAG once per node (shared operands are not re-evaluated); for many ids at one
    /// point, reuse one [`ExprEval`].
    pub fn evaluate(
        &self,
        id: ExprId,
        params: &BTreeMap<String, Quantity>,
    ) -> Result<Quantity, ExprError> {
        ExprEval::new(self, params).value(id)
    }

    /// The names of the parameters `id` reads, sorted.
    pub fn reads(&self, id: ExprId) -> BTreeSet<String> {
        let mut out = BTreeSet::new();
        let mut seen = vec![false; self.nodes.len()];
        let mut stack = vec![id];
        while let Some(i) = stack.pop() {
            let (Some(n), Some(s)) = (self.get(i), seen.get_mut(i.index())) else {
                continue;
            };
            if std::mem::replace(s, true) {
                continue;
            }
            match &n.node {
                Node::Param { name, .. } => {
                    out.insert(name.clone());
                }
                other => other.for_each_operand(|c| stack.push(c)),
            }
        }
        out
    }

    /// The deterministic, target-neutral rendering of `id` (infix, left-associative,
    /// parenthesized exactly where the tree needs it; a constant in its canonical unit),
    /// at most [`DISPLAY_LIMIT`] characters.
    pub fn display(&self, id: ExprId) -> String {
        self.display_limited(id, DISPLAY_LIMIT)
    }

    /// [`Self::display`] stopping (with a trailing `…`) once `limit` bytes are written.
    pub fn display_limited(&self, id: ExprId, limit: usize) -> String {
        enum Piece {
            Node(ExprId, bool),
            Text(&'static str),
        }
        let mut out = String::new();
        let mut work = vec![Piece::Node(id, false)];
        while let Some(piece) = work.pop() {
            if out.len() >= limit {
                out.push('…');
                break;
            }
            let (id, paren) = match piece {
                Piece::Text(s) => {
                    out.push_str(s);
                    continue;
                }
                Piece::Node(id, paren) => (id, paren),
            };
            let Some(n) = self.get(id) else {
                out.push_str("<?>");
                continue;
            };
            if paren {
                out.push('(');
                work.push(Piece::Text(")"));
            }
            let infix = match &n.node {
                Node::Param { name, .. } => {
                    out.push_str(name);
                    None
                }
                Node::Const(q) => {
                    out.push_str(&format_const(*q));
                    None
                }
                Node::Add(a, b) => Some((*a, " + ", *b, 1)),
                Node::Sub(a, b) => Some((*a, " - ", *b, 1)),
                Node::Mul(a, b) => Some((*a, " * ", *b, 2)),
                Node::Div(a, b) => Some((*a, " / ", *b, 2)),
                Node::Neg(a) => {
                    out.push('-');
                    work.push(Piece::Node(*a, self.precedence(*a) <= 3));
                    None
                }
                Node::Call { func, args } => {
                    out.push_str(func.builtin_name());
                    out.push('(');
                    work.push(Piece::Text(")"));
                    for (i, a) in args.iter().enumerate().rev() {
                        work.push(Piece::Node(*a, false));
                        if i > 0 {
                            work.push(Piece::Text(", "));
                        }
                    }
                    None
                }
            };
            if let Some((a, op, b, prec)) = infix {
                // Left-associative: the right operand of an equal precedence is
                // parenthesized, so the printed tree is exactly the stored one.
                work.push(Piece::Node(b, self.precedence(b) <= prec));
                work.push(Piece::Text(op));
                work.push(Piece::Node(a, self.precedence(a) < prec));
            }
        }
        out
    }

    /// The printing precedence of node `id`: `+ -` 1, `* /` 2, a negation (or a negative
    /// constant) 3, an atom 4.
    fn precedence(&self, id: ExprId) -> u8 {
        match self.get(id).map(|n| &n.node) {
            Some(Node::Add(..) | Node::Sub(..)) => 1,
            Some(Node::Mul(..) | Node::Div(..)) => 2,
            Some(Node::Neg(_)) => 3,
            Some(Node::Const(q)) if q.value.is_sign_negative() => 3,
            _ => 4,
        }
    }
}

/// A constant as the printer shows it: a whole number without a fraction, any other in
/// Rust's shortest round-trip form, then the dimension's canonical unit (none for a
/// count or a ratio).
fn format_const(q: Quantity) -> String {
    let v = q.value;
    let num = if v == 0.0 && v.is_sign_negative() {
        "-0".to_string()
    } else if v.fract() == 0.0 && v.abs() < 1e15 {
        format!("{}", v as i64)
    } else {
        format!("{v:?}")
    };
    if q.dim.is_scalar_like() {
        num
    } else {
        format!("{num}{}", q.dim.canonical_unit())
    }
}

/// Whether two quantities are bit-identical (value bits and dimension).
pub(crate) fn same_quantity(a: Quantity, b: Quantity) -> bool {
    a.dim == b.dim && a.value.to_bits() == b.value.to_bits()
}

/// A memoized evaluation of one arena at one parameter point: each node is computed at
/// most once however many ids are asked for. Iterative (no recursion, so no expression
/// depth can overflow the stack).
pub struct ExprEval<'a> {
    arena: &'a ExprArena,
    params: &'a BTreeMap<String, Quantity>,
    memo: Vec<Option<Result<Quantity, ExprError>>>,
}

impl<'a> ExprEval<'a> {
    /// An evaluation of `arena` with the parameters bound to `params`.
    pub fn new(arena: &'a ExprArena, params: &'a BTreeMap<String, Quantity>) -> Self {
        ExprEval {
            arena,
            params,
            memo: vec![None; arena.len()],
        }
    }

    /// The value of `id` at this point.
    pub fn value(&mut self, id: ExprId) -> Result<Quantity, ExprError> {
        let arena = self.arena;
        if arena.get(id).is_none() {
            return Err(ExprError::UnknownNode(id));
        }
        let mut stack = vec![id];
        while let Some(&top) = stack.last() {
            let i = top.index();
            if self.memo.get(i).is_some_and(Option::is_some) {
                stack.pop();
                continue;
            }
            let Some(n) = arena.get(top) else {
                return Err(ExprError::UnknownNode(top));
            };
            // Operands first (each has a smaller id, so this terminates).
            let mut pending = false;
            let memo = &self.memo;
            n.node.for_each_operand(|c| {
                if memo.get(c.index()).is_some_and(Option::is_none) {
                    stack.push(c);
                    pending = true;
                }
            });
            if pending {
                continue;
            }
            let v = self.compute(&n.node);
            if let Some(slot) = self.memo.get_mut(i) {
                *slot = Some(v);
            }
            stack.pop();
        }
        self.memo
            .get(id.index())
            .cloned()
            .flatten()
            .unwrap_or(Err(ExprError::UnknownNode(id)))
    }

    /// One node from its (already memoized) operands.
    fn compute(&self, node: &Node) -> Result<Quantity, ExprError> {
        let arg = |c: &ExprId| -> Result<Quantity, ExprError> {
            self.memo
                .get(c.index())
                .cloned()
                .flatten()
                .unwrap_or(Err(ExprError::UnknownNode(*c)))
        };
        match node {
            // A `Count` and a ratio are one scalar group: a parameter declared
            // `Dimensionless` with a bare-number default runs as a `Count`, pinned as a
            // ratio — the evaluator takes either as given, and so does this.
            Node::Param { name, dim } => match self.params.get(name) {
                Some(q) if q.dim != *dim && !(q.dim.is_scalar_like() && dim.is_scalar_like()) => {
                    Err(ExprError::ParamDimension {
                        name: name.clone(),
                        expected: *dim,
                        found: q.dim,
                    })
                }
                Some(q) if !q.value.is_finite() => Err(ExprError::NonFiniteParam(name.clone())),
                Some(q) => Ok(*q),
                None => Err(ExprError::MissingParam(name.clone())),
            },
            Node::Const(q) => Ok(*q),
            Node::Add(a, b) => apply_binary(Binary::Add, arg(a)?, arg(b)?),
            Node::Sub(a, b) => apply_binary(Binary::Sub, arg(a)?, arg(b)?),
            Node::Mul(a, b) => apply_binary(Binary::Mul, arg(a)?, arg(b)?),
            Node::Div(a, b) => apply_binary(Binary::Div, arg(a)?, arg(b)?),
            Node::Neg(a) => Ok(apply_neg(arg(a)?)),
            Node::Call { func, args } => {
                let qs = args.iter().map(arg).collect::<Result<Vec<_>, _>>()?;
                apply_call(*func, &qs)
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn at(pairs: &[(&str, Quantity)]) -> BTreeMap<String, Quantity> {
        pairs.iter().map(|(n, q)| (n.to_string(), *q)).collect()
    }

    #[test]
    fn hash_consing_merges_equal_nodes_only() {
        let mut a = ExprArena::new();
        let w = a.param("w", Quantity::mm(10.0)).unwrap();
        let two = a.constant(Quantity::count(2.0)).unwrap();
        let m1 = a.mul(w, two).unwrap();
        let m2 = a.mul(w, two).unwrap();
        assert_eq!(m1, m2);
        assert_eq!(a.len(), 3);
        // Operand order matters; `0.0` and `-0.0` are distinct constants.
        let m3 = a.mul(two, w).unwrap();
        assert_ne!(m1, m3);
        let z = a.constant(Quantity::mm(0.0)).unwrap();
        let nz = a.constant(Quantity::mm(-0.0)).unwrap();
        assert_ne!(z, nz);
        assert_eq!(a.param("w", Quantity::mm(10.0)).unwrap(), w);
        assert_eq!(
            a.param("w", Quantity::mm(11.0)),
            Err(ExprError::ParamRedeclared("w".into()))
        );
    }

    #[test]
    fn evaluate_reproduces_the_stored_values_and_follows_the_parameters() {
        let mut a = ExprArena::new();
        let w = a.param("w", Quantity::mm(10.0)).unwrap();
        let ang = a.param("a", Quantity::rad(0.5)).unwrap();
        let three = a.constant(Quantity::mm(3.0)).unwrap();
        let two = a.constant(Quantity::count(2.0)).unwrap();
        let e = a.mul(w, two).unwrap();
        let e = a.add(e, three).unwrap();
        let c = a.call(Func::Cos, &[ang]).unwrap();
        let e = a.mul(e, c).unwrap();
        let e = a.neg(e).unwrap();
        let base = at(&[("w", Quantity::mm(10.0)), ("a", Quantity::rad(0.5))]);
        for id in (0..a.len()).map(|i| ExprId(i as u32)) {
            let v = a.evaluate(id, &base).unwrap();
            assert!(same_quantity(v, a.value(id).unwrap()), "node {id:?}");
        }
        let moved = at(&[("w", Quantity::mm(20.0)), ("a", Quantity::rad(0.25))]);
        let v = a.evaluate(e, &moved).unwrap();
        assert_eq!(v.value, -((20.0 * 2.0 + 3.0) * 0.25f64.cos()));
        assert_eq!(v.dim, Dimension::Length);
        assert_eq!(a.display(e), "-((w * 2 + 3mm) * cos(a))");
        assert_eq!(
            a.reads(e).into_iter().collect::<Vec<_>>(),
            vec!["a".to_string(), "w".to_string()]
        );
    }

    #[test]
    fn evaluate_reports_errors_instead_of_values() {
        let mut a = ExprArena::new();
        let w = a.param("w", Quantity::mm(10.0)).unwrap();
        let five = a.constant(Quantity::mm(5.0)).unwrap();
        let d = a.sub(w, five).unwrap();
        let q = a.div(five, d).unwrap();
        // w = 5mm divides by zero, exactly like the evaluator.
        let e = a.evaluate(q, &at(&[("w", Quantity::mm(5.0))]));
        assert!(matches!(e, Err(ExprError::Arithmetic(_))), "{e:?}");
        assert_eq!(
            a.evaluate(q, &BTreeMap::new()),
            Err(ExprError::MissingParam("w".into()))
        );
        assert!(matches!(
            a.evaluate(q, &at(&[("w", Quantity::rad(1.0))])),
            Err(ExprError::ParamDimension { .. })
        ));
        // Building a node that fails at the recorded point is an error too.
        let zero = a.sub(w, w).unwrap();
        assert!(a.div(w, zero).is_err());
    }

    #[test]
    fn a_doubling_dag_evaluates_and_prints_in_bounded_work() {
        let mut a = ExprArena::new();
        let mut e = a.param("w", Quantity::mm(1.0)).unwrap();
        for _ in 0..60 {
            e = a.add(e, e).unwrap();
        }
        assert_eq!(a.len(), 61);
        let v = a.evaluate(e, &at(&[("w", Quantity::mm(1.0))])).unwrap();
        assert_eq!(v.value, 2f64.powi(60));
        let s = a.display_limited(e, 200);
        assert!(s.len() < 220 && s.ends_with('…'), "{s}");
    }

    #[test]
    fn the_printer_keeps_the_tree_shape() {
        let mut a = ExprArena::new();
        let x = a.param("x", Quantity::mm(1.0)).unwrap();
        let y = a.param("y", Quantity::mm(2.0)).unwrap();
        let z = a.param("z", Quantity::mm(3.0)).unwrap();
        let xy = a.sub(x, y).unwrap();
        let l = a.sub(xy, z).unwrap();
        let yz = a.sub(y, z).unwrap();
        let r = a.sub(x, yz).unwrap();
        assert_eq!(a.display(l), "x - y - z");
        assert_eq!(a.display(r), "x - (y - z)");
        let m = a.call(Func::Max, &[x, yz]).unwrap();
        assert_eq!(a.display(m), "max(x, y - z)");
        let half = a.constant(Quantity::ratio(0.5)).unwrap();
        let s = a.mul(half, l).unwrap();
        assert_eq!(a.display(s), "0.5 * (x - y - z)");
        assert_eq!(Func::from_builtin("atan2"), None);
        assert_eq!(Func::from_builtin("sqrt"), Some(Func::Sqrt));
    }
}
