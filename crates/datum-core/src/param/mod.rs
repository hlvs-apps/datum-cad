//! PARAMETRIC tracking (parametric export, Phase 1): which expression over the part
//! function's parameters every number of an evaluation is.
//!
//! The ordinary evaluator reduces every number to a plain [`Quantity`]; by the time the
//! IR exists, "this 83 mm is `w * 2 + 3mm`" is gone. In PARAMETRIC mode
//! ([`compile_parametric`]) the evaluator SHADOWS each number with a [`Sym`]: the value
//! is either a constant, an expression node of an [`ExprArena`] over the parameters, or
//! untracked. Booleans (the results of comparisons) carry the [`Cond`] they were
//! decided by, and every control-flow decision that a parameter-dependent value made is
//! recorded as a [`Guard`]. The result is the IR's [`ParamRecord`] sidecar
//! ([`crate::ir::Design::param`]) — `None` on every ordinary compile, and read by
//! nothing else yet.
//!
//! ## The correctness bar
//!
//! An expression is NEVER wrong: evaluated at the parameter values the evaluator ran
//! with, it reproduces the evaluator's number BIT FOR BIT. That holds by construction —
//! a node's value is recomputed by the very [`Quantity`] operation the evaluator ran —
//! and is CHECKED on every node built: an operand whose recorded value is not the
//! evaluator's operand, or a node whose value is not the evaluator's result, makes the
//! value untracked instead ([`ParamRecord::dropped`] counts those; it is 0 unless the
//! tracker has a bug). Whatever cannot be followed exactly is [`Sym::Untracked`], never
//! an approximation.
//!
//! What is tracked: binary / unary arithmetic, the math builtins of [`Func`], `let`,
//! user function calls (arguments → parameters → the returned value, defaults
//! included), struct literal fields and `s.field` reads, lists, tuples, indexing,
//! comprehension elements and `for` bodies. A loop variable over a range is a CONSTANT
//! per iteration (`i * spacing` stays symbolic in `spacing`). A literal, a material
//! property, a standard part's tabulated dimension, `standard_gravity()`, `len(xs)` and a
//! process setting read (`fdm.running_clearance`) are constants — unless a settings
//! literal sets that field, then the read is untracked. Everything else a builtin
//! computes (a joint's sized dimension, `center_distance`, `atan2`, `hypot`, …) is
//! untracked.
//!
//! ## IR numbers: bindings and the perturbation check
//!
//! Every geometry-defining number the IR stores is a [`Slot`] ([`slots`]); the builtin
//! that stores it records a [`Binding`] of its tracking at that point — exactly one per
//! slot ([`coverage`]). [`check_bindings`] re-runs the evaluator with each free
//! parameter moved and reports the structural parameters, the FROZEN numbers (they
//! move with a parameter but are not tracked, `W0901`) and any wrong expression (an
//! internal error, `E0902`) in a [`DependencyReport`].
//!
//! ## Validity: guards and structural parameters
//!
//! An expression describes its value for every parameter point at which the run takes
//! the same decisions. Each decision is a [`Guard`]: an `if` condition, a `for` /
//! comprehension range bound, a list index and a `require` / `ensure` whose operands
//! depend on a parameter (or on an untracked value — then the guard has no condition:
//! it may or may not depend on one). A constant decision records nothing. Under the
//! recorded guards every constant really is constant: a list's length is fixed by the
//! range bounds of the comprehensions that built it (each a guard when not constant),
//! which is why `len(xs)` is a constant.
//!
//! A parameter that reaches a range bound or an index (directly, or through a
//! `Dimensionless` / `Count` conversion such as `w / 5mm`) is STRUCTURAL
//! ([`ParamDecl::structural`]): changing it changes how much geometry there is, not
//! just its size.
//!
//! ## Cost
//!
//! Tracking is off on every ordinary compile (no node is ever built). In parametric
//! mode every expression node created charges one step of evaluator fuel (as does every
//! new guard) — a node is O(1) work — and an arena past [`MAX_EXPR_NODES`] nodes (or a
//! record past [`MAX_GUARDS`] guards) is the localized error `E0901`, never an
//! unbounded allocation.

pub mod build_check;
pub mod check;
pub mod expr;
pub(crate) mod frame;
pub mod slots;
mod text_widths;

pub use build_check::check_against_build;
pub use check::{check_bindings, check_bindings_only, DependencyReport};
pub use expr::{ExprArena, ExprError, ExprEval, ExprId, ExprNode, Func, Node, DISPLAY_LIMIT};
pub use slots::{ir_numbers, Slot};

use std::collections::{BTreeMap, BTreeSet};

use crate::ast::Program;
use crate::configure::{ArgModel, ConfigureTarget};
use crate::diag::{Diagnostic, SourceFile};
use crate::eval::call_texts::CallTexts;
use crate::ir::{Design, ProfileId, ShapeId};
use crate::pipeline::CompileInput;
use crate::span::Span;
use crate::units::{Dimension, Quantity};

/// The most expression nodes one parametric evaluation may build (`E0901` past it).
pub const MAX_EXPR_NODES: usize = 100_000;

/// The most guards one parametric evaluation may record (`E0901` past it).
pub const MAX_GUARDS: usize = 100_000;

/// How the evaluator tracks one runtime value.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Sym<T> {
    /// Not followed: the value may depend on a parameter in a way no expression records.
    Untracked,
    /// Independent of every parameter (under the recorded guards): its value is its own
    /// expression.
    Const,
    /// Tracked: `T` reproduces the value from the parameters.
    Tracked(T),
    /// Tracked as long as every text keeps the letters it has now: `T` holds the width of one
    /// (`text_width`), which no expression gives, as a constant. Right for a decision in a model
    /// that draws the letters as they are ([`Guard::text_width`]); a number of the design is
    /// untracked with it.
    WithLetters(T),
}

impl<T: Copy> Sym<T> {
    /// The tracked payload, if any.
    pub fn tracked(self) -> Option<T> {
        match self {
            Sym::Tracked(t) => Some(t),
            _ => None,
        }
    }

    /// The tracking of a number the design stores: its letters may change.
    fn stored(self) -> Self {
        match self {
            Sym::WithLetters(_) => Sym::Untracked,
            s => s,
        }
    }
}

/// A comparison operator of a [`Cond`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum CmpOp {
    Lt,
    Le,
    Gt,
    Ge,
    /// datum's `==`: the tolerance band of [`crate::units::quantity_approx_eq`].
    Eq,
    /// Exact equality of the magnitudes: a value that fixed a structure (a range bound,
    /// an index) must stay EXACTLY what it was.
    Exact,
}

impl CmpOp {
    /// The operator as written (`Exact` prints as `===`).
    pub fn symbol(self) -> &'static str {
        match self {
            CmpOp::Lt => "<",
            CmpOp::Le => "<=",
            CmpOp::Gt => ">",
            CmpOp::Ge => ">=",
            CmpOp::Eq => "==",
            CmpOp::Exact => "===",
        }
    }

    /// `a op b` exactly as the evaluator decides it; `None` when the dimensions cannot
    /// be compared (the evaluator's `E0306`).
    pub fn holds(self, a: Quantity, b: Quantity) -> Option<bool> {
        a.dim.add_sub(b.dim)?;
        Some(match self {
            CmpOp::Lt => a.value < b.value,
            CmpOp::Le => a.value <= b.value,
            CmpOp::Gt => a.value > b.value,
            CmpOp::Ge => a.value >= b.value,
            CmpOp::Eq => crate::units::quantity_approx_eq(a, b),
            CmpOp::Exact => a.value == b.value,
        })
    }
}

/// A comparison of two expressions (a constant side is a [`Node::Const`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct Cond {
    pub op: CmpOp,
    pub lhs: ExprId,
    pub rhs: ExprId,
}

impl Cond {
    /// Whether the comparison holds at the point `eval` evaluates.
    pub fn evaluate(&self, eval: &mut ExprEval<'_>) -> Result<bool, ExprError> {
        let a = eval.value(self.lhs)?;
        let b = eval.value(self.rhs)?;
        self.op.holds(a, b).ok_or_else(|| {
            ExprError::Arithmetic(format!(
                "cannot compare {} with {}: incompatible dimensions",
                a.dim.type_name(),
                b.dim.type_name()
            ))
        })
    }

    /// Whether it holds at the arena's recorded point.
    fn holds_recorded(&self, arena: &ExprArena) -> Option<bool> {
        self.op
            .holds(arena.value(self.lhs)?, arena.value(self.rhs)?)
    }

    /// `lhs op rhs`, printed with [`ExprArena::display`].
    pub fn display(&self, arena: &ExprArena) -> String {
        format!(
            "{} {} {}",
            arena.display(self.lhs),
            self.op.symbol(),
            arena.display(self.rhs)
        )
    }
}

/// What a [`Guard`] decided.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum GuardKind {
    /// An `if` condition: which branch ran.
    IfBranch,
    /// A `for` range bound (`lo` or `hi` of `lo..hi`).
    LoopBound,
    /// A list comprehension's range bound.
    ComprehensionBound,
    /// A list index `xs[i]`: which element was read.
    Index,
    /// A number of a path segment that is `0` for the shape it has (a line's turn and bend, a
    /// turn's bend): any other value is another shape.
    SegmentShape,
    /// The local tooth clocking used by a rack drive's phase check.
    RackPhase,
    /// A `require(...)` predicate.
    Require,
    /// An `ensure(...)` predicate.
    Ensure,
}

impl GuardKind {
    /// Whether a parameter reaching this decision is STRUCTURAL (fixes how many / which
    /// elements there are).
    pub fn is_structural(self) -> bool {
        matches!(
            self,
            GuardKind::LoopBound
                | GuardKind::ComprehensionBound
                | GuardKind::Index
                | GuardKind::SegmentShape
        )
    }
}

/// One decision of the run that depended on a parameter-dependent (or untracked) value.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Guard {
    pub kind: GuardKind,
    /// The comparison that decided it — `outcome` is what it evaluated to. A range bound
    /// or an index is `bound === value` (outcome `true`). `None`: the deciding value was
    /// UNTRACKED, so the guard cannot be evaluated symbolically (it may or may not
    /// depend on a parameter; only a re-run tells).
    pub cond: Option<Cond>,
    /// Whether the condition holds the width of a text as a constant ([`Sym::WithLetters`]).
    pub text_width: bool,
    pub outcome: bool,
    /// The deciding expression in the source.
    pub span: Span,
}

/// How a part-function parameter was bound in the run.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ParamKind {
    /// Given a value (pinned, or its constant default): its own [`Node::Param`] leaf.
    Free { leaf: ExprId },
    /// Unpinned, computed by its default formula from EARLIER parameters; `expr` is that
    /// formula's tracking (a tracked expression over the free parameters, or untracked). A
    /// parameter whose formula reads none (`five() + 2mm`) is [`Self::Free`].
    Derived { expr: Sym<ExprId> },
}

/// Where a part-function parameter's value in the run came from.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ParamOrigin {
    /// Its constant default (not pinned, not passed by the emitted call).
    Default,
    /// Pinned by the caller (`--set`).
    Pinned,
    /// The argument `fn main`'s emitted call passes. `computed`: the argument's source
    /// text when it is not a number literal (`2 * base`) — evaluated in `main`, so the
    /// export holds its value at export.
    Emitted { computed: Option<String> },
    /// Computed by its default formula, from the earlier parameters if it reads any.
    Derived,
}

/// One parameter of the part function.
#[derive(Clone, Debug, PartialEq)]
pub struct ParamDecl {
    pub name: String,
    /// The DECLARED dimension (`w: Length` → `Length`).
    pub dim: Dimension,
    /// The value the run bound it to. (A `Count` and a ratio are one scalar group: a
    /// `Dimensionless` parameter with a bare-number default runs as a `Count`.)
    pub value: Quantity,
    /// Its declared default as [`crate::configure::discover_args`] const-evaluates it
    /// (`None`: no default, or one that does not reduce to a constant).
    pub default: Option<Quantity>,
    pub kind: ParamKind,
    /// Whether it reaches a range bound or an index (see the module docs).
    pub structural: bool,
    /// Where its value came from.
    pub origin: ParamOrigin,
    /// The author's DESCRIPTION (its `///` doc comment, [`crate::configure::ArgRow`]).
    pub description: Option<String>,
    /// Of a flattened struct / context row: the description of its group.
    pub group: Option<String>,
    /// Where it is declared ([`crate::configure::ArgRow::declared_at`]).
    pub declared_at: Option<Span>,
}

/// One IR number ([`Slot`]) bound to its tracking, recorded by the builtin at the point
/// it stores the number: `Tracked` its expression over the parameters, `Const`
/// independent of them, `Untracked` a number the builtin derived itself (a joint's sized
/// dimension, a located interface's mate frame, …) or that was computed from an
/// untracked value. A stored number that is not bit for bit the value it was bound from
/// is bound untracked — a binding is never wrong.
#[derive(Clone, Debug, PartialEq)]
pub struct Binding {
    pub slot: Slot,
    pub sym: Sym<ExprId>,
    /// The builtin call that stored the number.
    pub span: Span,
}

/// What one text was made from that a `text_profile` set or a `text_width` measured
/// ([`ParamRecord::texts`]).
#[derive(Clone, Debug, PartialEq)]
pub struct TextNumbers {
    /// The profile of a `text_profile`, `None` for a `text_width`.
    pub profile: Option<ProfileId>,
    /// The numbers printed in the text and the sizes of its letters, each with its tracking. No
    /// expression drives a letter, so a parameter any of them reads changes the text without the
    /// export following it. An `Untracked` one may depend on any parameter: its value here moves with
    /// it exactly, the printed text only from one rounding step to the next.
    pub numbers: Vec<(Quantity, Sym<ExprId>)>,
    /// The builtin call.
    pub span: Span,
}

/// How the bindings of a record cover the IR's slots ([`coverage`]).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Coverage {
    /// Slots the IR holds that no binding names (a builtin forgot to record one).
    pub unbound: Vec<Slot>,
    /// Slots bound more than once.
    pub duplicate: Vec<Slot>,
    /// Bindings naming a slot the IR does not hold.
    pub stray: Vec<Slot>,
}

impl Coverage {
    /// Whether every slot has exactly one binding and every binding a slot.
    pub fn is_complete(&self) -> bool {
        self.unbound.is_empty() && self.duplicate.is_empty() && self.stray.is_empty()
    }
}

/// How `design`'s parametric record covers its slots ([`slots::ir_numbers`]): every
/// slot must have EXACTLY ONE binding. A design without a record covers nothing.
pub fn coverage(design: &Design) -> Coverage {
    let slots: Vec<Slot> = ir_numbers(design).into_iter().map(|(s, _)| s).collect();
    let mut count: BTreeMap<&Slot, usize> = BTreeMap::new();
    if let Some(rec) = &design.param {
        for b in &rec.bindings {
            *count.entry(&b.slot).or_default() += 1;
        }
    }
    let present: BTreeSet<&Slot> = slots.iter().collect();
    Coverage {
        unbound: slots
            .iter()
            .filter(|s| !count.contains_key(s))
            .cloned()
            .collect(),
        duplicate: count
            .iter()
            .filter(|(_, n)| **n > 1)
            .map(|(s, _)| (*s).clone())
            .collect(),
        stray: count
            .keys()
            .filter(|s| !present.contains(*s))
            .map(|s| (*s).clone())
            .collect(),
    }
}

/// The parametric sidecar of a [`Design`] ([`crate::ir::Design::param`]).
#[derive(Clone, Debug, PartialEq)]
pub struct ParamRecord {
    /// The part function the run evaluated (its flat-program symbol).
    pub function: String,
    /// Every expression node built, in topological order.
    pub arena: ExprArena,
    /// The function's parameters, in declaration order.
    pub params: Vec<ParamDecl>,
    /// Every decision a parameter-dependent or untracked value made, in evaluation
    /// order, each recorded once.
    pub guards: Vec<Guard>,
    /// Every IR number's tracking, in the order the builtins stored them: exactly one
    /// per slot of [`slots::ir_numbers`] ([`coverage`]).
    pub bindings: Vec<Binding>,
    /// What each text was made from, in the order of the calls.
    pub texts: Vec<TextNumbers>,
    /// Values made untracked because their expression did not reproduce the
    /// evaluator's number bit for bit — the safety net of the correctness bar. Always
    /// 0 unless the tracker has a bug.
    pub dropped: u64,
}

impl ParamRecord {
    /// The parameter point of the run: every FREE parameter's value, by name — what
    /// [`ExprArena::evaluate`] needs to reproduce the recorded values.
    pub fn point(&self) -> BTreeMap<String, Quantity> {
        self.params
            .iter()
            .filter(|p| matches!(p.kind, ParamKind::Free { .. }))
            .map(|p| (p.name.clone(), p.value))
            .collect()
    }

    /// The parameter `name`, if the function has one.
    pub fn param(&self, name: &str) -> Option<&ParamDecl> {
        self.params.iter().find(|p| p.name == name)
    }

    /// The free parameters the tracked numbers of `text` read, sorted.
    pub fn text_reads(&self, text: &TextNumbers) -> BTreeSet<String> {
        text.numbers
            .iter()
            .filter_map(|(_, sym)| sym.tracked())
            .flat_map(|id| self.arena.reads(id))
            .collect()
    }

    /// The bindings by slot (the first, should a slot be bound twice).
    pub fn binding_map(&self) -> BTreeMap<&Slot, &Binding> {
        let mut out = BTreeMap::new();
        for b in &self.bindings {
            out.entry(&b.slot).or_insert(b);
        }
        out
    }
}

/// An operation the evaluator performed on numbers (what [`ParamState::combine`]
/// records).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Op {
    Add,
    Sub,
    Mul,
    Div,
    Neg,
    Call(Func),
    /// A function no node expresses (`atan2`, `hypot`): untracked unless constant.
    Opaque,
}

/// The tracker's state during one parametric evaluation (owned by the evaluator).
#[derive(Debug)]
pub(crate) struct ParamState {
    function: String,
    arena: ExprArena,
    params: Vec<ParamDecl>,
    guards: Vec<Guard>,
    guard_keys: BTreeSet<(GuardKind, Option<Cond>, bool, Span)>,
    bindings: Vec<Binding>,
    bound: BTreeSet<Slot>,
    /// Each bound slot's FIRST tracking (what a later builtin reads back, e.g. a located
    /// interface's frame from its locator's `move` numbers).
    syms: BTreeMap<Slot, Sym<ExprId>>,
    texts: Vec<TextNumbers>,
    /// What to add to the width of a text (mm), by its place in `texts`: a check that asks what
    /// holds the width ([`text_widths`]) moves it.
    moved_widths: BTreeMap<usize, f64>,
    dropped: u64,
}

impl ParamState {
    pub(crate) fn new(function: &str) -> Self {
        ParamState {
            function: function.to_string(),
            arena: ExprArena::new(),
            params: Vec::new(),
            guards: Vec::new(),
            guard_keys: BTreeSet::new(),
            bindings: Vec::new(),
            bound: BTreeSet::new(),
            syms: BTreeMap::new(),
            texts: Vec::new(),
            moved_widths: BTreeMap::new(),
            dropped: 0,
        }
    }

    /// The same state, with these widths moved.
    pub(crate) fn with_moved_widths(mut self, moved: &BTreeMap<usize, f64>) -> Self {
        self.moved_widths.clone_from(moved);
        self
    }

    /// Bind `slot` (recorded even when it is bound already — [`coverage`] reports it).
    pub(crate) fn bind(&mut self, slot: Slot, sym: Sym<ExprId>, span: Span) {
        let sym = sym.stored();
        self.bound.insert(slot.clone());
        self.syms.entry(slot.clone()).or_insert(sym);
        self.bindings.push(Binding { slot, sym, span });
    }

    /// Record what the text of `profile` was made from, or one that is measured. What to add to its
    /// width.
    pub(crate) fn text(
        &mut self,
        profile: Option<ProfileId>,
        numbers: Vec<(Quantity, Sym<ExprId>)>,
        span: Span,
    ) -> f64 {
        let moved = self.moved_widths.get(&self.texts.len()).copied();
        let numbers = numbers.into_iter().map(|(q, s)| (q, s.stored())).collect();
        self.texts.push(TextNumbers {
            profile,
            numbers,
            span,
        });
        moved.unwrap_or(0.0)
    }

    /// The tracking `slot` was (first) bound with, if it is bound.
    pub(crate) fn sym_of(&self, slot: &Slot) -> Option<Sym<ExprId>> {
        self.syms.get(slot).copied()
    }

    /// Whether `slot` has a binding.
    pub(crate) fn is_bound(&self, slot: &Slot) -> bool {
        self.bound.contains(slot)
    }

    /// How many expression nodes exist.
    pub(crate) fn nodes(&self) -> usize {
        self.arena.len()
    }

    /// How many guards are recorded.
    pub(crate) fn guard_count(&self) -> usize {
        self.guards.len()
    }

    /// The `Param` leaf of a free parameter bound to `value`.
    pub(crate) fn leaf(&mut self, name: &str, value: Quantity) -> Sym<ExprId> {
        match self.arena.param(name, value) {
            Ok(id) => Sym::Tracked(id),
            Err(_) => {
                self.dropped += 1;
                Sym::Untracked
            }
        }
    }

    /// The width `q` of a text whose letters depend on a parameter.
    pub(crate) fn width(&mut self, q: Quantity) -> Sym<ExprId> {
        self.arena
            .constant(q)
            .map_or(Sym::Untracked, Sym::WithLetters)
    }

    /// Record a parameter declaration (in declaration order).
    pub(crate) fn declare(
        &mut self,
        name: &str,
        value: Quantity,
        kind: ParamKind,
        origin: ParamOrigin,
    ) {
        let kind = match kind {
            ParamKind::Derived { expr } => ParamKind::Derived {
                expr: expr.stored(),
            },
            free => free,
        };
        self.params.push(ParamDecl {
            name: name.to_string(),
            dim: value.dim,
            value,
            default: None,
            kind,
            structural: false,
            origin,
            description: None,
            group: None,
            declared_at: None,
        });
    }

    /// The expression of an operand: its node when tracked (after checking the node
    /// still holds the operand's value bit for bit), a constant node when constant,
    /// `None` when untracked or stale.
    fn operand(&mut self, q: Quantity, s: Sym<ExprId>) -> Option<ExprId> {
        match s {
            Sym::Untracked => None,
            Sym::Const => self.arena.constant(q).ok(),
            Sym::Tracked(id) | Sym::WithLetters(id) => match self.arena.value(id) {
                Some(v) if expr::same_quantity(v, q) => Some(id),
                _ => {
                    self.dropped += 1;
                    None
                }
            },
        }
    }

    /// The tracking of `op(args)`, which the evaluator computed as `result`. Untracked
    /// if any operand is; constant if all are; otherwise the (interned) node — kept
    /// only if its recomputed value is `result` exactly — with letters if an operand is.
    pub(crate) fn combine(
        &mut self,
        op: Op,
        args: &[(Quantity, Sym<ExprId>)],
        result: Quantity,
    ) -> Sym<ExprId> {
        match join(args.iter().map(|(_, s)| *s)) {
            Some(s) => return s,
            None if op == Op::Opaque => return Sym::Untracked,
            None => {}
        }
        let mut ids = Vec::with_capacity(args.len());
        for &(q, s) in args {
            match self.operand(q, s) {
                Some(id) => ids.push(id),
                None => return Sym::Untracked,
            }
        }
        let built = match (op, ids.as_slice()) {
            (Op::Add, [a, b]) => self.arena.add(*a, *b),
            (Op::Sub, [a, b]) => self.arena.sub(*a, *b),
            (Op::Mul, [a, b]) => self.arena.mul(*a, *b),
            (Op::Div, [a, b]) => self.arena.div(*a, *b),
            (Op::Neg, [a]) => self.arena.neg(*a),
            (Op::Call(f), args) if args.len() == f.arity() => self.arena.call(f, args),
            _ => Err(ExprError::Arithmetic("operand count".to_string())),
        };
        match built {
            Ok(id)
                if self
                    .arena
                    .value(id)
                    .is_some_and(|v| expr::same_quantity(v, result)) =>
            {
                tracked(id, args.iter().map(|a| a.1))
            }
            _ => {
                self.dropped += 1;
                Sym::Untracked
            }
        }
    }

    /// The tracking of the comparison `a op b`, which the evaluator decided as
    /// `outcome`.
    pub(crate) fn condition(
        &mut self,
        op: CmpOp,
        a: (Quantity, Sym<ExprId>),
        b: (Quantity, Sym<ExprId>),
        outcome: bool,
    ) -> Sym<Cond> {
        if let Some(s) = join([a.1, b.1]) {
            return match s {
                Sym::Const => Sym::Const,
                _ => Sym::Untracked,
            };
        }
        let (Some(lhs), Some(rhs)) = (self.operand(a.0, a.1), self.operand(b.0, b.1)) else {
            return Sym::Untracked;
        };
        let cond = Cond { op, lhs, rhs };
        if cond.holds_recorded(&self.arena) == Some(outcome) {
            tracked(cond, [a.1, b.1])
        } else {
            self.dropped += 1;
            Sym::Untracked
        }
    }

    /// Record the decision `kind` taken by a boolean tracked as `cond` (nothing for a
    /// constant one). Returns whether a NEW guard was recorded (an identical decision at
    /// the same place is kept once).
    pub(crate) fn guard(
        &mut self,
        kind: GuardKind,
        cond: Sym<Cond>,
        outcome: bool,
        span: Span,
    ) -> bool {
        let text_width = matches!(cond, Sym::WithLetters(_));
        let cond = match cond {
            Sym::Const => return false,
            Sym::Untracked => None,
            Sym::Tracked(c) | Sym::WithLetters(c) => Some(c),
        };
        if !self.guard_keys.insert((kind, cond, outcome, span)) {
            return false;
        }
        self.guards.push(Guard {
            kind,
            cond,
            text_width,
            outcome,
            span,
        });
        true
    }

    /// Record that the number `q` (tracked as `s`) FIXED a structure — a range bound or
    /// an index: the guard `bound === q`.
    pub(crate) fn pin(&mut self, kind: GuardKind, q: Quantity, s: Sym<ExprId>, span: Span) -> bool {
        let cond = match s {
            Sym::Const => return false,
            Sym::Untracked | Sym::WithLetters(_) => Sym::Untracked,
            Sym::Tracked(_) => match (self.operand(q, s), self.arena.constant(q).ok()) {
                (Some(lhs), Some(rhs)) => Sym::Tracked(Cond {
                    op: CmpOp::Exact,
                    lhs,
                    rhs,
                }),
                _ => Sym::Untracked,
            },
        };
        self.guard(kind, cond, true, span)
    }

    /// The finished record: the structural flags are the parameters (and derived
    /// formulas) reachable from a structural guard's condition — one walk over the DAG.
    pub(crate) fn finish(self) -> ParamRecord {
        let mut seen = vec![false; self.arena.len()];
        let mut stack: Vec<ExprId> = self
            .guards
            .iter()
            .filter(|g| g.kind.is_structural())
            .filter_map(|g| g.cond)
            .flat_map(|c| [c.lhs, c.rhs])
            .collect();
        while let Some(id) = stack.pop() {
            match seen.get_mut(id.index()) {
                Some(s) if !*s => *s = true,
                _ => continue,
            }
            if let Some(n) = self.arena.get(id) {
                n.node.for_each_operand(|c| stack.push(c));
            }
        }
        let reached = |id: ExprId| seen.get(id.index()).copied().unwrap_or(false);
        let params = self
            .params
            .into_iter()
            .map(|mut p| {
                p.structural = match p.kind {
                    ParamKind::Free { leaf } => reached(leaf),
                    ParamKind::Derived {
                        expr: Sym::Tracked(e),
                    } => reached(e),
                    ParamKind::Derived { .. } => false,
                };
                p
            })
            .collect();
        ParamRecord {
            function: self.function,
            arena: self.arena,
            params,
            guards: self.guards,
            bindings: self.bindings,
            texts: self.texts,
            dropped: self.dropped,
        }
    }
}

/// The tracking of a value computed from operands tracked as `syms` when no node is
/// needed: untracked if any is, constant if all are; `None` when a node is needed (some
/// operand is tracked, none untracked; [`tracked`]).
pub(crate) fn join<T>(syms: impl IntoIterator<Item = Sym<T>>) -> Option<Sym<T>> {
    let mut all_const = true;
    for s in syms {
        match s {
            Sym::Untracked => return Some(Sym::Untracked),
            Sym::Const => {}
            Sym::Tracked(_) | Sym::WithLetters(_) => all_const = false,
        }
    }
    all_const.then_some(Sym::Const)
}

/// What a node made from operands tracked as `syms` is.
fn tracked<T, S>(node: T, syms: impl IntoIterator<Item = Sym<S>>) -> Sym<T> {
    if syms.into_iter().any(|s| matches!(s, Sym::WithLetters(_))) {
        Sym::WithLetters(node)
    } else {
        Sym::Tracked(node)
    }
}

// ---------------------------------------------------------------------------
// The entry point
// ---------------------------------------------------------------------------

/// The outcome of [`compile_parametric`].
#[derive(Debug, Default)]
pub struct ParametricCompile {
    /// The evaluated IR, its [`Design::param`] set — present iff no hard error.
    pub design: Option<Design>,
    /// Every diagnostic, in production order (render against [`Self::source`] with
    /// [`Self::files`]).
    pub diagnostics: Vec<Diagnostic>,
    /// The part function run.
    pub target: Option<ConfigureTarget>,
    /// Its tunable-argument model ([`crate::configure::discover_args`]).
    pub model: Option<ArgModel>,
    /// The values the FREE parameters were bound to — the effective point: every free
    /// row's default, overlaid with the emitted call's arguments (when the
    /// function is `fn main`'s emitted deliverable, [`Self::entry`]), overlaid with the
    /// caller's pins. Re-running with these pins (moved) is how a caller checks the record.
    pub pinned: BTreeMap<String, Quantity>,
    /// The caller's own pins (`--set`), as validated.
    pub set: BTreeMap<String, Quantity>,
    /// Every parameter's final value (pinned or computed from its default).
    pub resolved_args: BTreeMap<String, Quantity>,
    /// The deliverable root: the function's returned solid / part, if it returned one.
    pub root: Option<ShapeId>,
    /// Set when the function is `fn main`'s EMITTED deliverable: the build ran `main` and
    /// this call (its first top-level `emit` of the function) is the exported one.
    pub entry: Option<EmittedCall>,
    /// The design's deliverables, as the ordinary compile's pre-write checks judge them:
    /// every `emit`'s shape when `main` ran ([`Self::entry`]), else the root alone.
    pub deliverables: Vec<ShapeId>,
    /// How the function was run (what [`check_against_build`] re-runs untracked).
    pub(crate) spec: Option<crate::eval::EntrySpec>,
    /// The flat program it ran (the reference build re-evaluates it).
    pub(crate) program: std::sync::Arc<Program>,
    frontend_diagnostics: Vec<Diagnostic>,
    /// The (combined) source the diagnostics' spans index into.
    pub source: String,
    /// The file table of [`Self::source`] (empty for a single-source compile).
    pub files: Vec<SourceFile>,
    /// The numbers the function returned (a number, or those inside a returned tuple /
    /// list / struct, depth-first in order) with their tracking — the test seam for
    /// expression correctness before Phase 2 binds IR numbers.
    pub(crate) returned: Vec<(Quantity, Sym<ExprId>)>,
    /// The printer calibration it was built with (LANGUAGE.md §11.4; [`Self::at_pins`] and
    /// the reference build use it again).
    pub calibration: crate::calibration::Calibration,
}

/// The emitted call a parametric compile exports ([`ParametricCompile::entry`]).
#[derive(Clone, Debug, PartialEq)]
pub struct EmittedCall {
    /// The call in the source: the `emit`'s value, or the `let` value the emitted name traces
    /// back to ([`crate::configure::emit_source_call`]).
    pub span: Span,
    /// The LATER top-level `emit`s of the same function in `fn main` (other deliverables
    /// of the build, with their own arguments — not exported; `--set` moves the exported
    /// one to their values).
    pub others: Vec<Span>,
}

impl ParametricCompile {
    /// Whether any hard error was produced.
    pub fn has_errors(&self) -> bool {
        self.diagnostics
            .iter()
            .any(|d| d.severity == crate::diag::Severity::Error)
    }

    /// The parametric record of the design, if it compiled.
    pub fn record(&self) -> Option<&ParamRecord> {
        self.design.as_ref().and_then(|d| d.param.as_ref())
    }

    /// The later calls of the exported function ([`EmittedCall::others`]) that pass another text
    /// than the exported one, each with the names of those parameters. No `--set` sets a text.
    pub fn other_texts(&self) -> Vec<(Span, Vec<String>)> {
        let (Some(entry), Some(target)) = (&self.entry, &self.target) else {
            return Vec::new();
        };
        let calls: Vec<Span> = std::iter::once(entry.span)
            .chain(entry.others.iter().copied())
            .collect();
        let texts = crate::eval::call_texts::texts_at_calls(&self.program, &target.symbol, &calls);
        let mut calls = calls.into_iter().zip(texts);
        let Some((_, Some(exported))) = calls.next() else {
            return Vec::new();
        };
        let differ = |texts: CallTexts| -> Vec<String> {
            let other = texts
                .into_iter()
                .filter(|(k, v)| exported.get(k) != Some(v));
            other.map(|(name, _)| name).collect()
        };
        calls
            .filter_map(|(at, texts)| Some((at, differ(texts?))))
            .filter(|(_, names)| !names.is_empty())
            .collect()
    }
}

/// Where `fn main` emits the result of a call of the exported function.
#[derive(Clone, Copy, Debug)]
struct EmitSite {
    /// The call ([`crate::eval::EntrySpec::call`]).
    call: Span,
    /// The `emit` statement that emits its result (or a part of it).
    emit: Span,
}

/// `fn main`'s FIRST top-level `emit` of the result of a call of `symbol` — the call
/// written in the `emit` itself, or bound by an earlier top-level `let` the emitted name
/// (or a field of it) traces back to ([`crate::configure::emit_source_call`]) — and the
/// spans of the later emits' OTHER calls of it.
fn emitted_calls(program: &Program, symbol: &str) -> Option<(EmitSite, Vec<Span>)> {
    use crate::ast::{Expr, Item};
    let main = program.iter().find_map(|item| match item {
        Item::Fn(f) if f.name.node == "main" => Some(f),
        _ => None,
    })?;
    let stmts = &main.body.stmts;
    let mut sites = (0..stmts.len()).filter_map(|i| {
        let (call, _) = crate::configure::emit_source_call(stmts, i)?;
        let Expr::Call { callee, .. } = call else {
            return None;
        };
        match callee.as_ref() {
            Expr::Ident { name, .. } if name == symbol => Some(EmitSite {
                call: call.span(),
                emit: stmts[i].span(),
            }),
            _ => None,
        }
    });
    let first = sites.next()?;
    // Two emits of parts of ONE call's result are one exported call.
    let others = sites.map(|s| s.call).filter(|&c| c != first.call).collect();
    Some((first, others))
}

/// Compile one part function PARAMETRICALLY: load `input` (a source string, or a file /
/// module directory through the module loader, imports included), type-check it, pick
/// the function `target` names — `name`, `alias::name` for a `pub fn` of an imported
/// module, or (`None`) the first `emit` of `fn main` — and run it as the build runs it.
/// The returned design carries [`Design::param`].
///
/// **The function is `fn main`'s emitted deliverable** (a top-level `emit f(…)`; with
/// several, the FIRST — [`EmittedCall::others`] lists the rest): the build runs `main`
/// exactly as the ordinary compile does — its `process` statement and settings block, its
/// other statements and emits — and the exported call binds each parameter to its
/// `pinned` value, else the argument the call passes (its EVALUATED value, also when it is
/// computed in `main` — [`ParamOrigin::Emitted`]), else its constant default; a parameter
/// with none of them follows its default formula. Without `pinned`, every value of the
/// design is the ordinary compile's.
///
/// **Otherwise** (`--fn` names a function `main` does not emit at its top level, or there
/// is no `main`) it runs directly, pinned exactly as `datum configure` pins it — every free
/// row's constant default, overlaid with `pinned` — after seeding the build default
/// process and settings block `main` ends with, so its settings reads are the build's.
///
/// The shadow changes no value; only `param` is added ([`check_against_build`] holds the
/// design against the untracked build). Re-running with the returned
/// [`ParametricCompile::pinned`] moved (`p + δ`) is how a caller checks a recorded
/// expression against the evaluator.
///
/// Usage errors are the `datum configure` codes: `E0473` (no such function), `E0475` (a
/// parameter that is not a number of a named dimension), `E0477` (a pinned value naming
/// no parameter, of the wrong dimension or non-finite), `E0478` (a required parameter
/// with no value).
pub fn compile_parametric(
    input: CompileInput<'_>,
    target: Option<&str>,
    pinned: &BTreeMap<String, Quantity>,
) -> ParametricCompile {
    compile_parametric_only(input, target, pinned, None)
}

/// [`compile_parametric`] with only the parameters `only` names (rows: `hub`, `c.tb`)
/// exported: every other one is held at its value — a constant of the design, no
/// parameter (`None`: every one). An unknown name is `E0477`.
pub fn compile_parametric_only(
    input: CompileInput<'_>,
    target: Option<&str>,
    pinned: &BTreeMap<String, Quantity>,
    only: Option<&BTreeSet<String>>,
) -> ParametricCompile {
    compile_parametric_calibrated(input, target, pinned, only, &None)
}

/// [`compile_parametric_only`] built with the printer calibration `calibration`
/// (LANGUAGE.md §11.4) — as the calibrated compile builds the design, so the export and its
/// reference build ([`check_against_build`]) both print the calibrated threads.
pub fn compile_parametric_calibrated(
    input: CompileInput<'_>,
    target: Option<&str>,
    pinned: &BTreeMap<String, Quantity>,
    only: Option<&BTreeSet<String>>,
    calibration: &crate::calibration::Calibration,
) -> ParametricCompile {
    let mut out = ParametricCompile {
        calibration: calibration.clone(),
        ..ParametricCompile::default()
    };
    let (program, imports): (Program, Vec<crate::module::EntryImport>) = match input {
        CompileInput::Source(src) => {
            let parsed = crate::pipeline::compile_up_to(src, crate::pipeline::Phase::Parse);
            out.source = parsed.source;
            out.diagnostics = parsed.diagnostics;
            (parsed.program, Vec::new())
        }
        // The calibration of a parametric compile is its own argument.
        CompileInput::Path(path) | CompileInput::CalibratedPath(path, _) => {
            let loaded = crate::module::load(path);
            out.source = loaded.source;
            out.files = loaded.files;
            out.diagnostics = loaded.diagnostics;
            (loaded.program, loaded.entry_imports)
        }
    };
    if out.has_errors() {
        return out;
    }
    out.diagnostics
        .extend(crate::typeck::check_program(&program).diagnostics);
    if out.has_errors() {
        return out;
    }
    let resolved = match crate::configure::resolve_target(&program, &imports, target) {
        Ok(t) => t,
        Err(e) => {
            usage(&mut out, e.code(), e.message());
            return out;
        }
    };
    let model = match crate::configure::discover_args(&program, &resolved.symbol) {
        Ok(m) => m.for_target(&resolved),
        Err(e) => {
            usage(&mut out, e.code(), e.message());
            return out;
        }
    };
    let moved = BTreeMap::new();
    evaluate_resolved(out, program.into(), resolved, model, pinned, only, &moved)
}

impl ParametricCompile {
    /// Evaluate new pins against the same loaded, type-checked source and target.
    /// A failed front end has no target to rerun and retains its diagnostics.
    pub fn at_pins(
        &self,
        pinned: &BTreeMap<String, Quantity>,
        only: Option<&BTreeSet<String>>,
    ) -> Self {
        self.at_widths(pinned, only, &BTreeMap::new())
    }

    /// [`Self::at_pins`] with the widths of some texts moved (mm, by their place in
    /// [`ParamRecord::texts`]).
    fn at_widths(
        &self,
        pinned: &BTreeMap<String, Quantity>,
        only: Option<&BTreeSet<String>>,
        moved: &BTreeMap<usize, f64>,
    ) -> Self {
        let mut out = Self {
            source: self.source.clone(),
            files: self.files.clone(),
            calibration: self.calibration.clone(),
            ..Self::default()
        };
        let (Some(target), Some(model)) = (&self.target, &self.model) else {
            out.diagnostics = self.diagnostics.clone();
            return out;
        };
        out.diagnostics
            .extend_from_slice(&self.frontend_diagnostics);
        evaluate_resolved(
            out,
            self.program.clone(),
            target.clone(),
            model.clone(),
            pinned,
            only,
            moved,
        )
    }
}

fn usage(out: &mut ParametricCompile, code: &str, msg: String) {
    out.diagnostics
        .push(Diagnostic::error(msg, Span::new(0, 0)).with_code(code));
}

fn evaluate_resolved(
    mut out: ParametricCompile,
    program: std::sync::Arc<Program>,
    resolved: ConfigureTarget,
    model: ArgModel,
    pinned: &BTreeMap<String, Quantity>,
    only: Option<&BTreeSet<String>>,
    moved_widths: &BTreeMap<usize, f64>,
) -> ParametricCompile {
    out.frontend_diagnostics = out.diagnostics.clone();
    out.program = program.clone();
    // The `datum configure` pin set: free rows' constant defaults, then the caller's.
    let mut pins = BTreeMap::new();
    for row in model.rows.iter().filter(|r| !r.derived) {
        if let Some(d) = row.default {
            pins.insert(row.name.clone(), d);
        }
    }
    let mut set = BTreeMap::new();
    for (name, q) in pinned {
        let Some(row) = model.rows.iter().find(|r| &r.name == name) else {
            usage(&mut out, "E0477", model.not_settable(name));
            continue;
        };
        // A `Count` and a ratio are one scalar group (a bare-number default of a
        // `Dimensionless` parameter is a `Count`).
        let dim_ok = q.dim == row.dim || (q.dim.is_scalar_like() && row.dim.is_scalar_like());
        if !dim_ok || !q.value.is_finite() {
            usage(
                &mut out,
                "E0477",
                format!(
                    "`{name}` is a {} — a pinned value must be a finite {} (got a {})",
                    row.dim.type_name(),
                    row.dim.type_name(),
                    q.dim.type_name()
                ),
            );
            continue;
        }
        pins.insert(name.clone(), *q);
        set.insert(name.clone(), *q);
    }
    for name in only.into_iter().flatten() {
        if !model.rows.iter().any(|r| &r.name == name) {
            usage(
                &mut out,
                "E0477",
                format!(
                    "{} (its parameters: {})",
                    model.not_settable(name),
                    model
                        .rows
                        .iter()
                        .map(|r| r.name.as_str())
                        .collect::<Vec<_>>()
                        .join(", ")
                ),
            );
        }
    }
    let emitted = emitted_calls(&program, &resolved.symbol);
    // A required parameter of the emitted call is passed by the call itself.
    if emitted.is_none() {
        if let Some(message) = model.missing_text() {
            usage(&mut out, "E0478", message);
        }
        for row in &model.rows {
            if row.is_required() && !pins.contains_key(&row.name) {
                usage(
                    &mut out,
                    "E0478",
                    format!(
                        "required parameter `{}` of `{}` has no value — pin one",
                        row.name, model.fn_name
                    ),
                );
            }
        }
    }
    out.set = set.clone();
    if out.has_errors() {
        out.target = Some(resolved);
        out.model = Some(model);
        return out;
    }
    let spec = crate::eval::EntrySpec {
        symbol: resolved.symbol.clone(),
        call: emitted.as_ref().map(|(site, _)| site.call),
        emit: emitted.as_ref().map(|(site, _)| site.emit),
        set,
        build_process: if emitted.is_none() {
            crate::eval::main_build_process(&program, &out.calibration)
        } else {
            None
        },
        constant_defaults: model
            .rows
            .iter()
            .filter(|r| !r.derived && r.default.is_some())
            .map(|r| r.name.clone())
            .collect(),
        pinned: pins,
        only: only.cloned(),
        calibration: out.calibration.clone(),
        moved_widths: moved_widths.clone(),
    };
    let mut ev = crate::eval::evaluate_entry_point(&program, &spec, true);
    out.diagnostics.extend(ev.diagnostics);
    if let Some(rec) = ev.design.param.as_mut() {
        for p in &mut rec.params {
            if let Some(row) = model.rows.iter().find(|r| r.name == p.name) {
                p.dim = row.dim;
                p.default = row.default;
                p.description = row.description.clone();
                p.group = row.group.clone();
                p.declared_at = row.declared_at;
            }
        }
    }
    out.root = ev.root;
    out.resolved_args = ev.resolved_args;
    out.returned = ev.returned;
    out.pinned = ev.bound;
    if spec.call.is_none() {
        for (name, q) in &spec.pinned {
            out.pinned.entry(name.clone()).or_insert(*q);
        }
    }
    out.deliverables = if spec.call.is_some() {
        ev.emits.iter().filter_map(|e| e.shape).collect()
    } else {
        ev.root.into_iter().collect()
    };
    out.entry = emitted.map(|(site, others)| EmittedCall {
        span: site.call,
        others,
    });
    out.spec = Some(spec);
    out.target = Some(resolved);
    out.model = Some(model);
    if !out.has_errors() {
        out.design = Some(ev.design);
    }
    out
}

/// The build a parametric compile must reproduce ([`check_against_build`]), with the
/// deliverable root — computed WITHOUT the parametric machinery, so a compile that runs the
/// wrong call, the wrong values or misses a statement of `fn main` cannot agree with it:
///
/// - `fn main`'s emitted deliverable, no `--set`: the ordinary entry compile's evaluation
///   (`evaluate_entry_with_overrides` without overrides — what `datum build` / `datum
///   export` build), the root the shape of the `emit` holding the exported call;
/// - with `--set`: the same build with the pins applied to that one call as optimizer
///   overrides (`evaluate_call_overrides`: the ordinary binding path);
/// - a function `main` does not emit: datum has no build of it as a deliverable; the
///   reference is the same direct run with the shadow off.
///
/// `Err`: the reference does not evaluate (its error diagnostics).
pub fn reference_build(
    compile: &ParametricCompile,
) -> Result<(Design, Option<ShapeId>), Vec<Diagnostic>> {
    let errors = |ds: Vec<Diagnostic>| -> Vec<Diagnostic> {
        ds.into_iter()
            .filter(|d| d.severity == crate::diag::Severity::Error)
            .collect()
    };
    let Some(spec) = compile.spec.as_ref() else {
        return Err(Vec::new());
    };
    let program = &compile.program;
    // Whether the function is `main`'s emitted deliverable is read from the program here,
    // not from how the compile ran it.
    let Some((site, _)) = emitted_calls(program, &spec.symbol) else {
        let ev = crate::eval::evaluate_entry_point(program, spec, false);
        let e = errors(ev.diagnostics);
        return if e.is_empty() {
            Ok((ev.design, ev.root))
        } else {
            Err(e)
        };
    };
    let r = if compile.set.is_empty() {
        crate::eval::evaluate_entry_calibrated(program, &BTreeMap::new(), &spec.calibration)
    } else {
        crate::eval::evaluate_call_overrides(program, &compile.set, site.call, &spec.calibration)
    };
    let e = errors(r.diagnostics);
    if !e.is_empty() {
        return Err(e);
    }
    let root = r
        .emits
        .iter()
        .find(|em| em.span == site.emit)
        .and_then(|em| em.shape);
    Ok((r.design, root))
}

#[cfg(test)]
mod tests;

#[cfg(test)]
mod bind_tests;
