//! The fuel-limited total evaluator.
//!
//! Phase 1 of the compiler: fully evaluates the design (params are compile-time
//! constants) into a normalized [`Design`] IR. Evaluation is deterministic and
//! bounded by a step budget ("fuel"); exceeding the budget is a COMPILE ERROR,
//! never an infinite loop — this is the untrusted-AI-code sandbox property.
//!
//! ## What the evaluator lowers
//!
//! The evaluator walks the type-checked AST. It:
//! - binds every `param` default as a compile-time constant,
//! - records every `target` declaration into [`Design::targets`],
//! - evaluates each top-level zero-argument function (the assembly entry points,
//!   e.g. `gear_pair`, `press_fit`) — functions taking arguments are only
//!   reached when called,
//! - lowers geometry builders (`cylinder`, `bore_hole`, `union`, `datum_z`) to
//!   symbolic [`crate::ir::Shape`] nodes via [`crate::geom_stub`],
//! - records `provide(...)` interfaces, `connect(...)` pairings, and
//!   `obligation(...)` deferrals into the [`Design`],
//! - leaves `require(...)`/`ensure(...)` predicate *values* computed so the
//!   static checker can reject false `require`s and discharge `ensure`s.
//!
//! The deeper static semantics — signature unification, fit-class arithmetic,
//! `require` rejection, `ensure`/obligation reporting — run in [`crate::check`]
//! over the IR this phase produces.
//!
//! Every operation that could fail on malformed input (dimension mismatch,
//! division by zero, fuel exhaustion, unbound name) yields a [`Diagnostic`],
//! never a panic.

use std::collections::BTreeMap;

use crate::ast::{BinOp, Block, Expr, FieldInit, FnDecl, Item, Program, Stmt, UnOp};
use crate::diag::Diagnostic;
use crate::geom_stub;
use crate::ir::{
    CompareOp, Connection, Connector, ConnectorKind, Design, FaceRef, FitSymbol, Interface, Metric,
    Obligation, ObligationPredicate, ShapeId, Signature, TargetInfo,
};
use crate::span::Span;
use crate::units::Quantity;

/// The default step budget for evaluation. A design that exceeds this many
/// evaluation steps is rejected with a localized "evaluation budget exceeded"
/// diagnostic rather than looping.
pub const DEFAULT_FUEL: u64 = 1_000_000;

/// The maximum function-call recursion depth. A separate, low ceiling so a
/// runaway recursion is reported as a clear "recursion too deep" error long
/// before it would burn the whole fuel budget. M0 designs are shallow.
pub const MAX_CALL_DEPTH: usize = 256;

/// The maximum *expression nesting* depth. A deeply-nested expression (e.g.
/// `1 + 1 + 1 + ...` thousands deep, or `((((...))))`) recurses in `eval_expr`;
/// the fuel budget bounds the step *count* but not the native call-stack depth,
/// so without this ceiling a pathological input could overflow the stack (a
/// crash) before fuel runs out. We reject over-deep expressions with a localized
/// diagnostic instead — upholding the untrusted-AI sandbox property: malformed
/// input is a compile error, never a panic.
///
/// M0 expressions are shallow (the reference program nests ~6 deep), so `256` is
/// far above any legitimate design while staying safe on the small (2 MiB)
/// stacks the test harness gives worker threads. The matching type-checker guard
/// uses the same ceiling.
pub const MAX_EXPR_DEPTH: usize = 256;

/// The outcome of evaluation.
///
/// On success, `design` is the normalized IR and `diagnostics` may still carry
/// non-fatal notes. On failure (e.g. budget exceeded, runtime dimension error),
/// `design` holds whatever was built before the error and `diagnostics`
/// contains at least one error.
#[derive(Debug, Default)]
pub struct EvalResult {
    pub design: Design,
    pub diagnostics: Vec<Diagnostic>,
}

impl EvalResult {
    pub fn has_errors(&self) -> bool {
        self.diagnostics
            .iter()
            .any(|d| d.severity == crate::diag::Severity::Error)
    }
}

/// Evaluate a program into a [`Design`] with the default fuel budget. Frozen
/// entry point.
pub fn evaluate(program: &Program) -> EvalResult {
    evaluate_with_fuel(program, DEFAULT_FUEL)
}

/// Evaluate a program with an explicit fuel budget. Frozen entry point.
pub fn evaluate_with_fuel(program: &Program, fuel: u64) -> EvalResult {
    let empty = BTreeMap::new();
    evaluate_with(program, fuel, &empty)
}

/// Evaluate a program with an explicit fuel budget AND a set of top-level
/// `param` values OVERRIDDEN at runtime.
///
/// This is the optimizer's recompile hook (Milestone 5): the optimizer varies a
/// declared `param` and re-evaluates the design with the new value, then
/// re-discharges its obligations to score feasibility. The override map is
/// `param name -> [`Quantity`]`; a name present here replaces that param's
/// DEFAULT for this one evaluation (the source is unchanged).
///
/// Override validation (a clean error, never a panic):
///  - an override for a NON-EXISTENT param (no top-level `param` of that name)
///    is recorded as an error diagnostic;
///  - an override whose [`Dimension`] does not match the param's declared
///    default dimension (e.g. an `Angle` for a `Length` param) is an error —
///    the same dimension safety the static type check enforces, applied at the
///    override boundary;
///  - a non-finite override magnitude is rejected (the IR's finiteness invariant).
///
/// Deterministic: overrides are applied in source-param order, and the override
/// map is a [`BTreeMap`] (key-ordered), so a given (program, overrides) pair
/// always evaluates identically.
pub fn evaluate_with_overrides(
    program: &Program,
    overrides: &BTreeMap<String, Quantity>,
) -> EvalResult {
    evaluate_with(program, DEFAULT_FUEL, overrides)
}

/// The shared evaluation driver: explicit fuel + an override map (possibly
/// empty). Public entry points ([`evaluate`], [`evaluate_with_fuel`],
/// [`evaluate_with_overrides`]) are thin wrappers over this.
pub fn evaluate_with(
    program: &Program,
    fuel: u64,
    overrides: &BTreeMap<String, Quantity>,
) -> EvalResult {
    let mut ev = Evaluator::new(program, fuel);
    ev.overrides = overrides.clone();
    ev.run();
    EvalResult {
        design: ev.design,
        diagnostics: ev.diagnostics,
    }
}

// ---------------------------------------------------------------------------
// Runtime values
// ---------------------------------------------------------------------------

/// A fully-evaluated value. The evaluator is total: every expression reduces to
/// one of these (or to a diagnostic).
#[derive(Clone, Debug)]
enum Value {
    /// A dimensioned scalar (`Length`/`Angle`/`Count`/`Dimensionless`).
    Number(Quantity),
    /// A boolean (the value of a comparison; the predicate of require/ensure).
    Bool(bool),
    /// A symbolic shape (solid or axis), by id into [`Design::shapes`].
    Shape(ShapeId),
    /// A reference to a symbolic named face/axis on a shape, before any
    /// interface has been provided on it (e.g. `body.inner` as a `provide`
    /// target).
    Face(FaceRef),
    /// A reference to a *provided* interface, by index into
    /// [`Design::interfaces`] (the result of `mesh(...)` or of field access on a
    /// face that already carries an interface).
    Interface(usize),
    /// A fit-class symbol (`H7`, `g6`).
    FitClass(FitSymbol),
    /// An evaluated struct literal / interface signature (the second argument to
    /// `provide`). Carries the normalized [`Signature`].
    Signature(Signature),
    /// A process-target reference (e.g. `fdm`).
    Target(String),
    /// A norm-referenced, PURCHASED standard part, by index into
    /// [`Design::standard_parts`] (the result of `cap_screw`/`hex_nut`/
    /// `ball_bearing`).
    StandardPart(usize),
    /// The unit value (a statement, or a contract-form call).
    Unit,
}

impl Value {
    /// A short type name for diagnostics.
    fn kind_name(&self) -> &'static str {
        match self {
            Value::Number(_) => "number",
            Value::Bool(_) => "boolean",
            Value::Shape(_) => "solid",
            Value::Face(_) => "face",
            Value::Interface(_) => "interface",
            Value::FitClass(_) => "fit class",
            Value::Signature(_) => "interface signature",
            Value::Target(_) => "target",
            Value::StandardPart(_) => "standard part",
            Value::Unit => "()",
        }
    }
}

// ---------------------------------------------------------------------------
// The evaluator
// ---------------------------------------------------------------------------

struct Evaluator<'a> {
    program: &'a Program,
    /// Compile-time-constant params, by name (`module` -> 2mm).
    params: BTreeMap<String, Value>,
    /// Runtime `param` value OVERRIDES (Milestone 5), by name. A param named
    /// here is bound to the override value instead of its source default (after
    /// a dimension/finiteness check). Empty for an ordinary compile. Key-ordered
    /// for determinism.
    overrides: BTreeMap<String, Quantity>,
    /// Function declarations, by name, for call dispatch.
    fns: BTreeMap<String, &'a FnDecl>,
    /// The design graph being built.
    design: Design,
    /// Accumulated diagnostics.
    diagnostics: Vec<Diagnostic>,
    /// Remaining evaluation fuel. Each eval step decrements it.
    fuel: u64,
    /// Current call depth (for the recursion ceiling).
    depth: usize,
    /// Current expression-nesting depth (for the stack-overflow guard).
    expr_depth: usize,
    /// Set once a fatal evaluation error is hit, to stop further work cleanly.
    aborted: bool,
}

/// A non-recoverable evaluation failure. The carried [`Diagnostic`] has already
/// been pushed; this just unwinds the current evaluation. (We do not use panics
/// for control flow — malformed input must never panic.)
struct Abort;

type EvalOut<T> = Result<T, Abort>;

impl<'a> Evaluator<'a> {
    fn new(program: &'a Program, fuel: u64) -> Self {
        let mut fns = BTreeMap::new();
        for item in program {
            if let Item::Fn(f) = item {
                fns.entry(f.name.node.clone()).or_insert(f);
            }
        }
        Evaluator {
            program,
            params: BTreeMap::new(),
            overrides: BTreeMap::new(),
            fns,
            design: Design::default(),
            diagnostics: Vec::new(),
            fuel,
            depth: 0,
            expr_depth: 0,
            aborted: false,
        }
    }

    /// The driver: bind params + targets, then evaluate each zero-arg assembly
    /// function.
    fn run(&mut self) {
        // Validate every OVERRIDE names a real top-level param BEFORE binding, so
        // a typo'd override is a clean error (never a silent no-op). Deterministic:
        // the override map is a BTreeMap and the param-name set is gathered in
        // source order.
        self.check_overrides_name_declared_params();
        if self.aborted {
            return;
        }

        // Params and targets first, in source order (deterministic).
        for item in self.program {
            match item {
                Item::Param(p) => {
                    let mut scope = Scope::new();
                    let Ok(default_v) = self.eval_expr(&p.default, &mut scope) else {
                        if self.aborted {
                            return;
                        }
                        continue;
                    };
                    // Apply an override (with a dimension/finiteness check against
                    // the param's default) when one is supplied for this param;
                    // otherwise bind the default. A bad override is a fatal error.
                    let bound = match self.resolve_param_value(p, default_v) {
                        Ok(v) => v,
                        Err(()) => return, // resolve_param_value already aborted
                    };
                    self.params.insert(p.name.node.clone(), bound);
                    if self.aborted {
                        return;
                    }
                }
                Item::Target(t) => {
                    let mut scope = Scope::new();
                    let mut fields = BTreeMap::new();
                    for fi in &t.fields {
                        if let Ok(Value::Number(q)) = self.eval_expr(&fi.value, &mut scope) {
                            fields.insert(fi.name.node.clone(), q);
                        }
                        if self.aborted {
                            return;
                        }
                    }
                    self.design.targets.insert(
                        t.name.node.clone(),
                        TargetInfo {
                            kind: t.kind.node.clone(),
                            fields,
                            span: t.span,
                        },
                    );
                }
                _ => {}
            }
        }

        // Evaluate every zero-argument function: these are the assembly entry
        // points that actually build the design graph.
        for item in self.program {
            if let Item::Fn(f) = item {
                if f.params.is_empty() {
                    let mut scope = Scope::new();
                    let _ = self.eval_block(&f.body, &mut scope);
                    if self.aborted {
                        return;
                    }
                }
            }
        }
    }

    // -- param overrides (Milestone 5) -------------------------------------

    /// Reject any OVERRIDE that names a param the program does not declare. This
    /// runs once, before binding, so a typo'd override surfaces as a clean error
    /// instead of being silently ignored. Deterministic: the declared-param set is
    /// gathered in source order and the override map is key-ordered.
    fn check_overrides_name_declared_params(&mut self) {
        if self.overrides.is_empty() {
            return;
        }
        let declared: std::collections::BTreeSet<&str> = self
            .program
            .iter()
            .filter_map(|item| match item {
                Item::Param(p) => Some(p.name.node.as_str()),
                _ => None,
            })
            .collect();
        for name in self.overrides.keys() {
            if !declared.contains(name.as_str()) {
                // No source span (the override comes from outside the source), so
                // localize at the program start; the message names the param.
                self.fatal(
                    format!(
                        "param override `{}` does not name any declared param",
                        name
                    ),
                    Span::new(0, 0),
                    "E0360",
                );
                return;
            }
        }
    }

    /// Resolve the value a param binds to: an OVERRIDE (validated against the
    /// default's dimension and finiteness) when one is supplied, else the
    /// evaluated `default`. A dimension mismatch or a non-finite override is a
    /// fatal, localized error (never a panic) — returning `Err(())` after the
    /// abort has been recorded.
    fn resolve_param_value(&mut self, p: &crate::ast::ParamDecl, default: Value) -> Result<Value, ()> {
        let Some(over) = self.overrides.get(&p.name.node).copied() else {
            return Ok(default);
        };
        // An override only replaces a NUMERIC (dimensioned) param. Every `param`
        // default in M0 is a number, so a non-number default would itself be a
        // type error; stay defensive and reject a non-number override target.
        let Value::Number(default_q) = default else {
            self.fatal(
                format!(
                    "param `{}` is not a numeric param and cannot be overridden",
                    p.name.node
                ),
                p.span,
                "E0361",
            );
            return Err(());
        };
        // Dimension safety: the override must share the param default's dimension
        // (Count/Dimensionless are mutually compatible scalar-likes, mirroring the
        // static type rule). This is the `Angle`-for-`Length` kill case.
        let compatible = over.dim == default_q.dim
            || (over.dim.is_scalar_like() && default_q.dim.is_scalar_like());
        if !compatible {
            self.fatal(
                format!(
                    "param override `{}` has dimension {} but the param is {}",
                    p.name.node,
                    over.dim.type_name(),
                    default_q.dim.type_name()
                ),
                p.span,
                "E0362",
            );
            return Err(());
        }
        if !over.value.is_finite() {
            self.fatal(
                format!(
                    "param override `{}` is non-finite ({})",
                    p.name.node, over.value
                ),
                p.span,
                "E0363",
            );
            return Err(());
        }
        // Bind with the PARAM'S declared dimension (so a Count override of a
        // Count param keeps Count, not whatever scalar-like the caller passed).
        Ok(Value::Number(Quantity::new(over.value, default_q.dim)))
    }

    // -- fuel & diagnostics -------------------------------------------------

    /// Spend one unit of fuel. Returns `Err(Abort)` (after pushing a localized
    /// diagnostic) when the budget is exhausted — guaranteeing termination.
    fn spend(&mut self, span: Span) -> EvalOut<()> {
        if self.fuel == 0 {
            self.fatal(
                "evaluation budget exceeded: the design did not reduce within the step limit",
                span,
                "E0300",
            );
            return Err(Abort);
        }
        self.fuel -= 1;
        Ok(())
    }

    fn fatal(&mut self, message: impl Into<String>, span: Span, code: &str) {
        self.diagnostics
            .push(Diagnostic::error(message, span).with_code(code));
        self.aborted = true;
    }

    // -- statements ---------------------------------------------------------

    /// Evaluate a block. Returns the value of a `return`, if any; otherwise
    /// `Unit`. M0 functions have at most one terminating `return`.
    fn eval_block(&mut self, block: &Block, scope: &mut Scope) -> EvalOut<Value> {
        for stmt in &block.stmts {
            match stmt {
                Stmt::Let { name, value, .. } => {
                    let v = self.eval_expr(value, scope)?;
                    scope.bind(name.node.clone(), v);
                }
                Stmt::Expr { expr, .. } => {
                    let _ = self.eval_expr(expr, scope)?;
                }
                Stmt::Return { value, .. } => {
                    return self.eval_expr(value, scope);
                }
            }
        }
        Ok(Value::Unit)
    }

    // -- expressions --------------------------------------------------------

    fn eval_expr(&mut self, expr: &Expr, scope: &mut Scope) -> EvalOut<Value> {
        self.spend(expr.span())?;
        // Bound native call-stack depth: a pathologically nested expression must
        // be rejected as a compile error, not crash the process. Checked before
        // recursing into sub-expressions.
        self.expr_depth += 1;
        if self.expr_depth > MAX_EXPR_DEPTH {
            self.fatal(
                "expression nested too deeply: the nesting depth limit was exceeded",
                expr.span(),
                "E0330",
            );
            self.expr_depth -= 1;
            return Err(Abort);
        }
        let result = match expr {
            Expr::Number { value, unit, span } => self.eval_number(*value, unit, *span),
            Expr::Int { value, .. } => Ok(Value::Number(Quantity::count(*value as f64))),
            Expr::Ident { name, span } => self.eval_ident(name, *span, scope),
            Expr::Unary { op, operand, span } => self.eval_unary(*op, operand, *span, scope),
            Expr::Binary { op, lhs, rhs, span } => self.eval_binary(*op, lhs, rhs, *span, scope),
            Expr::Call { callee, args, span } => self.eval_call(callee, args, *span, scope),
            Expr::Field { base, field, span } => self.eval_field(base, &field.node, *span, scope),
            Expr::StructLit { name, fields, span } => {
                self.eval_struct_lit(&name.node, fields, *span, scope)
            }
        };
        self.expr_depth -= 1;
        result
    }

    fn eval_number(&mut self, value: f64, unit: &str, span: Span) -> EvalOut<Value> {
        match crate::units::quantity_from_literal(value, unit) {
            Ok(q) => Ok(Value::Number(q)),
            Err(e) => {
                self.fatal(e.message, span, "E0301");
                Err(Abort)
            }
        }
    }

    fn eval_ident(&mut self, name: &str, span: Span, scope: &Scope) -> EvalOut<Value> {
        if let Some(v) = scope.lookup(name) {
            return Ok(v.clone());
        }
        if let Some(v) = self.params.get(name) {
            return Ok(v.clone());
        }
        if self.design.targets.contains_key(name) {
            return Ok(Value::Target(name.to_string()));
        }
        if crate::units::is_fit_class(name) {
            return Ok(Value::FitClass(FitSymbol::new(name)));
        }
        self.fatal(format!("unbound name `{}`", name), span, "E0302");
        Err(Abort)
    }

    fn eval_unary(
        &mut self,
        op: UnOp,
        operand: &Expr,
        span: Span,
        scope: &mut Scope,
    ) -> EvalOut<Value> {
        let v = self.eval_expr(operand, scope)?;
        match op {
            UnOp::Neg => match v {
                Value::Number(q) => Ok(Value::Number(Quantity::new(-q.value, q.dim))),
                other => {
                    self.fatal(
                        format!("cannot negate a {}", other.kind_name()),
                        span,
                        "E0303",
                    );
                    Err(Abort)
                }
            },
        }
    }

    fn eval_binary(
        &mut self,
        op: BinOp,
        lhs: &Expr,
        rhs: &Expr,
        span: Span,
        scope: &mut Scope,
    ) -> EvalOut<Value> {
        let lv = self.eval_expr(lhs, scope)?;
        let rv = self.eval_expr(rhs, scope)?;
        let (a, b) = match (lv, rv) {
            (Value::Number(a), Value::Number(b)) => (a, b),
            (l, r) => {
                self.fatal(
                    format!(
                        "operator `{}` needs numeric operands, found {} and {}",
                        op.symbol(),
                        l.kind_name(),
                        r.kind_name()
                    ),
                    span,
                    "E0304",
                );
                return Err(Abort);
            }
        };

        // Arithmetic uses the dimension-checked Quantity ops; a mismatch here is
        // a runtime dimension error (the type checker normally catches it first,
        // but the evaluator stays independently safe).
        let result = match op {
            BinOp::Add => a.checked_add(b).map(Value::Number),
            BinOp::Sub => a.checked_sub(b).map(Value::Number),
            BinOp::Mul => a.checked_mul(b).map(Value::Number),
            BinOp::Div => a.checked_div(b).map(Value::Number),
            BinOp::Ge | BinOp::Gt | BinOp::Le | BinOp::Lt | BinOp::Eq => {
                return self.eval_comparison(op, a, b, span);
            }
        };
        match result {
            Ok(v) => Ok(v),
            Err(e) => {
                self.fatal(e.message, span, "E0305");
                Err(Abort)
            }
        }
    }

    fn eval_comparison(
        &mut self,
        op: BinOp,
        a: Quantity,
        b: Quantity,
        span: Span,
    ) -> EvalOut<Value> {
        // Operands must share an additive group to be comparable.
        if a.dim.add_sub(b.dim).is_none() {
            self.fatal(
                format!(
                    "cannot compare {} with {}: incompatible dimensions",
                    a.dim.type_name(),
                    b.dim.type_name()
                ),
                span,
                "E0306",
            );
            return Err(Abort);
        }
        let r = match op {
            BinOp::Ge => a.value >= b.value,
            BinOp::Gt => a.value > b.value,
            BinOp::Le => a.value <= b.value,
            BinOp::Lt => a.value < b.value,
            // Dimensioned equality is a tolerance band, NEVER exact float `==`.
            BinOp::Eq => crate::units::approx_eq(a.value, b.value, crate::units::DEFAULT_EPSILON),
            _ => unreachable!("eval_comparison only handles comparisons"),
        };
        Ok(Value::Bool(r))
    }

    fn eval_field(
        &mut self,
        base: &Expr,
        field: &str,
        span: Span,
        scope: &mut Scope,
    ) -> EvalOut<Value> {
        let base_v = self.eval_expr(base, scope)?;
        let shape = match base_v {
            Value::Shape(id) => id,
            // `face.name` on an existing face keeps the same base shape.
            Value::Face(fr) => fr.shape,
            // `part.<dimension>` reads a named nominal dimension off a standard
            // part (e.g. `screw.head_diameter`) as a `Length`. This consumes the
            // recorded part index and lets a design read a purchased part's
            // dimensions for placement without re-deriving them.
            Value::StandardPart(idx) => {
                return self.eval_standard_part_field(idx, field, span);
            }
            other => {
                self.fatal(
                    format!("cannot take a face of a {}", other.kind_name()),
                    span,
                    "E0307",
                );
                return Err(Abort);
            }
        };
        let face = FaceRef {
            shape,
            name: field.to_string(),
        };
        // If an interface has already been provided on exactly this face, resolve
        // to it (so `connect(a.inner, b.inner)` sees the registered interfaces).
        if let Some(idx) = self.design.interfaces.iter().position(|i| i.face == face) {
            return Ok(Value::Interface(idx));
        }
        Ok(Value::Face(face))
    }

    /// Read a named nominal dimension (e.g. `head_diameter`, `bore`, `length`)
    /// off the recorded standard part at `idx`, as a `Length` [`Value::Number`].
    /// An unknown dimension name is a localized error listing the available keys
    /// (never a panic). The available keys are the part's cited norm dimensions.
    fn eval_standard_part_field(
        &mut self,
        idx: usize,
        field: &str,
        span: Span,
    ) -> EvalOut<Value> {
        let part = match self.design.standard_parts.get(idx) {
            Some(p) => p,
            None => {
                // Unreachable in practice (the index came from add_standard_part),
                // but stay total rather than indexing.
                self.fatal("internal: dangling standard-part index", span, "E0346");
                return Err(Abort);
            }
        };
        match part.dimensions.get(field) {
            Some(q) => Ok(Value::Number(*q)),
            None => {
                let available: Vec<&str> =
                    part.dimensions.keys().map(String::as_str).collect();
                self.fatal(
                    format!(
                        "standard part `{}` has no dimension `{}` (available: {})",
                        part.designation,
                        field,
                        available.join(", ")
                    ),
                    span,
                    "E0347",
                );
                Err(Abort)
            }
        }
    }

    fn eval_struct_lit(
        &mut self,
        name: &str,
        fields: &[FieldInit],
        span: Span,
        scope: &mut Scope,
    ) -> EvalOut<Value> {
        // Evaluate each field value first, in source order.
        let mut values: BTreeMap<String, (Value, Span)> = BTreeMap::new();
        for fi in fields {
            let v = self.eval_expr(&fi.value, scope)?;
            values.insert(fi.name.node.clone(), (v, fi.value.span()));
        }
        let sig = self.normalize_signature(name, &values, span)?;
        Ok(Value::Signature(sig))
    }

    /// Normalize an evaluated struct literal into the [`Signature`] kind the
    /// checker knows how to unify. `Bore`/`Shaft`/`GearMesh` map to their
    /// dedicated variants; anything else becomes a [`Signature::Generic`].
    fn normalize_signature(
        &mut self,
        name: &str,
        values: &BTreeMap<String, (Value, Span)>,
        span: Span,
    ) -> EvalOut<Signature> {
        let get_q = |this: &mut Self, key: &str| -> EvalOut<Quantity> {
            match values.get(key) {
                Some((Value::Number(q), _)) => Ok(*q),
                Some((other, fspan)) => {
                    this.fatal(
                        format!(
                            "field `{}` must be a number, found {}",
                            key,
                            other.kind_name()
                        ),
                        *fspan,
                        "E0308",
                    );
                    Err(Abort)
                }
                None => {
                    this.fatal(format!("missing field `{}`", key), span, "E0308");
                    Err(Abort)
                }
            }
        };
        let get_fit = |this: &mut Self, key: &str| -> EvalOut<FitSymbol> {
            match values.get(key) {
                Some((Value::FitClass(f), _)) => Ok(f.clone()),
                Some((other, fspan)) => {
                    this.fatal(
                        format!(
                            "field `{}` must be a fit class, found {}",
                            key,
                            other.kind_name()
                        ),
                        *fspan,
                        "E0308",
                    );
                    Err(Abort)
                }
                None => {
                    this.fatal(format!("missing field `{}`", key), span, "E0308");
                    Err(Abort)
                }
            }
        };

        match name {
            "Bore" => Ok(Signature::Bore {
                d: get_q(self, "d")?,
                fit: get_fit(self, "fit")?,
            }),
            "Shaft" => Ok(Signature::Shaft {
                d: get_q(self, "d")?,
                fit: get_fit(self, "fit")?,
            }),
            "GearMesh" => Ok(Signature::GearMesh {
                module: get_q(self, "module")?,
                pa: get_q(self, "pa")?,
                teeth: get_q(self, "teeth")?,
            }),
            // A generic interface: keep every numeric field for field-by-field
            // comparison; non-numeric fields are dropped (only dimensioned
            // fields participate in unification in M0).
            other => {
                let mut generic = BTreeMap::new();
                for (k, (v, _)) in values {
                    if let Value::Number(q) = v {
                        generic.insert(k.clone(), *q);
                    }
                }
                Ok(Signature::Generic {
                    struct_name: other.to_string(),
                    fields: generic,
                })
            }
        }
    }

    // -- calls --------------------------------------------------------------

    fn eval_call(
        &mut self,
        callee: &Expr,
        args: &[Expr],
        span: Span,
        scope: &mut Scope,
    ) -> EvalOut<Value> {
        let name = match callee {
            Expr::Ident { name, .. } => name.clone(),
            other => {
                self.fatal("expression is not callable", other.span(), "E0309");
                return Err(Abort);
            }
        };

        // Reserved contract forms are handled specially; they receive *some* of
        // their arguments un-evaluated (e.g. an obligation predicate is
        // described, not run).
        match name.as_str() {
            "require" => return self.eval_require(args, span, scope),
            "ensure" => return self.eval_ensure(args, span, scope),
            "obligation" => return self.eval_obligation(args, span, scope),
            "provide" => return self.eval_provide(args, span, scope),
            "connect" => return self.eval_connect(args, span, scope),
            "bolt" => return self.eval_bolt(args, span, scope),
            // Standard-part builders take a norm DESIGNATION expressed as bare
            // tokens (an identifier `M8`, an integer `608`, a length `20`) that are
            // NOT bound names, so — like the contract forms — they receive their
            // arguments UN-evaluated and read the designation literally.
            "cap_screw" | "hex_nut" | "ball_bearing" => {
                return self.eval_standard_builder(&name, args, span)
            }
            _ => {}
        }

        // Library builders / accessors and user functions: evaluate args first.
        let mut argv = Vec::with_capacity(args.len());
        for a in args {
            argv.push((self.eval_expr(a, scope)?, a.span()));
        }

        if let Some(v) = self.eval_builtin(&name, &argv, span)? {
            return Ok(v);
        }

        // A user-defined function call.
        if let Some(f) = self.fns.get(&name).copied() {
            return self.call_fn(f, &argv, span);
        }

        self.fatal(
            format!("unknown function `{}`", name),
            callee.span(),
            "E0310",
        );
        Err(Abort)
    }

    /// Dispatch a built-in library function. Returns `Ok(Some(v))` if `name` is a
    /// builtin (with its result), `Ok(None)` if it is not a builtin (the caller
    /// then tries user functions).
    fn eval_builtin(
        &mut self,
        name: &str,
        argv: &[(Value, Span)],
        span: Span,
    ) -> EvalOut<Option<Value>> {
        match name {
            "datum_z" => {
                let id = geom_stub::datum_z(&mut self.design, span);
                Ok(Some(Value::Shape(id)))
            }
            "cylinder" => {
                let dia = self.arg_number(name, argv, 0, span)?;
                let h = self.arg_number(name, argv, 1, span)?;
                let axis = self.arg_shape(name, argv, 2, span)?;
                let id = geom_stub::cylinder(&mut self.design, dia, h, axis, span);
                Ok(Some(Value::Shape(id)))
            }
            "bore_hole" => {
                let blank = self.arg_shape(name, argv, 0, span)?;
                let bore = self.arg_number(name, argv, 1, span)?;
                let axis = self.arg_shape(name, argv, 2, span)?;
                let id = geom_stub::bore_hole(&mut self.design, blank, bore, axis, span);
                Ok(Some(Value::Shape(id)))
            }
            "union" => {
                let mut ids = Vec::with_capacity(argv.len());
                for i in 0..argv.len() {
                    ids.push(self.arg_shape(name, argv, i, span)?);
                }
                let id = geom_stub::union(&mut self.design, &ids, span);
                Ok(Some(Value::Shape(id)))
            }
            "mesh" => {
                // `mesh(part)` resolves to the GearMesh interface provided on the
                // part. This is the gear-mesh `connect` operand.
                let part = self.arg_shape(name, argv, 0, span)?;
                match self.find_interface(part, |s| matches!(s, Signature::GearMesh { .. })) {
                    Some(idx) => Ok(Some(Value::Interface(idx))),
                    None => {
                        self.fatal(
                            "mesh(...): no GearMesh interface is provided on this part",
                            span,
                            "E0311",
                        );
                        Err(Abort)
                    }
                }
            }
            "center_distance" => {
                let a = self.arg_shape(name, argv, 0, span)?;
                let b = self.arg_shape(name, argv, 1, span)?;
                match geom_stub::center_distance(&self.design, a, b) {
                    Some(q) => Ok(Some(Value::Number(q))),
                    None => {
                        self.fatal(
                            "center_distance(...): the parts have no derivable pitch diameter",
                            span,
                            "E0312",
                        );
                        Err(Abort)
                    }
                }
            }
            // `clearance(...)` / `interference(...)` need real geometry: they are
            // only valid inside an `obligation(...)`, which captures the predicate
            // textually before evaluating its operands. Reaching one here (outside
            // an obligation) is a hard error rather than a fabricated value.
            "clearance" => {
                self.fatal(
                    "clearance(...) cannot be evaluated without geometry; it may only appear inside obligation(...)",
                    span,
                    "E0313",
                );
                Err(Abort)
            }
            "interference" => {
                self.fatal(
                    "interference(...) cannot be evaluated without geometry; it may only appear inside obligation(...)",
                    span,
                    "E0313",
                );
                Err(Abort)
            }
            _ => Ok(None),
        }
    }

    /// Call a user-defined function with already-evaluated argument values.
    fn call_fn(&mut self, f: &'a FnDecl, argv: &[(Value, Span)], span: Span) -> EvalOut<Value> {
        if argv.len() != f.params.len() {
            self.fatal(
                format!(
                    "`{}` takes {} argument(s), found {}",
                    f.name.node,
                    f.params.len(),
                    argv.len()
                ),
                span,
                "E0314",
            );
            return Err(Abort);
        }
        if self.depth >= MAX_CALL_DEPTH {
            self.fatal(
                "recursion too deep: call depth limit exceeded",
                span,
                "E0315",
            );
            return Err(Abort);
        }
        // A fresh scope: M0 functions are not closures, they see only their
        // params (plus globals via params/targets in eval_ident).
        let mut scope = Scope::new();
        for (param, (v, _)) in f.params.iter().zip(argv) {
            scope.bind(param.name.node.clone(), v.clone());
        }
        self.depth += 1;
        let result = self.eval_block(&f.body, &mut scope);
        self.depth -= 1;
        result
    }

    // -- reserved contract forms -------------------------------------------

    /// `require(pred)`: evaluate the predicate now and record it as a static
    /// requirement on the design. The checker rejects the design if `pred` is
    /// `false`. (We attach a description + the span so the rejection localizes.)
    fn eval_require(&mut self, args: &[Expr], span: Span, scope: &mut Scope) -> EvalOut<Value> {
        let arg = match args.first() {
            Some(a) => a,
            None => {
                self.fatal("`require` takes 1 argument, found 0", span, "E0316");
                return Err(Abort);
            }
        };
        let v = self.eval_expr(arg, scope)?;
        match v {
            Value::Bool(b) => {
                self.design.requirements.push(crate::ir::Requirement {
                    holds: b,
                    description: describe_expr(arg),
                    span: arg.span(),
                });
                Ok(Value::Unit)
            }
            other => {
                self.fatal(
                    format!("`require` expects a boolean, found {}", other.kind_name()),
                    arg.span(),
                    "E0317",
                );
                Err(Abort)
            }
        }
    }

    /// `ensure(a == b)`: both sides are compile-time-known dimensioned values
    /// in M0 (e.g. a derived `center_distance` and a parametric expression), so
    /// the predicate is computed now (with `approx_eq`) and recorded as a static
    /// `ensure`; the checker reports a localized failure if it does not hold. If
    /// the predicate does not reduce to a boolean it is a hard error (E0319) —
    /// M0 does not degrade an `ensure` to an obligation.
    fn eval_ensure(&mut self, args: &[Expr], span: Span, scope: &mut Scope) -> EvalOut<Value> {
        let arg = match args.first() {
            Some(a) => a,
            None => {
                self.fatal("`ensure` takes 1 argument, found 0", span, "E0318");
                return Err(Abort);
            }
        };
        let v = self.eval_expr(arg, scope)?;
        match v {
            Value::Bool(b) => {
                self.design.ensures.push(crate::ir::Ensure {
                    holds: b,
                    description: describe_expr(arg),
                    span: arg.span(),
                });
                Ok(Value::Unit)
            }
            other => {
                self.fatal(
                    format!("`ensure` expects a boolean, found {}", other.kind_name()),
                    arg.span(),
                    "E0319",
                );
                Err(Abort)
            }
        }
    }

    /// `obligation(pred, target)`: RECORD the predicate as deferred to
    /// post-build. The predicate is NOT evaluated (it needs geometry); only its
    /// target argument is resolved and its text captured for reporting.
    fn eval_obligation(&mut self, args: &[Expr], span: Span, scope: &mut Scope) -> EvalOut<Value> {
        if args.len() != 2 {
            self.fatal(
                format!("`obligation` takes 2 arguments, found {}", args.len()),
                span,
                "E0320",
            );
            return Err(Abort);
        }
        // The predicate is described textually, NOT evaluated as geometry. But we
        // ALSO try to normalize it into a structured, machine-dischargeable form
        // (a `clearance`/`interference` comparison over two parts) so Milestone 2
        // can MEASURE it post-build. A predicate we cannot normalize is recorded
        // with `predicate: None`; the discharge engine then reports it as
        // indeterminate (an unsupported predicate), never a silent pass.
        let description = describe_expr(&args[0]);
        let predicate = self.normalize_obligation_predicate(&args[0], scope);
        // Resolve the target (must name a declared target).
        let target_v = self.eval_expr(&args[1], scope)?;
        let target = match target_v {
            Value::Target(name) => name,
            other => {
                self.fatal(
                    format!(
                        "second argument of `obligation` must be a target, found {}",
                        other.kind_name()
                    ),
                    args[1].span(),
                    "E0321",
                );
                return Err(Abort);
            }
        };
        self.design.obligations.push(Obligation {
            description,
            target,
            predicate,
            span,
        });
        Ok(Value::Unit)
    }

    /// Try to normalize an obligation predicate into a structured, dischargeable
    /// [`ObligationPredicate`]: `metric(a, b) <op> threshold`, where `metric` is
    /// `clearance` or `interference`, `<op>` is a comparison, and `threshold` is a
    /// compile-time-known dimensioned value.
    ///
    /// Returns `None` (so the obligation is recorded as unstructured) whenever the
    /// predicate does not fit this shape — never an error and never a panic.
    /// Resolving the part operands and the threshold MUST NOT mutate the design
    /// (no shapes/diagnostics added): this is a side-effect-free normalization
    /// pass run alongside the textual capture. Resolution failures are silently
    /// treated as "not normalizable" (the discharge engine handles the resulting
    /// indeterminacy), so we resolve part identifiers directly from scope rather
    /// than via the diagnostic-emitting `eval_expr`.
    fn normalize_obligation_predicate(
        &self,
        pred: &Expr,
        scope: &Scope,
    ) -> Option<ObligationPredicate> {
        // The predicate must be a relational comparison.
        let Expr::Binary { op, lhs, rhs, span } = pred else {
            return None;
        };
        let cmp = match op {
            BinOp::Ge => CompareOp::Ge,
            BinOp::Gt => CompareOp::Gt,
            BinOp::Le => CompareOp::Le,
            BinOp::Lt => CompareOp::Lt,
            BinOp::Eq => CompareOp::Eq,
            // An arithmetic operator is not a predicate.
            BinOp::Add | BinOp::Sub | BinOp::Mul | BinOp::Div => return None,
        };
        // One side is the metric call, the other is the threshold. Accept either
        // ordering (`clearance(a,b) >= 0.2mm` or `0.2mm <= clearance(a,b)`), but
        // canonicalize so the metric is always on the left of the recorded op.
        if let Some((metric, a, b)) = self.match_metric_call(lhs, scope) {
            let threshold = self.const_quantity(rhs, scope)?;
            return Some(ObligationPredicate {
                metric,
                a,
                b,
                op: cmp,
                threshold,
                span: *span,
            });
        }
        if let Some((metric, a, b)) = self.match_metric_call(rhs, scope) {
            let threshold = self.const_quantity(lhs, scope)?;
            // Flip the operator so it still reads metric-on-the-left.
            let flipped = match cmp {
                CompareOp::Ge => CompareOp::Le,
                CompareOp::Le => CompareOp::Ge,
                CompareOp::Gt => CompareOp::Lt,
                CompareOp::Lt => CompareOp::Gt,
                CompareOp::Eq => CompareOp::Eq,
            };
            return Some(ObligationPredicate {
                metric,
                a,
                b,
                op: flipped,
                threshold,
                span: *span,
            });
        }
        None
    }

    /// Recognize a `clearance(a, b)` / `interference(a, b)` call and resolve its
    /// two part operands to [`ShapeId`]s (read directly from scope; no design
    /// mutation, no diagnostics). Returns `None` if `expr` is not such a call or
    /// its operands are not two shapes.
    fn match_metric_call(&self, expr: &Expr, scope: &Scope) -> Option<(Metric, ShapeId, ShapeId)> {
        let Expr::Call { callee, args, .. } = expr else {
            return None;
        };
        let Expr::Ident { name, .. } = callee.as_ref() else {
            return None;
        };
        let metric = match name.as_str() {
            "clearance" => Metric::Clearance,
            "interference" => Metric::Interference,
            _ => return None,
        };
        if args.len() != 2 {
            return None;
        }
        let a = self.const_shape(&args[0], scope)?;
        let b = self.const_shape(&args[1], scope)?;
        Some((metric, a, b))
    }

    /// Resolve an expression to a [`ShapeId`] purely from scope/params, WITHOUT
    /// mutating the design or emitting diagnostics. Handles a bare identifier
    /// bound to a shape (`g1`) and field access that keeps the base shape
    /// (`body.axis`). Returns `None` for anything else.
    fn const_shape(&self, expr: &Expr, scope: &Scope) -> Option<ShapeId> {
        match expr {
            Expr::Ident { name, .. } => match scope.lookup(name).or_else(|| self.params.get(name)) {
                Some(Value::Shape(id)) => Some(*id),
                Some(Value::Face(fr)) => Some(fr.shape),
                _ => None,
            },
            Expr::Field { base, .. } => self.const_shape(base, scope),
            _ => None,
        }
    }

    /// Evaluate an expression to a constant [`Quantity`] WITHOUT mutating the
    /// design or emitting diagnostics (used for an obligation threshold). Supports
    /// the constant arithmetic the reference programs use for thresholds; anything
    /// non-constant yields `None`.
    fn const_quantity(&self, expr: &Expr, scope: &Scope) -> Option<Quantity> {
        match expr {
            Expr::Number { value, unit, .. } => {
                crate::units::quantity_from_literal(*value, unit).ok()
            }
            Expr::Int { value, .. } => Some(Quantity::count(*value as f64)),
            Expr::Ident { name, .. } => {
                match scope.lookup(name).or_else(|| self.params.get(name)) {
                    Some(Value::Number(q)) => Some(*q),
                    _ => None,
                }
            }
            Expr::Unary {
                op: UnOp::Neg,
                operand,
                ..
            } => {
                let q = self.const_quantity(operand, scope)?;
                Some(Quantity::new(-q.value, q.dim))
            }
            Expr::Binary { op, lhs, rhs, .. } => {
                let l = self.const_quantity(lhs, scope)?;
                let r = self.const_quantity(rhs, scope)?;
                match op {
                    BinOp::Add => l.checked_add(r).ok(),
                    BinOp::Sub => l.checked_sub(r).ok(),
                    BinOp::Mul => l.checked_mul(r).ok(),
                    BinOp::Div => l.checked_div(r).ok(),
                    // A comparison is not a quantity.
                    BinOp::Ge | BinOp::Gt | BinOp::Le | BinOp::Lt | BinOp::Eq => None,
                }
            }
            _ => None,
        }
    }

    /// `provide(face, Signature)`: register a typed interface on a named face.
    fn eval_provide(&mut self, args: &[Expr], span: Span, scope: &mut Scope) -> EvalOut<Value> {
        if args.len() != 2 {
            self.fatal(
                format!("`provide` takes 2 arguments, found {}", args.len()),
                span,
                "E0322",
            );
            return Err(Abort);
        }
        let face_v = self.eval_expr(&args[0], scope)?;
        let face = match face_v {
            Value::Face(fr) => fr,
            // Providing onto an already-provided face: keep the same FaceRef.
            Value::Interface(idx) => self.design.interfaces[idx].face.clone(),
            other => {
                self.fatal(
                    format!(
                        "first argument of `provide` must be a named face, found {}",
                        other.kind_name()
                    ),
                    args[0].span(),
                    "E0323",
                );
                return Err(Abort);
            }
        };
        let sig_v = self.eval_expr(&args[1], scope)?;
        let signature = match sig_v {
            Value::Signature(s) => s,
            other => {
                self.fatal(
                    format!(
                        "second argument of `provide` must be an interface signature, found {}",
                        other.kind_name()
                    ),
                    args[1].span(),
                    "E0324",
                );
                return Err(Abort);
            }
        };
        self.design.interfaces.push(Interface {
            face,
            signature,
            span,
        });
        Ok(Value::Unit)
    }

    /// `connect(a, b)`: pair two provided interfaces. Resolves each operand to an
    /// interface index and records the [`Connection`]; the checker validates the
    /// pairing (unification + fit arithmetic). It ALSO records the POSITIONING
    /// counterpart — a [`Connector`] classified by the two interface signatures
    /// (Milestone 4) — so the existing `connect(...)` doubles as the positioning
    /// operator with no new syntax (gear-mesh / coaxial / face-mate).
    fn eval_connect(&mut self, args: &[Expr], span: Span, scope: &mut Scope) -> EvalOut<Value> {
        if args.len() != 2 {
            self.fatal(
                format!("`connect` takes 2 arguments, found {}", args.len()),
                span,
                "E0325",
            );
            return Err(Abort);
        }
        let lhs = self.resolve_connect_operand(&args[0], scope)?;
        let rhs = self.resolve_connect_operand(&args[1], scope)?;
        self.design.connections.push(Connection { lhs, rhs, span });
        // Record the positioning connector, classified by the joined signatures.
        // The interface indices were just resolved, so they are in range; stay
        // defensive (no panic) if a future change makes them not be.
        if let (Some(a_if), Some(b_if)) = (
            self.design.interfaces.get(lhs),
            self.design.interfaces.get(rhs),
        ) {
            let kind = Connector::classify(&a_if.signature, &b_if.signature);
            self.design
                .add_connector(Connector::new(kind, lhs, rhs, span));
        }
        Ok(Value::Unit)
    }

    /// `bolt(a, b, screw)`: a fastener CONNECTOR (Milestone 4). It joins two
    /// mounting interfaces (the made parts' clearance holes, resolved like
    /// `connect` operands) and consumes a norm screw (a [`crate::ir::StandardPart`]
    /// — e.g. `cap_screw(M8, 40)`), recording a [`ConnectorKind::Bolted`] connector.
    /// A bolted connector imposes coaxial clearance holes + flush faces (removes 5
    /// DOF; leaves spin about the bolt axis). This is the minimal fastener surface
    /// — the v2 redesign reshapes it later.
    fn eval_bolt(&mut self, args: &[Expr], span: Span, scope: &mut Scope) -> EvalOut<Value> {
        if args.len() != 3 {
            self.fatal(
                format!("`bolt` takes 3 arguments, found {}", args.len()),
                span,
                "E0350",
            );
            return Err(Abort);
        }
        let a = self.resolve_connect_operand(&args[0], scope)?;
        let b = self.resolve_connect_operand(&args[1], scope)?;
        // The third operand is the norm fastener: it must evaluate to a standard
        // part (e.g. a `cap_screw(...)` call, or a name bound to one).
        let fastener_v = self.eval_expr(&args[2], scope)?;
        let fastener = match fastener_v {
            Value::StandardPart(idx) => idx,
            other => {
                self.fatal(
                    format!(
                        "third argument of `bolt` must be a norm fastener (a standard part), found {}",
                        other.kind_name()
                    ),
                    args[2].span(),
                    "E0351",
                );
                return Err(Abort);
            }
        };
        self.design
            .add_connector(Connector::new(ConnectorKind::Bolted { fastener }, a, b, span));
        Ok(Value::Unit)
    }

    /// Resolve a `connect` operand expression to an interface index. The operand
    /// is either `mesh(part)` (already an interface) or a face access on a part
    /// that carries a provided interface (e.g. `a.inner`).
    fn resolve_connect_operand(&mut self, arg: &Expr, scope: &mut Scope) -> EvalOut<usize> {
        let v = self.eval_expr(arg, scope)?;
        match v {
            Value::Interface(idx) => Ok(idx),
            Value::Face(face) => {
                // No interface was provided on this exact face.
                self.fatal(
                    format!(
                        "`connect` operand names face `{}` but no interface is provided there",
                        face.name
                    ),
                    arg.span(),
                    "E0326",
                );
                Err(Abort)
            }
            other => {
                self.fatal(
                    format!(
                        "`connect` operands must be provided interfaces, found {}",
                        other.kind_name()
                    ),
                    arg.span(),
                    "E0327",
                );
                Err(Abort)
            }
        }
    }

    // -- standard-part builders --------------------------------------------

    /// Instantiate a norm-referenced standard (purchased) part from a builder call
    /// (`cap_screw(M8, 20)` / `hex_nut(M8)` / `ball_bearing(608)`).
    ///
    /// The arguments are DESIGNATION tokens, read literally (an identifier `M8`, an
    /// integer `608`, a length `20`), NOT evaluated as expressions — so a bare `M8`
    /// is a designation, not an unbound name. The reconstructed designation string
    /// is looked up in the cited norm tables via [`crate::standard`]; the resulting
    /// [`crate::ir::StandardPart`] is recorded into the design and returned as a
    /// [`Value::StandardPart`]. An unknown designation / non-standard length is a
    /// localized compile error (never a panic).
    fn eval_standard_builder(
        &mut self,
        name: &str,
        args: &[Expr],
        span: Span,
    ) -> EvalOut<Value> {
        let part = match name {
            "cap_screw" => {
                // cap_screw(size, length): an identifier size + an integer length,
                // assembled into an `M<size>x<length>` designation.
                if args.len() != 2 {
                    self.fatal(
                        format!("`cap_screw` takes 2 arguments, found {}", args.len()),
                        span,
                        "E0340",
                    );
                    return Err(Abort);
                }
                let size = self.designation_token(&args[0])?;
                let length = self.designation_token(&args[1])?;
                let designation = format!("{}x{}", size, length);
                crate::standard::cap_screw(&designation, span)
            }
            "hex_nut" => {
                if args.len() != 1 {
                    self.fatal(
                        format!("`hex_nut` takes 1 argument, found {}", args.len()),
                        span,
                        "E0341",
                    );
                    return Err(Abort);
                }
                let size = self.designation_token(&args[0])?;
                crate::standard::hex_nut(&size, span)
            }
            "ball_bearing" => {
                if args.len() != 1 {
                    self.fatal(
                        format!("`ball_bearing` takes 1 argument, found {}", args.len()),
                        span,
                        "E0342",
                    );
                    return Err(Abort);
                }
                let designation = self.designation_token(&args[0])?;
                crate::standard::ball_bearing(&designation, span)
            }
            _ => unreachable!("eval_standard_builder gate is exhaustive"),
        };
        match part {
            Ok(p) => {
                let idx = self.design.add_standard_part(p);
                Ok(Value::StandardPart(idx))
            }
            Err(e) => {
                // The factory's "unknown designation" / "non-standard length"
                // message, localized to the builder call.
                self.fatal(e.message, span, "E0343");
                Err(Abort)
            }
        }
    }

    /// Read a norm-designation token from an argument expression WITHOUT evaluating
    /// it as an ordinary expression: an identifier (`M8`), an integer (`608`), or a
    /// unit-less number (a length `20`). Anything else is a localized error.
    ///
    /// Returns the token's source text as a `String`, to be assembled into a
    /// designation. (No string literals exist in the surface yet, so designations
    /// are expressed with these bare tokens — see [`crate::standard`]'s scope note.)
    fn designation_token(&mut self, expr: &Expr) -> EvalOut<String> {
        match expr {
            Expr::Ident { name, .. } => Ok(name.clone()),
            Expr::Int { value, .. } => Ok(value.to_string()),
            // A unit-less real (e.g. a length `20`) is accepted; render it without
            // a spurious trailing `.0` so `M8x20` (not `M8x20.0`) is formed.
            Expr::Number { value, unit, span } if unit.is_empty() => {
                if value.fract() != 0.0 || *value < 0.0 || !value.is_finite() {
                    self.fatal(
                        "a standard-part designation length must be a non-negative whole number",
                        *span,
                        "E0344",
                    );
                    return Err(Abort);
                }
                Ok(crate::ir::format_value(*value))
            }
            other => {
                self.fatal(
                    format!(
                        "expected a norm designation token (an identifier like `M8` or an integer like `608`), found {}",
                        describe_expr(other)
                    ),
                    other.span(),
                    "E0345",
                );
                Err(Abort)
            }
        }
    }

    // -- helpers ------------------------------------------------------------

    /// Find the first provided interface attached to `shape` whose signature
    /// matches `pred`. Deterministic (interfaces are a `Vec` in provide order).
    fn find_interface(&self, shape: ShapeId, pred: impl Fn(&Signature) -> bool) -> Option<usize> {
        self.design
            .interfaces
            .iter()
            .position(|i| i.face.shape == shape && pred(&i.signature))
    }

    /// Fetch argument `i` as a [`Quantity`], or abort with a localized error.
    fn arg_number(
        &mut self,
        fname: &str,
        argv: &[(Value, Span)],
        i: usize,
        span: Span,
    ) -> EvalOut<Quantity> {
        match argv.get(i) {
            Some((Value::Number(q), _)) => Ok(*q),
            Some((other, aspan)) => {
                self.fatal(
                    format!(
                        "argument {} of `{}` must be a number, found {}",
                        i + 1,
                        fname,
                        other.kind_name()
                    ),
                    *aspan,
                    "E0328",
                );
                Err(Abort)
            }
            None => {
                self.fatal(
                    format!("`{}` is missing argument {}", fname, i + 1),
                    span,
                    "E0328",
                );
                Err(Abort)
            }
        }
    }

    /// Fetch argument `i` as a shape id, or abort with a localized error.
    fn arg_shape(
        &mut self,
        fname: &str,
        argv: &[(Value, Span)],
        i: usize,
        span: Span,
    ) -> EvalOut<ShapeId> {
        match argv.get(i) {
            Some((Value::Shape(id), _)) => Ok(*id),
            Some((other, aspan)) => {
                self.fatal(
                    format!(
                        "argument {} of `{}` must be a shape, found {}",
                        i + 1,
                        fname,
                        other.kind_name()
                    ),
                    *aspan,
                    "E0329",
                );
                Err(Abort)
            }
            None => {
                self.fatal(
                    format!("`{}` is missing argument {}", fname, i + 1),
                    span,
                    "E0329",
                );
                Err(Abort)
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Scope
// ---------------------------------------------------------------------------

/// A flat local scope: a `Vec` of bindings searched most-recent-first. M0
/// functions have a single block scope; ordering is deterministic.
struct Scope {
    bindings: Vec<(String, Value)>,
}

impl Scope {
    fn new() -> Self {
        Scope {
            bindings: Vec::new(),
        }
    }

    fn bind(&mut self, name: String, value: Value) {
        self.bindings.push((name, value));
    }

    fn lookup(&self, name: &str) -> Option<&Value> {
        self.bindings
            .iter()
            .rev()
            .find(|(n, _)| n == name)
            .map(|(_, v)| v)
    }
}

// ---------------------------------------------------------------------------
// Free helpers
// ---------------------------------------------------------------------------

/// Render an expression back to compact source-like text for diagnostics
/// (e.g. `require(...)` descriptions, obligation predicates). Deterministic and
/// locale-independent. Not a full pretty-printer — just enough to identify the
/// predicate in a message.
fn describe_expr(expr: &Expr) -> String {
    match expr {
        Expr::Number { value, unit, .. } => {
            if unit.is_empty() {
                crate::ir::trim_float(*value)
            } else {
                format!("{}{}", crate::ir::trim_float(*value), unit)
            }
        }
        Expr::Int { value, .. } => value.to_string(),
        Expr::Ident { name, .. } => name.clone(),
        Expr::Unary { operand, .. } => format!("-{}", describe_expr(operand)),
        Expr::Binary { op, lhs, rhs, .. } => {
            format!(
                "{} {} {}",
                describe_expr(lhs),
                op.symbol(),
                describe_expr(rhs)
            )
        }
        Expr::Call { callee, args, .. } => {
            let cs = describe_expr(callee);
            let parts: Vec<String> = args.iter().map(describe_expr).collect();
            format!("{}({})", cs, parts.join(", "))
        }
        Expr::Field { base, field, .. } => format!("{}.{}", describe_expr(base), field.node),
        Expr::StructLit { name, .. } => format!("{}{{..}}", name.node),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::lexer::lex;
    use crate::parser::parse;

    /// Parse `src` (asserting clean lex/parse) and evaluate it.
    fn eval(src: &str) -> EvalResult {
        let lexed = lex(src);
        assert!(lexed.errors.is_empty(), "lex errors: {:?}", lexed.errors);
        let parsed = parse(lexed.tokens, src.len());
        assert!(
            parsed.errors.is_empty(),
            "parse errors: {:?}",
            parsed.errors
        );
        evaluate(&parsed.program)
    }

    fn eval_fuel(src: &str, fuel: u64) -> EvalResult {
        let lexed = lex(src);
        assert!(lexed.errors.is_empty(), "lex errors: {:?}", lexed.errors);
        let parsed = parse(lexed.tokens, src.len());
        assert!(
            parsed.errors.is_empty(),
            "parse errors: {:?}",
            parsed.errors
        );
        evaluate_with_fuel(&parsed.program, fuel)
    }

    const REFERENCE: &str = r#"
        param module: Length = 2.0mm;
        param z1: Count = 17;
        param z2: Count = 31;
        param pa: Angle = 20deg;

        target fdm = FDM { min_wall: 1.2mm, max_overhang: 45deg };

        struct Bore     { d: Length, fit: FitClass }
        struct GearMesh { module: Length, pa: Angle, teeth: Count }

        fn gear(module: Length, teeth: Count, pa: Angle, bore: Length) -> Solid {
            require(teeth >= 8);
            let pitch_d: Length = module * teeth;
            require(bore < pitch_d - 4.0*module);

            let axis: Axis = datum_z();
            let blank = cylinder(pitch_d, 6.0mm, axis);
            let body  = bore_hole(blank, bore, axis);

            provide(body.inner, Bore { d: bore, fit: H7 });
            provide(body.axis,  GearMesh { module: module, pa: pa, teeth: teeth });
            return body;
        }

        fn gear_pair() -> Solid {
            let g1 = gear(module, z1, pa, 8.0mm);
            let g2 = gear(module, z2, pa, 8.0mm);

            connect(mesh(g1), mesh(g2));
            ensure(center_distance(g1, g2) == module*(z1+z2)/2);

            obligation(clearance(g1, g2) >= 0.2mm, fdm);
            return union(g1, g2);
        }
    "#;

    #[test]
    fn reference_program_evaluates_without_errors() {
        let r = eval(REFERENCE);
        assert!(
            !r.has_errors(),
            "reference program should evaluate cleanly, got: {:?}",
            r.diagnostics
        );
    }

    #[test]
    fn reference_builds_the_expected_ir() {
        let r = eval(REFERENCE);
        let d = &r.design;
        // Two gears, each: datum_z + cylinder + bore_hole = 3 shapes; plus a
        // union. 2*3 + 1 = 7 shapes.
        assert_eq!(d.shapes.len(), 7, "shape count");
        // Each gear provides 2 interfaces (Bore + GearMesh) => 4 interfaces.
        assert_eq!(d.interfaces.len(), 4, "interface count");
        // One connect, one obligation, one ensure, four requires (2 per gear).
        assert_eq!(d.connections.len(), 1, "connection count");
        assert_eq!(d.obligations.len(), 1, "obligation count");
        assert_eq!(d.ensures.len(), 1, "ensure count");
        assert_eq!(d.requirements.len(), 4, "requirement count");
        // The target was recorded.
        assert!(d.targets.contains_key("fdm"));
    }

    #[test]
    fn params_are_compile_time_constants() {
        // pitch_d = module * z1 = 2 * 17 = 34mm; the first cylinder's diameter.
        let r = eval(REFERENCE);
        let cyl = r
            .design
            .shapes
            .iter()
            .find_map(|s| match &s.kind {
                crate::ir::ShapeKind::Cylinder { diameter, .. } => Some(*diameter),
                _ => None,
            })
            .expect("there is a cylinder");
        assert!(crate::units::approx_eq(cyl.value, 34.0, 1e-9));
    }

    #[test]
    fn ensure_center_distance_holds_statically() {
        // center_distance(g1,g2) = (34 + 62)/2 = 48mm; module*(z1+z2)/2 = 48mm.
        let r = eval(REFERENCE);
        let e = &r.design.ensures[0];
        assert!(e.holds, "the center-distance ensure should hold statically");
    }

    #[test]
    fn require_predicate_value_is_recorded() {
        // `require(teeth >= 8)` with teeth 17 and 31 both hold.
        let r = eval(REFERENCE);
        assert!(r.design.requirements.iter().all(|req| req.holds));
    }

    #[test]
    fn obligation_predicate_is_recorded_textually_not_evaluated() {
        // The clearance(...) predicate is described, never run (no geometry).
        let r = eval(REFERENCE);
        let o = &r.design.obligations[0];
        assert!(o.description.contains("clearance"));
        assert!(o.description.contains(">="));
        assert_eq!(o.target, "fdm");
    }

    #[test]
    fn mesh_resolves_the_gearmesh_interface() {
        let r = eval(REFERENCE);
        let c = &r.design.connections[0];
        // Both connected interfaces must be GearMesh signatures.
        assert!(matches!(
            r.design.interfaces[c.lhs].signature,
            Signature::GearMesh { .. }
        ));
        assert!(matches!(
            r.design.interfaces[c.rhs].signature,
            Signature::GearMesh { .. }
        ));
    }

    #[test]
    fn fuel_exhaustion_is_an_error_not_a_loop() {
        // A tiny fuel budget cannot evaluate the reference program; it must abort
        // with a localized budget error rather than loop or panic.
        let r = eval_fuel(REFERENCE, 5);
        assert!(r.has_errors());
        assert!(
            r.diagnostics
                .iter()
                .any(|d| d.message.contains("budget exceeded")),
            "expected a budget-exceeded error, got: {:?}",
            r.diagnostics
        );
    }

    #[test]
    fn deep_expression_triggers_the_fuel_limit() {
        // A deliberately deep arithmetic expression: with a modest budget it must
        // be rejected, proving the step counter bounds evaluation.
        let src = r#"
            fn main() {
                let x: Count = 1 + 1 + 1 + 1 + 1 + 1 + 1 + 1 + 1 + 1
                             + 1 + 1 + 1 + 1 + 1 + 1 + 1 + 1 + 1 + 1;
            }
        "#;
        let r = eval_fuel(src, 8);
        assert!(r.has_errors(), "deep expr with tiny fuel must be rejected");
        assert!(r
            .diagnostics
            .iter()
            .any(|d| d.message.contains("budget exceeded")));
    }

    #[test]
    fn unbound_name_is_a_localized_error_not_panic() {
        let src = r#"
            fn main() {
                let x: Length = mystery_value;
            }
        "#;
        let r = eval(src);
        assert!(r.has_errors());
        assert!(r
            .diagnostics
            .iter()
            .any(|d| d.message.contains("unbound name `mystery_value`")));
    }

    #[test]
    fn deeply_nested_expression_is_rejected_not_a_stack_overflow() {
        // A pathologically deep expression must be rejected with a localized
        // diagnostic, never crash the process. The fuel budget bounds step count
        // but not native stack depth, so the expression-depth guard is what makes
        // this safe. Give it ample fuel so the *depth* guard (not fuel) fires.
        let mut deep = String::from("fn f() -> Count { return 1");
        for _ in 0..5000 {
            deep.push_str(" + 1");
        }
        deep.push_str("; }");
        let r = eval_fuel(&deep, u64::MAX);
        assert!(r.has_errors(), "an over-deep expression must be rejected");
        assert!(
            r.diagnostics
                .iter()
                .any(|d| d.message.contains("nested too deeply")),
            "expected a nesting-depth error, got: {:?}",
            r.diagnostics
        );
    }

    #[test]
    fn press_fit_records_two_bore_interfaces() {
        // Mirrors examples/bad_fit.datum: two seats each provide a Bore on
        // `.inner`; connect pairs them.
        let src = r#"
            struct Bore  { d: Length, fit: FitClass }

            fn seat(d: Length) -> Solid {
                let axis: Axis = datum_z();
                let blank = cylinder(d, 6.0mm, axis);
                let body  = bore_hole(blank, d, axis);
                provide(body.inner, Bore { d: d, fit: H7 });
                return body;
            }

            fn press_fit() -> Solid {
                let a = seat(8.0mm);
                let b = seat(8.0mm);
                connect(a.inner, b.inner);
                return union(a, b);
            }
        "#;
        let r = eval(src);
        assert!(!r.has_errors(), "press-fit evaluates: {:?}", r.diagnostics);
        assert_eq!(r.design.interfaces.len(), 2);
        assert_eq!(r.design.connections.len(), 1);
        let c = &r.design.connections[0];
        assert!(matches!(
            r.design.interfaces[c.lhs].signature,
            Signature::Bore { .. }
        ));
    }

    // -- Milestone 4: connectors derived from connect()/bolt() -------------

    #[test]
    fn connect_records_a_positioning_connector_classified_by_signature() {
        // The generalized `connect(...)` doubles as the positioning operator: a
        // gear-mesh pairing yields a GearMesh connector, a bore/shaft press-fit
        // yields a Coaxial one — with no new syntax.
        let r = eval(REFERENCE);
        assert!(!r.has_errors(), "reference evaluates: {:?}", r.diagnostics);
        // One connect => one positioning connector.
        assert_eq!(r.design.connections.len(), 1);
        assert_eq!(r.design.connectors.len(), 1);
        let conn = &r.design.connectors[0];
        assert_eq!(conn.kind, crate::ir::ConnectorKind::GearMesh);
        // It joins the two GearMesh interfaces the connect paired.
        assert!(matches!(
            r.design.interfaces[conn.a].signature,
            Signature::GearMesh { .. }
        ));
        // A meshed gear is meant to spin: the connector declares Rz intentional.
        assert!(conn.intended_free.contains(crate::ir::Dof::Rz));
        // GearMesh removes 5 DOF.
        assert_eq!(conn.removed_dof().count(), 5);
    }

    #[test]
    fn press_fit_connect_yields_a_coaxial_connector() {
        let src = r#"
            struct Bore  { d: Length, fit: FitClass }
            struct Shaft { d: Length, fit: FitClass }

            fn seat() -> Solid {
                let axis: Axis = datum_z();
                let blank = cylinder(20.0mm, 6.0mm, axis);
                let body  = bore_hole(blank, 8.0mm, axis);
                provide(body.inner, Bore { d: 8.0mm, fit: H7 });
                return body;
            }

            fn pin() -> Solid {
                let axis: Axis = datum_z();
                let body = cylinder(8.0mm, 12.0mm, axis);
                provide(body.axis, Shaft { d: 8.0mm, fit: g6 });
                return body;
            }

            fn pressed() -> Solid {
                let a = seat();
                let b = pin();
                connect(a.inner, b.axis);
                return union(a, b);
            }
        "#;
        let r = eval(src);
        assert!(!r.has_errors(), "press-fit evaluates: {:?}", r.diagnostics);
        assert_eq!(r.design.connectors.len(), 1);
        // A shaft-in-bore press fit is a coaxial mate (4 DOF removed, no default
        // intentional freedom).
        let conn = &r.design.connectors[0];
        assert_eq!(conn.kind, crate::ir::ConnectorKind::Coaxial);
        assert_eq!(conn.removed_dof().count(), 4);
        assert!(conn.intended_free.is_empty());
    }

    #[test]
    fn bolt_creates_a_bolted_connector_linking_two_parts() {
        // `bolt(a, b, screw)` joins two clearance-hole interfaces with a norm screw,
        // recording a Bolted connector that names its two interfaces + its fastener.
        let src = r#"
            struct Bore { d: Length, fit: FitClass }

            fn plate() -> Solid {
                let axis: Axis = datum_z();
                let blank = cylinder(24.0mm, 6.0mm, axis);
                let body  = bore_hole(blank, 8.0mm, axis);
                provide(body.inner, Bore { d: 8.0mm, fit: H12 });
                return body;
            }

            fn bolted() -> Solid {
                let a = plate();
                let b = plate();
                let screw = cap_screw(M8, 40);
                bolt(a.inner, b.inner, screw);
                return union(a, b);
            }
        "#;
        let r = eval(src);
        assert!(!r.has_errors(), "bolted assembly evaluates: {:?}", r.diagnostics);
        // The screw was recorded as a standard part.
        assert_eq!(r.design.standard_parts.len(), 1);
        assert_eq!(r.design.standard_parts[0].designation, "M8x40");
        // One Bolted connector, joining the two clearance holes, using the screw.
        assert_eq!(r.design.connectors.len(), 1);
        let conn = &r.design.connectors[0];
        assert!(matches!(conn.kind, crate::ir::ConnectorKind::Bolted { .. }));
        assert_eq!(conn.fastener(), Some(0), "uses standard part #0 (the screw)");
        // A bolted joint removes 5 DOF, leaving spin about the bolt axis.
        assert_eq!(conn.removed_dof().count(), 5);
        assert!(!conn.removed_dof().contains(crate::ir::Dof::Rz));
        // Both joined interfaces are the plates' clearance-hole bores.
        assert!(matches!(
            r.design.interfaces[conn.a].signature,
            Signature::Bore { .. }
        ));
        assert!(matches!(
            r.design.interfaces[conn.b].signature,
            Signature::Bore { .. }
        ));
        // `bolt` does NOT record a Connection (it is purely a positioning
        // connector, not a signature-unification pairing).
        assert!(r.design.connections.is_empty());
    }

    #[test]
    fn bolt_rejects_a_non_fastener_third_argument() {
        // The third operand of `bolt` must be a norm fastener; a face is rejected
        // with a localized error (never a panic).
        let src = r#"
            struct Bore { d: Length, fit: FitClass }

            fn plate() -> Solid {
                let axis: Axis = datum_z();
                let blank = cylinder(24.0mm, 6.0mm, axis);
                let body  = bore_hole(blank, 8.0mm, axis);
                provide(body.inner, Bore { d: 8.0mm, fit: H12 });
                return body;
            }

            fn bad() -> Solid {
                let a = plate();
                let b = plate();
                bolt(a.inner, b.inner, a.inner);
                return union(a, b);
            }
        "#;
        let r = eval(src);
        assert!(r.has_errors(), "a non-fastener third arg must be rejected");
        assert!(
            r.diagnostics
                .iter()
                .any(|d| d.message.contains("must be a norm fastener")),
            "expected a fastener-type error, got: {:?}",
            r.diagnostics
        );
    }

    #[test]
    fn bolt_arity_is_checked() {
        let src = r#"
            struct Bore { d: Length, fit: FitClass }

            fn plate() -> Solid {
                let axis: Axis = datum_z();
                let blank = cylinder(24.0mm, 6.0mm, axis);
                let body  = bore_hole(blank, 8.0mm, axis);
                provide(body.inner, Bore { d: 8.0mm, fit: H12 });
                return body;
            }

            fn bad() -> Solid {
                let a = plate();
                let screw = cap_screw(M8, 40);
                bolt(a.inner, screw);
                return a;
            }
        "#;
        let r = eval(src);
        assert!(r.has_errors());
        assert!(r
            .diagnostics
            .iter()
            .any(|d| d.message.contains("`bolt` takes 3 arguments")));
    }

    // -- Milestone 5: param OVERRIDES --------------------------------------

    /// Parse `src` and evaluate it with the given param overrides.
    fn eval_overrides(src: &str, overrides: &BTreeMap<String, Quantity>) -> EvalResult {
        let lexed = lex(src);
        assert!(lexed.errors.is_empty(), "lex errors: {:?}", lexed.errors);
        let parsed = parse(lexed.tokens, src.len());
        assert!(parsed.errors.is_empty(), "parse errors: {:?}", parsed.errors);
        evaluate_with_overrides(&parsed.program, overrides)
    }

    const OVERRIDE_SRC: &str = r#"
        param outer_d: Length = 20.0mm;
        fn part() -> Solid {
            let axis: Axis = datum_z();
            let body = cylinder(outer_d, 10.0mm, axis);
            return body;
        }
    "#;

    #[test]
    fn a_param_override_replaces_the_default_in_the_built_ir() {
        // Overriding `outer_d` with 7mm re-derives the geometry: the cylinder's
        // diameter is the override, not the 20mm default.
        let mut overrides = BTreeMap::new();
        overrides.insert("outer_d".to_string(), Quantity::mm(7.0));
        let r = eval_overrides(OVERRIDE_SRC, &overrides);
        assert!(!r.has_errors(), "override evaluates: {:?}", r.diagnostics);
        let dia = r
            .design
            .shapes
            .iter()
            .find_map(|s| match &s.kind {
                crate::ir::ShapeKind::Cylinder { diameter, .. } => Some(diameter.value),
                _ => None,
            })
            .expect("a cylinder");
        assert!(
            crate::units::approx_eq(dia, 7.0, 1e-9),
            "the override (7mm) should drive the cylinder diameter, got {dia}"
        );
    }

    #[test]
    fn an_empty_override_map_is_exactly_the_ordinary_default() {
        // With no overrides the default (20mm) is used — the back-compat path.
        let r = eval_overrides(OVERRIDE_SRC, &BTreeMap::new());
        assert!(!r.has_errors());
        let dia = r
            .design
            .shapes
            .iter()
            .find_map(|s| match &s.kind {
                crate::ir::ShapeKind::Cylinder { diameter, .. } => Some(diameter.value),
                _ => None,
            })
            .expect("a cylinder");
        assert!(crate::units::approx_eq(dia, 20.0, 1e-9));
    }

    #[test]
    fn an_override_for_a_nonexistent_param_is_a_clean_error_not_a_panic() {
        let mut overrides = BTreeMap::new();
        overrides.insert("not_a_param".to_string(), Quantity::mm(5.0));
        let r = eval_overrides(OVERRIDE_SRC, &overrides);
        assert!(r.has_errors(), "a typo'd override must be a clean error");
        assert!(
            r.diagnostics
                .iter()
                .any(|d| d.message.contains("does not name any declared param")),
            "expected a non-existent-param error, got: {:?}",
            r.diagnostics
        );
    }

    #[test]
    fn an_override_with_the_wrong_dimension_is_a_clean_error() {
        // `outer_d` is a Length; overriding it with an Angle is a dimension error.
        let mut overrides = BTreeMap::new();
        overrides.insert(
            "outer_d".to_string(),
            Quantity::rad(20.0_f64.to_radians()),
        );
        let r = eval_overrides(OVERRIDE_SRC, &overrides);
        assert!(r.has_errors(), "a wrong-dimension override must be rejected");
        assert!(
            r.diagnostics.iter().any(|d| d.message.contains("dimension")),
            "expected a dimension error, got: {:?}",
            r.diagnostics
        );
    }

    #[test]
    fn a_non_finite_override_is_rejected_not_a_panic() {
        let mut overrides = BTreeMap::new();
        overrides.insert("outer_d".to_string(), Quantity::mm(f64::INFINITY));
        let r = eval_overrides(OVERRIDE_SRC, &overrides);
        assert!(r.has_errors());
        assert!(r
            .diagnostics
            .iter()
            .any(|d| d.message.contains("non-finite")));
    }

    #[test]
    fn a_count_override_keeps_the_count_dimension() {
        // A Count param overridden with a Count value binds with the param's
        // dimension. (Count/Dimensionless are mutually compatible scalar-likes.)
        let src = r#"
            param teeth: Count = 17;
            fn part() -> Solid {
                let axis: Axis = datum_z();
                let body = cylinder(2.0mm * teeth, 6.0mm, axis);
                return body;
            }
        "#;
        let mut overrides = BTreeMap::new();
        overrides.insert("teeth".to_string(), Quantity::count(25.0));
        let r = eval_overrides(src, &overrides);
        assert!(!r.has_errors(), "count override evaluates: {:?}", r.diagnostics);
        // pitch = 2mm * 25 = 50mm.
        let dia = r
            .design
            .shapes
            .iter()
            .find_map(|s| match &s.kind {
                crate::ir::ShapeKind::Cylinder { diameter, .. } => Some(diameter.value),
                _ => None,
            })
            .expect("a cylinder");
        assert!(crate::units::approx_eq(dia, 50.0, 1e-9), "got {dia}");
    }

    #[test]
    fn override_evaluation_is_deterministic() {
        let mut overrides = BTreeMap::new();
        overrides.insert("outer_d".to_string(), Quantity::mm(9.0));
        let r1 = eval_overrides(OVERRIDE_SRC, &overrides);
        let r2 = eval_overrides(OVERRIDE_SRC, &overrides);
        assert_eq!(r1.design, r2.design, "override evaluation must be reproducible");
    }
}
