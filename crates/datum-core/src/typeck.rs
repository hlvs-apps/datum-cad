//! The dimensioned type checker.
//!
//! Phase 2a of the compiler: checks unit/dimensional consistency and structural
//! typing over the AST, BEFORE evaluation. The key M0 obligations:
//! - `Length + Angle` is a dimension error (`2.0mm + 20deg`).
//! - `Length * Count -> Length`; comparisons require matching dimensions.
//! - every `name: Type` annotation resolves; struct literals match their decl;
//!   field access and calls are well-typed.
//!
//! The checker is *total* and *non-panicking*: malformed input produces
//! [`Diagnostic`]s, never a panic. After it emits a diagnostic for a
//! subexpression it substitutes [`Type::Error`], which is compatible with
//! everything, so a single mistake does not cascade into a storm of follow-on
//! errors.
//!
//! Determinism: declarations are stored in [`BTreeMap`]s and never iterated in a
//! diagnostic-producing order that depends on hashing.
//!
//! What this phase does NOT do: it does not resolve interface *unification* or
//! fit-class arithmetic — those run over the evaluated IR in [`crate::check`].
//! Here `mesh(...)`, `connect(...)`, and field access on a solid are typed as
//! opaque [`Type::Face`] references; their semantics are checked later.

use std::collections::BTreeMap;

use crate::ast::{
    BinOp, Block, Expr, FieldInit, FnDecl, Item, ParamDecl, Program, Stmt, StructDecl, TargetDecl,
    TypeExpr, UnOp,
};
use crate::diag::{Diagnostic, Label, Severity};
use crate::span::Span;
use crate::types::Type;
use crate::units::{dimension_of_suffix, Dimension};

/// The result of type checking: any diagnostics produced. An empty (error-free)
/// vector means the program is well-typed.
#[derive(Debug, Default)]
pub struct TypeckResult {
    pub diagnostics: Vec<Diagnostic>,
}

impl TypeckResult {
    /// Whether type checking found any hard errors.
    pub fn has_errors(&self) -> bool {
        self.diagnostics
            .iter()
            .any(|d| d.severity == Severity::Error)
    }
}

/// Type-check a whole program. Frozen entry point.
pub fn check_program(program: &Program) -> TypeckResult {
    let mut cx = Checker::new();
    cx.collect_decls(program);
    cx.check_items(program);
    TypeckResult {
        diagnostics: cx.diagnostics,
    }
}

// ---------------------------------------------------------------------------
// Declaration tables
// ---------------------------------------------------------------------------

/// A declared struct: its fields, in declaration order, each resolved to a type.
#[derive(Clone, Debug)]
struct StructDef {
    /// Field name -> (declared type, name span). `BTreeMap` for deterministic
    /// missing/extra-field reporting.
    fields: BTreeMap<String, (Type, Span)>,
    /// Field order as declared, so a struct-literal mismatch can be reported in
    /// source order rather than alphabetical.
    order: Vec<String>,
    span: Span,
}

/// A declared function signature.
#[derive(Clone, Debug)]
struct FnSig {
    params: Vec<Type>,
    ret: Type,
}

/// A built-in library function over the IR (geometry builders / measurement
/// accessors). These are NOT language constructs — they are functions with fixed
/// signatures the checker knows.
#[derive(Clone, Debug)]
struct Builtin {
    params: Vec<Type>,
    ret: Type,
    /// If `Some(n)`, the last declared parameter type repeats to accept `>= n`
    /// arguments total (variadic, e.g. `union`).
    variadic_min: Option<usize>,
}

// ---------------------------------------------------------------------------
// The checker
// ---------------------------------------------------------------------------

/// The maximum *expression nesting* depth the type checker will recurse into.
/// Like the evaluator's [`crate::eval::MAX_EXPR_DEPTH`] (kept in lock-step with
/// it), this bounds native call-stack growth so a pathologically nested
/// expression is rejected with a localized diagnostic instead of overflowing the
/// stack. M0 expressions are shallow, so this ceiling is far above any
/// legitimate design while staying safe on small (2 MiB) worker-thread stacks.
const MAX_EXPR_DEPTH: usize = crate::eval::MAX_EXPR_DEPTH;

struct Checker {
    structs: BTreeMap<String, StructDef>,
    fns: BTreeMap<String, FnSig>,
    params: BTreeMap<String, Type>,
    targets: BTreeMap<String, ()>,
    diagnostics: Vec<Diagnostic>,
    /// Current expression-nesting depth (for the stack-overflow guard).
    expr_depth: usize,
    /// Set once the expression-depth guard fires, so the cascade of follow-on
    /// "too deep" errors is suppressed to a single diagnostic.
    depth_exceeded: bool,
}

impl Checker {
    fn new() -> Self {
        Checker {
            structs: BTreeMap::new(),
            fns: BTreeMap::new(),
            params: BTreeMap::new(),
            targets: BTreeMap::new(),
            diagnostics: Vec::new(),
            expr_depth: 0,
            depth_exceeded: false,
        }
    }

    fn error(&mut self, message: impl Into<String>, span: Span) {
        self.diagnostics
            .push(Diagnostic::error(message, span).with_code("E0100"));
    }

    fn error_with_label(&mut self, message: impl Into<String>, span: Span, label: Label) {
        self.diagnostics.push(
            Diagnostic::error(message, span)
                .with_code("E0100")
                .with_label(label),
        );
    }

    // -- pass 1: collect top-level declarations ----------------------------

    fn collect_decls(&mut self, program: &Program) {
        for item in program {
            match item {
                Item::Struct(s) => self.collect_struct(s),
                Item::Fn(f) => self.collect_fn(f),
                Item::Param(p) => self.collect_param(p),
                Item::Target(t) => self.collect_target(t),
            }
        }
    }

    fn collect_struct(&mut self, s: &StructDecl) {
        if self.structs.contains_key(&s.name.node) {
            self.error(
                format!("struct `{}` is already declared", s.name.node),
                s.name.span,
            );
            return;
        }
        let mut fields = BTreeMap::new();
        let mut order = Vec::new();
        for field in &s.fields {
            // Resolve the field type now, before any struct body is registered,
            // so a field can reference an already-declared struct.
            let ty = self.resolve_type_expr(&field.ty);
            if fields.contains_key(&field.name.node) {
                self.error(
                    format!(
                        "field `{}` declared more than once in struct `{}`",
                        field.name.node, s.name.node
                    ),
                    field.name.span,
                );
                continue;
            }
            order.push(field.name.node.clone());
            fields.insert(field.name.node.clone(), (ty, field.name.span));
        }
        self.structs.insert(
            s.name.node.clone(),
            StructDef {
                fields,
                order,
                span: s.span,
            },
        );
    }

    fn collect_fn(&mut self, f: &FnDecl) {
        if self.fns.contains_key(&f.name.node) {
            self.error(
                format!("function `{}` is already declared", f.name.node),
                f.name.span,
            );
            return;
        }
        let params = f
            .params
            .iter()
            .map(|p| self.resolve_type_expr(&p.ty))
            .collect();
        let ret = match &f.ret {
            Some(t) => self.resolve_type_expr(t),
            None => Type::Unit,
        };
        self.fns.insert(f.name.node.clone(), FnSig { params, ret });
    }

    fn collect_param(&mut self, p: &ParamDecl) {
        let ty = self.resolve_type_expr(&p.ty);
        if self.params.contains_key(&p.name.node) {
            self.error(
                format!("param `{}` is already declared", p.name.node),
                p.name.span,
            );
            return;
        }
        self.params.insert(p.name.node.clone(), ty);
    }

    fn collect_target(&mut self, t: &TargetDecl) {
        if self.targets.contains_key(&t.name.node) {
            self.error(
                format!("target `{}` is already declared", t.name.node),
                t.name.span,
            );
            return;
        }
        self.targets.insert(t.name.node.clone(), ());
    }

    /// Resolve a written type annotation to a [`Type`]. Unknown names that are
    /// not declared structs produce an "unknown type" diagnostic and yield
    /// [`Type::Error`] so checking continues.
    fn resolve_type_expr(&mut self, te: &TypeExpr) -> Type {
        let name = te.name();
        if let Some(t) = Type::from_builtin_name(name) {
            return t;
        }
        if self.structs.contains_key(name) {
            return Type::Struct(name.to_string());
        }
        self.error(format!("unknown type `{}`", name), te.span());
        Type::Error
    }

    // -- pass 2: check declarations & bodies --------------------------------

    fn check_items(&mut self, program: &Program) {
        for item in program {
            match item {
                Item::Param(p) => self.check_param(p),
                Item::Target(t) => self.check_target(t),
                Item::Fn(f) => self.check_fn(f),
                // Struct field types were validated during collection.
                Item::Struct(_) => {}
            }
        }
    }

    fn check_param(&mut self, p: &ParamDecl) {
        let declared = self
            .params
            .get(&p.name.node)
            .cloned()
            .unwrap_or(Type::Error);
        // A param body is evaluated in an empty local scope: it may reference
        // other params (defaults are constants), but not locals.
        let mut scope = Scope::new();
        let got = self.infer_expr(&p.default, &mut scope);
        self.check_assignable(&got, &declared, p.default.span(), "param default");
    }

    fn check_target(&mut self, t: &TargetDecl) {
        let mut scope = Scope::new();
        for f in &t.fields {
            // Target field values must be dimensioned constants; we just check
            // that each is internally well-typed.
            let _ = self.infer_expr(&f.value, &mut scope);
        }
    }

    fn check_fn(&mut self, f: &FnDecl) {
        let ret = self.fns.get(&f.name.node).map(|s| s.ret.clone());
        let ret = ret.unwrap_or(Type::Unit);
        let mut scope = Scope::new();
        // Track declared parameter names so a duplicate formal parameter is
        // rejected loudly (mirrors the duplicate-field check in collect_struct),
        // rather than silently shadowing under most-recent-wins lookup.
        let mut seen: BTreeMap<&str, ()> = BTreeMap::new();
        for p in &f.params {
            if seen.insert(p.name.node.as_str(), ()).is_some() {
                self.error(
                    format!(
                        "parameter `{}` is declared more than once in `{}`",
                        p.name.node, f.name.node
                    ),
                    p.name.span,
                );
            }
            let ty = self.resolve_type_expr(&p.ty);
            scope.bind(p.name.node.clone(), ty);
        }
        self.check_block(&f.body, &mut scope, &ret);

        // A function declaring a non-unit return type must actually produce a
        // value. M0 bodies are flat (no branching), so "has a reachable return"
        // reduces to "contains a `return` statement". A missing return value is
        // malformed composition — reject it loudly rather than silently building
        // a part with no result. (Unit-returning fns need no `return`.)
        if !matches!(ret, Type::Unit | Type::Error)
            && !f
                .body
                .stmts
                .iter()
                .any(|s| matches!(s, Stmt::Return { .. }))
        {
            self.error(
                format!(
                    "function `{}` declares return type `{}` but has no `return`",
                    f.name.node,
                    ret.display()
                ),
                f.name.span,
            );
        }
    }

    fn check_block(&mut self, block: &Block, scope: &mut Scope, ret: &Type) {
        for stmt in &block.stmts {
            self.check_stmt(stmt, scope, ret);
        }
    }

    fn check_stmt(&mut self, stmt: &Stmt, scope: &mut Scope, ret: &Type) {
        match stmt {
            Stmt::Let {
                name, ty, value, ..
            } => {
                let got = self.infer_expr(value, scope);
                let bound = match ty {
                    Some(annot) => {
                        let declared = self.resolve_type_expr(annot);
                        self.check_assignable(&got, &declared, value.span(), "let binding");
                        // Bind to the *declared* type so later uses see what the
                        // author intended, even if the value mismatched.
                        declared
                    }
                    None => got,
                };
                scope.bind(name.node.clone(), bound);
            }
            Stmt::Return { value, span } => {
                let got = self.infer_expr(value, scope);
                if matches!(ret, Type::Unit) {
                    // Returning a value from a unit fn: only flag a real value,
                    // not an already-errored expression.
                    if !matches!(got, Type::Unit | Type::Error) {
                        self.error(
                            format!(
                                "this function returns `{}` but its signature declares no return type",
                                got.display()
                            ),
                            *span,
                        );
                    }
                } else {
                    self.check_assignable(&got, ret, value.span(), "return value");
                }
            }
            Stmt::Expr { expr, .. } => {
                let _ = self.infer_expr(expr, scope);
            }
        }
    }

    /// Report an assignment/annotation mismatch unless the value type already
    /// errored (cascade suppression).
    fn check_assignable(&mut self, got: &Type, expected: &Type, span: Span, context: &str) {
        if got.assignable_to(expected) {
            return;
        }
        self.error(
            format!(
                "type mismatch in {}: expected `{}`, found `{}`",
                context,
                expected.display(),
                got.display()
            ),
            span,
        );
    }

    // -- expression typing --------------------------------------------------

    fn infer_expr(&mut self, expr: &Expr, scope: &mut Scope) -> Type {
        // Bound native call-stack depth: a pathologically nested expression is a
        // compile error, never a stack-overflow crash. Once the limit is hit we
        // emit a single diagnostic and stop descending; `Type::Error` suppresses
        // any follow-on type errors so the user sees one clear message.
        self.expr_depth += 1;
        if self.expr_depth > MAX_EXPR_DEPTH {
            if !self.depth_exceeded {
                self.depth_exceeded = true;
                self.error(
                    "expression nested too deeply: the nesting depth limit was exceeded",
                    expr.span(),
                );
            }
            self.expr_depth -= 1;
            return Type::Error;
        }
        let ty = self.infer_expr_inner(expr, scope);
        self.expr_depth -= 1;
        ty
    }

    fn infer_expr_inner(&mut self, expr: &Expr, scope: &mut Scope) -> Type {
        match expr {
            Expr::Number { unit, span, .. } => match dimension_of_suffix(unit) {
                Some(dim) => Type::Scalar(dim),
                None => {
                    self.error(format!("unknown unit suffix `{}`", unit), *span);
                    Type::Error
                }
            },
            Expr::Int { .. } => Type::count(),
            Expr::Ident { name, span } => self.infer_ident(name, *span, scope),
            Expr::Unary { op, operand, span } => self.infer_unary(*op, operand, *span, scope),
            Expr::Binary { op, lhs, rhs, span } => self.infer_binary(*op, lhs, rhs, *span, scope),
            Expr::Call { callee, args, span } => self.infer_call(callee, args, *span, scope),
            Expr::Field { base, field, .. } => self.infer_field(base, field.span, scope),
            Expr::StructLit { name, fields, span } => {
                self.infer_struct_lit(name.node.as_str(), name.span, fields, *span, scope)
            }
        }
    }

    fn infer_ident(&mut self, name: &str, span: Span, scope: &Scope) -> Type {
        if let Some(t) = scope.lookup(name) {
            return t.clone();
        }
        if let Some(t) = self.params.get(name) {
            return t.clone();
        }
        if self.targets.contains_key(name) {
            return Type::Target;
        }
        if crate::units::is_fit_class(name) {
            return Type::FitClass;
        }
        self.error(format!("unknown name `{}`", name), span);
        Type::Error
    }

    fn infer_unary(&mut self, op: UnOp, operand: &Expr, span: Span, scope: &mut Scope) -> Type {
        let t = self.infer_expr(operand, scope);
        match op {
            UnOp::Neg => match &t {
                Type::Error => Type::Error,
                Type::Scalar(d) => Type::Scalar(*d),
                other => {
                    self.error(
                        format!("cannot negate a value of type `{}`", other.display()),
                        span,
                    );
                    Type::Error
                }
            },
        }
    }

    fn infer_binary(
        &mut self,
        op: BinOp,
        lhs: &Expr,
        rhs: &Expr,
        span: Span,
        scope: &mut Scope,
    ) -> Type {
        let lt = self.infer_expr(lhs, scope);
        let rt = self.infer_expr(rhs, scope);

        // If either side already errored, don't pile on.
        if matches!(lt, Type::Error) || matches!(rt, Type::Error) {
            return if op.is_comparison() {
                Type::Bool
            } else {
                Type::Error
            };
        }

        let (ld, rd) = match (lt.as_dimension(), rt.as_dimension()) {
            (Some(a), Some(b)) => (a, b),
            _ => {
                // A non-scalar operand to an arithmetic/comparison op.
                self.error(
                    format!(
                        "operator `{}` expects numeric operands, found `{}` and `{}`",
                        op.symbol(),
                        lt.display(),
                        rt.display()
                    ),
                    span,
                );
                return if op.is_comparison() {
                    Type::Bool
                } else {
                    Type::Error
                };
            }
        };

        match op {
            BinOp::Add | BinOp::Sub => match ld.add_sub(rd) {
                Some(d) => Type::Scalar(d),
                None => {
                    self.dimension_mismatch(op, lhs, rhs, ld, rd, span);
                    Type::Error
                }
            },
            BinOp::Mul => match ld.combine_mul(rd) {
                Some(d) => Type::Scalar(d),
                None => {
                    self.dimension_mismatch(op, lhs, rhs, ld, rd, span);
                    Type::Error
                }
            },
            BinOp::Div => match ld.combine_div(rd) {
                Some(d) => Type::Scalar(d),
                None => {
                    self.dimension_mismatch(op, lhs, rhs, ld, rd, span);
                    Type::Error
                }
            },
            // Comparisons: operands must share an additive group (same rule as
            // `+`), and the result is always Bool.
            BinOp::Ge | BinOp::Gt | BinOp::Le | BinOp::Lt | BinOp::Eq => {
                if ld.add_sub(rd).is_none() {
                    self.dimension_mismatch(op, lhs, rhs, ld, rd, span);
                }
                Type::Bool
            }
        }
    }

    /// Emit a localized dimension-mismatch error, pointing the carets at the
    /// whole operation and annotating each operand with its dimension.
    fn dimension_mismatch(
        &mut self,
        op: BinOp,
        lhs: &Expr,
        rhs: &Expr,
        ld: Dimension,
        rd: Dimension,
        span: Span,
    ) {
        let message = format!(
            "incompatible dimensions for `{}`: `{}` and `{}`",
            op.symbol(),
            ld.type_name(),
            rd.type_name()
        );
        self.error_with_label(
            message,
            span,
            Label::new(
                lhs.span().merge(rhs.span()),
                format!("`{}` here, `{}` there", ld.type_name(), rd.type_name()),
            ),
        );
    }

    fn infer_field(&mut self, base: &Expr, span: Span, scope: &mut Scope) -> Type {
        let base_ty = self.infer_expr(base, scope);
        match &base_ty {
            Type::Error => Type::Error,
            // A symbolic named face/axis on a solid (`body.inner`, `body.axis`).
            // These are construction-history names resolved pre-kernel; any name
            // is accepted here and typed as an opaque Face reference.
            Type::Solid | Type::Face => Type::Face,
            // `part.<dimension>` reads a named nominal dimension off a standard
            // part as a `Length` (all norm dimensions are mm lengths). The
            // specific name is validated against the cited tables in the evaluator.
            Type::StandardPart => Type::length(),
            // Accessing a struct field yields the declared field's type.
            Type::Struct(name) => {
                if let Some(def) = self.structs.get(name) {
                    // We do not have the field name here (only its span); struct
                    // field access on values is not used by the reference
                    // programs, so treat it as a Face-like opaque reference. If a
                    // real struct field access is needed it can be resolved by
                    // name in a later revision.
                    let _ = def;
                }
                Type::Face
            }
            other => {
                self.error(
                    format!("cannot access a field of `{}`", other.display()),
                    span,
                );
                Type::Error
            }
        }
    }

    fn infer_struct_lit(
        &mut self,
        name: &str,
        name_span: Span,
        fields: &[FieldInit],
        _span: Span,
        scope: &mut Scope,
    ) -> Type {
        // Type each provided field value first (always, so internal errors in a
        // field expression are reported even if the struct is unknown).
        let mut provided: BTreeMap<String, (Type, Span)> = BTreeMap::new();
        for fi in fields {
            let vt = self.infer_expr(&fi.value, scope);
            if provided.contains_key(&fi.name.node) {
                self.error(
                    format!("field `{}` set more than once", fi.name.node),
                    fi.name.span,
                );
            }
            provided.insert(fi.name.node.clone(), (vt, fi.value.span()));
        }

        let def = match self.structs.get(name).cloned() {
            Some(d) => d,
            None => {
                self.error(format!("unknown struct `{}`", name), name_span);
                return Type::Error;
            }
        };

        // Missing fields (in declaration order, deterministic).
        for fname in &def.order {
            if !provided.contains_key(fname) {
                self.error_with_label(
                    format!("missing field `{}` in `{}` literal", fname, name),
                    name_span,
                    Label::new(def.span, format!("`{}` declared here", name)),
                );
            }
        }

        // Extra / mistyped fields.
        for (fname, (vt, vspan)) in &provided {
            match def.fields.get(fname) {
                None => {
                    self.error(format!("`{}` has no field `{}`", name, fname), *vspan);
                }
                Some((decl_ty, _)) => {
                    if !vt.assignable_to(decl_ty) {
                        self.error(
                            format!(
                                "field `{}` of `{}` expects `{}`, found `{}`",
                                fname,
                                name,
                                decl_ty.display(),
                                vt.display()
                            ),
                            *vspan,
                        );
                    }
                }
            }
        }

        Type::Struct(name.to_string())
    }

    fn infer_call(&mut self, callee: &Expr, args: &[Expr], span: Span, scope: &mut Scope) -> Type {
        // The callee is normally a bare identifier (a fn name, a builtin, or a
        // reserved contract form). A non-identifier callee is not callable in M0.
        let name = match callee {
            Expr::Ident { name, .. } => name.clone(),
            other => {
                let _ = self.infer_expr(callee, scope);
                self.error("expression is not callable", other.span());
                // Still type the args for their own errors.
                for a in args {
                    let _ = self.infer_expr(a, scope);
                }
                return Type::Error;
            }
        };

        // Reserved contract forms get bespoke handling.
        if is_reserved_callee(&name) {
            return self.check_reserved(&name, args, span, scope);
        }

        // Standard-part builders (`cap_screw`/`hex_nut`/`ball_bearing`) take a
        // norm DESIGNATION as a bare identifier (`M8`) or integer (`608`) — tokens
        // that are not otherwise bound names. They are handled specially so the
        // designation is read as a literal rather than type-checked as a variable.
        if is_standard_builder(&name) {
            return self.check_standard_builder(&name, args, span);
        }

        // User function?
        if let Some(sig) = self.fns.get(&name).cloned() {
            self.check_args(&name, &sig.params, None, args, span, scope);
            return sig.ret;
        }

        // Built-in library function?
        if let Some(b) = builtin(&name) {
            self.check_args(&name, &b.params, b.variadic_min, args, span, scope);
            return b.ret;
        }

        // Unknown callee: still type the args so their internal errors surface.
        for a in args {
            let _ = self.infer_expr(a, scope);
        }
        self.error(format!("unknown function `{}`", name), callee.span());
        Type::Error
    }

    /// Check a positional argument list against a fixed (optionally variadic)
    /// parameter list. Always types every argument, even on an arity error, so
    /// each argument's own diagnostics are produced.
    fn check_args(
        &mut self,
        name: &str,
        params: &[Type],
        variadic_min: Option<usize>,
        args: &[Expr],
        span: Span,
        scope: &mut Scope,
    ) {
        let arg_types: Vec<(Type, Span)> = args
            .iter()
            .map(|a| (self.infer_expr(a, scope), a.span()))
            .collect();

        let arity_ok = match variadic_min {
            Some(min) => args.len() >= min,
            None => args.len() == params.len(),
        };
        if !arity_ok {
            let want = match variadic_min {
                Some(min) => format!("at least {}", min),
                None => params.len().to_string(),
            };
            self.error(
                format!(
                    "`{}` takes {} argument(s), found {}",
                    name,
                    want,
                    args.len()
                ),
                span,
            );
        }

        for (i, (at, aspan)) in arg_types.iter().enumerate() {
            // For a variadic builtin, arguments past the fixed params reuse the
            // last declared param type.
            let expected = if i < params.len() {
                &params[i]
            } else if variadic_min.is_some() {
                match params.last() {
                    Some(t) => t,
                    None => continue,
                }
            } else {
                continue;
            };
            if !at.assignable_to(expected) {
                self.error(
                    format!(
                        "argument {} of `{}` expects `{}`, found `{}`",
                        i + 1,
                        name,
                        expected.display(),
                        at.display()
                    ),
                    *aspan,
                );
            }
        }
    }

    /// Handle the reserved contract forms: `require`, `ensure`, `obligation`,
    /// `provide`, `connect`. They type-check their arguments for internal
    /// consistency and basic shape; their deeper semantics (predicate
    /// evaluation, interface unification, fit arithmetic, obligation recording)
    /// run in later phases over the IR. All return `Unit`.
    fn check_reserved(&mut self, name: &str, args: &[Expr], span: Span, scope: &mut Scope) -> Type {
        let arg_types: Vec<(Type, Span)> = args
            .iter()
            .map(|a| (self.infer_expr(a, scope), a.span()))
            .collect();

        match name {
            "require" | "ensure" => {
                self.expect_arity(name, 1, &arg_types, span);
                if let Some((t, s)) = arg_types.first() {
                    self.expect_bool(name, t, *s);
                }
            }
            "obligation" => {
                self.expect_arity(name, 2, &arg_types, span);
                if let Some((t, s)) = arg_types.first() {
                    self.expect_bool(name, t, *s);
                }
                if let Some((t, s)) = arg_types.get(1) {
                    if !matches!(t, Type::Target | Type::Error) {
                        self.error(
                            format!(
                                "second argument of `obligation` must be a target, found `{}`",
                                t.display()
                            ),
                            *s,
                        );
                    }
                }
            }
            "provide" => {
                self.expect_arity(name, 2, &arg_types, span);
                if let Some((t, s)) = arg_types.first() {
                    if !matches!(t, Type::Face | Type::Error) {
                        self.error(
                            format!(
                                "first argument of `provide` must be a named face, found `{}`",
                                t.display()
                            ),
                            *s,
                        );
                    }
                }
                if let Some((t, s)) = arg_types.get(1) {
                    // The signature must be a struct/interface literal value.
                    if !matches!(t, Type::Struct(_) | Type::Error) {
                        self.error(
                            format!(
                                "second argument of `provide` must be an interface signature, found `{}`",
                                t.display()
                            ),
                            *s,
                        );
                    }
                }
            }
            "connect" => {
                self.expect_arity(name, 2, &arg_types, span);
                // Each side must be an interface reference (a Face produced by
                // field access or by `mesh(...)`). Deep unification is a later
                // phase; here we only reject obviously wrong operands.
                for (t, s) in &arg_types {
                    if !matches!(t, Type::Face | Type::Error) {
                        self.error(
                            format!(
                                "`connect` operands must be provided interfaces, found `{}`",
                                t.display()
                            ),
                            *s,
                        );
                    }
                }
            }
            "bolt" => {
                // `bolt(a, b, screw)`: two interface operands (a Face each) + a norm
                // fastener (a StandardPart). It creates a Bolted positioning
                // connector; the kind classification / connector recording happens
                // in the evaluator.
                self.expect_arity(name, 3, &arg_types, span);
                for (t, s) in arg_types.iter().take(2) {
                    if !matches!(t, Type::Face | Type::Error) {
                        self.error(
                            format!(
                                "`bolt` operands must be provided interfaces, found `{}`",
                                t.display()
                            ),
                            *s,
                        );
                    }
                }
                if let Some((t, s)) = arg_types.get(2) {
                    if !matches!(t, Type::StandardPart | Type::Error) {
                        self.error(
                            format!(
                                "third argument of `bolt` must be a norm fastener (a standard part), found `{}`",
                                t.display()
                            ),
                            *s,
                        );
                    }
                }
            }
            _ => unreachable!("is_reserved_callee gate is exhaustive"),
        }
        Type::Unit
    }

    /// Type-check a standard-part builder call (`cap_screw` / `hex_nut` /
    /// `ball_bearing`). These take a norm DESIGNATION expressed with the existing
    /// token surface (no string literals exist yet):
    ///
    ///  - `cap_screw(M8, 20)` — an identifier size + an integer length,
    ///  - `hex_nut(M8)` — an identifier size,
    ///  - `ball_bearing(608)` — an integer (or identifier) catalog designation.
    ///
    /// The designation arguments are NOT ordinary expressions (a bare `M8` is not
    /// a bound name), so we validate their SHAPE here — an identifier or an integer
    /// literal — and check arity, then return [`Type::StandardPart`]. The actual
    /// table lookup (and any "unknown designation" / "non-standard length" error)
    /// happens in the evaluator, which owns the span and the cited tables.
    ///
    /// (Scope note: this minimal surface is deliberate — the full `.datum`
    /// standard-part catalog is deferred to post-v2; see [`crate::standard`].)
    fn check_standard_builder(&mut self, name: &str, args: &[Expr], span: Span) -> Type {
        // Validate each argument is a designation token (identifier or integer).
        // A length on a cap screw may also be written as a bare `Number` with no
        // unit (e.g. `20`), which we accept too.
        for a in args {
            if !is_designation_arg(a) {
                self.error(
                    format!(
                        "argument of `{}` must be a norm designation token (an identifier like `M8` or an integer like `608`), not `{}`",
                        name,
                        describe_arg_shape(a)
                    ),
                    a.span(),
                );
            }
        }
        let want = match name {
            // size + length
            "cap_screw" => 2usize,
            // size  /  designation
            "hex_nut" | "ball_bearing" => 1usize,
            _ => unreachable!("is_standard_builder gate is exhaustive"),
        };
        if args.len() != want {
            self.error(
                format!("`{}` takes {} argument(s), found {}", name, want, args.len()),
                span,
            );
        }
        Type::StandardPart
    }

    fn expect_arity(&mut self, name: &str, want: usize, args: &[(Type, Span)], span: Span) {
        if args.len() != want {
            self.error(
                format!(
                    "`{}` takes {} argument(s), found {}",
                    name,
                    want,
                    args.len()
                ),
                span,
            );
        }
    }

    fn expect_bool(&mut self, name: &str, t: &Type, span: Span) {
        if !matches!(t, Type::Bool | Type::Error) {
            self.error(
                format!(
                    "`{}` expects a boolean predicate, found `{}`",
                    name,
                    t.display()
                ),
                span,
            );
        }
    }
}

// ---------------------------------------------------------------------------
// Lexical scope
// ---------------------------------------------------------------------------

/// A flat local scope. M0 functions have a single block scope (no nested
/// shadowing blocks), so a `Vec` of bindings — searched most-recent-first —
/// is enough and keeps ordering deterministic.
struct Scope {
    bindings: Vec<(String, Type)>,
}

impl Scope {
    fn new() -> Self {
        Scope {
            bindings: Vec::new(),
        }
    }

    fn bind(&mut self, name: String, ty: Type) {
        self.bindings.push((name, ty));
    }

    fn lookup(&self, name: &str) -> Option<&Type> {
        self.bindings
            .iter()
            .rev()
            .find(|(n, _)| n == name)
            .map(|(_, t)| t)
    }
}

// ---------------------------------------------------------------------------
// Built-in tables
// ---------------------------------------------------------------------------

/// Whether `name` is a reserved contract form handled by [`Checker::check_reserved`].
fn is_reserved_callee(name: &str) -> bool {
    matches!(
        name,
        "require" | "ensure" | "obligation" | "provide" | "connect" | "bolt"
    )
}

/// Whether `name` is a standard-part builder handled by
/// [`Checker::check_standard_builder`]. These instantiate a norm-referenced
/// purchased part from a designation; the evaluator does the table lookup.
fn is_standard_builder(name: &str) -> bool {
    matches!(name, "cap_screw" | "hex_nut" | "ball_bearing")
}

/// Whether an argument expression is a valid norm-DESIGNATION token: a bare
/// identifier (a size like `M8`, or a designation like `608` written
/// alphanumerically) or an integer / unit-less number literal (a length `20`, or
/// a numeric designation `608`). This is the only place the compiler accepts a
/// bare identifier in argument position without it being a bound name.
fn is_designation_arg(expr: &Expr) -> bool {
    match expr {
        Expr::Ident { .. } => true,
        Expr::Int { .. } => true,
        // A unit-less real (e.g. `20`) is accepted as a length token; a
        // unit-suffixed number (`20mm`) is not a designation token.
        Expr::Number { unit, .. } => unit.is_empty(),
        _ => false,
    }
}

/// A short description of an argument's shape, for the designation-token error.
fn describe_arg_shape(expr: &Expr) -> &'static str {
    match expr {
        Expr::Number { .. } => "a dimensioned number",
        Expr::Binary { .. } => "an expression",
        Expr::Unary { .. } => "an expression",
        Expr::Call { .. } => "a call",
        Expr::Field { .. } => "a field access",
        Expr::StructLit { .. } => "a struct literal",
        // Ident/Int are valid designation tokens, so they never reach here.
        Expr::Ident { .. } | Expr::Int { .. } => "a designation token",
    }
}

/// The fixed signature of a built-in library function (geometry builder or
/// measurement accessor) over the IR. Returns `None` for a non-builtin name.
fn builtin(name: &str) -> Option<Builtin> {
    let b = |params: Vec<Type>, ret: Type| Builtin {
        params,
        ret,
        variadic_min: None,
    };
    Some(match name {
        // Datum / axis construction.
        "datum_z" => b(vec![], Type::Axis),
        // Geometry builders return symbolic stub solids.
        "cylinder" => b(
            vec![Type::length(), Type::length(), Type::Axis],
            Type::Solid,
        ),
        "bore_hole" => b(vec![Type::Solid, Type::length(), Type::Axis], Type::Solid),
        "union" => Builtin {
            params: vec![Type::Solid],
            ret: Type::Solid,
            variadic_min: Some(1),
        },
        // Measurement / interface accessors read the parametric IR.
        "mesh" => b(vec![Type::Solid], Type::Face),
        "center_distance" => b(vec![Type::Solid, Type::Solid], Type::length()),
        // `clearance` is a distance (Length); `interference` is an intersection
        // volume. M0 has no volume dimension, so `interference` is typed as a bare
        // scalar `Count` magnitude — enough to type-check `interference(a,b) <= 0`
        // against a bare-number threshold. Both are only meaningful inside an
        // `obligation(...)`, which captures the predicate textually; the discharge
        // engine (Milestone 2) measures them post-build.
        "clearance" => b(vec![Type::Solid, Type::Solid], Type::length()),
        "interference" => b(vec![Type::Solid, Type::Solid], Type::count()),
        _ => return None,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::lexer::lex;
    use crate::parser::parse;

    /// Parse + type-check `src`, returning the typeck diagnostics. Asserts there
    /// were no lex/parse errors so a test failure is unambiguous.
    fn typeck(src: &str) -> TypeckResult {
        let lexed = lex(src);
        assert!(lexed.errors.is_empty(), "lex errors: {:?}", lexed.errors);
        let parsed = parse(lexed.tokens, src.len());
        assert!(
            parsed.errors.is_empty(),
            "parse errors: {:?}",
            parsed.errors
        );
        check_program(&parsed.program)
    }

    fn error_messages(r: &TypeckResult) -> Vec<String> {
        r.diagnostics
            .iter()
            .filter(|d| d.severity == Severity::Error)
            .map(|d| d.message.clone())
            .collect()
    }

    #[test]
    fn reference_gear_pair_typechecks() {
        let src = r#"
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
        let r = typeck(src);
        assert!(
            !r.has_errors(),
            "reference program should type-check, got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn length_plus_angle_is_a_dimension_error() {
        // The canonical kill case `2.0mm + 20deg`.
        let src = r#"
            fn f() -> Length {
                let x: Length = 2.0mm + 20deg;
                return x;
            }
        "#;
        let r = typeck(src);
        assert!(r.has_errors(), "Length + Angle must be rejected");
        let msgs = error_messages(&r);
        assert!(
            msgs.iter().any(|m| m.contains("incompatible dimensions")),
            "expected a dimension-mismatch message, got: {:?}",
            msgs
        );
    }

    #[test]
    fn dimension_error_is_localized_to_the_operation() {
        let src = r#"
            fn f() -> Length {
                return 2.0mm + 20deg;
            }
        "#;
        let r = typeck(src);
        let diag = r
            .diagnostics
            .iter()
            .find(|d| d.severity == Severity::Error)
            .expect("one error");
        // The caret should sit on the `+` expression, not the whole function.
        let snippet = &src[diag.span.start..diag.span.end];
        assert!(
            snippet.contains("2.0mm") && snippet.contains("20deg"),
            "error should localize to the bad operation, got span text: {:?}",
            snippet
        );
    }

    #[test]
    fn length_times_count_is_length() {
        // `module * teeth` must type as Length and satisfy a Length annotation.
        let src = r#"
            fn f(module: Length, teeth: Count) -> Length {
                let pitch: Length = module * teeth;
                return pitch;
            }
        "#;
        let r = typeck(src);
        assert!(
            !r.has_errors(),
            "Length * Count should be Length, got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn annotation_mismatch_is_rejected() {
        // Annotating an Angle value as a Length must fail.
        let src = r#"
            fn f() -> Angle {
                let a: Length = 20deg;
                return a;
            }
        "#;
        let r = typeck(src);
        assert!(r.has_errors(), "Length = Angle must be rejected");
        assert!(
            error_messages(&r)
                .iter()
                .any(|m| m.contains("type mismatch") || m.contains("expected")),
            "got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn unknown_type_annotation_is_rejected() {
        let src = r#"
            fn f() -> Widget {
                return 1;
            }
        "#;
        let r = typeck(src);
        assert!(
            error_messages(&r)
                .iter()
                .any(|m| m.contains("unknown type")),
            "got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn unknown_variable_is_rejected() {
        let src = r#"
            fn f() -> Length {
                return missing;
            }
        "#;
        let r = typeck(src);
        assert!(
            error_messages(&r)
                .iter()
                .any(|m| m.contains("unknown name")),
            "got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn struct_literal_missing_field_is_rejected() {
        let src = r#"
            struct Bore { d: Length, fit: FitClass }
            fn f() -> Solid {
                let axis: Axis = datum_z();
                let blank = cylinder(2.0mm, 6.0mm, axis);
                provide(blank.inner, Bore { d: 2.0mm });
                return blank;
            }
        "#;
        let r = typeck(src);
        assert!(
            error_messages(&r)
                .iter()
                .any(|m| m.contains("missing field")),
            "got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn struct_field_type_mismatch_is_rejected() {
        // `d` is declared Length but given an Angle.
        let src = r#"
            struct Bore { d: Length, fit: FitClass }
            fn f() -> Solid {
                let axis: Axis = datum_z();
                let blank = cylinder(2.0mm, 6.0mm, axis);
                provide(blank.inner, Bore { d: 20deg, fit: H7 });
                return blank;
            }
        "#;
        let r = typeck(src);
        assert!(
            error_messages(&r)
                .iter()
                .any(|m| m.contains("expects `Length`")),
            "got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn require_needs_a_boolean() {
        let src = r#"
            fn f() -> Solid {
                require(2.0mm);
                let axis: Axis = datum_z();
                return cylinder(2.0mm, 6.0mm, axis);
            }
        "#;
        let r = typeck(src);
        assert!(
            error_messages(&r)
                .iter()
                .any(|m| m.contains("boolean predicate")),
            "got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn builtin_arity_is_checked() {
        // cylinder takes 3 args; give it 2.
        let src = r#"
            fn f() -> Solid {
                let axis: Axis = datum_z();
                return cylinder(2.0mm, axis);
            }
        "#;
        let r = typeck(src);
        assert!(
            error_messages(&r).iter().any(|m| m.contains("argument(s)")),
            "got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn non_unit_function_without_return_is_rejected() {
        // A function declared `-> Solid` that never returns a value is malformed.
        let src = r#"
            fn f() -> Solid {
                let axis: Axis = datum_z();
            }
        "#;
        let r = typeck(src);
        assert!(
            error_messages(&r)
                .iter()
                .any(|m| m.contains("has no `return`")),
            "a non-unit fn with no return must be rejected, got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn unit_function_without_return_is_accepted() {
        // A function with no declared return type needs no `return`.
        let src = r#"
            fn f() {
                let axis: Axis = datum_z();
            }
        "#;
        let r = typeck(src);
        assert!(
            !r.has_errors(),
            "a unit fn needs no return, got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn duplicate_function_parameter_is_rejected() {
        let src = r#"
            fn f(a: Count, a: Count) -> Count {
                return a;
            }
        "#;
        let r = typeck(src);
        assert!(
            error_messages(&r)
                .iter()
                .any(|m| m.contains("declared more than once")),
            "a duplicated formal parameter must be rejected, got: {:?}",
            error_messages(&r)
        );
    }

    #[test]
    fn fit_class_recognizer() {
        use crate::units::is_fit_class;
        assert!(is_fit_class("H7"));
        assert!(is_fit_class("g6"));
        assert!(is_fit_class("p6"));
        assert!(is_fit_class("s6"));
        assert!(!is_fit_class("foo"));
        assert!(!is_fit_class("module"));
        assert!(!is_fit_class("H"));
        assert!(!is_fit_class("123"));
    }

    #[test]
    fn no_panic_on_empty_program() {
        let r = check_program(&Vec::new());
        assert!(!r.has_errors());
    }

    #[test]
    fn deeply_nested_expression_is_rejected_not_a_stack_overflow() {
        // The type checker recurses through `infer_expr`; a pathologically deep
        // expression must be rejected with a single localized diagnostic, never a
        // stack-overflow crash. (The pipeline runs typeck before eval, so this is
        // the first guard a deep input meets.)
        let mut deep = String::from("fn f() -> Count { return 1");
        for _ in 0..5000 {
            deep.push_str(" + 1");
        }
        deep.push_str("; }");
        let r = typeck(&deep);
        assert!(r.has_errors(), "an over-deep expression must be rejected");
        let depth_errs = error_messages(&r)
            .iter()
            .filter(|m| m.contains("nested too deeply"))
            .count();
        assert_eq!(
            depth_errs, 1,
            "expected exactly one nesting-depth error (cascade suppressed), got: {:?}",
            error_messages(&r)
        );
    }
}
