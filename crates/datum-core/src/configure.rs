//! `datum configure` support (pure, no OCCT, no server).
//!
//! The non-geometry half of `datum configure`: discover a part function's tunable
//! arguments ([`discover_args`]) for the viewer's parameter panel, and render a
//! Go-style private-sibling wrapper ([`render_wrapper`]) that pins them into a
//! generated `.datum` file. The panel (`serve/panel.rs` in `datum-cli`) and `--headless`
//! both use these; keeping them here makes them unit-testable in `datum-core`.
//!
//! ## The generated wrapper is a Go-style sibling
//!
//! The wrapper is a plain private function in the SAME module folder as the
//! original — NO `pub`, NO second `fn main`. Other files in the folder call
//! `<part>_configured()` directly (Go-style package visibility). For sibling
//! visibility to resolve, the original part must live in a clean single-module
//! directory; the CLI compile-checks the result and reports E0476 otherwise.
//!
//! A part that lives in an IMPORTED module (the entry's `emit alias::part()`, or
//! `--fn alias::part`) is configured through the same module loader `build` uses
//! ([`crate::module::load`]); its wrapper then carries the ONE `import "<path>";` it
//! needs to name `alias::part` (the path as the entry file writes it, so the wrapper
//! resolves when saved beside the entry). A local part's wrapper has no `import`.

use crate::ast::{BinOp, Expr, FnDecl, Item, Program, Stmt, TypeExpr, UnOp};
use crate::units::{quantity_from_literal, Dimension, Quantity};
use std::collections::BTreeMap;

/// A single tunable argument of a part function (one row of the configure table).
#[derive(Clone, Debug, PartialEq)]
pub struct ArgRow {
    pub name: String,
    pub dim: Dimension,
    /// The const-evaluated default value — for BOTH a constant default
    /// (`60.0mm`, `6mm * 1mm`) AND a computed one (`bp_width + side_clear`), when it reduces to
    /// a constant against the already-resolved earlier params. `None` when there is
    /// no default at all (a REQUIRED param) OR the default is not purely
    /// const-evaluable.
    pub default: Option<Quantity>,
    /// Whether the parameter's default is a COMPUTED expression (a formula that
    /// references an earlier param, or does not const-evaluate), not a constant — a
    /// DERIVED row the panel shows live/read-only until the user pins it. `false` for a
    /// constant default (a literal, or a name-free constant expression such as
    /// `6mm * 1mm` for an `Area`) or no default at all.
    pub derived: bool,
    /// The pretty-printed default formula, `Some` iff `derived` (`cav_w + 2 *
    /// side_wall`), for the configure-table tooltip. `None` for a constant / no
    /// default.
    pub formula: Option<String>,
    /// The author's DESCRIPTION of the parameter (its `///` doc comment, LANGUAGE.md
    /// §1.1): of a flattened struct row the constructor parameter's, else the struct
    /// field's of the same name. What an export shows as the parameter's description.
    pub description: Option<String>,
    /// Of a flattened struct row: the description of the struct parameter / module
    /// context it belongs to (`/// … context c: Cfg = cfg();`).
    pub group: Option<String>,
    /// Where it is declared (the parameter, or the constructor parameter of a flattened
    /// struct row) — where a missing description is reported.
    pub declared_at: Option<crate::span::Span>,
    /// The expression that sets it now: its default, or of a flattened struct row the
    /// default call's own argument. `None` for a REQUIRED parameter.
    pub set_at: Option<crate::span::Span>,
}

impl ArgRow {
    /// A REQUIRED parameter — no default expression at all, so the user MUST supply
    /// a value (`--set name=value` or the parameter panel). Distinct from a derived default that
    /// failed pure const-eval (which has a `formula` and is NOT required).
    pub fn is_required(&self) -> bool {
        !self.derived && self.default.is_none()
    }
}

/// The tunable-argument model of one part function: its name, written return type,
/// and ordered rows. Drives the configure table and the generated wrapper.
#[derive(Clone, PartialEq)]
pub struct ArgModel {
    /// The function's name as written in its own module (`holder`) — the
    /// wrapper is `fn <fn_name>_configured()`.
    pub fn_name: String,
    /// How the wrapper CALLS it: `fn_name` for a part in the entry module,
    /// `alias::fn_name` for a part in an imported module.
    pub callee: String,
    /// The `import` path the wrapper needs to name a qualified `callee` (as the entry
    /// file writes it); `None` for a local part.
    pub import: Option<String>,
    /// The function's written return type name (e.g. `"Solid"`); `None` for unit.
    pub ret: Option<String>,
    pub rows: Vec<ArgRow>,
    /// The STRUCT parameters flattened through their constructor call
    /// ([`StructParam`]): each contributes one row per constructor parameter, named
    /// `<param>.<ctor param>` (`c.tb`).
    pub structs: Vec<StructParam>,
    /// The `Text` arguments: no rows, each keeps its value.
    pub texts: Vec<TextArg>,
}

/// The dump names the texts only where there are some.
impl std::fmt::Debug for ArgModel {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let mut s = f.debug_struct("ArgModel");
        s.field("fn_name", &self.fn_name)
            .field("callee", &self.callee)
            .field("import", &self.import)
            .field("ret", &self.ret)
            .field("rows", &self.rows)
            .field("structs", &self.structs);
        if !self.texts.is_empty() {
            s.field("texts", &self.texts);
        }
        s.finish()
    }
}

/// A `Text` argument of a part function, or of the constructor of a struct one (`c.name`).
/// Nothing sets it from outside: it keeps its default.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct TextArg {
    pub name: String,
    /// Whether it has no default.
    pub required: bool,
    /// The text it has, where the source writes it out.
    pub written: Option<String>,
}

/// The text of `value`, if that is one written out.
pub fn text_of(value: &Expr) -> Option<String> {
    match value {
        Expr::Str { value, .. } => Some(value.clone()),
        _ => None,
    }
}

impl ArgModel {
    /// Point the model at a resolved [`ConfigureTarget`]: the wrapper then calls
    /// `target.callee` and carries `target.import`.
    pub fn for_target(mut self, target: &ConfigureTarget) -> Self {
        self.callee = target.callee.clone();
        self.import = target.import.clone();
        // A constructor of the function's own module is spelled with the function's
        // alias; one of the entry module bare (discover_args admits no other).
        let alias = target.callee.rsplit_once("::").map(|(a, _)| a.to_string());
        let fn_module = module_prefix(&target.symbol).to_string();
        for sp in &mut self.structs {
            let name = crate::eval::unmangle_name(&sp.ctor).to_string();
            sp.ctor_callee = match (&alias, module_prefix(&sp.ctor) == fn_module) {
                (Some(a), true) if !fn_module.is_empty() => format!("{a}::{name}"),
                _ => name,
            };
        }
        self
    }

    /// Why the argument `name` cannot be set (the `E0477` message).
    pub fn not_settable(&self, name: &str) -> String {
        if self.texts.iter().any(|t| t.name == name) {
            format!(
                "`{name}` of `{}` is a Text: a text is written in the source, only a number can be \
                 set from outside",
                self.fn_name
            )
        } else {
            format!("`{name}` is not a tunable argument of `{}`", self.fn_name)
        }
    }

    /// The `E0478` message of a `Text` argument without a default, if there is one: nothing can
    /// give it a value.
    pub fn missing_text(&self) -> Option<String> {
        let t = self.texts.iter().find(|t| t.required)?;
        Some(format!(
            "required parameter `{}` of `{}` is a Text and has no value: a text cannot be set from \
             outside, give it a default in the source (`{}: Text = \"…\"`)",
            t.name,
            self.fn_name,
            t.name.rsplit('.').next().unwrap_or(&t.name)
        ))
    }

    /// The flattened struct parameter a row belongs to (`c.tb` → `c`), if any.
    pub fn struct_of(&self, row: &str) -> Option<&StructParam> {
        let (p, _) = row.split_once('.')?;
        self.structs.iter().find(|s| s.param == p)
    }
}

/// A STRUCT parameter (a module `context`, or an ordinary argument) that is tunable
/// through its CONSTRUCTOR: its default is a call `cfg(…)` of a user function whose
/// parameters are all numbers of a named dimension or texts. It flattens into one row per
/// number parameter of the constructor, `<param>.<q>` — FREE when its value is a constant (an
/// argument of the default call, or the constructor's own constant default), DERIVED
/// when it is the constructor's default formula over its earlier parameters. Pinning
/// `c.tb = 4mm` means `c: cfg(tb: 4mm, …the default call's own arguments…)`.
#[derive(Clone, Debug, PartialEq)]
pub struct StructParam {
    /// The parameter (`c`).
    pub param: String,
    /// Whether it is a module context ([`crate::context`]).
    pub context: bool,
    /// The constructor's flat-program symbol.
    pub ctor: String,
    /// How the entry file spells the constructor (`lib::cfg`, or `cfg`) — set by
    /// [`ArgModel::for_target`].
    pub ctor_callee: String,
    /// The default call's own arguments, by constructor parameter name (each a
    /// constant).
    pub default_args: Vec<(String, Expr)>,
}

/// The module prefix of a flat-program symbol (`""` = the entry module).
fn module_prefix(symbol: &str) -> &str {
    symbol.split_once('\u{00B7}').map_or("", |(m, _)| m)
}

/// The effective default of parameter `p` of a function: a context parameter's is
/// the context's declared default (its synthesized default function's `return`).
pub fn effective_default<'p>(program: &'p Program, p: &'p crate::ast::FnParam) -> Option<&'p Expr> {
    if !p.context {
        return p.default.as_ref();
    }
    let Some(Expr::Call { callee, .. }) = p.default.as_ref() else {
        return p.default.as_ref();
    };
    let Expr::Ident { name, .. } = callee.as_ref() else {
        return p.default.as_ref();
    };
    match find_fn(program, name).and_then(|f| f.body.stmts.first()) {
        Some(Stmt::Return { value, .. }) => Some(value),
        _ => p.default.as_ref(),
    }
}

/// The constructor view of a non-number parameter `p` of `f` ([`StructParam`]), or
/// why it has none (`E0474` / `E0491`).
pub fn struct_param(
    program: &Program,
    f: &FnDecl,
    p: &crate::ast::FnParam,
) -> Result<StructParam, ConfigureError> {
    let what = if p.context { "context" } else { "parameter" };
    let ty = crate::context::type_text(&p.ty);
    let no = |why: String| ConfigureError::NoConstructor {
        param: p.name.node.clone(),
        ty: ty.clone(),
        why,
    };
    let Some(default) = effective_default(program, p) else {
        return Err(no(format!("the {what} has no default")));
    };
    let (callee, args) = match default {
        Expr::Call { callee, args, .. } => match callee.as_ref() {
            Expr::Ident { name, .. } => (name.as_str(), args),
            _ => return Err(no("its default is not a call of a user function".into())),
        },
        _ => {
            return Err(no(format!(
                "its default `{}` is not a call of a user function",
                crate::pretty::format_expr(default)
            )))
        }
    };
    let Some(ctor) = find_fn(program, callee) else {
        return Err(no(format!(
            "its default calls `{}`, which is not a user function",
            crate::eval::unmangle_name(callee)
        )));
    };
    let ctor_name = crate::eval::unmangle_name(callee).to_string();
    let (here, there) = (module_prefix(&f.name.node), module_prefix(callee));
    if there != here && !there.is_empty() {
        return Err(no(format!(
            "its constructor `{ctor_name}` lives in another module than `{}` — move it there",
            crate::eval::unmangle_name(&f.name.node)
        )));
    }
    if !there.is_empty() && !ctor.vis.is_public() {
        return Err(no(format!(
            "its constructor `{ctor_name}` is private — mark it `pub` so a caller can set it"
        )));
    }
    for q in &ctor.params {
        if q.context || (tunable_dim(&q.ty).is_none() && !is_text(&q.ty)) {
            return Err(ConfigureError::NonTunableField {
                param: p.name.node.clone(),
                field: q.name.node.clone(),
                ty: crate::context::type_text(&q.ty),
                ctor: ctor_name.clone(),
            });
        }
    }
    let mut default_args = Vec::new();
    let mut pos = 0usize;
    for a in args {
        let q = match &a.name {
            Some(n) => n.node.clone(),
            None => {
                let q = ctor.params.get(pos).map(|q| q.name.node.clone());
                pos += 1;
                match q {
                    Some(q) => q,
                    None => return Err(no("its default call has too many arguments".into())),
                }
            }
        };
        if !is_constant(&a.value) && !matches!(a.value, Expr::Str { .. }) {
            return Err(no(format!(
                "its default call passes `{q}: {}`, which is not a constant — only a call with \
                 constant arguments flattens",
                crate::pretty::format_expr(&a.value)
            )));
        }
        default_args.push((q, a.value.clone()));
    }
    Ok(StructParam {
        param: p.name.node.clone(),
        context: p.context,
        ctor: callee.to_string(),
        ctor_callee: ctor_name,
        default_args,
    })
}

/// The part function `datum configure` tunes, resolved against a LOADED module
/// ([`resolve_target`]).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ConfigureTarget {
    /// The function's symbol in the flattened program (mangled for an imported
    /// module) — what the evaluator runs.
    pub symbol: String,
    /// How the entry file spells a call to it: `part` or `alias::part`.
    pub callee: String,
    /// The import path the wrapper needs for a qualified callee; `None` if local.
    pub import: Option<String>,
}

/// Why a function cannot be configured (each maps to a CLI usage E-code).
#[derive(Clone, Debug, PartialEq)]
pub enum ConfigureError {
    /// No such function, or the entry `emit` target could not be determined.
    FnNotFound { name: String },
    /// A parameter is not a number of a NAMED dimension (`Length`, `Force`, `Stress`,
    /// … — see [`tunable_dim`]) the panel can tune. The wrapper must pin every argument
    /// to a value, so a geometry-typed (`Solid`/`Profile`/`Axis`/…), list, tuple or
    /// struct parameter makes the function non-configurable.
    NonTunableParam { param: String, ty: String },
    /// A struct-typed parameter / context whose default is no constructor call it
    /// could be flattened through ([`struct_param`]).
    NoConstructor {
        param: String,
        ty: String,
        why: String,
    },
    /// A struct parameter's constructor has a parameter (a "field") that is not a
    /// number of a named dimension.
    NonTunableField {
        param: String,
        field: String,
        ty: String,
        ctor: String,
    },
}

impl ConfigureError {
    /// The CLI usage E-code for this error (exit 2 — fix the invocation).
    pub fn code(&self) -> &'static str {
        match self {
            ConfigureError::FnNotFound { .. } => "E0473",
            ConfigureError::NonTunableParam { .. } => "E0475",
            ConfigureError::NoConstructor { .. } => "E0474",
            ConfigureError::NonTunableField { .. } => "E0491",
        }
    }

    /// A one-line, actionable diagnostic message.
    pub fn message(&self) -> String {
        match self {
            ConfigureError::FnNotFound { name } => format!(
                "no configurable function `{name}` (pass `--fn <name>` — or \
                 `--fn <alias>::<name>` for a `pub fn` of an imported module — or \
                 ensure the FIRST `emit` in `fn main` names a user function)"
            ),
            ConfigureError::NonTunableParam { param, ty } => format!(
                "parameter `{param}: {ty}` is not tunable — `datum configure` tunes \
                 only number arguments of a named dimension ({}), and a struct one \
                 through its constructor call default",
                Dimension::named_type_names().collect::<Vec<_>>().join("/")
            ),
            ConfigureError::NoConstructor { param, ty, why } => format!(
                "`{param}: {ty}` cannot be a parameter: a struct argument (or context) is \
                 tunable only through its default CONSTRUCTOR call — `{param}: {ty} = \
                 cfg()` with `pub fn cfg(tb: Length = 3mm, …) -> {ty}` — and {why}"
            ),
            ConfigureError::NonTunableField {
                param,
                field,
                ty,
                ctor,
            } => format!(
                "`{param}.{field}` cannot be a parameter: the constructor `{ctor}` of \
                 `{param}` takes `{field}: {ty}`, neither a Text nor a number of a named dimension \
                 ({}) — compute it inside `{ctor}` from number parameters",
                Dimension::named_type_names().collect::<Vec<_>>().join("/")
            ),
        }
    }
}

/// Map a parameter type to the dimension `datum configure` tunes, if any: EVERY
/// named dimension ([`Dimension::from_type_name`] — `Length`, `Angle`, `Count`,
/// `Dimensionless`, `Area`, `Volume`, `Mass`, `Time`, `Force`, `Stress`, `Torque`,
/// `Stiffness`, `Density`, `RotationalStiffness`). Anything else (geometry, lists, tuples, structs) is not
/// a single number the wrapper can pin.
pub(crate) fn tunable_dim(ty: &TypeExpr) -> Option<Dimension> {
    match ty {
        TypeExpr::Named { name, .. } => Dimension::from_type_name(name),
        _ => None,
    }
}

/// Whether a parameter type is `Text`.
pub(crate) fn is_text(ty: &TypeExpr) -> bool {
    matches!(ty, TypeExpr::Named { name, .. } if name == "Text")
}

/// Whether a default expression is a CONSTANT — a literal (`60.0mm`, `20N`, `4`) or a
/// name-free constant expression (`6mm * 1mm`, `-5mm`, `0.5 * (9806.65N /
/// standard_gravity())`) that const-evaluates on its own. Such a default makes a FREE
/// row; a default that references an earlier param (or does not reduce) is DERIVED.
/// (`Area`, `Torque`, `Mass`, … have no literal suffix, so "a plain literal" would
/// make every one of their defaults derived.)
pub(crate) fn is_constant(expr: &Expr) -> bool {
    const_eval_default(expr, &BTreeMap::new()).is_some()
}

/// PURELY const-evaluate a default expression against the already-resolved earlier
/// params (`resolved`): numeric literals, `-x`, `+`/`-`/`*`/`/` over [`Quantity`],
/// and `Ident` lookups into `resolved`. Returns `None` if it references an
/// unresolved name or does not reduce.
///
/// This mirrors the eval-side `const_quantity_pure` extended with the PROGRESSIVE
/// `Ident` lookup — a deliberate, sound SUBSET of the fueled evaluator that covers
/// every real default (the hinge chain + tests) while keeping `configure.rs` pure
/// and decoupled from the geometry evaluator.
fn const_eval_default(expr: &Expr, resolved: &BTreeMap<String, Quantity>) -> Option<Quantity> {
    match expr {
        Expr::Number { value, unit, .. } => quantity_from_literal(*value, unit).ok(),
        Expr::Int { value, .. } => Some(Quantity::count(*value as f64)),
        Expr::Ident { name, .. } => resolved.get(name).copied(),
        Expr::Unary {
            op: UnOp::Neg,
            operand,
            ..
        } => {
            let q = const_eval_default(operand, resolved)?;
            Some(Quantity::new(-q.value, q.dim))
        }
        Expr::Binary { op, lhs, rhs, .. } => {
            let l = const_eval_default(lhs, resolved)?;
            let r = const_eval_default(rhs, resolved)?;
            match op {
                BinOp::Add => l.checked_add(r).ok(),
                BinOp::Sub => l.checked_sub(r).ok(),
                BinOp::Mul => l.checked_mul(r).ok(),
                BinOp::Div => l.checked_div(r).ok(),
                BinOp::Ge | BinOp::Gt | BinOp::Le | BinOp::Lt | BinOp::Eq => None,
            }
        }
        // A pure math call (`h * tan(draft)`) folds through the SAME shared table the
        // evaluator uses (`units::math_builtin`), so a trig-derived default shows its
        // live value. A domain error does not reduce (`None`).
        Expr::Call { callee, args, .. } => {
            let Expr::Ident { name, .. } = callee.as_ref() else {
                return None;
            };
            // `standard_gravity()` — the exact constant g₀ (the evaluator's builtin;
            // builtins always win over a same-named user fn). The wrapper spells a
            // `Mass` / `Time` / `Density` through it (see [`render_value`]).
            if name == "standard_gravity" && args.is_empty() {
                return Some(Quantity::new(
                    crate::units::STANDARD_GRAVITY,
                    crate::units::ACCELERATION,
                ));
            }
            if !crate::units::is_math_builtin(name) || args.iter().any(|a| a.is_named()) {
                return None;
            }
            let qs: Option<Vec<Quantity>> = args
                .iter()
                .map(|a| const_eval_default(&a.value, resolved))
                .collect();
            crate::units::math_builtin(name, &qs?)?.ok()
        }
        _ => None,
    }
}

/// Pretty-print a derived-default expression for the configure-table formula
/// tooltip (`cav_w + 2 * side_wall`) — the SHARED precedence-aware printer
/// ([`crate::pretty::format_expr`]) that also renders `require` predicates.
fn format_expr(expr: &Expr) -> String {
    crate::pretty::format_expr(expr)
}

/// Find a top-level function declaration by name.
pub(crate) fn find_fn<'a>(program: &'a Program, name: &str) -> Option<&'a FnDecl> {
    program.iter().find_map(|item| match item {
        Item::Fn(f) if f.name.node == name => Some(f),
        _ => None,
    })
}

/// The user function `fn main`'s first `emit` whose value is the result of a call to a
/// single user function ([`emit_source_call`]) — the default when `--fn` is omitted.
pub fn default_emit_target(program: &Program) -> Option<String> {
    let main = find_fn(program, "main")?;
    (0..main.body.stmts.len()).find_map(|i| {
        emit_source_call(&main.body.stmts, i).and_then(|(call, _)| call_callee_name(call))
    })
}

/// The CALL whose result the top-level statement `stmts[at]` — an `emit` — emits, traced
/// back through the earlier top-level bindings of the same block: `emit f(…)`; `emit x`
/// after `let x = f(…)`; or a FIELD of such a result — `let z = f(…); let x = z.part;
/// emit x`, `emit z.part` — the part a function returning a struct of parts made. Each step
/// goes to the LAST earlier `let` of the name (a later one shadows it; a name a
/// `let (…) = …` binds there is not traced). With the call: whether a field was taken on
/// the way (the emitted value is then a part of the call's result, not the result itself).
/// `None` when `stmts[at]` is no `emit`, or the value is anything else (a computed one).
pub fn emit_source_call(stmts: &[Stmt], at: usize) -> Option<(&Expr, bool)> {
    emit_source(stmts, at).map(|(call, _, field)| (call, field))
}

/// [`emit_source_call`], with the statement the call is written in (between the two).
pub(crate) fn emit_source(stmts: &[Stmt], at: usize) -> Option<(&Expr, usize, bool)> {
    let Some(Stmt::Emit { value, .. }) = stmts.get(at) else {
        return None;
    };
    let (mut expr, mut before, mut field) = (value, at, false);
    // Every step either descends into a field's base or moves `before` strictly back:
    // bounded by the expression depth plus the statement count.
    loop {
        match expr {
            Expr::Call { .. } => return Some((expr, before, field)),
            Expr::Field { base, .. } => {
                field = true;
                expr = base;
            }
            Expr::Ident { name, .. } => (expr, before) = last_let(stmts, before, name)?,
            _ => return None,
        }
    }
}

/// What `name` is bound to for the statement `stmts[before]`, and which statement binds it.
/// `None`: nothing there does ([`last_binding`]), or a `let (…) = …`.
pub(crate) fn last_let<'p>(
    stmts: &'p [Stmt],
    before: usize,
    name: &str,
) -> Option<(&'p Expr, usize)> {
    let at = last_binding(stmts, before, name)?;
    match &stmts[at] {
        Stmt::Let { value, .. } => Some((value, at)),
        _ => None,
    }
}

/// The LAST statement before `stmts[before]` in the same block that binds `name`.
pub(crate) fn last_binding(stmts: &[Stmt], before: usize, name: &str) -> Option<usize> {
    stmts.get(..before)?.iter().rposition(|s| match s {
        Stmt::Let { name: n, .. } => n.node == name,
        Stmt::LetTuple { names, .. } => names.iter().any(|n| n.node == name),
        _ => false,
    })
}

/// Resolve the function to configure against a LOADED module (its flattened
/// `program` + the entry module's `imports`, see [`crate::module::LoadedModule`]).
///
/// - `requested = Some("alias::name")`: a `pub fn name` of the module the entry
///   imports as `alias`;
/// - `requested = Some("name")`: a function of the entry module itself;
/// - `requested = None`: the target of the FIRST `emit` in `fn main` — local or
///   `alias::name` (the loader already rewrote it to the mangled symbol, which is
///   mapped back to the entry's spelling here).
///
/// Errors with [`ConfigureError::FnNotFound`] (E0473) when nothing matches.
pub fn resolve_target(
    program: &Program,
    imports: &[crate::module::EntryImport],
    requested: Option<&str>,
) -> Result<ConfigureTarget, ConfigureError> {
    let not_found = |name: &str| ConfigureError::FnNotFound {
        name: name.to_string(),
    };
    let local = |name: &str| ConfigureTarget {
        symbol: name.to_string(),
        callee: name.to_string(),
        import: None,
    };
    match requested {
        Some(req) => match req.split_once("::") {
            Some((alias, name)) => {
                let imp = imports
                    .iter()
                    .find(|i| i.alias == alias)
                    .ok_or_else(|| not_found(req))?;
                let symbol = imp.symbol(name);
                // Only a `pub fn` can be named across the module boundary.
                match find_fn(program, &symbol) {
                    Some(f) if f.vis.is_public() => Ok(ConfigureTarget {
                        symbol,
                        callee: req.to_string(),
                        import: Some(imp.path.clone()),
                    }),
                    _ => Err(not_found(req)),
                }
            }
            None => Ok(local(req)),
        },
        None => {
            let symbol = default_emit_target(program).ok_or_else(|| not_found("main"))?;
            match symbol.rsplit_once('\u{00B7}') {
                Some((prefix, name)) => {
                    let imp = imports
                        .iter()
                        .find(|i| i.prefix == prefix)
                        .ok_or_else(|| not_found(name))?;
                    Ok(ConfigureTarget {
                        callee: format!("{}::{}", imp.alias, name),
                        import: Some(imp.path.clone()),
                        symbol,
                    })
                }
                None => Ok(local(&symbol)),
            }
        }
    }
}

/// The bare callee name of a direct `f(...)` call expression.
fn call_callee_name(expr: &Expr) -> Option<String> {
    match expr {
        Expr::Call { callee, .. } => match callee.as_ref() {
            Expr::Ident { name, .. } => Some(name.clone()),
            _ => None,
        },
        _ => None,
    }
}

/// Discover the tunable-argument model of `fn_name`. Errors if the function is
/// missing ([`ConfigureError::FnNotFound`]) or has any non-dimensional parameter
/// ([`ConfigureError::NonTunableParam`]).
pub fn discover_args(program: &Program, fn_name: &str) -> Result<ArgModel, ConfigureError> {
    let f = find_fn(program, fn_name).ok_or_else(|| ConfigureError::FnNotFound {
        name: fn_name.to_string(),
    })?;

    let mut rows = Vec::with_capacity(f.params.len());
    let mut structs = Vec::new();
    let mut texts = Vec::new();
    // The progressively-resolved default values, in declaration order, so a DERIVED
    // default (`cav_w + 2 * side_wall`) can const-evaluate against its earlier
    // params exactly as the fueled evaluator binds them left-to-right.
    let mut resolved: BTreeMap<String, Quantity> = BTreeMap::new();
    for p in &f.params {
        if is_text(&p.ty) {
            texts.push(TextArg {
                name: p.name.node.clone(),
                required: p.default.is_none(),
                written: p.default.as_ref().and_then(text_of),
            });
            continue;
        }
        let Some(dim) = tunable_dim(&p.ty) else {
            // A struct argument / context: flattened through its constructor call.
            let sp = match struct_param(program, f, p) {
                Ok(sp) => sp,
                Err(e @ ConfigureError::NonTunableField { .. }) => return Err(e),
                Err(e) if is_struct_type(program, &p.ty) => return Err(e),
                Err(_) => {
                    return Err(ConfigureError::NonTunableParam {
                        param: p.name.node.clone(),
                        ty: p.ty.name().to_string(),
                    })
                }
            };
            rows.extend(struct_rows(program, &sp, p.doc.as_deref()));
            texts.extend(struct_texts(program, &sp));
            structs.push(sp);
            continue;
        };
        let value = effective_default(program, p);
        rows.push(number_row(
            p.name.node.clone(),
            p,
            dim,
            value,
            &mut resolved,
        ));
    }

    let ret = match &f.ret {
        Some(TypeExpr::Named { name, .. }) => Some(name.clone()),
        _ => None,
    };
    // The name as written in its own module (an imported part's symbol is mangled).
    let base = crate::eval::unmangle_name(fn_name).to_string();
    Ok(ArgModel {
        fn_name: base.clone(),
        callee: base,
        import: None,
        ret,
        rows,
        structs,
        texts,
    })
}

/// The `Text` parameters of a flattened struct parameter's constructor.
fn struct_texts(program: &Program, sp: &StructParam) -> Vec<TextArg> {
    let params = find_fn(program, &sp.ctor).map_or(&[][..], |ctor| &ctor.params);
    params
        .iter()
        .filter(|q| is_text(&q.ty))
        .map(|q| {
            let given = sp.default_args.iter().find(|(n, _)| *n == q.name.node);
            let value = given.map(|(_, value)| value).or(q.default.as_ref());
            TextArg {
                name: format!("{}.{}", sp.param, q.name.node),
                required: value.is_none(),
                written: value.and_then(text_of),
            }
        })
        .collect()
}

/// Whether a type annotation names a user struct.
fn is_struct_type(program: &Program, ty: &TypeExpr) -> bool {
    find_struct(program, ty).is_some()
}

/// The user struct a type annotation names.
pub(crate) fn find_struct<'p>(
    program: &'p Program,
    ty: &TypeExpr,
) -> Option<&'p crate::ast::StructDecl> {
    let TypeExpr::Named { name, .. } = ty else {
        return None;
    };
    program.iter().find_map(|i| match i {
        Item::Struct(s) if &s.name.node == name => Some(s),
        _ => None,
    })
}

/// The rows of a flattened struct parameter: one per constructor parameter
/// `<param>.<q>`, its value the default call's (constant) argument, else the
/// constructor's own default — constant (FREE) or a formula over its earlier
/// parameters (DERIVED, resolved against the constructor's own frame).
fn struct_rows(program: &Program, sp: &StructParam, group: Option<&str>) -> Vec<ArgRow> {
    let Some(ctor) = find_fn(program, &sp.ctor) else {
        return Vec::new();
    };
    let mut resolved: BTreeMap<String, Quantity> = BTreeMap::new();
    let mut rows = Vec::new();
    for q in &ctor.params {
        let Some(dim) = tunable_dim(&q.ty) else {
            continue;
        };
        let name = format!("{}.{}", sp.param, q.name.node);
        let given = sp
            .default_args
            .iter()
            .find(|(n, _)| n == &q.name.node)
            .map(|(_, e)| e);
        let mut row = number_row(name, q, dim, given.or(q.default.as_ref()), &mut resolved);
        row.description = row.description.or_else(|| field_doc(program, ctor, q));
        row.group = group.map(str::to_string);
        rows.push(row);
    }
    rows
}

/// The row `name` of the number parameter `p`, set by `value`: a constant, or a formula over
/// the parameters before it, whose values are `resolved`. Its own value joins them.
pub(crate) fn number_row(
    name: String,
    p: &crate::ast::FnParam,
    dim: Dimension,
    value: Option<&Expr>,
    resolved: &mut BTreeMap<String, Quantity>,
) -> ArgRow {
    let default = value.and_then(|e| const_eval_default(e, resolved));
    if let Some(q) = default {
        resolved.insert(p.name.node.clone(), q);
    }
    let formula = value.filter(|e| !is_constant(e)).map(format_expr);
    ArgRow {
        name,
        dim,
        default,
        derived: formula.is_some(),
        formula,
        description: p.doc.clone(),
        group: None,
        declared_at: Some(p.span),
        set_at: value.map(Expr::span),
    }
}

/// The description of the field a constructor's parameter fills: the one of the same name in
/// the struct it returns.
pub(crate) fn field_doc(
    program: &Program,
    ctor: &FnDecl,
    p: &crate::ast::FnParam,
) -> Option<String> {
    let fields = &find_struct(program, ctor.ret.as_ref()?)?.fields;
    let field = fields.iter().find(|f| f.name.node == p.name.node)?;
    field.doc.clone()
}

/// Render the Go-style private-sibling wrapper `.datum` text for `model`, pinning
/// EXACTLY the arguments present in `pinned` (in declaration order).
///
/// Pinned-only by design: a free row is pinned by its caller (its constant default
/// seeds the pin set), so today's all-literal parts keep today's output; a DERIVED
/// row is OMITTED unless the user pinned it, so it keeps following its formula when
/// a driving param is edited later. There is no `.or(default)` fallback and no
/// benign-zero arm — a wrapper never freezes a value the user did not pin. The one
/// exception is forced by the language: a flattened struct parameter with a pinned
/// field is written as ONE constructor call, which replaces its default call — so that
/// call also carries the default call's own arguments for the unpinned fields
/// (`c: cfg(tb: 4mm, n: 4)` for `context c: Cfg = cfg(n: 4);` with `c.tb` pinned),
/// exactly what the preview binds them to (LANGUAGE.md §3.7).
///
/// The output is a plain private function in the SAME module — no `pub`, no
/// `fn main` (Go-style sibling visibility), and no `import` unless the part lives in
/// an imported module (then exactly the one `import` its `alias::part` call needs).
/// It opens with [`GENERATED_HEADER`], which makes it an ENTRY of the part's module
/// like `fn main` ([`generated_wrapper_fn`]): it may set the module's own context.
/// The text is deterministic: arguments in declaration order, each spelled by
/// [`render_value`] (a source expression that evaluates back to exactly the pinned
/// value, whatever its named dimension) — a default call's argument as written.
pub fn render_wrapper(model: &ArgModel, pinned: &BTreeMap<String, Quantity>) -> String {
    // The pinned argument lines, shared between the unit- and value-return forms. A
    // flattened struct parameter is ONE argument, written when any of its rows is
    // pinned: the DEFAULT call with the pins applied (`c: lib::cfg(tb: 4mm, …the default
    // call's own arguments…)`) — the call replaces the default call, so an unpinned field
    // the default call sets keeps that argument (as the preview binds it), and one it
    // leaves out stays out (the constructor's own default). Constructor order.
    let mut args = String::new();
    let mut done: Vec<&str> = Vec::new();
    for row in &model.rows {
        if let Some(sp) = model.struct_of(&row.name) {
            if done.contains(&sp.param.as_str()) {
                continue;
            }
            done.push(&sp.param);
            let prefix = format!("{}.", sp.param);
            let any_pinned = model
                .rows
                .iter()
                .any(|r| r.name.starts_with(&prefix) && pinned.contains_key(&r.name));
            // The texts of the default call go last: they have no row.
            let texts = sp.default_args.iter().filter_map(|(q, given)| {
                let given = matches!(given, Expr::Str { .. }).then(|| format_expr(given))?;
                Some(format!("{q}: {given}"))
            });
            let fields: Vec<String> = model
                .rows
                .iter()
                .filter_map(|r| {
                    let q = r.name.strip_prefix(&prefix)?;
                    if let Some(v) = pinned.get(&r.name) {
                        return Some(format!("{q}: {}", render_value(v)));
                    }
                    let (_, given) = sp.default_args.iter().find(|(n, _)| n == q)?;
                    Some(format!("{q}: {}", format_expr(given)))
                })
                .chain(texts)
                .collect();
            if any_pinned {
                args.push_str(&format!(
                    "        {}: {}({}),\n",
                    sp.param,
                    sp.ctor_callee,
                    fields.join(", ")
                ));
            }
            continue;
        }
        if let Some(q) = pinned.get(&row.name) {
            args.push_str(&format!("        {}: {},\n", row.name, render_value(q)));
        }
    }

    let mut s = String::new();
    s.push_str("// GENERATED by `datum configure` — do not edit by hand.\n");
    s.push_str(&format!("// Source fn: {}\n", model.callee));
    // A part in an imported module: the ONE import naming `alias::part` resolves.
    if let Some(path) = &model.import {
        s.push_str(&format!("import {};\n", crate::string_lit::quote(path)));
    }
    match &model.ret {
        Some(ret) => {
            s.push_str(&format!(
                "fn {}_configured() -> {} {{\n",
                model.fn_name, ret
            ));
            s.push_str(&format!("    return {}(\n", model.callee));
            s.push_str(&args);
            s.push_str("    );\n}\n");
        }
        None => {
            s.push_str(&format!("fn {}_configured() {{\n", model.fn_name));
            s.push_str(&format!("    {}(\n", model.callee));
            s.push_str(&args);
            s.push_str("    );\n}\n");
        }
    }
    s
}

/// The header every generated wrapper opens with — the marker that a file at `-o`
/// is OURS to overwrite, not a hand-written user file.
pub const GENERATED_HEADER: &str = "// GENERATED by `datum configure`";

/// Whether the function `name`, declared in the source FILE `text`, is a wrapper
/// [`render_wrapper`] generated: the file opens with [`GENERATED_HEADER`] and the
/// function is a `<part>_configured`. Such a wrapper enters the part's module from
/// outside, like `fn main` — it may set the module's context at its call
/// ([`crate::context::lower_with_entries`]); a hand-written function never does.
pub fn generated_wrapper_fn(text: &str, name: &str) -> bool {
    text.trim_start().starts_with(GENERATED_HEADER)
        && name
            .strip_suffix("_configured")
            .is_some_and(|part| !part.is_empty())
}

/// A CONSTANT argument value of the row's dimension: a literal (`40mm`, `90deg`,
/// `6`, `20N`) or a name-free constant expression — exactly the spellings
/// [`render_value`] writes (`6mm * 1mm`, `-5mm`, `0.002 * (9806.65N /
/// standard_gravity())`). Returns `None` for anything that does not const-evaluate
/// on its own (a name, a user call) or whose dimension disagrees with the row's (a
/// `Count` and a ratio are one group), so a mismatched value is never silently
/// accepted.
fn const_value(expr: &Expr, dim: Dimension) -> Option<Quantity> {
    let q = const_eval_default(expr, &BTreeMap::new())?;
    if q.dim == dim || (q.dim.is_scalar_like() && dim.is_scalar_like()) {
        Some(q)
    } else {
        None
    }
}

// ---------------------------------------------------------------------------
// Values: the units a configure value is typed / shown in, and its source spelling
// ---------------------------------------------------------------------------

/// A unit a `datum configure` value can be typed in (`--set name=value`) or shown in
/// (the parameter panel): its spelling and its conversion to the canonical unit.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ValueUnit {
    /// The spelling after the number (`"mm"`, `"kg"`, `"g/cm³"`); `""` for a bare
    /// number.
    pub spelling: &'static str,
    scale: Scale,
}

/// How a [`ValueUnit`] converts to the canonical unit.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Scale {
    /// `value * mul / div` — two factors like [`crate::units::UnitSuffix`], so a
    /// source literal suffix (`deg`, `kN`, `GPa`) converts bit-identically to the same
    /// literal written in source.
    Factor { mul: f64, div: f64 },
    /// A DECIMAL shift by `10^k` (`kg` = 1e-3 t, `g/cm³` = 1e-9 t/mm³): the value's
    /// shortest decimal digits with the exponent moved, read back correctly rounded — so
    /// `7.85g/cm3` is the double nearest 7.85e-9 (it prints back as `0.00000000785`,
    /// not `0.000000007849999999999999`), and the panel's display round-trips exactly.
    Pow10(i32),
}

/// `v · 10^k` from `v`'s shortest decimal digits, correctly rounded (non-finite values
/// and a malformed render fall back to the float product).
fn shift_decimal(v: f64, k: i32) -> f64 {
    let fallback = || v * 10f64.powi(k);
    if !v.is_finite() {
        return fallback();
    }
    let text = format!("{v:e}");
    match text.split_once('e').map(|(m, e)| (m, e.parse::<i32>())) {
        Some((mantissa, Ok(exp))) => format!("{mantissa}e{}", exp.saturating_add(k))
            .parse()
            .unwrap_or_else(|_| fallback()),
        _ => fallback(),
    }
}

impl ValueUnit {
    const fn new(spelling: &'static str, mul: f64, div: f64) -> Self {
        ValueUnit {
            spelling,
            scale: Scale::Factor { mul, div },
        }
    }

    const fn pow10(spelling: &'static str, k: i32) -> Self {
        ValueUnit {
            spelling,
            scale: Scale::Pow10(k),
        }
    }

    /// A magnitude in this unit, converted to the canonical unit.
    pub fn to_canonical(&self, value: f64) -> f64 {
        match self.scale {
            Scale::Factor { mul, div } => value * mul / div,
            Scale::Pow10(k) => shift_decimal(value, k),
        }
    }

    /// A canonical magnitude, expressed in this unit (the inverse of
    /// [`Self::to_canonical`], for display).
    pub fn from_canonical(&self, canonical: f64) -> f64 {
        match self.scale {
            Scale::Factor { mul, div } => canonical * div / mul,
            Scale::Pow10(k) => shift_decimal(canonical, -k),
        }
    }
}

/// The identity unit spelled `s` (the canonical unit of a dimension, or a bare number).
const fn canon(s: &'static str) -> ValueUnit {
    ValueUnit::new(s, 1.0, 1.0)
}

/// Every unit a value of each NAMED dimension may be typed in. The FIRST entry is the
/// unit the parameter panel shows and edits it in. Every source literal suffix of the dimension
/// is accepted (`mm`, `deg`/`rad`, `N`/`kN`, `MPa`/`GPa`), plus readable spellings for
/// the dimensions that have none (`mm²`, `N·mm`, `kg`, `s`, `g/cm³`, …) — `²`/`³`/`·`
/// also as ASCII (`mm2`, `mm^2`, `Nmm`, `N*mm`). A bare number is a `Count` / ratio,
/// and (as always) a `Length` in mm. One table, scanned linearly (deterministic).
#[rustfmt::skip]
const VALUE_UNITS: [(Dimension, &[ValueUnit]); 14] = [
    (Dimension::Length, &[canon("mm"), canon("")]),
    (Dimension::Angle, &[ValueUnit::new("deg", std::f64::consts::PI, 180.0), canon("rad")]),
    (Dimension::Count, &[canon("")]),
    (Dimension::Dimensionless, &[canon("")]),
    (Dimension::Area, &[canon("mm²"), canon("mm2"), canon("mm^2")]),
    (Dimension::Volume, &[canon("mm³"), canon("mm3"), canon("mm^3")]),
    (Dimension::Mass, &[ValueUnit::pow10("kg", -3), ValueUnit::pow10("g", -6), canon("t")]),
    (Dimension::Time, &[canon("s"), ValueUnit::pow10("ms", -3)]),
    (Dimension::Force, &[canon("N"), ValueUnit::new("kN", 1e3, 1.0)]),
    (Dimension::Stress, &[canon("MPa"), ValueUnit::new("GPa", 1e3, 1.0)]),
    (Dimension::Torque, &[
        canon("N·mm"), canon("Nmm"), canon("N*mm"),
        ValueUnit::pow10("N·m", 3), ValueUnit::pow10("Nm", 3),
    ]),
    (Dimension::Stiffness, &[canon("N/mm")]),
    (Dimension::Density, &[
        ValueUnit::pow10("g/cm³", -9), ValueUnit::pow10("g/cm3", -9),
        ValueUnit::pow10("kg/m³", -12), ValueUnit::pow10("kg/m3", -12),
        canon("t/mm³"), canon("t/mm3"),
    ]),
    (Dimension::RotationalStiffness, &[canon("N·mm/rad"), canon("Nmm/rad"), canon("N*mm/rad")]),
];

/// The units a value of `dim` may be typed in, the panel's display unit first. Empty
/// for a dimension `datum configure` cannot tune (an anonymous derived one).
pub fn value_units(dim: Dimension) -> &'static [ValueUnit] {
    VALUE_UNITS
        .iter()
        .find(|(d, _)| *d == dim)
        .map(|(_, units)| *units)
        .unwrap_or(&[])
}

/// The unit the parameter panel shows and edits a `dim` value in (`mm`, `deg`, `N`,
/// `MPa`, `mm²`, `kg`, `g/cm³`, …; a bare number for a `Count` / ratio).
pub fn display_unit(dim: Dimension) -> ValueUnit {
    value_units(dim).first().copied().unwrap_or(canon(""))
}

/// Parse one `--set` value (`20N`, `2.5kN`, `30MPa`, `12mm²`, `2kg`, `0.35`, `20 N`)
/// for the argument `name` of dimension `dim` into a canonical [`Quantity`].
///
/// The number is the longest prefix that parses as an `f64`; the rest (trimmed) must
/// be one of [`value_units`]`(dim)`. A `Count` / ratio value is a `Count` (the two are
/// one group, as for a source literal). `Err` — the `E0477` message — for a missing
/// or non-finite number (`inf`, `nan`), a unit of another dimension (`f=20mm` for a
/// `Force`), an unknown unit, or a conversion that overflows.
pub fn parse_value(name: &str, text: &str, dim: Dimension) -> Result<Quantity, String> {
    let t = text.trim();
    // The longest numeric prefix (char boundaries, longest first).
    let mut ends: Vec<usize> = t.char_indices().map(|(i, _)| i).skip(1).collect();
    ends.push(t.len());
    let split = ends
        .into_iter()
        .rev()
        .find_map(|end| t[..end].parse::<f64>().ok().map(|v| (v, end)));
    let Some((value, end)) = split else {
        return Err(format!("`{text}` is not a number"));
    };
    // A non-finite pin (`NaN`, `inf`, `-inf`) must not enter the pinned map: it would
    // render into the wrapper as `NaNmm`/`infmm` (an identifier, not a number).
    if !value.is_finite() {
        return Err(format!("`{text}` is not a finite number"));
    }
    let unit = t[end..].trim();
    let units = value_units(dim);
    let Some(u) = units.iter().find(|u| u.spelling == unit) else {
        let got = if unit.is_empty() {
            "a bare number".to_string()
        } else {
            format!("`{unit}`")
        };
        return Err(format!(
            "`{name}` is {} — use {} (got {got})",
            with_article(&dim.type_name()),
            describe_units(units)
        ));
    };
    let canonical = u.to_canonical(value);
    if !canonical.is_finite() {
        return Err(format!("`{text}` is out of range"));
    }
    let dim = if dim.is_scalar_like() {
        Dimension::Count
    } else {
        dim
    };
    Ok(Quantity::new(canonical, dim))
}

/// `a Force` / `an Angle` — the type name with its indefinite article.
fn with_article(name: &str) -> String {
    let vowel = name
        .chars()
        .next()
        .is_some_and(|c| "AEIOU".contains(c.to_ascii_uppercase()));
    format!("{} {name}", if vowel { "an" } else { "a" })
}

/// `mm` / `deg or rad` / `kg, g or t` / `a bare number` — the accepted units for a
/// wrong-unit message (the bare-number legacy `Length` spelling is not advertised).
fn describe_units(units: &[ValueUnit]) -> String {
    let named: Vec<&str> = units
        .iter()
        .map(|u| u.spelling)
        .filter(|s| !s.is_empty())
        .collect();
    match named.as_slice() {
        [] => "a bare number".to_string(),
        [one] => one.to_string(),
        [init @ .., last] => format!("{} or {last}", init.join(", ")),
    }
}

/// The source spelling of exactly 1 t (`Mass`): `9806.65N / standard_gravity()` is
/// `g₀ / g₀` — the SAME f64 divided by itself, so exactly `1.0` in canonical units.
fn one_tonne() -> String {
    format!(
        "({}N / standard_gravity())",
        crate::ir::format_value(crate::units::STANDARD_GRAVITY)
    )
}

/// The source spelling of exactly 1 s (`Time`): `sqrt(9806.65mm / standard_gravity())`
/// is `sqrt(1.0 s²)` — exactly `1.0` (IEEE `sqrt` is correctly rounded).
fn one_second() -> String {
    format!(
        "sqrt({}mm / standard_gravity())",
        crate::ir::format_value(crate::units::STANDARD_GRAVITY)
    )
}

/// The datum SOURCE spelling of a pinned value, for the generated wrapper: an
/// expression of literals that type-checks as the value's dimension and evaluates
/// back to EXACTLY `q` (bit-for-bit: every factor beside the number is exactly 1 in
/// canonical units). Deterministic, one spelling per dimension:
///
/// | dimension | spelling |
/// |---|---|
/// | `Length` / `Force` / `Stress` | `62.5mm` / `20N` / `30MPa` |
/// | `Angle` | `90deg` — the SHORTEST degree literal that converts back exactly, else `1.2345rad` |
/// | `Count` / ratio | `6` / `0.35` |
/// | `Area` / `Volume` | `12.5mm * 1mm` / `12.5mm * 1mm * 1mm` |
/// | `Torque` / `Stiffness` | `2000N * 1mm` / `5N / 1mm` |
/// | `Mass` | `0.002 * (9806.65N / standard_gravity())` (tonnes) |
/// | `Time` | `1.5 * sqrt(9806.65mm / standard_gravity())` (seconds) |
/// | `Density` | `0.00000000785 * (9806.65N / standard_gravity()) / (1mm * 1mm * 1mm)` |
///
/// (`Mass`, `Time` and `Density` have no literal suffix; `standard_gravity()` is the
/// one builtin constant that reaches them.) Any other dimension falls back to
/// [`crate::ir::format_quantity`] — `datum configure` never pins one.
pub fn render_value(q: &Quantity) -> String {
    let v = crate::ir::format_value(q.value);
    match q.dim {
        Dimension::Angle => render_angle(q.value),
        Dimension::Area => format!("{v}mm * 1mm"),
        Dimension::Volume => format!("{v}mm * 1mm * 1mm"),
        Dimension::Torque => format!("{v}N * 1mm"),
        Dimension::Stiffness => format!("{v}N / 1mm"),
        Dimension::RotationalStiffness => format!("{v}N * 1mm / 1rad"),
        Dimension::Mass => format!("{v} * {}", one_tonne()),
        Dimension::Time => format!("{v} * {}", one_second()),
        Dimension::Density => format!("{v} * {} / (1mm * 1mm * 1mm)", one_tonne()),
        // `62.5mm`, `20N`, `30MPa`, `6`, `0.35` — a literal that IS the canonical value.
        _ => crate::ir::format_quantity(q),
    }
}

/// An `Angle` (radians) as the SHORTEST `…deg` literal whose `deg` conversion gives
/// back exactly `rad` (`90deg`, `12.3deg` — never `12.299999999999999deg`), else the
/// exact `…rad` literal (`rad` is the canonical unit).
fn render_angle(rad: f64) -> String {
    let degrees = rad * 180.0 / std::f64::consts::PI;
    if let Some(deg) = crate::units::unit_suffix("deg").filter(|_| degrees.is_finite()) {
        for places in 0..=17 {
            let text = format!("{degrees:.places$}");
            if text
                .parse::<f64>()
                .is_ok_and(|d| deg.to_canonical(d) == rad)
            {
                return format!("{text}deg");
            }
        }
    }
    format!("{}rad", crate::ir::format_value(rad))
}

/// Parse the pinned name→value map back OUT of one of our generated wrappers, iff
/// `text` matches the deterministic [`render_wrapper`] shape for `model`: the
/// [`GENERATED_HEADER`], no lex/parse errors, and a single `fn <part>_configured()`
/// whose body is exactly one `<part>(name: value, ...)` call with named,
/// constant arguments (see [`render_value`]) naming `model`'s rows.
///
/// Returns `None` for anything that does NOT match — a hand-written file, a wrapper
/// for a different function, or a malformed body — so a user file at `-o` is never
/// mistaken for a wrapper (the caller then refuses to overwrite it). Round-trips
/// [`render_wrapper`]'s output: every pinned value comes back exactly; the default
/// call's argument a struct's call carries for an UNPINNED field comes back pinned at
/// that same value (the wrapper builds it), so re-rendering writes the same call.
pub fn parse_generated_wrapper(text: &str, model: &ArgModel) -> Option<BTreeMap<String, Quantity>> {
    // Our marker header — never mistake a hand-written file for a wrapper.
    if !text.contains(GENERATED_HEADER) {
        return None;
    }
    // Parse with the REAL lexer/parser; any lex or parse error ⇒ not our clean shape.
    let lexed = crate::lexer::lex(text);
    if !lexed.errors.is_empty() {
        return None;
    }
    let parsed = crate::parser::parse(lexed.tokens, text.len());
    if !parsed.errors.is_empty() {
        return None;
    }

    // Exactly the generated wrapper function, and nothing else emitting args.
    let wrapper_name = format!("{}_configured", model.fn_name);
    let f = find_fn(&parsed.program, &wrapper_name)?;
    if f.body.stmts.len() != 1 {
        return None;
    }
    // The single statement is `return <part>(...)` (value form) or `<part>(...);`
    // (unit form).
    let call = match &f.body.stmts[0] {
        Stmt::Return { value, .. } => value,
        Stmt::Expr { expr, .. } => expr,
        _ => return None,
    };
    let (callee, args) = match call {
        Expr::Call { callee, args, .. } => (callee.as_ref(), args),
        _ => return None,
    };
    // The call must target the original part function, spelled as the model calls
    // it (`part`, or `alias::part` for an imported module's part).
    let spelled = match callee {
        Expr::Ident { name, .. } => name.clone(),
        Expr::Path { module, name, .. } => format!("{}::{}", module.node, name.node),
        _ => return None,
    };
    if spelled != model.callee {
        return None;
    }

    // Every argument must be NAMED, name a model row, and be a dimension-matching
    // constant (a literal, or one of the constant spellings `render_value` writes).
    let mut pinned = BTreeMap::new();
    for arg in args {
        let name = arg.name.as_ref()?.node.clone();
        // A flattened struct parameter: `c: lib::cfg(tb: 4mm, …)`, every field named.
        if let Some(sp) = model.structs.iter().find(|s| s.param == name) {
            let Expr::Call {
                callee,
                args: fields,
                ..
            } = &arg.value
            else {
                return None;
            };
            let spelled = match callee.as_ref() {
                Expr::Ident { name, .. } => name.clone(),
                Expr::Path { module, name, .. } => format!("{}::{}", module.node, name.node),
                _ => return None,
            };
            if spelled != sp.ctor_callee {
                return None;
            }
            for fa in fields {
                let field = &fa.name.as_ref()?.node;
                // A text is no pin: it is the default call's, or the call was changed by hand.
                if matches!(fa.value, Expr::Str { .. }) {
                    let (_, given) = sp.default_args.iter().find(|(n, _)| n == field)?;
                    if format_expr(given) != format_expr(&fa.value) {
                        return None;
                    }
                    continue;
                }
                let key = format!("{}.{field}", sp.param);
                let row = model.rows.iter().find(|r| r.name == key)?;
                pinned.insert(key, const_value(&fa.value, row.dim)?);
            }
            continue;
        }
        let row = model.rows.iter().find(|r| r.name == name)?;
        let q = const_value(&arg.value, row.dim)?;
        pinned.insert(name, q);
    }
    Some(pinned)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::lexer::lex;
    use crate::parser::parse;

    fn program_of(src: &str) -> Program {
        let lexed = lex(src);
        assert!(lexed.errors.is_empty(), "lex errors: {:?}", lexed.errors);
        let parsed = parse(lexed.tokens, src.len());
        assert!(
            parsed.errors.is_empty(),
            "parse errors: {:?}",
            parsed.errors
        );
        parsed.program
    }

    const HINGEY: &str = r#"
        fn main() {
            process fdm;
            emit part(w: 60.0mm, h: 40.0mm);
        }
        fn part(w: Length = 60.0mm, h: Length = 40.0mm, n: Count = 4, a: Angle = 90deg) -> Solid {
            return box(w, h, 5.0mm);
        }
    "#;

    #[test]
    fn discovers_rows_with_dims_and_defaults() {
        let p = program_of(HINGEY);
        let m = discover_args(&p, "part").expect("part is configurable");
        assert_eq!(m.fn_name, "part");
        assert_eq!(m.ret.as_deref(), Some("Solid"));
        assert_eq!(m.rows.len(), 4);
        assert_eq!(m.rows[0].name, "w");
        assert_eq!(m.rows[0].dim, Dimension::Length);
        assert_eq!(m.rows[0].default, Some(Quantity::mm(60.0)));
        // Every default here is a plain LITERAL: none is derived, none has a formula.
        assert!(!m.rows[0].derived);
        assert_eq!(m.rows[0].formula, None);
        assert!(!m.rows[0].is_required());
        assert_eq!(m.rows[2].dim, Dimension::Count);
        assert_eq!(m.rows[2].default, Some(Quantity::count(4.0)));
        assert_eq!(m.rows[3].dim, Dimension::Angle);
    }

    #[test]
    fn discovers_a_derived_default_with_value_and_formula() {
        // A synthetic backward-referencing chain: `b = a + 2mm`.
        let p = program_of(
            r#"
            fn main() { process fdm; emit part(); }
            fn part(a: Length = 10.0mm, b: Length = a + 2.0mm) -> Solid {
                return box(a, b, 5.0mm);
            }
        "#,
        );
        let m = discover_args(&p, "part").expect("configurable");
        // `a` is a free literal row.
        assert!(!m.rows[0].derived);
        assert_eq!(m.rows[0].default, Some(Quantity::mm(10.0)));
        assert_eq!(m.rows[0].formula, None);
        // `b` is DERIVED: const-evaluated to 12mm, with a formula, not required.
        assert!(m.rows[1].derived, "b's default is a formula");
        let bd = m.rows[1].default.expect("b const-evaluates");
        assert!(
            crate::units::approx_eq(bd.value, 12.0, 1e-9),
            "b = 12mm, got {}",
            bd.value
        );
        assert_eq!(m.rows[1].formula.as_deref(), Some("a + 2mm"));
        assert!(!m.rows[1].is_required());
    }

    #[test]
    fn a_trig_derived_default_const_evaluates_with_its_formula() {
        // `inset = h * tan(draft)` folds through the shared math table, so the
        // configure table shows the live derived value (and its source spelling).
        let p = program_of(
            r#"
            fn main() { process fdm; emit part(); }
            fn part(h: Length = 20.0mm, draft: Angle = 45deg,
                    inset: Length = h * tan(draft)) -> Solid {
                return box(h, h + inset, 5.0mm);
            }
        "#,
        );
        let m = discover_args(&p, "part").expect("configurable");
        assert!(m.rows[2].derived, "inset's default is a formula");
        let v = m.rows[2]
            .default
            .expect("inset const-evaluates through tan");
        assert!(
            crate::units::approx_eq(v.value, 20.0, 1e-9),
            "20mm·tan45° = 20mm, got {}",
            v.value
        );
        assert_eq!(v.dim, Dimension::Length);
        assert_eq!(m.rows[2].formula.as_deref(), Some("h * tan(draft)"));
    }

    #[test]
    fn discovers_the_hinge_width_chain_derived_rows() {
        // A faithful slice of the rewritten hinge width chain.
        let p = program_of(
            r#"
            fn main() { process fdm; emit part(); }
            fn part(
                plate_len:   Length = 60.0mm,
                bp_width:    Length = 25.1mm,
                side_clear:  Length = 0.4mm,
                cav_w:       Length = bp_width + side_clear,
                side_wall:   Length = 2.75mm,
                rib_width:   Length = cav_w + 2 * side_wall,
            ) -> Solid {
                return box(plate_len, plate_len, 5.0mm);
            }
        "#,
        );
        let m = discover_args(&p, "part").expect("configurable");
        let row = |n: &str| m.rows.iter().find(|r| r.name == n).unwrap();
        // A free driver row.
        assert!(!row("plate_len").derived);
        assert_eq!(row("plate_len").formula, None);
        assert_eq!(row("plate_len").default, Some(Quantity::mm(60.0)));
        // The derived channel width ≈ 25.5, with a formula naming its driver.
        let cav = row("cav_w");
        assert!(cav.derived);
        let cd = cav.default.expect("cav_w const-evaluates");
        assert!(
            crate::units::approx_eq(cd.value, 25.5, 1e-9),
            "cav_w ≈ 25.5, got {}",
            cd.value
        );
        assert!(cav.formula.as_deref().unwrap().contains("bp_width"));
        // The next hop chains off cav_w → 25.5 + 2*2.75 = 31.0.
        let rib = row("rib_width");
        assert!(rib.derived);
        assert!(crate::units::approx_eq(
            rib.default.unwrap().value,
            31.0,
            1e-9
        ));
    }

    #[test]
    fn a_param_with_no_default_is_required() {
        let p = program_of(
            r#"
            fn main() { process fdm; emit part(w: 5.0mm); }
            fn part(w: Length) -> Solid { return box(w, w, w); }
        "#,
        );
        let m = discover_args(&p, "part").expect("configurable");
        assert!(m.rows[0].is_required(), "a no-default param is required");
        assert!(!m.rows[0].derived);
        assert_eq!(m.rows[0].default, None);
        assert_eq!(m.rows[0].formula, None);
    }

    #[test]
    fn missing_fn_is_fn_not_found() {
        let p = program_of(HINGEY);
        let e = discover_args(&p, "nope").unwrap_err();
        assert_eq!(e.code(), "E0473");
        assert!(matches!(e, ConfigureError::FnNotFound { .. }));
    }

    #[test]
    fn geometry_param_is_non_tunable() {
        let p = program_of(
            r#"
            fn shell_it(base: Solid, t: Length = 2.0mm) -> Solid {
                return base;
            }
        "#,
        );
        let e = discover_args(&p, "shell_it").unwrap_err();
        assert_eq!(e.code(), "E0475");
        match e {
            ConfigureError::NonTunableParam { param, ty } => {
                assert_eq!(param, "base");
                assert_eq!(ty, "Solid");
            }
            other => panic!("expected NonTunableParam, got {other:?}"),
        }
    }

    #[test]
    fn default_emit_target_is_the_emitted_fn() {
        let p = program_of(HINGEY);
        assert_eq!(default_emit_target(&p).as_deref(), Some("part"));
    }

    // Value: protects=the default target follows `main`'s `let` bindings to the call whose
    // result (or a field of it) is emitted, to the LAST binding of the name, and never
    // through a tuple binding; fails_when=`let x = f(…); emit x;` has no target (E0473) or a
    // shadowed / tuple-bound name is traced to the wrong call; why_new=designs bind the
    // builder's result before emitting it; seam=default_emit_target
    #[test]
    fn default_emit_target_follows_let_bindings_and_fields() {
        let target = |src: &str| default_emit_target(&program_of(src));
        let kit = "struct K { a: Solid }\nfn mk() -> K { return K { a: box(1mm, 1mm, 1mm) }; }\n\
                   fn other() -> K { return K { a: box(2mm, 1mm, 1mm) }; }\n";
        assert_eq!(
            target(&format!(
                "{kit}fn main() {{ let k = mk(); let a = k.a; emit a; }}"
            ))
            .as_deref(),
            Some("mk")
        );
        assert_eq!(
            target(&format!("{kit}fn main() {{ let k = mk(); emit k.a; }}")).as_deref(),
            Some("mk")
        );
        // The last binding before the `emit` is the one emitted.
        assert_eq!(
            target(&format!(
                "{kit}fn main() {{ let k = mk(); let k = other(); emit k.a; }}"
            ))
            .as_deref(),
            Some("other")
        );
        // The FIRST `emit` decides, whether its call is bound before or written in it: a bound
        // one is not passed over for a later `emit f(…)` (as it was before it was traced).
        let both = "fn g() -> Solid { return box(1mm, 1mm, 1mm); }\n\
                    fn f() -> Solid { return box(2mm, 1mm, 1mm); }\n";
        for (main, first) in [
            ("let a = g(); emit a; emit f();", "g"),
            ("emit f(); let a = g(); emit a;", "f"),
        ] {
            let got = target(&format!("{both}fn main() {{ {main} }}"));
            assert_eq!(got.as_deref(), Some(first), "{main}");
        }
        // A tuple binding is not traced.
        assert_eq!(
            target(&format!(
                "{kit}fn main() {{ let k = mk(); let (k, j) = (other(), 1); emit k.a; }}"
            )),
            None
        );
    }

    #[test]
    fn wrapper_is_a_go_style_private_sibling() {
        let p = program_of(HINGEY);
        let m = discover_args(&p, "part").unwrap();
        let mut pinned = BTreeMap::new();
        pinned.insert("w".to_string(), Quantity::mm(62.5));
        pinned.insert("h".to_string(), Quantity::mm(40.0));
        pinned.insert("n".to_string(), Quantity::count(6.0));
        pinned.insert("a".to_string(), Quantity::rad(std::f64::consts::PI / 2.0));
        let text = render_wrapper(&m, &pinned);

        let expected = "\
// GENERATED by `datum configure` — do not edit by hand.
// Source fn: part
fn part_configured() -> Solid {
    return part(
        w: 62.5mm,
        h: 40mm,
        n: 6,
        a: 90deg,
    );
}
";
        assert_eq!(text, expected);
        // Go-style: no pub, no import, no second fn main.
        assert!(!text.contains("pub "));
        assert!(!text.contains("import "));
        assert!(!text.contains("fn main"));
    }

    #[test]
    fn wrapper_writes_only_pinned_rows_not_defaults() {
        // PINNED-ONLY (V6): the wrapper writes EXACTLY the pinned set. An unpinned
        // row is ABSENT — no `.or(default)` fallback, no benign-zero arm. (This was
        // the old literal-default fallback test.)
        let p = program_of(HINGEY);
        let m = discover_args(&p, "part").unwrap();
        // Pin only `w`; leave `h`, `n`, `a` unpinned.
        let mut pinned = BTreeMap::new();
        pinned.insert("w".to_string(), Quantity::mm(62.5));
        let text = render_wrapper(&m, &pinned);
        assert!(
            text.contains("        w: 62.5mm,"),
            "the pinned row is present"
        );
        // Unpinned rows are absent — match the indented ARG line, not the header
        // comment `// Source fn: part` (which contains the substring "n: p").
        assert!(
            !text.contains("        h:"),
            "an unpinned row is absent (no default fallback)"
        );
        assert!(!text.contains("        n:"), "an unpinned row is absent");
        assert!(!text.contains("        a:"), "an unpinned row is absent");
        // An empty pin set yields an argument-less call (nothing frozen).
        let empty = render_wrapper(&m, &BTreeMap::new());
        assert!(!empty.contains("        w:"));
        assert!(!empty.contains("        h:"));
    }

    #[test]
    fn wrapper_omits_unpinned_derived_rows_but_keeps_pinned_free_rows() {
        // The pinned-only golden on a hinge-like derived chain: free rows pinned
        // (present), derived rows unpinned (absent, so they follow their formulas).
        let p = program_of(
            r#"
            fn main() { process fdm; emit part(); }
            fn part(
                plate_len:  Length = 60.0mm,
                bp_width:   Length = 25.1mm,
                side_clear: Length = 0.4mm,
                cav_w:      Length = bp_width + side_clear,
            ) -> Solid {
                return box(plate_len, cav_w, 5.0mm);
            }
        "#,
        );
        let m = discover_args(&p, "part").unwrap();
        // Pin the three free rows (as the CLI seeds them); leave cav_w derived.
        let mut pinned = BTreeMap::new();
        pinned.insert("plate_len".to_string(), Quantity::mm(60.0));
        pinned.insert("bp_width".to_string(), Quantity::mm(25.1));
        pinned.insert("side_clear".to_string(), Quantity::mm(0.4));
        let text = render_wrapper(&m, &pinned);
        assert!(text.contains("plate_len: 60mm,"));
        assert!(text.contains("bp_width: 25.1mm,"));
        assert!(text.contains("side_clear: 0.4mm,"));
        assert!(
            !text.contains("cav_w:"),
            "the unpinned derived row is omitted"
        );
    }

    #[test]
    fn parse_generated_wrapper_round_trips_a_pin_subset() {
        // Render with a SUBSET pinned (w, h, n; leave `a` unpinned), then parse it
        // back: same map. All values are exactly representable so the round-trip is
        // bit-exact (the whole point — the wrapper is the sole record of the pins).
        let p = program_of(HINGEY);
        let m = discover_args(&p, "part").unwrap();
        let mut pinned = BTreeMap::new();
        pinned.insert("w".to_string(), Quantity::mm(62.5));
        pinned.insert("h".to_string(), Quantity::mm(40.0));
        pinned.insert("n".to_string(), Quantity::count(6.0));
        let text = render_wrapper(&m, &pinned);
        let back = parse_generated_wrapper(&text, &m).expect("our own wrapper parses back");
        assert_eq!(back, pinned, "the pinned subset round-trips exactly");
    }

    #[test]
    fn parse_generated_wrapper_maps_units_per_row_dimension() {
        // An angle (`deg`) maps back to the row's Angle dimension (≈ π/2 rad); a
        // count to a Count — the per-row unit mapping, not a raw literal.
        let p = program_of(HINGEY);
        let m = discover_args(&p, "part").unwrap();
        let mut pinned = BTreeMap::new();
        pinned.insert("a".to_string(), Quantity::rad(std::f64::consts::PI / 2.0));
        pinned.insert("n".to_string(), Quantity::count(4.0));
        let text = render_wrapper(&m, &pinned);
        let back = parse_generated_wrapper(&text, &m).expect("parses");
        let a = back.get("a").expect("a present");
        assert_eq!(a.dim, Dimension::Angle);
        assert!(crate::units::approx_eq(
            a.value,
            std::f64::consts::PI / 2.0,
            1e-9
        ));
        assert_eq!(back.get("n"), Some(&Quantity::count(4.0)));
    }

    #[test]
    fn parse_generated_wrapper_rejects_a_hand_written_file() {
        let p = program_of(HINGEY);
        let m = discover_args(&p, "part").unwrap();
        // No GENERATED header ⇒ never mistaken for a wrapper (would clobber a user file).
        let hand = "fn part_configured() -> Solid {\n    return part(w: 62.5mm);\n}\n";
        assert_eq!(parse_generated_wrapper(hand, &m), None);
    }

    #[test]
    fn parse_generated_wrapper_rejects_a_wrapper_for_a_different_fn() {
        let p = program_of(HINGEY);
        let m = discover_args(&p, "part").unwrap();
        // Header present, but the wrapper wraps a DIFFERENT function.
        let other = format!(
            "{GENERATED_HEADER} — do not edit by hand.\n\
             fn other_configured() -> Solid {{\n    return other(w: 1.0mm);\n}}\n"
        );
        assert_eq!(parse_generated_wrapper(&other, &m), None);
    }

    #[test]
    fn parse_generated_wrapper_rejects_a_malformed_body() {
        let p = program_of(HINGEY);
        let m = discover_args(&p, "part").unwrap();
        // Right fn name, header present, but the body is not a single part call.
        let two_stmts = format!(
            "{GENERATED_HEADER} — do not edit by hand.\n\
             fn part_configured() -> Solid {{\n    let x: Length = 1.0mm;\n    return part(w: x);\n}}\n"
        );
        assert_eq!(parse_generated_wrapper(&two_stmts, &m), None);
        // A POSITIONAL (unnamed) argument is rejected — the generated form is always named.
        let positional = format!(
            "{GENERATED_HEADER} — do not edit by hand.\n\
             fn part_configured() -> Solid {{\n    return part(62.5mm);\n}}\n"
        );
        assert_eq!(parse_generated_wrapper(&positional, &m), None);
        // An argument naming a param that is not on the model is rejected.
        let unknown = format!(
            "{GENERATED_HEADER} — do not edit by hand.\n\
             fn part_configured() -> Solid {{\n    return part(nope: 1.0mm);\n}}\n"
        );
        assert_eq!(parse_generated_wrapper(&unknown, &m), None);
    }

    /// A part taking one number of EVERY named dimension, with constant defaults.
    const ALL_DIMS: &str = r#"
        fn main() { process fdm; emit part(); }
        fn part(
            w: Length = 10.0mm,
            a: Angle = 30deg,
            n: Count = 3,
            r: Dimensionless = 0.35,
            ar: Area = 6mm * 1mm,
            vol: Volume = 2mm * 3mm * 4mm,
            m: Mass = 0.002 * (9806.65N / standard_gravity()),
            t: Time = 1.5 * sqrt(9806.65mm / standard_gravity()),
            f: Force = 20N,
            s: Stress = 30MPa,
            tq: Torque = 20N * 10mm,
            k: Stiffness = 5N / 1mm,
            rho: Density = 1.24 * (9806.65N / standard_gravity()) / (1000mm * 1000mm * 1000mm),
            kr: RotationalStiffness = 5N * 1mm / 1rad,
        ) -> Solid {
            return box(w, w, w);
        }
    "#;

    #[test]
    fn every_named_dimension_is_tunable_with_a_free_constant_default() {
        let p = program_of(ALL_DIMS);
        let m = discover_args(&p, "part").expect("every named dimension is configurable");
        let dims: Vec<Dimension> = m.rows.iter().map(|r| r.dim).collect();
        assert_eq!(
            dims,
            vec![
                Dimension::Length,
                Dimension::Angle,
                Dimension::Count,
                Dimension::Dimensionless,
                Dimension::Area,
                Dimension::Volume,
                Dimension::Mass,
                Dimension::Time,
                Dimension::Force,
                Dimension::Stress,
                Dimension::Torque,
                Dimension::Stiffness,
                Dimension::Density,
                Dimension::RotationalStiffness,
            ]
        );
        // A name-free constant default (`6mm * 1mm`, the only way to write an Area)
        // is a FREE row — seeded/pinned like a literal, not a live derived formula.
        for row in &m.rows {
            assert!(!row.derived, "`{}` has a constant default: free", row.name);
            assert_eq!(row.formula, None);
            assert!(row.default.is_some(), "`{}` const-evaluates", row.name);
        }
        let row = |n: &str| m.rows.iter().find(|r| r.name == n).unwrap();
        assert_eq!(row("f").default, Some(Quantity::newton(20.0)));
        assert_eq!(row("s").default, Some(Quantity::mpa(30.0)));
        assert_eq!(row("ar").default, Some(Quantity::new(6.0, Dimension::Area)));
        // Exactly 0.002 t: `9806.65N / standard_gravity()` is g₀ / g₀ = 1.0.
        assert_eq!(
            row("m").default,
            Some(Quantity::new(0.002, Dimension::Mass))
        );
        assert_eq!(row("t").default, Some(Quantity::new(1.5, Dimension::Time)));
    }

    #[test]
    fn list_tuple_and_struct_params_stay_non_tunable() {
        for (src, ty) in [
            (
                "fn part(xs: [Length]) -> Solid { return box(1mm, 1mm, 1mm); }",
                "[..]",
            ),
            (
                "fn part(p: (Length, Length)) -> Solid { return box(1mm, 1mm, 1mm); }",
                "(..)",
            ),
            (
                "struct Bore { d: Length }\n\
                 fn part(b: Bore) -> Solid { return box(1mm, 1mm, 1mm); }",
                "Bore",
            ),
            (
                "fn part(b: Bool) -> Solid { return box(1mm, 1mm, 1mm); }",
                "Bool",
            ),
        ] {
            let e = discover_args(&program_of(src), "part").unwrap_err();
            // A struct is tunable only through a constructor default — one it lacks is E0474.
            if ty == "Bore" {
                assert_eq!(e.code(), "E0474", "{src}");
                assert!(
                    matches!(&e, ConfigureError::NoConstructor { ty: t, .. } if t == ty),
                    "{src}: {e:?}"
                );
                assert!(e.message().contains("has no default"), "{}", e.message());
                continue;
            }
            assert_eq!(e.code(), "E0475", "{src}");
            assert!(
                matches!(&e, ConfigureError::NonTunableParam { ty: t, .. } if t == ty),
                "{src}: {e:?}"
            );
            assert!(
                e.message().contains("Force"),
                "the message lists the tunable dimensions"
            );
        }
    }

    /// A probe source whose single param `x: <ty>` defaults to `spelled`.
    fn probe(ty: &str, spelled: &str) -> String {
        format!(
            "fn main() {{ process fdm; emit probe(); }}\n\
             fn probe(x: {ty} = {spelled}) -> Solid {{ return box(1mm, 1mm, 1mm); }}\n"
        )
    }

    #[test]
    fn render_value_type_checks_and_evaluates_back_bit_exactly() {
        // Every named dimension, through the REAL pipeline: the spelling type-checks as
        // the parameter's type, the fueled evaluator yields exactly the value, and the
        // pure const folder (the wrapper re-reader) agrees bit-for-bit.
        let values = [0.0, 1.0, 62.5, -3.25, 0.1 + 0.2, 1e-9 * 7.85, 123456.789];
        for name in Dimension::named_type_names() {
            let dim = Dimension::from_type_name(name).unwrap();
            for v in values {
                let q = Quantity::new(v, dim);
                let spelled = render_value(&q);
                let src = probe(name, &spelled);
                let r = crate::pipeline::compile(&src);
                assert!(
                    r.accepted(),
                    "`{spelled}` ({name}) must type-check: {:?}",
                    r.diagnostics
                );
                let p = program_of(&src);
                let ev = crate::eval::evaluate_for_configure(&p, "probe", &BTreeMap::new());
                let got = ev.resolved_args.get("x").copied().expect("x resolves");
                assert_eq!(
                    got.value.to_bits(),
                    v.to_bits(),
                    "`{spelled}` ({name}) must evaluate to exactly {v}, got {}",
                    got.value
                );
                let expr = match &p[1] {
                    Item::Fn(f) => f.params[0].default.clone().unwrap(),
                    _ => unreachable!(),
                };
                let folded = const_value(&expr, dim).expect("the spelling const-folds");
                assert_eq!(
                    folded.value.to_bits(),
                    v.to_bits(),
                    "`{spelled}` folds exactly"
                );
            }
        }
    }

    #[test]
    fn render_value_spellings_are_readable_and_deterministic() {
        assert_eq!(render_value(&Quantity::newton(20.0)), "20N");
        assert_eq!(render_value(&Quantity::newton(2500.0)), "2500N");
        assert_eq!(render_value(&Quantity::mpa(30.0)), "30MPa");
        assert_eq!(render_value(&Quantity::ratio(0.35)), "0.35");
        assert_eq!(render_value(&Quantity::count(0.35)), "0.35");
        assert_eq!(
            render_value(&Quantity::new(12.5, Dimension::Area)),
            "12.5mm * 1mm"
        );
        assert_eq!(
            render_value(&Quantity::new(2000.0, Dimension::Torque)),
            "2000N * 1mm"
        );
        assert_eq!(
            render_value(&Quantity::new(5.0, Dimension::Stiffness)),
            "5N / 1mm"
        );
        assert_eq!(
            render_value(&Quantity::new(0.002, Dimension::Mass)),
            "0.002 * (9806.65N / standard_gravity())"
        );
        // Angles: the shortest degree literal that converts back EXACTLY.
        assert_eq!(
            render_value(&Quantity::rad(std::f64::consts::PI / 2.0)),
            "90deg"
        );
        let typed = crate::units::quantity_from_literal(12.3, "deg").unwrap();
        assert_eq!(render_value(&typed), "12.3deg");
        // A radian value no short degree literal reaches stays exact in `rad`.
        let r = 1.5707964838745294;
        let spelled = render_value(&Quantity::rad(r));
        let back = crate::units::split_unit(&spelled);
        let q = crate::units::quantity_from_literal(back.0.parse().unwrap(), back.1).unwrap();
        assert_eq!(q.value.to_bits(), r.to_bits(), "{spelled}");
    }

    #[test]
    fn parse_value_reads_every_dimension_in_its_units() {
        let ok = |text: &str, dim: Dimension| parse_value("x", text, dim).expect(text);
        assert_eq!(ok("20N", Dimension::Force), Quantity::newton(20.0));
        assert_eq!(ok("2.5kN", Dimension::Force), Quantity::newton(2500.0));
        assert_eq!(ok("20 N", Dimension::Force), Quantity::newton(20.0));
        assert_eq!(ok("30MPa", Dimension::Stress), Quantity::mpa(30.0));
        assert_eq!(ok("2.1GPa", Dimension::Stress), Quantity::mpa(2100.0));
        assert_eq!(ok("0.35", Dimension::Dimensionless), Quantity::count(0.35));
        assert_eq!(ok("4", Dimension::Count), Quantity::count(4.0));
        assert_eq!(
            ok("12mm²", Dimension::Area),
            Quantity::new(12.0, Dimension::Area)
        );
        assert_eq!(
            ok("12mm^2", Dimension::Area),
            Quantity::new(12.0, Dimension::Area)
        );
        assert_eq!(
            ok("8mm3", Dimension::Volume),
            Quantity::new(8.0, Dimension::Volume)
        );
        assert_eq!(
            ok("2kg", Dimension::Mass),
            Quantity::new(0.002, Dimension::Mass)
        );
        assert_eq!(
            ok("250ms", Dimension::Time),
            Quantity::new(0.25, Dimension::Time)
        );
        assert_eq!(
            ok("1.5N·m", Dimension::Torque),
            Quantity::new(1500.0, Dimension::Torque)
        );
        assert_eq!(
            ok("5N/mm", Dimension::Stiffness),
            Quantity::new(5.0, Dimension::Stiffness)
        );
        // A decimal unit shift is exact in decimal: 7.85 g/cm³ IS the double nearest
        // 7.85e-9 t/mm³ (a float `7.85 / 1e9` is not), and renders back cleanly.
        let rho = ok("7.85g/cm3", Dimension::Density);
        assert_eq!(rho, Quantity::new(7.85e-9, Dimension::Density));
        assert_eq!(
            render_value(&rho),
            "0.00000000785 * (9806.65N / standard_gravity()) / (1mm * 1mm * 1mm)"
        );
        assert_eq!(ok("7850kg/m³", Dimension::Density), rho);
        assert_eq!(
            ok("0.3kg", Dimension::Mass),
            Quantity::new(0.0003, Dimension::Mass)
        );
        assert_eq!(
            ok("1.5e3g", Dimension::Mass),
            Quantity::new(0.0015, Dimension::Mass)
        );
        // The language literal suffixes convert bit-identically to the source literal.
        for (text, num, suffix, dim) in [
            ("12.3deg", 12.3, "deg", Dimension::Angle),
            ("2.5kN", 2.5, "kN", Dimension::Force),
            ("2.1GPa", 2.1, "GPa", Dimension::Stress),
        ] {
            assert_eq!(ok(text, dim), quantity_from_literal(num, suffix).unwrap());
        }
        // Legacy: a bare number is a Length in mm.
        assert_eq!(ok("62.5", Dimension::Length), Quantity::mm(62.5));
    }

    #[test]
    fn parse_value_rejects_a_wrong_unit_with_the_accepted_ones() {
        let e = parse_value("f", "20mm", Dimension::Force).unwrap_err();
        assert_eq!(e, "`f` is a Force — use N or kN (got `mm`)");
        let e = parse_value("s", "30N", Dimension::Stress).unwrap_err();
        assert_eq!(e, "`s` is a Stress — use MPa or GPa (got `N`)");
        let e = parse_value("m", "2", Dimension::Mass).unwrap_err();
        assert_eq!(e, "`m` is a Mass — use kg, g or t (got a bare number)");
        let e = parse_value("a", "1.5", Dimension::Angle).unwrap_err();
        assert_eq!(e, "`a` is an Angle — use deg or rad (got a bare number)");
        let e = parse_value("r", "2mm", Dimension::Dimensionless).unwrap_err();
        assert_eq!(e, "`r` is a Dimensionless — use a bare number (got `mm`)");
        for bad in ["inf", "nan", "-inf", "infN"] {
            let e = parse_value("f", bad, Dimension::Force).unwrap_err();
            assert!(e.contains("not a finite number"), "{bad}: {e}");
        }
        assert!(parse_value("f", "N", Dimension::Force)
            .unwrap_err()
            .contains("not a number"));
        assert!(parse_value("f", "1e308kN", Dimension::Force)
            .unwrap_err()
            .contains("out of range"));
    }

    #[test]
    fn a_force_and_stress_wrapper_type_checks_and_round_trips() {
        let src = r#"
            fn main() { process fdm; emit clamp(); }
            fn clamp(f: Force = 20N, s: Stress = 30MPa, k: Stiffness = 5N / 1mm,
                     m: Mass = 0.001 * (9806.65N / standard_gravity())) -> Solid {
                let defl: Length = f / k;
                return box(defl, 10mm, 10mm);
            }
        "#;
        let m = discover_args(&program_of(src), "clamp").unwrap();
        let mut pinned = BTreeMap::new();
        pinned.insert(
            "f".to_string(),
            parse_value("f", "2.5kN", Dimension::Force).unwrap(),
        );
        pinned.insert(
            "s".to_string(),
            parse_value("s", "45MPa", Dimension::Stress).unwrap(),
        );
        pinned.insert(
            "k".to_string(),
            parse_value("k", "120N/mm", Dimension::Stiffness).unwrap(),
        );
        pinned.insert(
            "m".to_string(),
            parse_value("m", "2kg", Dimension::Mass).unwrap(),
        );
        let text = render_wrapper(&m, &pinned);
        assert!(text.contains("        f: 2500N,\n"), "{text}");
        assert!(text.contains("        s: 45MPa,\n"), "{text}");
        assert!(text.contains("        k: 120N / 1mm,\n"), "{text}");
        assert!(
            text.contains("        m: 0.002 * (9806.65N / standard_gravity()),\n"),
            "{text}"
        );
        // The wrapper compiles as a sibling of the original (one module).
        let r = crate::pipeline::compile(&format!("{src}\n{text}"));
        assert!(r.accepted(), "the wrapper type-checks: {:?}", r.diagnostics);
        // And re-reads to exactly the pins.
        assert_eq!(parse_generated_wrapper(&text, &m), Some(pinned));
    }

    #[test]
    fn parse_generated_wrapper_reads_a_negative_pin() {
        // `-5mm` is a unary minus over a literal — a constant, re-read like a literal.
        let p = program_of(HINGEY);
        let m = discover_args(&p, "part").unwrap();
        let mut pinned = BTreeMap::new();
        pinned.insert("w".to_string(), Quantity::mm(-5.0));
        let text = render_wrapper(&m, &pinned);
        assert_eq!(parse_generated_wrapper(&text, &m), Some(pinned));
        // A wrong-dimension constant is still rejected (never silently re-read).
        let wrong = text.replace("-5mm", "-5N");
        assert_eq!(parse_generated_wrapper(&wrong, &m), None);
    }

    #[test]
    fn display_units_lead_each_table_row() {
        assert_eq!(display_unit(Dimension::Length).spelling, "mm");
        assert_eq!(display_unit(Dimension::Angle).spelling, "deg");
        assert_eq!(display_unit(Dimension::Count).spelling, "");
        assert_eq!(display_unit(Dimension::Force).spelling, "N");
        assert_eq!(display_unit(Dimension::Mass).spelling, "kg");
        assert_eq!(display_unit(Dimension::Density).spelling, "g/cm³");
        // Every named dimension has a unit row; display ∘ canonical is the identity
        // for a unit-scale display unit.
        for name in Dimension::named_type_names() {
            let dim = Dimension::from_type_name(name).unwrap();
            assert!(!value_units(dim).is_empty(), "{name} has units");
        }
        let kg = display_unit(Dimension::Mass);
        assert_eq!(kg.from_canonical(0.002), 2.0);
        assert_eq!(kg.to_canonical(2.0), 0.002);
        // A decimal display unit round-trips its shown digits exactly.
        let gcc = display_unit(Dimension::Density);
        for v in [7.85, 1.24, 2.7, 0.001, 19.3] {
            assert_eq!(gcc.from_canonical(gcc.to_canonical(v)), v);
        }
    }
}

#[cfg(test)]
mod struct_param_tests {
    use super::*;

    fn lowered(src: &str) -> Program {
        let r = crate::pipeline::compile_up_to(src, crate::pipeline::Phase::Parse);
        assert!(!r.has_errors(), "{:#?}", r.diagnostics);
        r.program
    }

    const SRC: &str = "struct Cfg { tb: Length, n: Count, half: Length }\n\
        fn cfg(tb: Length = 3mm, n: Count = 2, half: Length = tb / 2.0) -> Cfg {\n\
            return Cfg { tb: tb, n: n, half: half };\n\
        }\n\
        context c: Cfg = cfg(n: 4);\n\
        fn part(w: Length = 10mm) -> Solid { return box(w, w, c.tb); }\n\
        fn main() { process fdm; emit part(); }\n";

    #[test]
    fn a_context_flattens_into_rows_and_round_trips_through_the_wrapper() {
        let p = lowered(SRC);
        let m = discover_args(&p, "part").expect("model");
        let rows: Vec<(&str, bool, Option<Quantity>)> = m
            .rows
            .iter()
            .map(|r| (r.name.as_str(), r.derived, r.default))
            .collect();
        assert_eq!(
            rows,
            vec![
                ("c.tb", false, Some(Quantity::mm(3.0))),
                ("c.n", false, Some(Quantity::count(4.0))),
                ("c.half", true, Some(Quantity::mm(1.5))),
                ("w", false, Some(Quantity::mm(10.0))),
            ]
        );
        assert_eq!(m.structs[0].param, "c");
        assert!(m.structs[0].context);
        let mut pinned = BTreeMap::new();
        pinned.insert("c.tb".to_string(), Quantity::mm(4.0));
        pinned.insert("c.n".to_string(), Quantity::count(4.0));
        pinned.insert("w".to_string(), Quantity::mm(10.0));
        let text = render_wrapper(&m, &pinned);
        assert!(text.contains("        c: cfg(tb: 4mm, n: 4),\n"), "{text}");
        assert_eq!(parse_generated_wrapper(&text, &m), Some(pinned));
    }

    #[test]
    fn a_text_keeps_its_value_and_is_no_row() {
        let src = "struct Cfg { tb: Length, name: Text, more: Text }\n\
            fn cfg(tb: Length = 3mm, name: Text = \"A\", more: Text = label(name, tb)) -> Cfg {\n\
                return Cfg { tb: tb, name: name, more: more };\n\
            }\n\
            context c: Cfg = cfg(name: \"2\\\" // \\\\\");\n\
            fn part(w: Length = 10mm, t: Text = label(\"w\", w)) -> Solid { return box(w, w, c.tb); }\n\
            fn main() { process fdm; emit part(); }\n";
        let m = discover_args(&lowered(src), "part").expect("model");
        let rows: Vec<&str> = m.rows.iter().map(|r| r.name.as_str()).collect();
        assert_eq!(rows, ["c.tb", "w"]);
        let texts: Vec<(&str, bool)> = m
            .texts
            .iter()
            .map(|t| (t.name.as_str(), t.required))
            .collect();
        assert_eq!(texts, [("c.name", false), ("c.more", false), ("t", false)]);
        assert_eq!(m.missing_text(), None);
        assert!(m.not_settable("t").contains("`t` of `part` is a Text"));
        assert!(m.not_settable("c.name").contains("is a Text"));
        assert!(m.not_settable("x").contains("not a tunable argument"));

        // The one constructor call of the wrapper keeps the text of the default call.
        let pinned = BTreeMap::from([("c.tb".to_string(), Quantity::mm(4.0))]);
        let text = render_wrapper(&m, &pinned);
        assert!(
            text.contains(r#"        c: cfg(tb: 4mm, name: "2\" // \\"),"#),
            "{text}"
        );
        assert_eq!(parse_generated_wrapper(&text, &m), Some(pinned));
        // Another text there is not ours to drop silently.
        let edited = text.replace("name: \"2", "name: \"3");
        assert_eq!(parse_generated_wrapper(&edited, &m), None);
        // Without a pin of the struct there is no call to keep it in.
        assert!(!render_wrapper(&m, &BTreeMap::new()).contains("cfg("));

        for (from, to, missing) in [
            ("t: Text = label(\"w\", w)", "t: Text", "`t` of `part`"),
            ("name: Text = \"A\"", "name: Text", ""),
            (
                "more: Text = label(name, tb)",
                "more: Text",
                "`c.more` of `part`",
            ),
        ] {
            let required = src.replace(from, to);
            assert_ne!(required, src);
            let m = discover_args(&lowered(&required), "part").expect("model");
            let message = m.missing_text().unwrap_or_default();
            assert_eq!(message.is_empty(), missing.is_empty(), "{to}: {message}");
            assert!(message.contains(missing), "{to}: {message}");
        }
    }

    #[test]
    fn a_wrapper_writes_its_import_path_escaped() {
        let mut m = discover_args(&lowered(SRC), "part").expect("model");
        m.import = Some("a \"b\"".to_string());
        let text = render_wrapper(&m, &BTreeMap::new());
        assert!(text.contains(r#"import "a \"b\"";"#), "{text}");
        assert_eq!(parse_generated_wrapper(&text, &m), Some(BTreeMap::new()));
    }

    #[test]
    fn what_cannot_flatten_is_named() {
        let non_const = SRC.replace(
            "context c: Cfg = cfg(n: 4);",
            "context c: Cfg = cfg(n: two());\nfn two() -> Count { return 2; }",
        );
        let e = discover_args(&lowered(&non_const), "part").unwrap_err();
        assert_eq!(e.code(), "E0474");
        assert!(e.message().contains("not a constant"), "{}", e.message());
        let plain = SRC
            .replace("context c: Cfg = cfg(n: 4);", "context c: Length = 3mm;")
            .replace("c.tb", "c");
        let m = discover_args(&lowered(&plain), "part").expect("a number context");
        assert_eq!(m.rows[0].name, "c");
        assert_eq!(m.rows[0].default, Some(Quantity::mm(3.0)));
        assert!(!m.rows[0].derived, "its declared default is a constant");
    }
}
