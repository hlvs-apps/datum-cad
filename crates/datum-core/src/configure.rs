//! `datum configure` support (pure, no OCCT / GUI deps).
//!
//! The non-geometry half of `datum configure`: discover a part function's tunable
//! arguments ([`discover_args`]) for the side configure table, and render a
//! Go-style private-sibling wrapper ([`render_wrapper`]) that pins them into a
//! generated `.datum` file. The GUI (`datum-gui`) and the CLI both consume these;
//! keeping them here makes them unit-testable in `datum-core`.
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
    /// The const-evaluated default value — for BOTH a plain literal default
    /// (`60.0mm`) AND a computed one (`bp_width + side_clear`), when it reduces to
    /// a constant against the already-resolved earlier params. `None` when there is
    /// no default at all (a REQUIRED param) OR the default is not purely
    /// const-evaluable.
    pub default: Option<Quantity>,
    /// Whether the parameter's default is a COMPUTED expression (a formula), not a
    /// plain numeric literal — a DERIVED row the GUI shows live/read-only until the
    /// user pins it. `false` for a literal default or no default at all.
    pub derived: bool,
    /// The pretty-printed default formula, `Some` iff `derived` (`cav_w + 2 *
    /// side_wall`), for the configure-table tooltip. `None` for a literal / no
    /// default.
    pub formula: Option<String>,
}

impl ArgRow {
    /// A REQUIRED parameter — no default expression at all, so the user MUST supply
    /// a value (`--set name=value` or the GUI). Distinct from a derived default that
    /// failed pure const-eval (which has a `formula` and is NOT required).
    pub fn is_required(&self) -> bool {
        !self.derived && self.default.is_none()
    }
}

/// The tunable-argument model of one part function: its name, written return type,
/// and ordered rows. Drives the configure table and the generated wrapper.
#[derive(Clone, Debug, PartialEq)]
pub struct ArgModel {
    /// The function's name as written in its own module (`e90_phone_bin`) — the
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
}

impl ArgModel {
    /// Point the model at a resolved [`ConfigureTarget`]: the wrapper then calls
    /// `target.callee` and carries `target.import`.
    pub fn for_target(mut self, target: &ConfigureTarget) -> Self {
        self.callee = target.callee.clone();
        self.import = target.import.clone();
        self
    }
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
    /// A parameter is not a dimensional (Length/Angle/Count) type the GUI can tune.
    /// The wrapper must pin every argument to a value, so a geometry-typed parameter
    /// (Solid/Profile/Axis/…) makes the function non-configurable.
    NonTunableParam { param: String, ty: String },
}

impl ConfigureError {
    /// The CLI usage E-code for this error (exit 2 — fix the invocation).
    pub fn code(&self) -> &'static str {
        match self {
            ConfigureError::FnNotFound { .. } => "E0473",
            ConfigureError::NonTunableParam { .. } => "E0475",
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
                 only Length/Angle/Count arguments"
            ),
        }
    }
}

/// Map a parameter type to the dimension the configure GUI tunes, if any.
fn tunable_dim(ty: &TypeExpr) -> Option<Dimension> {
    match ty {
        TypeExpr::Named { name, .. } => match name.as_str() {
            "Length" => Some(Dimension::Length),
            "Angle" => Some(Dimension::Angle),
            "Count" => Some(Dimension::Count),
            _ => None,
        },
        _ => None,
    }
}

/// Whether a default expression is a plain numeric literal (`60.0mm`, `4`).
fn is_literal(expr: &Expr) -> bool {
    matches!(expr, Expr::Number { .. } | Expr::Int { .. })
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
fn find_fn<'a>(program: &'a Program, name: &str) -> Option<&'a FnDecl> {
    program.iter().find_map(|item| match item {
        Item::Fn(f) if f.name.node == name => Some(f),
        _ => None,
    })
}

/// The user function `fn main`'s first `emit <call>` target, if it is an unambiguous
/// call to a single user function — the default when `--fn` is omitted.
pub fn default_emit_target(program: &Program) -> Option<String> {
    let main = find_fn(program, "main")?;
    main.body.stmts.iter().find_map(|stmt| match stmt {
        Stmt::Emit { value, .. } => call_callee_name(value),
        _ => None,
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
    // The progressively-resolved default values, in declaration order, so a DERIVED
    // default (`cav_w + 2 * side_wall`) can const-evaluate against its earlier
    // params exactly as the fueled evaluator binds them left-to-right.
    let mut resolved: BTreeMap<String, Quantity> = BTreeMap::new();
    for p in &f.params {
        let dim = tunable_dim(&p.ty).ok_or_else(|| ConfigureError::NonTunableParam {
            param: p.name.node.clone(),
            ty: p.ty.name().to_string(),
        })?;
        let (derived, default, formula) = match &p.default {
            // No default expression at all: a REQUIRED parameter.
            None => (false, None, None),
            Some(expr) if is_literal(expr) => {
                // A plain literal default (the free-driver common case).
                let lit = const_eval_default(expr, &resolved);
                if let Some(q) = lit {
                    resolved.insert(p.name.node.clone(), q);
                }
                (false, lit, None)
            }
            Some(expr) => {
                // A computed (derived) default: const-eval it against the earlier
                // resolved params; keep a pretty formula for the tooltip either way.
                let val = const_eval_default(expr, &resolved);
                if let Some(q) = val {
                    resolved.insert(p.name.node.clone(), q);
                }
                (true, val, Some(format_expr(expr)))
            }
        };
        rows.push(ArgRow {
            name: p.name.node.clone(),
            dim,
            default,
            derived,
            formula,
        });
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
    })
}

/// Render the Go-style private-sibling wrapper `.datum` text for `model`, pinning
/// EXACTLY the arguments present in `pinned` (in declaration order).
///
/// Pinned-only by design: a free row is pinned by the CLI/GUI (its literal default
/// seeds the pin set), so today's all-literal parts keep today's output; a DERIVED
/// row is OMITTED unless the user pinned it, so it keeps following its formula when
/// a driving param is edited later. There is no `.or(default)` fallback and no
/// benign-zero arm — a wrapper never freezes a value the user did not pin.
///
/// The output is a plain private function in the SAME module — no `pub`, no
/// `fn main` (Go-style sibling visibility), and no `import` unless the part lives in
/// an imported module (then exactly the one `import` its `alias::part` call needs).
/// The text is deterministic: arguments in declaration order, formatted via
/// [`crate::ir::format_quantity`].
pub fn render_wrapper(model: &ArgModel, pinned: &BTreeMap<String, Quantity>) -> String {
    // The pinned argument lines, shared between the unit- and value-return forms.
    let mut args = String::new();
    for row in &model.rows {
        if let Some(q) = pinned.get(&row.name) {
            args.push_str(&format!(
                "        {}: {},\n",
                row.name,
                crate::ir::format_quantity(q)
            ));
        }
    }

    let mut s = String::new();
    s.push_str("// GENERATED by `datum configure` — do not edit by hand.\n");
    s.push_str(&format!("// Source fn: {}\n", model.callee));
    // A part in an imported module: the ONE import naming `alias::part` resolves.
    if let Some(path) = &model.import {
        s.push_str(&format!("import \"{path}\";\n"));
    }
    match &model.ret {
        Some(ret) => {
            s.push_str(&format!("fn {}_configured() -> {} {{\n", model.fn_name, ret));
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

/// A numeric-literal argument value mapped to the row's dimension: a `Length`
/// (`40mm`), `Angle` (`90deg`), or `Count` (`6`). Returns `None` for any non-literal
/// expression or a unit that disagrees with the row's dimension (so a hand-edited or
/// mismatched value is never silently accepted).
fn literal_quantity(expr: &Expr, dim: Dimension) -> Option<Quantity> {
    let q = match expr {
        Expr::Number { value, unit, .. } => quantity_from_literal(*value, unit).ok()?,
        Expr::Int { value, .. } => Quantity::count(*value as f64),
        _ => return None,
    };
    if q.dim == dim {
        Some(q)
    } else {
        None
    }
}

/// Parse the pinned name→value map back OUT of one of our generated wrappers, iff
/// `text` matches the deterministic [`render_wrapper`] shape for `model`: the
/// [`GENERATED_HEADER`], no lex/parse errors, and a single `fn <part>_configured()`
/// whose body is exactly one `<part>(name: value, ...)` call with named,
/// numeric-literal arguments naming `model`'s rows.
///
/// Returns `None` for anything that does NOT match — a hand-written file, a wrapper
/// for a different function, or a malformed body — so a user file at `-o` is never
/// mistaken for a wrapper (the caller then refuses to overwrite it). Round-trips
/// [`render_wrapper`]'s output exactly.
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
    // numeric literal.
    let mut pinned = BTreeMap::new();
    for arg in args {
        let name = arg.name.as_ref()?.node.clone();
        let row = model.rows.iter().find(|r| r.name == name)?;
        let q = literal_quantity(&arg.value, row.dim)?;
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
        assert!(parsed.errors.is_empty(), "parse errors: {:?}", parsed.errors);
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
        assert!(crate::units::approx_eq(bd.value, 12.0, 1e-9), "b = 12mm, got {}", bd.value);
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
        let v = m.rows[2].default.expect("inset const-evaluates through tan");
        assert!(crate::units::approx_eq(v.value, 20.0, 1e-9), "20mm·tan45° = 20mm, got {}", v.value);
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
        assert!(crate::units::approx_eq(cd.value, 25.5, 1e-9), "cav_w ≈ 25.5, got {}", cd.value);
        assert!(cav.formula.as_deref().unwrap().contains("bp_width"));
        // The next hop chains off cav_w → 25.5 + 2*2.75 = 31.0.
        let rib = row("rib_width");
        assert!(rib.derived);
        assert!(crate::units::approx_eq(rib.default.unwrap().value, 31.0, 1e-9));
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
        assert!(text.contains("        w: 62.5mm,"), "the pinned row is present");
        // Unpinned rows are absent — match the indented ARG line, not the header
        // comment `// Source fn: part` (which contains the substring "n: p").
        assert!(!text.contains("        h:"), "an unpinned row is absent (no default fallback)");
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
        assert!(!text.contains("cav_w:"), "the unpinned derived row is omitted");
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
}
