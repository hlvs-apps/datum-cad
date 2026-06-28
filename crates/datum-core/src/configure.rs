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
//! original — NO `pub`, NO `import`, NO second `fn main`. Other files in the folder
//! call `<part>_configured()` directly (Go-style package visibility). For sibling
//! visibility to resolve, the original part must live in a clean single-module
//! directory; the CLI compile-checks the result and reports E0476 otherwise.

use crate::ast::{Expr, FnDecl, Item, Program, Stmt, TypeExpr};
use crate::units::{quantity_from_literal, Dimension, Quantity};
use std::collections::BTreeMap;

/// A single tunable argument of a part function (one row of the configure table).
#[derive(Clone, Debug, PartialEq)]
pub struct ArgRow {
    pub name: String,
    pub dim: Dimension,
    /// The default value when the parameter's default is a plain numeric literal
    /// (the common case — every hinge default is `60.0mm` etc.). `None` for no
    /// default, or a computed-expression default this pure step does not evaluate.
    pub default: Option<Quantity>,
}

/// The tunable-argument model of one part function: its name, written return type,
/// and ordered rows. Drives the configure table and the generated wrapper.
#[derive(Clone, Debug, PartialEq)]
pub struct ArgModel {
    pub fn_name: String,
    /// The function's written return type name (e.g. `"Solid"`); `None` for unit.
    pub ret: Option<String>,
    pub rows: Vec<ArgRow>,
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
                "no configurable function `{name}` (pass `--fn <name>`, or ensure \
                 `fn main` emits exactly one user function)"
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

/// Extract a parameter's default value when it is a plain numeric literal.
fn literal_default(expr: &Expr) -> Option<Quantity> {
    match expr {
        Expr::Number { value, unit, .. } => quantity_from_literal(*value, unit).ok(),
        Expr::Int { value, .. } => Some(Quantity::count(*value as f64)),
        _ => None,
    }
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
    for p in &f.params {
        let dim = tunable_dim(&p.ty).ok_or_else(|| ConfigureError::NonTunableParam {
            param: p.name.node.clone(),
            ty: p.ty.name().to_string(),
        })?;
        rows.push(ArgRow {
            name: p.name.node.clone(),
            dim,
            default: p.default.as_ref().and_then(literal_default),
        });
    }

    let ret = match &f.ret {
        Some(TypeExpr::Named { name, .. }) => Some(name.clone()),
        _ => None,
    };
    Ok(ArgModel {
        fn_name: fn_name.to_string(),
        ret,
        rows,
    })
}

/// Render the Go-style private-sibling wrapper `.datum` text for `model`, pinning
/// each argument to `pinned[name]` (falling back to the row's literal default).
///
/// The output is a plain private function in the SAME module — no `pub`, no
/// `import`, no `fn main` (Go-style sibling visibility). The text is deterministic:
/// arguments in declaration order, formatted via [`crate::ir::format_quantity`].
pub fn render_wrapper(model: &ArgModel, pinned: &BTreeMap<String, Quantity>) -> String {
    // The pinned argument lines, shared between the unit- and value-return forms.
    let mut args = String::new();
    for row in &model.rows {
        let q = pinned.get(&row.name).copied().or(row.default);
        let val = match q {
            Some(q) => crate::ir::format_quantity(&q),
            // The GUI always supplies a value; a literal-less default falls back to
            // a benign zero so the file still parses (and the user sees it explicitly).
            None => match row.dim {
                Dimension::Length => "0mm".to_string(),
                Dimension::Angle => "0deg".to_string(),
                Dimension::Count | Dimension::Dimensionless => "0".to_string(),
            },
        };
        args.push_str(&format!("        {}: {},\n", row.name, val));
    }

    let mut s = String::new();
    s.push_str("// GENERATED by `datum configure` — do not edit by hand.\n");
    s.push_str(&format!("// Source fn: {}\n", model.fn_name));
    match &model.ret {
        Some(ret) => {
            s.push_str(&format!("fn {}_configured() -> {} {{\n", model.fn_name, ret));
            s.push_str(&format!("    return {}(\n", model.fn_name));
            s.push_str(&args);
            s.push_str("    );\n}\n");
        }
        None => {
            s.push_str(&format!("fn {}_configured() {{\n", model.fn_name));
            s.push_str(&format!("    {}(\n", model.fn_name));
            s.push_str(&args);
            s.push_str("    );\n}\n");
        }
    }
    s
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
        assert_eq!(m.rows[2].dim, Dimension::Count);
        assert_eq!(m.rows[2].default, Some(Quantity::count(4.0)));
        assert_eq!(m.rows[3].dim, Dimension::Angle);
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
    fn wrapper_falls_back_to_defaults_when_unpinned() {
        let p = program_of(HINGEY);
        let m = discover_args(&p, "part").unwrap();
        let text = render_wrapper(&m, &BTreeMap::new());
        assert!(text.contains("w: 60mm,"));
        assert!(text.contains("h: 40mm,"));
    }
}
