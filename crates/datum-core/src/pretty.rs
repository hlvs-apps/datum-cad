//! A precedence-aware printer that renders an [`Expr`] back to source text.
//!
//! Shared by every place that echoes source to the user: a failing `require` /
//! `ensure` / `obligation` predicate in its diagnostic ([`crate::eval`]), and a
//! derived default's formula in the `datum configure` table ([`crate::configure`]).
//! One printer means a message can never disagree with the source about grouping:
//! `(a + b) * 2` prints as `(a + b) * 2`, never as `a + b * 2` (which means
//! something else).
//!
//! Parentheses are emitted ONLY where the parser's precedence/associativity needs
//! them (the levels mirror [`crate::parser`]: comparison < sum < product < unary <
//! postfix; binary operators fold LEFT, so a right operand at the same level keeps
//! its parentheses: `a - (b - c)`). A top-level name an imported module's mangling
//! renamed (`gear#0·hub`) prints as written in its own module (`hub`). Pure and
//! deterministic.

use crate::ast::{BinOp, Expr, UnOp};

/// Binding strength of each printing level (higher binds tighter).
const PREC_CMP: u8 = 1;
const PREC_SUM: u8 = 2;
const PREC_PRODUCT: u8 = 3;
const PREC_UNARY: u8 = 4;
const PREC_POSTFIX: u8 = 5;

/// The precedence level of a binary operator.
fn bin_prec(op: BinOp) -> u8 {
    match op {
        BinOp::Mul | BinOp::Div => PREC_PRODUCT,
        BinOp::Add | BinOp::Sub => PREC_SUM,
        BinOp::Ge | BinOp::Gt | BinOp::Le | BinOp::Lt | BinOp::Eq => PREC_CMP,
    }
}

/// Render `expr` as source text, parenthesized exactly where precedence requires.
pub fn format_expr(expr: &Expr) -> String {
    fmt_prec(expr, 0)
}

/// A numeric literal: an integral value prints without a fraction (`2mm`, not
/// `2.0mm`), others in Rust's shortest round-trip form.
fn number(value: f64, unit: &str) -> String {
    format!("{}{}", crate::ir::trim_float(value), unit)
}

/// Render `expr` in a context that binds with strength `parent`: an expression
/// whose own level is weaker is wrapped in parentheses.
fn fmt_prec(expr: &Expr, parent: u8) -> String {
    let (text, own) = match expr {
        Expr::Number { value, unit, .. } => (number(*value, unit), PREC_POSTFIX),
        Expr::Int { value, .. } => (value.to_string(), PREC_POSTFIX),
        Expr::Str { value, .. } => (crate::string_lit::quote(value), PREC_POSTFIX),
        Expr::Ident { name, .. } => (crate::eval::unmangle_name(name).to_string(), PREC_POSTFIX),
        Expr::Path { module, name, .. } => {
            (format!("{}::{}", module.node, name.node), PREC_POSTFIX)
        }
        Expr::Unary {
            op: UnOp::Neg,
            operand,
            ..
        } => (format!("-{}", fmt_prec(operand, PREC_UNARY)), PREC_UNARY),
        Expr::Binary { op, lhs, rhs, .. } => {
            let p = bin_prec(*op);
            // Left-associative: the left operand may sit at the same level, the right
            // one must bind strictly tighter (else `a - (b - c)` loses its parens).
            (
                format!(
                    "{} {} {}",
                    fmt_prec(lhs, p),
                    op.symbol(),
                    fmt_prec(rhs, p + 1)
                ),
                p,
            )
        }
        Expr::Call { callee, args, .. } => {
            let argv: Vec<String> = args
                .iter()
                .map(|a| match &a.name {
                    Some(n) => format!("{}: {}", n.node, fmt_prec(&a.value, 0)),
                    None => fmt_prec(&a.value, 0),
                })
                .collect();
            (
                format!("{}({})", fmt_prec(callee, PREC_POSTFIX), argv.join(", ")),
                PREC_POSTFIX,
            )
        }
        Expr::Field { base, field, .. } => (
            format!("{}.{}", fmt_prec(base, PREC_POSTFIX), field.node),
            PREC_POSTFIX,
        ),
        Expr::Index { base, index, .. } => (
            format!("{}[{}]", fmt_prec(base, PREC_POSTFIX), fmt_prec(index, 0)),
            PREC_POSTFIX,
        ),
        Expr::StructLit {
            module,
            name,
            fields,
            ..
        } => {
            let fs: Vec<String> = fields
                .iter()
                .map(|f| format!("{}: {}", f.name.node, fmt_prec(&f.value, 0)))
                .collect();
            let body = if fs.is_empty() {
                String::new()
            } else {
                format!(" {} ", fs.join(", "))
            };
            let qualifier = module
                .as_ref()
                .map(|m| format!("{}::", m.node))
                .unwrap_or_default();
            (
                format!(
                    "{qualifier}{}{{{}}}",
                    crate::eval::unmangle_name(&name.node),
                    body
                ),
                PREC_POSTFIX,
            )
        }
        Expr::List { elems, .. } => {
            let parts: Vec<String> = elems.iter().map(|e| fmt_prec(e, 0)).collect();
            (format!("[{}]", parts.join(", ")), PREC_POSTFIX)
        }
        Expr::ListComp {
            elem, var, iter, ..
        } => {
            let it = match iter.as_ref() {
                crate::ast::ForIter::Range { start, end } => {
                    format!("{}..{}", fmt_prec(start, 0), fmt_prec(end, 0))
                }
                crate::ast::ForIter::List(xs) => fmt_prec(xs, 0),
            };
            (
                format!("[{} for {} in {}]", fmt_prec(elem, 0), var.node, it),
                PREC_POSTFIX,
            )
        }
        Expr::Tuple { elems, .. } => {
            let parts: Vec<String> = elems.iter().map(|e| fmt_prec(e, 0)).collect();
            (format!("({})", parts.join(", ")), PREC_POSTFIX)
        }
        Expr::Spread { list, .. } => (format!("..{}", fmt_prec(list, PREC_POSTFIX)), PREC_UNARY),
    };
    if own < parent {
        format!("({text})")
    } else {
        text
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Parse `src` as the predicate of a `require(...)` and print it back.
    fn round(src: &str) -> String {
        let program = format!("fn f() -> Length {{ require({src}); return 1.0mm; }}");
        let parsed = crate::parser::parse_source(&program);
        assert!(
            parsed.errors.is_empty(),
            "parse errors: {:?}",
            parsed.errors
        );
        let crate::ast::Item::Fn(f) = &parsed.program[0] else {
            panic!("expected a fn");
        };
        let crate::ast::Stmt::Expr { expr, .. } = &f.body.stmts[0] else {
            panic!(
                "expected the require call statement, got {:?}",
                f.body.stmts[0]
            );
        };
        let Expr::Call { args, .. } = expr else {
            panic!("expected a call");
        };
        format_expr(&args[0].value)
    }

    #[test]
    fn keeps_the_grouping_parentheses_the_source_needs() {
        assert_eq!(round("(a + b) * 2 <= 5.0mm"), "(a + b) * 2 <= 5mm");
        assert_eq!(
            round("(coil_z + coil_d / 2) * cos(lean) - 1.5mm >= 0.0mm"),
            "(coil_z + coil_d / 2) * cos(lean) - 1.5mm >= 0mm"
        );
    }

    #[test]
    fn drops_parentheses_precedence_already_implies() {
        assert_eq!(round("(a * b) + c >= 1.0mm"), "a * b + c >= 1mm");
        assert_eq!(round("a + (b * c) >= 1.0mm"), "a + b * c >= 1mm");
        assert_eq!(round("(a - b) - c >= 1.0mm"), "a - b - c >= 1mm");
    }

    #[test]
    fn a_right_operand_at_the_same_level_keeps_its_parentheses() {
        assert_eq!(round("a - (b - c) >= 1.0mm"), "a - (b - c) >= 1mm");
        assert_eq!(round("a / (b * c) >= 1.0mm"), "a / (b * c) >= 1mm");
    }

    #[test]
    fn negation_calls_fields_and_named_args_print_like_the_source() {
        assert_eq!(round("-(a + b) <= f(x, n: 2) "), "-(a + b) <= f(x, n: 2)");
        assert_eq!(round("s.d[0] >= -a"), "s.d[0] >= -a");
    }

    #[test]
    fn a_mangled_imported_name_prints_as_written() {
        let e = Expr::Ident {
            name: "lib#0\u{00B7}hub".to_string(),
            span: crate::span::Span::new(0, 0),
        };
        assert_eq!(format_expr(&e), "hub");
    }
}
