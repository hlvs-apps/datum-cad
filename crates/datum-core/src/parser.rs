//! The parser: `Vec<Spanned<Token>>` -> `Program` (AST) plus parse-error
//! diagnostics. Built on `chumsky` 0.9.
//!
//! The parser consumes the token stream produced by [`crate::lexer`]. It feeds
//! chumsky a `Stream` of `(Token, Span)` pairs so every produced AST node can
//! be tagged with its exact source span. Parse errors are converted into
//! localized [`Diagnostic`]s — the parser NEVER panics on malformed input.
//!
//! Grammar (v2), informally:
//! ```text
//! program   := item*
//! item      := import | struct | fn
//! import    := 'import' string ';'
//! struct    := 'pub'? 'struct' ident '{' struct_fields '}'
//! fn        := 'pub'? 'fn' ident '(' fn_params ')' ('->' type)? block
//! fn_param  := ident ':' type ('=' expr)?
//! block     := '{' stmt* '}'
//! stmt      := let | return | process | emit | assign | expr ';'
//! let       := 'let' ident (':' type)? '=' expr ';'
//! return    := 'return' expr ';'
//! process   := 'process' ident ';'
//! emit      := 'emit' expr ';'
//! assign    := postfix '=' expr ';'        (e.g. part.process = cnc_mill;)
//! expr      := comparison
//! comparison:= sum (('>='|'>'|'<='|'<'|'==') sum)*
//! sum       := product (('+'|'-') product)*
//! product   := unary (('*'|'/') unary)*
//! unary     := '-' unary | postfix
//! postfix   := atom ('.' ident | '(' args ')')*
//! arg       := (ident ':')? expr           (named or positional)
//! atom      := number | int | struct_lit | path | ident | '(' expr ')'
//! path      := ident '::' ident
//! type      := ident
//! ```

// chumsky's `filter_map` closures must return `Result<O, Simple<Token>>`, and
// chumsky's `Simple` error is a large enum we do not control. Boxing it is not
// possible through the public `filter_map` contract, so we allow the
// `result_large_err` lint locally — this is an upstream API shape, not a defect
// in our error handling.
#![allow(clippy::result_large_err)]

use crate::ast::*;
use crate::diag::Diagnostic;
use crate::span::{Span, Spanned};
use crate::token::Token;
use chumsky::prelude::*;
use chumsky::Stream;

/// The result of parsing: the AST (best-effort even on error) and any errors.
pub struct ParseResult {
    pub program: Program,
    pub errors: Vec<Diagnostic>,
}

/// Parse a token stream into a [`Program`].
///
/// `source_len` is the length of the original source in bytes; chumsky needs an
/// "end of input" span and we point it just past the last byte.
pub fn parse(tokens: Vec<Spanned<Token>>, source_len: usize) -> ParseResult {
    // chumsky 0.9 consumes an iterator of (Token, Span) where Span is its
    // `chumsky::Span`. We use std `Range<usize>` as the span type and convert
    // our `Span` to/from it.
    let eoi: std::ops::Range<usize> = source_len..source_len;
    let stream = Stream::from_iter(
        eoi,
        tokens
            .into_iter()
            .map(|t| (t.node, std::ops::Range::<usize>::from(t.span))),
    );

    let (program, errs) = program_parser().parse_recovery(stream);

    let errors = errs.into_iter().map(convert_error).collect();
    ParseResult {
        program: program.unwrap_or_default(),
        errors,
    }
}

/// Convenience: lex + parse in one call, returning the AST and ALL diagnostics
/// (lex errors first, then parse errors). Used by the pipeline and tests.
pub fn parse_source(source: &str) -> ParseResult {
    let lexed = crate::lexer::lex(source);
    let mut result = parse(lexed.tokens, source.len());
    // Prepend lex errors so they surface alongside parse errors.
    let mut all = lexed.errors;
    all.append(&mut result.errors);
    ParseResult {
        program: result.program,
        errors: all,
    }
}

/// The chumsky error type we use: a `Simple` error over `Token`s with std
/// `Range<usize>` spans.
type PErr = Simple<Token, std::ops::Range<usize>>;

/// Convert a chumsky `Simple` parse error into our [`Diagnostic`].
fn convert_error(err: PErr) -> Diagnostic {
    let span: Span = err.span().into();
    let found = err
        .found()
        .map(|t| t.describe().to_string())
        .unwrap_or_else(|| "end of input".to_string());

    let expected: Vec<String> = err
        .expected()
        .filter_map(|opt| opt.as_ref().map(|t| t.describe().to_string()))
        .collect();

    let message = if expected.is_empty() {
        format!("unexpected {}", found)
    } else {
        // Deterministic ordering of the expected set.
        let mut exp = expected;
        exp.sort();
        exp.dedup();
        format!("expected {}, found {}", exp.join(" or "), found)
    };

    Diagnostic::error(message, span).with_code("E0002")
}

// ---- small token-matching helpers ----

/// Match an identifier token, yielding its (text, span).
fn ident() -> impl Parser<Token, Spanned<String>, Error = PErr> + Clone {
    filter_map(|span: std::ops::Range<usize>, tok| match tok {
        Token::Ident(name) => Ok(Spanned::new(name, span.into())),
        other => Err(Simple::expected_input_found(
            span,
            std::iter::once(Some(Token::Ident(String::new()))),
            Some(other),
        )),
    })
}

/// Match a FIELD name after `.`: an identifier, or the `process` soft keyword.
///
/// `process` is a statement keyword (`process fdm;`) but is ALSO the per-part
/// field name in `part.process = cnc_mill;`. In field-access position (after a
/// `.`) it is therefore accepted as a plain field name. No other keyword is a
/// valid field name in v2.
fn field_name() -> impl Parser<Token, Spanned<String>, Error = PErr> + Clone {
    filter_map(|span: std::ops::Range<usize>, tok| match tok {
        Token::Ident(name) => Ok(Spanned::new(name, span.into())),
        Token::Process => Ok(Spanned::new("process".to_string(), span.into())),
        other => Err(Simple::expected_input_found(
            span,
            std::iter::once(Some(Token::Ident(String::new()))),
            Some(other),
        )),
    })
}

/// Match a string-literal token, yielding its (text, span). The text has the
/// surrounding quotes already stripped by the lexer.
fn string_lit() -> impl Parser<Token, Spanned<String>, Error = PErr> + Clone {
    filter_map(|span: std::ops::Range<usize>, tok| match tok {
        Token::Str(s) => Ok(Spanned::new(s, span.into())),
        other => Err(Simple::expected_input_found(
            span,
            std::iter::once(Some(Token::Str(String::new()))),
            Some(other),
        )),
    })
}

/// Derive a module alias from an import path: the last path segment, with any
/// `.datum` suffix stripped. `"gears/drivetrain"` -> `drivetrain`. An empty or
/// pathological path yields the whole (trimmed) string, so the alias is always
/// non-empty when the path is; resolution-stage errors are the loader's job.
fn module_alias(path: &str) -> String {
    let trimmed = path.trim_end_matches('/');
    let last = trimmed.rsplit('/').next().unwrap_or(trimmed);
    last.strip_suffix(".datum").unwrap_or(last).to_string()
}

/// The full program parser: a sequence of items until end of input.
fn program_parser() -> impl Parser<Token, Program, Error = PErr> {
    item_parser().repeated().then_ignore(end())
}

/// Parse one top-level item.
fn item_parser() -> impl Parser<Token, Item, Error = PErr> + Clone {
    let type_expr = type_parser();

    // import "relative/path";
    let import = just(Token::Import)
        .ignore_then(string_lit())
        .then_ignore(just(Token::Semi))
        .map_with_span(|path, span: std::ops::Range<usize>| {
            let module = module_alias(&path.node);
            Item::Import(ImportDecl {
                path,
                module,
                span: span.into(),
            })
        });

    // pub? struct Name { field: Type, ... }
    let struct_field = ident()
        .then_ignore(just(Token::Colon))
        .then(type_expr.clone())
        .map_with_span(|(name, ty), span: std::ops::Range<usize>| StructField {
            name,
            ty,
            span: span.into(),
        });
    let struct_decl = just(Token::Pub)
        .or_not()
        .then_ignore(just(Token::Struct))
        .then(ident())
        .then(
            struct_field
                .separated_by(just(Token::Comma))
                .allow_trailing()
                .delimited_by(just(Token::LBrace), just(Token::RBrace)),
        )
        .map_with_span(|((pub_kw, name), fields), span: std::ops::Range<usize>| {
            Item::Struct(StructDecl {
                vis: visibility(pub_kw.is_some()),
                name,
                fields,
                span: span.into(),
            })
        });

    // pub? fn name(params) -> Ret { body }
    //
    // A parameter is `name: Type` with an OPTIONAL `= default` value.
    let fn_param = ident()
        .then_ignore(just(Token::Colon))
        .then(type_expr.clone())
        .then(just(Token::Eq).ignore_then(expr_parser()).or_not())
        .map_with_span(
            |((name, ty), default), span: std::ops::Range<usize>| FnParam {
                name,
                ty,
                default,
                span: span.into(),
            },
        );
    let fn_decl = just(Token::Pub)
        .or_not()
        .then_ignore(just(Token::Fn))
        .then(ident())
        .then(
            fn_param
                .separated_by(just(Token::Comma))
                .allow_trailing()
                .delimited_by(just(Token::LParen), just(Token::RParen)),
        )
        .then(just(Token::Arrow).ignore_then(type_expr.clone()).or_not())
        .then(block_parser())
        .map_with_span(
            |((((pub_kw, name), params), ret), body), span: std::ops::Range<usize>| {
                Item::Fn(FnDecl {
                    vis: visibility(pub_kw.is_some()),
                    name,
                    params,
                    ret,
                    body,
                    span: span.into(),
                })
            },
        );

    choice((import, struct_decl, fn_decl))
}

/// Map a `pub`-present flag to a [`Visibility`].
fn visibility(is_pub: bool) -> Visibility {
    if is_pub {
        Visibility::Public
    } else {
        Visibility::Private
    }
}

/// Parse a `{ stmt* }` block.
fn block_parser() -> impl Parser<Token, Block, Error = PErr> + Clone {
    stmt_parser()
        .repeated()
        .delimited_by(just(Token::LBrace), just(Token::RBrace))
        .map_with_span(|stmts, span: std::ops::Range<usize>| Block {
            stmts,
            span: span.into(),
        })
}

/// Parse one statement.
fn stmt_parser() -> impl Parser<Token, Stmt, Error = PErr> + Clone {
    let let_stmt = just(Token::Let)
        .ignore_then(ident())
        .then(just(Token::Colon).ignore_then(type_parser()).or_not())
        .then_ignore(just(Token::Eq))
        .then(expr_parser())
        .then_ignore(just(Token::Semi))
        .map_with_span(
            |((name, ty), value), span: std::ops::Range<usize>| Stmt::Let {
                name,
                ty,
                value,
                span: span.into(),
            },
        );

    let return_stmt = just(Token::Return)
        .ignore_then(expr_parser())
        .then_ignore(just(Token::Semi))
        .map_with_span(|value, span: std::ops::Range<usize>| Stmt::Return {
            value,
            span: span.into(),
        });

    // process <ident>;  — sets the default build process (in `main`).
    let process_stmt = just(Token::Process)
        .ignore_then(ident())
        .then_ignore(just(Token::Semi))
        .map_with_span(|process, span: std::ops::Range<usize>| Stmt::Process {
            process,
            span: span.into(),
        });

    // emit <expr>;  — declares a build deliverable (in `main`).
    let emit_stmt = just(Token::Emit)
        .ignore_then(expr_parser())
        .then_ignore(just(Token::Semi))
        .map_with_span(|value, span: std::ops::Range<usize>| Stmt::Emit {
            value,
            span: span.into(),
        });

    // An assignment OR a bare expression statement. Both begin with an
    // expression; we parse the expression then look for an optional `= rhs`.
    // `part.process = cnc_mill;` becomes a Stmt::Assign; `require(...);` (no
    // `=`) stays a Stmt::Expr. This keeps `=` out of the expression grammar
    // (assignment is a statement, not an expression).
    let expr_or_assign = expr_parser()
        .then(just(Token::Eq).ignore_then(expr_parser()).or_not())
        .then_ignore(just(Token::Semi))
        .map_with_span(|(lhs, rhs), span: std::ops::Range<usize>| match rhs {
            Some(value) => Stmt::Assign {
                target: lhs,
                value,
                span: span.into(),
            },
            None => Stmt::Expr {
                expr: lhs,
                span: span.into(),
            },
        });

    choice((
        let_stmt,
        return_stmt,
        process_stmt,
        emit_stmt,
        expr_or_assign,
    ))
}

/// Parse a type annotation. In v2 (as in M0) every type is a single named
/// identifier.
fn type_parser() -> impl Parser<Token, TypeExpr, Error = PErr> + Clone {
    ident().map(|s| TypeExpr::Named {
        name: s.node,
        span: s.span,
    })
}

/// The expression parser, with precedence climbing:
/// comparison < sum < product < unary < postfix < atom.
fn expr_parser() -> impl Parser<Token, Expr, Error = PErr> + Clone {
    recursive(|expr| {
        // atom: number | int | struct-literal | path | ident | ( expr )
        let number = filter_map(|span: std::ops::Range<usize>, tok| match tok {
            Token::Number(text) => {
                let (num, unit) = crate::units::split_unit(&text);
                // An out-of-range magnitude has already been reported by the
                // lexer (which emits a localized "out of range" diagnostic and
                // keeps the token so parsing still structures the program). Here
                // we substitute `0.0` for the non-finite parse so the AST stays
                // well-formed; the lex error makes the program rejected anyway.
                let value = match num.parse::<f64>() {
                    Ok(v) if v.is_finite() => v,
                    _ => 0.0,
                };
                Ok(Expr::Number {
                    value,
                    unit: unit.to_string(),
                    span: span.into(),
                })
            }
            other => Err(Simple::expected_input_found(
                span,
                std::iter::empty(),
                Some(other),
            )),
        });

        let int = filter_map(|span: std::ops::Range<usize>, tok| match tok {
            Token::Int(text) => {
                // An i64 overflow has already been reported by the lexer; we
                // substitute `0` here so the AST stays well-formed (the lex error
                // rejects the program regardless).
                let value = text.parse::<i64>().unwrap_or(0);
                Ok(Expr::Int {
                    value,
                    span: span.into(),
                })
            }
            other => Err(Simple::expected_input_found(
                span,
                std::iter::empty(),
                Some(other),
            )),
        });

        // struct literal: Name { field: expr, ... }
        let struct_field = ident()
            .then_ignore(just(Token::Colon))
            .then(expr.clone())
            .map_with_span(|(name, value), span: std::ops::Range<usize>| FieldInit {
                name,
                value,
                span: span.into(),
            });
        let struct_lit = ident()
            .then(
                struct_field
                    .separated_by(just(Token::Comma))
                    .allow_trailing()
                    .delimited_by(just(Token::LBrace), just(Token::RBrace)),
            )
            .map_with_span(
                |(name, fields), span: std::ops::Range<usize>| Expr::StructLit {
                    name,
                    fields,
                    span: span.into(),
                },
            );

        // qualified path: module::name  (an imported `pub` item).
        let path = ident()
            .then_ignore(just(Token::ColonColon))
            .then(ident())
            .map_with_span(|(module, name), span: std::ops::Range<usize>| Expr::Path {
                module,
                name,
                span: span.into(),
            });

        let ident_expr = ident().map(|s| Expr::Ident {
            name: s.node,
            span: s.span,
        });

        let parenthesized = expr
            .clone()
            .delimited_by(just(Token::LParen), just(Token::RParen));

        // Ordering matters (all four start with an ident): a path (`a::b`) must
        // be tried before a struct literal (`a { ... }`), which must be tried
        // before a bare ident. `number`/`int`/parenthesized are unambiguous.
        let atom = choice((number, int, parenthesized, path, struct_lit, ident_expr));

        // An argument: optional `name:` prefix, then a value. A NAMED argument is
        // `ident ':' expr`; a positional argument is just `expr`. We only treat a
        // leading `ident ':'` as a name (not, e.g., a struct literal `Name { }`,
        // which has no `:` immediately after the ident at this level).
        let named_arg = ident()
            .then_ignore(just(Token::Colon))
            .then(expr.clone())
            .map_with_span(|(name, value), span: std::ops::Range<usize>| Arg {
                name: Some(name),
                value,
                span: span.into(),
            });
        let positional_arg = expr.clone().map(Arg::positional);
        // `named_arg` must be tried first: a positional arg could begin with an
        // ident, so we commit to the named form only when `ident :` is present.
        let arg = choice((named_arg, positional_arg));

        // postfix: atom ( '.' ident | '(' args ')' )*
        enum Postfix {
            Field(Spanned<String>),
            Call(Vec<Arg>, Span),
        }
        let field_access = just(Token::Dot).ignore_then(field_name()).map(Postfix::Field);
        let call_args = arg
            .separated_by(just(Token::Comma))
            .allow_trailing()
            .delimited_by(just(Token::LParen), just(Token::RParen))
            .map_with_span(|args, span: std::ops::Range<usize>| Postfix::Call(args, span.into()));
        let postfix = atom
            .then(choice((field_access, call_args)).repeated())
            .foldl(|base: Expr, pf: Postfix| match pf {
                Postfix::Field(field) => {
                    let span = base.span().merge(field.span);
                    Expr::Field {
                        base: Box::new(base),
                        field,
                        span,
                    }
                }
                Postfix::Call(args, call_span) => {
                    let span = base.span().merge(call_span);
                    Expr::Call {
                        callee: Box::new(base),
                        args,
                        span,
                    }
                }
            });

        // unary: '-'* postfix  (prefix negation, right-associative)
        //
        // Instead of a nested `recursive` (which chumsky cannot infer the error
        // type for inside the outer `recursive`), collect leading `-` spans and
        // fold them onto the postfix expression right-to-left.
        let neg_span =
            just(Token::Minus).map_with_span(|_, span: std::ops::Range<usize>| Span::from(span));
        let unary = neg_span
            .repeated()
            .then(postfix)
            .foldr(|minus_span: Span, operand: Expr| {
                let span = minus_span.merge(operand.span());
                Expr::Unary {
                    op: UnOp::Neg,
                    operand: Box::new(operand),
                    span,
                }
            });

        // product: unary ( ('*' | '/') unary )*
        let product = unary
            .clone()
            .then(
                choice((
                    just(Token::Star).to(BinOp::Mul),
                    just(Token::Slash).to(BinOp::Div),
                ))
                .then(unary)
                .repeated(),
            )
            .foldl(|lhs: Expr, (op, rhs): (BinOp, Expr)| {
                let span = lhs.span().merge(rhs.span());
                Expr::Binary {
                    op,
                    lhs: Box::new(lhs),
                    rhs: Box::new(rhs),
                    span,
                }
            });

        // sum: product ( ('+' | '-') product )*
        let sum = product
            .clone()
            .then(
                choice((
                    just(Token::Plus).to(BinOp::Add),
                    just(Token::Minus).to(BinOp::Sub),
                ))
                .then(product)
                .repeated(),
            )
            .foldl(|lhs: Expr, (op, rhs): (BinOp, Expr)| {
                let span = lhs.span().merge(rhs.span());
                Expr::Binary {
                    op,
                    lhs: Box::new(lhs),
                    rhs: Box::new(rhs),
                    span,
                }
            });

        // comparison: sum ( ('>=' | '>' | '<=' | '<' | '==') sum )*
        // Non-associative in spirit, but we fold left to keep the grammar total.
        sum.clone()
            .then(
                choice((
                    just(Token::Ge).to(BinOp::Ge),
                    just(Token::Gt).to(BinOp::Gt),
                    just(Token::Le).to(BinOp::Le),
                    just(Token::Lt).to(BinOp::Lt),
                    just(Token::EqEq).to(BinOp::Eq),
                ))
                .then(sum)
                .repeated(),
            )
            .foldl(|lhs: Expr, (op, rhs): (BinOp, Expr)| {
                let span = lhs.span().merge(rhs.span());
                Expr::Binary {
                    op,
                    lhs: Box::new(lhs),
                    rhs: Box::new(rhs),
                    span,
                }
            })
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn parse_ok(src: &str) -> Program {
        let res = parse_source(src);
        assert!(
            res.errors.is_empty(),
            "unexpected parse errors: {:?}",
            res.errors
        );
        res.program
    }

    #[test]
    fn parses_import_decl() {
        let prog = parse_ok(r#"import "gears/drivetrain";"#);
        assert_eq!(prog.len(), 1);
        match &prog[0] {
            Item::Import(d) => {
                assert_eq!(d.path.node, "gears/drivetrain");
                // The alias is the last path segment.
                assert_eq!(d.module, "drivetrain");
            }
            other => panic!("expected Import, got {:?}", other),
        }
    }

    #[test]
    fn import_alias_strips_datum_suffix() {
        let prog = parse_ok(r#"import "lib/parts.datum";"#);
        match &prog[0] {
            Item::Import(d) => assert_eq!(d.module, "parts"),
            other => panic!("expected Import, got {:?}", other),
        }
    }

    #[test]
    fn parses_pub_struct_decl() {
        let prog = parse_ok("pub struct Bore { d: Length, fit: FitClass }");
        match &prog[0] {
            Item::Struct(s) => {
                assert_eq!(s.vis, Visibility::Public);
                assert_eq!(s.name.node, "Bore");
                assert_eq!(s.fields.len(), 2);
                assert_eq!(s.fields[0].name.node, "d");
                assert_eq!(s.fields[0].ty.name(), "Length");
                assert_eq!(s.fields[1].name.node, "fit");
            }
            other => panic!("expected Struct, got {:?}", other),
        }
    }

    #[test]
    fn struct_without_pub_is_private() {
        let prog = parse_ok("struct GearMesh { module: Length, pa: Angle, teeth: Count }");
        match &prog[0] {
            Item::Struct(s) => assert_eq!(s.vis, Visibility::Private),
            other => panic!("expected Struct, got {:?}", other),
        }
    }

    #[test]
    fn parses_main_with_process_and_emit() {
        let src = r#"
            fn main() {
                process fdm;
                emit gear_pair(module: 2.0mm, z1: 17, z2: 31);
            }
        "#;
        let prog = parse_ok(src);
        match &prog[0] {
            Item::Fn(f) => {
                assert!(f.is_main());
                assert_eq!(f.vis, Visibility::Private);
                assert_eq!(f.body.stmts.len(), 2);

                // stmt 0: process fdm;
                match &f.body.stmts[0] {
                    Stmt::Process { process, .. } => assert_eq!(process.node, "fdm"),
                    other => panic!("expected Process stmt, got {:?}", other),
                }

                // stmt 1: emit gear_pair(module: 2.0mm, z1: 17, z2: 31);
                match &f.body.stmts[1] {
                    Stmt::Emit { value, .. } => match value {
                        Expr::Call { callee, args, .. } => {
                            match callee.as_ref() {
                                Expr::Ident { name, .. } => assert_eq!(name, "gear_pair"),
                                other => panic!("expected ident callee, got {:?}", other),
                            }
                            assert_eq!(args.len(), 3);
                            // All three args are named.
                            assert!(args.iter().all(|a| a.is_named()));
                            assert_eq!(args[0].name.as_ref().unwrap().node, "module");
                            assert_eq!(args[1].name.as_ref().unwrap().node, "z1");
                        }
                        other => panic!("expected Call in emit, got {:?}", other),
                    },
                    other => panic!("expected Emit stmt, got {:?}", other),
                }
            }
            other => panic!("expected Fn, got {:?}", other),
        }
    }

    #[test]
    fn parses_pub_fn_with_default_param() {
        // `pa: Angle = 20deg` carries a default; `teeth: Count` does not.
        let src = r#"
            pub fn gear(module: Length, teeth: Count, pa: Angle = 20deg, bore: Length = 8.0mm) -> Solid {
                require(teeth >= 8);
                return body;
            }
        "#;
        let prog = parse_ok(src);
        match &prog[0] {
            Item::Fn(f) => {
                assert_eq!(f.vis, Visibility::Public);
                assert_eq!(f.name.node, "gear");
                assert_eq!(f.params.len(), 4);
                assert!(!f.params[0].has_default()); // module
                assert!(!f.params[1].has_default()); // teeth
                assert!(f.params[2].has_default()); // pa = 20deg
                assert!(f.params[3].has_default()); // bore = 8.0mm
                // The pa default is 20deg.
                match f.params[2].default.as_ref().unwrap() {
                    Expr::Number { value, unit, .. } => {
                        assert_eq!(*value, 20.0);
                        assert_eq!(unit, "deg");
                    }
                    other => panic!("expected Number default, got {:?}", other),
                }
                assert_eq!(f.ret.as_ref().unwrap().name(), "Solid");
            }
            other => panic!("expected Fn, got {:?}", other),
        }
    }

    #[test]
    fn parses_positional_call_args() {
        // gear(module, z1, pa, 8.0mm)  — all positional.
        let prog = parse_ok("fn f() { let g = gear(module, z1, pa, 8.0mm); }");
        match &prog[0] {
            Item::Fn(f) => match &f.body.stmts[0] {
                Stmt::Let { value, .. } => match value {
                    Expr::Call { args, .. } => {
                        assert_eq!(args.len(), 4);
                        assert!(args.iter().all(|a| !a.is_named()));
                    }
                    other => panic!("expected Call, got {:?}", other),
                },
                other => panic!("expected Let, got {:?}", other),
            },
            other => panic!("expected Fn, got {:?}", other),
        }
    }

    #[test]
    fn parses_named_call_args_reordered() {
        // Named args may appear in any order.
        let prog = parse_ok("fn f() { let g = gear(teeth: 17, module: 2.0mm); }");
        match &prog[0] {
            Item::Fn(f) => match &f.body.stmts[0] {
                Stmt::Let { value, .. } => match value {
                    Expr::Call { args, .. } => {
                        assert_eq!(args.len(), 2);
                        assert_eq!(args[0].name.as_ref().unwrap().node, "teeth");
                        assert_eq!(args[1].name.as_ref().unwrap().node, "module");
                    }
                    other => panic!("expected Call, got {:?}", other),
                },
                other => panic!("expected Let, got {:?}", other),
            },
            other => panic!("expected Fn, got {:?}", other),
        }
    }

    #[test]
    fn parses_path_access_in_call() {
        // drivetrain::gear(2.0mm) — a qualified call into an imported module.
        let prog = parse_ok("fn f() { let g = drivetrain::gear(2.0mm); }");
        match &prog[0] {
            Item::Fn(f) => match &f.body.stmts[0] {
                Stmt::Let { value, .. } => match value {
                    Expr::Call { callee, args, .. } => {
                        match callee.as_ref() {
                            Expr::Path { module, name, .. } => {
                                assert_eq!(module.node, "drivetrain");
                                assert_eq!(name.node, "gear");
                            }
                            other => panic!("expected Path callee, got {:?}", other),
                        }
                        assert_eq!(args.len(), 1);
                    }
                    other => panic!("expected Call, got {:?}", other),
                },
                other => panic!("expected Let, got {:?}", other),
            },
            other => panic!("expected Fn, got {:?}", other),
        }
    }

    #[test]
    fn process_is_usable_as_a_field_name() {
        // `process` is a statement keyword AND the per-part field name. Reading it
        // (`part.process`) and assigning it (`part.process = cnc_mill;`) must both
        // parse. Here we read it on the RHS of a let.
        let prog = parse_ok("fn f() { let p = part.process; }");
        match &prog[0] {
            Item::Fn(f) => match &f.body.stmts[0] {
                Stmt::Let { value, .. } => match value {
                    Expr::Field { field, .. } => assert_eq!(field.node, "process"),
                    other => panic!("expected Field, got {:?}", other),
                },
                other => panic!("expected Let, got {:?}", other),
            },
            other => panic!("expected Fn, got {:?}", other),
        }
    }

    #[test]
    fn parses_main_with_per_part_process_and_multiple_emits() {
        // A realistic `main`: a default process, a part whose process is overridden,
        // and two deliverables. Exercises Process + Assign + Emit together.
        let src = r#"
            fn main() {
                process fdm;
                let body = bracket();
                body.process = cnc_mill;
                emit body;
                emit bushing(outer_d: 20.0mm);
            }
        "#;
        let prog = parse_ok(src);
        let stmts = match &prog[0] {
            Item::Fn(f) => {
                assert!(f.is_main());
                &f.body.stmts
            }
            other => panic!("expected Fn, got {:?}", other),
        };
        assert_eq!(stmts.len(), 5);
        assert!(matches!(stmts[0], Stmt::Process { .. }));
        assert!(matches!(stmts[1], Stmt::Let { .. }));
        // body.process = cnc_mill;
        match &stmts[2] {
            Stmt::Assign { target, value, .. } => {
                match target {
                    Expr::Field { field, .. } => assert_eq!(field.node, "process"),
                    other => panic!("expected Field target, got {:?}", other),
                }
                match value {
                    Expr::Ident { name, .. } => assert_eq!(name, "cnc_mill"),
                    other => panic!("expected ident value, got {:?}", other),
                }
            }
            other => panic!("expected Assign, got {:?}", other),
        }
        assert!(matches!(stmts[3], Stmt::Emit { .. }));
        assert!(matches!(stmts[4], Stmt::Emit { .. }));
    }

    #[test]
    fn parses_part_process_assignment() {
        // part.process = cnc_mill;  — a per-part process override.
        let prog = parse_ok("fn f() { part.process = cnc_mill; }");
        match &prog[0] {
            Item::Fn(f) => match &f.body.stmts[0] {
                Stmt::Assign { target, value, .. } => {
                    // target is `part.process` (a field access).
                    match target {
                        Expr::Field { base, field, .. } => {
                            match base.as_ref() {
                                Expr::Ident { name, .. } => assert_eq!(name, "part"),
                                other => panic!("expected ident base, got {:?}", other),
                            }
                            assert_eq!(field.node, "process");
                        }
                        other => panic!("expected Field target, got {:?}", other),
                    }
                    // value is the process ident `cnc_mill`.
                    match value {
                        Expr::Ident { name, .. } => assert_eq!(name, "cnc_mill"),
                        other => panic!("expected ident value, got {:?}", other),
                    }
                }
                other => panic!("expected Assign stmt, got {:?}", other),
            },
            other => panic!("expected Fn, got {:?}", other),
        }
    }

    #[test]
    fn parses_fn_with_body() {
        let src = r#"
            fn gear(module: Length, teeth: Count) -> Solid {
                require(teeth >= 8);
                let pitch_d: Length = module * teeth;
                provide(body.inner, Bore { d: bore, fit: H7 });
                return body;
            }
        "#;
        let prog = parse_ok(src);
        match &prog[0] {
            Item::Fn(f) => {
                assert_eq!(f.name.node, "gear");
                assert_eq!(f.params.len(), 2);
                assert_eq!(f.params[0].name.node, "module");
                assert_eq!(f.ret.as_ref().unwrap().name(), "Solid");
                assert_eq!(f.body.stmts.len(), 4);

                // stmt 0: require(teeth >= 8);  -> Expr stmt wrapping a Call
                match &f.body.stmts[0] {
                    Stmt::Expr { expr, .. } => match expr {
                        Expr::Call { callee, args, .. } => {
                            match callee.as_ref() {
                                Expr::Ident { name, .. } => assert_eq!(name, "require"),
                                other => panic!("expected callee ident, got {:?}", other),
                            }
                            assert_eq!(args.len(), 1);
                            // arg is a positional comparison (teeth >= 8)
                            assert!(!args[0].is_named());
                            match &args[0].value {
                                Expr::Binary { op, .. } => assert_eq!(*op, BinOp::Ge),
                                other => panic!("expected comparison, got {:?}", other),
                            }
                        }
                        other => panic!("expected Call, got {:?}", other),
                    },
                    other => panic!("expected Expr stmt, got {:?}", other),
                }

                // stmt 1: let pitch_d: Length = module * teeth;
                match &f.body.stmts[1] {
                    Stmt::Let {
                        name, ty, value, ..
                    } => {
                        assert_eq!(name.node, "pitch_d");
                        assert_eq!(ty.as_ref().unwrap().name(), "Length");
                        match value {
                            Expr::Binary { op, .. } => assert_eq!(*op, BinOp::Mul),
                            other => panic!("expected Mul, got {:?}", other),
                        }
                    }
                    other => panic!("expected Let, got {:?}", other),
                }

                // stmt 2: provide(body.inner, Bore { ... });
                match &f.body.stmts[2] {
                    Stmt::Expr { expr, .. } => match expr {
                        Expr::Call { callee, args, .. } => {
                            match callee.as_ref() {
                                Expr::Ident { name, .. } => assert_eq!(name, "provide"),
                                other => panic!("expected callee ident, got {:?}", other),
                            }
                            assert_eq!(args.len(), 2);
                            // first arg: body.inner (field access)
                            match &args[0].value {
                                Expr::Field { field, .. } => assert_eq!(field.node, "inner"),
                                other => panic!("expected Field, got {:?}", other),
                            }
                            // second arg: struct literal Bore { ... }
                            match &args[1].value {
                                Expr::StructLit { name, fields, .. } => {
                                    assert_eq!(name.node, "Bore");
                                    assert_eq!(fields.len(), 2);
                                }
                                other => panic!("expected StructLit, got {:?}", other),
                            }
                        }
                        other => panic!("expected Call, got {:?}", other),
                    },
                    other => panic!("expected Expr stmt, got {:?}", other),
                }

                // stmt 3: return body;
                match &f.body.stmts[3] {
                    Stmt::Return { value, .. } => match value {
                        Expr::Ident { name, .. } => assert_eq!(name, "body"),
                        other => panic!("expected Ident, got {:?}", other),
                    },
                    other => panic!("expected Return, got {:?}", other),
                }
            }
            other => panic!("expected Fn, got {:?}", other),
        }
    }

    #[test]
    fn precedence_mul_binds_tighter_than_add() {
        // module*(z1+z2)/2  — parenthesized add, then mul/div left-assoc.
        let prog = parse_ok("fn f() { let x: Length = module*(z1+z2)/2; }");
        let value = match &prog[0] {
            Item::Fn(f) => match &f.body.stmts[0] {
                Stmt::Let { value, .. } => value,
                other => panic!("expected Let, got {:?}", other),
            },
            other => panic!("expected Fn, got {:?}", other),
        };
        // top should be a Div whose lhs is a Mul
        match value {
            Expr::Binary { op, lhs, .. } => {
                assert_eq!(*op, BinOp::Div);
                match lhs.as_ref() {
                    Expr::Binary { op, rhs, .. } => {
                        assert_eq!(*op, BinOp::Mul);
                        // rhs of the mul is the parenthesized (z1+z2)
                        match rhs.as_ref() {
                            Expr::Binary { op, .. } => assert_eq!(*op, BinOp::Add),
                            other => panic!("expected Add, got {:?}", other),
                        }
                    }
                    other => panic!("expected Mul lhs, got {:?}", other),
                }
            }
            other => panic!("expected Binary, got {:?}", other),
        }
    }

    #[test]
    fn nested_call_field_access() {
        // connect(mesh(g1), mesh(g2));  — calls whose args are themselves calls.
        let prog = parse_ok("fn f() { connect(mesh(g1), mesh(g2)); }");
        match &prog[0] {
            Item::Fn(f) => match &f.body.stmts[0] {
                Stmt::Expr {
                    expr: Expr::Call { callee, args, .. },
                    ..
                } => {
                    match callee.as_ref() {
                        Expr::Ident { name, .. } => assert_eq!(name, "connect"),
                        other => panic!("expected ident, got {:?}", other),
                    }
                    assert_eq!(args.len(), 2);
                    match &args[0].value {
                        Expr::Call { callee, args, .. } => {
                            match callee.as_ref() {
                                Expr::Ident { name, .. } => assert_eq!(name, "mesh"),
                                other => panic!("expected ident, got {:?}", other),
                            }
                            assert_eq!(args.len(), 1);
                        }
                        other => panic!("expected nested Call, got {:?}", other),
                    }
                }
                other => panic!("expected Expr/Call stmt, got {:?}", other),
            },
            other => panic!("expected Fn, got {:?}", other),
        }
    }

    #[test]
    fn parse_error_is_localized_not_panic() {
        // Missing semicolon after the let value.
        let res = parse_source("fn f() { let x: Length = 2.0mm }");
        assert!(!res.errors.is_empty(), "expected a parse error");
        // Error should be an E0002 with a non-dummy span.
        assert_eq!(res.errors[0].code.as_deref(), Some("E0002"));
    }

    #[test]
    fn overflowing_float_literal_is_rejected_not_coerced() {
        // A ~300-digit magnitude exceeds f64's range; it must be rejected with a
        // localized diagnostic rather than silently becoming 0.0 or infinity.
        let huge = "9".repeat(320);
        let src = format!("fn f() {{ let x: Length = {huge}.0mm; }}");
        let res = parse_source(&src);
        assert!(
            !res.errors.is_empty(),
            "an out-of-range float literal must be rejected"
        );
        assert!(
            res.errors[0].message.contains("out of range"),
            "expected an out-of-range message, got: {:?}",
            res.errors[0].message
        );
    }

    #[test]
    fn overflowing_int_literal_is_rejected_not_coerced() {
        // A 31-digit integer overflows i64; reject rather than saturate to 0.
        let res = parse_source("fn f() { let n: Count = 9999999999999999999999999999999; }");
        assert!(
            !res.errors.is_empty(),
            "an out-of-range integer literal must be rejected"
        );
        assert!(
            res.errors[0].message.contains("out of range"),
            "expected an out-of-range message, got: {:?}",
            res.errors[0].message
        );
    }

    #[test]
    fn unary_negation() {
        let prog = parse_ok("fn f() { let x: Length = -module; }");
        let value = match &prog[0] {
            Item::Fn(f) => match &f.body.stmts[0] {
                Stmt::Let { value, .. } => value,
                other => panic!("expected Let, got {:?}", other),
            },
            other => panic!("expected Fn, got {:?}", other),
        };
        match value {
            Expr::Unary { op, .. } => assert_eq!(*op, UnOp::Neg),
            other => panic!("expected Unary, got {:?}", other),
        }
    }
}
