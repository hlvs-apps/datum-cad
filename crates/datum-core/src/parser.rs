//! The parser: `Vec<Spanned<Token>>` -> `Program` (AST) plus parse-error
//! diagnostics. Built on `chumsky` 0.9.
//!
//! The parser consumes the token stream produced by [`crate::lexer`]. It feeds
//! chumsky a `Stream` of `(Token, Span)` pairs so every produced AST node can
//! be tagged with its exact source span. Parse errors are converted into
//! localized [`Diagnostic`]s — the parser NEVER panics on malformed input.
//!
//! Grammar (M0), informally:
//! ```text
//! program   := item*
//! item      := param | target | struct | fn
//! param     := 'param' ident ':' type '=' expr ';'
//! target    := 'target' ident '=' ident '{' field_inits '}' ';'
//! struct    := 'struct' ident '{' struct_fields '}'
//! fn        := 'fn' ident '(' fn_params ')' ('->' type)? block
//! block     := '{' stmt* '}'
//! stmt      := let | return | expr ';'
//! let       := 'let' ident (':' type)? '=' expr ';'
//! return    := 'return' expr ';'
//! expr      := comparison
//! comparison:= sum (('>='|'>'|'<='|'<'|'==') sum)*
//! sum       := product (('+'|'-') product)*
//! product   := unary (('*'|'/') unary)*
//! unary     := '-' unary | postfix
//! postfix   := atom ('.' ident | '(' args ')')*
//! atom      := number | int | struct_lit | ident | '(' expr ')'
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

/// The full program parser: a sequence of items until end of input.
fn program_parser() -> impl Parser<Token, Program, Error = PErr> {
    item_parser().repeated().then_ignore(end())
}

/// Parse one top-level item.
fn item_parser() -> impl Parser<Token, Item, Error = PErr> + Clone {
    let type_expr = type_parser();

    // param name: Type = expr;
    let param = just(Token::Param)
        .ignore_then(ident())
        .then_ignore(just(Token::Colon))
        .then(type_expr.clone())
        .then_ignore(just(Token::Eq))
        .then(expr_parser())
        .then_ignore(just(Token::Semi))
        .map_with_span(|((name, ty), default), span: std::ops::Range<usize>| {
            Item::Param(ParamDecl {
                name,
                ty,
                default,
                span: span.into(),
            })
        });

    // target name = Kind { fields } ;
    let target = just(Token::Target)
        .ignore_then(ident())
        .then_ignore(just(Token::Eq))
        .then(ident())
        .then(field_inits())
        .then_ignore(just(Token::Semi))
        .map_with_span(|((name, kind), fields), span: std::ops::Range<usize>| {
            Item::Target(TargetDecl {
                name,
                kind,
                fields,
                span: span.into(),
            })
        });

    // struct Name { field: Type, ... }
    let struct_field = ident()
        .then_ignore(just(Token::Colon))
        .then(type_expr.clone())
        .map_with_span(|(name, ty), span: std::ops::Range<usize>| StructField {
            name,
            ty,
            span: span.into(),
        });
    let struct_decl = just(Token::Struct)
        .ignore_then(ident())
        .then(
            struct_field
                .separated_by(just(Token::Comma))
                .allow_trailing()
                .delimited_by(just(Token::LBrace), just(Token::RBrace)),
        )
        .map_with_span(|(name, fields), span: std::ops::Range<usize>| {
            Item::Struct(StructDecl {
                name,
                fields,
                span: span.into(),
            })
        });

    // fn name(params) -> Ret { body }
    let fn_param = ident()
        .then_ignore(just(Token::Colon))
        .then(type_expr.clone())
        .map_with_span(|(name, ty), span: std::ops::Range<usize>| FnParam {
            name,
            ty,
            span: span.into(),
        });
    let fn_decl = just(Token::Fn)
        .ignore_then(ident())
        .then(
            fn_param
                .separated_by(just(Token::Comma))
                .allow_trailing()
                .delimited_by(just(Token::LParen), just(Token::RParen)),
        )
        .then(just(Token::Arrow).ignore_then(type_expr.clone()).or_not())
        .then(block_parser())
        .map_with_span(
            |(((name, params), ret), body), span: std::ops::Range<usize>| {
                Item::Fn(FnDecl {
                    name,
                    params,
                    ret,
                    body,
                    span: span.into(),
                })
            },
        );

    choice((param, target, struct_decl, fn_decl))
}

/// Parse a `{ field: expr, ... }` list of field initializers.
fn field_inits() -> impl Parser<Token, Vec<FieldInit>, Error = PErr> + Clone {
    ident()
        .then_ignore(just(Token::Colon))
        .then(expr_parser())
        .map_with_span(|(name, value), span: std::ops::Range<usize>| FieldInit {
            name,
            value,
            span: span.into(),
        })
        .separated_by(just(Token::Comma))
        .allow_trailing()
        .delimited_by(just(Token::LBrace), just(Token::RBrace))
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

    let expr_stmt = expr_parser().then_ignore(just(Token::Semi)).map_with_span(
        |expr, span: std::ops::Range<usize>| Stmt::Expr {
            expr,
            span: span.into(),
        },
    );

    choice((let_stmt, return_stmt, expr_stmt))
}

/// Parse a type annotation. In M0 every type is a single named identifier.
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
        // atom: number | int | struct-literal | ident | ( expr )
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

        let ident_expr = ident().map(|s| Expr::Ident {
            name: s.node,
            span: s.span,
        });

        let parenthesized = expr
            .clone()
            .delimited_by(just(Token::LParen), just(Token::RParen));

        // struct_lit must be tried before ident_expr (both start with an ident).
        let atom = choice((number, int, parenthesized, struct_lit, ident_expr));

        // postfix: atom ( '.' ident | '(' args ')' )*
        enum Postfix {
            Field(Spanned<String>),
            Call(Vec<Expr>, Span),
        }
        let field_access = just(Token::Dot).ignore_then(ident()).map(Postfix::Field);
        let call_args = expr
            .clone()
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
    fn parses_param_decl() {
        let prog = parse_ok("param module: Length = 2.0mm;");
        assert_eq!(prog.len(), 1);
        match &prog[0] {
            Item::Param(p) => {
                assert_eq!(p.name.node, "module");
                assert_eq!(p.ty.name(), "Length");
                match &p.default {
                    Expr::Number { value, unit, .. } => {
                        assert_eq!(*value, 2.0);
                        assert_eq!(unit, "mm");
                    }
                    other => panic!("expected Number, got {:?}", other),
                }
            }
            other => panic!("expected Param, got {:?}", other),
        }
    }

    #[test]
    fn parses_count_param() {
        let prog = parse_ok("param z1: Count = 17;");
        match &prog[0] {
            Item::Param(p) => match &p.default {
                Expr::Int { value, .. } => assert_eq!(*value, 17),
                other => panic!("expected Int, got {:?}", other),
            },
            other => panic!("expected Param, got {:?}", other),
        }
    }

    #[test]
    fn parses_struct_decl() {
        let prog = parse_ok("struct Bore { d: Length, fit: FitClass }");
        match &prog[0] {
            Item::Struct(s) => {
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
    fn parses_target_decl() {
        let prog = parse_ok("target fdm = FDM { min_wall: 1.2mm, max_overhang: 45deg };");
        match &prog[0] {
            Item::Target(t) => {
                assert_eq!(t.name.node, "fdm");
                assert_eq!(t.kind.node, "FDM");
                assert_eq!(t.fields.len(), 2);
                assert_eq!(t.fields[0].name.node, "min_wall");
            }
            other => panic!("expected Target, got {:?}", other),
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
                            // arg is a comparison (teeth >= 8)
                            match &args[0] {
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
                            match &args[0] {
                                Expr::Field { field, .. } => assert_eq!(field.node, "inner"),
                                other => panic!("expected Field, got {:?}", other),
                            }
                            // second arg: struct literal Bore { ... }
                            match &args[1] {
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
        let prog = parse_ok("param x: Length = module*(z1+z2)/2;");
        match &prog[0] {
            Item::Param(p) => match &p.default {
                // top should be a Div whose lhs is a Mul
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
            },
            other => panic!("expected Param, got {:?}", other),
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
                    match &args[0] {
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
        // Missing semicolon after the param default.
        let res = parse_source("param x: Length = 2.0mm");
        assert!(!res.errors.is_empty(), "expected a parse error");
        // Error should be an E0002 with a non-dummy span.
        assert_eq!(res.errors[0].code.as_deref(), Some("E0002"));
    }

    #[test]
    fn overflowing_float_literal_is_rejected_not_coerced() {
        // A ~300-digit magnitude exceeds f64's range; it must be rejected with a
        // localized diagnostic rather than silently becoming 0.0 or infinity.
        let huge = "9".repeat(320);
        let src = format!("param x: Length = {huge}.0mm;");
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
        let res = parse_source("param n: Count = 9999999999999999999999999999999;");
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
        let prog = parse_ok("param x: Length = -module;");
        match &prog[0] {
            Item::Param(p) => match &p.default {
                Expr::Unary { op, .. } => assert_eq!(*op, UnOp::Neg),
                other => panic!("expected Unary, got {:?}", other),
            },
            other => panic!("expected Param, got {:?}", other),
        }
    }
}
