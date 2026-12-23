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
//! item      := import | struct | fn | context
//! import    := 'import' string ';'
//! context   := 'context' ident ':' type '=' expr ';'
//! struct    := 'pub'? 'struct' ident '{' struct_fields '}'
//! fn        := 'pub'? 'fn' ident '(' fn_params ')' ('->' type)? block
//! fn_param  := ident ':' type ('=' expr)?
//! block     := '{' stmt* '}'
//! stmt      := let | return | process | emit | if | for | assign | expr ';'
//! let       := 'let' ident (':' type)? '=' expr ';'
//! return    := 'return' expr ';'
//! process   := 'process' ident ('{' (ident ':' expr),* '}')? ';'
//! emit      := 'emit' expr ';'
//! if        := 'if' expr block ('else' block)?
//! for       := 'for' ident 'in' (expr '..' expr | expr) block
//! assign    := postfix '=' expr ';'        (e.g. part.process = cnc_mill;, part.material = petg;)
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
    // Refuse pathologically deep input BEFORE building an AST whose depth every later
    // recursive pass (module rewriting, the type checker, even `Drop`) would have to
    // descend — see [`MAX_PARSE_NESTING`].
    let (bound, at) = nesting_bound(&tokens);
    if bound > MAX_PARSE_NESTING {
        return ParseResult {
            program: Program::default(),
            errors: vec![Diagnostic::error(
                format!(
                    "source nested too deeply: about {bound} levels of nesting here (the limit \
                     is {MAX_PARSE_NESTING}) — split the expression or block into `let`s / \
                     helper functions"
                ),
                at,
            )
            .with_code("E0005")],
        };
    }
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

/// The deepest SYNTACTIC nesting [`parse`] accepts, as measured by [`nesting_bound`]
/// (`E0005` beyond it). Four times the type checker's expression-depth limit
/// ([`crate::eval::MAX_EXPR_DEPTH`]), so it never rejects a program that could otherwise
/// compile; it exists so a hostile or runaway input (thousands of nested terms) is a
/// clean diagnostic instead of a stack overflow in a recursive pass.
pub const MAX_PARSE_NESTING: usize = 4 * crate::eval::MAX_EXPR_DEPTH;

/// A conservative, token-level upper bound on the AST nesting depth of `tokens`, and the
/// span of the first token of the deepest segment. Linear, iterative and independent of
/// the AST's node kinds.
///
/// The tokens split into SEGMENTS: the run between two separators (`,` `;`) at one
/// bracket level; an opening bracket (`(` `[` `{`) counts as a token of its segment and
/// starts a child segment, its closer ends it. Every AST node on a root-to-leaf path
/// owns at least one token (an operator, keyword, name, literal or opening bracket) in
/// the segment of the path at that level, and sibling elements / statements separated
/// by `,` / `;` are never on one path — so the depth is at most the sum of the token
/// counts of a segment and all its enclosing segments. Sibling top-level items are never
/// on one path either: an item keyword at the top level (`import`, `import_geometry`,
/// `import_assembly`, `import_font`, `struct`, `fn`, `context`, with a `pub` before it) starts a new root
/// segment. A closing brace does not: a struct literal can close inside a top-level
/// `context` default, whose expression goes on around it.
pub fn nesting_bound(tokens: &[Spanned<Token>]) -> (usize, Span) {
    // (parent segment, token count, first token's span)
    let mut segs: Vec<(Option<usize>, usize, Option<Span>)> = vec![(None, 0, None)];
    let mut stack: Vec<usize> = vec![0];
    let mut after_pub = false;
    for t in tokens {
        let item_start = matches!(
            t.node,
            Token::Pub
                | Token::Import
                | Token::ImportGeometry
                | Token::ImportAssembly
                | Token::ImportFont
                | Token::Struct
                | Token::Fn
                | Token::Context
        );
        if stack.len() == 1 && item_start && !after_pub {
            stack[0] = segs.len();
            segs.push((None, 0, None));
        }
        after_pub = t.node == Token::Pub;
        let top = *stack.last().unwrap_or(&0);
        match t.node {
            Token::LParen | Token::LBracket | Token::LBrace => {
                let seg = &mut segs[top];
                seg.1 += 1;
                seg.2.get_or_insert(t.span);
                segs.push((Some(top), 0, None));
                stack.push(segs.len() - 1);
            }
            Token::RParen | Token::RBracket | Token::RBrace => {
                // An unbalanced closer is the parser's to report; never pop the root.
                if stack.len() > 1 {
                    stack.pop();
                }
            }
            Token::Comma | Token::Semi => {
                let parent = segs[top].0;
                segs.push((parent, 0, None));
                if let Some(slot) = stack.last_mut() {
                    *slot = segs.len() - 1;
                }
            }
            _ => {
                let seg = &mut segs[top];
                seg.1 += 1;
                seg.2.get_or_insert(t.span);
            }
        }
    }
    // Parents precede their children, so one forward pass sums each path.
    let mut depth = vec![0usize; segs.len()];
    let mut best = (0usize, Span::new(0, 0));
    for (i, (parent, count, first)) in segs.iter().enumerate() {
        depth[i] = count + parent.map(|p| depth[p]).unwrap_or(0);
        if depth[i] > best.0 {
            best = (depth[i], first.unwrap_or(Span::new(0, 0)));
        }
    }
    best
}

/// Convenience: lex + parse in one call, returning the AST and ALL diagnostics
/// (lex errors first, then parse errors). Used by the pipeline and tests.
pub fn parse_source(source: &str) -> ParseResult {
    let lexed = crate::lexer::lex(source);
    let toks = crate::doc::toks(&lexed.tokens);
    let mut result = parse(lexed.tokens, source.len());
    // The `///` doc comments describe parameters, fields and contexts (LANGUAGE.md §1.1).
    let mut docs = crate::doc::attach(&mut result.program, &toks, &lexed.comments);
    // Prepend lex errors so they surface alongside parse errors.
    let mut all = lexed.errors;
    all.append(&mut result.errors);
    all.append(&mut docs);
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

    // A `.validate(... emit(Simple::custom(...)))` error (e.g. the targeted
    // one-name `let (a) = ...` diagnostic) carries its message as a custom
    // reason; surface it verbatim instead of the generic expected/found text.
    if let chumsky::error::SimpleReason::Custom(msg) = err.reason() {
        return Diagnostic::error(msg.clone(), span).with_code("E0002");
    }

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

/// Split a written asset string at its FIRST `#` into (file path, product selector) —
/// the filesystem-free default (`"f.stp#name"` → `f.stp` + `name`). Lossless:
/// `path#product` is the written string again (`Some("")` for a trailing `#`), so the
/// module loader can re-decide the split with the filesystem (a `#` in a directory or
/// file name) via `ImportGeometryDecl::written`.
fn split_asset_selector(path: Spanned<String>) -> (Spanned<String>, Option<String>) {
    match path.node.split_once('#') {
        Some((file, product)) => {
            let product = product.to_string();
            (Spanned::new(file.to_string(), path.span), Some(product))
        }
        None => (path, None),
    }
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

    // import_geometry <name> "relative/path";  (Pillar 5)
    //
    // Binds a module-scoped, immutable `Solid` from an external STEP/STL asset,
    // reusing the same `Str` token `import` uses. The path is validated against the
    // E0389 project-root sandbox at module load (the loader), never here.
    let import_geometry = just(Token::ImportGeometry)
        .ignore_then(ident())
        .then(string_lit())
        .then_ignore(just(Token::Semi))
        .map_with_span(|(name, path), span: std::ops::Range<usize>| {
            let (path, product) = split_asset_selector(path);
            Item::ImportGeometry(ImportGeometryDecl {
                name,
                path,
                product,
                // The project root is filled by the module loader (which knows the
                // sandbox boundary); the bare parser cannot, so it starts `None`.
                root: None,
                span: span.into(),
            })
        });

    // import_assembly <name> "relative/path.step";  (assembly-motion inference M0)
    //
    // Binds a module-scoped, immutable MULTI-BODY `Part` from an external STEP asset,
    // reusing the same `Str` token. The path is validated against the E0389 project-root
    // sandbox at module load (the loader), never here. Structurally identical to
    // `import_geometry`; only the bound TYPE (a multi-member `Part`) and the lower-time
    // explode differ.
    let import_assembly = just(Token::ImportAssembly)
        .ignore_then(ident())
        .then(string_lit())
        .then_ignore(just(Token::Semi))
        .map_with_span(|(name, path), span: std::ops::Range<usize>| {
            let (path, product) = split_asset_selector(path);
            Item::ImportAssembly(ImportAssemblyDecl {
                name,
                path,
                product,
                // Filled by the module loader (which knows the sandbox boundary).
                root: None,
                span: span.into(),
            })
        });

    // import_font <name> "relative/path.ttf";
    let import_font = just(Token::ImportFont)
        .ignore_then(ident())
        .then(string_lit())
        .then_ignore(just(Token::Semi))
        .map_with_span(|(name, path), span: std::ops::Range<usize>| {
            Item::ImportFont(ImportFontDecl {
                name,
                path,
                // Read by the module loader.
                font: None,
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
            doc: None,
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
                context: false,
                doc: None,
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

    // context name: Type = default;   (a module-level context parameter, crate::context)
    let context_decl = just(Token::Context)
        .ignore_then(ident())
        .then_ignore(just(Token::Colon))
        .then(type_expr.clone())
        .then_ignore(just(Token::Eq))
        .then(expr_parser())
        .then_ignore(just(Token::Semi))
        .map_with_span(|((name, ty), default), span: std::ops::Range<usize>| {
            Item::Context(ContextDecl {
                name,
                ty,
                default,
                // Filled by the module loader (the declaring module's prefix).
                module: String::new(),
                doc: None,
                span: span.into(),
            })
        });

    choice((
        import_assembly,
        import_geometry,
        import_font,
        import,
        struct_decl,
        fn_decl,
        context_decl,
    ))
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
///
/// `recursive` so that `if`/`for` bodies (themselves `{ stmt* }` blocks) can
/// contain further statements, including nested control flow. The block parser
/// used by `if`/`for` is built FROM this recursive `stmt` parser.
fn stmt_parser() -> impl Parser<Token, Stmt, Error = PErr> + Clone {
    recursive(|stmt| {
        // A `{ stmt* }` block built from the recursive `stmt` parser, used by the
        // `if`/`for` bodies below.
        let block = stmt
            .clone()
            .repeated()
            .delimited_by(just(Token::LBrace), just(Token::RBrace))
            .map_with_span(|stmts, span: std::ops::Range<usize>| Block {
                stmts,
                span: span.into(),
            });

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

        // let-tuple: `let ( a, b, ... ) (: T)? = expr ;` (arity >= 2). We parse
        // `at_least(1)` so a one-name `let (a) = e;` is RECOGNIZED as a
        // destructuring shape and gets a precise diagnostic, instead of failing
        // the `at_least(2)` parser, backtracking to `let_stmt` (which also fails
        // because the next token is `(`, not an ident), and surfacing a useless
        // generic E0002 at `(`. A 1-name pattern is a targeted E0002 via the
        // validating map; the recovered `LetTuple` node (with one name) is
        // handled safely by the typeck/eval arity arms.
        let let_tuple = just(Token::Let)
            .ignore_then(
                ident()
                    .separated_by(just(Token::Comma))
                    .at_least(1)
                    .allow_trailing()
                    .delimited_by(just(Token::LParen), just(Token::RParen)),
            )
            .then(just(Token::Colon).ignore_then(type_parser()).or_not())
            .then_ignore(just(Token::Eq))
            .then(expr_parser())
            .then_ignore(just(Token::Semi))
            .validate(|((names, ty), value), span: std::ops::Range<usize>, emit| {
                if names.len() < 2 {
                    emit(Simple::custom(
                        span.clone(),
                        "tuple destructuring needs at least two names; write `let a = ...` for one binding",
                    ));
                }
                Stmt::LetTuple {
                    names,
                    ty,
                    value,
                    span: span.into(),
                }
            });

        let return_stmt = just(Token::Return)
            .ignore_then(expr_parser())
            .then_ignore(just(Token::Semi))
            .map_with_span(|value, span: std::ops::Range<usize>| Stmt::Return {
                value,
                span: span.into(),
            });

        // process <ident> ( '{' field: expr, ... '}' )? ;  — sets the default build
        // process (in `main`) and, with a block, the design's process SETTINGS (W2).
        let setting = ident()
            .then_ignore(just(Token::Colon))
            .then(expr_parser())
            .map_with_span(|(name, value), span: std::ops::Range<usize>| FieldInit {
                name,
                value,
                span: span.into(),
            });
        let process_stmt = just(Token::Process)
            .ignore_then(ident())
            .then(
                setting
                    .separated_by(just(Token::Comma))
                    .allow_trailing()
                    .delimited_by(just(Token::LBrace), just(Token::RBrace))
                    .or_not(),
            )
            .then_ignore(just(Token::Semi))
            .map_with_span(
                |(process, settings), span: std::ops::Range<usize>| Stmt::Process {
                    process,
                    settings: settings.unwrap_or_default(),
                    span: span.into(),
                },
            );

        // emit <expr>;  — declares a build deliverable (in `main`).
        let emit_stmt = just(Token::Emit)
            .ignore_then(expr_parser())
            .then_ignore(just(Token::Semi))
            .map_with_span(|value, span: std::ops::Range<usize>| Stmt::Emit {
                value,
                span: span.into(),
            });

        // if cond { .. } (else { .. })?  — `else if` chains as `else { if .. }`.
        // The condition uses the no-struct expression grammar so a trailing `{`
        // opens the THEN body, not a struct literal (`if flag { .. }` must not read
        // `flag { .. }` as an empty struct literal). Parenthesise to use a struct
        // literal in the condition.
        let if_stmt = just(Token::If)
            .ignore_then(expr_no_struct_parser())
            .then(block.clone())
            .then(just(Token::Else).ignore_then(block.clone()).or_not())
            .map_with_span(
                |((cond, then_block), else_block), span: std::ops::Range<usize>| Stmt::If {
                    cond,
                    then_block,
                    else_block,
                    span: span.into(),
                },
            );

        // for v in (lo..hi | list) { .. }. The iterable is `expr (.. expr)?`: a
        // trailing `.. hi` makes it a half-open Range, else the lone expr is a
        // List iterable. Both positions use the no-struct expression grammar: the
        // upper bound / list iterable is immediately followed by the loop body `{`,
        // so a bare struct literal there (`for i in 0..n { }` -> `n {}`,
        // `for x in xs { }` -> `xs {}`) would otherwise swallow the body. Struct
        // literals remain reachable via parentheses inside the bound.
        let range_or_list = expr_no_struct_parser()
            .then(
                just(Token::DotDot)
                    .ignore_then(expr_no_struct_parser())
                    .or_not(),
            )
            .map(|(lo, hi)| match hi {
                Some(end) => ForIter::Range { start: lo, end },
                None => ForIter::List(lo),
            });
        let for_stmt = just(Token::For)
            .ignore_then(ident())
            .then_ignore(just(Token::In))
            .then(range_or_list)
            .then(block.clone())
            .map_with_span(
                |((var, iter), body), span: std::ops::Range<usize>| Stmt::For {
                    var,
                    iter,
                    body,
                    span: span.into(),
                },
            );

        // An assignment OR a bare expression statement. Both begin with an
        // expression; we parse the expression then look for an optional `= rhs`.
        // `part.process = cnc_mill;` becomes a Stmt::Assign; `require(...);` (no
        // `=`) stays a Stmt::Expr. This keeps `=` out of the expression grammar
        // (assignment is a statement, not an expression).
        // `part.name = "…";` (LANGUAGE.md §7.5): a string LITERAL on the right is a
        // Stmt::Name; typeck / eval accept it on `.name` alone.
        let expr_or_assign = expr_parser()
            .then(just(Token::Eq).ignore_then(expr_parser()).or_not())
            .then_ignore(just(Token::Semi))
            .map_with_span(|(lhs, rhs), span: std::ops::Range<usize>| match rhs {
                Some(Expr::Str { value, span: at }) => Stmt::Name {
                    target: lhs,
                    name: Spanned::new(value, at),
                    span: span.into(),
                },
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

        // ORDER: let_tuple before let_stmt (`let (` vs `let ident`); if/for are
        // keyed by their leading keyword token; expr_or_assign is last (it is
        // the only one that can begin with a bare expression).
        choice((
            let_tuple,
            let_stmt,
            return_stmt,
            process_stmt,
            emit_stmt,
            if_stmt,
            for_stmt,
            expr_or_assign,
        ))
    })
}

/// Parse a type annotation. A type is a named identifier (`Length`, `Solid`,
/// `Bore`) or a list type `[T]`, recursively (`[[Count]]`). The parser is
/// `recursive` so the element of a list type is itself a full type.
fn type_parser() -> impl Parser<Token, TypeExpr, Error = PErr> + Clone {
    recursive(|ty| {
        // `lib::Seat` — a `pub struct` of an imported module (tried before the bare
        // name, which would stop at `lib`).
        let path = ident()
            .then_ignore(just(Token::ColonColon))
            .then(ident())
            .map_with_span(
                |(module, name), span: std::ops::Range<usize>| TypeExpr::Path {
                    module,
                    name,
                    span: span.into(),
                },
            );
        let named = ident().map(|s| TypeExpr::Named {
            name: s.node,
            span: s.span,
        });
        let list = ty
            .clone()
            .delimited_by(just(Token::LBracket), just(Token::RBracket))
            .map_with_span(|elem, span: std::ops::Range<usize>| TypeExpr::List {
                elem: Box::new(elem),
                span: span.into(),
            });
        // Tuple TYPE: `( T (',' T)+ )` — `at_least(2)` so `(T)` stays grouping.
        let tuple = ty
            .clone()
            .separated_by(just(Token::Comma))
            .at_least(2)
            .allow_trailing()
            .delimited_by(just(Token::LParen), just(Token::RParen))
            .map_with_span(|elems, span: std::ops::Range<usize>| TypeExpr::Tuple {
                elems,
                span: span.into(),
            });
        choice((path, named, list, tuple))
    })
}

/// The expression parser, with precedence climbing:
/// comparison < sum < product < unary < postfix < atom.
/// The full expression grammar. Used everywhere an expression is expected.
fn expr_parser() -> impl Parser<Token, Expr, Error = PErr> + Clone {
    expr_parser_cfg(true)
}

/// An expression that does NOT permit a *bare* leading struct literal
/// (`Name { .. }`) at its outermost level. Used for the `for` iterable and the
/// `if` condition, where a trailing `{` opens the loop/branch BODY, not a struct
/// literal: `for i in 0..n { }` and `for x in xs { }` would otherwise greedily
/// parse the body `{ }` as an empty struct literal `n {}` / `xs {}` and then fail
/// for want of a body. A struct literal is still reachable in those positions when
/// parenthesised — `(Foo { x: 1 }).x` — because every nested / delimited
/// sub-expression is parsed by the fully permissive grammar (the recursive handle).
fn expr_no_struct_parser() -> impl Parser<Token, Expr, Error = PErr> + Clone {
    expr_parser_cfg(false)
}

/// Build the expression grammar. When `struct_lit_ok` is false, a bare struct
/// literal is dropped from the OUTERMOST atom only; all delimited sub-expressions
/// (parens, list/tuple elements, call arguments, struct-field values, index
/// brackets) keep using the recursive handle, which — because chumsky re-enters
/// the SAME closure with `struct_lit_ok` baked in — is permissive there: the only
/// place the flag suppresses a struct literal is the top-level atom, and every
/// nested context is delimited so no `{`-body ambiguity can arise inside it.
fn expr_parser_cfg(struct_lit_ok: bool) -> impl Parser<Token, Expr, Error = PErr> + Clone {
    recursive(move |expr| {
        // Every DELIMITED sub-expression (parens, list/tuple elements, call args,
        // struct-field values, index brackets) is parsed by `inner`. When the outer
        // grammar is permissive, `inner` is the recursive handle (which is itself
        // permissive). When the outer grammar suppresses a bare struct literal,
        // `inner` is a FRESH fully permissive build, so struct literals stay legal
        // inside delimiters; only the top-level atom is restricted. This is finite:
        // the restricted build calls the permissive build exactly once, and the
        // permissive build only ever re-enters itself via its own recursive handle.
        let inner: BoxedParser<'static, Token, Expr, PErr> = if struct_lit_ok {
            expr.clone().boxed()
        } else {
            expr_parser().boxed()
        };
        // atom: number | int | text | struct-literal | path | ident | ( expr )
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

        let text = string_lit().map(|s| Expr::Str {
            value: s.node,
            span: s.span,
        });

        // struct literal: Name { field: expr, ... }
        let struct_field = ident()
            .then_ignore(just(Token::Colon))
            .then(inner.clone())
            .map_with_span(|(name, value), span: std::ops::Range<usize>| FieldInit {
                name,
                value,
                span: span.into(),
            });
        // `struct_lit` is only added to the atom `choice` when `struct_lit_ok` (see
        // below); it is always *built* so its sub-parsers (struct fields) compile.
        let struct_body = struct_field
            .separated_by(just(Token::Comma))
            .allow_trailing()
            .delimited_by(just(Token::LBrace), just(Token::RBrace));
        let struct_lit = ident().then(struct_body.clone()).map_with_span(
            |(name, fields), span: std::ops::Range<usize>| Expr::StructLit {
                module: None,
                name,
                fields,
                span: span.into(),
            },
        );
        // A QUALIFIED struct literal `lib::Seat { d: 1mm }` (a `pub struct` of an
        // imported module) — tried before the plain `module::name` path, which would
        // stop before the `{`.
        let qualified_struct_lit = ident()
            .then_ignore(just(Token::ColonColon))
            .then(ident())
            .then(struct_body)
            .map_with_span(|((module, name), fields), span: std::ops::Range<usize>| {
                Expr::StructLit {
                    module: Some(module),
                    name,
                    fields,
                    span: span.into(),
                }
            });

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

        // `( expr (',' expr)* )` — 1 elem collapses to grouping; >=2 is a tuple.
        // `()` (zero elems) parses to an empty `Expr::Tuple`, rejected later by
        // typeck (E0114) and defensively by eval (E0399 `< 2` guard).
        let paren_or_tuple = inner
            .clone()
            .separated_by(just(Token::Comma))
            .allow_trailing()
            .delimited_by(just(Token::LParen), just(Token::RParen))
            .map_with_span(|mut elems: Vec<Expr>, span: std::ops::Range<usize>| {
                match (elems.len(), elems.pop()) {
                    // exactly one element: collapse to grouping (the inner expr).
                    (1, Some(inner)) => inner,
                    // 0 or >=2: a tuple literal (a 0/1 case is handled above; the
                    // popped element, if any, is restored for the >=2 path).
                    (_, popped) => {
                        if let Some(e) = popped {
                            elems.push(e);
                        }
                        Expr::Tuple {
                            elems,
                            span: span.into(),
                        }
                    }
                }
            });

        // list literal: [a, b, c]  (possibly empty `[]`), or a list COMPREHENSION
        // `[elem for v in lo..hi]` / `[elem for v in xs]`. One parser for both: the
        // first element is parsed ONCE, then either a `for` tail or the remaining
        // `, elem`s — never a backtracking re-parse (nested lists stay linear).
        enum ListTail {
            Comp(Spanned<String>, Box<ForIter>),
            Elems(Vec<Expr>),
        }
        let comp_tail = just(Token::For)
            .ignore_then(ident())
            .then_ignore(just(Token::In))
            .then(
                inner
                    .clone()
                    .then(just(Token::DotDot).ignore_then(inner.clone()).or_not()),
            )
            .map(|(var, (lo, hi))| {
                let iter = match hi {
                    Some(end) => ForIter::Range { start: lo, end },
                    None => ForIter::List(lo),
                };
                ListTail::Comp(var, Box::new(iter))
            });
        let rest_elems = just(Token::Comma)
            .ignore_then(
                inner
                    .clone()
                    .separated_by(just(Token::Comma))
                    .allow_trailing(),
            )
            .or_not()
            .map(|rest| ListTail::Elems(rest.unwrap_or_default()));
        let list_lit = inner
            .clone()
            .then(comp_tail.or(rest_elems))
            .or_not()
            .delimited_by(just(Token::LBracket), just(Token::RBracket))
            .map_with_span(|body, span: std::ops::Range<usize>| match body {
                None => Expr::List {
                    elems: Vec::new(),
                    span: span.into(),
                },
                Some((first, ListTail::Elems(rest))) => {
                    let mut elems = Vec::with_capacity(rest.len() + 1);
                    elems.push(first);
                    elems.extend(rest);
                    Expr::List {
                        elems,
                        span: span.into(),
                    }
                }
                Some((elem, ListTail::Comp(var, iter))) => Expr::ListComp {
                    elem: Box::new(elem),
                    var,
                    iter,
                    span: span.into(),
                },
            });

        // Ordering matters (all four start with an ident): a path (`a::b`) must
        // be tried before a struct literal (`a { ... }`), which must be tried
        // before a bare ident. `number`/`int`/paren_or_tuple/`list_lit` are
        // unambiguous (`[` starts nothing else; `(` starts only the paren form).
        //
        // In a `struct_lit_ok == false` context (for-iterable / if-condition) the
        // bare struct-literal alternative is replaced by a parser that never
        // succeeds, so a trailing `{` can only open the loop/branch body. Struct
        // literals stay reachable through `inner` inside any delimiter.
        let inert = || {
            // `empty()` consumes nothing and then `.try_map` always fails, so this
            // alternative is inert; `choice` falls through to `ident_expr`.
            empty()
                .try_map(|_, span: std::ops::Range<usize>| {
                    Err(Simple::expected_input_found(span, std::iter::empty(), None))
                })
                .boxed()
        };
        let (struct_lit_atom, qualified_struct_lit_atom): (
            BoxedParser<'static, Token, Expr, PErr>,
            BoxedParser<'static, Token, Expr, PErr>,
        ) = if struct_lit_ok {
            (struct_lit.boxed(), qualified_struct_lit.boxed())
        } else {
            (inert(), inert())
        };
        let atom = choice((
            number,
            int,
            text,
            list_lit,
            paren_or_tuple,
            qualified_struct_lit_atom,
            path,
            struct_lit_atom,
            ident_expr,
        ));

        // An argument: optional `name:` prefix, then a value. A NAMED argument is
        // `ident ':' expr`; a positional argument is just `expr`. We only treat a
        // leading `ident ':'` as a name (not, e.g., a struct literal `Name { }`,
        // which has no `:` immediately after the ident at this level).
        let named_arg = ident()
            .then_ignore(just(Token::Colon))
            .then(inner.clone())
            .map_with_span(|(name, value), span: std::ops::Range<usize>| Arg {
                name: Some(name),
                value,
                span: span.into(),
            });
        let positional_arg = inner.clone().map(Arg::positional);
        // A SPREAD argument `..xs` — flattens a list into the surrounding variadic
        // call. It is the ONLY position a spread can be produced, so `..xs` outside an
        // arg list is a parse error. Tried FIRST: `..` starts nothing else here.
        let spread_arg = just(Token::DotDot)
            .ignore_then(inner.clone())
            .map_with_span(|list, span: std::ops::Range<usize>| {
                Arg::positional(Expr::Spread {
                    list: Box::new(list),
                    span: span.into(),
                })
            });
        // `named_arg` must be tried first among the non-spread forms: a positional arg
        // could begin with an ident, so we commit to the named form only when
        // `ident :` is present. `spread_arg` is unambiguous (leads with `..`).
        let arg = choice((spread_arg, named_arg, positional_arg));

        // postfix: atom ( '.' ident | '(' args ')' | '[' expr ']' )*
        enum Postfix {
            Field(Spanned<String>),
            Call(Vec<Arg>, Span),
            Index(Box<Expr>, Span),
        }
        let field_access = just(Token::Dot)
            .ignore_then(field_name())
            .map(Postfix::Field);
        let call_args = arg
            .separated_by(just(Token::Comma))
            .allow_trailing()
            .delimited_by(just(Token::LParen), just(Token::RParen))
            .map_with_span(|args, span: std::ops::Range<usize>| Postfix::Call(args, span.into()));
        // indexing `[i]` — postfix placement gives free precedence:
        // `xs[i].field`, `f(xs)[0]`, `m[i][j]` all chain via `foldl`.
        let index = inner
            .clone()
            .delimited_by(just(Token::LBracket), just(Token::RBracket))
            .map_with_span(|ix, span: std::ops::Range<usize>| {
                Postfix::Index(Box::new(ix), span.into())
            });
        let postfix = atom
            .then(choice((field_access, call_args, index)).repeated())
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
                Postfix::Index(index, idx_span) => {
                    let span = base.span().merge(idx_span);
                    Expr::Index {
                        base: Box::new(base),
                        index,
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
    fn parses_import_geometry_decl() {
        // `import_geometry <name> "path";` (Pillar 5) binds `<name>` to an asset
        // path. It must lex as ONE `ImportGeometry` token (longest match), never as
        // `import` + an `_geometry` ident.
        let prog = parse_ok(r#"import_geometry connector_x "vendor/connector_x.step";"#);
        assert_eq!(prog.len(), 1);
        match &prog[0] {
            Item::ImportGeometry(d) => {
                assert_eq!(d.name.node, "connector_x");
                assert_eq!(d.path.node, "vendor/connector_x.step");
            }
            other => panic!("expected ImportGeometry, got {:?}", other),
        }
    }

    #[test]
    fn parses_import_assembly_decl() {
        // `import_assembly <name> "path.step";` (assembly-motion inference M0) binds
        // `<name>` to a multi-body asset. It must lex as ONE `ImportAssembly` token
        // (longest match), never as `import` + an `_assembly` ident, and never collide with
        // `import_geometry`.
        let prog = parse_ok(r#"import_assembly bayonet "vendor/bayonet.step";"#);
        assert_eq!(prog.len(), 1);
        match &prog[0] {
            Item::ImportAssembly(d) => {
                assert_eq!(d.name.node, "bayonet");
                assert_eq!(d.path.node, "vendor/bayonet.step");
            }
            other => panic!("expected ImportAssembly, got {:?}", other),
        }
    }

    #[test]
    fn import_geometry_and_import_assembly_coexist() {
        // The three `import*` keywords are distinguished by the longest-match lexer; adding
        // `import_assembly` must not break `import` or `import_geometry`.
        let prog = parse_ok(
            "import \"a/b\";\nimport_geometry part \"vendor/p.stl\";\nimport_assembly asm \"vendor/a.step\";\n",
        );
        assert_eq!(prog.len(), 3);
        assert!(matches!(prog[0], Item::Import(_)));
        assert!(matches!(prog[1], Item::ImportGeometry(_)));
        match &prog[2] {
            Item::ImportAssembly(d) => {
                assert_eq!(d.name.node, "asm");
                assert_eq!(d.path.node, "vendor/a.step");
            }
            other => panic!("expected ImportAssembly, got {:?}", other),
        }
    }

    #[test]
    fn import_keyword_still_parses_after_adding_import_geometry() {
        // Adding `import_geometry` must not break the plain `import` item — they are
        // distinguished by the longest-match lexer.
        let prog = parse_ok("import \"a/b\";\nimport_geometry part \"vendor/p.stl\";\n");
        assert_eq!(prog.len(), 2);
        assert!(matches!(prog[0], Item::Import(_)));
        match &prog[1] {
            Item::ImportGeometry(d) => {
                assert_eq!(d.name.node, "part");
                assert_eq!(d.path.node, "vendor/p.stl");
            }
            other => panic!("expected ImportGeometry, got {:?}", other),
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
    fn parses_a_process_settings_block_and_a_settings_literal() {
        // W2: `process fdm { … };` carries settings; `part.process = fdm { … };`
        // reuses the struct-literal grammar for the per-part value.
        let prog = parse_ok(
            "fn main() { process fdm { infill: 0.2, perimeters: 3, running_clearance: 0.3mm, }; \
             let p = box(1mm, 1mm, 1mm); p.process = fdm { infill: 1.0 }; p.material = petg; }",
        );
        let Item::Fn(f) = &prog[0] else {
            panic!("expected fn")
        };
        match &f.body.stmts[0] {
            Stmt::Process {
                process, settings, ..
            } => {
                assert_eq!(process.node, "fdm");
                let names: Vec<&str> = settings.iter().map(|s| s.name.node.as_str()).collect();
                assert_eq!(names, ["infill", "perimeters", "running_clearance"]);
            }
            other => panic!("expected Process, got {other:?}"),
        }
        match &f.body.stmts[2] {
            Stmt::Assign { value, .. } => {
                assert!(matches!(value, Expr::StructLit { name, .. } if name.node == "fdm"))
            }
            other => panic!("expected Assign, got {other:?}"),
        }
        // The bare form keeps an empty settings list.
        let prog = parse_ok("fn main() { process fdm; }");
        let Item::Fn(f) = &prog[0] else {
            panic!("expected fn")
        };
        assert!(matches!(&f.body.stmts[0], Stmt::Process { settings, .. } if settings.is_empty()));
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
    fn parses_list_comprehensions() {
        // `[e for v in lo..hi]` and `[e for v in xs]` parse to Expr::ListComp; a plain
        // literal (incl. one element, a trailing comma) is still Expr::List.
        let prog = parse_ok(
            "fn f() { let a = [i * 2 for i in 0..n]; let b = [x + 1 for x in xs]; \
             let c = [a]; let d = [a, b,]; let e = [[j for j in 0..2] for i in 0..3]; }",
        );
        let stmts = match &prog[0] {
            Item::Fn(f) => &f.body.stmts,
            other => panic!("expected Fn, got {:?}", other),
        };
        let value = |i: usize| match &stmts[i] {
            Stmt::Let { value, .. } => value.clone(),
            other => panic!("expected Let, got {:?}", other),
        };
        match value(0) {
            Expr::ListComp { var, iter, .. } => {
                assert_eq!(var.node, "i");
                assert!(matches!(*iter, ForIter::Range { .. }));
            }
            other => panic!("expected ListComp, got {:?}", other),
        }
        match value(1) {
            Expr::ListComp { iter, .. } => assert!(matches!(*iter, ForIter::List(_))),
            other => panic!("expected ListComp, got {:?}", other),
        }
        assert!(matches!(value(2), Expr::List { ref elems, .. } if elems.len() == 1));
        assert!(matches!(value(3), Expr::List { ref elems, .. } if elems.len() == 2));
        match value(4) {
            Expr::ListComp { elem, .. } => assert!(matches!(*elem, Expr::ListComp { .. })),
            other => panic!("expected nested ListComp, got {:?}", other),
        }
        // A comprehension takes exactly one element expression.
        assert!(!parse_source("fn f() { let a = [x, y for i in 0..2]; }")
            .errors
            .is_empty());
    }

    #[test]
    fn nested_list_literals_parse_in_linear_time() {
        // The comprehension shares the first element's parse with the literal form, so
        // a 40-deep `[[[…]]]` is not 2^40 re-parses.
        let src = format!(
            "fn f() {{ let a = {}1{}; }}",
            "[".repeat(40),
            "]".repeat(40)
        );
        let t = std::time::Instant::now();
        let _ = parse_ok(&src);
        assert!(t.elapsed().as_secs_f64() < 5.0, "took {:?}", t.elapsed());
    }

    #[test]
    fn parses_list_literal() {
        // A non-empty list and an empty list both parse to Expr::List.
        let prog = parse_ok("fn f() { let xs = [a, b, c]; let ys = []; }");
        let stmts = match &prog[0] {
            Item::Fn(f) => &f.body.stmts,
            other => panic!("expected Fn, got {:?}", other),
        };
        match &stmts[0] {
            Stmt::Let { value, .. } => match value {
                Expr::List { elems, .. } => assert_eq!(elems.len(), 3),
                other => panic!("expected List, got {:?}", other),
            },
            other => panic!("expected Let, got {:?}", other),
        }
        match &stmts[1] {
            Stmt::Let { value, .. } => match value {
                Expr::List { elems, .. } => assert!(elems.is_empty()),
                other => panic!("expected empty List, got {:?}", other),
            },
            other => panic!("expected Let, got {:?}", other),
        }
    }

    #[test]
    fn parses_index() {
        // `xs[0]`, chained `m[i][j]`, and `f(xs)[0]` all parse via the postfix.
        let prog = parse_ok("fn f() { let a = xs[0]; let b = m[i][j]; let c = g(xs)[0]; }");
        let stmts = match &prog[0] {
            Item::Fn(f) => &f.body.stmts,
            other => panic!("expected Fn, got {:?}", other),
        };
        // a = xs[0]
        match &stmts[0] {
            Stmt::Let { value, .. } => match value {
                Expr::Index { base, .. } => match base.as_ref() {
                    Expr::Ident { name, .. } => assert_eq!(name, "xs"),
                    other => panic!("expected ident base, got {:?}", other),
                },
                other => panic!("expected Index, got {:?}", other),
            },
            other => panic!("expected Let, got {:?}", other),
        }
        // b = m[i][j]  -> Index whose base is itself an Index
        match &stmts[1] {
            Stmt::Let { value, .. } => match value {
                Expr::Index { base, .. } => {
                    assert!(matches!(base.as_ref(), Expr::Index { .. }));
                }
                other => panic!("expected Index, got {:?}", other),
            },
            other => panic!("expected Let, got {:?}", other),
        }
        // c = g(xs)[0]  -> Index whose base is a Call
        match &stmts[2] {
            Stmt::Let { value, .. } => match value {
                Expr::Index { base, .. } => {
                    assert!(matches!(base.as_ref(), Expr::Call { .. }));
                }
                other => panic!("expected Index, got {:?}", other),
            },
            other => panic!("expected Let, got {:?}", other),
        }
    }

    #[test]
    fn parses_list_type() {
        // `[Solid]` and the nested `[[Count]]` parse to TypeExpr::List.
        let prog = parse_ok("fn f() { let xs: [Solid] = a; let m: [[Count]] = b; }");
        let stmts = match &prog[0] {
            Item::Fn(f) => &f.body.stmts,
            other => panic!("expected Fn, got {:?}", other),
        };
        match &stmts[0] {
            Stmt::Let { ty, .. } => match ty.as_ref().unwrap() {
                TypeExpr::List { elem, .. } => {
                    assert!(matches!(elem.as_ref(), TypeExpr::Named { .. }));
                }
                other => panic!("expected List type, got {:?}", other),
            },
            other => panic!("expected Let, got {:?}", other),
        }
        match &stmts[1] {
            Stmt::Let { ty, .. } => match ty.as_ref().unwrap() {
                TypeExpr::List { elem, .. } => {
                    assert!(matches!(elem.as_ref(), TypeExpr::List { .. }));
                }
                other => panic!("expected nested List type, got {:?}", other),
            },
            other => panic!("expected Let, got {:?}", other),
        }
    }

    #[test]
    fn struct_field_of_list_type() {
        // A struct field may carry a list type — proving a List type reaches the
        // grammar position (struct field) that accepts `type_parser()`.
        let prog = parse_ok("struct S { xs: [Solid] }");
        match &prog[0] {
            Item::Struct(s) => {
                assert_eq!(s.fields.len(), 1);
                assert!(matches!(s.fields[0].ty, TypeExpr::List { .. }));
            }
            other => panic!("expected Struct, got {:?}", other),
        }
    }

    #[test]
    fn param_and_return_of_list_type() {
        // A list type is valid in param and return position too.
        let prog = parse_ok("fn f(xs: [Solid]) -> [Part] { return xs; }");
        match &prog[0] {
            Item::Fn(f) => {
                assert!(matches!(f.params[0].ty, TypeExpr::List { .. }));
                assert!(matches!(f.ret.as_ref().unwrap(), TypeExpr::List { .. }));
            }
            other => panic!("expected Fn, got {:?}", other),
        }
    }

    #[test]
    fn parse_error_localized_for_unclosed_bracket() {
        // `xs[0` (no closing `]`) is a localized parse error, never a panic.
        let res = parse_source("fn f() { let x = xs[0; }");
        assert!(!res.errors.is_empty(), "expected a parse error");
        assert_eq!(res.errors[0].code.as_deref(), Some("E0002"));
    }

    #[test]
    fn parses_spread_arg() {
        // `union(..xs)` — the spread is producible ONLY in call-argument position,
        // and yields a single positional `Expr::Spread` argument over `xs`.
        let stmts = stmts_of("fn f() { let s = union(..xs); }");
        let value = match &stmts[0] {
            Stmt::Let { value, .. } => value,
            other => panic!("expected Let, got {:?}", other),
        };
        match value {
            Expr::Call { args, .. } => {
                assert_eq!(args.len(), 1, "one spread argument");
                assert!(args[0].name.is_none(), "a spread arg is positional");
                match &args[0].value {
                    Expr::Spread { list, .. } => {
                        assert!(matches!(list.as_ref(), Expr::Ident { name, .. } if name == "xs"));
                    }
                    other => panic!("expected Spread, got {:?}", other),
                }
            }
            other => panic!("expected Call, got {:?}", other),
        }
    }

    #[test]
    fn spread_outside_arg_list_is_parse_error() {
        // A spread is producible ONLY by the `spread_arg` alternative inside an arg
        // list. `..xs` in any other position (a `let` value, a list element) is a
        // localized parse error E0002 — never silently accepted, never a panic.
        for src in [
            "fn f() { let x = ..xs; }",   // spread as a bare value
            "fn f() { let x = [..xs]; }", // spread inside a list literal
        ] {
            let res = parse_source(src);
            assert!(
                !res.errors.is_empty(),
                "a spread outside an arg list must be a parse error: {src:?}"
            );
            assert_eq!(
                res.errors[0].code.as_deref(),
                Some("E0002"),
                "expected E0002 for {src:?}, got {:?}",
                res.errors
            );
        }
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

    /// Helper: parse a single fn and return its body statements.
    fn stmts_of(src: &str) -> Vec<Stmt> {
        let prog = parse_ok(src);
        match &prog[0] {
            Item::Fn(f) => f.body.stmts.clone(),
            other => panic!("expected Fn, got {:?}", other),
        }
    }

    #[test]
    fn parses_if_else() {
        let stmts = stmts_of("fn f() { if a >= b { let x = 1; } else { let y = 2; } }");
        match &stmts[0] {
            Stmt::If {
                cond,
                then_block,
                else_block,
                ..
            } => {
                assert!(matches!(cond, Expr::Binary { .. }));
                assert_eq!(then_block.stmts.len(), 1);
                let eb = else_block.as_ref().expect("else block present");
                assert_eq!(eb.stmts.len(), 1);
            }
            other => panic!("expected If, got {:?}", other),
        }
    }

    #[test]
    fn parses_if_no_else() {
        let stmts = stmts_of("fn f() { if c { require(c); } }");
        match &stmts[0] {
            Stmt::If { else_block, .. } => assert!(else_block.is_none()),
            other => panic!("expected If, got {:?}", other),
        }
    }

    #[test]
    fn parses_else_if_chain() {
        // The grammar keeps `if`/`else` minimal: an `else` is followed by a
        // braced block, so an `else if` chain is written `else { if .. }`. The
        // else block then holds a single nested `if` statement.
        let stmts = stmts_of("fn f() { if a { let x = 1; } else { if b { let y = 2; } } }");
        match &stmts[0] {
            Stmt::If { else_block, .. } => {
                let eb = else_block.as_ref().expect("else present");
                assert_eq!(eb.stmts.len(), 1);
                assert!(matches!(eb.stmts[0], Stmt::If { .. }));
            }
            other => panic!("expected If, got {:?}", other),
        }
    }

    #[test]
    fn parses_for_range() {
        let stmts = stmts_of("fn f() { for i in 0..n { require(i); } }");
        match &stmts[0] {
            Stmt::For {
                var, iter, body, ..
            } => {
                assert_eq!(var.node, "i");
                assert!(matches!(iter, ForIter::Range { .. }));
                assert_eq!(body.stmts.len(), 1);
            }
            other => panic!("expected For, got {:?}", other),
        }
    }

    #[test]
    fn parses_for_list() {
        let stmts = stmts_of("fn f() { for x in xs { provide(x); } }");
        match &stmts[0] {
            Stmt::For { var, iter, .. } => {
                assert_eq!(var.node, "x");
                match iter {
                    ForIter::List(e) => assert!(matches!(e, Expr::Ident { .. })),
                    other => panic!("expected List iter, got {:?}", other),
                }
            }
            other => panic!("expected For, got {:?}", other),
        }
    }

    #[test]
    fn empty_body_for_over_ident_range_bound_parses() {
        // REGRESSION: `for i in 0..n { }` — an EMPTY body over an IDENTIFIER upper
        // bound. The for-iterable must use the no-struct grammar; otherwise the
        // trailing `{ }` is greedily parsed as an empty struct literal `n {}`,
        // swallowing the loop body and producing a spurious E0002. (All prior
        // for-range tests used a non-empty body or a literal int bound, which
        // dodge the struct-literal ambiguity.)
        let stmts = stmts_of("fn f() { for i in 0..n { } }");
        match &stmts[0] {
            Stmt::For { iter, body, .. } => {
                assert!(matches!(iter, ForIter::Range { .. }));
                assert!(
                    body.stmts.is_empty(),
                    "body should be the (empty) loop block"
                );
            }
            other => panic!("expected For, got {:?}", other),
        }
    }

    #[test]
    fn empty_body_for_over_list_ident_parses() {
        // REGRESSION: `for x in xs { }` — an EMPTY body over a bare list iterable.
        // Same struct-literal-vs-body ambiguity: `xs { }` must not parse as an
        // empty struct literal that eats the loop body.
        let stmts = stmts_of("fn f() { for x in xs { } }");
        match &stmts[0] {
            Stmt::For { iter, body, .. } => {
                match iter {
                    ForIter::List(e) => assert!(matches!(e, Expr::Ident { .. })),
                    other => panic!("expected List iter, got {:?}", other),
                }
                assert!(
                    body.stmts.is_empty(),
                    "body should be the (empty) loop block"
                );
            }
            other => panic!("expected For, got {:?}", other),
        }
    }

    #[test]
    fn empty_body_if_over_ident_comparison_parses() {
        // REGRESSION: `if flag > 0 { } else { }` — empty branch bodies. The
        // condition uses the no-struct grammar so the trailing `{ }` opens the
        // THEN body, not a struct literal.
        let stmts = stmts_of("fn f() { if a > b { } else { } }");
        match &stmts[0] {
            Stmt::If {
                then_block,
                else_block,
                ..
            } => {
                assert!(then_block.stmts.is_empty());
                assert!(else_block.as_ref().unwrap().stmts.is_empty());
            }
            other => panic!("expected If, got {:?}", other),
        }
    }

    #[test]
    fn struct_literal_still_parses_in_delimited_positions() {
        // The no-struct restriction applies ONLY to the OUTERMOST atom of a
        // for-iterable / if-condition. A struct literal inside any delimiter (here
        // a call argument) must still parse, even when that call sits in a for body.
        let stmts = stmts_of("fn f() { for i in 0..3 { provide(a, S { x: 1, y: 2 }); } }");
        match &stmts[0] {
            Stmt::For { body, .. } => {
                assert_eq!(body.stmts.len(), 1);
                // The argument struct literal survived parsing.
                match &body.stmts[0] {
                    Stmt::Expr { expr, .. } => assert!(matches!(expr, Expr::Call { .. })),
                    other => panic!("expected an expr stmt, got {:?}", other),
                }
            }
            other => panic!("expected For, got {:?}", other),
        }
    }

    #[test]
    fn parses_nested_for_in_if() {
        // Control flow nests: an `if` body may contain a `for` (the recursive
        // stmt parser).
        let stmts = stmts_of("fn f() { if c { for i in 0..3 { require(i); } } }");
        match &stmts[0] {
            Stmt::If { then_block, .. } => {
                assert!(matches!(then_block.stmts[0], Stmt::For { .. }));
            }
            other => panic!("expected If, got {:?}", other),
        }
    }

    #[test]
    fn parse_error_localized_for_unclosed_for_body() {
        // `for i in 0..3 {` (no closing `}`) is a localized parse error, no panic.
        let res = parse_source("fn f() { for i in 0..3 { }");
        assert!(!res.errors.is_empty(), "expected a parse error");
        assert_eq!(res.errors[0].code.as_deref(), Some("E0002"));
    }

    #[test]
    fn parses_tuple_literal() {
        // `(a, b)` parses to an `Expr::Tuple` with two elements.
        let stmts = stmts_of("fn f() { let t = (a, b); }");
        match &stmts[0] {
            Stmt::Let { value, .. } => match value {
                Expr::Tuple { elems, .. } => assert_eq!(elems.len(), 2),
                other => panic!("expected Tuple, got {:?}", other),
            },
            other => panic!("expected Let, got {:?}", other),
        }
    }

    #[test]
    fn paren_one_elem_is_grouping() {
        // `(a)` is a single-element paren: it collapses to the inner expression,
        // NOT a 1-tuple (a 1-paren is always grouping; tuples are arity >= 2).
        let stmts = stmts_of("fn f() { let g = (a); }");
        match &stmts[0] {
            Stmt::Let { value, .. } => {
                assert!(
                    matches!(value, Expr::Ident { .. }),
                    "expected the inner ident (grouping), got {:?}",
                    value
                );
            }
            other => panic!("expected Let, got {:?}", other),
        }
    }

    #[test]
    fn empty_parens_is_zero_tuple() {
        // `()` (zero elements) parses to an empty `Expr::Tuple`; the parser accepts
        // it and typeck rejects it (E0114). Here we only pin the parse shape.
        let stmts = stmts_of("fn f() { let z = (); }");
        match &stmts[0] {
            Stmt::Let { value, .. } => match value {
                Expr::Tuple { elems, .. } => assert!(elems.is_empty()),
                other => panic!("expected empty Tuple, got {:?}", other),
            },
            other => panic!("expected Let, got {:?}", other),
        }
    }

    #[test]
    fn parses_let_tuple() {
        // `let (a, b) = e;` parses to a `Stmt::LetTuple` binding two names.
        let stmts = stmts_of("fn f() { let (a, b) = e; }");
        match &stmts[0] {
            Stmt::LetTuple { names, ty, .. } => {
                assert_eq!(names.len(), 2);
                assert_eq!(names[0].node, "a");
                assert_eq!(names[1].node, "b");
                assert!(ty.is_none());
            }
            other => panic!("expected LetTuple, got {:?}", other),
        }
    }

    #[test]
    fn let_tuple_one_name_targeted_error() {
        // `let (a) = e;` is RECOGNIZED as a (degenerate) destructuring shape — it
        // parses to a one-name `LetTuple` and emits the TARGETED E0002 message
        // ("at least two names"), NOT a bare/generic E0002 pointing at `(`.
        let res = parse_source("fn f() { let (a) = e; }");
        assert!(!res.errors.is_empty(), "expected a parse error");
        assert_eq!(res.errors[0].code.as_deref(), Some("E0002"));
        assert!(
            res.errors
                .iter()
                .any(|e| e.message.contains("at least two names")),
            "expected the targeted 'at least two names' message, got: {:?}",
            res.errors
        );
        // The recovered node is still a one-name LetTuple (handled safely downstream).
        match &res.program[0] {
            Item::Fn(f) => match &f.body.stmts[0] {
                Stmt::LetTuple { names, .. } => assert_eq!(names.len(), 1),
                other => panic!("expected LetTuple, got {:?}", other),
            },
            other => panic!("expected Fn, got {:?}", other),
        }
    }

    #[test]
    fn parses_tuple_type() {
        // `(Solid, Solid)` parses to a `TypeExpr::Tuple` with two element types.
        let prog = parse_ok("fn f() { let p: (Solid, Solid) = e; }");
        let stmts = match &prog[0] {
            Item::Fn(f) => &f.body.stmts,
            other => panic!("expected Fn, got {:?}", other),
        };
        match &stmts[0] {
            Stmt::Let { ty, .. } => match ty.as_ref().unwrap() {
                TypeExpr::Tuple { elems, .. } => {
                    assert_eq!(elems.len(), 2);
                    assert!(matches!(elems[0], TypeExpr::Named { .. }));
                }
                other => panic!("expected Tuple type, got {:?}", other),
            },
            other => panic!("expected Let, got {:?}", other),
        }
    }

    #[test]
    fn parses_tuple_return_sig() {
        // A tuple type is valid in return position: `-> (Solid, Solid)`.
        let prog = parse_ok("fn f() -> (Solid, Solid) { return (a, b); }");
        match &prog[0] {
            Item::Fn(f) => match f.ret.as_ref().unwrap() {
                TypeExpr::Tuple { elems, .. } => assert_eq!(elems.len(), 2),
                other => panic!("expected Tuple return type, got {:?}", other),
            },
            other => panic!("expected Fn, got {:?}", other),
        }
    }

    #[test]
    fn param_of_tuple_type() {
        // A tuple type is valid in param position too — pinning that a Tuple type
        // reaches the node-matching `resolve_type_expr`, never the `name()` synthetic.
        let prog = parse_ok("fn f(p: (Solid, Solid)) -> Solid { return p; }");
        match &prog[0] {
            Item::Fn(f) => {
                assert!(matches!(f.params[0].ty, TypeExpr::Tuple { .. }));
            }
            other => panic!("expected Fn, got {:?}", other),
        }
    }

    #[test]
    fn parses_qualified_struct_types_and_literals() {
        // W7 B5: `lib::Seat` in every type position and as a struct literal.
        let prog = parse_ok(
            "struct H { s: lib::Seat }\n\
             fn f(s: lib::Seat, ss: [lib::Seat]) -> lib::Seat { return lib::Seat { d: 1mm, n: 2 }; }",
        );
        match &prog[0] {
            Item::Struct(st) => assert!(matches!(
                &st.fields[0].ty,
                TypeExpr::Path { module, name, .. } if module.node == "lib" && name.node == "Seat"
            )),
            other => panic!("expected Struct, got {:?}", other),
        }
        match &prog[1] {
            Item::Fn(f) => {
                assert!(matches!(f.params[0].ty, TypeExpr::Path { .. }));
                assert!(matches!(
                    &f.params[1].ty,
                    TypeExpr::List { elem, .. } if matches!(**elem, TypeExpr::Path { .. })
                ));
                assert!(matches!(f.ret, Some(TypeExpr::Path { .. })));
                match &f.body.stmts[0] {
                    Stmt::Return { value, .. } => assert!(matches!(
                        value,
                        Expr::StructLit { module: Some(m), name, fields, .. }
                            if m.node == "lib" && name.node == "Seat" && fields.len() == 2
                    )),
                    other => panic!("expected Return, got {:?}", other),
                }
            }
            other => panic!("expected Fn, got {:?}", other),
        }
    }

    #[test]
    fn a_qualified_path_before_a_body_brace_is_not_a_struct_literal() {
        // In a `for` iterable / `if` condition a trailing `{` opens the BODY — also after
        // a qualified path (`lib::xs`), exactly like after a bare name.
        let prog = parse_ok("fn main() { for x in lib::xs { emit x; } }");
        match &prog[0] {
            Item::Fn(f) => match &f.body.stmts[0] {
                Stmt::For { iter, body, .. } => {
                    assert!(matches!(iter, ForIter::List(Expr::Path { .. })));
                    assert_eq!(body.stmts.len(), 1);
                }
                other => panic!("expected For, got {:?}", other),
            },
            other => panic!("expected Fn, got {:?}", other),
        }
    }
}
