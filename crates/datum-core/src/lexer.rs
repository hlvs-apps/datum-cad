//! The lexer: source text -> `Vec<Spanned<Token>>` plus lex-error diagnostics.
//!
//! Built on `logos`. Whitespace and `//` line comments are skipped by the
//! `Token` derive. Any byte that matches no rule produces a localized lex-error
//! [`Diagnostic`]; the lexer NEVER panics on bad input.
//!
//! The lexer also performs one tiny post-processing step: it normalizes the
//! `Number`/`Int` distinction. `logos` longest-match means `17` matches the
//! `Number` regex (with an empty unit), so we re-classify a unit-less,
//! dot-less numeric slice as [`Token::Int`] to keep `Count` literals distinct.
//! It also resolves the escapes of a string (`string_lit.rs`).

use crate::diag::Diagnostic;
use crate::span::{Span, Spanned};
use crate::string_lit::{last_escaped_quote, unclosed};
use crate::token::Token;
use logos::Logos;

/// The result of lexing: the token stream and any lex errors encountered.
///
/// Even when there are errors, `tokens` holds everything that *did* lex, so the
/// parser can attempt recovery and report further (or fewer) errors.
pub struct LexResult {
    pub tokens: Vec<Spanned<Token>>,
    pub errors: Vec<Diagnostic>,
    /// Every `//` line comment, in source order (the parser never sees them; the
    /// doc-comment pass [`crate::doc`] reads the `///` ones).
    pub comments: Vec<Comment>,
}

/// One `//` line comment the lexer skipped.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Comment {
    /// From the first `/` to the end of the line (the newline excluded).
    pub span: Span,
    /// A DOC comment: `///` not followed by a fourth `/` (`////` is an ordinary comment,
    /// as in Rust).
    pub doc: bool,
    /// Whether a token stands before it on the same line (`tb: Length = 3mm, /// …`),
    /// else it is on a line of its own.
    pub trailing: bool,
    /// The text after the `//` / `///`, one leading space and trailing whitespace taken
    /// off.
    pub text: String,
}

/// The line comments in the skipped text `gap` = `source[start..]` (whitespace and
/// comments only); `trailing` whether a token ends before `start` on the same line.
fn gap_comments(
    source: &str,
    start: usize,
    end: usize,
    mut trailing: bool,
    out: &mut Vec<Comment>,
) {
    let gap = source.get(start..end).unwrap_or("");
    let mut i = 0;
    while i < gap.len() {
        let rest = &gap[i..];
        if rest.starts_with('\n') {
            trailing = false;
            i += 1;
        } else if rest.starts_with("//") {
            let len = rest.find('\n').unwrap_or(rest.len());
            let raw = &rest[..len];
            let doc = raw.starts_with("///") && !raw.starts_with("////");
            let body = if doc { &raw[3..] } else { &raw[2..] };
            let body = body.strip_prefix(' ').unwrap_or(body).trim_end();
            out.push(Comment {
                span: Span::new(start + i, start + i + len),
                doc,
                trailing,
                text: body.to_string(),
            });
            i += len;
        } else {
            i += rest.chars().next().map_or(1, char::len_utf8);
        }
    }
}

/// Re-classify a raw `Number(text)` token. If `text` has no decimal point and
/// no unit suffix, it is a bare integer (`Count`) and becomes [`Token::Int`].
/// Otherwise it stays a [`Token::Number`] carrying the original text.
fn classify_number(text: String) -> Token {
    let (num, unit) = crate::units::split_unit(&text);
    if unit.is_empty() && !num.contains('.') {
        Token::Int(text)
    } else {
        Token::Number(text)
    }
}

/// Check a classified numeric token for an out-of-range magnitude. Returns
/// `Some(message)` if the literal cannot be represented (a `Number` whose
/// magnitude — or its canonical conversion, e.g. `kN` → N — overflows `f64`, or
/// an `Int` that overflows `i64`), else `None`.
///
/// This is what upholds the untrusted-input contract for numeric literals:
/// a 300-digit magnitude is rejected with a localized error rather than being
/// silently coerced to `f64::INFINITY` / `0`.
fn range_error(token: &Token) -> Option<String> {
    match token {
        Token::Number(text) => {
            // Out of range if the magnitude itself overflows, OR if its conversion
            // to the canonical unit does (`kN`/`GPa` scale by 1000).
            let (num, unit) = crate::units::split_unit(text);
            match num.parse::<f64>() {
                Ok(v) if v.is_finite() && crate::units::quantity_from_literal(v, unit).is_ok() => {
                    None
                }
                _ => Some(format!("numeric literal `{}` is out of range", text)),
            }
        }
        Token::Int(text) => match text.parse::<i64>() {
            Ok(_) => None,
            Err(_) => Some(format!("integer literal `{}` is out of range", text)),
        },
        _ => None,
    }
}

/// Lex `source` into tokens. Bad input yields error diagnostics, not panics.
pub fn lex(source: &str) -> LexResult {
    let mut tokens = Vec::new();
    let mut errors = Vec::new();
    let mut comments = Vec::new();
    // The end of the previous token (or lex error): the text between it and the next one
    // is whitespace and comments.
    let mut prev_end: Option<usize> = None;
    // The last escaped quote of a string so far.
    let mut escaped_quote: Option<usize> = None;

    let mut lexer = Token::lexer(source);
    while let Some(result) = lexer.next() {
        let range = lexer.span();
        let span = Span::new(range.start, range.end);
        gap_comments(
            source,
            prev_end.unwrap_or(0),
            range.start,
            prev_end.is_some(),
            &mut comments,
        );
        prev_end = Some(range.end);
        match result {
            Ok(token) => {
                // Normalize the Number/Int boundary so `17` is an Int even
                // though it also matches the Number regex.
                let token = match token {
                    Token::Number(text) => classify_number(text),
                    Token::Str(body) => {
                        let start = range.start + 1;
                        escaped_quote = last_escaped_quote(&body, start).or(escaped_quote);
                        let (text, wrong) = crate::string_lit::read(&body, start, &tokens);
                        errors.extend(wrong);
                        Token::Str(text)
                    }
                    other => other,
                };
                // Reject out-of-range numeric literals with a localized
                // diagnostic rather than letting a non-finite f64 (or a
                // saturated/zero i64) silently poison the IR. We still push the
                // token so the parser can structure the rest of the program; the
                // recorded error makes the program rejected.
                if let Some(message) = range_error(&token) {
                    errors.push(Diagnostic::error(message, span).with_code("E0004"));
                }
                tokens.push(Spanned::new(token, span));
            }
            // A string without its closing quote: the rest of the line is its text.
            Err(()) if source[range.start..].starts_with('"') => {
                let line_end = |at: usize| source[at..].find('\n').map_or(source.len(), |n| at + n);
                let (start, end) = (range.start + 1, line_end(range.start));
                lexer.bump(end.saturating_sub(range.end));
                prev_end = Some(end.max(range.end));
                let earlier = escaped_quote.filter(|&q| line_end(q) == end);
                errors.push(unclosed(&source[start..end], start, earlier));
            }
            Err(()) => {
                // An unrecognized byte / lex failure. Localize it.
                let snippet = source.get(range.clone()).unwrap_or("");
                let message = if snippet.is_empty() {
                    "unexpected character".to_string()
                } else {
                    format!("unexpected character `{}`", snippet)
                };
                errors.push(Diagnostic::error(message, span).with_code("E0001"));
            }
        }
    }

    gap_comments(
        source,
        prev_end.unwrap_or(0),
        source.len(),
        prev_end.is_some(),
        &mut comments,
    );

    LexResult {
        tokens,
        errors,
        comments,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Helper: lex and assert there were no lex errors, returning just the
    /// token payloads (dropping spans) for compact assertions.
    fn lex_kinds(src: &str) -> Vec<Token> {
        let res = lex(src);
        assert!(
            res.errors.is_empty(),
            "unexpected lex errors: {:?}",
            res.errors
        );
        res.tokens.into_iter().map(|t| t.node).collect()
    }

    #[test]
    fn keywords_and_punctuation() {
        let toks =
            lex_kinds("import pub fn struct let return process emit context { } ( ) :: : ; , . ->");
        assert_eq!(
            toks,
            vec![
                Token::Import,
                Token::Pub,
                Token::Fn,
                Token::Struct,
                Token::Let,
                Token::Return,
                Token::Process,
                Token::Emit,
                Token::Context,
                Token::LBrace,
                Token::RBrace,
                Token::LParen,
                Token::RParen,
                Token::ColonColon,
                Token::Colon,
                Token::Semi,
                Token::Comma,
                Token::Dot,
                Token::Arrow,
            ]
        );
    }

    #[test]
    fn brackets_lex_as_distinct_tokens() {
        // `[` and `]` are the list delimiters (types, literals, indexing).
        let toks = lex_kinds("[ ] xs [ 0 ]");
        assert_eq!(
            toks,
            vec![
                Token::LBracket,
                Token::RBracket,
                Token::Ident("xs".into()),
                Token::LBracket,
                Token::Int("0".into()),
                Token::RBracket,
            ]
        );
    }

    #[test]
    fn colon_colon_beats_colon() {
        // `::` is one token, longest-match over `:`.
        let toks = lex_kinds("a::b : c");
        assert_eq!(
            toks,
            vec![
                Token::Ident("a".into()),
                Token::ColonColon,
                Token::Ident("b".into()),
                Token::Colon,
                Token::Ident("c".into()),
            ]
        );
    }

    // Value: protects=the reference lists every word that cannot be a name; fails_when=a new keyword is
    // not in LANGUAGE.md §1.2, or a listed one is none; why_new=nothing held the two together
    #[test]
    fn the_reference_lists_every_reserved_word() {
        let language = include_str!("../../../LANGUAGE.md");
        let listed = language
            .split("### 1.2 Reserved words")
            .nth(1)
            .and_then(|section| section.split("```").nth(1))
            .expect("the list");
        let mut listed: Vec<&str> = listed.split_whitespace().collect();
        let mut words: Vec<&str> = include_str!("token.rs")
            .lines()
            .filter_map(|line| line.trim().strip_prefix("#[token(\"")?.strip_suffix("\")]"))
            .filter(|word| word.starts_with(|c: char| c.is_ascii_lowercase()))
            .collect();
        listed.sort_unstable();
        words.sort_unstable();
        assert_eq!(listed, words);
    }

    #[test]
    fn string_literal_for_import_path() {
        // A double-quoted import path lexes as a single Str with quotes stripped.
        let toks = lex_kinds(r#"import "gears/drivetrain";"#);
        assert_eq!(
            toks,
            vec![
                Token::Import,
                Token::Str("gears/drivetrain".into()),
                Token::Semi,
            ]
        );
    }

    #[test]
    fn operators_longest_match() {
        // >= must beat >, <= must beat <, == must beat =.
        let toks = lex_kinds(">= > <= < == = + - * /");
        assert_eq!(
            toks,
            vec![
                Token::Ge,
                Token::Gt,
                Token::Le,
                Token::Lt,
                Token::EqEq,
                Token::Eq,
                Token::Plus,
                Token::Minus,
                Token::Star,
                Token::Slash,
            ]
        );
    }

    #[test]
    fn numbers_units_and_counts() {
        // 2.0mm and 20deg are unit-suffixed Numbers; 17 is a bare Int; 2.0 is a
        // unit-less Number (has a dot).
        let toks = lex_kinds("2.0mm 20deg 6.0mm 17 2.0 0.2mm");
        assert_eq!(
            toks,
            vec![
                Token::Number("2.0mm".into()),
                Token::Number("20deg".into()),
                Token::Number("6.0mm".into()),
                Token::Int("17".into()),
                Token::Number("2.0".into()),
                Token::Number("0.2mm".into()),
            ]
        );
    }

    #[test]
    fn identifiers_and_reserved_callees() {
        // Fit classes (H7, g6), process idents (fdm), and reserved callees all
        // lex as plain identifiers; the checker special-cases them later.
        let toks = lex_kinds("H7 g6 fdm require ensure obligation provide connect gear");
        assert_eq!(
            toks,
            vec![
                Token::Ident("H7".into()),
                Token::Ident("g6".into()),
                Token::Ident("fdm".into()),
                Token::Ident("require".into()),
                Token::Ident("ensure".into()),
                Token::Ident("obligation".into()),
                Token::Ident("provide".into()),
                Token::Ident("connect".into()),
                Token::Ident("gear".into()),
            ]
        );
    }

    #[test]
    fn comments_and_whitespace_skipped() {
        let toks = lex_kinds("fn // this is a comment\n  module");
        assert_eq!(toks, vec![Token::Fn, Token::Ident("module".into())]);
    }

    #[test]
    fn line_comments_are_recorded_doc_and_trailing() {
        let src = "/// Dicke der Bretter\n//// not doc\nfn f( // plain\n  tb: Length = 3mm, /// Brett \u{e4}\n) {}\n///";
        let res = lex(src);
        assert!(res.errors.is_empty());
        let c: Vec<(bool, bool, &str)> = res
            .comments
            .iter()
            .map(|c| (c.doc, c.trailing, c.text.as_str()))
            .collect();
        assert_eq!(
            c,
            vec![
                (true, false, "Dicke der Bretter"),
                (false, false, "// not doc"),
                (false, true, "plain"),
                (true, true, "Brett \u{e4}"),
                (true, false, ""),
            ]
        );
        // spans cover the comment text exactly
        assert_eq!(
            &src[res.comments[0].span.start..res.comments[0].span.end],
            "/// Dicke der Bretter"
        );
        // a `//` inside a string is no comment
        let res = lex(r#"import "a//b"; // c"#);
        assert_eq!(res.comments.len(), 1);
        assert_eq!(res.comments[0].text, "c");
    }

    #[test]
    fn reference_snippet_let_line() {
        // A v2 let line: `let pitch_d: Length = 2.0mm;`
        let res = lex("let pitch_d: Length = 2.0mm;");
        assert!(res.errors.is_empty());
        let kinds: Vec<Token> = res.tokens.iter().map(|t| t.node.clone()).collect();
        assert_eq!(
            kinds,
            vec![
                Token::Let,
                Token::Ident("pitch_d".into()),
                Token::Colon,
                Token::Ident("Length".into()),
                Token::Eq,
                Token::Number("2.0mm".into()),
                Token::Semi,
            ]
        );
        // And spans must point at the right bytes.
        assert_eq!(res.tokens[0].span, Span::new(0, 3)); // `let`
        assert_eq!(res.tokens[5].span, Span::new(22, 27)); // `2.0mm`
    }

    #[test]
    fn out_of_range_numeric_literal_is_a_localized_lex_error() {
        // A ~300-digit magnitude overflows f64; the lexer must localize it as an
        // out-of-range error rather than letting it become f64::INFINITY.
        let big = "9".repeat(320);
        let res = lex(&format!("let x: Length = {big}.0mm;"));
        assert_eq!(res.errors.len(), 1, "exactly one out-of-range error");
        assert!(res.errors[0].message.contains("out of range"));
        assert_eq!(res.errors[0].code.as_deref(), Some("E0004"));
    }

    #[test]
    fn out_of_range_integer_literal_is_a_localized_lex_error() {
        // A 31-digit integer overflows i64; reject rather than saturate to 0.
        let res = lex("let n: Count = 9999999999999999999999999999999;");
        assert_eq!(res.errors.len(), 1, "exactly one out-of-range error");
        assert!(res.errors[0].message.contains("out of range"));
    }

    #[test]
    fn range_does_not_eat_the_dot() {
        // THE subtlest interaction: `0..3` must lex as Int("0"), DotDot, Int("3").
        // The `Number` regex requires `[0-9]+` AFTER the `\.`; after `0.` comes
        // `.` (not a digit), so the fraction group fails, logos backtracks to `0`
        // (reclassified Int), then `..` as DotDot.
        let toks = lex_kinds("0..3");
        assert_eq!(
            toks,
            vec![
                Token::Int("0".into()),
                Token::DotDot,
                Token::Int("3".into())
            ]
        );
    }

    #[test]
    fn float_range_lexes_as_number_dotdot_number() {
        // A float range lexes as Number, DotDot, Number; typeck later rejects a
        // non-Count range via E0111.
        let toks = lex_kinds("1.5..2.5");
        assert_eq!(
            toks,
            vec![
                Token::Number("1.5".into()),
                Token::DotDot,
                Token::Number("2.5".into()),
            ]
        );
    }

    #[test]
    fn brackets_and_keywords() {
        // The new control-flow tokens lex distinctly.
        let toks = lex_kinds("[ ] if else for in");
        assert_eq!(
            toks,
            vec![
                Token::LBracket,
                Token::RBracket,
                Token::If,
                Token::Else,
                Token::For,
                Token::In,
            ]
        );
    }

    #[test]
    fn for_is_now_reserved() {
        // Documents the backward-incompat: `for` is a reserved word, not an ident.
        let res = lex("let for = 1;");
        assert!(res.errors.is_empty());
        let kinds: Vec<Token> = res.tokens.iter().map(|t| t.node.clone()).collect();
        assert_eq!(
            kinds,
            vec![
                Token::Let,
                Token::For,
                Token::Eq,
                Token::Int("1".into()),
                Token::Semi,
            ]
        );
    }

    #[test]
    fn lex_error_is_localized_not_panic() {
        // `@` matches no rule -> one localized lex error, no panic, other tokens
        // still lexed.
        let res = lex("fn @ module");
        assert_eq!(res.errors.len(), 1);
        assert_eq!(res.errors[0].span, Span::new(3, 4));
        // The valid tokens around the error still come through.
        let kinds: Vec<Token> = res.tokens.iter().map(|t| t.node.clone()).collect();
        assert_eq!(kinds, vec![Token::Fn, Token::Ident("module".into())]);
    }

    #[test]
    fn every_unit_suffix_lexes_as_one_number_token() {
        // The `Number` regex in token.rs must spell exactly `units::UNIT_SUFFIXES`:
        // every suffix in the table lexes JOINED to its digits (both integer and
        // fractional forms), never as a number followed by an identifier.
        for u in &crate::units::UNIT_SUFFIXES {
            for text in [format!("20{}", u.suffix), format!("2.5{}", u.suffix)] {
                let toks = lex_kinds(&text);
                assert_eq!(toks, vec![Token::Number(text.clone())], "`{text}`");
            }
        }
        let toks = lex_kinds("20N 2.5kN 30MPa 2GPa");
        assert_eq!(
            toks,
            vec![
                Token::Number("20N".into()),
                Token::Number("2.5kN".into()),
                Token::Number("30MPa".into()),
                Token::Number("2GPa".into()),
            ]
        );
        // A suffix is not a prefix match on a longer word: `2Nx` is `2N` then `x`.
        assert_eq!(
            lex_kinds("2Nx"),
            vec![Token::Number("2N".into()), Token::Ident("x".into())]
        );
    }

    #[test]
    fn a_literal_whose_canonical_conversion_overflows_is_e0004() {
        // 1e307 is a finite f64, but 1e307 kN = 1e310 N is not: rejected at lex
        // time like any other out-of-range literal, never an infinite Force.
        let big = format!("1{}", "0".repeat(307));
        let res = lex(&format!("let f: Force = {big}kN;"));
        assert_eq!(res.errors.len(), 1, "exactly one out-of-range error");
        assert_eq!(res.errors[0].code.as_deref(), Some("E0004"));
        // The same magnitude in the canonical unit is fine.
        assert!(lex(&format!("let f: Force = {big}N;")).errors.is_empty());
    }
}
