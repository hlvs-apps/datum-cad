//! String literals: what stands between the quotes, read and written.
//!
//! A backslash starts one of four escapes: `\"` (a quote), `\\` (a backslash), `\n` (a new line)
//! and `\t` (a tab). The same rule holds for every string: texts, part names and import paths. A
//! path holds no new line and no tab, so there those two are refused (`E0541`).

use crate::diag::{Diagnostic, Label};
use crate::span::{Span, Spanned};
use crate::token::Token;

/// The character after the backslash, and the one the pair stands for.
const ESCAPES: [(char, char); 4] = [('"', '"'), ('\\', '\\'), ('n', '\n'), ('t', '\t')];

/// One character of a literal as written.
struct Written {
    /// Where it starts (for an escape: its backslash), from the start of the body.
    at: usize,
    ch: char,
    /// Whether `ch` follows a backslash.
    escaped: bool,
}

/// The characters of `body`, the text between the quotes.
fn written(body: &str) -> impl Iterator<Item = Written> + '_ {
    let mut chars = body.char_indices();
    std::iter::from_fn(move || {
        let (at, ch) = chars.next()?;
        let next = (ch == '\\').then(|| chars.next()).flatten();
        Some(Written {
            at,
            ch: next.map_or(ch, |(_, c)| c),
            escaped: next.is_some(),
        })
    })
}

/// Whether a string after `tokens` is an import path.
fn is_path(tokens: &[Spanned<Token>]) -> bool {
    let node = |back: usize| tokens.iter().rev().nth(back).map(|t| &t.node);
    match node(0) {
        Some(Token::Import) => true,
        Some(Token::Ident(_)) => {
            matches!(
                node(1),
                Some(Token::ImportGeometry | Token::ImportAssembly | Token::ImportFont)
            )
        }
        _ => false,
    }
}

/// The text of the literal whose `body` starts at byte `start` of the source and which follows
/// `tokens`, with its first wrong escape, if it has one.
pub(crate) fn read(
    body: &str,
    start: usize,
    tokens: &[Spanned<Token>],
) -> (String, Option<Diagnostic>) {
    if !body.contains('\\') {
        return (body.to_string(), None);
    }
    let path = is_path(tokens);
    let mut text = String::with_capacity(body.len());
    let mut wrong = None;
    for w in written(body) {
        let stands_for = ESCAPES.iter().find(|(c, _)| *c == w.ch).map(|(_, t)| *t);
        let bad = match stands_for {
            _ if !w.escaped => None,
            None => Some(format!(
                "{} is no escape: in a string only `\\\"` (a quote), `\\\\` (a backslash), \
                 `\\n` (a new line) and `\\t` (a tab) start with a backslash{}",
                if w.ch.is_control() {
                    format!("a backslash before U+{:04X}", u32::from(w.ch))
                } else {
                    format!("`\\{}`", w.ch)
                },
                if path { "; write paths with `/`" } else { "" }
            )),
            Some(c @ ('\n' | '\t')) if path => Some(format!(
                "`\\{}` is a {} here, and a path has none: write paths with `/`",
                w.ch,
                if c == '\n' { "new line" } else { "tab" }
            )),
            Some(_) => None,
        };
        if let (None, Some(message)) = (&wrong, bad) {
            let at = Span::new(start + w.at, start + w.at + 1);
            wrong = Some(Diagnostic::error(message, at).with_code("E0541"));
        }
        text.push(stands_for.filter(|_| w.escaped).unwrap_or(w.ch));
    }
    (text, wrong)
}

/// The byte of the last escaped quote of `body`, which starts at byte `start` of the source.
pub(crate) fn last_escaped_quote(body: &str, start: usize) -> Option<usize> {
    let quotes = written(body).filter(|w| w.escaped && w.ch == '"');
    quotes.last().map(|w| start + w.at)
}

/// A string that is not closed on its line: `body` runs from byte `start`, after the opening quote,
/// to the end of the line. `earlier` is an escaped quote of a string before it on that line.
pub(crate) fn unclosed(body: &str, start: usize, earlier: Option<usize>) -> Diagnostic {
    const BACKSLASH: &str = "a backslash at the end of a string is written `\\\\`";
    let two = |at: usize| Span::new(at, at + 2);
    if let Some(at) = last_escaped_quote(body, start) {
        return Diagnostic::error(
            format!("the string is not closed: this quote is escaped (`\\\"`); {BACKSLASH}"),
            two(at),
        )
        .with_code("E0541");
    }
    let open = Diagnostic::error(
        "the string is not closed: its closing `\"` stands on the same line (a new line in a text \
         is written `\\n`)",
        Span::new(start - 1, start),
    )
    .with_code("E0001");
    match earlier {
        Some(at) => open.with_label(Label::new(
            two(at),
            format!("this quote is escaped and closes nothing; {BACKSLASH}"),
        )),
        None => open,
    }
}

/// `text` as a literal, quotes included.
pub(crate) fn quote(text: &str) -> String {
    let mut out = String::with_capacity(text.len() + 2);
    out.push('"');
    for c in text.chars() {
        match ESCAPES.iter().find(|(_, t)| *t == c) {
            Some((after, _)) => out.extend(['\\', *after]),
            None => out.push(c),
        }
    }
    out.push('"');
    out
}

#[cfg(test)]
mod tests {
    use super::quote;
    use crate::lexer::lex;
    use crate::token::Token;

    /// The strings of `source`, and the code and the marked bytes of each error.
    fn strings(source: &str) -> (Vec<String>, Vec<(String, String)>) {
        let lexed = lex(source);
        let texts = lexed.tokens.into_iter().filter_map(|t| match t.node {
            Token::Str(s) => Some(s),
            _ => None,
        });
        let errors = lexed.errors.into_iter().map(|d| {
            let marked = &source[d.span.start..d.span.end];
            (
                d.code.unwrap_or_default(),
                format!("{}:{marked}", d.span.start),
            )
        });
        (texts.collect(), errors.collect())
    }

    #[test]
    fn the_four_escapes_stand_for_their_character() {
        let (texts, errors) = strings(r#""\"" "\\" "a\nb\tc" "\\n" "\\\"" "ä\\ö" "" "//\"//""#);
        assert_eq!(
            texts,
            ["\"", "\\", "a\nb\tc", "\\n", "\\\"", "ä\\ö", "", "//\"//"]
        );
        assert!(errors.is_empty(), "{errors:?}");
    }

    #[test]
    fn a_wrong_escape_is_marked_at_its_backslash() {
        let backslash = |at: usize| ("E0541".to_string(), format!("{at}:\\"));
        // The first wrong one of a string, behind characters of several bytes, after a right one.
        for (source, at) in [
            (r#""\q""#, 1),
            (r#""Maß \ä \q""#, 6),
            (r#""\\\"\a""#, 5),
            (r#""it\'s""#, 3),
            (r#""\N""#, 1),
        ] {
            assert_eq!(strings(source).1, [backslash(at)], "{source}");
        }
        // The rest of the file is still read.
        let (texts, errors) = strings("\"a\\qb\" \"c\"");
        assert_eq!((texts, errors.len()), (vec!["aqb".into(), "c".into()], 1));
    }

    #[test]
    fn a_path_has_no_new_line_and_no_tab() {
        for (source, at) in [
            (r#"import "lib\teil";"#, 11),
            (r#"import "a\\b\new";"#, 12),
            (r#"import_geometry g "C:\temp";"#, 21),
            (r#"import_assembly a "x\n";"#, 20),
            (r#"import_font f "fonts\new.ttf";"#, 20),
        ] {
            let errors = strings(source).1;
            assert_eq!(errors, [("E0541".into(), format!("{at}:\\"))], "{source}");
        }
        // Escapes a path may have, and a text after an import.
        let (texts, errors) = strings(r#"import "a \"b\" \\c"; let t = "\n";"#);
        assert_eq!(texts, ["a \"b\" \\c", "\n"]);
        assert!(errors.is_empty(), "{errors:?}");
    }

    #[test]
    fn a_string_ends_on_its_line() {
        // An escaped quote closes nothing; what follows the line is read as before.
        let (texts, errors) = strings("\"a\\\";\n\"b\"");
        assert_eq!(texts, ["b"]);
        assert_eq!(errors, [("E0541".into(), "2:\\\"".into())]);
        let (texts, errors) = strings("\"ä // no comment\r\n\"b\" // a comment");
        assert_eq!(texts, ["b"]);
        assert_eq!(errors, [("E0001".into(), "0:\"".into())]);
        assert_eq!(strings("\"").1, [("E0001".into(), "0:\"".into())]);
        assert_eq!(strings("\"\\").1, [("E0001".into(), "0:\"".into())]);

        // The quote that was meant to close an earlier string of the line is named too.
        let labels = |source: &str| -> Vec<usize> {
            let errors = lex(source).errors;
            assert_eq!(errors.len(), 1, "{source}");
            errors[0].labels.iter().map(|l| l.span.start).collect()
        };
        assert_eq!(labels(r#"f("a\", "b")"#), [4]);
        assert_eq!(labels("f(\"\\\"\")\n \"b"), [0usize; 0]);
    }

    #[test]
    fn a_quoted_text_reads_back() {
        for text in [
            "",
            "M6",
            "2\"",
            "a\\",
            "\\n",
            "x\ty\nz",
            "Säge \"\\\" ß",
            "\r",
        ] {
            let (texts, errors) = strings(&quote(text));
            assert_eq!(texts, [text]);
            assert!(errors.is_empty(), "{errors:?}");
        }
    }
}
