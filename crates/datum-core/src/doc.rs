//! DOC COMMENTS: the `///` comments that DESCRIBE a parameter (LANGUAGE.md §1.1).
//!
//! The lexer skips every `//` comment but records it ([`crate::lexer::Comment`]); this pass
//! attaches the `///` ones to what they describe, after the parse, by position:
//!
//! - a function parameter (`fn f(/// … \n w: Length = 3mm)`), defaulted or not;
//! - a struct field (`struct Cfg { /// … \n tb: Length }`) — it also describes the
//!   constructor parameter of the same name when the constructor has none of its own;
//! - a module `context` declaration (`/// … \n context c: Cfg = cfg();`) — the
//!   description of the group of parameters the context flattens into.
//!
//! Two placements, never both for one item (`E0960`):
//!
//! - LEADING: the `///` lines in the gap directly before the item (only whitespace and
//!   comments between them and its first token), joined by spaces;
//! - TRAILING: a `///` on the same line right after the item's last token (or the `,` /
//!   `;` that ends it): `tb: Length = 3mm, /// Dicke der Bretter`.
//!
//! A trailing `///` always belongs to the item that ends before it on its line, never to
//! the next one. A `///` anywhere else (before a `fn`, a `struct`, a statement) is an
//! ordinary comment, as before. A plain `//` comment never describes anything: ordinary
//! comments stay private notes and never reach an export.

use crate::ast::{Item, Program};
use crate::diag::Diagnostic;
use crate::lexer::Comment;
use crate::span::Span;

/// A token's span and whether it is a `,` / `;` (what may end a described item).
#[derive(Clone, Copy, Debug)]
pub struct Tok {
    pub span: Span,
    pub sep: bool,
}

/// The token view [`attach`] needs, from the lexed tokens.
pub fn toks(tokens: &[crate::span::Spanned<crate::token::Token>]) -> Vec<Tok> {
    use crate::token::Token;
    tokens
        .iter()
        .map(|t| Tok {
            span: t.span,
            sep: matches!(t.node, Token::Comma | Token::Semi),
        })
        .collect()
}

/// Attach the doc comments of one source file to `program`'s parameters, struct fields and
/// contexts (spans of `tokens`, `comments` and `program` index the same text). Returns the
/// `E0960` diagnostics (an item described twice).
pub fn attach(program: &mut Program, tokens: &[Tok], comments: &[Comment]) -> Vec<Diagnostic> {
    let docs: Vec<&Comment> = comments.iter().filter(|c| c.doc).collect();
    if docs.is_empty() {
        return Vec::new();
    }
    // Every describable item's span, in source order, with a slot for its text.
    let mut items: Vec<(Span, String, &mut Option<String>)> = Vec::new();
    for item in program.iter_mut() {
        match item {
            Item::Fn(f) => {
                for p in f.params.iter_mut().filter(|p| !p.context) {
                    items.push((p.span, p.name.node.clone(), &mut p.doc));
                }
            }
            Item::Struct(s) => {
                for fl in s.fields.iter_mut() {
                    items.push((fl.span, fl.name.node.clone(), &mut fl.doc));
                }
            }
            Item::Context(c) => items.push((c.span, c.name.node.clone(), &mut c.doc)),
            _ => {}
        }
    }
    let mut errors = Vec::new();
    // Which doc comments a TRAILING placement claimed (by index into `docs`).
    let mut claimed = vec![false; docs.len()];
    let mut trailing: Vec<Option<usize>> = vec![None; items.len()];
    for (k, (span, _, _)) in items.iter().enumerate() {
        // The item's last token, then a separator right after it.
        let last = tokens.partition_point(|t| t.span.end < span.end);
        if tokens.get(last).is_none_or(|t| t.span.end != span.end) {
            continue;
        }
        let mut end = span.end;
        if let Some(t) = tokens.get(last + 1).filter(|t| t.sep) {
            end = t.span.end;
        }
        let next = tokens
            .iter()
            .find(|t| t.span.start >= end)
            .map_or(usize::MAX, |t| t.span.start);
        // The first comment after `end`, on the same line.
        if let Some(i) = comments
            .iter()
            .position(|c| c.span.start >= end && c.span.end <= next)
        {
            let c = &comments[i];
            if c.trailing && c.doc {
                if let Some(d) = docs.iter().position(|d| d.span == c.span) {
                    claimed[d] = true;
                    trailing[k] = Some(d);
                }
            }
        }
    }
    for (k, (span, name, slot)) in items.iter_mut().enumerate() {
        let first = tokens.partition_point(|t| t.span.start < span.start);
        if tokens.get(first).is_none_or(|t| t.span.start != span.start) {
            continue;
        }
        let prev_end = if first == 0 {
            0
        } else {
            tokens[first - 1].span.end
        };
        let leading: Vec<usize> = (0..docs.len())
            .filter(|&d| {
                !claimed[d] && docs[d].span.start >= prev_end && docs[d].span.end <= span.start
            })
            .collect();
        let lead_text = join(leading.iter().map(|&d| docs[d].text.as_str()));
        let trail_text = trailing[k].and_then(|d| join(std::iter::once(docs[d].text.as_str())));
        match (lead_text, trail_text) {
            (Some(_), Some(_)) => {
                let at = trailing[k].map_or(*span, |d| docs[d].span);
                errors.push(
                    Diagnostic::error(
                        format!(
                            "`{name}` is described twice: by the `///` lines above it and by \
                             the `///` after it on its line — keep one of them"
                        ),
                        at,
                    )
                    .with_code("E0960"),
                );
            }
            (Some(t), None) | (None, Some(t)) => **slot = Some(t),
            (None, None) => {}
        }
    }
    errors
}

/// The description the doc lines make: each line trimmed, empty ones dropped, joined by one
/// space (`None` when nothing is left).
fn join<'a>(lines: impl Iterator<Item = &'a str>) -> Option<String> {
    let parts: Vec<&str> = lines.map(str::trim).filter(|l| !l.is_empty()).collect();
    (!parts.is_empty()).then(|| parts.join(" "))
}

#[cfg(test)]
mod tests {
    use crate::ast::Item;

    fn parsed(src: &str) -> (crate::ast::Program, Vec<crate::diag::Diagnostic>) {
        let r = crate::parser::parse_source(src);
        (r.program, r.errors)
    }

    fn param_docs(p: &crate::ast::Program, f: &str) -> Vec<(String, Option<String>)> {
        p.iter()
            .find_map(|i| match i {
                Item::Fn(d) if d.name.node == f => Some(
                    d.params
                        .iter()
                        .map(|q| (q.name.node.clone(), q.doc.clone()))
                        .collect(),
                ),
                _ => None,
            })
            .unwrap_or_default()
    }

    #[test]
    fn leading_and_trailing_doc_comments_describe_parameters() {
        let src = "/// the function (no parameter's)\n\
                   pub fn cfg(\n\
                       /// Dicke der Schalbretter\n\
                       /// (innen, je Turmseite)\n\
                       tb: Length = 3mm,\n\
                       ty: Length = 3mm, /// Dicke des Jochs\n\
                       ll: Length = 14mm, // ordinary note, never exported\n\
                       hub: Length /// last one, no comma\n\
                   ) -> Length { return tb; }\n";
        let (p, errs) = parsed(src);
        assert!(errs.is_empty(), "{errs:?}");
        assert_eq!(
            param_docs(&p, "cfg"),
            vec![
                (
                    "tb".into(),
                    Some("Dicke der Schalbretter (innen, je Turmseite)".into())
                ),
                ("ty".into(), Some("Dicke des Jochs".into())),
                ("ll".into(), None),
                ("hub".into(), Some("last one, no comma".into())),
            ]
        );
    }

    #[test]
    fn a_trailing_doc_belongs_to_the_item_before_it_not_the_next() {
        let (p, errs) = parsed("fn f(a: Length, /// about a\n b: Length) {}\n");
        assert!(errs.is_empty(), "{errs:?}");
        assert_eq!(
            param_docs(&p, "f"),
            vec![("a".into(), Some("about a".into())), ("b".into(), None)]
        );
    }

    #[test]
    fn struct_fields_and_contexts_carry_their_doc() {
        let src = "pub struct Cfg {\n  /// Brettdicke\n  tb: Length,\n  ty: Length, /// Jochdicke\n  ll: Length, // plain\n}\n\
                   pub fn cfg(tb: Length = 3mm, ty: Length = 3mm, ll: Length = 14mm) -> Cfg { return Cfg { tb: tb, ty: ty, ll: ll }; }\n\
                   /// Maschinenkonfiguration\ncontext c: Cfg = cfg();\n";
        let (p, errs) = parsed(src);
        assert!(errs.is_empty(), "{errs:?}");
        let fields: Vec<Option<String>> = p
            .iter()
            .find_map(|i| match i {
                Item::Struct(s) => Some(s.fields.iter().map(|f| f.doc.clone()).collect()),
                _ => None,
            })
            .unwrap();
        assert_eq!(
            fields,
            vec![Some("Brettdicke".into()), Some("Jochdicke".into()), None]
        );
        let ctx = p.iter().find_map(|i| match i {
            Item::Context(c) => Some(c.doc.clone()),
            _ => None,
        });
        assert_eq!(ctx, Some(Some("Maschinenkonfiguration".into())));
        // `cfg`'s one-line parameters have no doc of their own
        assert!(param_docs(&p, "cfg").iter().all(|(_, d)| d.is_none()));
    }

    #[test]
    fn described_twice_is_e0960() {
        let (_, errs) = parsed("fn f(\n /// above\n w: Length, /// after\n) {}\n");
        assert_eq!(errs.len(), 1, "{errs:?}");
        assert_eq!(errs[0].code.as_deref(), Some("E0960"));
        assert!(errs[0].message.contains("`w` is described twice"));
    }

    #[test]
    fn doc_comments_elsewhere_stay_ordinary_comments() {
        let src = "/// a function\nfn f(w: Length) -> Length {\n  /// inside\n  let x = w; /// after a statement\n  return x;\n}\n////\n";
        let (p, errs) = parsed(src);
        assert!(errs.is_empty(), "{errs:?}");
        assert_eq!(param_docs(&p, "f"), vec![("w".into(), None)]);
    }
}
