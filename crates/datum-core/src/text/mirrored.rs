//! `W0540`: a text whose letters come out mirrored, under an odd number of `mirror`s.

use std::collections::BTreeSet;

use super::raised;
use crate::assembly::{parts_of, Transform};
use crate::diag::{Diagnostic, Label};
use crate::ir::{Design, Profile, Shape, ShapeId, ShapeKind};
use crate::tree_walk::{walk, Frame};

/// The `mirror` that turns the letters round here, if one does: two cancel out.
#[derive(Clone, Copy)]
struct Reflected(Option<ShapeId>);

impl Frame for Reflected {
    type Key = bool;

    fn key(&self) -> bool {
        self.0.is_some()
    }

    fn below(&self, shape: &Shape, _step: Option<Transform>) -> Self {
        match (&shape.kind, self.0) {
            (ShapeKind::Mirror { .. }, None) => Reflected(Some(shape.id)),
            (ShapeKind::Mirror { .. }, Some(_)) => Reflected(None),
            _ => *self,
        }
    }
}

/// One warning per mirrored text in the parts of the deliverables `roots`, also where the same text
/// is in another part the right way round.
pub(crate) fn warnings(design: &Design, roots: &[ShapeId]) -> Vec<Diagnostic> {
    let mut found: Vec<Diagnostic> = Vec::new();
    if !design
        .profiles
        .iter()
        .any(|p| matches!(p, Profile::Text(_)))
    {
        return found;
    }
    // What was looked at under which `mirror`, in all parts: copies of a part share their shapes.
    let mut seen = BTreeSet::new();
    let mut told = BTreeSet::new();
    let span = |id: ShapeId| design.shapes[id.0].span;
    for part in parts_of(design, roots) {
        if design.is_reference(part) {
            continue;
        }
        // A shape is visited at most twice, so the walk needs no other end.
        let mut budget = usize::MAX;
        walk(design, part, Reflected(None), &mut budget, |id, at| {
            if !seen.insert((id, at.0.map(span))) {
                return false;
            }
            let Some((text, _)) = raised(design, id) else {
                return true;
            };
            if let Some(mirror) = at.0 {
                if told.insert((span(id), text.content.as_str(), span(mirror))) {
                    found.push(mirrored(design, id, &text.content, mirror));
                }
            }
            false
        });
    }
    found
}

fn mirrored(design: &Design, text: ShapeId, content: &str, mirror: ShapeId) -> Diagnostic {
    Diagnostic::warning(
        format!(
            "the text {content:?} comes out mirrored: put it on the part after the `mirror`, or \
             mirror the text once more"
        ),
        design.shapes[text.0].span,
    )
    .with_code("W0540")
    .with_label(Label::new(
        design.shapes[mirror.0].span,
        "this `mirror` turns its letters round",
    ))
}

#[cfg(test)]
mod tests {
    use crate::pipeline::compile;

    /// The mirrored texts of `main` and, for each, the source its two spans show.
    fn mirrored(main: &str) -> Vec<(String, String)> {
        let source = format!(
            "fn letters(t: Text) -> Solid {{
                 return move(extrude(text_profile(t, 5mm), 1mm, datum_z()), 30mm, 10mm, 2.8mm);
             }}
             fn tag(t: Text) -> Solid {{ return fuse(box(60mm, 20mm, 3mm), letters(t)); }}
             fn main() {{ process fdm; {main} }}"
        );
        let result = compile(&source);
        assert!(!result.has_errors(), "{main}: {:?}", result.diagnostics);
        let shown = |s: crate::span::Span| source[s.start..s.end].to_string();
        result
            .diagnostics
            .iter()
            .filter(|d| d.code.as_deref() == Some("W0540"))
            .map(|d| {
                assert_eq!(d.severity, crate::diag::Severity::Warning);
                assert!(shown(d.span).starts_with("extrude(text_profile(t"), "{d:?}");
                let content = d.message.split('"').nth(1).expect("the text").to_string();
                (content, shown(d.labels[0].span))
            })
            .collect()
    }

    // Value: protects=a text that cannot be read on the finished part is told, with the mirror that
    // does it, and no other text is; fails_when=a rotation or a second mirror counts, or a pattern, a
    // tool or a second copy hides one; why_new=W0540 is new; seam=tree_walk::walk; no_claim=letters
    // that look the same mirrored (`O`, `8`) are told too
    #[test]
    fn only_an_odd_number_of_mirrors_warns() {
        let once = "mirror(letters(\"L\"), 1, 0, 0)";
        let part = "mirror(tag(\"P\"), 0, 1, 0)";
        for (main, want) in [
            ("emit tag(\"A\");".to_string(), vec![]),
            (format!("emit {once};"), vec![("L", once)]),
            // The part mirrored as a whole.
            (format!("emit {part};"), vec![("P", part)]),
            (
                format!("emit move(rotate({part}, 0, 0, 1, 90deg), 5mm, 0mm, 0mm);"),
                vec![("P", part)],
            ),
            // Twice, in one plane or in two.
            (format!("emit mirror({once}, 1, 0, 0);"), vec![]),
            (
                format!("emit mirror(move({once}, 9mm, 0mm, 0mm), 0, 0, 1);"),
                vec![],
            ),
            // Three times: the one next to the text.
            (
                format!("emit mirror(mirror({once}, 0, 1, 0), 1, 0, 0);"),
                vec![("L", once)],
            ),
            // On the underside, to be read from below.
            (
                "emit rotate(tag(\"A\"), 1, 0, 0, 180deg);".to_string(),
                vec![],
            ),
            // A mirrored tool on the mirrored side.
            (
                format!("emit cut(mirror(box(60mm, 20mm, 3mm), 1, 0, 0), {once});"),
                vec![("L", once)],
            ),
            (
                format!("emit linear_pattern({once}, 3, 9mm, datum_z());"),
                vec![("L", once)],
            ),
            (
                format!("emit circular_pattern({once}, 3, 90mm, datum_z());"),
                vec![("L", once)],
            ),
            // A left and a right one: the same text right and mirrored.
            (
                "let right = tag(\"R\"); emit assembly(right, mirror(right, 1, 0, 0));".to_string(),
                vec![("R", "mirror(right, 1, 0, 0)")],
            ),
            // Two deliverables, and one text in both.
            (
                format!("let m = {part}; emit m; emit move(m, 1mm, 0mm, 0mm); emit {once};"),
                vec![("P", part), ("L", once)],
            ),
            // What no deliverable has, or what is only there to look at.
            (format!("let unused = {once}; emit tag(\"A\");"), vec![]),
            (
                format!("emit assembly(tag(\"A\"), reference({part}));"),
                vec![],
            ),
        ] {
            let found = mirrored(&main);
            let found: Vec<_> = (found.iter())
                .map(|(t, m)| (t.as_str(), m.as_str()))
                .collect();
            assert_eq!(found, want, "{main}");
        }
    }

    // Value: protects=the texts of a part are looked at once, not once for each of its mirrored copies;
    // fails_when=the time grows with the number of copies: a sign with 1,800 texts in 20,000 copies
    // took a minute; why_new=no other test has many copies; no_claim=copies that share no shapes
    #[test]
    fn many_mirrored_copies_take_no_longer_than_one() {
        let told = |copies: usize| {
            let source = format!(
                "fn main() {{
                     process fdm;
                     let texts = [extrude(text_profile(label(i), 5mm), 1mm, datum_z()) for i in 0..800];
                     let sign = cut(box(9mm, 9mm, 9mm), union(..texts));
                     emit union(..[mirror(move(sign, 9mm * k, 0mm, 0mm), 1, 0, 0) for k in 0..{copies}]);
                 }}"
            );
            let result = compile(&source);
            let roots: Vec<_> = result.emits.iter().filter_map(|e| e.shape).collect();
            let design = result.design.expect("a design");
            // The shortest of five, on a machine that has other work too.
            let times = (0..5).map(|_| {
                let began = std::time::Instant::now();
                assert_eq!(super::warnings(&design, &roots).len(), 800);
                began.elapsed()
            });
            times.min().expect("five times")
        };
        let (one, many) = (told(1), told(100));
        assert!(many < 10 * one, "{many:?}, one copy {one:?}");
    }
}
