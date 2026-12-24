//! `W0540`: a text whose letters come out mirrored, under an odd number of `mirror`s. One along the
//! letters' own axis gives the same letters: it does not count while the text stands alone.

use std::collections::{BTreeMap, BTreeSet};

use super::raised;
use crate::assembly::{parts_of, Transform};
use crate::diag::{Diagnostic, Label};
use crate::ir::{Design, Profile, Shape, ShapeId, ShapeKind};
use crate::tree_walk::{copies, step, walk, Frame};

/// The most steps the walk to the texts takes over all parts. One more warning says that it ended there.
const WALK_BUDGET: usize = 1_000_000;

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

/// A text that stands alone: only moved, turned, mirrored and copied so far.
#[derive(Clone, Copy)]
struct Alone<'a> {
    text: ShapeId,
    content: &'a str,
    /// Which way the letters rise, `None` where that differs between the copies of a pattern.
    up: Option<[f64; 3]>,
    /// Whether the mirrors along `up` are odd in number, and the others.
    along: bool,
    across: bool,
    /// The first of the others.
    mirror: Option<ShapeId>,
}

impl Alone<'_> {
    /// The text under `shape`, `None` where it becomes part of something else.
    fn under(mut self, shape: &Shape) -> Option<Self> {
        let count = copies(shape)?;
        let same = |a: [f64; 3], b: [f64; 3]| a.iter().zip(b).all(|(a, b)| (a - b).abs() < 1e-9);
        let before = self.up;
        // The copies of a pattern rise alike if the first and the last do.
        let way = |k| Some(step(shape, k)?.apply_dir(before?));
        self.up = way(0).filter(|&up| count == 1 || way(count - 1).is_some_and(|w| same(w, up)));
        if matches!(shape.kind, ShapeKind::Mirror { .. }) {
            let ways = before.zip(self.up);
            if ways.is_some_and(|(before, up)| same(before, up.map(|c| -c))) {
                self.along ^= true;
            } else {
                self.across ^= true;
                self.mirror = self.mirror.or(Some(shape.id));
            }
        }
        Some(self)
    }

    /// The `mirror` that turns the letters round. One of each kind together only turn the text.
    fn mirrored(&self) -> Option<ShapeId> {
        self.mirror.filter(|_| self.across && !self.along)
    }
}

/// Every shape that is a text that stands alone.
fn alone(design: &Design) -> BTreeMap<ShapeId, Alone<'_>> {
    let mut found: BTreeMap<ShapeId, Alone> = BTreeMap::new();
    // The input of a shape comes before it.
    for shape in &design.shapes {
        let text = match raised(design, shape.id) {
            Some((text, _)) => Some(Alone {
                text: shape.id,
                content: &text.content,
                up: Some([0.0, 0.0, 1.0]),
                along: false,
                across: false,
                mirror: None,
            }),
            None => shape
                .inputs
                .first()
                .and_then(|input| found.get(input)?.under(shape)),
        };
        found.extend(text.map(|text| (shape.id, text)));
    }
    found
}

/// Which shapes have a text in their tree.
fn with_text(design: &Design) -> Vec<bool> {
    let mut found = vec![false; design.shapes.len()];
    // The inputs of a shape come before it.
    for shape in &design.shapes {
        let below = |input: &ShapeId| found.get(input.0).is_some_and(|&has| has);
        let has = raised(design, shape.id).is_some() || shape.inputs.iter().any(below);
        if let Some(slot) = found.get_mut(shape.id.0) {
            *slot = has;
        }
    }
    found
}

/// One warning per mirrored text in the parts of the deliverables `roots`, also where the same text
/// is in another part the right way round.
pub(crate) fn warnings(design: &Design, roots: &[ShapeId]) -> Vec<Diagnostic> {
    within(design, roots, WALK_BUDGET)
}

/// [`warnings`] in at most `budget` steps.
fn within(design: &Design, roots: &[ShapeId], mut budget: usize) -> Vec<Diagnostic> {
    let mut found: Vec<Diagnostic> = Vec::new();
    if !design
        .profiles
        .iter()
        .any(|p| matches!(p, Profile::Text(_)))
    {
        return found;
    }
    let (alone, with_text) = (alone(design), with_text(design));
    // What was looked at under which `mirror`, in all parts: copies of a part share their shapes.
    let mut seen = BTreeSet::new();
    let mut told = BTreeSet::new();
    let span = |id: ShapeId| design.shapes[id.0].span;
    for part in parts_of(design, roots) {
        if design.is_reference(part) {
            continue;
        }
        let whole = walk(design, part, Reflected(None), &mut budget, |id, at| {
            if !seen.insert((id, at.0.map(span))) {
                return false;
            }
            let Some(text) = alone.get(&id) else {
                return with_text.get(id.0) == Some(&true);
            };
            if let Some(mirror) = at.0.xor(text.mirrored()) {
                if told.insert((span(text.text), text.content, span(mirror))) {
                    found.push(mirrored(design, text.text, text.content, mirror));
                }
            }
            false
        });
        if !whole {
            found.push(not_all_looked_at(design, part));
            break;
        }
    }
    found
}

/// That the walk ended in `part`.
fn not_all_looked_at(design: &Design, part: ShapeId) -> Diagnostic {
    Diagnostic::warning(
        "whether texts come out mirrored is not known from this part on: the design has too many places \
         to look at",
        design.shapes[part.0].span,
    )
    .with_code("W0540")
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
    // does it, and no other text is; fails_when=a rotation, a second mirror or one along the letters'
    // axis counts, or a pattern, a tool or a second copy hides one; why_new=W0540 is new; seam=tree_walk::walk; no_claim=letters
    // that look the same mirrored (`O`, `8`) are told too
    #[test]
    fn only_an_odd_number_of_mirrors_warns() {
        let once = "mirror(letters(\"L\"), 1, 0, 0)";
        let part = "mirror(tag(\"P\"), 0, 1, 0)";
        let round = "mirror(circular_pattern(rotate(letters(\"Z\"), 0, 1, 0, 90deg), 2, 90mm, datum_z()), 1, 0, 0)";
        for (main, want) in [
            ("emit tag(\"A\");".to_string(), vec![]),
            (format!("emit {once};"), vec![("L", once)]),
            // The part mirrored as a whole.
            (format!("emit {part};"), vec![("P", part)]),
            (
                format!("emit move(rotate({part}, 0, 0, 1, 90deg), 5mm, 0mm, 0mm);"),
                vec![("P", part)],
            ),
            // Texts of parts that share it, and parts without a text between them.
            (
                format!("let m = {part}; emit assembly(box(1mm, 1mm, 1mm), move(m, 1mm, 0mm, 0mm), m);"),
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
            // Along the letters' own axis, the text alone: the same letters.
            ("emit mirror(letters(\"Z\"), 0, 0, 1);".to_string(), vec![]),
            (
                "emit cut(box(60mm, 20mm, 3mm), move(mirror(letters(\"Z\"), 0, 0, -2), 0mm, 0mm, 6mm));"
                    .to_string(),
                vec![],
            ),
            (
                "emit mirror(rotate(letters(\"Z\"), 1, 0, 0, 90deg), 0, 1, 0);".to_string(),
                vec![],
            ),
            (
                "emit mirror(circular_pattern(letters(\"Z\"), 3, 90mm, datum_z()), 0, 0, 1);"
                    .to_string(),
                vec![],
            ),
            // It changes nothing for the other mirrors.
            (
                format!("emit mirror(mirror({once}, 0, 0, 1), 0, 0, 1);"),
                vec![("L", once)],
            ),
            (
                "emit mirror(fuse(box(60mm, 20mm, 3mm), mirror(letters(\"Z\"), 0, 0, 1)), 1, 0, 0);"
                    .to_string(),
                vec![(
                    "Z",
                    "mirror(fuse(box(60mm, 20mm, 3mm), mirror(letters(\"Z\"), 0, 0, 1)), 1, 0, 0)",
                )],
            ),
            // On other material, or not along the axis of every copy.
            (
                "emit mirror(tag(\"Z\"), 0, 0, 1);".to_string(),
                vec![("Z", "mirror(tag(\"Z\"), 0, 0, 1)")],
            ),
            (
                format!("emit {round};"),
                vec![("Z", round)],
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

    // Value: protects=a check ends soon whatever the patterns count, with the same warnings, and one
    // that ends early says so; fails_when=every copy is followed though all are alike, or the end of
    // the budget is silent; why_new=the walk had no end of its own; seam=tree_walk::walk; no_claim=
    // the time of the kernel
    #[test]
    fn large_patterns_cost_nothing_and_the_end_of_the_walk_is_told() {
        // The letters on a part, and alone.
        let ring = |s: &str| {
            format!(
                "[mirror(circular_pattern(linear_pattern({s}, 200000, 9mm, datum_z()), 200000, 90mm, \
                 datum_z()), 1, 0, 0) for i in 0..1000]"
            )
        };
        let many = format!(
            "let (a, b) = (tag(\"A\"), letters(\"B\")); emit assembly(..{}, ..{});",
            ring("a"),
            ring("b")
        );
        let start = std::time::Instant::now();
        let found = mirrored(&many);
        let found: Vec<&str> = found.iter().map(|(text, _)| text.as_str()).collect();
        assert_eq!(found, ["A", "B"]);
        assert!(start.elapsed().as_secs() < 30, "{:?}", start.elapsed());

        let made = compile(
            "fn tag(t: Text) -> Solid {
                 let letters = extrude(text_profile(t, 5mm), 1mm, datum_z());
                 return fuse(box(60mm, 20mm, 3mm), move(letters, 30mm, 10mm, 2.8mm));
             }
             fn main() { process fdm; emit mirror(tag(\"A\"), 1, 0, 0); emit mirror(tag(\"B\"), 1, 0, 0); }",
        );
        let design = made.design.expect("a design");
        let roots: Vec<_> = made.emits.iter().filter_map(|e| e.shape).collect();
        let told = |budget| {
            let found = super::within(&design, &roots, budget).into_iter();
            found.map(|d| d.message).collect::<Vec<_>>()
        };
        let whole = told(super::WALK_BUDGET);
        assert_eq!(whole.len(), 2);
        // Four steps a part: the mirror, the fuse, the box and the text.
        assert_eq!(told(8), whole);
        for budget in 4..8 {
            let found = told(budget);
            assert_eq!(found[0], whole[0]);
            assert!(
                found[1].contains("is not known from this part on"),
                "{found:?}"
            );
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
