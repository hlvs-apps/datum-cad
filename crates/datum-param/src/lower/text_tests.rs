//! The lowering of a text and the scripts it becomes, on the stub backend of [`super::tests`].

use std::collections::BTreeSet;

use datum_core::ir::Profile;
use datum_core::text::Edge;

use super::cx::LowerCx;
use super::part::lower_part;
use super::tests::{codes, compiled, constructs, documents_part, part, Describing};
use crate::model::*;
use crate::target::{EmitOptions, Scope};
use crate::targets::fusion::{emit_calls, sync, MAX_CALL_BYTES};

/// The letters of every sketch of the part that holds some.
fn letters(m: &ParamModel) -> Vec<&TextProfile> {
    m.components[0]
        .features
        .iter()
        .filter_map(|f| match &f.kind {
            FeatureKind::Sketch(s) => s.letters.as_deref(),
            _ => None,
        })
        .collect()
}

// Value: protects=a text is native sketches whose place and depth follow the parameters, and the
// W0910 names the parameters its letters do not follow; fails_when=the text is frozen, or a
// parameter behind a letter is not named; seam=lower_part; no_claim=the geometry
// (datum-occt/tests/param_replay.rs)
#[test]
fn a_text_is_drawn_and_names_what_its_letters_do_not_follow() {
    let (m, d) = part(
        "d: Length = 8mm, h: Length = 5mm, x: Length = 20mm, depth: Length = 1mm",
        "return cut(box(60mm, 20mm, d), move(extrude(text_profile(label(\"Ø\", d), h), depth, z), \
         x, 10mm, d - depth));",
    );
    let built = ["primitive", "sketch", "extrude", "move", "combine"];
    assert_eq!(constructs(&m), built);
    let [text] = letters(&m)[..] else {
        panic!("one sketch of letters")
    };
    assert_eq!((text.letters.len(), text.shapes.len()), (4, 3), "{text:?}");
    let FeatureKind::Extrude { distance, .. } = m.components[0].features[2].kind else {
        panic!("an extrude")
    };
    assert_eq!(m.arena.display(distance), "depth");
    assert_eq!(codes(&d), ["W0910"]);
    assert_eq!(
        d[0].message,
        "the text \"Ø8mm\" is exported with the letters it has now: they do not follow parameters \
         `d`, `h` — a change of them needs a re-export"
    );
    assert_eq!(m.fixed.len(), 1);
    assert_eq!(m.fixed[0].depends_on, ["d", "h"]);
    assert!(m.params.iter().all(|p| !p.structural), "{:?}", m.params);

    let (m, d) = part("", "return extrude(text_profile(\"M6\", 5mm), 1mm, z);");
    assert_eq!((codes(&d).len(), m.fixed.len()), (0, 0));
}

// Value: protects=a size made from the width of a text is exported at its value with a W0910 that
// names the parameters behind the text, also where rounding hides them; fails_when=the export keeps
// an old size without a word; seam=lower_part; no_claim=which numbers hold a width
// (datum-core/src/param/bind_tests.rs)
#[test]
fn a_size_from_the_width_of_a_text_is_said_to_be_held() {
    let (m, d) = part(
        "d: Length = 8mm, h: Length = 10mm",
        "return box(text_width(label(d / 25.4mm, \"in\"), 5mm) + 4mm, h, 2mm);",
    );
    assert_eq!(codes(&d), ["W0910"]);
    assert!(
        d[0].message
            .contains("holds the width of a text with the letters it has now: it does not follow"),
        "{}",
        d[0].message
    );
    assert_eq!(m.fixed.len(), 1);
    assert_eq!(m.fixed[0].depends_on, ["d"]);
    assert!(m.params.iter().all(|p| !p.structural), "{:?}", m.params);
}

/// A text lowered after `change` has been at its outlines: what no builder makes from a source.
fn changed(change: impl Fn(&mut TextProfile)) -> (ParamModel, Vec<String>) {
    let src = "fn main() { process fdm; emit p(); }\n\
               fn p(d: Length = 8mm) -> Solid {\n\
               return extrude(text_profile(label(\"II\", d), 5mm), 1mm, datum_z()); }";
    let (mut c, r) = compiled(src);
    for p in &mut c.design.as_mut().expect("a design").profiles {
        if let Profile::Text(text) = p {
            change(text);
        }
    }
    let mut b = Describing::default();
    let mut cx = LowerCx::new(&c, &r, &mut b, "p").expect("cx");
    let comp = cx.builder.component("p", ComponentRole::Made);
    lower_part(&mut cx, comp, c.root.expect("root")).expect("lowered");
    let (m, d) = cx.finish().expect("model");
    (m, d.into_iter().map(|d| d.message).collect())
}

// Value: protects=letters a sketch cannot hold exactly are a frozen body that says why and names the
// parameters behind them; fails_when=a Bézier edge is dropped or drawn as a line, or two letters
// that touch become areas Fusion joins; why_new=the technical lettering makes neither;
// seam=PartLowerer::letters; no_claim=the frozen body itself (fusion_frozen_edit.rs)
#[test]
fn letters_a_sketch_cannot_hold_are_frozen() {
    let curved = |t: &mut TextProfile| {
        t.shapes[0].areas[0].outer.vertices[0].edge = Edge::Quad {
            control: (9.0, 9.0),
        };
    };
    let touching = |t: &mut TextProfile| t.letters[1].at = t.letters[0].at;
    for (change, why) in [
        (&curved as &dyn Fn(&mut TextProfile), "Bézier curves"),
        (
            &touching,
            "its letters are not apart: area 2 touches or overlaps area 1",
        ),
    ] {
        let (m, d) = changed(change);
        assert_eq!(constructs(&m), ["frozen"]);
        let [message] = &d[..] else { panic!("{d:?}") };
        assert!(message.contains(why), "{message}");
        assert!(
            message.contains("does not follow parameter `d`"),
            "{message}"
        );
        assert!(m.components[0].bodies.len() == 1 && m.fixed.is_empty());
    }
}

/// 256 characters, every printable one of ASCII and some more among them.
fn long() -> String {
    let all: Vec<char> = ('!'..='~').chain("ÄÖÜäöüß×±°Øµ".chars()).collect();
    all.iter().cycle().take(256).collect()
}

// Value: protects=a text of 256 letters goes to Fusion in calls within its limit, every shape sent
// once; fails_when=a sketch of letters is too large for a call, or needs a statement of another
// one; seam=lower_part + emit_calls; no_claim=Fusion's time for it (FUSION.md §4.3)
#[test]
fn a_long_text_is_sent_in_calls_within_the_limit_and_every_shape_once() {
    let body = format!(
        "return cut(box(1200mm, 20mm, 3mm), move(extrude(text_profile(\"{}\", 5mm), 1mm, z), x, \
         10mm, 2mm));",
        long().replace('\\', "\\\\").replace('"', "\\\"")
    );
    let (m, _) = part("x: Length = 600mm", &body);
    let sketches = letters(&m);
    let drawn: usize = sketches.iter().map(|t| t.letters.len()).sum();
    assert_eq!(drawn, 256);
    let options = EmitOptions {
        scope: Scope::Component(ComponentId(0)),
        ..EmitOptions::default()
    };
    let files = emit_calls(&m, &options, MAX_CALL_BYTES).expect("emits");
    assert!(files.len() > 1);
    let mut names = Vec::new();
    for f in &files {
        assert!(
            f.contents.len() <= MAX_CALL_BYTES,
            "{} {}",
            f.path,
            f.contents.len()
        );
        let found = f.contents.split("const G_").skip(1);
        names.extend(found.filter_map(|s| s.split(&[' ', '='][..]).next()));
    }
    let distinct: BTreeSet<&str> = names.iter().copied().collect();
    let shapes: usize = sketches.iter().map(|t| t.shapes.len()).sum();
    assert_eq!((names.len(), distinct.len()), (shapes, shapes));
}

// Value: protects=a changed text, height or place is another structure of the part's document, so
// `fusion-push` edits the saved document; a parameter's value alone is not; fails_when=the letters
// are masked as values a parameter moves, or a shape that changes where it stands keeps the
// statement that draws it; seam=documents export + sync::structure_masking; no_claim=Fusion itself
#[test]
fn a_changed_text_is_another_structure() {
    let label = |text: &str, height: &str, x: &str, depth: &str| {
        let body = format!(
            "return cut(box(60mm, 20mm, 3mm), move(extrude(text_profile(\"{text}\", {height}), \
             depth, z), {x}, 10mm, 3mm - depth));"
        );
        documents_part(&format!("depth: Length = {depth}"), &body)
    };
    let (scripts, base) = label("M6", "5mm", "20mm", "1mm");
    for (text, height, x) in [
        ("M8", "5mm", "20mm"),
        ("M6", "6mm", "20mm"),
        ("M6", "5mm", "21mm"),
    ] {
        assert_ne!(label(text, height, x, "1mm").1, base, "{text} {height} {x}");
    }
    assert_eq!(label("M6", "5mm", "20mm", "2mm").1, base);
    let main = sync::structure_text(scripts.last().expect("a script"));
    assert!(
        main.contains("letters(") && !main.contains("function letters("),
        "{main}"
    );
}

// Value: protects=letters are drawn where constants take them, their depth and start following the
// parameters, and a place that follows a parameter stays a move; fails_when=the parameter's part of
// the place is dropped with the move, which the replay of the model cannot see; seam=fold::plan +
// the writer; no_claim=Fusion itself (FUSION.md §4.3)
#[test]
fn a_place_that_follows_a_parameter_stays_a_move() {
    let build = |x: &str| {
        let body = format!(
            "return cut(box(60mm, 20mm, 3mm), move(extrude(text_profile(\"I\", 5mm), depth, z), \
             {x}, 10mm, 3mm - depth));"
        );
        let (scripts, _) = documents_part("depth: Length = 1mm, x: Length = 20mm", &body);
        sync::structure_text(&scripts.concat())
    };
    let (fixed, moved) = (build("20mm"), build("x + 5mm"));
    assert!(!fixed.contains("translate(root"), "{fixed}");
    assert!(moved.contains("translate(root"), "{moved}");
    // `letters(sketch, [[shape, u, v]], …)`
    let place = |text: &str| -> Vec<f64> {
        let row = text.split("letters(").nth(1).expect("letters");
        let row = row.split(']').next().expect("a row");
        let at = row.split(',').skip(2).map(|v| v.trim().parse());
        at.collect::<Result<_, _>>().expect("numbers")
    };
    let (a, b) = (place(&fixed), place(&moved));
    assert!((a[0] - b[0] - 20.0).abs() < 1e-9 && (a[1] - b[1] - 10.0).abs() < 1e-9);
}
