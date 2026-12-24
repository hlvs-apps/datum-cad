//! The lowering of a text and the scripts it becomes, on the stub backend of [`super::tests`].

use std::collections::BTreeSet;

use datum_core::ir::Profile;
use datum_core::text::Edge;
use datum_core::units::Quantity;

use super::cx::LowerCx;
use super::part::lower_part;
use super::tests::{codes, compiled, constructs, documents_part, part, Describing};
use crate::model::*;
use crate::target::{EmitOptions, Scope};
use crate::targets::fusion::writer::{DocumentWriter, Stamps};
use crate::targets::fusion::{documents, emit_calls, sync, MAX_CALL_BYTES};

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

/// A plate as wide as `w` with the number `n` in it. Every one measures the same.
fn numbered(n: u32, w: &str) -> ParamModel {
    let params = format!("n: Count = {n}, w: Length = {w}");
    let body = "return cut(box(w, 12mm, 3mm), move(extrude(text_profile(label(n), 6mm), 2mm, z), \
                w / 2, 6mm, 2.4mm));";
    let mut m = part(&params, body).0;
    m.components[0].expect = Some(PartExpect {
        solids: 1,
        volume: 1070.0,
        area: 990.0,
        min: [0.0; 3],
        max: [30.0, 12.0, 3.0],
        turning: 0.0,
        threads: 0,
    });
    m
}

/// The stamps of the letters the document of the part of `m` is built with.
fn stamps(m: &ParamModel) -> Vec<String> {
    let options = EmitOptions {
        scope: Scope::Component(ComponentId(0)),
        ..EmitOptions::default()
    };
    let calls = DocumentWriter::new(m).part_calls(&options, 1 << 20, None, false);
    let stamps = calls.expect("the part's scripts").stamps;
    stamps.letters.expect("letters")
}

// Value: protects=a parameter check reports a part whose letters stay while datum sets others, and
// an update compares its letters, though "12" and "21" measure the same; fails_when=letters are
// compared by solids, volume, area and box; seam=documents::parameter_check_scripts,
// sync::part_update_script; no_claim=the comparison run (fusion_frozen_edit.rs, `--ignored`)
#[test]
fn a_check_of_a_saved_part_compares_its_letters() {
    let (base, there) = (numbered(12, "30mm"), numbered(21, "30mm"));
    let steps = |moved: &ParamModel, param: &str, value: Quantity| {
        let parts = [(ComponentId(0), "p".to_string())];
        documents::parameter_check_scripts(&base, moved, &parts, param, value).expect("the steps")
    };
    let of = |steps: &[(String, String)], label: &str| -> String {
        let step = steps.iter().find(|(l, _)| l == label);
        step.unwrap_or_else(|| panic!("no step `{label}`"))
            .1
            .clone()
    };
    let check = |m: &ParamModel| format!("checkLetters('p', ['{}']);", stamps(m).join("', '"));
    assert_ne!(check(&base), check(&there));
    // (no feature reads `n`, and both parts measure the same)
    let turned = steps(&there, "n", Quantity::count(21.0));
    let moved = of(&turned, "part p");
    let inside = format!("{} }} catch (err) {{ followed = false;", check(&there));
    assert!(moved.contains(&inside), "{moved}");
    assert!(moved.contains("function checkLetters("), "{moved}");
    assert!(!of(&turned, "part p back").contains("checkLetters"));
    // The same letters follow the width of the plate.
    let wider = steps(&numbered(12, "40mm"), "w", Quantity::mm(40.0));
    assert!(!of(&wider, "part p").contains("checkLetters"));

    let own = Stamps {
        letters: Some(stamps(&base)),
        ..Stamps::default()
    };
    let update = sync::part_update_script(&base, ComponentId(0), "p", "x", &[], &own);
    assert!(update.contains(&check(&base)), "{update}");
}

// Value: protects=a script carries the runtime's `letters` only where it draws some; fails_when=a
// name of its own is taken for the runtime's (`prelude_for` goes by words); seam=
// sync::part_edit_script; no_claim=other helpers
#[test]
fn the_edit_of_a_part_carries_no_letters() {
    let (m, _) = part("w: Length = 30mm", "return box(w, 12mm, 3mm);");
    let edit = sync::part_edit_script(&m, ComponentId(0), "p", "x").expect("an edit");
    assert!(!edit.contains("function letters("), "{edit}");
}

// Value: protects=a size whose default is the width of a fixed text drives everything made from it;
// fails_when=the box follows the parameter while the hole and the letters are constants, without a
// word; seam=lower_part; no_claim=Fusion
#[test]
fn a_size_made_from_a_fixed_text_drives_all_that_reads_it() {
    let (m, d) = part(
        "name: Text = \"Pump 3\", w: Length = text_width(name, 5mm) + 14mm",
        "let hole = move(cylinder(2mm, 5mm, z), w - 4mm, 6mm, -1mm); \
         let mark = move(extrude(text_profile(name, 5mm), 2mm, z), w / 2, 6mm, 2mm); \
         return cut(cut(box(w, 12mm, 3mm), hole), mark);",
    );
    assert_eq!((codes(&d).len(), m.fixed.len()), (0, 0), "{d:#?}");
    let moves: Vec<String> = m.components[0]
        .features
        .iter()
        .filter_map(|f| match &f.kind {
            FeatureKind::Move {
                motion: Motion::Translate { offset },
                ..
            } => Some(m.arena.display(offset[0])),
            _ => None,
        })
        .collect();
    assert_eq!(moves, ["w - 4mm", "w / 2"]);
}

// Value: protects=a condition on the width of a text goes into the model with the width the letters
// have there, and says something only where a parameter changes the text that no W0910 names;
// fails_when=the condition our own docs recommend is a W0912 of its own (`--strict` refuses it), or
// one nobody can see is dropped without a word; seam=LowerCx::guards; no_claim=Fusion's check
#[test]
fn a_condition_on_the_width_of_a_text_is_exported() {
    let build = |text: &str, tool: &str| {
        let body = format!(
            "let words = {text}; require(text_width(words, 5mm) + 4mm <= w); \
             return cut(box(w, 12mm, d), {tool});"
        );
        part("d: Length = 8mm, w: Length = 40mm", &body)
    };
    let mark = "move(extrude(text_profile(words, 5mm), 1mm, z), w / 2, 6mm, d - 0.5mm)";
    let hole = "cylinder(2mm, d, z)";
    let label = "label(\"Ø \", d)";
    let (m, d) = build(label, mark);
    assert_eq!(codes(&d), ["W0910"]);
    let [guard] = &m.guards[..] else {
        panic!("{:?}", m.guards)
    };
    assert!(
        guard
            .note
            .ends_with("mm + 4mm <= w (the text as wide as at export)"),
        "{}",
        guard.note
    );
    // The same condition with a text that is on no part: nothing else says that `d` changes it.
    let (m, d) = build(label, hole);
    assert_eq!(m.guards.len(), 1);
    assert_eq!(codes(&d), ["W0912"]);
    assert_eq!(
        d[0].message,
        "a condition compares the width of a text, which is fixed at the export: it does not \
         follow parameter `d` — a change of it needs a re-export"
    );
    let (_, d) = build("\"M6\"", hole);
    assert!(d.is_empty(), "{d:#?}");
}

// Value: protects=raised letters are native whichever operand of `fuse` they are, and a fuse of
// texts alone says why it is frozen; fails_when=the order of a union decides whether its place and
// depth follow; seam=lower_part; no_claim=the joined solid (datum-occt/tests/param_replay.rs)
#[test]
fn letters_join_a_plate_in_any_order() {
    let mark = "move(extrude(text_profile(\"M6\", 5mm), h, z), 15mm, 6mm, 2mm)";
    let plate = "box(30mm, 12mm, 3mm)";
    for fused in [format!("{mark}, {plate}"), format!("{plate}, {mark}")] {
        let (m, d) = part("h: Length = 2mm", &format!("return fuse({fused});"));
        assert!(d.is_empty(), "{fused}: {d:#?}");
        let last = &m.components[0].features.last().expect("features").kind;
        let FeatureKind::Combine { target, op, .. } = last else {
            panic!("{fused}: {last:?}")
        };
        assert_eq!(*op, CombineOp::Join);
        assert_eq!(m.components[0].bodies[target.0], "p", "{fused}");
    }
    let above = format!("move({mark}, 0mm, 9mm, 0mm)");
    let (m, d) = part("h: Length = 2mm", &format!("return fuse({mark}, {above});"));
    assert_eq!(constructs(&m), ["frozen"]);
    let why = &d[0].message;
    assert!(why.contains("none of its members is one solid"), "{why}");
}
