//! `W0541`: the centres of letters that fall out of a part a text is cut right through, measured on
//! the finished part.

mod common;

use std::path::Path;

use common::letters::*;
use datum_core::geom::lower_shape_to_with_warnings;
use datum_core::geom_stub::*;
use datum_core::ir::{Design, Profile, Quantity, ShapeId};
use datum_core::pipeline::compile;
use datum_core::text::Area;
use datum_core::Span;
use datum_occt::OcctBackend;

/// The warnings of building what `main` emits, and how many shapes the cache gave.
fn warnings(main: &str, cache: Option<&Path>) -> (Vec<String>, u64) {
    let source = format!(
        "fn letters(t: Text, deep: Length) -> Solid {{
             return extrude(text_profile(t, 10mm), deep, datum_z());
         }}
         fn plate() -> Solid {{ return box(60mm, 20mm, 3mm); }}
         fn through(t: Text) -> Solid {{ return move(letters(t, 4mm), 30mm, 10mm, -0.5mm); }}
         fn blind(t: Text) -> Solid {{ return move(letters(t, 2mm), 30mm, 10mm, 2mm); }}
         struct Pad {{ w: Length }}
         fn main() {{ process fdm; {main} }}"
    );
    let made = compile(&source);
    assert!(made.accepted(), "{main}: {:?}", made.diagnostics);
    let root = made.emits[0].shape.expect("a shape");
    let design = made.design.expect("a design");
    let mut b = OcctBackend::new();
    b.set_geom_cache_dir(cache.map(Path::to_path_buf));
    b.set_geom_cache_min_build(std::time::Duration::ZERO);
    let built = lower_shape_to_with_warnings(&design, &mut b, root)
        .unwrap_or_else(|e| panic!("{main}: {e:?}"));
    let found = built
        .warnings
        .iter()
        .map(|w| {
            assert_eq!(w.code.as_deref(), Some("W0541"), "{main}: {w:?}");
            assert!(source[w.span.start..w.span.end].starts_with("extrude(text_profile"));
            w.message.clone()
        })
        .collect();
    (found, b.geom_cache_stats().hits)
}

// Value: protects=a piece that falls out of a part is told with the part, the text and the letters,
// by a first build and by one from the cache alike, and nothing else is told; fails_when=the pieces
// are only counted, the letters are looked for where the text was drawn and not where it was put, or
// the check hangs on building the cut; why_new=W0541 is new; no_claim=a centre made larger than its
// hole afterwards (`offset_solid`)
#[test]
fn only_centres_that_fall_out_are_told() {
    let one = |c: &str, part: &str, text: &str| {
        format!(
            "the centre of `{c}` falls out of {part}: the text \"{text}\" is cut right through it"
        )
    };
    let many = |c: &str, part: &str, text: &str| {
        format!(
            "the centres of {c} fall out of {part}: the text \"{text}\" is cut right through it"
        )
    };
    let part = "the part";
    let cases = [
        ("emit cut(plate(), through(\"OK A8 I\"));", vec![many("`O`, `A`, `8`", part, "OK A8 I")]),
        ("emit cut(plate(), through(\"O\"));", vec![one("O", part, "O")]),
        // Both centres of one letter, and one letter twice.
        ("emit cut(plate(), through(\"8\"));", vec![many("`8`", part, "8")]),
        ("emit cut(plate(), through(\"OO\"));", vec![many("`O`", part, "OO")]),
        (
            "let tag = cut(plate(), through(\"D\")); tag.name = \"3-A_Tag\"; emit tag;",
            vec![one("D", "part `3-A_Tag`", "D")],
        ),
        // Letters without a centre, and a blind pocket.
        ("emit cut(plate(), through(\"MIX\"));", vec![]),
        ("emit cut(plate(), blind(\"OA8\"));", vec![]),
        // Raised letters are pieces, not centres.
        ("emit letters(\"OA8\", 2mm);", vec![]),
        // Nor is a smaller text or a pin in the middle of a raised one.
        (
            "let i = extrude(text_profile(\"i\", 3mm), 2mm, datum_z());
             emit move(union(letters(\"O\", 2mm), i), 1mm, 0mm, 0mm);",
            vec![],
        ),
        (
            "let ring = move(union(letters(\"O\", 2mm), cylinder(1mm, 2mm, datum_z())), 30mm, 10mm, 0mm);
             emit cut(ring, move(box(60mm, 1mm, 1mm), 0mm, 9.5mm, 1.5mm));",
            vec![],
        ),
        // What is cut out of a tool stays.
        (
            "let o = cut(plate(), cut(move(box(70mm, 30mm, 5mm), -5mm, -5mm, -1mm), through(\"O\")));
             emit move(union(o, move(cylinder(1mm, 3mm, datum_z()), 30mm, 10mm, 0mm)), 1mm, 0mm, 0mm);",
            vec![],
        ),
        // Every kind of tool.
        ("emit cut_opt(plate(), through(\"O\"));", vec![one("O", part, "O")]),
        (
            "emit cut(plate(), fuse(through(\"O\"), move(box(9mm, 1mm, 9mm), 34mm, 9.5mm, -1mm)));",
            vec![one("O", part, "O")],
        ),
        // Held again by a bar, by a plate behind them, and one of two.
        (
            "emit fuse(cut(plate(), through(\"OQ\")), move(box(60mm, 1mm, 3mm), 0mm, 9.5mm, 0mm));",
            vec![],
        ),
        (
            "emit fuse(cut(plate(), through(\"OA8\")), move(plate(), 0mm, 0mm, -3mm));",
            vec![],
        ),
        (
            "emit fuse(cut(plate(), through(\"OO\")), move(box(30mm, 1mm, 3mm), 0mm, 9.5mm, 0mm));",
            vec![one("O", part, "OO")],
        ),
        // Laid beside each other they hold too.
        (
            "let holed = cut(plate(), through(\"O\"));
             emit move(union(holed, move(plate(), 0mm, 0mm, -3mm)), 1mm, 0mm, 0mm);",
            vec![],
        ),
        (
            "let holed = cut(plate(), through(\"O\"));
             emit move(union(holed, move(plate(), 0mm, 0mm, -3.1mm)), 1mm, 0mm, 0mm);",
            vec![one("O", part, "O")],
        ),
        (
            "let holed = cut(plate(), through(\"OO\"));
             emit move(union(holed, move(box(30mm, 20mm, 3mm), 0mm, 0mm, -3mm)), 1mm, 0mm, 0mm);",
            vec![one("O", part, "OO")],
        ),
        // Drilled away, and cut in two.
        (
            "emit cut(cut(plate(), through(\"O\")), move(cylinder(8mm, 5mm, datum_z()), 30mm, 10mm, -1mm));",
            vec![],
        ),
        (
            "emit cut(cut(plate(), through(\"O\")), move(box(60mm, 1mm, 5mm), 0mm, 9.5mm, -1mm));",
            vec![many("`O`", part, "O")],
        ),
        // Several pieces before the text, and pieces that are no centres.
        (
            "emit cut(linear_pattern(plate(), 2, 20mm, datum_z()), blind(\"O\"));",
            vec![],
        ),
        (
            "emit cut(linear_pattern(plate(), 2, 20mm, datum_z()), through(\"O\"));",
            vec![one("O", part, "O")],
        ),
        // A loose piece under a blind pocket, in line with the centre of the letter.
        (
            "let holed = cut(plate(), blind(\"O\"));
             emit move(union(holed, move(box(1mm, 1mm, 1mm), 29.5mm, 9.5mm, -5mm)), 1mm, 0mm, 0mm);",
            vec![],
        ),
        (
            "emit cut(cut(plate(), blind(\"O\")), move(box(1mm, 20mm, 9mm), 5mm, 0mm, -1mm));",
            vec![],
        ),
        // The text turned, mirrored and copied, and the part too.
        (
            "let wall = box(3mm, 60mm, 20mm);
             let t = rotate(rotate(through(\"A\"), 0, 0, 1, 90deg), 0, 1, 0, 90deg);
             emit rotate(cut(wall, t), 1, 2, 3, 40deg);",
            vec![one("A", part, "A")],
        ),
        (
            "emit mirror(move(cut(plate(), through(\"9\")), 7mm, 0mm, 0mm), 1, 1, 0);",
            vec![one("9", part, "9")],
        ),
        (
            "let row = rotate(linear_pattern(rotate(through(\"P\"), 0, 1, 0, -90deg), 2, 15mm, datum_z()), 0, 1, 0, 90deg);
             emit cut(box(90mm, 20mm, 3mm), row);",
            vec![many("`P`", part, "P")],
        ),
        // Each part of an assembly for itself, where its connectors put it: `a` stands on edge.
        (
            "let a = cut(plate(), through(\"0\")); a.name = \"a\";
             let b = cut(plate(), through(\"I\")); b.name = \"b\";
             let c = cut(plate(), through(\"6\")); c.name = \"c\";
             let block = box(60mm, 20mm, 30mm);
             provide(a.foot, Pad { w: 1mm }, a);
             provide(block.side, Pad { w: 1mm }, rotate(box(1mm, 1mm, 1mm), 1, 0, 0, 90deg));
             glue(block.side, a.foot);
             emit assembly(block, a, b, move(c, 0mm, 50mm, 0mm));",
            vec![one("0", "part `a`", "0"), one("6", "part `c`", "6")],
        ),
        // Bought or given parts are not ours to change.
        (
            "emit assembly(plate(), reference(move(cut(plate(), through(\"O\")), 0mm, 0mm, 9mm)));",
            vec![],
        ),
    ];
    for (main, want) in cases {
        let check = |(found, hits): (Vec<String>, u64), what: &str| {
            assert_eq!(found.len(), want.len(), "{main} ({what}): {found:?}");
            for (found, want) in found.iter().zip(&want) {
                assert!(found.starts_with(want), "{main} ({what}): {found}");
            }
            hits
        };
        let cache = tempfile::tempdir().expect("a folder");
        check(warnings(main, None), "no cache");
        check(warnings(main, Some(cache.path())), "first");
        let hits = check(warnings(main, Some(cache.path())), "cached");
        assert!(hits > 0, "{main}: nothing came from the cache");
    }
}

// Value: protects=which letters lose their centre is right for holes of any outline (lines, arcs,
// Bézier curves, or left between strokes that overlap, as in a font), with the text and the part
// turned and mirrored any way; fails_when=a corner on the hole's outline counts as outside, or the
// holes of overlapping strokes are not seen; why_new=the technical lettering has only lines and arcs
// and no overlaps; no_claim=a font file
#[test]
fn random_letters_lose_the_centres_without_a_bar() {
    let span = Span::new(0, 0);
    let (mm, count) = (Quantity::mm, Quantity::count);
    let block = |d: &mut Design, size: [f64; 3], at: [f64; 3]| {
        let b = box3(d, mm(size[0]), mm(size[1]), mm(size[2]), span);
        translate_shape(d, b, mm(at[0]), mm(at[1]), mm(at[2]), span)
    };
    for seed in 0..8 {
        let mut rng = Rng(seed);
        // Three rows of four letters, some of them with a bar.
        let mut letters = Vec::new();
        let mut bars = Vec::new();
        let mut want = String::new();
        for (k, ch) in ('a'..='l').enumerate() {
            let at = (10.0 * (k % 4) as f64 - 15.0, 10.0 * (k / 4) as f64 - 10.0);
            let areas = if k % 3 == 2 {
                let bar = |x: f64, y: f64, w: f64, h: f64| {
                    solid(polygon(&[(x, y), (x + w, y), (x + w, y + h), (x, y + h)]))
                };
                let w = rng.range(0.5, 2.0);
                vec![
                    bar(-4.0, -4.0, 8.0, w),
                    bar(-4.0, 4.0 - w, 8.0, w),
                    bar(-4.0, -4.0, w, 8.0),
                    bar(4.0 - w, -4.0, w, 8.0),
                ]
            } else {
                let n = 3 + rng.below(5);
                vec![Area {
                    outer: circle((0.0, 0.0), 4.6),
                    holes: vec![reversed(&blob(&mut rng, (0.0, 0.0), 3.0, n, &[0, 1, 2, 3]))],
                }]
            };
            letters.push((ch, areas, at));
            if rng.unit() < 0.4 {
                bars.push([at.0 - 5.0, at.1 - 0.5, 0.0]);
            } else {
                want.push(ch);
            }
        }
        let mut d = Design::default();
        let z = datum_z(&mut d, span);
        let profile = d.add_profile(Profile::Text(Box::new(text(&letters))));
        let tool = extrude(&mut d, profile, mm(5.0), z, span);
        let tool = translate_shape(&mut d, tool, mm(0.0), mm(0.0), mm(-1.0), span);
        // The text and its bars turned and mirrored alike on the plate, then the whole part.
        let (turn, tilt, flip) = (rng.range(0.0, 6.0), rng.range(0.0, 6.0), rng.below(2) == 1);
        let laid = |d: &mut Design, s: ShapeId| {
            let s = rotate_shape(
                d,
                s,
                count(0.0),
                count(0.0),
                count(1.0),
                Quantity::rad(turn),
                span,
            );
            if flip {
                mirror_shape(d, s, count(1.0), count(0.5), count(0.0), span)
            } else {
                s
            }
        };
        let tool = laid(&mut d, tool);
        let plate = block(&mut d, [70.0, 70.0, 3.0], [-35.0, -35.0, 0.0]);
        let mut parts = vec![cut(&mut d, plate, tool, span)];
        for at in bars {
            let bar = block(&mut d, [10.0, 1.0, 3.0], at);
            parts.push(laid(&mut d, bar));
        }
        let part = fuse(&mut d, &parts, span);
        let axis = [1.0, 2.0, 3.0].map(count);
        let part = rotate_shape(
            &mut d,
            part,
            axis[0],
            axis[1],
            axis[2],
            Quantity::rad(tilt),
            span,
        );
        let mut b = OcctBackend::new();
        let built = lower_shape_to_with_warnings(&d, &mut b, part)
            .unwrap_or_else(|e| panic!("{seed}: {e:?}"));
        let [warning] = &built.warnings[..] else {
            panic!("{seed}: {:?}", built.warnings)
        };
        let named = warning.message.split(" fall").next().unwrap_or_default();
        let named: String = named.split('`').skip(1).step_by(2).collect();
        assert_eq!(named, want, "{seed}: {}", warning.message);
    }
}
