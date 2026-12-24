//! A text in the kernel: letters from hand-made outlines, extruded, engraved and raised.
//!
//! Volumes are compared with closed forms or with `union_area`, which knows neither datum's union
//! of outlines nor the kernel. Where no builtin is needed, the profile goes into the design as it is.

mod common;

use common::letters::*;
use datum_core::diag::Diagnostic;
use datum_core::geom::origin::FaceOrigin;
use datum_core::geom::{face_origins, lower, lower_shape_to, GeometryBackend, Handle};
use datum_core::ir::{Design, Profile, Quantity, ShapeId};
use datum_core::pipeline::{compile, compile_path};
use datum_core::text::{Area, Edge, LetterSource, Technical, TextProfile};
use datum_core::{geom_stub, Span};
use datum_occt::{OcctBackend, SurfaceType};
use std::f64::consts::PI;

const SPAN: Span = Span { start: 0, end: 0 };

fn mm(v: f64) -> Quantity {
    Quantity::mm(v)
}

fn moved(d: &mut Design, s: ShapeId, by: [f64; 3]) -> ShapeId {
    geom_stub::translate_shape(d, s, mm(by[0]), mm(by[1]), mm(by[2]), SPAN)
}

/// Lower what `build` makes of the text raised by `height`.
fn built(
    b: &mut OcctBackend,
    t: &TextProfile,
    height: f64,
    build: impl FnOnce(&mut Design, ShapeId) -> ShapeId,
) -> Result<Handle, Vec<Diagnostic>> {
    let mut d = Design::default();
    let z = geom_stub::datum_z(&mut d, SPAN);
    let profile = d.add_profile(Profile::Text(Box::new(t.clone())));
    let text = geom_stub::extrude(&mut d, profile, mm(height), z, SPAN);
    build(&mut d, text);
    lower(&d, b)
}

/// A backend that builds everything itself: nothing comes from an earlier run.
fn fresh() -> OcctBackend {
    let mut b = OcctBackend::new();
    b.set_geom_cache_dir(None);
    b
}

/// The text alone, raised by `height`: valid, and as large as its outlines say, `slack` mm² aside.
fn letters(b: &mut OcctBackend, t: &TextProfile, height: f64, slack: f64) -> Handle {
    let h = built(b, t, height, |_, text| text).unwrap_or_else(|e| panic!("{e:?}"));
    assert!(b.brep_check_valid(h).expect("checked"), "{}", t.content);
    let area = union_area(&placed_areas(t));
    same_volume(b, h, area * height, slack * height, &t.content);
    h
}

/// `h` has the volume `want` to a millionth, `slack` aside.
fn same_volume(b: &mut OcctBackend, h: Handle, want: f64, slack: f64, what: &str) {
    let off = (b.volume(h).expect("volume") - want).abs();
    assert!(off < 1e-6 * want + slack, "{what}: {off} off {want}");
}

fn rect(x: f64, y: f64, w: f64, h: f64) -> Area {
    solid(polygon(&[(x, y), (x + w, y), (x + w, y + h), (x, y + h)]))
}

fn ring(c: Point, r: f64, hole: f64) -> Area {
    Area {
        outer: circle(c, r),
        holes: vec![reversed(&circle(c, hole))],
    }
}

/// An O of four curves about its middle, `a` wide and `b` high from there, with a hole.
fn bowl(a: f64, b: f64, wall: f64, cubic: bool) -> Area {
    let outline_of = |a: f64, b: f64| {
        let quarter = |p: Point, q: Point| {
            // The corner of the box the quarter lies in, and the usual points on the way there.
            let corner = (p.0 + q.0, p.1 + q.1);
            let on = |e: Point| (e.0 + 0.55 * (corner.0 - e.0), e.1 + 0.55 * (corner.1 - e.1));
            let edge = if cubic {
                Edge::Cubic {
                    first: on(p),
                    second: on(q),
                }
            } else {
                Edge::Quad { control: corner }
            };
            (p, edge)
        };
        let ends = [(a, 0.0), (0.0, b), (-a, 0.0), (0.0, -b)];
        let vertices: Vec<_> = (0..4)
            .map(|k| quarter(ends[k], ends[(k + 1) % 4]))
            .collect();
        outline(&vertices)
    };
    Area {
        outer: outline_of(a, b),
        holes: vec![reversed(&outline_of(a - wall, b - wall))],
    }
}

/// A leaning bar through the origin.
fn slash(length: f64, width: f64) -> Area {
    let (along, across) = ((0.4 * length, 0.3 * length), (-0.3 * width, 0.4 * width));
    let corner = |s: f64, t: f64| (s * along.0 + t * across.0, s * along.1 + t * across.1);
    solid(polygon(&[
        corner(-1.0, -1.0),
        corner(1.0, -1.0),
        corner(1.0, 1.0),
        corner(-1.0, 1.0),
    ]))
}

/// A letter A of straight strokes, 4 wide and 5 high, with the two dots of an umlaut.
fn a_umlaut() -> Vec<Area> {
    let foot = |x: f64| (x, 0.0);
    let a = Area {
        outer: polygon(&[
            foot(0.0),
            foot(0.8),
            (1.2, 1.2),
            (2.8, 1.2),
            foot(3.2),
            foot(4.0),
            (2.4, 5.0),
            (1.6, 5.0),
        ]),
        holes: vec![polygon(&[(1.4, 2.0), (2.0, 4.2), (2.6, 2.0)])],
    };
    vec![
        a,
        solid(circle((1.0, 5.8), 0.4)),
        solid(circle((3.0, 5.8), 0.4)),
    ]
}

/// Texts whose letters overlap in every way fonts have, and how many flat faces each has: top,
/// bottom and the walls over straight edges (not said where that is no simple count).
fn overlapping() -> Vec<(TextProfile, Option<usize>)> {
    let struck = |cubic| vec![bowl(1.8, 2.5, 0.7, cubic), slash(6.0, 0.5)];
    // A stem over the wall of a bowl, and a tail that crosses into its hole.
    let tail = outline(&[
        ((0.6, -0.9), Edge::Line),
        (
            (1.1, -0.5),
            Edge::Quad {
                control: (2.2, -1.4),
            },
        ),
        ((2.6, -2.9), Edge::Line),
        (
            (1.9, -3.0),
            Edge::Cubic {
                first: (1.7, -2.0),
                second: (1.4, -1.2),
            },
        ),
    ]);
    let q = vec![
        bowl(1.8, 2.5, 0.7, true),
        solid(tail),
        rect(1.1, -2.5, 0.7, 5.0),
    ];
    let o = || vec![bowl(1.8, 2.5, 0.7, false)];
    // The bar has three walls at each end and two in the hole.
    vec![
        (text(&[('Ø', struck(true), (0.0, 0.0))]), Some(10)),
        (text(&[('Ø', struck(false), (0.0, 0.0))]), Some(10)),
        (text(&[('q', q, (0.0, 0.0))]), None),
        (
            text(&[('O', o(), (0.0, 0.0)), ('O', o(), (3.2, 0.0))]),
            Some(2),
        ),
        (
            text(&[
                ('O', o(), (0.0, 0.0)),
                ('O', o(), (3.2, 0.0)),
                ('Ø', struck(true), (6.5, 0.3)),
            ]),
            Some(10),
        ),
    ]
}

// Value: protects=letters of lines and arcs are exact, with all their holes, and areas that are
// apart stay separate solids; fails_when=a hole is lost or filled, a circle becomes a polygon, or
// the dots of an Ä are dropped; why_new=no other test extrudes a face with holes; no_claim=the
// shapes of the lettering
#[test]
fn an_eight_and_an_umlaut_are_exact() {
    let mut b = fresh();
    // Two circles that overlap: their union is the outline, the points where they meet are corners.
    let (low, high) = ((0.0, 1.5), (0.0, 3.9));
    let (r, s) = (1.5_f64, 1.2_f64);
    let y = 1.5 + (2.4 * 2.4 + r * r - s * s) / (2.0 * 2.4);
    let x = (r * r - (y - 1.5) * (y - 1.5)).sqrt();
    let through = |x: f64, y: f64| Edge::Arc { through: (x, y) };
    let eight = Area {
        outer: outline(&[((-x, y), through(0.0, 0.0)), ((x, y), through(0.0, 5.1))]),
        holes: vec![reversed(&circle(low, 0.9)), reversed(&circle(high, 0.6))],
    };
    let t = text(&[('8', vec![eight], (7.0, 0.0))]);
    let h = letters(&mut b, &t, 0.6, 0.0);
    let lens = |r: f64, d: f64| r * r * (d / r).acos() - d * x;
    let area = PI * (r * r + s * s - 0.81 - 0.36) - lens(r, y - 1.5) - lens(s, 3.9 - y);
    same_volume(&mut b, h, 0.6 * area, 0.0, "8");
    assert_eq!(b.connected_pieces(h).expect("pieces"), 1);
    let mut faces = b.face_surface_types(h).expect("faces");
    faces.retain(|f| *f != SurfaceType::Cylinder);
    assert_eq!(faces, [SurfaceType::Plane; 2], "all walls are cylinders");

    let t = text(&[('Ä', a_umlaut(), (0.0, 0.0))]);
    let h = letters(&mut b, &t, 0.6, 0.0);
    let a = 4.0 * 5.0 - 2.0 * 0.5 * 1.6 * 5.0 - 0.5 * (2.4 + 1.6) * 1.2 - 0.5 * 1.2 * 2.2;
    same_volume(&mut b, h, 0.6 * (a + 2.0 * PI * 0.16), 0.0, "Ä");
    assert_eq!(b.connected_pieces(h).expect("pieces"), 3);
}

/// `content` in the technical lettering.
fn technical(content: &str, height: f64, stroke: f64) -> TextProfile {
    let source = Technical { height, stroke };
    let run = source.run(content).expect("letters for all");
    let letters: Vec<_> = run
        .letters
        .iter()
        .map(|l| (l.ch, source.shape(l.key).areas, l.at))
        .filter(|l| !l.1.is_empty())
        .collect();
    text(&letters)
}

// Value: protects=every letter of the technical lettering is a valid solid of the exact volume, thin,
// usual and as wide as it may be, and a word can be engraved, raised and cut through; fails_when=the
// kernel cannot use an outline, e.g. for an edge too short or a bend in a smooth wall; why_new=no
// other test has these outlines; no_claim=their looks
#[test]
fn the_technical_lettering_is_exact() {
    let all = (' '..='~')
        .chain("ÄÖÜäöüß×±°Øµ".chars())
        .collect::<String>();
    let mut b = fresh();
    for stroke in [5.0 / 20.0, 5.0 / 7.0, Technical::max_stroke(&all, 5.0)] {
        let t = technical(&all, 5.0, stroke);
        let h = built(&mut b, &t, 0.6, |_, text| text).unwrap_or_else(|e| panic!("{e:?}"));
        assert!(b.brep_check_valid(h).expect("checked"), "{stroke}");
        // The letters stand apart.
        let area: f64 = placed_areas(&t).iter().map(Area::area).sum();
        same_volume(&mut b, h, 0.6 * area, 0.0, "all letters");
    }
    used(&mut b, &technical("Ø8 ß", 5.0, 5.0 / 7.0), 0.0);
}

// Value: protects=pieces that overlap, in one letter or between two, become one solid with one top
// and one bottom; fails_when=a piece fills the hole of another, an overlap counts twice, or a seam
// stays on the face; why_new=no other test unites curves; no_claim=every font
#[test]
fn overlapping_pieces_are_one_solid_without_seams() {
    for (t, flat) in overlapping() {
        let mut b = fresh();
        let h = letters(&mut b, &t, 0.6, 0.0);
        assert_eq!(b.connected_pieces(h).expect("pieces"), 1, "{}", t.content);
        let faces = b.face_surface_types(h).expect("faces");
        let found = faces.iter().filter(|f| **f == SurfaceType::Plane).count();
        assert_eq!(found, flat.unwrap_or(found), "{}", t.content);
    }
}

/// Every use of a text on a plate 3 mm thick: valid, with the exact volume but for `slack` mm² of the
/// letters, and in one piece where it must be.
fn used(b: &mut OcctBackend, t: &TextProfile, slack: f64) {
    let bounds = t.bounds().expect("letters");
    let (w, h) = (
        bounds.max.0 - bounds.min.0 + 4.0,
        bounds.max.1 - bounds.min.1 + 4.0,
    );
    let plate = |d: &mut Design| {
        let plate = geom_stub::box3(d, mm(w), mm(h), mm(3.0), SPAN);
        moved(d, plate, [bounds.min.0 - 2.0, bounds.min.1 - 2.0, 0.0])
    };
    let mirrored = |d: &mut Design, s: ShapeId| {
        let [one, zero] = [1.0, 0.0].map(Quantity::count);
        geom_stub::mirror_shape(d, s, one, zero, zero, SPAN)
    };
    let whole = w * h * 3.0;
    let area = union_area(&placed_areas(t));
    type Build<'a> = &'a dyn Fn(&mut Design, ShapeId) -> ShapeId;
    let uses: [(&str, f64, bool, Build); 8] = [
        ("engraved", whole - 0.6 * area, true, &|d, text| {
            let (base, tool) = (plate(d), moved(d, text, [0.0, 0.0, 2.4]));
            geom_stub::cut(d, base, tool, SPAN)
        }),
        (
            "engraved by cut_opt",
            whole - 0.6 * area,
            true,
            &|d, text| {
                let (base, tool) = (plate(d), moved(d, text, [0.0, 0.0, 2.4]));
                geom_stub::cut_opt(d, base, tool, SPAN)
            },
        ),
        (
            "engraved from behind",
            whole - 0.6 * area,
            true,
            &|d, text| {
                let (base, tool) = (plate(d), moved(d, text, [0.0, 0.0, -0.4]));
                let (base, tool) = (mirrored(d, base), mirrored(d, tool));
                geom_stub::cut(d, base, tool, SPAN)
            },
        ),
        ("raised", whole + 0.6 * area, true, &|d, text| {
            let (base, text) = (plate(d), moved(d, text, [0.0, 0.0, 2.6]));
            geom_stub::fuse(d, &[base, text], SPAN)
        }),
        ("put on top", whole + area, true, &|d, text| {
            let (base, text) = (plate(d), moved(d, text, [0.0, 0.0, 3.0]));
            geom_stub::fuse(d, &[base, text], SPAN)
        }),
        ("cut through", whole - 3.0 * area, false, &|d, text| {
            let (base, tool) = (plate(d), moved(d, text, [0.0, 0.0, 2.5]));
            let lower = moved(d, text, [0.0, 0.0, 1.6]);
            let base = geom_stub::cut(d, base, tool, SPAN);
            let base = geom_stub::cut(d, base, lower, SPAN);
            let lowest = moved(d, text, [0.0, 0.0, 0.7]);
            let base = geom_stub::cut(d, base, lowest, SPAN);
            let last = moved(d, text, [0.0, 0.0, -0.2]);
            geom_stub::cut(d, base, last, SPAN)
        }),
        ("intersected", 0.6 * area, false, &|d, text| {
            let (base, text) = (plate(d), moved(d, text, [0.0, 0.0, 2.4]));
            geom_stub::intersect(d, base, text, SPAN)
        }),
        ("mirrored", area, false, &mirrored),
    ];
    for (what, volume, one, build) in uses {
        let what = format!("{} {what}", t.content);
        let h = built(b, t, 1.0, build).unwrap_or_else(|e| panic!("{what}: {e:?}"));
        same_volume(b, h, volume, 3.0 * slack, &what);
        assert!(b.brep_check_valid(h).expect("checked"), "{what}");
        if one {
            assert_eq!(b.connected_pieces(h).expect("pieces"), 1, "{what}");
        }
    }
}

// Value: protects=a text is a tool and a body like any other group of solids: cut, cut_opt, fuse,
// intersect, move and mirror take it, and the result is valid with the exact volume; fails_when=
// letters that share their geometry, or are united, break a boolean, or one letter is left out of
// it; why_new=no other group of solids shares faces under a location; no_claim=other bases than a
// plate
#[test]
fn a_text_is_engraved_raised_and_cut_through() {
    let apart = text(&[
        ('Ä', a_umlaut(), (0.0, 0.0)),
        ('A', a_umlaut()[..1].to_vec(), (4.4, 0.0)),
        ('Ä', a_umlaut(), (8.8, 0.0)),
        ('o', vec![ring((1.0, 1.0), 1.0, 0.5)], (13.0, 0.0)),
    ]);
    // The tail through a bowl, and the longest one, which has the kinds of the others.
    let texts = overlapping().into_iter().map(|(t, _)| t);
    for t in texts.skip(2).step_by(2).chain([apart]) {
        used(&mut fresh(), &t, 0.0);
    }
}

// Value: protects=a click on a letter names the text, exactly: every face of the pocket comes from the
// text's extrude and every other one from the plate; fails_when=placing or grouping the letters
// loses where a face was made; why_new=face_origins.rs has no text; no_claim=which letter it was
#[test]
fn the_faces_of_a_letter_come_from_the_text() {
    let (t, _) = overlapping().pop().expect("a text");
    let mut d = Design::default();
    let z = geom_stub::datum_z(&mut d, SPAN);
    let profile = d.add_profile(Profile::Text(Box::new(t)));
    let text = geom_stub::extrude(&mut d, profile, mm(1.0), z, SPAN);
    let plate = geom_stub::box3(&mut d, mm(20.0), mm(20.0), mm(3.0), SPAN);
    let plate = moved(&mut d, plate, [-5.0, -10.0, -2.5]);
    let root = geom_stub::cut(&mut d, plate, text, SPAN);
    let mut b = fresh();
    let h = lower(&d, &mut b).expect("an engraved plate");
    let (letters, _) = lower_shape_to(&d, &mut b, text).expect("the text");
    let origins = face_origins(&d, &mut b, root, h).expect("origins");
    assert!(origins.iter().all(|o| o.exact));
    let of_text = |o: &&FaceOrigin| o.path.last().is_some_and(|s| s.shape == text);
    // All faces of the letters but their tops, which are above the plate.
    let count = b.face_count(letters).expect("faces") - 1;
    assert_eq!(origins.iter().filter(of_text).count(), count);
    // The six of the plate, and what is left of its top inside the two O and in both halves of the Ø.
    assert_eq!(origins.len(), count + 6 + 4);
}

// Value: protects=letters that only touch: one solid where they share a wall, two that have their
// line in common where they share a corner, and every use of them is valid; fails_when=the areas
// are left as two solids with a corner each in the same place, which makes a fuse invalid, or a gap
// the kernel cannot see makes a boolean fail; why_new=the kernel accepts a group that touches
// and fails later; no_claim=that a line of contact can be printed
#[test]
fn letters_that_touch_can_be_used() {
    let bar = || vec![rect(0.0, 0.0, 2.0, 5.0)];
    let disc = || vec![solid(circle((0.0, 2.0), 2.0))];
    let wedge = vec![solid(polygon(&[(0.0, 2.0), (2.0, 0.0), (2.0, 4.0)]))];
    let pair = |a: Vec<Area>, b: Vec<Area>, at: Point| text(&[('a', a, (0.0, 0.0)), ('b', b, at)]);
    let mut cases = vec![
        (pair(bar(), bar(), (2.0, 1.0)), Some(1)),
        (pair(bar(), bar(), (2.0, 5.0)), Some(2)),
        (pair(bar(), wedge, (2.0, 0.0)), Some(2)),
        (pair(disc(), disc(), (4.0, 0.0)), None),
        (pair(bar(), disc(), (4.0, 0.0)), None),
        (
            text(&[(
                '8',
                vec![ring((0.0, 0.0), 1.0, 0.5), ring((0.0, 2.0), 1.0, 0.5)],
                (0.0, 0.0),
            )]),
            None,
        ),
    ];
    // Gaps and overlaps around what the kernel can tell apart (1e-7 mm).
    for gap in [2e-7, 1e-5, -2e-7, -1e-5] {
        cases.push((pair(bar(), bar(), (2.0 + gap, 0.0)), None));
        cases.push((pair(disc(), disc(), (4.0 + gap, 0.0)), None));
    }
    for (t, pieces) in cases {
        let mut b = fresh();
        let h = letters(&mut b, &t, 1.0, 0.0);
        if let Some(pieces) = pieces {
            let found = b.connected_pieces(h).expect("pieces");
            assert_eq!(found, pieces, "{:?}", t.letters);
        }
        used(&mut b, &t, 0.0);
    }
}

/// Pieces of a letter as a font may have them.
fn random_pieces(rng: &mut Rng, kind: usize) -> Vec<Area> {
    let n = 2 + rng.below(3);
    let on_grid = |l: &datum_core::text::Loop| {
        mapped(l, |p| {
            ((p.0 * 10.0).round() / 10.0, (p.1 * 10.0).round() / 10.0)
        })
    };
    match kind {
        // Curves of every kind, some with a hole, that cross anywhere.
        0..=2 => {
            let edges: &[u8] = [&[0, 1, 2, 3][..], &[2], &[3]][kind];
            (0..n)
                .map(|_| {
                    let c = (rng.range(-1.5, 1.5), rng.range(-1.5, 1.5));
                    let (r, corners) = (rng.range(0.6, 2.5), 3 + rng.below(6));
                    let outer = blob(rng, c, r, corners, edges);
                    let hole = reversed(&blob(rng, c, 0.25 * r, 3 + corners % 3, edges));
                    let holes = if rng.unit() < 0.5 { vec![hole] } else { vec![] };
                    Area { outer, holes }
                })
                .collect()
        }
        // Bowls and bars whose corners lie on one grid: walls in one line, curves that touch.
        3 => (0..n)
            .map(|_| {
                let (x, y) = (rng.range(-2.0, 0.5), rng.range(-2.0, 0.5));
                let (w, h) = (rng.range(0.9, 2.0), rng.range(0.9, 2.5));
                let a = if rng.unit() < 0.5 {
                    rect(x, y, w, h)
                } else {
                    bowl(w, h, 0.4 * w.min(h), rng.unit() < 0.5).moved((x, y))
                };
                Area {
                    outer: on_grid(&a.outer),
                    holes: a.holes.iter().map(on_grid).collect(),
                }
            })
            .collect(),
        // The same outline twice, a hair apart.
        _ => {
            let corners = 3 + rng.below(5);
            let a = solid(blob(rng, (0.0, 0.0), 2.0, corners, &[2, 0, 3]));
            let by = [0.0, 1e-7, 1e-5, 1e-3, 0.1][rng.below(5)];
            let b = a.moved((by * rng.unit(), by * rng.unit()));
            vec![a, b]
        }
    }
}

// Value: protects=the union of any overlapping curves is right, as a solid and as a tool: the volume
// of each is compared with a measure of its own; fails_when=a crossing is missed or a wrong part of
// an outline kept, for whatever reason; why_new=the kernel's own booleans returned wrong solids for
// such pieces without an error (18 of 6000), and refused others; no_claim=self-crossing outlines,
// which union.rs tests
#[test]
fn random_overlaps_have_the_exact_volume() {
    let mut rng = Rng(20);
    for round in 0..40 {
        let kind = round % 5;
        let t = text(&[('x', random_pieces(&mut rng, kind), (0.0, 0.0))]);
        // Where outlines nearly coincide, edges up to 5e-5 mm long are left out: that moves the ends
        // of edges some 3 mm long by as much.
        let slack = if kind == 4 { 5e-4 } else { 0.0 };
        let mut b = fresh();
        letters(&mut b, &t, 0.6, slack);
        if round >= 35 {
            used(&mut b, &t, slack);
        }
    }
}

// Value: protects=letters of real font files are solids with the area the font draws, and can be
// engraved and raised: TrueType and CFF curves, holes, accents, a kerned pair, a ligature and the
// overlapping pieces of a variable font; fails_when=an outline from a file has a gap, a wrong
// direction or an overlap the kernel cannot take; why_new=all other letters here are hand-made;
// no_claim=every font (all letters of 480 installed ones were compared by area, without a kernel)
#[test]
fn letters_of_font_files_can_be_used() {
    for (file, contents) in [
        ("NotoSans-subset.ttf", &["ŧä", "AV8ä", "ɆÇ", "fi gB"][..]),
        ("NotoSans-subset.otf", &["ŧä", "fi gB"]),
        ("NotoSans-wght-subset.ttf", &["ŧä", "ɆÇ"]),
    ] {
        for &content in contents {
            let t = font_text(file, 5.0, content);
            letters(&mut fresh(), &t, 0.6, 0.0);
            if content == "ŧä" {
                used(&mut fresh(), &t, 0.0);
            }
        }
    }
}

// Value: protects=the longest text there is (256 letters) builds, with every letter in its place;
// fails_when=letters are dropped or the build grows with the square of the length; why_new=no other
// test has more than a handful of letters; no_claim=a time: it is printed, not checked
#[test]
fn a_text_of_256_letters_builds() {
    let o = [bowl(1.8, 2.5, 0.7, true), slash(6.0, 0.5)];
    let shapes = [
        ('Ä', a_umlaut()),
        ('Ø', o.iter().map(|a| a.moved((2.0, 2.5))).collect()),
        ('A', a_umlaut()[..1].to_vec()),
    ];
    let line = |from: usize, letters: usize, step: f64| {
        let letter = |k: usize| {
            let (ch, areas) = shapes[(from + k) % 3].clone();
            (ch, areas, (step * k as f64, 0.0))
        };
        text(&(0..letters).map(letter).collect::<Vec<_>>())
    };
    // Apart, and each over the next one, but not over the one after it: all of those make one face,
    // which the kernel checks hole against hole, so they are fewer.
    for (letters, step) in [(256, 5.0), (64, 3.0)] {
        let area = |from, letters| union_area(&placed_areas(&line(from, letters, step)));
        let one: Vec<f64> = (0..3).map(|k| area(k, 1)).collect();
        let two: Vec<f64> = (0..3).map(|k| area(k, 2)).collect();
        let want = (0..letters - 1).map(|k| two[k % 3]).sum::<f64>()
            - (1..letters - 1).map(|k| one[k % 3]).sum::<f64>();
        let t = line(0, letters, step);
        let mut b = fresh();
        let start = std::time::Instant::now();
        let h = built(&mut b, &t, 0.6, |_, text| text).expect("a text");
        println!("{} edges in {:?}", t.edge_count(), start.elapsed());
        assert!(b.brep_check_valid(h).expect("checked"));
        same_volume(&mut b, h, 0.6 * want, 0.0, "a long text");
    }
}

// Value: protects=the same text gives the same STEP file, byte for byte; fails_when=an order or an
// address leaks into the union or the placing; why_new=no STEP test has letters; no_claim=other
// kernel versions
#[test]
fn two_runs_write_the_same_step() {
    let dir = common::scratch("text");
    let written = |t: &TextProfile, k: usize| {
        let mut b = fresh();
        let plate = |d: &mut Design, text: ShapeId| {
            let plate = geom_stub::box3(d, mm(30.0), mm(30.0), mm(3.0), SPAN);
            let plate = moved(d, plate, [-10.0, -10.0, -2.5]);
            geom_stub::cut(d, plate, text, SPAN)
        };
        let path = dir.join(format!("text{k}.step"));
        let mut files = Vec::new();
        for build in [
            &|_: &mut Design, text| text as ShapeId,
            &plate as &dyn Fn(&mut Design, ShapeId) -> ShapeId,
        ] {
            let h = built(&mut b, t, 1.0, build).expect("a text");
            b.write_step(h, &path).expect("a STEP file");
            let file = std::fs::read_to_string(&path).expect("read back");
            files.push(file.replace(&format!("text{k}"), "text"));
            // And it holds what was written.
            let volume = b.volume(h).expect("volume");
            let (back, _) = b.import_step(&path).expect("read by the kernel");
            same_volume(&mut b, back, volume, 0.0, &t.content);
        }
        files
    };
    for (t, _) in overlapping() {
        assert!(written(&t, 0) == written(&t, 1), "{}", t.content);
    }
    let label = || {
        let d = source("return extrude(text_profile(\"Ø 8\\n\\tg\", 5mm), 1mm, datum_z());");
        text_of(&d).clone()
    };
    assert!(written(&label(), 0) == written(&label(), 1), "a label");
    std::fs::remove_dir_all(&dir).expect("clean up");
}

/// Every character of the technical lettering, in two lines, as a source writes it: 106 of them.
const ALL: &str = " !\\\"#$%&'()*+,-./0123456789:;<=>?@ABCDEFGHIJKLMNOPQRSTUVWXYZ[\\\\]^_\\n\
                   `abcdefghijklmnopqrstuvwxyz{|}~ÄÖÜäöüß×±°Øµ";

/// The design of `fn part() -> Solid { <body> }`, in which `brand` is a font file.
fn source(body: &str) -> Design {
    let src = format!("fn main() {{ process fdm; emit part(); }} fn part() -> Solid {{ {body} }}");
    let made = if body.contains("brand") {
        let dir = common::scratch("text_font");
        let fonts = concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../datum-core/tests/fixtures/fonts"
        );
        std::fs::copy(
            format!("{fonts}/NotoSans-wght-subset.ttf"),
            dir.join("a.ttf"),
        )
        .expect("a font");
        let main = dir.join("main.datum");
        std::fs::write(&main, format!("import_font brand \"a.ttf\"; {src}")).expect("a source");
        let made = compile_path(&main);
        std::fs::remove_dir_all(&dir).expect("clean up");
        made
    } else {
        compile(&src)
    };
    assert!(made.accepted(), "{body}: {:?}", made.diagnostics);
    made.design.expect("a design")
}

/// The only text of a design.
fn text_of(d: &Design) -> &TextProfile {
    let mut texts = d.profiles.iter().filter_map(|p| match p {
        Profile::Text(t) => Some(t.as_ref()),
        _ => None,
    });
    let one = texts.next().expect("a text");
    assert!(texts.next().is_none());
    one
}

// Value: protects=the builtin puts readable letters where it says: engraved and raised to the exact
// depth, centred, as wide as text_width; fails_when=the profile is not centred, the stroke or the
// height is not the one asked for, or a letter is missing; why_new=the other tests make their
// profiles by hand; no_claim=several lines
#[test]
fn a_text_profile_engraves_and_raises() {
    let call = "text_profile(\"M6 Ä\", 5mm, stroke: 0.8mm)";
    let build = |b: &mut OcctBackend, body: &str| {
        let d = source(body);
        let area: f64 = placed_areas(text_of(&d)).iter().map(Area::area).sum();
        let h = lower(&d, b).unwrap_or_else(|e| panic!("{body}: {e:?}"));
        assert!(b.brep_check_valid(h).expect("checked"), "{body}");
        (h, area)
    };
    let mut b = fresh();
    let (letters, area) = build(&mut b, &format!("return extrude({call}, 1mm, datum_z());"));
    // M, 6, A and its two dots.
    assert_eq!(b.connected_pieces(letters).expect("pieces"), 5);
    let size = b.measure_bbox_tight(letters).expect("a box");
    let width = compile(
        "fn w() -> Length { return text_width(\"M6 Ä\", 5mm, stroke: 0.8mm); }
         fn main() { process fdm; emit box(w(), 1mm, 1mm); }",
    );
    let block = lower(&width.design.expect("a design"), &mut b).expect("a box");
    let wide = b.measure_bbox_tight(block).expect("a box");
    let near = |a: f64, b: f64| assert!((a - b).abs() < 1e-6, "{a} {b}");
    near(size.max[0] - size.min[0], wide.max[0] - wide.min[0]);
    near(size.max[0], -size.min[0]);
    // The baseline is half a capital below the middle.
    near(size.min[1], -2.5);

    let plate = "box(40mm, 20mm, 3mm)";
    let text = format!("extrude({call}, 1mm, datum_z())");
    let (engraved, _) = build(
        &mut b,
        &format!("return cut({plate}, move({text}, 20mm, 10mm, 2.4mm));"),
    );
    same_volume(&mut b, engraved, 2400.0 - 0.6 * area, 0.0, "engraved");
    let (raised, _) = build(
        &mut b,
        &format!("return fuse({plate}, move({text}, 20mm, 10mm, 2.6mm));"),
    );
    same_volume(&mut b, raised, 2400.0 + 0.6 * area, 0.0, "raised");
}

/// The boxes (left, bottom, right, top) of the letters of `text_profile(<args>)`, one for each group
/// of the kernel's solids that belongs to a letter, in reading order.
fn letter_boxes(b: &mut OcctBackend, args: &str) -> Vec<[f64; 4]> {
    let d = source(&format!(
        "return extrude(text_profile({args}), 1mm, datum_z());"
    ));
    let t = text_of(&d).clone();
    let all = lower(&d, b).unwrap_or_else(|e| panic!("{args}: {e:?}"));
    assert!(b.brep_check_valid(all).expect("checked"), "{args}");
    let area: f64 = placed_areas(&t).iter().map(Area::area).sum();
    // Edges under 5e-5 mm are left out, which shows in the smallest letters.
    same_volume(b, all, area, 1e-7, args);
    let solids = b.solids_of(all).expect("solids");
    let boxes: Vec<_> = solids
        .iter()
        .map(|s| b.measure_bbox_tight(*s).expect("a box"))
        .collect();
    let mut from = 0;
    let letters = t.letters.iter().map(|l| {
        let n = t.shapes[l.shape].areas.len();
        let own = &boxes[from..from + n];
        from += n;
        let low = |k: usize| own.iter().map(|b| b.min[k]).fold(f64::INFINITY, f64::min);
        let high = |k: usize| own.iter().map(|b| b.max[k]).fold(-f64::INFINITY, f64::max);
        [low(0), low(1), high(0), high(1)]
    });
    let letters = letters.collect();
    assert_eq!(from, boxes.len(), "{args}: every solid belongs to a letter");
    letters
}

fn near(got: &[f64], want: &[f64], what: &str) {
    let off = got.iter().zip(want).map(|(g, w)| (g - w).abs());
    let off = off.fold(0.0, f64::max);
    assert!(
        got.len() == want.len() && off < 1e-6,
        "{what}: {got:?} {want:?}"
    );
}

// Value: protects=where the kernel's letters of several lines stand, of the technical lettering and
// of a font: on baselines as far apart as the source says, the block centred, the lines flush,
// centred or ending together, and never touching; fails_when=a line is moved the wrong way, a g
// reaches the Ä below it, or the width depends on `align`; why_new=the unit test has made-up
// letters; no_claim=every font
#[test]
fn lines_stand_where_align_puts_them() {
    let mut b = fresh();
    for (text, options, line) in [
        ("Mg\\nÄ\\n\\nMMM", "", 8.75),
        // The lines of this font are 1362 units apart, its capitals 714 high.
        ("Bg\\nA\\n\\nBBB", ", font: brand", 5.0 * 1362.0 / 714.0),
    ] {
        let width = format!("text_width(\"{text}\", 5mm{options})");
        let block = lower(&source(&format!("return box({width}, 1mm, 1mm);")), &mut b);
        let size = b.measure_bbox_tight(block.expect("a box")).expect("a box");
        let width = size.max[0] - size.min[0];
        for (align, along) in [("left", 0.0), ("center", 0.5), ("right", 1.0)] {
            let args = format!("\"{text}\", 5mm, align: {align}{options}");
            let found = letter_boxes(&mut b, &args);
            let [m, g, a, m1, _, m3] = found[..] else {
                panic!("{found:?}")
            };
            // Three steps between the first baseline and the last, and a capital above it.
            let first = 0.5 * (3.0 * line - 5.0);
            near(&[m[1], m[3]], &[first, first + 5.0], "first line");
            near(&[a[1], m1[1]], &[first - line, -first - 5.0], "baselines");
            assert!(g[1] < first - 1.0 && g[1] - a[3] > 0.2, "{g:?} {a:?}");
            // The last line is the widest one.
            near(&[m1[0], m3[2]], &[-0.5 * width, 0.5 * width], "text_width");
            let at = |left: f64, right: f64| left + along * (right - left);
            let last = at(m1[0], m3[2]);
            near(&[at(m[0], g[2]), at(a[0], a[2])], &[last, last], align);
        }
    }
}

// Value: protects=columns: what stands behind the same number of tabs stands below each other, a
// multiple of 4 heights from where the lines start; fails_when=a tab counts letters instead of going
// to a stop, or a short word in front of it moves the column; why_new=as above; no_claim=center and
// right
#[test]
fn tabs_make_columns() {
    let mut b = fresh();
    let found = letter_boxes(&mut b, "\"I\\tM\\nMMMMM\\tM\\tM\\n\\tM\", 5mm");
    let [i, x1, m, .., fifth, x2, y2, x3] = found[..] else {
        panic!("{found:?}")
    };
    let one = letter_boxes(&mut b, "\"MM\", 5mm");
    // MMMMM is longer than one step: what follows it stands at the second stop, in every line.
    assert!(m[0] + 20.0 < fifth[2]);
    // An M starts half a gap (0.1 heights) behind its pen.
    let stop = |k: f64| i[0] + k * 20.0 + 0.5;
    near(
        &[m[0], x1[0], x2[0], y2[0], x3[0]],
        &[i[0], stop(2.0), stop(2.0), stop(3.0), stop(2.0)],
        "columns",
    );
    near(
        &[x1[2] - x1[0]],
        &[one[0][2] - one[0][0]],
        "the same letter",
    );
}

// Value: protects=every height and stroke that `check` takes can be built, with every letter;
// fails_when=the smallest or largest letters lose features or an edge gets too short for the kernel;
// why_new=the other tests have letters 5 mm high; no_claim=printing them
#[test]
fn every_size_that_is_taken_can_be_built() {
    let mut b = fresh();
    for (height, strokes) in [
        ("0.1mm", ["0.001mm", "0.017mm"]),
        ("10000mm", ["10mm", "1700mm"]),
    ] {
        for stroke in strokes {
            let args = format!("\"{ALL}\", {height}, stroke: {stroke}");
            let found = letter_boxes(&mut b, &args);
            assert_eq!(found.len(), 106, "{args}");
        }
        letter_boxes(
            &mut b,
            &format!("\"AV8ä\\nŧɆÇ\\nfi gB\", {height}, font: brand"),
        );
    }
}

// Value: protects=the heaviest text there is, 256 times the letter with the most edges, as wide as it
// may be, is accepted and built: one valid group with every letter in it; fails_when=its fuel or the
// limit of areas is too small for it, or the letters are built one by one; why_new=the long text above
// does not come from a source, and its letters are light; no_claim=cutting it into a part
#[test]
fn the_heaviest_text_is_built() {
    let mut b = fresh();
    let found = letter_boxes(
        &mut b,
        &format!("\"{}\", 5mm, stroke: 0.85mm", "@".repeat(256)),
    );
    assert_eq!(found.len(), 256);
    // Each stands where the one before it ends.
    assert!(found.windows(2).all(|w| w[0][2] < w[1][0]), "{found:?}");
}

// Value: protects=every character goes out as STEP and comes back as it was; fails_when=a face or a
// hole of a letter is written wrong; why_new=the other STEP files hold a few letters made by hand;
// no_claim=programs other than this kernel
#[test]
fn a_step_file_holds_every_character() {
    let dir = common::scratch("text_sheet");
    let path = dir.join("sheet.step");
    let mut b = fresh();
    let d = source(&format!(
        "return extrude(text_profile(\"{ALL}\", 5mm), 1mm, datum_z());"
    ));
    let sheet = lower(&d, &mut b).unwrap_or_else(|e| panic!("{e:?}"));
    b.write_step(sheet, &path).expect("a STEP file");
    let (back, _) = b.import_step(&path).expect("read by the kernel");
    assert!(b.brep_check_valid(back).expect("checked"));
    let volume = b.volume(sheet).expect("volume");
    same_volume(&mut b, back, volume, 0.0, "the sheet");
    let solids = |b: &mut OcctBackend, h| b.solids_of(h).expect("solids").len();
    assert_eq!(solids(&mut b, back), solids(&mut b, sheet));
    std::fs::remove_dir_all(&dir).expect("clean up");
}
