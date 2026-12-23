//! Exploded sheets: of real designs, with the mounting order given, and on paper alone.

use datum_core::draw::{text_width, CircleP, LineP, SectionKind};
use datum_view_proto::{Mounting, NoOrder, Way};

use super::super::build::{compile, construct, BuildArgs, Compiled, Outcome};
use super::super::mounting::{self, Members};
use super::plane::{cross, distance, Point, Rect};
use super::*;

/// A design as `datum draw` has built it, before anything is known of its mounting.
struct Fixture {
    compiled: Compiled,
    built: Built,
    members: Members,
    /// The order the sheet is drawn with; at first there is none.
    mountings: Mountings,
}

impl Fixture {
    fn of(source: &str) -> Fixture {
        let dir = tempfile::tempdir().unwrap();
        // Its own project file, so one further up is not looked for.
        std::fs::write(dir.path().join("datum.toml"), "").unwrap();
        let design = dir.path().join("design.datum");
        std::fs::write(&design, source).unwrap();
        Fixture::at(&design)
    }

    fn example(name: &str) -> Fixture {
        let examples = concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples/");
        Fixture::at(std::path::Path::new(&format!("{examples}{name}")))
    }

    fn at(design: &std::path::Path) -> Fixture {
        let args = BuildArgs::default();
        let compiled = compile(design, &args);
        let Outcome::Built(mut built) = construct(design, &args, &compiled, None) else {
            panic!("it is a good design")
        };
        let members = Members::of(&built.scene, std::mem::take(&mut built.assembled));
        let none = Mounting {
            assembly: built.scene.assemblies[0].node,
            no_order: Some(NoOrder::default()),
            ..Mounting::default()
        };
        Fixture {
            mountings: Mountings {
                nodes: members.nodes,
                assemblies: vec![none],
            },
            compiled,
            built: *built,
            members,
        }
    }

    fn ways(&self) -> Vec<Way> {
        self.built.scene.assemblies[0].ways.clone()
    }

    /// As if the search had found that everything goes in along these ways.
    fn proven(mut self, ways: Vec<Way>) -> Fixture {
        let checked = |w: Way| Way { checked: true, ..w };
        self.mountings.assemblies[0] = Mounting {
            assembly: self.built.scene.assemblies[0].node,
            ways: ways.into_iter().map(checked).collect(),
            ..Mounting::default()
        };
        self
    }

    fn with<R>(&mut self, by: Units, then: impl FnOnce(&mut Built, &Subject<'_>) -> R) -> R {
        let assembly = self.built.scene.assemblies[0].clone();
        let (design, _) = self.compiled.emitted().unwrap();
        let subject = Subject {
            title: "machine",
            design,
            assembly: &assembly,
            assembled: &self.members.assemblies[0],
            mountings: &self.mountings,
            by,
        };
        then(&mut self.built, &subject)
    }

    fn sheet(&mut self, by: Units) -> Sheet {
        let sheet = self.with(by, draw).unwrap();
        fits(&sheet.layout);
        sheet
    }
}

/// The rows of the part list: number, count, name.
fn rows(layout: &SheetLayout) -> Vec<(usize, usize, String)> {
    let list = of(layout, &SectionKind::PartList);
    let mut out: Vec<(usize, usize, String)> = Vec::new();
    let mut texts = list.texts.iter().map(|t| t.content.as_str()).peekable();
    while let Some(text) = texts.next() {
        match (text, text.parse()) {
            ("No", _) => assert_eq!([texts.next(), texts.next()], [Some("Qty"), Some("Part")]),
            (_, Ok(number)) if number == out.len() + 1 => {
                let count = texts.next().unwrap().parse().unwrap();
                out.push((number, count, texts.next().unwrap().to_string()));
            }
            // The name goes on.
            _ => {
                let name = &mut out.last_mut().unwrap().2;
                *name = format!("{name} {text}");
            }
        }
    }
    out
}

fn row(number: usize, count: usize, name: &str) -> (usize, usize, String) {
    (number, count, name.to_string())
}

fn of<'a>(layout: &'a SheetLayout, kind: &SectionKind) -> &'a datum_core::draw::LayoutSection {
    layout.sections.iter().find(|s| s.kind == *kind).unwrap()
}

/// Number, circle and the line to the part of each balloon.
fn balloons(layout: &SheetLayout) -> Vec<(usize, CircleP, plane::Line)> {
    let of = |s: &datum_core::draw::LayoutSection| match &s.kind {
        SectionKind::Balloon {
            number,
            circle,
            end,
        } => {
            assert_eq!(s.texts[0].content, number.to_string());
            let line = ends(&s.lines[0]);
            assert_eq!(line[1], (end.x, end.y));
            Some((*number, *circle, line))
        }
        _ => None,
    };
    layout.sections.iter().filter_map(of).collect()
}

fn ends(l: &LineP) -> plane::Line {
    [(l.x1, l.y1), (l.x2, l.y2)]
}

fn title(layout: &SheetLayout) -> Vec<&str> {
    let texts = &of(layout, &SectionKind::TitleBlock).texts;
    texts.iter().map(|t| t.content.as_str()).collect()
}

/// What must be so on every sheet: nothing lies on something else or outside, and every line of a
/// balloon ends on a line of the view.
fn fits(layout: &SheetLayout) {
    let border = of(layout, &SectionKind::TitleBlock).rects[0];
    let border = Rect {
        x: border.x,
        y: border.y,
        w: border.w,
        h: border.h,
    };
    let list = of(layout, &SectionKind::PartList);
    let blocks: Vec<Rect> = (list.rects.iter())
        .map(|r| Rect {
            x: r.x,
            y: r.y,
            w: r.w,
            h: r.h,
        })
        .collect();
    for t in layout.sections.iter().flat_map(|s| &s.texts) {
        assert!(border.contains((t.x, t.y)), "{t:?}");
        let end = t.x + text_width(&t.content, t.size);
        assert!(end <= border.x + border.w + 1e-3, "{t:?} is cut");
    }
    for t in &list.texts {
        let end = (t.x + text_width(&t.content, t.size), t.y);
        let inside = |b: &Rect| b.contains((t.x, t.y)) && b.grown(1e-3).contains(end);
        assert!(blocks.iter().any(inside), "{t:?} is cut");
    }
    let view = &of(layout, &SectionKind::Exploded).lines;
    for l in view {
        for p in ends(l) {
            assert!(border.contains(p), "{l:?} is outside");
            assert!(
                !blocks.iter().any(|b| b.contains(p)),
                "{l:?} is on the list"
            );
        }
    }
    let balloons = balloons(layout);
    for (i, (number, c, line)) in balloons.iter().enumerate() {
        let at = (c.x, c.y);
        assert!(border.grown(-c.r).contains(at), "{number} is outside");
        let near = blocks.iter().any(|b| b.grown(c.r).contains(at));
        assert!(!near, "{number} is on the list");
        for l in view {
            assert!(distance(at, ends(l)) > c.r, "{number} is on the view");
        }
        let solid = view.iter().filter(|l| l.kind == EdgeKind::Visible);
        let off = solid.map(|l| distance(line[1], ends(l)));
        let off = off.fold(f64::INFINITY, f64::min);
        assert!(off < 1e-3, "{number} leads to nothing, {off} mm off");
        for (other, d, that) in &balloons[i + 1..] {
            let apart = plane::length([at, (d.x, d.y)]);
            assert!(apart > c.r + d.r, "{number} is on {other}");
            assert!(!cross(*line, *that), "the lines of {number} and {other}");
        }
    }
}

/// A plate with a cover, held by a bolt with a washer, on a table that is not part of it.
const STACK: &str = "\
struct Hole { d: Length }
fn plate(w: Length) -> Solid {
    let body = bore_hole(cylinder(w, 6mm, datum_z()), 9mm, datum_z());
    provide(body.inner, Hole { d: 9mm });
    return body;
}
fn stack() -> Part {
    let base = plate(60mm);
    let cover = plate(40mm);
    let table = reference(move(box(100mm, 100mm, 20mm), -50mm, -50mm, -20mm));
    bolt(base.inner, cover.inner, cap_screw(M8, 20), plain_washer(M8));
    return assembly(base, cover, table);
}
fn main() { process fdm; emit stack(); }
";

#[test]
fn every_part_has_its_number_and_the_table_has_none() {
    let mut stack = Fixture::of(STACK);
    let sheet = stack.sheet(Units::Parts);
    let wanted = [
        row(1, 1, "base"),
        row(2, 1, "cover"),
        row(3, 1, "plain washer ISO 7089 M8"),
        row(4, 1, "cap screw ISO 4762 M8x20"),
    ];
    assert_eq!(rows(&sheet.layout), wanted);
    let numbers: Vec<usize> = balloons(&sheet.layout).iter().map(|b| b.0).collect();
    assert_eq!(numbers, [1, 2, 3, 4]);
    assert_eq!((sheet.rows, sheet.bodies), (4, 4));
    // The table is there, in thinner lines, and does not count for the size.
    let view = &of(&sheet.layout, &SectionKind::Exploded).lines;
    let thin = |l: &&LineP| l.kind == EdgeKind::Visible && l.width < 0.2;
    assert!(view.iter().filter(thin).count() >= 5);
    let title = title(&sheet.layout);
    assert_eq!(title[0], "machine");
    assert!(title[1].contains("assembled: 60 × 60 × 28"), "{title:?}");
    assert_eq!(title[2], "not proven: no mounting order found");
    // The way of the bolt into its hole.
    assert!(view.iter().any(|l| l.kind == EdgeKind::Hidden));
}

#[test]
fn the_same_parts_are_one_row_as_in_the_bill_of_materials() {
    let mut glued = Fixture::example("glued_assembly.datum");
    let sheet = glued.sheet(Units::Parts);
    let rows = rows(&sheet.layout);
    assert_eq!(rows.len(), 6);
    let bom = datum_core::bom::Bom::of(glued.compiled.emitted().unwrap().0);
    assert_eq!(bom.lines.len(), 1);
    for line in &bom.lines {
        let name = format!("{} {} {}", line.kind, line.norm, line.designation);
        let listed = rows.iter().find(|(_, _, n)| *n == name).unwrap();
        assert_eq!((listed.1, line.qty), (3, 3));
    }
    // Copies the source has given names of their own.
    let mut sub = Fixture::example("sub_assembly.datum");
    let wanted = [
        row(1, 3, "a, b, cover"),
        row(2, 4, "cap screw ISO 4762 M8x40"),
    ];
    assert_eq!(super::tests::rows(&sub.sheet(Units::Parts).layout), wanted);
}

/// Such bolts are drawn on the axis of the stack: the order holds for them, the place does not.
#[test]
fn a_proven_order_says_that_the_place_of_a_bolt_is_not_known() {
    let titled = |mut fixture: Fixture| {
        let settled = |orders: &crate::mounting_pose::Orders<'_>, i| orders.settled(i);
        let settled = mounting::settle(&fixture.compiled, &fixture.members, &settled);
        fixture.mountings = settled.unwrap();
        let sheet = fixture.sheet(Units::Parts);
        let title = title(&sheet.layout).into_iter();
        title.map(str::to_string).collect::<Vec<_>>()
    };
    let proven = "mounting order proven: every part leaves the way it goes in";
    let stacked = titled(Fixture::example("bolted_assembly"));
    assert_eq!(stacked[2], proven);
    let entry = mounting::UNPLACED;
    let remark = format!("not checked: {entry} (these bolts stand on the stack axis)");
    assert_eq!((stacked.len(), &stacked[3]), (5, &remark));

    let placed = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/tests/fixtures/hardware/mixed_bolts.datum"
    );
    let placed = titled(Fixture::at(std::path::Path::new(placed)));
    assert_eq!((placed.len(), placed[2].as_str()), (4, proven));
}

#[test]
fn a_print_of_several_bodies_is_one_piece() {
    // The halves of a living hinge and the web between them; there is nothing else.
    let mut hinge = Fixture::example("printed_living_hinge.datum");
    assert_eq!(hinge.built.bodies.len(), 3);
    let none = hinge.with(Units::Parts, draw).unwrap_err();
    assert_eq!(none.code.as_deref(), Some("E0785"));
}

#[test]
fn a_spring_is_listed_with_its_order_data() {
    let mut plunger = Fixture::example("spring_plunger.datum");
    let rows = rows(&plunger.sheet(Units::Parts).layout);
    let spring = &rows.iter().find(|r| r.2.contains("spring")).unwrap().2;
    assert!(
        spring.starts_with("compression spring EN 13906-1"),
        "{spring}"
    );
    assert!(spring.contains("wire dia 2 mm"), "{spring}");
    assert_eq!(rows.len(), 4);
}

#[test]
fn a_group_stays_closed_and_says_what_is_in_it() {
    let mut sub = Fixture::example("sub_assembly.datum");
    let ways = sub.ways();
    let sheet = sub.sheet(Units::Groups);
    let wanted = [
        row(1, 1, "br: 2 x a, b; 2 x cap screw ISO 4762 M8x40"),
        row(2, 1, "cover"),
        row(3, 2, "cap screw ISO 4762 M8x40"),
    ];
    assert_eq!(rows(&sheet.layout), wanted);
    assert!(title(&sheet.layout)[1].starts_with("exploded view, groups apart"));

    // An order alone does not say that a group goes in as one, unless it is what stays.
    let proof = |s: &Sheet| title(&s.layout)[2].to_string();
    let mut proven = sub.proven(ways);
    let whole = "mounting order proven: every part leaves the way it goes in";
    assert_eq!(proof(&proven.sheet(Units::Parts)), whole);
    assert_eq!(proof(&proven.sheet(Units::Groups)), whole);
    let mut turned = proven.ways();
    // The other way round the cover is what stays.
    let is_cover = |w: &Way| proven.built.scene.nodes[w.node as usize].name == "cover";
    let cover = turned.iter().position(is_cover).unwrap();
    let cover = turned.remove(cover);
    for w in &mut turned {
        w.onto = w.onto.filter(|o| *o != cover.node);
        w.out = Some([0.0, 0.0, -1.0]);
    }
    turned[0].onto = Some(cover.node);
    turned.insert(
        0,
        Way {
            node: cover.node,
            ..Way::default()
        },
    );
    let mut turned = proven.proven(turned);
    let other = "not proven: not every group goes in as one";
    assert_eq!(proof(&turned.sheet(Units::Groups)), other);

    // A way with turns is only shown where it leads, and that is no matter of groups.
    for w in turned.mountings.assemblies[0].ways.iter_mut().skip(1) {
        w.checked = false;
    }
    let other = "not proven: not every part goes in the way it leaves here";
    assert_eq!(proof(&turned.sheet(Units::Parts)), other);
}

/// A block of 8 x 8 x 6 mm below a plate, 20 mm in from its front corner. `cover`: with walls and
/// a floor round it too.
fn covered(cover: bool) -> Fixture {
    let around = if cover {
        "cut(box(60mm, 60mm, 40mm), move(box(50mm, 50mm, 30mm), 5mm, 5mm, 5mm))"
    } else {
        "move(box(60mm, 60mm, 3mm), 0mm, 0mm, 26mm)"
    };
    let source = format!(
        "fn plate() -> Solid {{ return {around}; }}
fn post() -> Solid {{ return move(box(8mm, 8mm, 6mm), 32mm, 20mm, 20mm); }}
fn main() {{ process fdm; emit union(plate(), post()); }}
"
    );
    let fixture = Fixture::of(&source);
    let [plate, post] = fixture.ways()[..] else {
        panic!("two parts")
    };
    let post = Way {
        onto: Some(plate.node),
        // From the inside of a closed box it goes nowhere.
        out: (!cover).then_some([0.0, 0.0, -1.0]),
        ..post
    };
    fixture.proven(vec![plate, post])
}

#[test]
fn a_part_behind_another_one_comes_out_or_is_called_hidden() {
    let mut below = covered(false);
    let seen_at = |spread: f64, fixture: &mut Fixture| {
        fixture.with(Units::Parts, |built, subject| {
            let root = ShapeId(subject.assembled.shape);
            let emitted = Deliverable::new(subject.design, Some(root));
            let list = listed(subject, &emitted, &built.scene);
            let mountings = Some(subject.mountings);
            let e = Explosion::new(&built.scene, mountings, Units::Parts, spread, &|_| true);
            let bodies: Vec<_> = built.bodies.iter().map(|b| (b.node, b.handle)).collect();
            let none = BTreeMap::new();
            let picture = project(built, &bodies, &e, Units::Parts, &list, &none);
            picture.unwrap().seen()
        })
    };
    assert_eq!(seen_at(SPREADS[0], &mut below), [1, 0]);
    let sheet = below.sheet(Units::Parts);
    assert_eq!(sheet.hidden, [""; 0]);
    assert_eq!(balloons(&sheet.layout).len(), 2);
    assert_eq!(rows(&sheet.layout), [row(1, 1, "plate"), row(2, 1, "post")]);

    let mut inside = covered(true);
    let sheet = inside.sheet(Units::Parts);
    assert_eq!(sheet.hidden, ["2 `post`"]);
    let wanted = [row(1, 1, "plate"), row(2, 1, "post (hidden)")];
    assert_eq!(rows(&sheet.layout), wanted);
    let numbers: Vec<usize> = balloons(&sheet.layout).iter().map(|b| b.0).collect();
    assert_eq!(numbers, [1], "there is nothing of 2 to point at");
}

/// The triangles choose the gap, the kernel's lines say which parts are hidden: with the gap that is
/// chosen it must be no more of them than with any other.
#[test]
fn the_gap_is_wide_enough_for_the_lines_too() {
    let gland = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/tests/fixtures/hardware/gland_in_a_lid.datum"
    );
    let mut differs = 0;
    for (mut fixture, by) in [
        (covered(false), Units::Parts),
        (covered(true), Units::Parts),
        (Fixture::example("glued_assembly.datum"), Units::Parts),
        (Fixture::example("sub_assembly.datum"), Units::Parts),
        (Fixture::example("sub_assembly.datum"), Units::Groups),
        (Fixture::at(std::path::Path::new(gland)), Units::Parts),
    ] {
        fixture.with(by, |built, subject| {
            let root = ShapeId(subject.assembled.shape);
            let emitted = Deliverable::new(subject.design, Some(root));
            let list = listed(subject, &emitted, &built.scene);
            let bodies: Vec<_> = built.bodies.iter().map(|b| (b.node, b.handle)).collect();
            let scene = built.scene.clone();
            let mut hidden = |e: &Explosion| {
                let picture = project(built, &bodies, e, by, &list, &BTreeMap::new());
                let seen = picture.unwrap().seen();
                seen.into_iter().filter(|seen| *seen == 0).count()
            };
            let of = |spread| {
                let mountings = Some(subject.mountings);
                Explosion::new(&scene, mountings, by, spread, &|_| true)
            };
            let all = SPREADS.map(|spread| hidden(&of(spread)));
            let chosen = hidden(&far_enough(&scene, subject, &list).unwrap());
            assert_eq!(Some(&chosen), all.iter().min(), "{}: {all:?}", list[0].name);
            differs += usize::from(all[0] > chosen);
        });
    }
    assert!(differs > 1, "the first gap is not always enough: {differs}");
}

#[test]
fn a_body_is_moved_as_its_pose_says() {
    let pose = Pose::turned([0.3, -0.7, 1.1]).then(&Pose::shifted([5.0, -2.0, 8.0]));
    let transform = transform(&pose);
    for p in [[0.0; 3], [1.0, 2.0, 3.0], [-4.0, 0.5, 9.0]] {
        let (a, b) = (pose.point(p), transform.apply(p));
        assert!((0..3).all(|k| (a[k] - b[k]).abs() < 1e-9), "{a:?} {b:?}");
    }
}

/// `count` squares in rows, every one with a smaller square before it that hides a part of it.
fn crowd(count: usize) -> Picture {
    let square = |x: f64, y: f64, size: f64| {
        let [a, b, c, d]: [Point; 4] = [(x, y), (x + size, y), (x + size, y + size), (x, y + size)];
        vec![[a, b], [b, c], [c, d], [d, a]]
    };
    let place = |i: usize| (30.0 * (i % 15) as f64, 30.0 * (i / 15) as f64);
    let bodies = (0..count).flat_map(|i| {
        let (x, y) = place(i / 2);
        let (x, size) = if i % 2 == 0 {
            (x, 20.0)
        } else {
            (x + 24.0, 3.0)
        };
        let shown = |piece: Option<(usize, usize)>| Shown {
            piece,
            seen: square(x, y, size),
            hidden: Vec::new(),
        };
        [shown(Some((i, 0)))]
    });
    let rows = (0..count).map(|i| Row {
        name: format!("part_with_a_long_name_{i} of the machine"),
        count: 1,
    });
    Picture {
        bodies: bodies.collect(),
        ways: Vec::new(),
        rows: rows.collect(),
    }
}

#[test]
fn many_parts_get_a_larger_sheet_and_every_balloon_its_own_place() {
    let title = |_: f64| std::array::from_fn(|_| String::new());
    for count in [2, 40, 130] {
        let picture = crowd(count);
        let layout = paper::layout(&picture, title).unwrap();
        fits(&layout);
        let balloons = balloons(&layout);
        assert_eq!(balloons.len(), count);
        assert_eq!(
            layout.sheet_w > 297.0,
            count > 2,
            "{count}: {}",
            layout.sheet_w
        );
        // Each line ends on its own part: the four lines of it come one after the other.
        let view = &of(&layout, &SectionKind::Exploded).lines;
        for (number, _, line) in &balloons {
            let own = &view[4 * (number - 1)..4 * number];
            let off = own.iter().map(|l| distance(line[1], ends(l)));
            assert!(off.fold(f64::INFINITY, f64::min) < 1e-3, "{number}");
        }
        assert_eq!(paper::layout(&picture, title).unwrap(), layout);
    }
}

/// Sixty parts at one end of a long rail: there are not enough places near them for as many
/// balloons, however large the sheet.
#[test]
fn a_crowd_in_a_corner_gets_no_sheet_larger_than_a0() {
    let rect = |x: f64, y: f64, w: f64, h: f64| {
        let [a, b, c, d]: [Point; 4] = [(x, y), (x + w, y), (x + w, y + h), (x, y + h)];
        vec![[a, b], [b, c], [c, d], [d, a]]
    };
    let shown = |i: usize, seen| Shown {
        piece: Some((i, 0)),
        seen,
        hidden: Vec::new(),
    };
    let small = (1..61).map(|i| {
        let (x, y) = (2.2 * (i % 10) as f64, 2.2 * (i / 10) as f64);
        shown(i, rect(x, 40.0 + y, 2.0, 2.0))
    });
    let rows = (0..61).map(|i| Row {
        name: format!("p{i}"),
        count: 1,
    });
    let picture = Picture {
        bodies: std::iter::once(shown(0, rect(0.0, 0.0, 3000.0, 30.0)))
            .chain(small)
            .collect(),
        ways: Vec::new(),
        rows: rows.collect(),
    };
    let title = |_: f64| std::array::from_fn(|_| String::new());
    let layout = paper::layout(&picture, title).unwrap();
    assert!(layout.sheet_w < 1190.0, "{}", layout.sheet_w);
    let balloons = balloons(&layout);
    assert_eq!(balloons.len(), 61);
    for (i, (number, c, _)) in balloons.iter().enumerate() {
        for (other, d, _) in &balloons[i + 1..] {
            let apart = plane::length([(c.x, c.y), (d.x, d.y)]);
            assert!(apart > c.r + d.r, "{number} is on {other}");
        }
    }
    assert_eq!(paper::layout(&picture, title).unwrap(), layout);
}

#[test]
fn a_title_too_long_for_the_sheet_is_cut_off() {
    let long = "a_deliverable_with_a_long_name_".repeat(10);
    let more = "ä".repeat(400);
    let title = |_: f64| [&long, "", &more, "short", "last"].map(String::from);
    let layout = paper::layout(&crowd(2), title).unwrap();
    fits(&layout);
    let rows = super::tests::title(&layout);
    let begins = rows[0].strip_suffix("...").unwrap();
    assert!(begins.len() > 80 && long.starts_with(begins), "{begins}");
    assert_eq!(rows[2..], ["short", "last"], "the empty one is left out");
}

/// A thread is thousands of lines that are all smaller than a printer's dot.
#[test]
fn lines_too_small_to_print_do_not_fill_the_file() {
    let title = |_: f64| std::array::from_fn(|_| String::new());
    let lines = |picture: &Picture| {
        let layout = paper::layout(picture, title).unwrap();
        let view = of(&layout, &SectionKind::Exploded).lines.iter();
        view.map(ends).collect::<Vec<_>>()
    };
    let mut picture = crowd(2);
    let plain = lines(&picture);
    // Ten turns of 1 mm on a part of 20 mm, each in 3000 pieces.
    let at = |i: usize| {
        let a = i as f64 / 3000.0 * std::f64::consts::TAU;
        (10.0 + 0.5 * a.cos(), 10.0 + 0.5 * a.sin() + a * 0.05)
    };
    let thread = (0..30_000).map(|i| [at(i), at(i + 1)]);
    picture.bodies[0].seen.extend(thread);
    let threaded = lines(&picture);
    assert!(plain.iter().all(|l| threaded.contains(l)), "as before");
    let more = threaded.len() - plain.len();
    assert!((100..10_000).contains(&more), "{more}");
    // A part of nothing but such lines is a dot.
    picture.bodies[0].seen.truncate(4);
    picture.bodies[1].seen = (0..50).map(|i| [at(i), at(i + 1)]).collect();
    assert!(lines(&picture).len() > 4);
}

/// Two screws of a kind behind a plate. The end of a shank is no screw one knows, but something to
/// point at; a corner of one is not.
#[test]
fn what_peeps_out_has_its_number_and_is_not_called_hidden() {
    let title = |_: f64| std::array::from_fn(|_| String::new());
    // Round each of the screws one sees so much of a square of 10 mm.
    let behind = |shares: [f64; 2]| {
        let mut picture = crowd(1);
        picture.rows.push(Row {
            name: "screw".to_string(),
            count: 2,
        });
        for (piece, share) in shares.into_iter().enumerate() {
            let x = 30.0 + 15.0 * piece as f64;
            let line = |y: f64, w: f64| [(x, y), (x + w, y)];
            picture.bodies.push(Shown {
                piece: Some((1, piece)),
                seen: vec![line(0.0, 10.0); (4.0 * share) as usize]
                    .into_iter()
                    .chain([line(5.0, 40.0 * (share % 0.25))])
                    .collect(),
                hidden: vec![line(0.0, 10.0), line(10.0, 10.0)],
            });
        }
        let layout = paper::layout(&picture, title).unwrap();
        fits(&layout);
        let numbers = balloons(&layout).iter().any(|b| b.0 == 2);
        let name = rows(&layout)[1].2.clone();
        (name, numbers, picture.pointed_at()[1..].to_vec())
    };
    let wanted = |name: &str, at: [bool; 2]| (name.to_string(), at != [false; 2], at.to_vec());
    let one = wanted("screw (1 of 2 hidden)", [true, false]);
    assert_eq!(behind([0.2, 0.0]), one);
    assert_eq!(behind([0.02, 0.05]), wanted("screw (hidden)", [false; 2]));
    assert_eq!(behind([0.2, 0.15]), wanted("screw", [true; 2]));
    // One that shows itself is the better one to point at.
    assert_eq!(behind([0.2, 0.6]), wanted("screw", [false, true]));
}

#[test]
fn a_part_that_is_only_a_line_on_the_paper_is_drawn() {
    let mut picture = crowd(2);
    picture.bodies[1].seen = vec![[(24.0, 0.0), (24.0, 9.0)]];
    let title = |_: f64| std::array::from_fn(|_| String::new());
    fits(&paper::layout(&picture, title).unwrap());
    assert!(paper::layout(&Picture::default(), title).is_none());
}
