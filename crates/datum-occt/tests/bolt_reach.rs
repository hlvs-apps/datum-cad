//! Whether a bolt gets to the part it is screwed into, and where its head sits, against plain
//! arithmetic: lids of random thickness and seat, washers, parts between, thread holes of every
//! kind, the lid modelled, from a STEP and from an STL.

mod common;

use datum_core::assembly::{build_graph, solve, Transform};
use datum_core::assembly_export::plan_assembly_export;
use datum_core::geom::GeometryBackend;
use datum_core::insertion::{solve_order, InsertionOrder, OrderOutcome};
use datum_core::ir::Design;
use datum_core::pipeline::{compile, compile_path};
use datum_occt::OcctBackend;
use std::path::Path;

/// The M3 of the cases: head, height of the head, washer.
const HEAD: f64 = 5.5;
const HEAD_HEIGHT: f64 = 3.0;
const WASHER: f64 = 0.5;

struct Random(u64);

impl Random {
    fn below(&mut self, n: u64) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 11) % n
    }
    fn of<T: Copy>(&mut self, from: &[T]) -> T {
        from[self.below(from.len() as u64) as usize]
    }
    /// From `a` to `b` in halves of a millimetre.
    fn halves(&mut self, a: f64, b: f64) -> f64 {
        a + 0.5 * self.below((2.0 * (b - a)) as u64 + 1) as f64
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Lid {
    Modelled,
    Step,
    Stl,
}

#[derive(Clone, Copy, Debug)]
struct Case {
    lid: Lid,
    /// Its thickness, how deep the seat is, and how wide (0: a pocket with a wall under one side of
    /// the head).
    thick: f64,
    deep: f64,
    wide: f64,
    washer: bool,
    /// A part between lid and base (0: none).
    between: f64,
    bolt: f64,
    /// The hole in the base: its width and depth, and how deep it is wider first.
    hole: f64,
    depth: f64,
    entry: f64,
    /// How far under the base's face the mate frame lies.
    frame: f64,
    /// All of it turned, about an axis that is none of the world's.
    turn: f64,
}

#[derive(Debug, PartialEq)]
enum Expected {
    Engaged(f64),
    Short(f64),
    /// In the wide first stretch of the hole: nobody can say what holds it there.
    Undecided,
    TooLong,
}

impl Case {
    fn random(r: &mut Random) -> Case {
        let thick = r.halves(2.0, 16.0);
        Case {
            lid: r.of(&[Lid::Modelled, Lid::Step, Lid::Stl]),
            thick,
            deep: r.halves(0.0, thick - 1.5),
            wide: r.of(&[6.5, 7.4, 0.0]),
            washer: r.below(2) == 0,
            between: r.of(&[0.0, 0.0, 2.5]),
            bolt: r.of(&[6.0, 8.0, 10.0, 12.0, 16.0, 20.0]),
            hole: r.of(&[2.5, 3.0, 3.4]),
            depth: r.halves(4.0, 18.0),
            entry: r.of(&[0.0, 0.0, 2.0]),
            frame: r.of(&[0.0, 0.0, 7.0]),
            turn: r.of(&[0.0, 37.0]),
        }
    }

    /// How far it is from under the head to the base.
    fn needed(&self) -> f64 {
        let across = if self.washer { 7.0 } else { HEAD };
        let seat = if self.wide > across {
            self.thick - self.deep
        } else {
            self.thick
        };
        self.between + seat + if self.washer { WASHER } else { 0.0 }
    }

    fn expected(&self) -> Expected {
        let inside = self.bolt - self.needed();
        let entry = if self.hole < 3.2 { self.entry } else { 0.0 };
        if inside <= 0.0 {
            Expected::Short(self.needed())
        } else if inside <= entry {
            Expected::Undecided
        } else if inside > self.depth {
            Expected::TooLong
        } else {
            Expected::Engaged(inside - entry)
        }
    }

    fn lid_source(&self) -> String {
        let Case {
            thick, deep, wide, ..
        } = self;
        let seat = if *wide > 0.0 {
            format!("cylinder({wide}mm, 40mm, z)")
        } else {
            "move(box(12mm, 12mm, 40mm), -10mm, -6mm, 0mm)".to_string()
        };
        format!(
            "fn lid() -> Solid {{
    let z = datum_z();
    return cut(move(box(24mm, 24mm, {thick}mm), -12mm, -12mm, 0mm),
        fuse(move(cylinder(3.4mm, 40mm, z), 0mm, 0mm, -5mm), move({seat}, 0mm, 0mm, {}mm)));
}}
",
            thick - deep
        )
    }

    fn compiled(&self, dir: &Path) -> Design {
        let import = match self.lid {
            Lid::Modelled => String::new(),
            Lid::Step | Lid::Stl => {
                let alone = compile(&format!(
                    "fn main() {{ process fdm; emit lid(); }}\n{}",
                    self.lid_source()
                ));
                let mut b = OcctBackend::new();
                let h = datum_core::geom::lower(&alone.design.expect("a lid"), &mut b).unwrap();
                if self.lid == Lid::Step {
                    b.write_step(h, &dir.join("lid.step")).unwrap();
                    "import_geometry bought \"lid.step\";\n".into()
                } else {
                    b.write_stl(h, &dir.join("lid.stl"), 0.01).unwrap();
                    "import_geometry bought \"lid.stl\";\n".into()
                }
            }
        };
        let lid = if import.is_empty() { "lid()" } else { "bought" };
        let Case {
            between,
            bolt,
            hole,
            depth,
            entry,
            frame,
            turn,
            ..
        } = self;
        let washer = if self.washer {
            ", plain_washer(M3)"
        } else {
            ""
        };
        let (shim, shims) = if *between > 0.0 {
            (
                format!(
                    "    let shim = turned(cut(move(box(24mm, 24mm, {between}mm), -12mm, -12mm, 0mm), move(cylinder(3.6mm, 40mm, z), 0mm, 0mm, -5mm)));
    let side = turned(move(cylinder(1mm, 1mm, z), 9mm, 9mm, 0mm));
    glue(provide(base.shim, Hole {{ d: 1mm }}, side), provide(shim.base, Hole {{ d: 1mm }}, side));\n"
                ),
                ", shim",
            )
        } else {
            (String::new(), "")
        };
        let entry = if *entry > 0.0 {
            format!(
                "move(cylinder(3.6mm, {}mm, z), 0mm, 0mm, -{entry}mm)",
                entry + 1.0
            )
        } else {
            "move(cylinder(1mm, 2mm, z), 0mm, 0mm, -1mm)".into()
        };
        let source = format!(
            "{import}struct Hole {{ d: Length }}
fn main() {{ process fdm; emit it(); }}
fn turned(s: Solid) -> Solid {{ return rotate(s, 1, 2, 0, {turn}deg); }}
{}fn it() -> Part {{
    let z = datum_z();
    let base = turned(cut(move(box(40mm, 40mm, 40mm), -20mm, -20mm, -40mm),
        fuse(move(cylinder({hole}mm, {}mm, z), 0mm, 0mm, -{depth}mm), {entry})));
    let lid = turned(move({lid}, 0mm, 0mm, {between}mm));
{shim}    let at = turned(move(cylinder(3mm, 1mm, z), 0mm, 0mm, -{frame}mm));
    bolt(provide(base.h, Hole {{ d: 3mm }}, at), provide(lid.h, Hole {{ d: 3mm }}, at), cap_screw(M3, {bolt}){washer});
    return assembly(base, lid{shims});
}}
",
            if import.is_empty() { self.lid_source() } else { String::new() },
            depth + 1.0,
        );
        let path = dir.join("design.datum");
        std::fs::write(&path, &source).unwrap();
        let r = compile_path(&path);
        assert!(r.accepted(), "{:?}\n{source}", r.diagnostics);
        r.design.expect("an IR")
    }
}

/// Holds one case against the arithmetic; returns what it is a case of.
fn hold(case: &Case, dir: &Path) -> &'static str {
    let d = case.compiled(dir);
    let (g, mut b) = (build_graph(&d), OcctBackend::new());
    let s = solve(&d, &g);
    let order = solve_order(&d, &g, &s, &mut b);
    let expected = case.expected();
    let kind = match expected {
        Expected::Engaged(deep) => {
            assert_eq!(
                order.outcome,
                OrderOutcome::Ordered,
                "{case:?}: {}",
                order.detail
            );
            let engaged = order.hardware[0].engaged;
            assert!(
                (engaged - deep).abs() < 1e-4,
                "{case:?}: {engaged}, not {deep}"
            );
            "engaged"
        }
        Expected::Short(needed) => {
            assert_eq!(
                order.outcome,
                OrderOutcome::Blocked,
                "{case:?}: {}",
                order.detail
            );
            let told = format!(
                "it is {} mm long, and its head comes to rest on `lid` (part #1) {needed} mm from \
                 where `base` (part #0) begins",
                case.bolt
            );
            assert!(order.detail.contains(&told), "{case:?}: {}", order.detail);
            assert_eq!(order.stuck_hardware.len(), 1, "{case:?}");
            "short"
        }
        Expected::Undecided => {
            assert_eq!(
                order.outcome,
                OrderOutcome::Indeterminate,
                "{case:?}: {}",
                order.detail
            );
            assert!(
                order.detail.contains("a hole wider than its thread"),
                "{case:?}: {}",
                order.detail
            );
            "undecided"
        }
        Expected::TooLong => {
            assert_eq!(
                order.outcome,
                OrderOutcome::Blocked,
                "{case:?}: {}",
                order.detail
            );
            assert!(
                order.detail.contains("has no hole for its shank there"),
                "{case:?}: {}",
                order.detail
            );
            "too long"
        }
    };
    // Where the screw is drawn: its centre of mass.
    let plan = plan_assembly_export(&d, &g, &s, &mut b).expect("every fastener has its place");
    let screw = plan.items.iter().find(|i| i.name.starts_with("ISO 4762"));
    let centre = b.centroid(screw.expect("a screw").handle).unwrap();
    let (shank, head) = (2.25 * case.bolt, 0.25 * HEAD * HEAD * HEAD_HEIGHT);
    let tip = case.needed() - case.bolt;
    let along =
        tip + (shank * 0.5 * case.bolt + head * (case.bolt + 0.5 * HEAD_HEIGHT)) / (shank + head);
    let unit = 5.0_f64.sqrt().recip();
    let turn = Transform::rotation(unit, 2.0 * unit, 0.0, case.turn.to_radians()).unwrap();
    let there = turn.apply([0.0, 0.0, along]);
    for k in 0..3 {
        assert!(
            (centre[k] - there[k]).abs() < 1e-4,
            "{case:?}: at {centre:?}, not {there:?}"
        );
    }
    kind
}

// Value: protects=a bolt is ordered exactly when it gets into the part it is screwed into, and as
// deep as it says, wherever its head sits: in a seat, on a wall beside one, on a washer, on an STL,
// over a part between, with the mate frame off the face; and it is drawn there;
// fails_when=its length is not held against where that part begins, or a head is put on the highest
// point of a mesh; why_new=a 12 mm bolt through a 16 mm lid was ordered; seam=none; no_claim=holes
// that are not round, or not on the bolt's line.
#[test]
fn a_bolt_reaches_as_far_as_its_length_says() {
    let dir = common::scratch("bolt_reach");
    let mut random = Random(0x5eed_395e);
    let mut met = std::collections::BTreeMap::new();
    for _ in 0..14 {
        let case = Case::random(&mut random);
        // (A tip right at the floor of its hole is no case of its own.)
        if (case.bolt - case.needed() - case.depth).abs() < 0.1 {
            continue;
        }
        *met.entry(hold(&case, &dir)).or_insert(0) += 1;
    }
    let kinds: Vec<&str> = met.keys().copied().collect();
    assert_eq!(
        kinds,
        ["engaged", "short", "too long", "undecided"],
        "{met:?}"
    );
    let _ = std::fs::remove_dir_all(&dir);
}

const SHAPES: &str = "fn bar(d: Length, from: Length, to: Length) -> Solid {
    return move(cylinder(d, to - from, datum_z()), 0mm, 0mm, from);
}
fn plate(w: Length, from: Length, to: Length) -> Solid {
    return move(box(w, w, to - from), -w / 2, -w / 2, from);
}
";

/// The source `body` is the middle of.
fn source(body: &str) -> String {
    format!(
        "struct Hole {{ d: Length }}
fn main() {{ process fdm; emit it(); }}
{SHAPES}fn it() -> Part {{
    let at = bar(3mm, 0mm, 1mm);
{body}
}}
"
    )
}

fn design(body: &str) -> Design {
    let source = source(body);
    let r = compile(&source);
    assert!(r.accepted(), "{:?}\n{source}", r.diagnostics);
    r.design.expect("an IR")
}

fn ordered(body: &str) -> InsertionOrder {
    let d = design(body);
    let g = build_graph(&d);
    solve_order(&d, &g, &solve(&d, &g), &mut OcctBackend::new())
}

/// From where to where (mm) along Z the first screw of `body` reaches in the assembled STEP.
fn drawn(body: &str) -> [f64; 2] {
    let d = design(body);
    let (g, mut b) = (build_graph(&d), OcctBackend::new());
    let plan = plan_assembly_export(&d, &g, &solve(&d, &g), &mut b).expect("a plan");
    let screw = plan.items.iter().find(|i| i.name.starts_with("ISO 4762"));
    let at = b
        .measure_bbox_tight(screw.expect("a screw").handle)
        .unwrap();
    [at.min[2], at.max[2]]
}

fn engaged(body: &str, deep: f64) {
    let order = ordered(body);
    assert!(order.is_ordered(), "{body}: {}", order.detail);
    let found = order.hardware[0].engaged;
    assert!((found - deep).abs() < 1e-4, "{body}: {found}, not {deep}");
}

fn refused(body: &str, outcome: OrderOutcome, why: &str) {
    let order = ordered(body);
    assert_eq!(order.outcome, outcome, "{body}: {}", order.detail);
    assert!(order.detail.contains(why), "{body}: {}", order.detail);
}

// Value: protects=what a bolt is screwed into is told by what stands about it, not by the mate frame
// alone: a nut that is a part, a boss that comes up through the lid, a lid that reaches into a wide
// hole, an insert in one; fails_when=the frame's plane, or the first face about the bolt, is taken
// for the beginning of the thread; why_new=the random cases have plates alone; seam=none;
// no_claim=whether a hole wider than the bolt holds it.
#[test]
fn the_thread_is_where_the_part_is() {
    let bolt = |into: &str, held: &str, length: u32| {
        format!(
            "    bolt(provide({into}.h, Hole {{ d: 3mm }}, at), provide({held}.h, Hole {{ d: 3mm }}, at), \
             cap_screw(M3, {length}));\n"
        )
    };
    // A nut under the plate it holds the lid to.
    let nut = |length| {
        format!(
            "    let plates = cut(plate(20mm, 0mm, 5mm), bar(3.4mm, -1mm, 9mm));
    let nut = cut(plate(6mm, -3mm, 0mm), bar(2.5mm, -4mm, 1mm));
    let lid = cut(plate(20mm, 5mm, 8mm), bar(3.4mm, 4mm, 9mm));
    glue(provide(plates.n, Hole {{ d: 1mm }}, at), provide(nut.p, Hole {{ d: 1mm }}, at));
{}    return assembly(plates, nut, lid);",
            bolt("nut", "lid", length)
        )
    };
    engaged(&nut(10), 2.0);
    refused(
        &nut(8),
        OrderOutcome::Blocked,
        "8 mm from where `nut` (part #1) begins",
    );
    // A boss with the thread, up through the lid.
    let boss = |length| {
        format!(
            "    let base = cut(fuse(plate(30mm, -20mm, 0mm), bar(5mm, -1mm, 6mm)), bar(2.5mm, -15mm, 7mm));
    let lid = cut(plate(30mm, 0mm, 8mm), fuse(bar(5.2mm, -1mm, 6.2mm), bar(3.4mm, 5mm, 9mm)));
{}    return assembly(base, lid);",
            bolt("base", "lid", length)
        )
    };
    engaged(&boss(6), 4.0);
    // A lid that reaches into a wide hole, as deep as the bolt or not.
    let spigot = |length| {
        format!(
            "    let base = cut(plate(30mm, -20mm, 0mm), fuse(bar(5.2mm, -8mm, 1mm), bar(3.4mm, -19mm, 1mm)));
    let lid = cut(fuse(plate(30mm, 0mm, 3mm), bar(5mm, -7.5mm, 1mm)), bar(3.2mm, -9mm, 4mm));
{}    return assembly(base, lid);",
            bolt("base", "lid", length)
        )
    };
    refused(
        &spigot(10),
        OrderOutcome::Blocked,
        "ends inside `lid` (part #1), before it gets to `base`",
    );
    engaged(&spigot(16), 13.0);
    // A wide hole with a narrow vent: whether an insert holds the bolt is not known.
    let vent = |length| {
        format!(
            "    let base = cut(plate(30mm, -20mm, 0mm), fuse(bar(4.2mm, -6mm, 1mm), bar(2.5mm, -21mm, 1mm)));
    let lid = cut(plate(30mm, 0mm, 5mm), bar(3.4mm, -1mm, 6mm));
{}    return assembly(base, lid);",
            bolt("base", "lid", length)
        )
    };
    refused(
        &vent(8),
        OrderOutcome::Indeterminate,
        "is not shown to reach its thread: it ends in a hole wider than its thread, 3 mm before",
    );
    engaged(&vent(16), 5.0);
    // The floor of a drilled hole is no thread, whatever its shape.
    let drilled = "    let tip = move(cone(3.4mm, 0.2mm, 1mm, datum_z()), 0mm, 0mm, 0mm);
    let base = cut(plate(30mm, -20mm, 0mm), fuse(bar(3.4mm, -10mm, 1mm), move(rotate(tip, 1, 0, 0, 180deg), 0mm, 0mm, -9.9mm)));
    let lid = cut(plate(30mm, 0mm, 5mm), bar(3.4mm, -1mm, 6mm));
";
    engaged(
        &format!(
            "{drilled}{}    return assembly(base, lid);",
            bolt("base", "lid", 12)
        ),
        7.0,
    );
}

// Value: protects=a washer that the opening over it does not let through lies under the roof, where the
// bolt reaches its thread, and on the roof when the bolt is long enough for that; fails_when=it is put
// on the outermost face whatever the bolt's length, and a bolt under a roof counts as too short;
// why_new=nothing asked how far a bolt gets; seam=none; no_claim=a roof with a hole for a key alone (the
// tool room asks for the head's width).
#[test]
fn a_washer_lies_under_the_roof_that_lets_only_the_head_through() {
    let tube = |opening: f64, length: u32| {
        format!(
            "    let base = cut(plate(30mm, -20mm, 0mm), bar(2.5mm, -15mm, 1mm));
    let walls = fuse(plate(30mm, 0mm, 4mm), move(box(4mm, 30mm, 24mm), -15mm, -15mm, 0mm), plate(30mm, 22mm, 24mm));
    let lid = cut(walls, fuse(bar(3.4mm, -1mm, 5mm), bar({opening}mm, 21mm, 25mm)));
    bolt(provide(base.h, Hole {{ d: 3mm }}, at), provide(lid.h, Hole {{ d: 3mm }}, at), cap_screw(M3, {length}), plain_washer(M3));
    return assembly(base, lid);"
        )
    };
    // (The room for the tool is as wide as the head: 5.5 mm.)
    engaged(&tube(6.0, 12), 7.5);
    engaged(&tube(6.0, 30), 5.5);
    engaged(&tube(8.0, 12), 7.5);
    refused(
        &tube(3.4, 12),
        OrderOutcome::Blocked,
        "on `lid` (part #1) 24.5 mm from where `base` (part #0) begins",
    );
}

// Value: protects=a bolt between two parts that are not mounted is not asked how far it gets, and leaves
// the order alone; fails_when=one that is too short makes the order of the others undecided;
// why_new=the reach of every bolt is measured now; seam=none; no_claim=such a bolt.
#[test]
fn a_bolt_between_two_references_is_nobodys() {
    let order = ordered(
        "    let base = reference(cut(plate(30mm, -20mm, 0mm), bar(2.5mm, -9mm, 1mm)));
    let lid = reference(cut(plate(30mm, 0mm, 16mm), bar(3.4mm, -1mm, 17mm)));
    let floor = plate(60mm, -25mm, -20mm);
    let on = move(at, 5mm, 5mm, -20mm);
    glue(provide(floor.on, Hole { d: 1mm }, on), provide(base.on, Hole { d: 1mm }, on));
    let tag = move(box(5mm, 5mm, 5mm), 20mm, 20mm, -20mm);
    let by = move(at, 22mm, 22mm, -20mm);
    glue(provide(floor.by, Hole { d: 1mm }, by), provide(tag.by, Hole { d: 1mm }, by));
    bolt(provide(base.h, Hole { d: 3mm }, at), provide(lid.h, Hole { d: 3mm }, at), cap_screw(M3, 12));
    return assembly(floor, base, lid, tag);",
    );
    assert!(order.is_ordered(), "{}", order.detail);
    assert_eq!((&order.order[..], order.hardware.len()), (&[0, 3][..], 0));
}

// Value: protects=a bolt between two bought parts that go onto the machine in a step of their own is put
// in there, so it has to reach its thread; fails_when=it is taken for one nobody puts in, and the
// instructions list a bolt that holds nothing; why_new=which bought parts have a step is read off what
// they are fixed to; seam=none; no_claim=which ones do.
#[test]
fn a_bolt_between_two_references_with_a_step_is_put_in() {
    let bridge = |length: u32| {
        format!(
            "    let floor = plate(80mm, -30mm, -25mm);
    let left = move(plate(5mm, -25mm, -20mm), -12mm, 0mm, 0mm);
    let right = move(plate(5mm, -25mm, -20mm), 12mm, 0mm, 0mm);
    let base = reference(cut(plate(30mm, -20mm, 0mm), bar(2.5mm, -9mm, 1mm)));
    let lid = reference(cut(plate(30mm, 0mm, 16mm), bar(3.4mm, -1mm, 17mm)));
    let fl = move(at, -12mm, 0mm, -25mm);
    let fr = move(at, 12mm, 0mm, -25mm);
    let bl = move(at, -12mm, 0mm, -20mm);
    let br = move(at, 12mm, 0mm, -20mm);
    glue(provide(floor.l, Hole {{ d: 1mm }}, fl), provide(left.f, Hole {{ d: 1mm }}, fl));
    glue(provide(floor.r, Hole {{ d: 1mm }}, fr), provide(right.f, Hole {{ d: 1mm }}, fr));
    glue(provide(left.b, Hole {{ d: 1mm }}, bl), provide(base.l, Hole {{ d: 1mm }}, bl));
    glue(provide(right.b, Hole {{ d: 1mm }}, br), provide(base.r, Hole {{ d: 1mm }}, br));
    bolt(provide(base.h, Hole {{ d: 3mm }}, at), provide(lid.h, Hole {{ d: 3mm }}, at), cap_screw(M3, {length}));
    return assembly(floor, left, right, base, lid);"
        )
    };
    engaged(&bridge(20), 4.0);
    refused(
        &bridge(12),
        OrderOutcome::Blocked,
        "on `lid` (part #4) 16 mm from where `base` (part #3) begins",
    );
}

// Value: protects=a bolt without a place of its own is measured where both parts have a hole for it, on the
// stack's axis or beside it (a thin foot beside a high wall, a cap with a skirt, a sunk head), and drawn
// with its head there when that is the axis; where they have no hole, it is refused when it is too short
// wherever it is and else undecided; fails_when=the full height of the upper part is taken for its
// thickness at the bolt (NO-ORDER for a cap), the drawn screw sits on top of the stack while the measured
// one is in its counterbore, or the stack's order of the bolt's operands, a wall of the part below, or a
// recess is read wrong; why_new=only the tool room of such a bolt was judged; seam=none; no_claim=a hole
// that is not round.
#[test]
fn a_bolt_on_the_stack_axis_is_long_enough_for_the_part_on_top() {
    let bolted = |lid: &str, base: &str, [a, b]: [&str; 2], length: u32| {
        format!(
            "    let base = {base};
    let lid = {lid};
    bolt(provide({a}.h, Hole {{ d: 3mm }}), provide({b}.h, Hole {{ d: 3mm }}), cap_screw(M3, {length}));
    return assembly(base, lid);"
        )
    };
    let up = ["base", "lid"];
    let drilled = "bore_hole(cylinder(30mm, 9mm, datum_z()), 3.4mm, datum_z())";
    let plate = "bore_hole(cylinder(30mm, 9mm, datum_z()), 3mm, datum_z())";
    engaged(&bolted(drilled, plate, up, 12), 3.0);
    let short = "on `lid` (part #1) 9 mm from where `base` (part #0) begins";
    refused(&bolted(drilled, plate, up, 8), OrderOutcome::Blocked, short);
    // Drawn in place; the lid in a tray whose walls are higher.
    let lid = "cut(plate(20mm, 0mm, 9mm), bar(3.4mm, -1mm, 10mm))";
    let tray = "cut(plate(30mm, -10mm, 20mm), fuse(plate(22mm, 0mm, 21mm), bar(2.5mm, -9mm, 1mm)))";
    engaged(&bolted(lid, tray, up, 12), 3.0);
    refused(&bolted(lid, tray, up, 8), OrderOutcome::Blocked, short);
    refused(
        &bolted(lid, tray, ["lid", "base"], 8),
        OrderOutcome::Blocked,
        short,
    );
    let sunk = "cut(plate(20mm, 0mm, 9mm), fuse(bar(3.4mm, -1mm, 10mm), bar(6mm, 5mm, 10mm)))";
    engaged(&bolted(sunk, tray, up, 8), 3.0);
    // (And there it is drawn: 5 mm up, its tip 3 mm in the tray's floor.)
    let [tip, top] = drawn(&bolted(sunk, tray, up, 8));
    assert!(
        (tip + 3.0).abs() < 1e-4 && (top - 5.0 - HEAD_HEIGHT).abs() < 1e-4,
        "{tip} to {top}"
    );
    // Too short from the bottom of the recess too.
    let deep = "cut(plate(20mm, 0mm, 12mm), fuse(bar(3.4mm, -1mm, 13mm), bar(6mm, 8mm, 13mm)))";
    refused(
        &bolted(deep, tray, up, 8),
        OrderOutcome::Blocked,
        "on `lid` (part #1) 8 mm from where `base` (part #0) begins",
    );
    // A foot 6 mm thick at the bolt beside a wall 40 mm high; a cap of 6 mm, its skirt round the base.
    let block = "cut(plate(30mm, -30mm, 0mm), bar(2.5mm, -20mm, 1mm))";
    let foot = "cut(fuse(plate(16mm, 0mm, 6mm), move(box(6mm, 16mm, 40mm), 8mm, -8mm, 0mm)), bar(3.4mm, -1mm, 7mm))";
    let cap =
        "cut(plate(36mm, -10mm, 6mm), fuse(plate(30.4mm, -11mm, 0mm), bar(3.4mm, -1mm, 7mm)))";
    for thin in [foot, cap] {
        engaged(&bolted(thin, block, up, 12), 6.0);
        let short = "on `lid` (part #1) 6 mm from where `base` (part #0) begins";
        refused(&bolted(thin, block, up, 6), OrderOutcome::Blocked, short);
    }
    // With the holes off the axis: measured there.
    let aside =
        |solid: &str, d: f64| format!("cut({solid}, move(bar({d}mm, -20mm, 50mm), 9mm, 0mm, 0mm))");
    let full = "plate(30mm, -30mm, 0mm)";
    let block = aside(full, 2.5);
    let flat = aside("plate(30mm, 0mm, 9mm)", 3.4);
    engaged(&bolted(&flat, &block, up, 12), 3.0);
    refused(&bolted(&flat, &block, up, 8), OrderOutcome::Blocked, short);
    let thin = [
        "cut(plate(36mm, -10mm, 4mm), plate(30.4mm, -11mm, 0mm))",
        "fuse(plate(30mm, 0mm, 4mm), plate(8mm, 0mm, 20mm))",
    ];
    for thin in thin {
        engaged(&bolted(&aside(thin, 3.4), &block, up, 12), 8.0);
    }
    // Without holes: long enough, or too short, wherever they would be; or not known.
    let whole = "plate(30mm, 0mm, 9mm)";
    engaged(&bolted(whole, full, up, 12), 3.0);
    refused(&bolted(whole, full, up, 8), OrderOutcome::Blocked, short);
    let unknown = "where its hole is is not known: give both its interfaces a locator";
    for thin in thin {
        refused(
            &bolted(thin, full, up, 12),
            OrderOutcome::Indeterminate,
            unknown,
        );
    }
}

// Value: protects=a bolt without a place of its own is measured in the holes that are its own: those of the
// thread's width, not a bore for a cable or a shaft in the middle, and in a recess of the part below as a
// bolt with a locator is; fails_when=the bore on the axis is taken for its hole (NO-ORDER for a hub that is
// high there, ORDERED for a lid that is thin there alone), or a bolt that is longer than the upper part is
// high counts as screwed in whatever is under it; why_new=the cases above have one hole; seam=none;
// no_claim=which of several holes of its width it is in, where that decides.
#[test]
fn a_bolt_without_a_place_is_measured_in_the_holes_of_its_width() {
    // Two bolts at the corners, and a bore through both parts in the middle.
    let corners = |d: f64, from: i32, to: i32| {
        let at = |x: &str| format!("move(bar({d}mm, {from}mm, {to}mm), {x}mm, {x}mm, 0mm)");
        format!("{}, {}", at("20"), at("-20"))
    };
    let two = |base: &str, lid: &str, length: u32| {
        let bolts = ["a", "b"].map(|i| {
            format!("    bolt(provide(base.{i}, Hole {{ d: 3mm }}), provide(lid.{i}, Hole {{ d: 3mm }}), cap_screw(M3, {length}));\n")
        });
        format!(
            "    let base = {base};\n    let lid = {lid};\n{}    return assembly(base, lid);",
            bolts.concat()
        )
    };
    let base = |bore: f64| {
        format!(
            "cut(plate(60mm, -20mm, 0mm), fuse(bar({bore}mm, -30mm, 1mm), {}))",
            corners(2.5, -15, 1)
        )
    };
    // A hub of 20 mm round the bore, the lid 4 mm thick at the bolts; and one that is thin in the middle.
    let hub = |bore: f64| {
        format!("cut(fuse(plate(60mm, 0mm, 4mm), bar(12mm, 0mm, 20mm)), fuse(bar({bore}mm, -1mm, 21mm), {}))", corners(3.4, -1, 5))
    };
    let thick = |bore: f64| {
        format!(
            "cut(plate(60mm, 0mm, 16mm), fuse(bar({bore}mm, -1mm, 5mm), bar(12mm, 4mm, 17mm), {}))",
            corners(3.4, -1, 17)
        )
    };
    let short = "on `lid` (part #1) 16 mm from where `base` (part #0) begins";
    for bore in [3.4, 4.0, 5.0, 8.0] {
        engaged(&two(&base(bore), &hub(bore), 12), 8.0);
        refused(
            &two(&base(bore), &thick(bore), 12),
            OrderOutcome::Blocked,
            short,
        );
    }
    // (One that is as wide as the thread may be the place of one of them.)
    for lid in [hub(3.0), thick(3.0)] {
        let unknown = "where its hole is is not known: give both its interfaces a locator";
        refused(
            &two(&base(3.0), &lid, 12),
            OrderOutcome::Indeterminate,
            unknown,
        );
    }
    // A recess over the thread, as with a locator: wider than the head it ends before the thread, else in
    // a hole that may hold an insert.
    let lid = "cut(plate(30mm, 0mm, 4mm), bar(3.4mm, -1mm, 5mm))";
    let recess = |wide: f64| {
        format!("cut(plate(30mm, -20mm, 0mm), fuse(bar({wide}mm, -10mm, 1mm), bar(2.5mm, -19mm, -9mm)))")
    };
    let located = |base: &str, length: u32| {
        format!("    let base = {base};\n    let lid = {lid};
    bolt(provide(base.h, Hole {{ d: 3mm }}, at), provide(lid.h, Hole {{ d: 3mm }}, at), cap_screw(M3, {length}));
    return assembly(base, lid);")
    };
    for made in [
        &two as &dyn Fn(&str, &str, u32) -> String,
        &|base, _, length| located(base, length),
    ] {
        let short = "on `lid` (part #1) 14 mm from where `base` (part #0) begins";
        refused(&made(&recess(12.0), lid, 8), OrderOutcome::Blocked, short);
        engaged(&made(&recess(12.0), lid, 16), 2.0);
        let insert = "it ends in a hole wider than its thread, 6 mm before the one of its width";
        refused(
            &made(&recess(5.0), lid, 8),
            OrderOutcome::Indeterminate,
            insert,
        );
    }
}

// Value: protects=a bolt that meets nothing of the part it is screwed into within the width of its head is
// never ordered: refused where it stands beside that part, undecided in a hole wider than its head;
// fails_when=no material there is taken for a wide hole that begins at the mating plane (ORDERED for a bolt
// in the air); why_new=the other cases have a hole; seam=none; no_claim=a hole between the thread's width
// and the head's.
#[test]
fn a_bolt_that_meets_nothing_of_its_part_is_not_ordered() {
    let at = |x: u32, hole: &str| {
        format!(
            "    let base = cut(plate(30mm, -20mm, 0mm), {hole});
    let lid = cut(move(box(45mm, 30mm, 6mm), -15mm, -15mm, 0mm), move(bar(3.4mm, -1mm, 7mm), {x}mm, 0mm, 0mm));
    let spot = move(at, {x}mm, 0mm, 0mm);
    bolt(provide(base.h, Hole {{ d: 3mm }}, spot), provide(lid.h, Hole {{ d: 3mm }}, spot), cap_screw(M3, 12));
    return assembly(base, lid);"
        )
    };
    let elsewhere = "move(bar(2.5mm, -15mm, 1mm), 5mm, 0mm, 0mm)";
    // (Half a millimetre beside the edge, within the width of its head and of its nut: still beside.)
    let beside = "`ISO 4762 M3x12` passes beside `base` (part #0), and meets no thread";
    refused(&at(17, elsewhere), OrderOutcome::Blocked, beside);
    refused(
        &at(20, elsewhere),
        OrderOutcome::Blocked,
        "`ISO 4762 M3x12` passes beside `base` (part #0), and meets no thread",
    );
    refused(
        &at(0, "bar(8mm, -21mm, 1mm)"),
        OrderOutcome::Indeterminate,
        "no material within the width of its head",
    );
    engaged(&at(5, elsewhere), 6.0);
}

// Value: protects=a bolt that ends in a pocket wider than its head, where no thread is modelled, is
// undecided: a nut may be in it, whatever its floor; fails_when=the floor of the pocket is taken for where
// the part begins (NO-ORDER for a nut trap); why_new=a wide hole was a through hole; seam=none; no_claim=that
// there is a nut
#[test]
fn a_bolt_that_ends_in_a_nut_trap_is_undecided() {
    let trap = |below: &str, length: u32| {
        format!(
            "    let base = cut(plate(30mm, -20mm, 0mm), fuse(bar(6.4mm, -2.6mm, 1mm), {below}));
    let lid = cut(plate(30mm, 0mm, 5.5mm), bar(3.4mm, -1mm, 7mm));
    bolt(provide(base.h, Hole {{ d: 3mm }}, at), provide(lid.h, Hole {{ d: 3mm }}, at), cap_screw(M3, {length}));
    return assembly(base, lid);"
        )
    };
    let why = "no nut or insert is modelled there";
    for below in ["bar(1mm, -1mm, 1mm)", "bar(3.4mm, -12mm, 1mm)"] {
        refused(&trap(below, 8), OrderOutcome::Indeterminate, why);
    }
    // (With a thread under the pocket it has to get there.)
    let short = "on `lid` (part #1) 8.1 mm from where `base` (part #0) begins";
    refused(
        &trap("bar(2.5mm, -12mm, 1mm)", 8),
        OrderOutcome::Blocked,
        short,
    );
}

// Value: protects=what is definitely wrong with a bolt is said, also where its reach is not known: one that
// points away from its thread (the operands of `bolt` swapped, the marker turned), and one whose hole is
// too narrow over a wide one; fails_when=a bolt of unknown reach is judged no further (INDETERMINATE, and
// "a tool can reach it"); why_new=an unknown reach left the bolt out of the search; seam=none
#[test]
fn an_unknown_reach_hides_nothing_that_is_wrong() {
    let made = |base: f64, lid: f64, [a, b]: [&str; 2], turn: u32| {
        format!(
            "    let base = cut(plate(30mm, -20mm, 0mm), bar({base}mm, -21mm, 1mm));
    let lid = cut(plate(30mm, 0mm, 4mm), bar({lid}mm, -1mm, 5mm));
    let to = rotate(at, 1, 0, 0, {turn}deg);
    bolt(provide({a}.h, Hole {{ d: 3mm }}, to), provide({b}.h, Hole {{ d: 3mm }}, to), cap_screw(M3, 12));
    return assembly(base, lid);"
        )
    };
    let swapped = made(2.5, 3.4, ["lid", "base"], 0);
    let turned = made(2.5, 3.4, ["base", "lid"], 180);
    for (body, into, on) in [
        (swapped, "`lid` (part #1)", "`base`"),
        (turned, "`base` (part #0)", "`lid`"),
    ] {
        let why =
            format!("points away from {into}, which it is screwed into: its head sits on {on}");
        refused(&body, OrderOutcome::Blocked, &why);
    }
    let narrow = made(8.0, 2.8, ["base", "lid"], 0);
    let why = "its shank is 3 mm thick, and `lid` (part #1) leaves it a hole of only 2.8 mm";
    refused(&narrow, OrderOutcome::Blocked, why);
}

// Value: protects=a head over a part that is a mesh and a solid in one sits on the higher of the two;
// fails_when=only one of them is asked; why_new=a mesh was one highest point; seam=none; no_claim=a
// sheet that is no mesh.
#[test]
fn a_head_on_a_mesh_and_a_solid_sits_on_the_higher_one() {
    let dir = common::scratch("bolt_mixed");
    let mut b = OcctBackend::new();
    let h = b.box3(8.0, 20.0, 4.0).unwrap();
    b.write_stl(h, &dir.join("half.stl"), 0.01).unwrap();
    for (solid, seat) in [(3.0, 4.0), (6.0, 6.0)] {
        let source = format!(
            "import_geometry half \"half.stl\";
struct Hole {{ d: Length }}
fn main() {{ process fdm; emit it(); }}
fn it() -> Part {{
    let z = datum_z();
    let base = cut(move(box(40mm, 40mm, 20mm), -20mm, -20mm, -20mm), move(cylinder(2.5mm, 20mm, z), 0mm, 0mm, -15mm));
    let lid = move(union(move(half, 2mm, -10mm, -9mm), move(box(8mm, 20mm, {solid}mm), -10mm, -10mm, -9mm)), 0mm, 0mm, 9mm);
    let at = cylinder(3mm, 1mm, z);
    bolt(provide(base.h, Hole {{ d: 3mm }}, at), provide(lid.h, Hole {{ d: 3mm }}, at), cap_screw(M3, 12));
    return assembly(base, lid);
}}
"
        );
        let path = dir.join("design.datum");
        std::fs::write(&path, source).unwrap();
        let r = compile_path(&path);
        assert!(r.accepted(), "{:?}", r.diagnostics);
        let d = r.design.expect("an IR");
        let (g, mut b) = (build_graph(&d), OcctBackend::new());
        let plan = plan_assembly_export(&d, &g, &solve(&d, &g), &mut b).expect("a plan");
        let screw = plan.items.iter().find(|i| i.name.starts_with("ISO 4762"));
        let top = b
            .measure_bbox_tight(screw.expect("a screw").handle)
            .unwrap();
        assert!(
            (top.max[2] - HEAD_HEIGHT - seat).abs() < 1e-4,
            "{solid}: {top:?}"
        );
    }
    let _ = std::fs::remove_dir_all(&dir);
}

/// The base of a [`Deep`] case.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Of {
    Modelled,
    Step,
    Stl,
}

/// A thread at the bottom of a recess, maybe with a lip on one side over it and an undercut in it.
#[derive(Clone, Copy, Debug)]
struct Deep {
    of: Of,
    /// Whether the bolt has a place of its own.
    located: bool,
    lid: f64,
    /// The opening in the lid: 3.4 mm, or 6 mm under a washer.
    opening: f64,
    bolt: f64,
    /// The recess: its width and depth; how thick a lip at its mouth is.
    wide: f64,
    recess: f64,
    lip: f64,
    /// How far it stays off the axis: 1.35 mm is beside the core of the thread, within its width.
    off: f64,
    /// The thread below it, and from where to where under its mouth it is cut away.
    thread: f64,
    cut: [f64; 2],
    turn: f64,
}

impl Deep {
    fn random(r: &mut Random) -> Deep {
        let recess = r.halves(1.0, 8.0);
        let thread = r.halves(6.0, 14.0);
        let from = r.halves(1.0, 4.0);
        let located = r.below(3) > 0;
        let mut case = Deep {
            of: r.of(&[Of::Modelled, Of::Step, Of::Stl]),
            located,
            lid: r.halves(2.0, 5.0),
            opening: r.of(&[3.4, 6.0]),
            bolt: r.of(&[6.0, 8.0, 10.0, 12.0, 16.0]),
            wide: r.of(&[5.0, 8.0, 12.0]),
            recess,
            lip: r.of(&[0.0, 0.5, recess]),
            off: 1.35,
            thread,
            cut: r.of(&[[0.0; 2], [from, from + 1.5]]),
            turn: if located { r.of(&[0.0, 37.0]) } else { 0.0 },
        };
        // (A thin one may reach a little into the way of its core: nothing for a bolt that gets on to
        // its thread, but none itself.)
        if case.lip == 0.5 && case.bolt - case.over() <= recess {
            case.off = r.of(&[1.0, 1.35]);
        }
        case
    }

    /// From under the head to the mouth of the recess.
    fn over(&self) -> f64 {
        self.lid + if self.opening > 4.0 { WASHER } else { 0.0 }
    }

    /// How much of the bolt is in the thread, all round it.
    fn engaged(&self) -> f64 {
        let deep = self.bolt - self.over() - self.recess;
        let [from, to] = self.cut;
        deep.max(0.0) - (deep.min(to) - from).max(0.0)
    }

    /// The base, as it stands before it is turned.
    fn base(&self) -> String {
        let Deep {
            wide,
            recess,
            lip,
            off,
            ..
        } = self;
        let end = recess + self.thread;
        let [from, to] = self.cut.map(|z| recess + z);
        let mut holes = format!("bar({wide}mm, -{recess}mm, 1mm), bar(2.5mm, -{end}mm, 1mm)");
        if to > from {
            holes += &format!(", bar(7mm, -{to}mm, -{from}mm)");
        }
        let base = format!("cut(plate(40mm, -40mm, 0mm), fuse({holes}))");
        if *lip == 0.0 {
            return base;
        }
        format!("fuse({base}, move(box(8mm, 2mm, {lip}mm), {off}mm, -1mm, -{lip}mm))")
    }

    fn compiled(&self, dir: &Path) -> Design {
        let mut import = String::new();
        let mut base = self.base();
        if self.of != Of::Modelled {
            let alone = format!("fn main() {{ process fdm; emit {base}; }}\n{SHAPES}");
            let mut b = OcctBackend::new();
            let alone = compile(&alone).design.expect("a base");
            let h = datum_core::geom::lower(&alone, &mut b).unwrap();
            let file = if self.of == Of::Step {
                b.write_step(h, &dir.join("base.step")).unwrap();
                "base.step"
            } else {
                b.write_stl(h, &dir.join("base.stl"), 0.01).unwrap();
                "base.stl"
            };
            import = format!("import_geometry bought \"{file}\";\n");
            base = "bought".into();
        }
        let Deep {
            lid,
            opening,
            bolt,
            turn,
            ..
        } = self;
        let washer = if *opening > 4.0 {
            ", plain_washer(M3)"
        } else {
            ""
        };
        let at = if self.located { ", at" } else { "" };
        let body = format!(
            "    let base = rotate({base}, 1, 2, 0, {turn}deg);
    let lid = rotate(cut(plate(24mm, 0mm, {lid}mm), bar({opening}mm, -1mm, 9mm)), 1, 2, 0, {turn}deg);
    let at = rotate(at, 1, 2, 0, {turn}deg);
    bolt(provide(base.h, Hole {{ d: 3mm }}{at}), provide(lid.h, Hole {{ d: 3mm }}{at}), cap_screw(M3, {bolt}){washer});
    return assembly(base, lid);"
        );
        let source = import + &source(&body);
        let path = dir.join("design.datum");
        std::fs::write(&path, &source).unwrap();
        let r = compile_path(&path);
        assert!(r.accepted(), "{:?}\n{source}", r.diagnostics);
        r.design.expect("an IR")
    }

    /// Holds it against the arithmetic; returns what it is a case of.
    fn hold(&self, dir: &Path) -> &'static str {
        let d = self.compiled(dir);
        let g = build_graph(&d);
        let order = solve_order(&d, &g, &solve(&d, &g), &mut OcctBackend::new());
        let told = |outcome: OrderOutcome, why: &str| {
            assert_eq!(order.outcome, outcome, "{self:?}: {}", order.detail);
            assert!(order.detail.contains(why), "{self:?}: {}", order.detail);
        };
        let deep = self.bolt - self.over() - self.recess;
        // (Where it only ends in the recess, that is as wide as its head or not.)
        let narrow = self.wide < HEAD;
        if deep > self.thread && self.located {
            told(OrderOutcome::Blocked, "has no hole for its shank there");
            return "too long";
        }
        if deep > 0.0 {
            told(OrderOutcome::Ordered, "");
            let engaged = order.hardware[0].engaged;
            let due = self.engaged();
            assert!(
                (engaged - due).abs() < 1e-4,
                "{self:?}: {engaged}, not {due}"
            );
            return "engaged";
        }
        if narrow && self.bolt > self.over() {
            let before = format!("a hole wider than its thread, {} mm before", 0.0 - deep);
            told(OrderOutcome::Indeterminate, &before);
            return "undecided";
        }
        let needed = self.over() + if narrow { 0.0 } else { self.recess };
        let short = format!("on `lid` (part #1) {needed} mm from where `base` (part #0) begins");
        told(OrderOutcome::Blocked, &short);
        "short"
    }
}

// Value: protects=a bolt is in its thread as deep as that is all round it, height by height: not in a
// recess over it, whatever stands in that on one side, nor where the thread is cut away; the same for a
// part that is modelled, a STEP or an STL, with a washer over an opening wider than the head, with a
// place of its own or without; fails_when=what is at different heights is taken for one hole, or the
// thread is counted from the highest material beside the bolt; why_new=a lip at the mouth of a recess
// made 9 mm of 1 mm; seam=none; no_claim=a thread that is modelled
#[test]
fn a_thread_is_as_deep_as_it_is_all_round_the_bolt() {
    let dir = common::scratch("bolt_depth");
    let mut random = Random(0x1c_128d);
    let mut met = std::collections::BTreeMap::new();
    // (A tip right at the floor of its hole is no case of its own.)
    let mut cases = (0..).map(|_| Deep::random(&mut random));
    for case in (&mut cases)
        .filter(|c| (c.bolt - c.over() - c.recess - c.thread).abs() > 0.1)
        .take(DEEP_CASES)
    {
        *met.entry(case.hold(&dir)).or_insert(0) += 1;
    }
    let kinds: Vec<&str> = met.keys().copied().collect();
    assert_eq!(
        kinds,
        ["engaged", "short", "too long", "undecided"],
        "{met:?}"
    );
    let _ = std::fs::remove_dir_all(&dir);
}

const DEEP_CASES: usize = 18;

// Value: protects=a bolt without a place of its own is measured in every hole both parts have in line, and
// what was not looked at leaves it undecided: 64 tapped holes under a solid lid, and the one in line with
// its hole at the bottom of a recess; as many in line as are not all looked at, with a recess under one of
// them or none; fails_when=the first 64 holes are all there are, and the heights of the parts say the rest
// (ORDERED for a bolt that ends 4 mm over its thread); why_new=one hole or two; seam=none; no_claim=how
// many are looked at
#[test]
fn a_bolt_among_many_holes_is_measured_at_its_own() {
    // A grid of `n` places, `d` wide, from and to these heights.
    let grid = |n: usize, d: f64, from: i32, to: i32| {
        let at = |i: usize| (6 * (i % 10) as i32 - 27, 6 * (i / 10) as i32 - 27);
        let bars = (0..n).map(|i| {
            let (x, y) = at(i);
            format!("move(bar({d}mm, {from}mm, {to}mm), {x}mm, {y}mm, 0mm)")
        });
        bars.collect::<Vec<_>>().join(", ")
    };
    let made = |base: &str, lid: &str, length: u32| {
        format!(
            "    let base = cut(plate(90mm, -20mm, 0mm), fuse({base}));
    let lid = cut(plate(90mm, 0mm, 4mm), {lid});
    bolt(provide(base.h, Hole {{ d: 3mm }}), provide(lid.h, Hole {{ d: 3mm }}), cap_screw(M3, {length}));
    return assembly(base, lid);"
        )
    };
    let recess = |at: i32| format!(", move(bar(8mm, -8mm, 1mm), {at}mm, 40mm, 0mm)");
    let own = |d: f64, at: i32| format!("move(bar({d}mm, -16mm, 5mm), {at}mm, 40mm, 0mm)");
    let base = format!("{}, {}{}", grid(64, 2.5, -15, 1), own(2.5, 9), recess(9));
    // Seventy in line: alike all over, or with a recess under the last one.
    let many = grid(70, 2.5, -15, 1);
    let lid = format!("fuse({}, {})", grid(70, 3.4, -1, 5), own(3.4, 9));
    let one_deep = format!("{many}, {}{}", own(2.5, 9), recess(9));
    std::thread::scope(|s| {
        s.spawn(|| {
            let short = "on `lid` (part #1) 12 mm from where `base` (part #0) begins";
            refused(&made(&base, &own(3.4, 9), 8), OrderOutcome::Blocked, short);
            engaged(&made(&base, &own(3.4, 9), 16), 4.0);
        });
        s.spawn(|| engaged(&made(&many, &lid, 8), 4.0));
        s.spawn(|| {
            let unknown = "give both its interfaces a locator";
            refused(
                &made(&one_deep, &lid, 8),
                OrderOutcome::Indeterminate,
                unknown,
            );
        });
    });
}

// Value: protects=where no hole says where a bolt is, it is long enough only when it would be at the bottom
// of the deepest recess too, and two STLs, whose holes nobody can list, are decided only where all of them
// must say the same; fails_when=the heights of the parts are enough (ORDERED for a bolt that ends in the
// recess); why_new=the parts without holes were flat; seam=none; no_claim=holes read off an STL
#[test]
fn a_recess_nobody_looked_into_leaves_a_bolt_undecided() {
    let unknown = "where its hole is is not known: give both its interfaces a locator";
    let bolt = |length: u32| {
        format!(
            "    bolt(provide(base.h, Hole {{ d: 3mm }}), provide(lid.h, Hole {{ d: 3mm }}), cap_screw(M3, {length}));
    return assembly(base, lid);"
        )
    };
    let bare = |length| {
        format!(
            "    let base = cut(plate(40mm, -20mm, 0mm), bar(20mm, -8mm, 1mm));
    let lid = plate(40mm, 0mm, 4mm);\n{}",
            bolt(length)
        )
    };
    refused(&bare(8), OrderOutcome::Indeterminate, unknown);
    engaged(&bare(16), 4.0);
    // A bore across the base, 8 mm under its top, is none.
    let bore = "move(rotate(cylinder(8mm, 60mm, datum_z()), 1, 0, 0, 90deg), 0mm, 30mm, -12mm)";
    let across = format!(
        "    let base = cut(plate(40mm, -30mm, 0mm), {bore});
    let lid = plate(40mm, 0mm, 4mm);\n{}",
        bolt(12)
    );
    engaged(&across, 8.0);

    let dir = common::scratch("bolt_two_stls");
    let aside = |bar: &str| format!("move({bar}, 12mm, 0mm, 0mm)");
    let (thread, recess) = ("bar(2.5mm, -15mm, 1mm)", "bar(8mm, -8mm, 1mm)");
    let through = "bar(3.4mm, -1mm, 9mm)";
    let found = |[base, lid]: [String; 2], length: u32| {
        let [base, lid] = [("base", -20, 0, base), ("lid", 0, 8, lid)].map(|(name, from, to, holes)| {
            let alone = format!("fn main() {{ process fdm; emit cut(plate(40mm, {from}mm, {to}mm), {holes}); }}\n{SHAPES}");
            let mut b = OcctBackend::new();
            let alone = compile(&alone).design.expect("a part");
            let h = datum_core::geom::lower(&alone, &mut b).unwrap();
            let file = format!("{name}.stl");
            b.write_stl(h, &dir.join(&file), 0.01).unwrap();
            format!("import_geometry its_{name} \"{file}\";\n")
        });
        let body = format!(
            "    let base = rotate(its_base, 0, 0, 1, 0deg);\n    let lid = rotate(its_lid, 0, 0, 1, 0deg);\n{}",
            bolt(length)
        );
        let path = dir.join("design.datum");
        std::fs::write(&path, base + &lid + &source(&body)).unwrap();
        let d = compile_path(&path).design.expect("an IR");
        let g = build_graph(&d);
        solve_order(&d, &g, &solve(&d, &g), &mut OcctBackend::new())
    };
    let on_the_axis = || [thread.to_string(), through.to_string()];
    let both = |thread: &str| {
        let lid = format!("fuse({through}, {})", aside(through));
        [format!("fuse({}, {thread})", on_the_axis()[0]), lid]
    };
    let deep = format!("fuse({}, {})", aside(thread), aside(recess));
    for (parts, length, outcome) in [
        (on_the_axis(), 12, OrderOutcome::Ordered),
        (on_the_axis(), 8, OrderOutcome::Blocked),
        (both(&aside(thread)), 12, OrderOutcome::Ordered),
        (both(&deep), 12, OrderOutcome::Indeterminate),
        (both(&deep), 20, OrderOutcome::Ordered),
        (both(&deep), 8, OrderOutcome::Blocked),
        (
            [aside(thread), aside(through)],
            12,
            OrderOutcome::Indeterminate,
        ),
    ] {
        let order = found(parts.clone(), length);
        assert_eq!(
            order.outcome, outcome,
            "{parts:?} {length}: {}",
            order.detail
        );
        if outcome == OrderOutcome::Indeterminate {
            assert!(order.detail.contains(unknown), "{}", order.detail);
        }
    }
    let _ = std::fs::remove_dir_all(&dir);
}

/// What a bolt finds at one of several holes.
#[derive(Clone, Copy, Debug, PartialEq)]
enum At {
    Engaged(f64),
    Short,
    Unknown,
}

/// The solid `made`, written to `dir` as `name.stl`, and the import that brings it back as `its_name`.
fn as_stl(dir: &Path, name: &str, made: &str) -> String {
    let alone = format!("fn main() {{ process fdm; emit {made}; }}\n{SHAPES}");
    let mut b = OcctBackend::new();
    let alone = compile(&alone).design.expect("a part");
    let h = datum_core::geom::lower(&alone, &mut b).unwrap();
    b.write_stl(h, &dir.join(format!("{name}.stl")), 0.01)
        .unwrap();
    format!("import_geometry its_{name} \"{name}.stl\";\n")
}

/// The order of `body` after the `imports`, whose files are in `dir`.
fn ordered_in(dir: &Path, imports: &str, body: &str) -> InsertionOrder {
    let path = dir.join("design.datum");
    std::fs::write(&path, format!("{imports}{}", source(body))).unwrap();
    let r = compile_path(&path);
    assert!(r.accepted(), "{:?}\n{body}", r.diagnostics);
    let d = r.design.expect("an IR");
    let g = build_graph(&d);
    solve_order(&d, &g, &solve(&d, &g), &mut OcctBackend::new())
}

// Value: protects=a bolt without a place of its own is ordered when it is long enough at every hole it may be
// in, refused when it is too short at all of them, and else undecided, by plain arithmetic: threads and
// through holes, recesses of the head's width or wider over them, bores wider than any head, openings that
// carry the head, only its washer or neither, parts of different size with holes that only one of them has,
// one of them an STL; and where no two holes are in line, when that is so wherever it is; fails_when=a hole
// is left out, or one that is no place for it counts, or a hole beside the other part makes all of it
// undecided, or an STL's holes are taken for none over a wide bore, or the deepest recess is not asked;
// why_new=one hole or two of a kind; seam=none; no_claim=holes that are not round
#[test]
fn a_bolt_without_a_place_against_several_holes() {
    let dir = common::scratch("bolt_several");
    let mut r = Random(0x8ff3_4785_799e_5cbd);
    let mut met = std::collections::BTreeMap::new();
    for _ in 0..SEVERAL_CASES {
        let washer = r.below(2) == 0;
        let (lid, bolt) = (r.halves(2.0, 6.0), r.of(&[6.0, 8.0, 10.0, 12.0]));
        let over = lid + if washer { WASHER } else { 0.0 };
        let [base_wide, lid_wide] = [0, 1].map(|_| r.of(&[18.0, 50.0, 100.0]));
        // (Neither, the lid or the base.)
        let stl = r.below(3);
        let on = |wide: f64, (x, y): (i32, i32)| f64::from(x.abs().max(y.abs())) < 0.5 * wide;
        let mut into: Vec<String> = Vec::new();
        let mut through: Vec<String> = Vec::new();
        let mut at: Vec<(bool, At)> = Vec::new();
        let mut deepest: f64 = 0.0;
        // A hole far beside the other part, and a wide bore in the base under the lid.
        let (mut far, mut bored) = (false, false);
        let places = [
            (0, 0),
            (-14, -14),
            (14, -14),
            (-14, 14),
            (14, 14),
            (40, 0),
            (0, 40),
        ];
        for (x, y) in places {
            let put = |to: &mut Vec<String>, d: f64, from: f64, up: f64| {
                to.push(format!(
                    "move(bar({d}mm, {from}mm, {up}mm), {x}mm, {y}mm, 0mm)"
                ));
            };
            let hole = r.of(&[0.0, 2.5, 2.5, 2.5, 3.4, 12.0]);
            let opening = r.of(&[0.0, 3.4, 3.4, 6.0, 8.0]);
            let (wide, deep) = (r.of(&[5.0, 8.0]), r.halves(1.0, 6.0));
            let deep = r.of(&[0.0, deep]);
            let [in_base, in_lid] = [base_wide, lid_wide].map(|wide| on(wide, (x, y)));
            let hole = if in_base { hole } else { 0.0 };
            let opening = if in_lid { opening } else { 0.0 };
            let deep = if hole < 12.0 { deep } else { 0.0 };
            far |= x + y == 40 && (hole == 2.5 && !in_lid || opening == 3.4 && !in_base);
            if opening > 0.0 {
                put(&mut through, opening, -1.0, 9.0);
            }
            if hole == 0.0 {
                continue;
            }
            bored |= hole == 12.0 && in_lid;
            let recess = if deep > 0.0 { wide } else { 0.0 };
            put(&mut into, hole, if hole < 3.0 { -25.0 } else { -41.0 }, 1.0);
            if deep > 0.0 {
                put(&mut into, wide, -deep, 1.0);
                if in_lid {
                    deepest = deepest.max(deep);
                }
            }
            let carried = opening > 0.0 && opening < if washer { 7.0 } else { HEAD };
            if !carried {
                continue;
            }
            let (to_base, to_hole) = (bolt - over, bolt - over - deep);
            let found = if hole == 12.0 {
                if to_base > 0.0 {
                    At::Unknown
                } else {
                    At::Short
                }
            } else if hole > 3.0 && recess < HEAD && to_base > 0.0 {
                // (As wide as a nut or an insert may be, from its mouth on.)
                At::Engaged(to_base)
            } else if to_hole > 0.0 {
                At::Engaged(to_hole)
            } else if to_base <= 0.0 || (hole < 3.0 && recess > HEAD) {
                At::Short
            } else {
                At::Unknown
            };
            at.push((hole < 3.0, found));
        }
        let threaded = at.iter().any(|a| a.0);
        if threaded {
            at.retain(|a| a.0);
        }
        let least = |at: &[(bool, At)]| {
            let deep = at.iter().map(|a| match a.1 {
                At::Engaged(deep) => deep,
                _ => 0.0,
            });
            deep.fold(f64::INFINITY, f64::min)
        };
        let expected = match at.as_slice() {
            // (Where an STL has its holes nobody knows: maybe over the bore.)
            _ if stl == 1 && bored && !threaded && bolt - over > 0.0 => At::Unknown,
            [] if bolt - over - deepest > 0.0 => At::Engaged(bolt - over - deepest),
            [] if bolt - over <= 0.0 => At::Short,
            [] => At::Unknown,
            all if all.iter().all(|a| a.1 == At::Short) => At::Short,
            all if least(all) > 0.0 => At::Engaged(least(all)),
            _ => At::Unknown,
        };
        let cut = |plate: String, holes: &[String]| match holes {
            [] => plate,
            [hole] => format!("cut({plate}, {hole})"),
            holes => format!("cut({plate}, fuse({}))", holes.join(", ")),
        };
        let parts = [
            (
                "base",
                cut(format!("plate({base_wide}mm, -40mm, 0mm)"), &into),
            ),
            (
                "lid",
                cut(format!("plate({lid_wide}mm, 0mm, {lid}mm)"), &through),
            ),
        ];
        let mut imports = String::new();
        let [base, lid] = parts.map(|(name, made)| {
            if stl != if name == "lid" { 1 } else { 2 } {
                return made;
            }
            imports = as_stl(&dir, name, &made);
            format!("rotate(its_{name}, 0, 0, 1, 0deg)")
        });
        let body = format!(
            "    let base = {base};
    let lid = {lid};
    bolt(provide(base.h, Hole {{ d: 3mm }}), provide(lid.h, Hole {{ d: 3mm }}), cap_screw(M3, {bolt}){});
    return assembly(base, lid);",
            if washer { ", plain_washer(M3)" } else { "" }
        );
        let order = ordered_in(&dir, &imports, &body);
        let (outcome, why, kind) = match expected {
            At::Engaged(_) => (OrderOutcome::Ordered, "", "engaged"),
            At::Short => (OrderOutcome::Blocked, "does not reach its thread", "short"),
            At::Unknown => (
                OrderOutcome::Indeterminate,
                "is not shown to reach",
                "unknown",
            ),
        };
        let told = format!("{into:?} {through:?} {stl} {body}: {}", order.detail);
        assert_eq!(order.outcome, outcome, "{told}");
        assert!(order.detail.contains(why), "{told}");
        if let At::Engaged(deep) = expected {
            let found = order.hardware[0].engaged;
            assert!((found - deep).abs() < 1e-4, "{told}: {found}, not {deep}");
        }
        *met.entry((kind, at.is_empty())).or_insert(0) += 1;
        let long = matches!(expected, At::Engaged(_));
        *met.entry(("a hole beside the other part", far && long))
            .or_insert(0) += 1;
        let over_a_bore = stl == 1 && bored && !threaded && bolt - over - deepest > 0.0;
        *met.entry(("an STL over a wide bore", over_a_bore))
            .or_insert(0) += 1;
    }
    let decided = ["engaged", "short", "unknown"].map(|k| (k, false));
    let made = ["a hole beside the other part", "an STL over a wide bore"].map(|k| (k, true));
    for kind in decided.iter().chain(&made) {
        assert!(met.contains_key(kind), "no {kind:?}: {met:?}");
    }
    let _ = std::fs::remove_dir_all(&dir);
}

const SEVERAL_CASES: usize = 24;

// Value: protects=a hole that lets the head through and carries the washer is one a bolt can be in;
// fails_when=only what is under the head counts, so of two holes in line one is not looked at (ORDERED
// where the bolt falls short at the other), and the one there is counts for none; why_new=the holes of the
// other cases are narrower than the head; seam=none; no_claim=a washer that is not round
#[test]
fn a_hole_that_only_the_washer_covers_counts() {
    let at = |x: i32, bars: &str| format!("move({bars}, {x}mm, 0mm, 0mm)");
    let made = |base: &str, lid: &str| {
        format!(
            "    let base = cut(plate(50mm, -20mm, 0mm), {base});
    let lid = cut({lid});
    bolt(provide(base.h, Hole {{ d: 3mm }}), provide(lid.h, Hole {{ d: 3mm }}), cap_screw(M3, 12), plain_washer(M3));
    return assembly(base, lid);"
        )
    };
    let (thread, wide) = ("bar(2.5mm, -16mm, 1mm)", "bar(6mm, -1mm, 5mm)");
    let deep = format!("fuse({thread}, bar(8mm, -8mm, 1mm))");
    let base = format!("fuse({}, {})", at(-12, thread), at(12, &deep));
    let holes = format!(
        "fuse({}, {})",
        at(-12, "bar(3.4mm, -1mm, 5mm)"),
        at(12, wide)
    );
    refused(
        &made(&base, &format!("plate(50mm, 0mm, 4mm), {holes}")),
        OrderOutcome::Indeterminate,
        "at one of the holes both parts have, and not at another",
    );
    // Nor does a hole with a draft under a slot look like the others.
    let drafted =
        "fuse(move(cone(2.4mm, 2.6mm, 12mm, datum_z()), 0mm, 0mm, -19mm), bar(8mm, -8mm, 1mm))";
    let slot = "fuse(move(box(4mm, 3.4mm, 9mm), -2mm, -1.7mm, -1mm), bar(3.4mm, -1mm, 8mm))";
    let base = format!("fuse({}, {})", at(-12, thread), at(12, drafted));
    let holes = format!(
        "fuse({}, {})",
        at(-12, "bar(3.4mm, -1mm, 5mm)"),
        at(12, slot)
    );
    refused(
        &made(&base, &format!("plate(50mm, 0mm, 4mm), {holes}")),
        OrderOutcome::Indeterminate,
        "at one of the holes both parts have, and not at another",
    );
    // A foot of 4 mm beside a wall: the hole is there, and not 20 mm deep.
    let foot = "fuse(plate(50mm, 0mm, 4mm), move(box(8mm, 50mm, 20mm), -25mm, -25mm, 0mm))";
    engaged(
        &made(&at(12, thread), &format!("{foot}, {}", at(12, wide))),
        7.5,
    );
}

// Value: protects=a washer lies under the roof that does not let it through, where only there the bolt
// reaches its thread, wherever the design has its zero: a base that stands on it, a marker on the roof;
// fails_when=the thread is taken to begin at the zero of the stack or of the mate frame (NO-ORDER for a bolt
// that fits); why_new=the roof above stands on that plane; seam=none; no_claim=as above
#[test]
fn a_washer_lies_under_the_roof_whatever_the_parts_stand_on() {
    let tube = |from: i32, length: u32, marker: Option<i32>| {
        let z = |over: i32| from + over;
        let at = match marker {
            Some(over) => format!(", move(at, 0mm, 0mm, {}mm)", z(over)),
            None => String::new(),
        };
        format!(
            "    let base = cut(plate(30mm, {}mm, {from}mm), bar(2.5mm, {}mm, {}mm));
    let walls = fuse(plate(30mm, {from}mm, {}mm), move(box(4mm, 30mm, 22mm), -15mm, -15mm, {from}mm), plate(30mm, {}mm, {}mm));
    let lid = cut(walls, fuse(bar(3.4mm, {}mm, {}mm), bar(6mm, {}mm, {}mm)));
    bolt(provide(base.h, Hole {{ d: 3mm }}{at}), provide(lid.h, Hole {{ d: 3mm }}{at}), cap_screw(M3, {length}), plain_washer(M3));
    return assembly(base, lid);",
            z(-20), z(-18), z(1), z(2), z(20), z(22), z(-1), z(3), z(19), z(23),
        )
    };
    for from in [0, 20, -7] {
        for marker in [None, Some(0), Some(22), Some(-10)] {
            engaged(&tube(from, 12, marker), 9.5);
            // (Long enough on the roof.)
            engaged(&tube(from, 25, marker), 2.5);
        }
    }
}

// Value: protects=a hole that only one of the two parts has, however far from the other, is no place for a bolt
// and changes nothing: a small lid on a large drilled base, the other way round, more holes beside the lid than
// are looked at, one in the open corner of an angled lid; its head sits, and is drawn, in its counterbore;
// fails_when=what is left of a part round such a line is measured though it is nothing, and the good holes are
// thrown away with it (INDETERMINATE for a right design, the head on top of the stack); why_new=the parts of the
// other cases are of one size; seam=none; no_claim=none
#[test]
fn a_hole_beside_the_other_part_is_no_place() {
    let made = |base: &str, lid: &str, length: u32| {
        format!(
            "    let base = cut({base});
    let lid = cut({lid});
    bolt(provide(base.h, Hole {{ d: 3mm }}), provide(lid.h, Hole {{ d: 3mm }}), cap_screw(M3, {length}));
    return assembly(base, lid);"
        )
    };
    let at = |x: i32, y: i32, bar: &str| format!("move({bar}, {x}mm, {y}mm, 0mm)");
    let two = |bar: &str| format!("{}, {}", at(-5, 0, bar), at(5, 0, bar));
    let (thread, through) = ("bar(2.5mm, -15mm, 1mm)", "bar(3.4mm, -1mm, 9mm)");
    let [small, large] = [20, 80].map(|w| {
        move |from: i32, to: i32, holes: &str| {
            format!("plate({w}mm, {from}mm, {to}mm), fuse({holes})")
        }
    });
    let far = at(30, 0, "bar(3mm, -15mm, 1mm)");
    let base = large(-20, 0, &format!("{}, {far}", two(thread)));
    engaged(&made(&base, &small(0, 8, &two(through)), 12), 4.0);
    refused(
        &made(&base, &small(0, 8, &two(through)), 6),
        OrderOutcome::Blocked,
        "on `lid` (part #1) 8 mm from where `base` (part #0) begins",
    );
    let lid = large(0, 8, &format!("{}, {}", two(through), at(30, 0, through)));
    engaged(&made(&small(-20, 0, &two(thread)), &lid, 12), 4.0);
    // Sunk in the lid: 5 mm of it are under the head.
    let sunk = "bar(3.4mm, -1mm, 10mm), bar(6mm, 5mm, 10mm)";
    let grid = (0..95).map(|i| at(4 * (i % 19) - 36, 4 * (i / 19) + 12, thread));
    let many = format!("{thread}, {}", grid.collect::<Vec<_>>().join(", "));
    let angled = format!(
        "fuse(move(box(60mm, 12mm, 9mm), -20mm, -6mm, 0mm), move(box(8mm, 60mm, 9mm), -20mm, -6mm, 0mm)), \
         fuse({sunk})"
    );
    let far = format!("{thread}, {far}, {}", at(30, 30, thread));
    for (holes, lid) in [
        (&far, small(0, 9, sunk)),
        (&many, small(0, 9, sunk)),
        (&far, angled),
    ] {
        let body = made(&large(-20, 0, holes), &lid, 8);
        engaged(&body, 3.0);
        let [tip, top] = drawn(&body);
        assert!(
            (tip + 3.0).abs() < 1e-4 && (top - 5.0 - HEAD_HEIGHT).abs() < 1e-4,
            "{body}: {tip} to {top}"
        );
    }
}

// Value: protects=where a lid that is an STL has its holes nobody knows, so a bolt with no thread under it is
// undecided as soon as the base is open somewhere under the lid, wider than the head or not round, and refused
// where it is too short all the same; where the base has a thread in line, or is not open there, the lid decides
// nothing; fails_when=the base's own round holes of the bolt's width are taken for all it has (ORDERED for a bolt
// that hangs in a bore); why_new=the lids over wide bores were modelled; seam=none; no_claim=where a mesh has its
// holes
#[test]
fn an_stl_over_a_wide_bore_leaves_a_bolt_undecided() {
    let dir = common::scratch("bolt_stl_bore");
    let at = |x: i32, bar: &str| format!("move({bar}, {x}mm, 0mm, 0mm)");
    let lid = format!(
        "cut(plate(40mm, 0mm, 8mm), {})",
        at(8, "bar(3.4mm, -1mm, 9mm)")
    );
    let import = as_stl(&dir, "lid", &lid);
    let (bore, clear) = ("bar(12mm, -21mm, 1mm)", "bar(3.4mm, -21mm, 1mm)");
    let window = "move(box(10mm, 10mm, 30mm), 3mm, -5mm, -25mm)".to_string();
    let drafted = "move(move(cone(14mm, 12mm, 30mm, datum_z()), 0mm, 0mm, -25mm), 8mm, 0mm, 0mm)";
    let wide = |x: i32| format!("move(box(100mm, 170mm, 30mm), {x}mm, -30mm, -25mm)");
    let beside = |bar: &str| format!("fuse({}, {})", at(8, bar), at(-8, bore));
    let (undecided, ordered) = (OrderOutcome::Indeterminate, OrderOutcome::Ordered);
    for (hole, length, stl, solid) in [
        (at(8, bore), 12, undecided, undecided),
        (window.clone(), 12, undecided, undecided),
        (drafted.to_string(), 12, undecided, undecided),
        (window, 6, OrderOutcome::Blocked, OrderOutcome::Blocked),
        // (The lid all over one, or beside the middle of its wall; one that begins beside the lid.)
        ("plate(60mm, -21mm, 1mm)".into(), 12, undecided, undecided),
        (wide(4), 12, undecided, undecided),
        (wide(24), 12, ordered, ordered),
        // (The lid that is modelled says that its hole is not over the bore.)
        (beside(clear), 12, undecided, ordered),
        (beside("bar(2.5mm, -15mm, 1mm)"), 12, ordered, ordered),
        (at(8, clear), 12, ordered, ordered),
        // (Too narrow for the bolt; under no lid; no opening, but a step.)
        (at(8, "bar(1.5mm, -21mm, 1mm)"), 12, ordered, ordered),
        (at(28, bore), 12, ordered, ordered),
        (
            "move(box(80mm, 20mm, 10mm), -40mm, 8mm, -25mm)".into(),
            12,
            ordered,
            ordered,
        ),
    ] {
        for (lid, outcome) in [("rotate(its_lid, 0, 0, 1, 0deg)", stl), (&lid, solid)] {
            let body = format!(
                "    let base = cut(plate(300mm, -20mm, 0mm), {hole});
    let lid = {lid};
    bolt(provide(base.h, Hole {{ d: 3mm }}), provide(lid.h, Hole {{ d: 3mm }}), cap_screw(M3, {length}));
    return assembly(base, lid);"
            );
            let order = ordered_in(&dir, &import, &body);
            assert_eq!(order.outcome, outcome, "{body}: {}", order.detail);
        }
    }
    let _ = std::fs::remove_dir_all(&dir);
}

// Value: protects=a bolt through a lid whose holes are a little beside the tapped ones of an STL stands in
// those, as far as its play lets it: how deep it goes is right, and a pocket elsewhere in the STL is not under
// it; fails_when=only the axis of the lid's hole is looked at, where the core of the bolt stands in the wall
// (INDETERMINATE for a right design over a deep pocket, a wrong depth over a recess), or a hole of the STL that
// is not read, or not under a round one, is left out (ORDERED for a bolt that is too short there); why_new=the holes of the
// other cases are in line to the last digit; seam=none; no_claim=a hole of an STL that is not round, or that
// has a draft
#[test]
fn a_bolt_has_play_in_the_lid_over_an_stl() {
    let dir = common::scratch("bolt_play");
    let four = |bar: &str, off: [f64; 2]| {
        let at = [(-25, -15), (25, -15), (-25, 15), (25, 15)].map(|(x, y)| {
            let [x, y] = [f64::from(x) + off[0], f64::from(y) + off[1]];
            format!("move({bar}, {x}mm, {y}mm, 0mm)")
        });
        at.join(", ")
    };
    let thread = "bar(2.5mm, -13mm, 1mm)";
    let pocket = "plate(26mm, -16mm, 1mm)";
    let recess = |deep: f64| four(&format!("bar(6mm, -{deep}mm, 1mm)"), [0.0; 2]);
    let one_deeper = "move(bar(6mm, -8mm, 1mm), 25mm, 15mm, 0mm)";
    let drafted = "move(fuse(bar(8mm, -8mm, 1mm), move(cone(2.4mm, 2.6mm, 12mm, datum_z()), 0mm, 0mm, -19mm)), 0mm, 28mm, 0mm)";
    let slotted = "move(fuse(bar(8mm, -8mm, 1mm), bar(2.5mm, -19mm, 1mm)), 0mm, 28mm, 0mm)";
    let (blocked, open) = (OrderOutcome::Blocked, OrderOutcome::Indeterminate);
    for (name, more, length, found) in [
        ("pocket", pocket.to_string(), 12, Ok(6.0)),
        ("plain", "bar(1mm, -1mm, 1mm)".into(), 12, Ok(6.0)),
        ("short", pocket.to_string(), 6, Err(blocked)),
        ("recess", recess(2.5), 12, Ok(3.5)),
        ("too_deep", recess(8.0), 12, Err(blocked)),
        ("one_deeper", one_deeper.into(), 12, Err(open)),
        // (A fifth one with a draft, which is not read: it is open there, whatever it is.)
        ("drafted", drafted.into(), 12, Err(open)),
        // (One under a slot in the lid: only the STL tells of it.)
        ("slotted", slotted.into(), 12, Err(open)),
    ] {
        let base = format!(
            "cut(plate(70mm, -20mm, 0mm), fuse({}, {more}))",
            four(thread, [0.0; 2])
        );
        let import = as_stl(&dir, name, &base);
        let off = [
            [0.1, 0.0],
            [0.14, 0.14],
            [0.0, 0.0],
            [0.05, 0.0],
            [0.0, -0.15],
        ];
        for off in &off[..if name == "pocket" { 5 } else { 2 }] {
            let fifth = match name {
                "drafted" => ", move(bar(3.4mm, -1mm, 7mm), 0.15mm, 28mm, 0mm)",
                "slotted" => ", move(box(8mm, 3.4mm, 8mm), -4mm, 26.3mm, -1mm)",
                _ => "",
            };
            let body = format!(
                "    let base = rotate(its_{name}, 0, 0, 1, 0deg);
    let lid = cut(plate(70mm, 0mm, 6mm), fuse({}{fifth}));
    bolt(provide(base.h, Hole {{ d: 3mm }}), provide(lid.h, Hole {{ d: 3mm }}), cap_screw(M3, {length}));
    return assembly(base, lid);",
                four("bar(3.4mm, -1mm, 7mm)", *off)
            );
            let order = ordered_in(&dir, &import, &body);
            let told = format!("{name} {off:?}: {}", order.detail);
            match found {
                Err(outcome) => assert_eq!(order.outcome, outcome, "{told}"),
                Ok(deep) => {
                    assert!(order.is_ordered(), "{told}");
                    let step = &order.hardware[0];
                    for is in [step.engaged, step.turning] {
                        assert!((is - deep).abs() < 1e-4, "{told}: {is}, not {deep}");
                    }
                }
            }
        }
    }
    let _ = std::fs::remove_dir_all(&dir);
}

// Value: protects=what an STL has under a hole of the lid counts for what it is: over a slot, a window or a hole of
// few facets, deep in a recess, a bolt is undecided, and slots that hold it do; the same wherever the part
// stands; fails_when=the end of a slot, or four corners on one circle, are read as a round hole, the lid is
// not open on its axis, and the place is dropped without a word (ORDERED for a bolt that ends 2 mm over its thread;
// a right design over slots undecided); why_new=the holes of the other cases are round; seam=none; no_claim=that a
// hole of few facets is decided
#[test]
fn a_slot_in_an_stl_is_no_round_hole() {
    let dir = common::scratch("bolt_slots");
    let slot = |low: i32| {
        let h = 1 - low;
        format!("fuse(move(bar(2.5mm, {low}mm, 1mm), -1mm, 0mm, 0mm), move(bar(2.5mm, {low}mm, 1mm), 1mm, 0mm, 0mm), move(box(2mm, 2.5mm, {h}mm), -1mm, -1.25mm, {low}mm))")
    };
    let window = "move(box(2.5mm, 4.6mm, 18mm), -1.25mm, -2.3mm, -17mm)";
    // (Its eight corners are on a circle of 2.5 mm.)
    let flat = "move(box(2.309699mm, 2.309699mm, 18mm), -1.1548495mm, -1.1548495mm, -17mm)";
    let coarse = format!("intersect({flat}, rotate({flat}, 0, 0, 1, 45deg))");
    let deep = |hole: &str| format!("fuse(bar(9mm, -8mm, 1mm), {hole})");
    let good = "bar(2.5mm, -13mm, 1mm)";
    let pocket = "plate(14mm, -16mm, 1mm)";
    for (name, [left, right], more, holds) in [
        ("slot", [good.to_string(), deep(&slot(-17))], "", false),
        ("window", [good.to_string(), deep(window)], "", false),
        ("coarse", [good.to_string(), deep(&coarse)], "", false),
        ("slots", [slot(-13), slot(-13)], pocket, true),
    ] {
        for far in [0.0, 57.3, 133.7] {
            let more = match more {
                "" => String::new(),
                more => format!(", {more}"),
            };
            let base = format!("move(cut(plate(80mm, -20mm, 0mm), fuse(move({left}, -20mm, 0mm, 0mm), move({right}, 20mm, 0mm, 0mm){more})), {far}mm, 0mm, 0mm)");
            let file = format!("{name}_{far:.0}");
            let import = as_stl(&dir, &file, &base);
            let body = format!(
                "    let base = rotate(its_{file}, 0, 0, 1, 0deg);
    let lid = move(cut(plate(80mm, 0mm, 6mm), fuse(move(bar(3.4mm, -1mm, 7mm), -20mm, 0mm, 0mm), move(bar(3.4mm, -1mm, 7mm), 20mm, 0mm, 0mm))), {far}mm, 0mm, 0mm);
    bolt(provide(base.h, Hole {{ d: 3mm }}), provide(lid.h, Hole {{ d: 3mm }}), cap_screw(M3, 12));
    return assembly(base, lid);"
            );
            let order = ordered_in(&dir, &import, &body);
            let told = format!("{name} at {far}: {}", order.detail);
            if holds {
                assert!(order.is_ordered(), "{told}");
                assert!((order.hardware[0].engaged - 6.0).abs() < 1e-4, "{told}");
            } else {
                assert_eq!(order.outcome, OrderOutcome::Indeterminate, "{told}");
            }
        }
    }
    let _ = std::fs::remove_dir_all(&dir);
}

// Value: protects=a plain plate with many bolts and holes between them is ordered; fails_when=it is cut up along a
// line that only touches the wall of a hole, and what fails with such a piece is taken for the part's
// (INDETERMINATE for a right design); why_new=the holes of the other plates stand elsewhere; seam=near_each;
// no_claim=how it is cut up
#[test]
fn a_plate_with_many_holes_may_be_cut_up_anywhere() {
    // (Pitch, the hole between two bolts, the nominal width, the thread's and the clearance hole's.)
    for (pitch, between, m, thread, clear) in [
        (20, 4, 3, 2.5, 3.4),
        (20, 10, 4, 3.3, 4.5),
        (25, 5, 4, 3.3, 4.5),
        (30, 6, 5, 4.2, 5.5),
    ] {
        let at = |i: usize| (pitch * (i % 8) as i32, pitch * (i / 8) as i32);
        let all = |bar: &str, dx: i32| {
            let each = (0..24).map(|i| {
                let (x, y) = at(i);
                format!("move({bar}, {}mm, {y}mm, 0mm)", x + dx)
            });
            each.collect::<Vec<_>>().join(", ")
        };
        let slab = |from: i32, to: i32| {
            format!(
                "move(box(400mm, 200mm, {}mm), -50mm, -50mm, {from}mm)",
                to - from
            )
        };
        engaged(
            &format!(
                "    let base = cut({}, fuse({}, {}));
    let lid = cut({}, fuse({}));
    bolt(provide(base.h, Hole {{ d: {m}mm }}), provide(lid.h, Hole {{ d: {m}mm }}), cap_screw(M{m}, 10));
    return assembly(base, lid);",
                slab(-20, 0),
                all(&format!("bar({thread}mm, -13mm, 1mm)"), 0),
                all(&format!("bar({between}mm, -6mm, 1mm)"), pitch / 2),
                slab(0, 6),
                all(&format!("bar({clear}mm, -1mm, 7mm)"), 0),
            ),
            4.0,
        );
    }
}

// Value: protects=the part under the head of a bolt without a place is the one that lies over the other where
// the bolt is: a lid whose skirt ends under the base, one with pins into it, a plate in a tray, a post through
// the plate; its head is drawn on that; fails_when=the parts' lowest points decide (the base for the upper
// part of a lid with a skirt: INDETERMINATE, or the length counted from the base's top); why_new=the lids of
// the other cases end where the base begins; seam=none; no_claim=two parts that lie over each other by turns
#[test]
fn a_lid_with_a_skirt_is_the_upper_part() {
    let dir = common::scratch("bolt_skirt");
    let two = |d: f64, from: i32, to: i32| {
        let at = |x: i32| format!("move(bar({d}mm, {from}mm, {to}mm), {x}mm, 0mm, 0mm)");
        format!("{}, {}", at(9), at(-9))
    };
    // The base is 6 mm high, the lid 6 mm thick over it.
    let base = format!("cut(plate(30mm, 0mm, 6mm), fuse({}))", two(2.5, 1, 7));
    let skirt = |to: i32| {
        format!(
            "cut(plate(40mm, {to}mm, 12mm), fuse(plate(31mm, {}mm, 6mm), {}))",
            to - 1,
            two(3.4, 5, 13)
        )
    };
    let pins = format!(
        "cut(fuse(plate(30mm, 6mm, 12mm), move(bar(4mm, -2mm, 7mm), 0mm, 12mm, 0mm)), fuse({}))",
        two(3.4, 5, 13)
    );
    let for_pins = format!("cut({base}, move(bar(5mm, -1mm, 7mm), 0mm, 12mm, 0mm))");
    // Its rim is higher than the plate in it.
    let tray = format!(
        "cut(plate(40mm, 0mm, 20mm), fuse(plate(31mm, 6mm, 21mm), {}))",
        two(2.5, 1, 7)
    );
    let plate = format!("cut(plate(30mm, 6mm, 12mm), fuse({}))", two(3.4, 5, 13));
    let post = "move(bar(8mm, 0mm, 17mm), 0mm, 8mm, 0mm)";
    let through = "move(bar(9mm, 5mm, 13mm), 0mm, 8mm, 0mm)";
    for (base, lid) in [
        (base.clone(), skirt(-1)),
        (base.clone(), skirt(0)),
        (base.clone(), skirt(2)),
        (base.clone(), skirt(-30)),
        (for_pins, pins),
        (tray, plate.clone()),
        (
            format!("fuse({base}, {post})"),
            format!("cut({plate}, {through})"),
        ),
    ] {
        let import = as_stl(&dir, "lid", &lid);
        for (lid, first) in [
            (lid.as_str(), true),
            (lid.as_str(), false),
            ("rotate(its_lid, 0, 0, 1, 0deg)", true),
        ] {
            for length in if first { vec![6, 10] } else { vec![8] } {
                let [a, b] = if first {
                    ["base", "lid"]
                } else {
                    ["lid", "base"]
                };
                let body = format!(
                    "    let base = {base};
    let lid = {lid};
    bolt(provide({a}.h, Hole {{ d: 3mm }}), provide({b}.h, Hole {{ d: 3mm }}), cap_screw(M3, {length}));
    return assembly(base, lid);"
                );
                let order = ordered_in(&dir, &import, &body);
                let told = format!("{body}: {}", order.detail);
                if length == 6 {
                    assert_eq!(order.outcome, OrderOutcome::Blocked, "{told}");
                    let short = "on `lid` (part #1) 6 mm from where `base` (part #0) begins";
                    assert!(order.detail.contains(short), "{told}");
                    continue;
                }
                assert!(order.is_ordered(), "{told}");
                let (found, deep) = (order.hardware[0].engaged, f64::from(length - 6));
                assert!((found - deep).abs() < 1e-4, "{told}: {found}, not {deep}");
            }
        }
    }
    let _ = std::fs::remove_dir_all(&dir);
}

// Value: protects=two ribs that face each other at the mouth of a recess are no thread, and a hole that is
// round, square, hexagonal, a slot, has a draft or is open on a side, narrow or as wide as the bolt, keeps its
// own: the length in it is as it was; fails_when=any material on two sides counts (ORDERED for a bolt that ends
// above its thread), or a square hole for none; why_new=the lips were on one side alone; seam=none;
// no_claim=how much a thread that is cut away holds
#[test]
fn two_ribs_are_no_thread() {
    let bolted = |hole: &str, more: &str, located: bool, length: u32| {
        let at = if located { ", at" } else { "" };
        format!(
            "    let base = {more}cut(plate(40mm, -20mm, 0mm), {hole}){};
    let lid = cut(plate(24mm, 0mm, 4mm), bar(3.4mm, -1mm, 5mm));
    bolt(provide(base.h, Hole {{ d: 3mm }}{at}), provide(lid.h, Hole {{ d: 3mm }}{at}), cap_screw(M3, {length}));
    return assembly(base, lid);",
            if more.is_empty() { "" } else { ")" }
        )
    };
    let beam = |wide: f64, from: f64, to: f64| {
        format!(
            "move(box({}mm, {wide}mm, 0.5mm), {from}mm, -{}mm, -0.5mm)",
            to - from,
            0.5 * wide
        )
    };
    let recess = |wide: f64| format!("fuse(bar(2.5mm, -18mm, 1mm), bar({wide}mm, -8mm, 1mm))");
    let ribs = |wide: f64| {
        format!(
            "fuse({}, {}, ",
            beam(wide, 1.3, 7.0),
            beam(wide, -7.0, -1.3)
        )
    };
    for located in [true, false] {
        for wide in [0.2, 0.5] {
            let short = "on `lid` (part #1) 12 mm from where `base` (part #0) begins";
            let made = |length| bolted(&recess(12.0), &ribs(wide), located, length);
            refused(&made(8), OrderOutcome::Blocked, short);
            engaged(&made(16), 4.0);
        }
        let tall = |w: f64, l: f64| {
            format!(
                "move(box({l}mm, {w}mm, 19mm), -{}mm, -{}mm, -18mm)",
                0.5 * l,
                0.5 * w
            )
        };
        let hexagon = |w: f64| {
            format!("move(extrude(regular_profile(6, {w}mm), 19mm, datum_z()), 0mm, 0mm, -18mm)")
        };
        let holes = [
            "bar(2.5mm, -18mm, 1mm)".to_string(),
            "bar(3mm, -18mm, 1mm)".to_string(),
            tall(2.5, 2.5),
            tall(2.9, 2.9),
            tall(3.0, 3.0),
            hexagon(2.5),
            hexagon(3.0),
            tall(2.5, 12.0),
            tall(3.0, 12.0),
            tall(3.4, 12.0),
            "move(cone(2.4mm, 2.6mm, 19mm, datum_z()), 0mm, 0mm, -18mm)".to_string(),
            // (Open on one side, over a little less than half of its turn.)
            format!(
                "fuse(bar(2.5mm, -18mm, 1mm), {})",
                "move(box(30mm, 2.4mm, 19mm), 0mm, -1.2mm, -18mm)"
            ),
        ];
        for hole in &holes {
            engaged(&bolted(hole, "", located, 8), 4.0);
        }
    }
}

// Value: protects=a bolt beside its part is refused however near it stands, also where its thread touches the
// wall; fails_when=what is within the thread's width on one side leaves it undecided, though the whole part is
// on that side; why_new=the parts were farther from the bolt; seam=none; no_claim=a wall of the part under its
// head
#[test]
fn a_bolt_that_touches_the_side_of_its_part_is_beside_it() {
    for off in [1.25, 1.3, 1.45, 1.6, 4.0] {
        let body = format!(
            "    let base = move(box(20mm, 40mm, 20mm), {off}mm, -20mm, -20mm);
    let lid = cut(plate(24mm, 0mm, 4mm), bar(3.4mm, -1mm, 5mm));
    bolt(provide(base.h, Hole {{ d: 3mm }}, at), provide(lid.h, Hole {{ d: 3mm }}, at), cap_screw(M3, 8));
    return assembly(base, lid);"
        );
        let beside = "`ISO 4762 M3x8` passes beside `base` (part #0), and meets no thread";
        refused(&body, OrderOutcome::Blocked, beside);
    }
}

// Value: protects=a washer under a roof that only lets the bolt through is not said to have no way in when it
// gets there from the side, and one in a closed room is; fails_when=bolt and washer are only tried as one piece
// (NO-ORDER for what anybody can put together), or a washer that nothing lets in rules nothing out;
// why_new=the bolts under the other roofs are short enough to go in sideways; seam=none; no_claim=the steps for
// a washer that goes in first
#[test]
fn a_washer_may_go_in_before_its_bolt() {
    let bridge = |walls: &str, opening: f64, length: u32, washer: &str| {
        format!(
            "    let base = cut(plate(30mm, -30mm, 0mm), bar(2.5mm, -29mm, 1mm));
    let lid = cut(fuse(plate(30mm, 0mm, 5mm), plate(30mm, 20mm, 25mm), {walls}),
        fuse(bar(3.4mm, -1mm, 6mm), bar({opening}mm, 19mm, 26mm)));
    bolt(provide(base.h, Hole {{ d: 3mm }}, at), provide(lid.h, Hole {{ d: 3mm }}, at), cap_screw(M3, {length}){washer});
    return assembly(base, lid);"
        )
    };
    let wall = |x: i32, y: i32, w: i32, d: i32| {
        format!("move(box({w}mm, {d}mm, 25mm), {x}mm, {y}mm, 0mm)")
    };
    let two = format!("{}, {}", wall(-15, -15, 4, 30), wall(11, -15, 4, 30));
    let all = format!("{two}, {}, {}", wall(-15, -15, 30, 4), wall(-15, 11, 30, 4));
    // (A door the washer gets through, and one that is too low for it.)
    let door =
        |high: f64| format!("cut(fuse({all}), move(box(9mm, 10mm, {high}mm), -4.5mm, 8mm, 5mm))");
    let washer = ", plain_washer(M3)";
    engaged(&bridge(&two, 6.0, 16, ""), 11.0);
    engaged(&bridge(&all, 6.0, 16, ""), 11.0);
    // (Short enough to go in from the side with its washer, or a hole that lets both through.)
    engaged(&bridge(&two, 6.0, 10, washer), 4.5);
    engaged(&bridge(&all, 8.0, 16, washer), 10.5);
    let first = "the washer alone gets to its place from the side, and the bolt alone after it";
    refused(
        &bridge(&two, 6.0, 16, washer),
        OrderOutcome::Indeterminate,
        first,
    );
    refused(
        &bridge(&door(2.0), 6.0, 16, washer),
        OrderOutcome::Indeterminate,
        first,
    );
    for closed in [all.clone(), door(0.4)] {
        let shut = "cannot be put in: `lid` (part #1) is in its way";
        refused(
            &bridge(&closed, 6.0, 16, washer),
            OrderOutcome::Blocked,
            shut,
        );
    }
}

// Value: protects=a hole with a draft that is also cut away on one side is measured although the kernel makes no
// triangles of the piece round the bolt; fails_when=that piece is all that is looked at (INDETERMINATE for a right
// design); why_new=the kernel meshes the pieces of the other cases; seam=none; no_claim=which pieces it does not
#[test]
fn a_drafted_hole_with_a_pocket_is_measured() {
    engaged(
        "    let base = cut(move(box(90mm, 80mm, 45mm), -45mm, -40mm, 58.5mm), fuse(move(cone(3.234mm, 3.399mm, 18mm, datum_z()), -27mm, -22mm, 86mm), move(rotate(cylinder(2mm, 18mm, datum_z()), 0, 1, 0, 90deg), -36mm, -22mm, 97.5mm)));
    let lid = cut(move(box(88mm, 76mm, 6.25mm), -44mm, -38mm, 103.5mm), fuse(move(cylinder(4.4mm, 8.25mm, datum_z()), -27mm, -22mm, 102.5mm), move(cylinder(8mm, 3.25mm, datum_z()), -27mm, -22mm, 107.5mm), move(cylinder(4.4mm, 8.25mm, datum_z()), 0mm, -32mm, 102.5mm)));
    bolt(provide(base.h, Hole { d: 3mm }), provide(lid.h, Hole { d: 3mm }), cap_screw(M4, 10));
    return assembly(base, lid);",
        6.0,
    );
}
