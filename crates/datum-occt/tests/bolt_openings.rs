//! A bolt without a place of its own, in openings of every shape, against hand geometry: slots, square and
//! hexagonal holes, keyholes and wide bores, in either part, that part modelled, a STEP or an STL.

mod common;

use common::bolts::{design, ordered, ordered_as, Random};
use datum_core::assembly::{build_graph, solve};
use datum_core::assembly_export::plan_assembly_export;
use datum_core::geom::GeometryBackend;
use datum_core::insertion::{InsertionOrder, OrderOutcome};
use datum_occt::OcctBackend;
use std::collections::BTreeMap;

/// Half of what an M3 is wide in its core and in all, and its head.
const CORE: f64 = 1.1875;
const SHANK: f64 = 1.5;

#[derive(Clone, Copy, Debug, PartialEq)]
enum Shape {
    Round,
    Square,
    Hexagon,
    Slot,
    /// A slot with square ends.
    Oblong,
    /// A slot into a round hole that lets the head through.
    Keyhole,
}

/// An opening so `wide` (mm) between two walls. Its middle is a line along X so `long`, or a point.
#[derive(Clone, Copy, Debug)]
struct Opening {
    shape: Shape,
    wide: f64,
    long: f64,
}

type Point = [f64; 2];

fn turned(p: Point, by: f64) -> Point {
    let (sin, cos) = by.to_radians().sin_cos();
    [cos * p[0] - sin * p[1], sin * p[0] + cos * p[1]]
}

impl Opening {
    /// What it takes away between two heights.
    fn solid(&self, from: f64, to: f64) -> String {
        let Opening { wide, long, .. } = *self;
        let slab = |x: f64| {
            let high = to - from;
            let [left, front] = [x, wide].map(|w| -0.5 * w);
            format!("move(box({x}mm, {wide}mm, {high}mm), {left}mm, {front}mm, {from}mm)")
        };
        let end = |d: f64, x: f64| format!("move(bar({d}mm, {from}mm, {to}mm), {x}mm, 0mm, 0mm)");
        let half = 0.5 * long;
        match self.shape {
            Shape::Round => end(wide, 0.0),
            Shape::Square => slab(wide),
            Shape::Hexagon => format!(
                "move(extrude(regular_profile(6, {wide}mm), {}mm, datum_z()), 0mm, 0mm, {from}mm)",
                to - from
            ),
            Shape::Oblong => slab(long + wide),
            Shape::Slot => format!(
                "fuse({}, {}, {})",
                slab(long),
                end(wide, -half),
                end(wide, half)
            ),
            Shape::Keyhole => {
                let hole = end(7.5, half + 3.0);
                format!("fuse({}, {}, {hole})", slab(long), end(wide, -half))
            }
        }
    }

    /// How far it is from `p` to its wall (less than 0: from outside).
    fn clear(&self, p: Point) -> f64 {
        let [x, y] = p.map(f64::abs);
        let half = 0.5 * self.wide;
        let slot = half - (x - 0.5 * self.long).max(0.0).hypot(y);
        match self.shape {
            Shape::Round | Shape::Slot => slot,
            Shape::Square | Shape::Oblong => half - y.max(x - 0.5 * self.long),
            Shape::Hexagon => {
                let far = [30.0, 90.0, 150.0].map(|by| turned(p, by)[0].abs());
                half - far.into_iter().fold(0.0, f64::max)
            }
            Shape::Keyhole => slot.max(3.75 - (p[0] - 0.5 * self.long - 3.0).hypot(y)),
        }
    }

    /// Whether the head bears on both sides of it there.
    fn holds(&self, p: Point) -> bool {
        self.shape != Shape::Keyhole || p[0] <= 0.5 * self.long - 0.7
    }

    /// Its middle, from end to end.
    fn middle(&self) -> Vec<Point> {
        let steps = (10.0 * self.long) as i32;
        let at = |i: i32| {
            [
                self.long * (f64::from(i) / f64::from(steps.max(1)) - 0.5),
                0.0,
            ]
        };
        (0..=steps).map(at).filter(|p| self.holds(*p)).collect()
    }
}

/// What a bolt finds in the base.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum Has {
    Thread,
    /// A hole a nut may be behind.
    Clearance,
    /// One wider than its head.
    Bore,
}

/// An opening of the lid over one of the base.
#[derive(Clone, Copy, Debug)]
struct Site {
    at: Point,
    upper: Opening,
    lower: Opening,
    has: Has,
    /// How they are turned, and how far the lower one is moved along the upper one.
    turns: [f64; 2],
    off: Point,
    /// How deep the recess over the thread is (as wide as the slot is long, or only at its one end), and the
    /// seat of the head in the lid.
    recess: f64,
    at_one_end: bool,
    seat: f64,
}

impl Site {
    fn random(r: &mut Random, at: Point) -> Site {
        let any = [Shape::Round, Shape::Square, Shape::Slot, Shape::Oblong];
        let long = |shape: Shape, r: &mut Random| match shape {
            Shape::Slot | Shape::Oblong | Shape::Keyhole => r.of(&[4.0, 6.0, 9.0]),
            _ => 0.0,
        };
        let [round, square, slot, oblong] = any;
        let over = r.of(&[
            round,
            square,
            slot,
            slot,
            oblong,
            Shape::Keyhole,
            Shape::Hexagon,
        ]);
        let upper = Opening {
            shape: over,
            wide: 3.4,
            long: long(over, r),
        };
        let has = r.of(&[Has::Thread, Has::Thread, Has::Clearance, Has::Bore]);
        let shape = match has {
            Has::Bore => r.of(&any[..2]),
            _ => r.of(&any),
        };
        let lower = Opening {
            shape,
            wide: match has {
                Has::Thread => 2.5,
                Has::Clearance => 3.4,
                Has::Bore => r.of(&[9.0, 12.0]),
            },
            long: long(shape, r),
        };
        let turn = r.of(&[0.0, 90.0, 35.0]);
        let along = upper.middle();
        let along = along[r.below(along.len() as u64) as usize];
        let off = r.of(&[[0.0; 2], along]);
        Site {
            at,
            upper,
            lower,
            has,
            turns: [turn, turn + r.of(&[0.0, 90.0, 20.0])],
            off: turned(off, turn),
            recess: if has == Has::Thread {
                r.of(&[0.0, 0.0, 2.0, 7.0])
            } else {
                0.0
            },
            at_one_end: lower.long > 0.0 && r.below(3) == 0,
            seat: if upper.shape == Shape::Slot {
                r.of(&[0.0, 1.5])
            } else {
                0.0
            },
        }
    }

    /// What it takes away from the base, and from a lid so `thick`.
    fn solids(&self, thick: f64) -> [Vec<String>; 2] {
        let put = |solid: String, turn: f64, off: Point| {
            let [x, y] = [0, 1].map(|k| self.at[k] + off[k]);
            format!("move(rotate({solid}, 0, 0, 1, {turn}deg), {x}mm, {y}mm, 0mm)")
        };
        let [upper, lower] = self.turns;
        let deep = if self.has == Has::Thread {
            -19.0
        } else {
            -26.0
        };
        let mut base = vec![put(self.lower.solid(deep, 1.0), lower, self.off)];
        if self.recess > 0.0 {
            let shape = if self.lower.long > 0.0 {
                Shape::Slot
            } else {
                Shape::Round
            };
            let whole = Opening {
                shape,
                wide: 8.0,
                ..self.lower
            };
            let (recess, off) = match self.at_one_end {
                true => (
                    Opening {
                        shape: Shape::Round,
                        ..whole
                    },
                    self.end(),
                ),
                false => (whole, self.off),
            };
            base.push(put(recess.solid(-self.recess, 1.0), lower, off));
        }
        let mut lid = vec![put(self.upper.solid(-1.0, 9.0), upper, [0.0; 2])];
        if self.seat > 0.0 {
            let seat = Opening {
                shape: Shape::Slot,
                wide: 6.2,
                ..self.upper
            };
            lid.push(put(seat.solid(thick - self.seat, 9.0), upper, [0.0; 2]));
        }
        [base, lid]
    }

    /// The end of the lower opening's middle where its recess is.
    fn end(&self) -> Point {
        let end = turned([-0.5 * self.lower.long, 0.0], self.turns[1]);
        [0, 1].map(|k| self.off[k] + end[k])
    }

    /// How far a bolt so long gets into the thread or the hole, the least and the most, wherever it can stand
    /// here (a bore: 0 or less, or not a number). `None`: nowhere. An error: that is too close to tell.
    fn gets(&self, thick: f64, bolt: f64) -> Result<Option<[f64; 2]>, ()> {
        let in_upper = |p: Point| turned(p, -self.turns[0]);
        let in_lower = |p: Point| turned([p[0] - self.off[0], p[1] - self.off[1]], -self.turns[1]);
        let out_of = |p: Point, turn: f64, off: Point| {
            let p = turned(p, turn);
            [p[0] + off[0], p[1] + off[1]]
        };
        let inside = bolt - (thick - self.seat);
        let far = |clear: Vec<f64>| clear.into_iter().fold(f64::NEG_INFINITY, f64::max);
        if self.has == Has::Bore {
            let over = self.upper.middle().into_iter();
            let over = over.map(|p| {
                self.lower
                    .clear(in_lower(out_of(p, self.turns[0], [0.0; 2])))
            });
            return match far(over.collect()) {
                clear if clear < CORE - 0.3 => Ok(None),
                clear if clear < SHANK + 0.2 => Err(()),
                _ => Ok(Some([if inside > 0.0 { f64::NAN } else { inside }; 2])),
            };
        }
        // Where the upper one lets it through the lower one, and best in the middle of both.
        let there = self.lower.middle().into_iter();
        let there = there.map(|p| out_of(p, self.turns[1], self.off));
        let there = there.filter(|p| self.upper.holds(in_upper(*p)));
        let there: Vec<(Point, f64)> = there.map(|p| (p, self.upper.clear(in_upper(p)))).collect();
        let best = far(there.iter().map(|(_, clear)| *clear).collect());
        if best < CORE - 0.3 {
            return Ok(None);
        }
        if best < SHANK + 0.05 {
            return Err(());
        }
        let end = self.end();
        let mut gets: Option<[f64; 2]> = None;
        let mut on_the_edge = false;
        for (p, _) in there.into_iter().filter(|(_, clear)| *clear > best - 1e-6) {
            let from_end = (p[0] - end[0]).hypot(p[1] - end[1]);
            let recess = match self.at_one_end && self.recess > 0.0 {
                true if from_end > 5.7 => 0.0,
                true if from_end > 2.4 => {
                    on_the_edge = true;
                    continue;
                }
                _ => self.recess,
            };
            let deep = inside - recess;
            let [least, most] = gets.unwrap_or([deep; 2]);
            gets = Some([least.min(deep), most.max(deep)]);
        }
        // (On the edge of a recess it has either.)
        let alike = |g: &[f64; 2]| {
            (g[0] > 0.0) == (inside - self.recess > 0.0) && (g[1] > 0.0) == (inside > 0.0)
        };
        match on_the_edge && !gets.as_ref().is_some_and(alike) {
            true => Err(()),
            false => Ok(gets),
        }
    }
}

const BOLTED: &str = "    bolt(provide(base.h, Hole { d: 3mm }), provide(lid.h, Hole { d: 3mm }), cap_screw(M3, LENGTH));
    return assembly(base, lid);";

fn bolted(length: f64) -> String {
    BOLTED.replace("LENGTH", &length.to_string())
}

fn cut(what: &str, holes: &[String]) -> String {
    match holes {
        [hole] => format!("cut({what}, {hole})"),
        holes => format!("cut({what}, fuse({}))", holes.join(", ")),
    }
}

// Value: protects=a bolt without a place of its own is ordered when it is long enough wherever it can stand,
// refused when it is too short everywhere, and else undecided, by plain arithmetic, in openings of every shape in
// either part: slots along, across and at an angle, with a recess at one end, square and hexagonal holes, keyholes,
// bores wider than its head; the part modelled, a STEP or an STL; fails_when=only round holes are places (ORDERED
// for a bolt over a bore, or one too short in a square hole; undecided for a right one in a slot), an end of a slot
// counts as a hole of its own, or a bolt beside the middle of a hole for one in the air; why_new=the holes of the
// other cases are round; seam=none; no_claim=an STL on top with no thread below, which stays undecided
#[test]
fn a_bolt_stands_wherever_an_opening_lets_it() {
    let mut r = Random(0x0be1_57a2);
    let mut met: BTreeMap<OutcomeName, usize> = BTreeMap::new();
    let mut cases = Vec::new();
    while cases.len() < CASES {
        let (thick, bolt) = (r.of(&[3.0, 4.0, 5.0]), r.of(&[8.0, 10.0, 12.0, 16.0]));
        let kinds = r.of(&[
            [None, None],
            [Some("step"), None],
            [None, Some("step")],
            [Some("stl"), None],
            [None, Some("stl")],
        ]);
        let places = [[-17.0, -15.0], [17.0, -13.0], [-14.0, 16.0]];
        let sites = r.of(&[1, 2, 2, 3]);
        let sites: Vec<Site> = places[..sites]
            .iter()
            .map(|at| Site::random(&mut r, *at))
            .collect();
        let gets: Result<Vec<_>, ()> = sites.iter().map(|s| s.gets(thick, bolt)).collect();
        let Ok(gets) = gets else { continue };
        let found = sites
            .iter()
            .zip(gets)
            .filter_map(|(s, g)| Some((s.has, g?)));
        let mut found: Vec<(Has, [f64; 2])> = found.collect();
        let near = |g: &[f64; 2]| g.iter().any(|x| x.abs() < 0.3);
        if found.is_empty() || found.iter().any(|(_, g)| near(g)) {
            continue;
        }
        let threads = found.iter().any(|(has, _)| *has == Has::Thread);
        if threads {
            found.retain(|(has, _)| *has == Has::Thread);
        } else if kinds[1] == Some("stl") {
            continue;
        }
        let all = || found.iter().flat_map(|(_, g)| *g);
        let expected = if all().all(|deep| deep > 0.0) {
            OrderOutcome::Ordered
        } else if all().all(|deep| deep <= 0.0) {
            OrderOutcome::Blocked
        } else {
            OrderOutcome::Indeterminate
        };
        cases.push((
            thick,
            bolt,
            kinds,
            sites,
            expected,
            all().fold(f64::INFINITY, f64::min),
        ));
    }
    let next = std::sync::atomic::AtomicUsize::new(0);
    std::thread::scope(|s| {
        for _ in 0..4 {
            s.spawn(|| loop {
                let i = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                let Some((thick, bolt, kinds, sites, expected, least)) = cases.get(i) else {
                    return;
                };
                let holes = sites.iter().map(|s| s.solids(*thick));
                let (base, lid): (Vec<_>, Vec<_>) = holes.map(|[base, lid]| (base, lid)).unzip();
                let base = cut("plate(70mm, -25mm, 0mm)", &base.concat());
                let lid = cut(&format!("plate(70mm, 0mm, {thick}mm)"), &lid.concat());
                let parts = [("base", base.as_str()), ("lid", lid.as_str())];
                let order = ordered_as("bolt_openings", parts, *kinds, &bolted(*bolt));
                let told = format!("{i}: {thick} {bolt} {kinds:?} {sites:?}: {}", order.detail);
                assert_eq!(order.outcome, *expected, "{told}");
                if order.is_ordered() {
                    let found = order.hardware[0].engaged;
                    assert!((found - least).abs() < 1e-4, "{told}: {found}, not {least}");
                }
            });
        }
    });
    for case in &cases {
        *met.entry(name(case.4)).or_insert(0) += 1;
    }
    assert!(met.len() == 3 && met.values().all(|n| *n > 1), "{met:?}");
}

const CASES: usize = 30;

type OutcomeName = &'static str;

fn name(outcome: OrderOutcome) -> OutcomeName {
    match outcome {
        OrderOutcome::Ordered => "ordered",
        OrderOutcome::Blocked => "blocked",
        _ => "undecided",
    }
}

fn is(order: &InsertionOrder, outcome: OrderOutcome, why: &str) {
    assert_eq!(order.outcome, outcome, "{why}: {}", order.detail);
}

// Value: protects=a square hole at the bottom of a recess, and a bore wider than the head under a slot, are places
// for a bolt like any other, in a base that is modelled or an STL, with round or square slot ends; fails_when=a
// hole that is round in neither part, or what is under a slot, is left out (ORDERED for a bolt that ends in the
// recess, or hangs in the bore); why_new=single designs that were ordered; seam=none; no_claim=none
#[test]
fn a_place_that_is_round_in_neither_part_counts() {
    let at = |x: f64, solid: &str| format!("move({solid}, {x}mm, 0mm, 0mm)");
    let slab = |x: f64, y: f64, from: f64, to: f64| {
        let [left, front] = [x, y].map(|w| -0.5 * w);
        format!(
            "move(box({x}mm, {y}mm, {}mm), {left}mm, {front}mm, {from}mm)",
            to - from
        )
    };
    let slot = |long: f64, round: bool| {
        let slab = slab(long, 3.4, -1.0, 7.0);
        let end = |x: f64| at(x, "bar(3.4mm, -1mm, 7mm)");
        match round {
            true => format!("fuse({slab}, {}, {})", end(-0.5 * long), end(0.5 * long)),
            false => slab,
        }
    };
    for base_is in [None, Some("stl")] {
        for round in [true, false] {
            let base = format!(
                "cut(plate(50mm, -30mm, 0mm), fuse({}, {}, {}))",
                at(-12.0, "bar(2.5mm, -15mm, 1mm)"),
                at(12.0, &slab(2.6, 2.6, -19.0, -7.0)),
                at(12.0, "bar(8mm, -8mm, 1mm)")
            );
            let lid = format!(
                "cut(plate(50mm, 0mm, 4mm), fuse({}, {}))",
                at(-12.0, "bar(3.4mm, -1mm, 5mm)"),
                at(12.0, &slot(4.0, round))
            );
            let parts = [("base", base.as_str()), ("lid", lid.as_str())];
            for (length, outcome) in [
                (8.0, OrderOutcome::Indeterminate),
                (16.0, OrderOutcome::Ordered),
            ] {
                let order = ordered_as("bolt_square", parts, [base_is, None], &bolted(length));
                is(&order, outcome, "a square hole in a recess");
            }
            let base = format!(
                "cut(plate(40mm, -20mm, 0mm), {})",
                at(8.0, "bar(12mm, -21mm, 1mm)")
            );
            let lid = format!("cut(plate(40mm, 0mm, 5mm), {})", at(8.0, &slot(6.0, round)));
            let parts = [("base", base.as_str()), ("lid", lid.as_str())];
            let order = ordered_as("bolt_bore", parts, [base_is, None], &bolted(12.0));
            is(&order, OrderOutcome::Indeterminate, "a bore under a slot");
        }
    }
}

// Value: protects=everyday designs with slots are decided: a bracket that can be adjusted over tapped holes, a
// short slot over a clearance hole, slots that cross, a notch open at the edge, a long row of vents beside the
// bolts, two holes that are a little beside each other; and the head is drawn in its seat along a slot;
// fails_when=the ends of a slot count as holes of their own, a bolt beside the middle of its hole as one in the
// air, or vents as places beside a thread (INDETERMINATE for a right design); why_new=a slot was no place at all;
// seam=none; no_claim=how long it takes
#[test]
fn plain_designs_with_slots_are_decided() {
    let at = |x: f64, y: f64, solid: &str| format!("move({solid}, {x}mm, {y}mm, 0mm)");
    let slot = |long: f64, wide: f64, from: f64, to: f64| {
        let opening = Opening {
            shape: Shape::Slot,
            wide,
            long,
        };
        opening.solid(from, to)
    };
    let two = |solid: &str| format!("fuse({}, {})", at(-15.0, 0.0, solid), at(15.0, 0.0, solid));
    let across = |solid: &str| format!("rotate({solid}, 0, 0, 1, 90deg)");
    let vents = (0..5).map(|k| at(0.0, 10.0 + 5.0 * f64::from(k), &slot(40.0, 3.0, -1.0, 7.0)));
    let vents = vents.collect::<Vec<_>>().join(", ");
    let room = at(
        0.0,
        20.0,
        "move(box(60mm, 30mm, 18mm), -30mm, -13mm, -17mm)",
    );
    let thread = "bar(2.5mm, -15mm, 1mm)";
    let seat = slot(8.0, 6.2, 3.0, 7.0);
    for (why, base, lid, deep) in [
        (
            "a bracket",
            two(thread),
            two(&slot(8.0, 3.4, -1.0, 7.0)),
            8.0,
        ),
        (
            "a short slot",
            two("bar(3.4mm, -21mm, 1mm)"),
            two(&slot(2.0, 3.4, -1.0, 7.0)),
            8.0,
        ),
        (
            "crossing",
            two(&slot(8.0, 2.5, -15.0, 1.0)),
            two(&across(&slot(8.0, 3.4, -1.0, 7.0))),
            8.0,
        ),
        (
            "a notch",
            at(36.0, 0.0, thread),
            at(40.0, 0.0, &slot(8.0, 3.4, -1.0, 7.0)),
            8.0,
        ),
        (
            "vents",
            format!("fuse({}, {room})", two(thread)),
            format!("fuse({}, {vents})", two("bar(3.4mm, -1mm, 7mm)")),
            8.0,
        ),
        (
            "beside",
            at(5.3, 0.0, "bar(3.4mm, -21mm, 1mm)"),
            at(5.0, 0.0, "bar(3.4mm, -1mm, 7mm)"),
            8.0,
        ),
        (
            "a seat",
            thread.to_string(),
            format!("fuse({}, {seat})", slot(8.0, 3.4, -1.0, 7.0)),
            9.0,
        ),
    ] {
        let body = format!(
            "    let base = cut(plate(80mm, -20mm, 0mm), {base});
    let lid = cut(plate(80mm, 0mm, 4mm), {lid});\n{}",
            bolted(12.0)
        );
        let order = ordered(&body);
        is(&order, OrderOutcome::Ordered, why);
        let found = order.hardware[0].engaged;
        assert!((found - deep).abs() < 1e-4, "{why}: {found}, not {deep}");
        if why != "a seat" {
            continue;
        }
        let d = design(&body);
        let (g, mut b) = (build_graph(&d), OcctBackend::new());
        let plan = plan_assembly_export(&d, &g, &solve(&d, &g), &mut b).expect("a plan");
        let screw = plan.items.iter().find(|i| i.name.starts_with("ISO 4762"));
        let top = b
            .measure_bbox_tight(screw.expect("a screw").handle)
            .unwrap()
            .max[2];
        assert!((top - 6.0).abs() < 1e-4, "its head ends at {top}");
    }
}
