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
        let top = head_ends_at(&body);
        assert!((top - 6.0).abs() < 1e-4, "its head ends at {top}");
    }
}

/// How high the head of the one bolt of `body` ends where that is drawn.
fn head_ends_at(body: &str) -> f64 {
    let d = design(body);
    let (g, mut b) = (build_graph(&d), OcctBackend::new());
    let plan = plan_assembly_export(&d, &g, &solve(&d, &g), &mut b).expect("a plan");
    let screw = plan.items.iter().find(|i| i.name.starts_with("ISO 4762"));
    let screw = screw.expect("a screw").handle;
    b.measure_bbox_tight(screw).unwrap().max[2]
}

/// The solid `made`, moved along X and Y.
fn at(x: f64, y: f64, made: &str) -> String {
    format!("move({made}, {x}mm, {y}mm, 0mm)")
}

/// A square opening so wide between two heights.
fn square(wide: f64, from: f64, to: f64) -> String {
    let opening = Opening {
        shape: Shape::Square,
        wide,
        long: 0.0,
    };
    opening.solid(from, to)
}

/// A straight slot whose middle is so long along X.
fn slot(long: f64, wide: f64, from: f64, to: f64) -> String {
    let opening = Opening {
        shape: Shape::Slot,
        wide,
        long,
    };
    opening.solid(from, to)
}

fn round(d: f64, from: f64, to: f64) -> String {
    format!("bar({d}mm, {from}mm, {to}mm)")
}

/// Two parts and a bolt so `long` between them.
fn held(base: &str, lid: &str, long: f64) -> String {
    format!(
        "    let base = {base};\n    let lid = {lid};\n{}",
        bolted(long)
    )
}

// Value: protects=one place of each kind speaks for the others only where the tip of the bolt is on the same side of
// where the thread begins, and a hole is as wide as the kernel measures it: a few hundredths of a millimetre more or
// less of depth, or of width, decide; fails_when=places are put together by heights that are rounded, or a hole a
// little wider than the thread counts as open because the facets of round walls get some play (a bolt that ends
// before its thread at one of two places is ordered, or one that holds there refused); why_new=all other depths and
// widths are tenths apart; seam=none; no_claim=an STL, which has no exact walls
#[test]
fn a_few_hundredths_decide() {
    let two = |a: &str, b: &str| [at(-12.0, 0.0, a), at(12.0, 0.0, b)];
    let through = square(3.4, -1.0, 5.0);
    let lid = cut("plate(50mm, 0mm, 4mm)", &two(&through, &through));
    let thread = square(2.5, -15.0, 1.0);
    let recess = |deep: f64| square(8.0, -deep, 1.0);
    let base = |holes: [String; 2], recesses: [String; 2]| {
        cut("plate(50mm, -25mm, 0mm)", &[holes, recesses].concat())
    };
    // The tip of an M3x8 is 4 mm below the lid.
    for (a, b, outcome) in [
        (3.995, 4.005, OrderOutcome::Indeterminate),
        (3.985, 3.995, OrderOutcome::Ordered),
        (4.005, 4.015, OrderOutcome::Blocked),
    ] {
        let base = base(two(&thread, &thread), two(&recess(a), &recess(b)));
        let order = ordered(&held(&base, &lid, 8.0));
        is(&order, outcome, &format!("recesses of {a} and {b}"));
    }
    // A thread is in what stands within 3.06 mm.
    for (wide, outcome) in [
        (3.04, OrderOutcome::Indeterminate),
        (3.08, OrderOutcome::Ordered),
    ] {
        let holes = two(&thread, &square(wide, -26.0, 1.0));
        let recesses = [at(12.0, 0.0, &recess(12.0))];
        let base = cut("plate(50mm, -25mm, 0mm)", &[&holes[..], &recesses].concat());
        let order = ordered(&held(&base, &lid, 10.0));
        is(&order, outcome, &format!("a hole of {wide}"));
    }
    // The head is 5.5 mm wide: it sits on a window of 5.48 mm, over a bore the bolt hangs in.
    let base = [
        at(-12.0, 0.0, &round(3.4, -26.0, 1.0)),
        at(12.0, 0.0, &square(9.0, -26.0, 1.0)),
    ];
    let base = cut("plate(50mm, -25mm, 0mm)", &base);
    let lid = two(&round(3.4, -1.0, 5.0), &square(5.48, -1.0, 5.0));
    let order = ordered(&held(&base, &cut("plate(50mm, 0mm, 4mm)", &lid), 10.0));
    is(&order, OrderOutcome::Indeterminate, "a window");
}

// Value: protects=the head of a bolt is drawn in its seat on the stack's axis only when no other place is as good, in
// another opening, however high the seat of that is, and none over a thread anywhere; fails_when=places whose head
// sits as high as on the axis are left out before it is asked where they are and whether they have a thread (the
// drawing and the tool room take the hole over a cable's bore, the length the thread); why_new=the other cases have
// one opening; seam=none; no_claim=where on top of the stack is for a part that is cut
#[test]
fn a_head_is_drawn_on_the_axis_only_when_that_is_its_place() {
    let seated = |hole: String, seat: String| [hole, seat];
    let on_the_axis = seated(round(3.4, -1.0, 6.0), round(6.4, 3.0, 6.0));
    let beside = seated(square(3.4, -1.0, 6.0), square(6.4, 3.0, 6.0));
    let beside = beside.map(|s| at(15.0, 0.0, &s));
    let both = cut(
        "plate(50mm, 0mm, 5mm)",
        &[on_the_axis.clone(), beside].concat(),
    );
    let alone = cut("plate(50mm, 0mm, 5mm)", &on_the_axis);
    let along = seated(slot(9.0, 3.4, -1.0, 6.0), slot(9.0, 6.4, 3.0, 6.0));
    let along = cut("plate(50mm, 0mm, 5mm)", &along);
    let base = |holes: &[String]| cut("plate(50mm, -20mm, 0mm)", holes);
    let thread = at(15.0, 0.0, &square(2.5, -15.0, 1.0));
    let clear = at(15.0, 0.0, &square(3.4, -21.0, 1.0));
    let on_axis = |d: f64| round(d, -21.0, 1.0);
    for (why, base, lid, in_its_seat) in [
        ("alone", base(&[on_axis(3.4)]), &alone, true),
        (
            "a thread beside",
            base(&[on_axis(10.0), thread]),
            &both,
            false,
        ),
        ("a hole beside", base(&[on_axis(3.4), clear]), &both, false),
        ("a slot", base(&[slot(9.0, 2.5, -15.0, 1.0)]), &along, true),
    ] {
        let top = head_ends_at(&held(&base, lid, 10.0));
        assert_eq!((top - 6.0).abs() < 1e-4, in_its_seat, "{why}: {top}");
    }
}

// Value: protects=openings that hold no bolt, or that are merely open beside tapped holes, leave a right design as it
// is, however many they are and however their walls and faces are shaped: 25 vents with rounded edges, 100 round ones,
// a slot along a sloped lid and a short one in a domed lid, where the head sits at another height at each place;
// fails_when=an opening costs as much as its walls have facets, or places that do not count, or differ only in a
// height, use up a limit (INDETERMINATE); why_new=the other vents are few, plain and in a flat lid; seam=none;
// no_claim=how long it takes
#[test]
fn many_openings_beside_the_bolts_leave_it_decided() {
    let corners = |made: &str| {
        let each = [[-26.0, -26.0], [26.0, -26.0], [-26.0, 26.0], [26.0, 26.0]];
        each.map(|[x, y]| at(x, y, made)).to_vec()
    };
    let room = "plate(44mm, -17mm, 1mm)".to_string();
    let base = [corners(&round(2.5, -15.0, 1.0)), vec![room]].concat();
    let base = cut("plate(62mm, -20mm, 0mm)", &base);
    let vents = |n: i32, apart: f64, made: &str| -> Vec<String> {
        let place = |i: i32| (f64::from(i) - 0.5 * f64::from(n - 1)) * apart;
        let all = (0..n * n).map(|k| at(place(k % n), place(k / n), made));
        all.collect()
    };
    let through = corners(&round(3.4, -1.0, 5.0));
    let rounded = cut(
        "plate(62mm, 0mm, 4mm)",
        &vents(5, 8.2, &round(6.5, -1.0, 5.0)),
    );
    let rounded = cut(&format!("fillet({rounded}, 0.5mm)"), &through);
    let many = [vents(10, 4.2, &round(3.4, -1.0, 5.0)), through].concat();
    let many = cut("plate(62mm, 0mm, 4mm)", &many);
    let seated = [
        corners(&round(3.4, -1.0, 40.0)),
        corners(&round(6.4, 3.0, 40.0)),
    ]
    .concat();
    let over = |made: &str, slot: String| cut(made, &[seated.clone(), vec![slot]].concat());
    let inside = |of: &str| format!("intersect(plate(62mm, 0mm, 30mm), {of})");
    let sloped = inside("rotate(plate(140mm, -40mm, 8mm), 0, 1, 0, 5deg)");
    let sloped = over(&sloped, slot(34.0, 3.4, -1.0, 40.0));
    let domed = inside("move(sphere(200mm), 0mm, 0mm, -80mm)");
    let domed = over(&domed, slot(8.0, 3.4, -1.0, 40.0));
    for (why, lid, deep) in [
        ("rounded vents", rounded, 6.0),
        ("round vents", many, 6.0),
        ("a sloped lid", sloped, 7.0),
        ("a domed lid", domed, 7.0),
    ] {
        let order = ordered(&held(&base, &lid, 10.0));
        is(&order, OrderOutcome::Ordered, why);
        let found = order.hardware[0].engaged;
        assert!((found - deep).abs() < 1e-4, "{why}: {found}, not {deep}");
    }
}

// Value: protects=a bolt that falls short at a place that is hard to see is never ordered: an opening with a small step
// in its wall, a hole that narrows to the thread's width, two holes out of line, bars and grooves that cross, a thread
// in a thin lip, one beside a hole a hair too narrow for the core, two leaning ones on both sides of the tip; and of two
// threads that are cut away in between the one with the least in it is told; fails_when=what the search for openings
// passed over is taken for no place (ORDERED); why_new=each of these was ordered once; seam=none; no_claim=which of
// them the search finds and which the proof
#[test]
fn a_place_that_is_hard_to_see_is_judged_too() {
    let [a, b] = [12.0, -12.0].map(|x| move |made: String| at(x, 0.0, &made));
    let bars = |wide: f64, from: f64, to: f64| {
        let high = to - from;
        let half = 0.5 * wide;
        format!(
            "fuse(move(box({wide}mm, 9mm, {high}mm), -{half}mm, -4.5mm, {from}mm), \
             move(box(9mm, {wide}mm, {high}mm), -4.5mm, -{half}mm, {from}mm))"
        )
    };
    // As wide as `low` at its bottom, and as `high` at the top.
    let draft = |[low, high]: [f64; 2], from: f64, to: f64| {
        let [l, h, up] = [0.5 * low, 0.5 * high, to - from];
        let wedge = format!(
            "move(rotate(extrude(polygon_profile([(-{l}mm, 0mm), ({l}mm, 0mm), ({h}mm, {up}mm), \
             (-{h}mm, {up}mm)]), 40mm, datum_z()), 1, 0, 0, 90deg), 0mm, 20mm, {from}mm)"
        );
        format!("intersect({wedge}, rotate({wedge}, 0, 0, 1, 90deg))")
    };
    let through = || square(3.4, -1.0, 12.0);
    let pit = |deep: f64| square(9.0, -deep, 1.0);
    let thread = || a(square(2.6, -18.0, 1.0));
    let clear = || a(round(3.4, -26.0, 1.0));
    let two = || vec![a(through()), b(through())];
    let with = |mut all: Vec<String>, more: String| {
        all.push(more);
        all
    };
    let open = |deep: f64| vec![clear(), b(square(3.4, -26.0, 1.0)), b(pit(deep))];
    let leaning = |x: f64, begins: f64| {
        // (As wide as the thread where it begins.)
        let wide = |z: f64| 2.0 * (1.53 - 0.04 * (begins - z));
        at(x, 0.0, &draft([wide(-20.0), wide(0.0)], -20.0, 0.0))
    };
    let cases = [
        (
            "a step",
            with(two(), b(square(3.5, 3.0, 5.0))),
            open(10.0),
            4.0,
        ),
        (
            "bars that cross",
            vec![a(through()), b(bars(2.2, -1.0, 5.0))],
            open(10.0),
            4.0,
        ),
        (
            "a hole that narrows",
            two(),
            vec![thread(), b(pit(7.0)), b(draft([1.8, 5.4], -19.0, -7.0))],
            4.0,
        ),
        (
            "with a draft",
            two(),
            vec![thread(), b(pit(7.0)), b(draft([2.5, 3.8], -17.0, -7.0))],
            4.0,
        ),
        (
            "out of line",
            two(),
            vec![
                thread(),
                b(pit(10.0)),
                at(-12.7, 0.0, &square(3.0, -18.0, 1.0)),
            ],
            4.0,
        ),
        (
            "grooves that cross",
            two(),
            vec![thread(), b(pit(7.0)), b(bars(2.0, -18.0, 1.0))],
            4.0,
        ),
        (
            "a lip",
            with(two(), a(round(6.2, 4.0, 12.0))),
            vec![
                a(round(2.5, -18.0, 1.0)),
                b(square(2.5, -1.0, 1.0)),
                b(round(8.0, -26.0, -0.6)),
            ],
            9.0,
        ),
        (
            "beside a narrow one",
            with(two(), at(0.0, 0.0, &through())),
            vec![
                a(round(2.5, -18.0, 1.0)),
                b(square(2.35, -22.0, 1.0)),
                b(pit(8.0)),
                square(2.5, -22.0, 1.0),
                square(8.0, -6.0, 1.0),
            ],
            4.0,
        ),
        (
            "leaning ones",
            with(two(), at(0.0, 0.0, &through())),
            vec![
                a(round(2.5, -18.0, 1.0)),
                leaning(-12.0, -3.3),
                leaning(0.0, -4.7),
            ],
            4.0,
        ),
    ];
    let next = std::sync::atomic::AtomicUsize::new(0);
    std::thread::scope(|s| {
        for _ in 0..4 {
            s.spawn(|| loop {
                let i = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                let Some((why, lid, base, thick)) = cases.get(i) else {
                    return;
                };
                let base = cut("plate(50mm, -25mm, 0mm)", base);
                let lid = cut(&format!("plate(50mm, 0mm, {thick}mm)"), lid);
                is(
                    &ordered(&held(&base, &lid, 8.0)),
                    OrderOutcome::Indeterminate,
                    why,
                );
            });
        }
    });
    // The tip is 4 mm deep. Of the first thread 1.5 mm are over it, of the other one 2.5.
    let relief = |from: f64, to: f64| square(8.0, from, to);
    let base = [
        a(square(2.5, -15.0, 1.0)),
        a(relief(-3.5, -1.0)),
        b(square(2.5, -15.0, 1.0)),
        b(relief(-1.0, 1.0)),
        b(relief(-2.5, -2.0)),
    ];
    let base = cut("plate(50mm, -25mm, 0mm)", &base);
    let order = ordered(&held(&base, &cut("plate(50mm, 0mm, 4mm)", &two()), 8.0));
    is(
        &order,
        OrderOutcome::Ordered,
        "two that are cut away in between",
    );
    let found = order.hardware[0].engaged;
    assert!((found - 1.5).abs() < 1e-4, "{found}, not 1.5");
}

// Value: protects=a groove whose thread is cut away over a piece shorter than the bolt is wide holds it all along,
// wherever that piece is; one whose gap is wider does not; fails_when=the stack's axis in the gap is a place of its own
// though the bolt holds right beside it, or a wide gap is passed over; why_new=the same gap beside the axis was ordered;
// seam=none; no_claim=gaps in a round hole
#[test]
fn a_short_gap_in_a_groove_leaves_it_one_place() {
    let slab = |x: f64, y: f64, from: f64| {
        let [left, front, high] = [-0.5 * x, -0.5 * y, 1.0 - from];
        format!("move(box({x}mm, {y}mm, {high}mm), {left}mm, {front}mm, {from}mm)")
    };
    let lid = cut("plate(60mm, 0mm, 4mm)", &[slot(40.0, 3.4, -1.0, 5.0)]);
    for (wide, x, outcome) in [
        (2.0, 0.0, OrderOutcome::Ordered),
        (2.0, 7.13, OrderOutcome::Ordered),
        (6.0, 0.0, OrderOutcome::Indeterminate),
        (6.0, 7.13, OrderOutcome::Indeterminate),
    ] {
        let gap = at(x, 0.0, &slab(wide, 12.0, -10.0));
        let base = cut("plate(60mm, -20mm, 0mm)", &[slab(50.0, 2.6, -16.0), gap]);
        let order = ordered(&held(&base, &lid, 8.0));
        is(&order, outcome, &format!("{wide} at {x}"));
    }
}

/// Asks for the outcome of each of these (what it is, its lid, its base, the length of its M3, and what the report says).
fn are(cases: &[(&str, String, String, f64, OrderOutcome, &str)]) {
    let next = std::sync::atomic::AtomicUsize::new(0);
    std::thread::scope(|s| {
        for _ in 0..4 {
            s.spawn(|| loop {
                let i = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                let Some((why, lid, base, long, outcome, says)) = cases.get(i) else {
                    return;
                };
                let order = ordered(&held(base, lid, *long));
                is(&order, *outcome, why);
                assert!(order.detail.contains(says), "{why}: {}", order.detail);
            });
        }
    });
}

// Value: protects=what is under the corner of a window, where the head falls through right beside it, is no place of the
// bolt, with a thread or without: neither does it make the holes that are the bolt's own stop counting, nor is a right
// design refused for it; fails_when=a hole there with a thread is one that counts (a bolt that ends inside the lid at both
// of its holes is ordered); why_new=the other windows have nothing under their corners; seam=none; no_claim=a hole under
// the middle of a window's side
#[test]
fn a_thread_under_the_corner_of_a_window_is_no_place() {
    let window = |thick: f64| {
        let own = [-22.0, 22.0].map(|x| at(x, 0.0, &round(3.4, -1.0, 11.0)));
        let opening = "move(box(20mm, 16mm, 12mm), -10mm, -8mm, -1mm)".to_string();
        let seat = "move(box(26mm, 22mm, 7mm), -13mm, -11mm, 4mm)".to_string();
        let all = [&own[..], &[opening, seat]].concat();
        cut(&format!("plate(60mm, 0mm, {thick}mm)"), &all)
    };
    let base = |own: [String; 2], corner: &[String]| {
        let own = [at(-22.0, 0.0, &own[0]), at(22.0, 0.0, &own[1])];
        let corner: Vec<String> = corner.iter().map(|c| at(8.3, 6.3, c)).collect();
        cut("plate(60mm, -20mm, 0mm)", &[&own[..], &corner].concat())
    };
    let (open, thread) = (|| round(3.4, -21.0, 1.0), || square(2.6, -18.0, 1.0));
    let pit = format!("fuse({}, {})", open(), square(9.0, -10.0, 1.0));
    let deep = [thread(), square(8.0, -10.0, 1.0)];
    let [no, not_known] = [OrderOutcome::Blocked, OrderOutcome::Indeterminate];
    are(&[
        (
            "inside the lid",
            window(10.0),
            base([open(), open()], &[thread()]),
            8.0,
            no,
            "does not reach",
        ),
        (
            "over a pit",
            window(4.0),
            base([pit, open()], &[thread()]),
            8.0,
            not_known,
            "",
        ),
        (
            "a deep one",
            window(4.0),
            base([thread(), thread()], &deep),
            8.0,
            OrderOutcome::Ordered,
            "",
        ),
    ]);
}

/// A square hole 2.5 mm wide at the height `top`, and wider from there down: 12.5 mm at 1.5 mm, and through a plate of
/// 25 mm. (The search for openings passes over walls that lean so far, and over what is under them.)
fn wider_below(top: f64) -> String {
    let wedge = format!(
        "move(rotate(extrude(polygon_profile([(-1.25mm, 0mm), (1.25mm, 0mm), (6.25mm, -1.5mm), \
         (-6.25mm, -1.5mm)]), 40mm, datum_z()), 1, 0, 0, 90deg), 0mm, 20mm, {top}mm)"
    );
    let flared = format!("intersect({wedge}, rotate({wedge}, 0, 0, 1, 90deg))");
    let mouth = square(2.5, top - 0.05, top + 0.05);
    format!(
        "fuse({flared}, {mouth}, {})",
        square(12.5, -26.0, top - 1.45)
    )
}

// Value: protects=a verdict about a bolt never comes from the holes alone that the search happened to find: one that is
// too short at each of those is refused only when it is shown that it holds nowhere else, and one that is long enough
// for the open recess it stands in is ordered only when no thread is under that, a little beside its middle;
// fails_when=the proof is asked for bolts that are long enough alone (OBSTRUCTED where it is not known), or asks for
// other threads only where one is known (ORDERED for a bolt that ends over its thread); why_new=a hole that gets wider
// so quickly is the one the search does not see; seam=none; no_claim=that the search will never see it
#[test]
fn a_hole_the_search_does_not_see_is_judged_too() {
    let lid = |x: &[f64]| {
        let holes: Vec<String> = x
            .iter()
            .map(|x| at(*x, 0.0, &square(3.4, -1.0, 5.0)))
            .collect();
        cut("plate(60mm, 0mm, 4mm)", &holes)
    };
    let base = |holes: &[String]| cut("plate(60mm, -25mm, 0mm)", holes);
    let short = [square(9.0, -7.0, 1.0), square(2.5, -18.0, 1.0)];
    let other = at(18.0, 0.0, &wider_below(0.0));
    let both = [&short[..], &[other]].concat();
    let recess = |off: f64| base(&[square(5.0, -8.0, 1.0), at(off, 0.0, &wider_below(-8.0))]);
    let [no, not_known] = [OrderOutcome::Blocked, OrderOutcome::Indeterminate];
    are(&[
        (
            "another holds",
            lid(&[0.0, 18.0]),
            base(&both),
            8.0,
            not_known,
            "and not at another",
        ),
        (
            "no other",
            lid(&[0.0, 18.0]),
            base(&short),
            8.0,
            no,
            "11 mm from where",
        ),
        (
            "under a recess",
            lid(&[0.0]),
            recess(0.3),
            8.0,
            not_known,
            "",
        ),
        (
            "no thread",
            lid(&[0.0]),
            base(&[square(5.0, -8.0, 1.0)]),
            8.0,
            OrderOutcome::Ordered,
            "",
        ),
    ]);
}

// Value: protects=two plates with clearance holes a little out of line, and a bolt that goes through both, are ordered:
// it stands in the middle of the lower hole, also where its tip is below that; fails_when=that middle is looked for at
// the height of the tip, where nothing of the plate is (INDETERMINATE for an everyday bolt with a nut); why_new=one such
// hole is measured where it is right, of two the other one is left to the proof; seam=none; no_claim=holes so far out of
// line that the bolt touches one
#[test]
fn a_bolt_through_two_plates_a_little_out_of_line_is_ordered() {
    let two = |x: f64, y: f64, hole: &str| [at(-x, y, hole), at(x, y, hole)];
    let hexagon = "move(extrude(regular_profile(6, 3.2mm), 10mm, datum_z()), 0mm, 0mm, -5mm)";
    let case = |why, thick: f64, hole: &str, other: &str, off: [f64; 2]| {
        let lid = cut("plate(80mm, 0mm, 2.5mm)", &two(25.0, 0.0, hole));
        let base = cut(
            &format!("plate(80mm, -{thick}mm, 0mm)"),
            &two(25.0 + off[0], off[1], other),
        );
        (why, lid, base, 8.0, OrderOutcome::Ordered, "")
    };
    let (small, wide, bore) = (
        &square(3.2, -7.0, 5.0),
        &square(3.4, -7.0, 5.0),
        &round(3.4, -7.0, 5.0),
    );
    are(&[
        case("in line", 1.5, small, small, [0.0, 0.0]),
        case("0.2 of pitch", 1.5, small, small, [0.1, 0.0]),
        case("both to one side", 1.5, small, small, [0.0, 0.1]),
        case("0.4 of pitch", 1.5, wide, wide, [0.2, 0.0]),
        case("hexagons", 1.5, hexagon, hexagon, [0.1, 0.0]),
        case("round over square", 1.5, bore, wide, [0.2, 0.0]),
        case("a thick plate", 6.0, small, small, [0.1, 0.0]),
    ]);
}
