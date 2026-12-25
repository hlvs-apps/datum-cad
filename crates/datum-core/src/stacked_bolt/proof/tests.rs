use super::*;
use crate::bearing::Washer;
use std::collections::BTreeSet;

/// A box between two corners.
type Block = [[f64; 3]; 2];

fn block(at: [f64; 2], wide: [f64; 2], [low, high]: [f64; 2]) -> Block {
    let end = |k: usize, side: f64| at[k] + side * 0.5 * wide[k];
    [
        [end(0, -1.0), end(1, -1.0), low],
        [end(0, 1.0), end(1, 1.0), high],
    ]
}

fn square(at: [f64; 2], wide: f64, heights: [f64; 2]) -> Block {
    block(at, [wide; 2], heights)
}

/// What is left of a block when others are taken away, in triangles.
fn part(whole: Block, cuts: &[Block]) -> Part {
    let planes = [0, 1, 2].map(|k| {
        let all = cuts.iter().chain([&whole]).flat_map(|b| [b[0][k], b[1][k]]);
        let mut all: Vec<f64> = all
            .filter(|x| (whole[0][k]..=whole[1][k]).contains(x))
            .collect();
        all.sort_by(f64::total_cmp);
        all.dedup();
        all
    });
    let is_there = |cell: [i64; 3]| {
        let mut middle = [0.0; 3];
        for k in 0..3 {
            let Some(low) = usize::try_from(cell[k]).ok().and_then(|i| planes[k].get(i)) else {
                return false;
            };
            let Some(high) = planes[k].get(cell[k] as usize + 1) else {
                return false;
            };
            middle[k] = 0.5 * (low + high);
        }
        let inside = |b: &Block| (0..3).all(|k| b[0][k] < middle[k] && middle[k] < b[1][k]);
        !cuts.iter().any(inside)
    };
    let mut walls = Vec::new();
    let cells = |k: usize| 0..planes[k].len() as i64 - 1;
    for x in cells(0) {
        for y in cells(1) {
            for z in cells(2).filter(|z| is_there([x, y, *z])) {
                for k in 0..3 {
                    for side in [0, 1] {
                        let mut beside = [x, y, z];
                        beside[k] += 2 * side - 1;
                        if is_there(beside) {
                            continue;
                        }
                        let corner = |i: i64, j: i64| {
                            let mut c = [x, y, z];
                            c[k] += side;
                            c[(k + 1) % 3] += i;
                            c[(k + 2) % 3] += j;
                            [0, 1, 2].map(|k| planes[k][c[k] as usize])
                        };
                        let [a, b, c, d] = [corner(0, 0), corner(1, 0), corner(1, 1), corner(0, 1)];
                        let both = match side {
                            1 => [[a, b, c], [a, c, d]],
                            _ => [[a, c, b], [a, d, c]],
                        };
                        walls.extend(both.map(Wall::exact));
                    }
                }
            }
        }
    }
    Part::from(walls, [false; 2])
}

/// An M3 so long.
fn bolt(length: f64) -> Shank {
    let ring = Footprint {
        inner: 3.0,
        outer: 5.5,
    };
    Shank {
        length,
        nominal: 3.0,
        pitch: 0.5,
        head: 5.5,
        bears: 5.5,
        washer: 0.0,
        seats: Washer {
            ring,
            thick: 0.0,
            head: Some(ring),
            head_height: 3.0,
            length: Some(length),
        },
    }
}

const LID: [f64; 2] = [0.0, 4.0];
const BASE: [f64; 2] = [-20.0, 0.0];

/// Of an M3x8 between a lid with these openings and a base with those, held at the places that are known.
fn proof(lid: &[Block], base: &[Block], threaded: bool, held: &[[f64; 2]]) -> Proof {
    let whole = |heights| block([0.0; 2], [60.0, 30.0], heights);
    let parts = [part(whole(LID), lid), part(whole(BASE), base)];
    let there = [[-30.0, -15.0], [30.0, 15.0]];
    let goal = Goal {
        threaded,
        short: false,
    };
    let mut proof = Proof::new(Some(vec![(parts, [0, 1])]), there, (bolt(8.0), goal));
    (held.iter()).for_each(|at| proof.takes_note(*at, threaded, true));
    proof
}

/// Where the first point is that has to be measured. `None`: there is none, no place was missed.
fn missed(mut proof: Proof) -> Option<[f64; 2]> {
    match proof.next() {
        Step::Proven => None,
        Step::Measure(at, _) => Some(at),
        Step::Open(why) => panic!("{why}"),
    }
}

const A: [f64; 2] = [15.0, 0.0];
const B: [f64; 2] = [-15.0, 0.0];
const THROUGH: [f64; 2] = [-1.0, 5.0];

// Value: protects=a place the search missed is never left out: the proof is told of the right hole alone and asks for
// the other one, whatever that is like (a step in the lid's wall, two bars that cross, a thread in a lip, a hole out of
// line, in the floor of a pit), and of a right design it is done without a word; fails_when=a square of the plane is
// taken for done though the bolt may stand in it and fall short, or a plain hole is not; why_new=a search that says of
// itself that it is complete was wrong four times; seam=what the search found is handed in here; no_claim=what the
// kernel says of the points
#[test]
fn a_place_the_search_missed_is_found() {
    let hole = |at, wide| square(at, wide, THROUGH);
    let lid = [hole(A, 3.4), hole(B, 3.4)];
    let thread = |at, from| square(at, 2.6, [-18.0, from]);
    let pit = |deep: f64| block(B, [10.0, 16.0], [-deep, 1.0]);
    let right = [thread(A, 1.0), thread(B, 1.0)];
    assert_eq!(missed(proof(&lid, &right, true, &[A])), None);
    assert_eq!(missed(proof(&lid, &right, true, &[])), None);
    assert_eq!(
        missed(proof(&lid, &[right[0], right[1], pit(3.9)], true, &[A])),
        None
    );
    let bars = |wide: f64, heights| [[wide, 8.0], [8.0, wide]].map(|w| block(B, w, heights));
    let [one, other] = bars(2.2, THROUGH);
    let [low, across] = bars(2.0, [-18.0, 1.0]);
    let clear = square(A, 3.4, [-21.0, 1.0]);
    let open = [clear, square(B, 3.4, [-21.0, 1.0]), pit(10.0)];
    let thread_in_pit = [right[0], right[1], pit(7.0)];
    let step = square(B, 3.5, [3.0, 5.0]);
    let lip = [
        right[0],
        pit(5.0),
        square(B, 2.5, [-5.9, 0.0]),
        square(B, 8.0, [-21.0, -5.9]),
    ];
    let beside = square([-15.7, 0.0], 3.0, [-18.0, 1.0]);
    let cases: [(&str, &[Block], &[Block], bool); 7] = [
        ("a pit", &lid, &thread_in_pit, true),
        ("a step", &[lid[0], lid[1], step], &open, false),
        ("bars that cross", &[lid[0], one, other], &open, false),
        (
            "grooves that cross",
            &lid,
            &[right[0], low, across, pit(7.0)],
            true,
        ),
        ("a lip", &lid, &lip, true),
        ("out of line", &lid, &[right[0], beside, pit(10.0)], true),
        (
            "a hair too deep",
            &lid,
            &[right[0], right[1], pit(4.005)],
            true,
        ),
    ];
    for (why, lid, base, threaded) in cases {
        let at = missed(proof(lid, base, threaded, &[A]));
        let near = |at: [f64; 2]| (at[0] - B[0]).hypot(at[1] - B[1]) < 1.6;
        assert!(at.is_some_and(near), "{why}: {at:?}");
    }
}

/// As [`proof`], of a base that is `a_mesh`, or not.
fn of_facets(lid: &[Block], base: &[Block], goal: Goal, a_mesh: bool) -> Proof {
    let whole = |heights| block([0.0; 2], [60.0, 30.0], heights);
    let mut parts = [part(whole(LID), lid), part(whole(BASE), base)];
    (parts[1].is_mesh, parts[1].has_a_mesh) = (a_mesh, a_mesh);
    let there = [[-30.0, -15.0], [30.0, 15.0]];
    Proof::new(Some(vec![(parts, [0, 1])]), there, (bolt(8.0), goal))
}

// Value: protects=a hole of a mesh that is a little too narrow for the bolt, but would let it in if it were a round one of
// few facets, is one for the proof, too, whatever the search said of it, and whether another place has a thread or none;
// fails_when=only the search knows of such holes (a limit of that hides them, and a bolt that ends over one is ordered);
// why_new=a design whose search ends at its limit takes the kernel minutes; seam=what the search found is handed in here;
// no_claim=round holes of few facets that are as wide as the core
#[test]
fn a_narrow_hole_of_a_mesh_may_be_a_round_one() {
    let lid = [square(A, 3.4, THROUGH), square(B, 3.4, THROUGH)];
    let pilot = |wide| square(B, wide, [-18.0, 1.0]);
    let pit = block(B, [10.0, 16.0], [-7.0, 1.0]);
    let thread = square(A, 2.6, [-18.0, 1.0]);
    let open = square(A, 3.4, [-21.0, 1.0]);
    for (own, threaded) in [(thread, true), (open, false)] {
        let goal = Goal {
            threaded,
            short: false,
        };
        let asks = |base: &[Block], a_mesh: bool| {
            let mut proof = of_facets(&lid, base, goal, a_mesh);
            proof.takes_note(A, threaded, true);
            // (The kernel finds nothing there.)
            loop {
                match proof.next() {
                    Step::Proven => return false,
                    Step::Open(_) => return true,
                    Step::Measure(..) => {}
                }
            }
        };
        assert!(asks(&[own, pilot(2.2), pit], true), "in a pit, {threaded}");
        // (Of a solid it is as narrow as it looks, one much narrower is none, and in one at the top it is long enough.)
        if threaded {
            assert!(!asks(&[own, pilot(2.2), pit], false));
            assert!(!asks(&[own, pilot(2.0), pit], true));
        }
        assert!(!asks(&[own, pilot(2.2)], true), "at the top, {threaded}");
    }
}

// Value: protects=a hole of very many facets, each of which begins at a height of its own, costs what is there at each
// height and not all of them again at every one, and a part that is too much ends the proof as not known; fails_when=the
// time grows with the square of the facets (minutes for an STL of a threaded hole) or the limit is asked for between
// squares alone; why_new=a time says nothing on a busy machine, what was looked at does; seam=the hole is made here;
// no_claim=how long the kernel takes for such a part
#[test]
fn a_hole_of_many_facets_costs_what_is_at_each_height() {
    // Rings of facets, whose corners are all at heights of their own.
    let looked = |rings: usize| {
        const ROUND: usize = 40;
        let corner = |ring: usize, k: usize| {
            let turn = TAU * k as f64 / ROUND as f64;
            let off = if ring.is_multiple_of(rings) {
                0.0
            } else {
                (k % ROUND) as f64 / ROUND as f64
            };
            let z = -18.0 * (ring as f64 + 0.9 * off) / rings as f64;
            [A[0] + 1.25 * turn.cos(), A[1] + 1.25 * turn.sin(), z]
        };
        let mut base = part(block([0.0; 2], [60.0, 30.0], BASE), &[]);
        for (ring, k) in (0..rings).flat_map(|ring| (0..ROUND).map(move |k| (ring, k))) {
            let [a, b, c, d] = [(ring, k), (ring, k + 1), (ring + 1, k + 1), (ring + 1, k)]
                .map(|(ring, k)| corner(ring, k));
            base.walls.extend([[a, b, c], [a, c, d]].map(Wall::exact));
        }
        // (Its top is open there, for all that this is about.)
        base.walls.retain(|w| !(w.t.iter().all(|p| p[2] == 0.0)));
        let lid = part(
            block([0.0; 2], [60.0, 30.0], LID),
            &[square(A, 3.4, THROUGH)],
        );
        let there = [[-30.0, -15.0], [30.0, 15.0]];
        let goal = Goal {
            threaded: true,
            short: false,
        };
        let mut proof = Proof::new(Some(vec![([lid, base], [0, 1])]), there, (bolt(8.0), goal));
        assert!(matches!(proof.next(), Step::Proven), "{rings}");
        proof.looked.get()
    };
    let [few, many] = [10, 80].map(looked);
    assert!(many < 12 * few, "{few}, {many}");

    let mut proof = proof(
        &[square(A, 3.4, THROUGH)],
        &[square(A, 2.6, [-18.0, 1.0])],
        true,
        &[],
    );
    proof.looked.set(MAX_LOOKED);
    assert!(matches!(proof.next(), Step::Open(LIMIT)));
}

/// What it is, the openings of the lid and of the base, whether one has a thread, and where the bolt holds.
type Case<'a> = (&'a str, &'a [Block], &'a [Block], bool, &'a [[f64; 2]]);

// Value: protects=openings that hold no bolt, and holes that are merely open where there is a thread, are told from
// places: a window the head falls through, also in its corners, a slot over a pocket, holes a hair wider than the
// thread, a gap across a groove; fails_when=a right design is never proven (INDETERMINATE for plain machines);
// why_new=the proof has to end for these; seam=none; no_claim=how long it takes
#[test]
fn what_is_no_place_is_proven_to_be_none() {
    let clear = |at, wide| square(at, wide, [-21.0, 1.0]);
    let window = square(B, 12.0, THROUGH);
    let pocket = block(B, [20.0, 20.0], [-15.0, 1.0]);
    let slot = block(B, [16.0, 3.4], THROUGH);
    let hole = |at, wide| square(at, wide, THROUGH);
    let thread = square(A, 2.6, [-18.0, 1.0]);
    let deep = square(B, 8.0, [-12.0, 1.0]);
    let groove = block([0.0; 2], [50.0, 2.6], [-16.0, 1.0]);
    let gap = |x: f64| block([x, 0.0], [2.0, 12.0], [-10.0, 1.0]);
    let along = block([0.0; 2], [40.0, 3.4], THROUGH);
    let cases: [Case; 7] = [
        (
            "a window",
            &[hole(A, 3.4), window],
            &[clear(A, 3.4), pocket],
            false,
            &[A],
        ),
        (
            "a slot",
            &[hole(A, 3.4), slot],
            &[thread, pocket],
            true,
            &[A],
        ),
        (
            "3.08",
            &[hole(A, 3.4), hole(B, 3.4)],
            &[thread, clear(B, 3.08), deep],
            true,
            &[A],
        ),
        (
            "no pocket",
            &[hole(A, 3.4), slot],
            &[clear(A, 3.4)],
            false,
            &[A],
        ),
        ("a groove", &[along], &[groove], true, &[]),
        ("a gap", &[along], &[groove, gap(0.0)], true, &[]),
        ("a gap elsewhere", &[along], &[groove, gap(7.13)], true, &[]),
    ];
    for (why, lid, base, threaded, held) in cases {
        let at = missed(proof(lid, base, threaded, held));
        assert_eq!(at, None, "{why}");
    }
}

// Value: protects=what one look at the middle says for all points within `h`: whatever any of them sees of the walls
// within the radius is in what they may see, and each sees all of what they must; fails_when=a bound is a little too
// narrow or too wide (a place is passed over once in a thousand designs); why_new=whole designs hardly ever meet the
// edge of a bound; seam=the walls are lines at one height; no_claim=walls that lean
#[test]
fn what_may_and_must_be_seen_bounds_what_is_seen() {
    let mut state = 0x0dd_ba11_5eed_u64;
    let mut random = move |low: f64, high: f64| {
        state ^= state << 13;
        state ^= state >> 7;
        state ^= state << 17;
        low + (high - low) * (state >> 11) as f64 / (1_u64 << 53) as f64
    };
    let r = 1.53;
    let mut met = [0; 2];
    for case in 0..400 {
        let h = [0.02, 0.1, 0.4][case % 3];
        // A wall that goes on round the point, or a few that do not touch.
        let (mut turn, mut walls) = (random(0.0, TAU), Vec::new());
        let mut corner = |by: f64| {
            turn += random(0.1, by);
            let far = random(1.0, 1.8);
            [far * turn.cos(), far * turn.sin()]
        };
        let mut from = corner(1.0);
        for k in 0..2 + case % 6 {
            let to = corner(1.2);
            walls.push([from, to]);
            from = if case % 2 == 0 || k == 3 {
                corner(0.4)
            } else {
                to
            };
        }
        let may: Vec<Turn> = walls.iter().filter_map(|w| may_see(w, h, r)).collect();
        let must = must_see(walls.iter().copied(), h, r);
        let is_in = |turns: &[Turn], at: f64, by: f64| {
            let from = |t: &Turn| (at - t[0]).rem_euclid(TAU);
            turns
                .iter()
                .any(|t| from(t) >= by && from(t) <= t[1] - t[0] - by)
        };
        for _ in 0..60 {
            let (by, to, at) = (
                h * random(0.0, 1.0).sqrt(),
                random(0.0, TAU),
                random(0.0, TAU),
            );
            let p = [by * to.cos(), by * to.sin()];
            let d = [at.cos(), at.sin()];
            let far = walls.iter().filter_map(|w| {
                let [a, b] = w.map(|q| [q[0] - p[0], q[1] - p[1]]);
                let side = |q: [f64; 2]| d[0] * q[1] - d[1] * q[0];
                let share = side(a) / (side(a) - side(b));
                let q = [0, 1].map(|k| a[k] + share * (b[k] - a[k]));
                ((0.0..=1.0).contains(&share) && dot(q, d) > 0.0).then_some(dot(q, d))
            });
            let sees = far.fold(f64::INFINITY, f64::min) <= r;
            let what = || format!("{case}: from {p:?} to {at}, {h}: {walls:?}");
            assert!(
                !sees || is_in(&may, at, -1e-6),
                "not in what may be: {}",
                what()
            );
            assert!(sees || !is_in(&must, at, 1e-6), "not seen: {}", what());
            met[0] += usize::from(!is_in(&may, at, 0.0));
            met[1] += usize::from(is_in(&must, at, 0.0));
        }
    }
    assert!(met.iter().all(|n| *n > 1000), "{met:?}");
}

/// A block less others, asked point by point.
struct Exact {
    whole: Block,
    cuts: Vec<Block>,
}

const TURNS: usize = 120;

/// What a bolt has at a point, for sure and maybe: a few hundredths to either side.
#[derive(Clone, Copy, Default)]
struct At {
    stands: [bool; 2],
    threaded: [bool; 2],
    holds: [bool; 2],
    open: [bool; 2],
    /// How far the upper part is from there.
    room: f64,
}

impl Exact {
    /// The middles of its layers, the highest first, and how high each ends.
    fn layers(&self) -> Vec<[f64; 2]> {
        let mut z: Vec<f64> = self.cuts.iter().flat_map(|b| [b[0][2], b[1][2]]).collect();
        z.extend([self.whole[0][2], self.whole[1][2]]);
        z.retain(|z| (self.whole[0][2]..=self.whole[1][2]).contains(z));
        z.sort_by(f64::total_cmp);
        z.dedup();
        let layers = z.windows(2).rev().map(|w| [0.5 * (w[0] + w[1]), w[1]]);
        layers.collect()
    }

    /// How far from `p` the first material is at the height `z` in each direction, from `start` on.
    fn first(&self, p: [f64; 2], z: f64, start: f64) -> Vec<f64> {
        let here = self.cuts.iter().filter(|b| b[0][2] < z && z < b[1][2]);
        let here: Vec<&Block> = here.collect();
        let end = |b: &Block, d: [f64; 2]| {
            let far = |k: usize| match d[k] {
                x if x > 0.0 => (b[1][k] - p[k]) / x,
                x if x < 0.0 => (b[0][k] - p[k]) / x,
                _ => f64::INFINITY,
            };
            far(0).min(far(1))
        };
        let each = (0..TURNS).map(|i| {
            let (sin, cos) = ((i as f64 + 0.37) * TAU / TURNS as f64).sin_cos();
            let mut far = start;
            loop {
                let q = [p[0] + (far + 1e-7) * cos, p[1] + (far + 1e-7) * sin];
                let inside = |b: &Block| (0..2).all(|k| b[0][k] < q[k] && q[k] < b[1][k]);
                if !inside(&self.whole) {
                    return f64::INFINITY;
                }
                let ends = here.iter().filter(|b| inside(b));
                match ends.map(|b| end(b, [cos, sin])).reduce(f64::max) {
                    Some(on) => far = on,
                    None => return far,
                }
            }
        });
        each.collect()
    }
}

/// The widest gap of what is within `r`, and the two widest together (degrees).
fn open(first: &[f64], r: f64) -> [f64; 2] {
    let each = first.iter().enumerate().filter(|(_, far)| **far <= r);
    let step = TAU / TURNS as f64;
    let turns = each.map(|(i, _)| [i as f64 * step, (i as f64 + 1.0) * step]);
    gaps(turns.collect()).map(f64::to_degrees)
}

/// The rules of the guide at one point: a lid over a base, an M3 so long.
fn asked(lid: &Exact, base: &Exact, p: [f64; 2], length: f64) -> At {
    let (core, thread, head) = (1.1675, 1.53, 2.75);
    let near = |first: &[f64]| first.iter().copied().fold(f64::INFINITY, f64::min);
    // (Both ways: `by` less than nothing makes it surer.)
    let both = |by: [f64; 2], is: &dyn Fn(f64) -> bool| by.map(is);
    let mut at = At {
        room: f64::INFINITY,
        ..At::default()
    };
    let mut seats = [None; 2];
    let mut bears = [false; 2];
    for [z, top] in lid.layers() {
        let first = lid.first(p, z, 0.0);
        at.room = at.room.min(near(&first));
        let on = both([-0.03, 0.03], &|by| {
            open(&first, head + by)[0] < 180.0 + 100.0 * by
        });
        let ring = both([-0.03, 0.03], &|by| {
            let first = lid.first(p, z, 1.5 - by);
            first.iter().any(|far| *far < head + by)
        });
        for k in 0..2 {
            bears[k] |= on[k];
            seats[k] = seats[k].or(ring[k].then_some(top));
        }
    }
    at.stands = [
        bears[0] && at.room > core + 0.03,
        bears[1] && at.room > core - 0.03,
    ];
    if !at.stands[1] {
        return at;
    }
    let top = lid.whole[1][2];
    let high = seats[1].unwrap_or(top);
    let low = seats[0].unwrap_or(high).min(high);
    let mut from = [None; 2];
    let mut floor: [Option<f64>; 2] = [None; 2];
    let mut blocked = [false; 2];
    let mut wide = [false; 2];
    let mut in_it = [false; 2];
    for [z, top] in base.layers() {
        let first = base.first(p, z, 0.0);
        let top = top.min(low);
        let [sure, maybe] = [open(&first, thread - 0.02), open(&first, thread + 0.02)];
        let round = [
            sure[0] < 177.0 && sure[1] < 264.0,
            maybe[0] < 183.0 && maybe[1] < 276.0,
        ];
        let two = [sure[0] < 177.0, maybe[0] < 183.0];
        let free = [near(&first) > core + 0.03, near(&first) > core - 0.03];
        let of_head = [open(&first, head - 0.03), open(&first, head + 0.03)];
        let of_head = [
            of_head[0][0] < 177.0 && of_head[0][1] < 264.0,
            of_head[1][0] < 183.0,
        ];
        let over = [top > high - length + 1e-3, top > low - length + 1e-5];
        for k in 0..2 {
            // (A floor that may be there makes a thread less sure.)
            if round[k] && free[k] && floor[1 - k].is_none() && from[k].is_none() {
                from[k] = Some(top);
            }
            in_it[k] |= round[k] && over[k];
            wide[k] |= of_head[k] && over[k];
            blocked[k] |= !free[1 - k] && over[k];
            if two[k] && !free[1 - k] && floor[k].is_none() {
                floor[k] = Some(top);
            }
        }
    }
    let deep = |from: Option<f64>, floor: Option<f64>| {
        from.map_or(f64::NEG_INFINITY, |z| {
            z - floor.unwrap_or(f64::NEG_INFINITY)
        })
    };
    at.threaded = [
        deep(from[0], floor[1]) > 0.78,
        deep(from[1], floor[0]) > 0.72,
    ];
    let hole = |floor: Option<f64>| base.whole[1][2] - floor.unwrap_or(f64::NEG_INFINITY);
    let inside =
        |by: f64| (0..2).all(|k| base.whole[0][k] - by < p[k] && p[k] < base.whole[1][k] + by);
    at.open = [
        hole(floor[1]) > 0.78 && !blocked[1] && inside(-0.1),
        hole(floor[0]) > 0.72 && inside(0.1),
    ];
    at.holds = match at.threaded[1] {
        true => in_it,
        false => [wide[0] && !blocked[1], wide[1] || in_it[1]],
    };
    at
}

/// A design at random: a plain right hole or none, and one or two openings of the lid over whatever the base has there.
fn random_design(random: &mut impl FnMut(usize) -> usize) -> ([Vec<Block>; 2], f64) {
    let mut lid = Vec::new();
    let mut base = Vec::new();
    let length = [8.0, 10.0, 12.0][random(3)];
    let mut of = |all: &[f64]| all[random(all.len())];
    let sites = [[15.0, 0.0], [-15.0, 0.0], [0.0, 1.0]];
    let many = of(&[1.0, 2.0, 2.0, 3.0]) as usize;
    for (k, &at) in sites.iter().take(many).enumerate() {
        if k == 0 && of(&[0.0, 1.0, 1.0]) > 0.0 {
            lid.push(square(at, 3.4, THROUGH));
            base.push(square(at, of(&[2.5, 2.5, 3.4]), [-19.0, 1.0]));
            continue;
        }
        let wide = of(&[3.4, 3.4, 3.4, 3.0, 2.6, 2.4]);
        let long = of(&[3.4, 5.0, 8.0]);
        let bar = of(&[2.0, 2.2, 2.5]);
        match of(&[0.0, 0.0, 1.0, 2.0, 3.0]) as usize {
            0 => lid.push(square(at, wide, THROUGH)),
            1 => lid.push(block(at, [long, wide], THROUGH)),
            2 => lid.extend([
                block(at, [bar, 8.0], THROUGH),
                block(at, [8.0, bar], THROUGH),
            ]),
            _ => lid.push(block(
                at,
                [of(&[4.0, 5.0, 5.6, 8.0]), of(&[5.0, 9.0])],
                THROUGH,
            )),
        }
        if of(&[0.0, 1.0]) > 0.0 {
            let more = of(&[0.05, 0.1, 0.3, 2.8]);
            lid.push(square(at, wide + more, [of(&[2.0, 3.0]), 5.0]));
        }
        let off = [of(&[0.0, 0.0, 0.3, 0.7, 1.5]), of(&[0.0, 0.0, 0.4])];
        let to = [at[0] + off[0], at[1] + off[1]];
        let pit = of(&[0.0, 0.0, 0.0, 3.0, 5.0, 7.9, 8.1, 11.0]);
        let low = -pit - of(&[0.6, 3.0, 6.0]);
        if pit > 0.0 {
            base.push(block(to, [of(&[7.0, 10.0]), of(&[7.0, 14.0])], [-pit, 1.0]));
        }
        let hole = of(&[2.4, 2.5, 2.6, 3.0]);
        match of(&[0.0, 0.0, 1.0, 2.0, 3.0, 4.0, 5.0]) as usize {
            0 => base.push(square(to, hole, [low, 1.0])),
            1 => base.push(block(to, [9.0, hole], [low, 1.0])),
            2 => base.extend([
                block(to, [bar, 9.0], [low, 1.0]),
                block(to, [9.0, bar], [low, 1.0]),
            ]),
            3 => {
                // (Its thread is cut away in between, or only in a lip.)
                base.push(square(to, 2.5, [-19.0, 1.0]));
                let from = -pit - of(&[0.6, 0.9, 2.0]);
                base.push(square(to, 8.0, [from - of(&[1.0, 4.0, 30.0]), from]));
            }
            4 => base.push(square(to, of(&[3.4, 4.5, 9.0]), [-21.0, 1.0])),
            _ => {}
        }
    }
    ([lid, base], length)
}

// Value: protects=against the rules of the guide asked at every tenth of a millimetre of random parts (steps, bars that
// cross, pits, lips, threads cut away in between, holes out of line): where a bolt surely does not hold, and at no point
// within half its width either, the proof never ends with "proven", whatever it was told and measured on its way;
// fails_when=a bound that speaks for a whole square is wrong; why_new=the cases above are those that were thought of;
// seam=the points stand in for the kernel; no_claim=walls that are round or lean, which the kernel's own tests have
#[test]
fn a_grid_of_points_finds_nothing_that_was_proven() {
    let mut state = 0x51ab_70b0_17e5_u64;
    let mut random = move |n: usize| {
        state ^= state << 13;
        state ^= state >> 7;
        state ^= state << 17;
        (state >> 20) as usize % n
    };
    let (mut met, mut short) = ([0; 4], [0; 4]);
    for case in 0..DESIGNS {
        let ([lid, base], length) = random_design(&mut random);
        let heights = |[low, high]: [f64; 2]| block([0.0; 2], [60.0, 30.0], [low, high]);
        let wholes = [heights(LID), heights(BASE)];
        let exact = [(wholes[0], &lid), (wholes[1], &base)].map(|(whole, cuts)| Exact {
            whole,
            cuts: cuts.clone(),
        });
        let mut net: BTreeSet<[i32; 2]> = BTreeSet::new();
        for cut in &lid {
            let [x, y] =
                [0, 1].map(|k| (cut[0][k] / GRID) as i32 - 1..(cut[1][k] / GRID) as i32 + 1);
            net.extend(x.flat_map(|i| y.clone().map(move |j| [i, j])));
        }
        let points = net
            .into_iter()
            .map(|n| n.map(|n| GRID * (f64::from(n) + 0.31)));
        let points = points.map(|p| (p, asked(&exact[0], &exact[1], p, length)));
        let points: Vec<([f64; 2], At)> = points
            .filter(|(_, at)| at.stands[1] || at.room > 2.7)
            .collect();
        let near = |a: [f64; 2], b: [f64; 2], by: f64| (a[0] - b[0]).hypot(a[1] - b[1]) < by;
        let falls = |p: [f64; 2], room: f64, by: f64| {
            points
                .iter()
                .any(|(q, at)| at.room > room && near(p, *q, by))
        };
        let sure = points.iter().any(|(_, at)| at.stands[0] && at.threaded[0]);
        let maybe = points.iter().any(|(_, at)| at.stands[1] && at.threaded[1]);
        if sure != maybe {
            continue;
        }
        let counts =
            |at: &At, k: usize| at.stands[k] && if sure { at.threaded[k] } else { at.open[k] };
        let one = |p: [f64; 2], k: usize, by: f64| {
            points
                .iter()
                .any(|(q, at)| counts(at, k) && at.holds[k] && near(p, *q, by))
        };
        let bad = points.iter().find(|(p, at)| {
            counts(at, 0) && !at.holds[1] && !falls(*p, 2.70, 2.68) && !one(*p, 1, 1.6)
        });
        let right = points.iter().all(|(p, at)| {
            !counts(at, 1) || at.holds[0] || falls(*p, 2.78, 2.40) || one(*p, 0, 1.4)
        });
        let there = [[-30.0, -15.0], [30.0, 15.0]];
        let mut asked_for = 0;
        // Whether it is shown that the bolt is long enough wherever it can be, or too `short`.
        let mut shown = |short: bool| {
            let parts =
                [(wholes[0], &lid), (wholes[1], &base)].map(|(whole, cuts)| part(whole, cuts));
            let goal = Goal {
                threaded: sure,
                short,
            };
            let mut proof = Proof::new(Some(vec![(parts, [0, 1])]), there, (bolt(length), goal));
            loop {
                match proof.next() {
                    Step::Proven => return true,
                    Step::Open(_) => return false,
                    Step::Measure(p, _) => {
                        asked_for += 1;
                        let at = asked(&exact[0], &exact[1], p, length);
                        if !counts(&at, 0) || !proof.asks_for(sure) {
                            continue;
                        }
                        if at.holds[0] || !at.holds[1] {
                            if at.holds[0] == short {
                                return false;
                            }
                            proof.takes_note(p, sure, !short);
                        }
                    }
                }
            }
        };
        let proven = shown(false);
        let holds = points
            .iter()
            .find(|(p, at)| counts(at, 0) && at.holds[0] && !falls(*p, 2.70, 2.68));
        let nowhere = points
            .iter()
            .all(|(p, at)| !counts(at, 1) || !at.holds[1] || falls(*p, 2.78, 2.40));
        let too_short = shown(true);
        if let Some((p, _)) = holds {
            assert!(
                !too_short,
                "{case}: too short everywhere, but not at {p:?}: M3x{length}, {lid:?}, {base:?}"
            );
        }
        short[match (holds, nowhere, too_short) {
            (Some(_), _, _) => 0,
            (_, true, true) => 1,
            (_, true, false) => 2,
            _ => 3,
        }] += 1;
        if let Some((p, _)) = bad {
            assert!(
                !proven,
                "{case}: proven, but not at {p:?}: M3x{length}, {lid:?}, {base:?}"
            );
        }
        met[match (bad, right, proven) {
            (Some(_), _, _) => 0,
            (_, true, true) => 1,
            (_, true, false) => 2,
            _ => 3,
        }] += 1;
        if right && !proven && bad.is_none() {
            println!("{case}: not proven ({asked_for}): M3x{length}, {lid:?}, {base:?}");
        }
    }
    println!("does not hold, proven, right but not proven, too close to say: {met:?}");
    println!("holds somewhere, shown to be too short, too short but not shown, too close to say: {short:?}");
    // (Some places are smaller than the grid is fine: there the proof is right to refuse.)
    let few = met[2] * 4 < DESIGNS;
    assert!(
        met[0] > DESIGNS / 10 && met[1] > DESIGNS / 4 && few,
        "{met:?}"
    );
}

const DESIGNS: usize = 30;
const GRID: f64 = 0.17;
