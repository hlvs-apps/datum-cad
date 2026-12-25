//! A bolt WITHOUT a place of its own: one of its interfaces has no locator, so nothing says where its
//! hole is. It is drawn on the stack's `+Z` axis.
//!
//! What the two parts have is asked instead ([`places`]): every line along `+Z` on which the upper one
//! lets the shank through and carries the head or its washer, and the lower one has a hole. One with a hole of the
//! thread's width comes before one that is merely open (a cable's bore, a shaft's). Where that leaves
//! the axis alone, the bolt is there, and its head sits where the part under it carries it
//! ([`head_over`]): the one place its length, its tool and its drawing are all read from.

mod cells;
mod look;
mod openings;
mod proof;
mod seen;

use crate::assembly::{AssemblyGraph, SolveResult, Transform};
use crate::assembly_collision::member_box;
use crate::bearing::{
    along, bearing_face, bears, in_triangles, lies, round, widest_gap, Footprint, Lies, Stretch,
    Washer, CHORD_MM,
};
use crate::geom::display::{FaceSurface, PlacedMesh};
use crate::geom::{BBox, GeometryBackend, GeometryError, GeometryResult, Handle};
use crate::ir::{Connector, Design};
use crate::mechanism::place;
use cells::{near, near_each};
pub(crate) use openings::Points;
use openings::{End, OnTheAxis, Sought};
use proof::falls_beside;
pub(crate) use proof::{Goal, Proof, Step};

/// How much wider (mm) than the bolt the footprint of its thread is: a hole drilled to the
/// bolt's very diameter is one too.
const PLAY_MM: f64 = 0.06;

/// How many lines that the upper part leaves open are measured in round holes, in other openings over a thread,
/// and in any openings. Of more some stay unknown.
const MAX_PLACES: usize = 64;

/// Beside so many pieces of its walls it is looked at whether the lower part is open there; one with more
/// may be.
const MAX_WALLS: usize = 4000;

/// A bolt's shank: what of its norm part counts here (mm).
#[derive(Clone, Copy)]
pub(crate) struct Shank {
    pub length: f64,
    pub nominal: f64,
    pub pitch: f64,
    pub head: f64,
    /// How wide what it bears with is: its head, or the washer under that.
    pub bears: f64,
    /// How thick that washer is (0: there is none).
    pub washer: f64,
    /// All that says where it sits, also of the head alone.
    pub seats: Washer,
}

impl Shank {
    /// `None`: it has no screw.
    pub(crate) fn of(design: &Design, conn: &Connector) -> Option<Shank> {
        let screw = design.standard_parts.get(conn.fastener()?)?;
        let dimension = |k: &str| screw.dimensions.get(k).map(|q| q.value);
        let ring = bears(design, conn).ok()??;
        let seats = Washer::of(design, conn, ring);
        Some(Shank {
            length: dimension("length")?,
            nominal: dimension("nominal")?,
            pitch: dimension("pitch")?,
            head: dimension("head_diameter")?,
            bears: ring.outer,
            washer: seats.thick,
            seats,
        })
    }

    /// The width of its thread's core.
    pub(crate) fn core(&self) -> f64 {
        self.nominal - 1.25 * self.pitch
    }

    /// Within this width a part has the thread, or a hole for the screw to cut one.
    pub(crate) fn thread(&self) -> f64 {
        self.nominal + PLAY_MM
    }

    /// Less than this (mm) between its line and a part, and that does not let it through.
    fn room(&self) -> f64 {
        0.5 * self.core() - CHORD_MM
    }

    /// Nearer than this to a point where the head falls through nothing holds it: as far as its core goes to the
    /// side from there in a round hole, and in a corner of a square one, and a little more.
    fn beside_a_fall(&self) -> f64 {
        1.6 * (0.5 * self.bears - self.room())
    }

    /// Less than this of a hole is the floor of one.
    pub(crate) fn least_hole(&self) -> f64 {
        1.5 * self.pitch
    }
}

/// A part of such a bolt: its solid, and from where to where (mm) along `+Z` it reaches.
#[derive(Clone, Copy)]
pub(crate) struct Level {
    pub solid: Handle,
    pub bottom: f64,
    pub top: f64,
    /// How wide (mm) the widest bore is (0: there is none) of a part the design itself says all of: a block or
    /// a cylinder, with bores right through it at most ([`crate::history::widest_bore`]).
    pub bore: Option<f64>,
}

/// Member `m`, whose placed solid is `solid`, in the stack: by its own height where the design
/// says it, else as measured.
pub(crate) fn level(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    m: usize,
    solid: Option<Handle>,
    backend: &mut impl GeometryBackend,
) -> Option<Level> {
    let solid = solid?;
    let part = graph.parts.get(m)?;
    let known = crate::history::shape_height(design, part.shape);
    let known = known.zip(solved.placement(m).map(|at| at.trans[2]));
    let (bottom, top) = match known {
        Some((height, z)) => (z, z + height),
        None => member_box(backend, solid).map(|b| (b.min[2], b.max[2]))?,
    };
    let bore = crate::history::widest_bore(design, part.shape);
    Some(Level {
        solid,
        bottom,
        top,
        bore,
    })
}

/// Which of two parts lies over the other, and so carries the head of their bolt: `[upper, lower]`, each an
/// index.
pub(crate) type Order = [usize; 2];

/// One part ends no more than this (mm) over where the other one begins: it stands on that.
const STANDS_MM: f64 = 1e-3;

/// So many lines, square, are looked at over all that two parts have in common.
const NET: usize = 7;

/// The [`Order`] of two parts as a whole. Their boxes tell it where one ends before the other begins. Else
/// (a skirt that reaches down round the other part, a tray with high walls) the upper one is the one that
/// lies over the other where both are.
pub(crate) fn upper_and_lower(
    backend: &mut impl GeometryBackend,
    parts: [Level; 2],
) -> GeometryResult<Order> {
    if let Some(order) = apart(parts) {
        return Ok(order);
    }
    let there = common(backend, parts.map(|p| p.solid))?;
    // (Beside the middle, where many a part has a hole.)
    let at = |k: usize, i: usize| {
        let share = (i as f64 + 0.47) / NET as f64;
        there.min[k] + share * (there.max[k] - there.min[k])
    };
    let net = (0..NET * NET).map(|i| [at(0, i % NET), at(1, i / NET)]);
    let net: Vec<[f64; 2]> = net.collect();
    let found = over_each_other(backend, parts, &net)?;
    let votes = [[0, 1], [1, 0]].map(|o| found.iter().filter(|f| **f == Some(o)).count());
    let by_the_foot = parts[0].bottom > parts[1].bottom;
    let first = votes[0].cmp(&votes[1]).then(by_the_foot.cmp(&false));
    Ok(match first {
        std::cmp::Ordering::Greater => [0, 1],
        _ => [1, 0],
    })
}

/// The [`Order`] of two parts that share no height.
fn apart(parts: [Level; 2]) -> Option<Order> {
    let on = |o: &Order| parts[o[0]].bottom > parts[o[1]].top - STANDS_MM;
    [[0, 1], [1, 0]].into_iter().find(on)
}

/// The [`Order`] of two parts on each of these lines along `+Z`: which of them comes first from above.
/// `None`: the line does not go through both.
fn over_each_other(
    backend: &mut impl GeometryBackend,
    parts: [Level; 2],
    lines: &[[f64; 2]],
) -> GeometryResult<Vec<Option<Order>>> {
    let from = parts[0].bottom.min(parts[1].bottom) - 1.0;
    let rays = lines.iter().map(|at| [at[0], at[1], from, 0.0, 0.0, 1.0]);
    let rays: Vec<[f64; 6]> = rays.collect();
    let [a, b] = parts.map(|p| backend.ray_hits(p.solid, &rays));
    let hits = [a?, b?];
    let order = |k: usize| {
        let top = |p: usize| hits[p].get(k)?.iter().copied().reduce(f64::max);
        let (a, b) = (top(0)?, top(1)?);
        ((a - b).abs() > 1e-6).then_some(if a > b { [0, 1] } else { [1, 0] })
    };
    Ok((0..lines.len()).map(order).collect())
}

/// The [`Order`] of two parts round each of these lines, under the head of `bolt`: another one than
/// `as_a_whole` where they reach into each other.
fn orders(
    backend: &mut impl GeometryBackend,
    parts: [Level; 2],
    bolt: Shank,
    lines: &[[f64; 2]],
    as_a_whole: Order,
) -> GeometryResult<Vec<Order>> {
    if apart(parts).is_some() {
        return Ok(vec![as_a_whole; lines.len()]);
    }
    let round = lines.iter().flat_map(|at| under_the_head(bolt, *at));
    let rays: Vec<[f64; 2]> = round.collect();
    let found = over_each_other(backend, parts, &rays)?;
    let each = found.chunks(ROUND);
    let each = each.map(|f| f.iter().flatten().next().copied().unwrap_or(as_a_whole));
    Ok(each.collect())
}

/// So many points under the head of a bolt tell which part is the upper one there.
const ROUND: usize = 8;

/// Points under the head of a `bolt` at `at`: from the edge of that inwards, and along no wall.
fn under_the_head(bolt: Shank, at: [f64; 2]) -> [[f64; 2]; ROUND] {
    std::array::from_fn(|i| {
        let share = [0.95, 0.35, 0.65][i % 3];
        let r = 0.5 * (bolt.nominal + share * (bolt.bears - bolt.nominal));
        let turn = 0.3 + std::f64::consts::TAU * i as f64 / ROUND as f64;
        [at[0] + r * turn.cos(), at[1] + r * turn.sin()]
    })
}

/// A line along `+Z` a bolt can be on.
#[derive(Clone, Debug)]
pub(crate) struct Place {
    pub at: [f64; 2],
    /// Of which kind it is ([`Places::kinds`]).
    pub kind: usize,
    /// How high (mm) the face its head, or the washer under it, sits on is.
    pub seat: f64,
    /// Whether the lower part has a hole of the thread's width there.
    pub threaded: bool,
    /// Which of the two parts is the upper and which the lower one there.
    pub order: Order,
    /// What is measured there of the upper and the lower part: near the line, where that says all.
    pub parts: [Handle; 2],
    /// What the lower part has there within the width of the thread, up to the head.
    pub thread: Vec<Stretch>,
}

/// Where a bolt can be.
pub(crate) struct Places {
    pub all: Vec<Place>,
    /// The places of each kind, of which one or a few are measured: what is so at all of those is so at every one.
    pub kinds: Vec<openings::Alike>,
    /// Why these may not be all there are. `None`: they are.
    pub unseen: Option<Unseen>,
    /// Whether that is nothing but a limit of the search: then a [`Proof`] can tell that no other one matters.
    pub limited: bool,
}

/// Why a bolt may have a place nobody looked at, in words.
pub(crate) type Unseen = &'static str;

/// The [`Unseen`] of two meshes.
const TWO_MESHES: Unseen = "a mesh lists none of its holes, and both parts are one";
/// Of more than [`MAX_PLACES`] places that differ.
const TOO_MANY: Unseen = "there are more than 64 that differ, and only so many are measured";
/// Of those that [`only_the_least`] left out, when one that stood for them is none.
const LEFT_OUT: Unseen = "some seem to hold it, and only one of those was measured";
/// Of more openings than [`seen::MAX_WORK`] is enough for.
const TOO_MUCH: Unseen =
    "the search for openings that are not round stopped at its limit, the parts have too many \
                          walls for it";
/// Of a mesh below ([`openings::Openings::unsure`]).
const FEW_FACETS: Unseen =
    "a hole of the mesh below is a little too narrow for its core, and may be a round one of few facets";
/// Of a mesh above ([`elsewhere`]).
const ELSEWHERE: Unseen = "the part on top is a mesh, and the other one is open somewhere under it";

/// The first hole, below `below`, of a part that is round the line in these stretches: from which height (mm) on,
/// and how high its floor is (`None`: it has none).
fn hole(stretches: &[Stretch], below: f64) -> Option<(f64, Option<f64>)> {
    let under = || stretches.iter().filter(|s| s.low < below);
    let floor = under().find(|s| s.floor()).map(|s| s.high.min(below));
    let mut holes = under().take_while(|s| !s.floor()).filter(|s| s.round);
    Some((holes.next()?.high.min(below), floor))
}

/// How high (mm), below `below`, the first hole for the thread of `bolt` begins in a part that is round
/// its line in these stretches: not the last of a hole over its floor, and nothing under one.
pub(crate) fn hole_from(stretches: &[Stretch], bolt: Shank, below: f64) -> Option<f64> {
    let (from, floor) = hole(stretches, below)?;
    let deep = floor.is_none_or(|floor| from - floor > bolt.least_hole());
    deep.then_some(from)
}

/// The [`Places`] of the bolt of `conn` between two `parts`, which as a whole have this [`Order`].
pub(crate) fn places(
    design: &Design,
    conn: &Connector,
    bolt: Shank,
    (parts, order): ([Level; 2], Order),
    backend: &mut impl GeometryBackend,
) -> GeometryResult<Places> {
    let mut found = round_lines(backend, (parts, order), bolt)?;
    let mut all: Vec<Place> = Vec::new();
    let mut shown = Shown::default();
    // (Whether one of these has a thread, and those that are none.)
    let mut measure = |lines: Vec<Line>, backend: &mut _| -> GeometryResult<(bool, Vec<Line>)> {
        let at: Vec<[f64; 2]> = lines.iter().map(|l| l.at).collect();
        let mut near = |k: usize| near_each(backend, parts[k].solid, &at, bolt);
        let [a, b] = [near(0)?, near(1)?];
        let (mut threaded, mut refused) = (false, Vec::new());
        for (line, (a, b)) in lines.into_iter().zip(a.into_iter().zip(b)) {
            let falls = shown.falls_beside(backend, (parts, line.order), bolt, line.at)?;
            let place = match falls {
                true => None,
                false => place_on(design, conn, bolt, parts, (line, [a, b]), backend)?,
            };
            match place {
                Some(place) => {
                    threaded |= place.threaded;
                    all.push(place);
                }
                None => refused.push(line),
            }
        }
        Ok((threaded, refused))
    };
    let mut threaded = false;
    // (What is merely open counts only where there is no thread.)
    for sought in [None, Some(Sought::Threads), Some(Sought::Any)] {
        if sought == Some(Sought::Any) && threaded {
            break;
        }
        let lines = match sought {
            None => found.lines.clone(),
            Some(sought) => found.add(backend, (parts, order), bolt, (sought, None))?.0,
        };
        let known = lines.clone();
        let (some, refused) = measure(lines, backend)?;
        // (One that is none says nothing of the others of its kind.)
        let mut others: Vec<Line> = Vec::new();
        for line in refused.iter().filter(|_| sought.is_some()) {
            if others.iter().any(|l| l.kind == line.kind) {
                continue;
            }
            let of_kind = found.kinds.get(line.kind).into_iter().flatten();
            let new = of_kind.filter(|at| !known.iter().any(|l| beside(&l.at, at, 1e-6)));
            others.extend(new.map(|at| Line { at: *at, ..*line }));
        }
        if found.left_out && !refused.is_empty() {
            found.unseen = found.unseen.or(Some(LEFT_OUT));
        }
        if others.len() > MAX_PLACES {
            found.unseen = found.unseen.or(Some(TOO_MANY));
            others.truncate(MAX_PLACES);
        }
        threaded |= some | measure(others, backend)?.0;
    }
    let mut unseen = found.unseen;
    // (A limit hides no other reason: only that one is left to the proof.)
    let is_a_limit = |why: Unseen| [TOO_MANY, LEFT_OUT, TOO_MUCH].contains(&why);
    // (Where that is all there is, it is as good as none.)
    if unseen.is_none_or(is_a_limit) && found.unsure && !all.is_empty() {
        unseen = Some(FEW_FACETS);
    }
    let solids = order.map(|k| parts[k].solid);
    if threaded {
        all.retain(|p| p.threaded);
    } else if unseen.is_none_or(is_a_limit) && elsewhere(backend, solids, bolt)? {
        unseen = Some(ELSEWHERE);
    }
    Ok(Places {
        all,
        kinds: found.kinds,
        limited: unseen.is_some_and(is_a_limit),
        unseen,
    })
}

/// The triangles of two parts, once they are asked for.
#[derive(Default)]
struct Shown([Option<Vec<seen::Triangle>>; 2]);

impl Shown {
    /// Whether the head of a bolt at `at` falls through the upper part right beside that: then nothing holds it, and it is
    /// no place, whatever is under it.
    fn falls_beside(
        &mut self,
        backend: &mut impl GeometryBackend,
        (parts, order): ([Level; 2], Order),
        bolt: Shank,
        at: [f64; 2],
    ) -> GeometryResult<bool> {
        let shown = &mut self.0[order[0]];
        if shown.is_none() {
            *shown = Some(in_triangles(backend, parts[order[0]].solid)?);
        }
        let far = 0.5 * bolt.bears + bolt.beside_a_fall();
        let is_near = |t: &&seen::Triangle| {
            (0..2).all(|k| {
                let x = t.map(|p| p[k] - at[k]);
                x.iter().any(|x| *x <= far) && x.iter().any(|x| *x >= -far)
            })
        };
        let near = shown.iter().flatten().filter(is_near);
        let near: Vec<seen::Triangle> = near.map(|t| seen::moved(t, at)).collect();
        Ok(falls_beside(near.iter().map(|t| (t, 0.0)), bolt, 0.0))
    }
}

/// The [`Proof`] for a bolt that no place was missed that says something else than those that are known.
pub(crate) fn proof(
    (parts, order): ([Level; 2], Order),
    bolt: Shank,
    goal: Goal,
    backend: &mut impl GeometryBackend,
) -> GeometryResult<Proof> {
    let solids = parts.map(|p| p.solid);
    let there = common(backend, solids)?;
    let there = [there.min, there.max].map(|p| [p[0], p[1]]);
    let orders = [order, [order[1], order[0]]];
    let orders = &orders[..if apart(parts).is_some() { 1 } else { 2 }];
    Proof::of(backend, (solids, orders), there, (bolt, goal))
}

/// The [`Place`] at `at`, where the upper part is that of `over`. `kind`: a new one.
pub(crate) fn place_at(
    design: &Design,
    conn: &Connector,
    bolt: Shank,
    (parts, order): ([Level; 2], Order),
    (at, over, kind): ([f64; 2], Order, usize),
    backend: &mut impl GeometryBackend,
) -> GeometryResult<Option<Place>> {
    if orders(backend, parts, bolt, &[at], order)?.first() != Some(&over)
        || Shown::default().falls_beside(backend, (parts, over), bolt, at)?
    {
        return Ok(None);
    }
    let line = Line {
        at,
        kind,
        order: over,
        on_the_axis: false,
    };
    let here = [0, 1].map(|k| near(backend, parts[k].solid, at, bolt));
    place_on(design, conn, bolt, parts, (line, here), backend)
}

/// Where both parts are, by their boxes: no bolt beside one of them is in a hole of it.
fn common(backend: &mut impl GeometryBackend, parts: [Handle; 2]) -> GeometryResult<BBox> {
    let [a, b] = parts.map(|p| backend.measure_bbox(p));
    let (mut a, b) = (a?, b?);
    for k in 0..3 {
        a.min[k] = a.min[k].max(b.min[k]);
        a.max[k] = a.max[k].min(b.max[k]);
    }
    Ok(a)
}

pub(crate) fn beside(a: &[f64; 2], b: &[f64; 2], by: f64) -> bool {
    (a[0] - b[0]).hypot(a[1] - b[1]) < by
}

/// A line along `+Z` a bolt may be on.
#[derive(Clone, Copy)]
struct Line {
    at: [f64; 2],
    /// [`Place::kind`].
    kind: usize,
    order: Order,
    /// Whether the upper part has it in one opening with the stack's axis, that is not round.
    on_the_axis: bool,
}

/// The lines a bolt may be on.
struct Lines {
    lines: Vec<Line>,
    /// [`Places::kinds`].
    kinds: Vec<openings::Alike>,
    /// Why there may be others.
    unseen: Option<Unseen>,
    /// [`openings::Openings::unsure`].
    unsure: bool,
    /// Whether [`only_the_least`] left some out.
    left_out: bool,
}

impl Lines {
    /// Finds those that are `sought` in the openings of two parts that are no round holes, beside the ones there
    /// are; and whether they are in one opening with the stack's axis, where that is asked for.
    fn add(
        &mut self,
        backend: &mut impl GeometryBackend,
        (parts, order): ([Level; 2], Order),
        bolt: Shank,
        sought: (Sought, Option<OnTheAxis>),
    ) -> GeometryResult<(Vec<Line>, End)> {
        let there = common(backend, parts.map(|p| p.solid))?;
        let taken: Vec<[f64; 2]> = self.lines.iter().map(|l| l.at).collect();
        // (Where they reach into each other, the other one may be the upper part.)
        let both = [order, [order[1], order[0]]];
        let apart = apart(parts).is_some();
        let (mut new, mut end): (Vec<Line>, End) = (Vec::new(), End::All);
        for over in &both[..if apart { 1 } else { 2 }] {
            let solids = (over.map(|k| parts[k].solid), there, apart);
            let found = openings::openings(backend, solids, bolt, sought, &taken)?;
            if !found.all {
                self.unseen = self.unseen.or(Some(TOO_MUCH));
            }
            self.unsure |= found.unsure;
            end = if found.end == End::All {
                end
            } else {
                found.end
            };
            let mut kinds = found.kinds;
            self.left_out |= apart && sought.1.is_none() && only_the_least(&mut kinds);
            for kind in kinds {
                let orders = orders(backend, parts, bolt, &kind.ends, order)?;
                let here = kind.ends.into_iter().zip(orders);
                new.extend(here.filter(|(_, o)| o == over).map(|(at, order)| Line {
                    at,
                    kind: self.kinds.len(),
                    order,
                    on_the_axis: kind.on_the_axis,
                }));
                self.kinds.push(kind.all);
            }
        }
        if new.len() > MAX_PLACES {
            self.unseen = self.unseen.or(Some(TOO_MANY));
            new.truncate(MAX_PLACES);
        }
        self.lines.extend(&new);
        Ok((new, end))
    }
}

/// Of the places where a bolt holds the ones where it gets in the least say all, once for those with a thread and once
/// for the others: only those are measured (and the least of those that are places for sure), and that it holds at the
/// others, too, is for the [`Proof`]. Whether there are others.
fn only_the_least(kinds: &mut Vec<openings::Kind>) -> bool {
    let all = kinds.len();
    let least = [true, false].map(|threaded| {
        let of = |kind: &&openings::Kind| kind.threaded == threaded;
        let least = |sure: bool| {
            let those = kinds.iter().filter(of).filter(|kind| kind.sure || !sure);
            those.filter_map(|kind| kind.holds).reduce(f64::min)
        };
        (threaded, least(true), least(false))
    });
    let mut met: Vec<(bool, bool, f64)> = Vec::new();
    kinds.retain(|kind| {
        let Some(gets) = kind.holds else { return true };
        let is = |(threaded, sure, any): &(bool, Option<f64>, Option<f64>)| {
            *threaded == kind.threaded && (*any == Some(gets) || kind.sure && *sure == Some(gets))
        };
        let own = (kind.threaded, kind.sure, gets);
        let first = least.iter().any(is) && !met.contains(&own);
        met.push(own);
        first
    });
    kinds.len() < all
}

/// The lines along `+Z` on which either of two parts has a round hole that a bolt could be in, and that the upper
/// one leaves open. The stack's axis is the first, then those come on which both have one.
fn round_lines(
    backend: &mut impl GeometryBackend,
    (parts, order): ([Level; 2], Order),
    bolt: Shank,
) -> GeometryResult<Lines> {
    let [upper, lower] = order.map(|k| parts[k].solid);
    let own = [holes(backend, lower, bolt)?, holes(backend, upper, bolt)?];
    let unseen = own.iter().all(Option::is_none).then_some(TWO_MESHES);
    let [of_lower, of_upper] = own.map(Option::unwrap_or_default);
    let mut lines = vec![[0.0; 2]];
    for both in [true, false] {
        for (holes, others) in [(&of_lower, &of_upper), (&of_upper, &of_lower)] {
            for at in holes {
                let in_line = others.iter().any(|o| beside(o, at, 0.5 * bolt.nominal));
                if in_line == both && !lines.iter().any(|l| beside(l, at, 1e-3)) {
                    lines.push(*at);
                }
            }
        }
    }
    let there = common(backend, [upper, lower])?;
    lines.retain(|at| (0..2).all(|k| (there.min[k]..=there.max[k]).contains(&at[k])));
    let orders = orders(backend, parts, bolt, &lines, order)?;
    let mut lines: Vec<Line> = (lines.into_iter().zip(orders))
        .map(|(at, order)| Line {
            at,
            kind: 0,
            order,
            on_the_axis: false,
        })
        .collect();
    for (k, part) in parts.iter().enumerate() {
        let under_it: Vec<[f64; 2]> = (lines.iter().filter(|l| l.order[0] == k))
            .map(|l| l.at)
            .collect();
        if under_it.is_empty() {
            continue;
        }
        let open = open_in(backend, part.solid, under_it)?;
        lines.retain(|l| l.order[0] != k || open.contains(&l.at));
    }
    // (More than these are looked at as any other opening is, and one of each kind measured.)
    lines.truncate(MAX_PLACES);
    (lines.iter_mut().enumerate()).for_each(|(k, line)| line.kind = k);
    Ok(Lines {
        kinds: lines.iter().map(|l| vec![l.at]).collect(),
        lines,
        unseen,
        unsure: false,
        left_out: false,
    })
}

/// Those of the `lines` along `+Z` that `part` leaves open. (Most go through material: a ray tells that
/// at once.)
fn open_in(
    backend: &mut impl GeometryBackend,
    part: Handle,
    mut lines: Vec<[f64; 2]>,
) -> GeometryResult<Vec<[f64; 2]>> {
    let below = backend.measure_bbox(part)?.min[2] - 1.0;
    let rays = lines.iter().map(|at| [at[0], at[1], below, 0.0, 0.0, 1.0]);
    let rays: Vec<[f64; 6]> = rays.collect();
    let hits = backend.ray_hits(part, &rays).unwrap_or_default();
    let mut hits = hits.iter();
    lines.retain(|_| hits.next().is_none_or(Vec::is_empty));
    Ok(lines)
}

/// Whether a bolt that is in no hole of the thread's width may be where no line of [`lines`] is: `upper`
/// is a mesh, which tells of no hole, and `lower` is open somewhere else than in its round [`holes`] (in a
/// bore wider than what the bolt bears with, a slot, a window). It is looked at in the middle of what both
/// have in common and beside each wall in there.
fn elsewhere(
    backend: &mut impl GeometryBackend,
    [upper, lower]: [Handle; 2],
    bolt: Shank,
) -> GeometryResult<bool> {
    if backend.mesh_triangles(upper)?.is_empty() {
        return Ok(false);
    }
    let Some(known) = holes(backend, lower, bolt)? else {
        return Ok(true);
    };
    let there = common(backend, [upper, lower])?;
    let shown = shown(backend, lower)?;
    let mesh = &shown.mesh;
    let corners = mesh.positions.iter().map(|p| p.map(f64::from));
    let corners: Vec<[f64; 3]> = corners.map(|p| shown.at.apply(p)).collect();
    let middle = [0, 1].map(|k| 0.5 * (there.min[k] + there.max[k]));
    let mut lines = vec![middle];
    for t in &mesh.tris {
        let [Some(a), Some(b), Some(c)] = t.map(|k| corners.get(k as usize).copied()) else {
            return Ok(true);
        };
        let of_both = (0..2).all(|k| {
            let (low, high) = (a[k].min(b[k]).min(c[k]), a[k].max(b[k]).max(c[k]));
            low.max(there.min[k]) <= high.min(there.max[k])
        });
        if of_both {
            // (The bolt may touch the wall there, and what is narrower than its core does not let it in.)
            lines.extend(off_the_wall(&[a, b, c], 0.99 * bolt.core()));
        }
    }
    // (A wall may go on beyond the upper part.)
    for at in &mut lines {
        *at = [0, 1].map(|k| at[k].max(there.min[k]).min(there.max[k]));
    }
    lines.retain(|at| !known.iter().any(|h| beside(h, at, 0.5 * bolt.bears)));
    if lines.len() > MAX_WALLS {
        return Ok(true);
    }
    let open = open_in(backend, lower, lines)?;
    Ok(open.iter().any(|at| {
        let seen: Vec<[f64; 2]> = corners
            .iter()
            .map(|p| [p[0] - at[0], p[1] - at[1]])
            .collect();
        round(&seen) == Some(Lies::Round)
    }))
}

/// The point `far` (mm) outside of all of the triangle `t`, seen along `+Z`, beside its middle. `None`: it
/// looks straight up or down.
fn off_the_wall(t: &[[f64; 3]; 3], far: f64) -> Option<[f64; 2]> {
    let [u, v] = [1, 2].map(|k| -> [f64; 3] { std::array::from_fn(|i| t[k][i] - t[0][i]) });
    let out = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2]];
    let (level, up) = (out[0].hypot(out[1]), u[0] * v[1] - u[1] * v[0]);
    if level <= 1e-3 * up.abs() {
        return None;
    }
    let out = out.map(|x| x / level);
    let along = |x: f64, y: f64| x * out[0] + y * out[1];
    let outermost = t.iter().map(|p| along(p[0], p[1]));
    let outermost = outermost.fold(f64::NEG_INFINITY, f64::max);
    let [x, y] = [0, 1].map(|k| (t[0][k] + t[1][k] + t[2][k]) / 3.0);
    let off = outermost - along(x, y) + far;
    Some([x + off * out[0], y + off * out[1]])
}

/// The [`Place`] on a line, which the upper part leaves open, where there is one. `here`: what each of the
/// `parts` has near that ([`near`]).
fn place_on(
    design: &Design,
    conn: &Connector,
    bolt: Shank,
    parts: [Level; 2],
    (line, here): (Line, [GeometryResult<Option<Handle>>; 2]),
    backend: &mut impl GeometryBackend,
) -> GeometryResult<Option<Place>> {
    let Line {
        at, kind, order, ..
    } = line;
    let [a, b] = here;
    let [upper_here, lower_here] = if order[0] == 0 { [a, b] } else { [b, a] };
    let whole = order.map(|k| parts[k].solid);
    let round = |outer: f64| Footprint {
        inner: bolt.core(),
        outer,
    };
    let to_axis = Transform::translation(-at[0], -at[1], 0.0);
    let Some(upper_here) = upper_here? else {
        return Ok(None);
    };
    let upper = place(backend, upper_here, &to_axis)?;
    let everywhere = [f64::NEG_INFINITY, f64::INFINITY];
    let over = along(backend, upper, round(bolt.bears), everywhere)?;
    if over.is_empty() || over.iter().any(|s| !s.free) {
        return Ok(None);
    }
    // (Where there is nothing of the lower one, it may still be all round it, farther off.)
    let lower_here = lower_here?.unwrap_or(whole[1]);
    let lower = place(backend, lower_here, &to_axis)?;
    let solids = (Some(lower), upper);
    let seat = bearing_face(design, conn, &Transform::IDENTITY, solids, backend);
    let seat = seat.map_err(GeometryError::new)?;
    let under = seat + bolt.washer;
    let below = [f64::NEG_INFINITY, under];
    let thread = along(backend, lower, round(bolt.thread()), below)?;
    let threaded = hole_from(&thread, bolt, under).is_some();
    if threaded {
        return Ok(Some(Place {
            at,
            kind,
            seat,
            threaded,
            order,
            parts: [upper_here, lower_here],
            thread,
        }));
    }
    // (Its walls may stand farther off.)
    let floor = thread.iter().find(|s| s.floor()).map(|s| s.high);
    let hole = floor.map_or(f64::NEG_INFINITY, |z| z + bolt.least_hole());
    let lower = place(backend, whole[1], &to_axis)?;
    let open = lies(backend, lower, [hole, under])? == Some(Lies::Round);
    Ok(open.then_some(Place {
        at,
        kind,
        seat,
        threaded,
        order,
        parts: whole,
        thread,
    }))
}

/// The faces of `part`, and its triangles.
fn shown(backend: &mut impl GeometryBackend, part: Handle) -> GeometryResult<PlacedMesh> {
    let shown = backend.display_meshes(&[part], &|_| 0.1).pop();
    shown.ok_or_else(|| GeometryError::new("a part was not meshed"))?
}

/// The lines of the round holes along `+Z` in `part` that a bolt could be in. `None`: it is a mesh, and
/// has no round faces to read.
fn holes(
    backend: &mut impl GeometryBackend,
    part: Handle,
    bolt: Shank,
) -> GeometryResult<Option<Vec<[f64; 2]>>> {
    if !backend.mesh_triangles(part)?.is_empty() {
        return Ok(None);
    }
    let shown = shown(backend, part)?;
    // (A wall may be of several faces.)
    let mut walls: Vec<Wall> = Vec::new();
    for (k, face) in shown.mesh.faces.iter().enumerate() {
        let (origin, axis, radius) = match &face.surface {
            FaceSurface::Cylinder {
                origin,
                axis,
                radius,
                internal: true,
            } => (origin, axis, Some(*radius)),
            FaceSurface::Cone {
                origin,
                axis,
                internal: true,
                ..
            } => (origin, axis, None),
            _ => continue,
        };
        let upright = shown.at.apply_dir(*axis)[2].abs() > 1.0 - 1e-9;
        let wide = radius.is_none_or(|r| (bolt.core()..=bolt.bears).contains(&(2.0 * r)));
        if !upright || !wide {
            continue;
        }
        let [x, y, _] = shown.at.apply(*origin);
        let wall = Wall {
            at: [x, y],
            radius,
            faces: vec![k as u32],
        };
        match walls.iter_mut().find(|w| w.is_of(&wall)) {
            Some(w) => w.faces.extend(wall.faces),
            None => walls.push(wall),
        }
    }
    // (Not the round corner of a pocket, nor the end of a slot: that is half of one.)
    walls.retain(|w| {
        let of_wall =
            (shown.mesh.tris.iter().zip(&shown.mesh.tri_face)).filter(|(_, f)| w.faces.contains(f));
        let corners = of_wall.flat_map(|(t, _)| t.iter());
        let corners = corners.filter_map(|k| shown.mesh.positions.get(*k as usize));
        let seen = corners.map(|p| {
            let [x, y, _] = shown.at.apply(p.map(f64::from));
            [x - w.at[0], y - w.at[1]]
        });
        let seen: Vec<[f64; 2]> = seen.collect();
        widest_gap(&seen).is_some_and(|gap| gap < 0.9 * std::f64::consts::PI)
    });
    Ok(Some(walls.into_iter().map(|w| w.at).collect()))
}

/// The wall of a hole along `+Z`.
struct Wall {
    at: [f64; 2],
    /// `None`: it has a draft, so no one radius.
    radius: Option<f64>,
    faces: Vec<u32>,
}

impl Wall {
    fn is_of(&self, other: &Wall) -> bool {
        let alike = match (self.radius, other.radius) {
            (Some(a), Some(b)) => (a - b).abs() < 1e-6,
            (a, b) => a.is_none() && b.is_none(),
        };
        alike && (self.at[0] - other.at[0]).hypot(self.at[1] - other.at[1]) < 1e-6
    }
}

/// A bolted connector between two members of a solved assembly, with their placed solids.
pub(crate) type Bolted<'a> = (
    (&'a AssemblyGraph, &'a SolveResult),
    &'a Connector,
    ([usize; 2], [Option<Handle>; 2]),
);

/// [`head_on_the_axis`], or `top`, the top of the stack, where that says nothing (or the same, but for
/// the kernel's tolerance).
pub(crate) fn head_over(
    design: &Design,
    bolted: Bolted<'_>,
    top: f64,
    backend: &mut impl GeometryBackend,
) -> f64 {
    let seat = head_on_the_axis(design, bolted, backend);
    seat.filter(|z| (z - top).abs() > 1e-6).unwrap_or(top)
}

/// How high (mm) the head of the bolt of `conn`, or the washer under it, sits, where the stack's axis is
/// the place it is at. `None`: it is somewhere else, or nobody knows.
fn head_on_the_axis(
    design: &Design,
    ((graph, solved), conn, (members, solids)): Bolted<'_>,
    backend: &mut impl GeometryBackend,
) -> Option<f64> {
    let bolt = Shank::of(design, conn)?;
    let mark = backend.arena_mark();
    let mut found = || {
        let mut at = |k: usize| level(design, graph, solved, members[k], solids[k], backend);
        let parts = [at(0)?, at(1)?];
        let axis = [0.0; 2];
        let order = upper_and_lower(backend, parts).ok()?;
        let shown = std::cell::RefCell::new(Shown::default());
        let on = |line: Line, backend: &mut _| {
            let falls = (shown.borrow_mut())
                .falls_beside(backend, (parts, line.order), bolt, line.at)
                .ok()?;
            if falls {
                return Some(None);
            }
            let here = [0, 1].map(|k| near(backend, parts[k].solid, line.at, bolt));
            place_on(design, conn, bolt, parts, (line, here), backend).ok()
        };
        // (Most have no hole there. One is the place as [`places`] has it when no other is as good.)
        let over = orders(backend, parts, bolt, &[axis], order).ok()?;
        let over = *over.first()?;
        let open = open_in(backend, parts[over[0]].solid, vec![axis]).ok()?;
        open.first()?;
        let here = Line {
            at: axis,
            kind: 0,
            order: over,
            on_the_axis: false,
        };
        let here = on(here, backend)??;
        let mut found = round_lines(backend, (parts, order), bolt).ok()?;
        // (Along a slot any place is as good as the axis, as long as its head is as high there. A thread is a better
        // one than none, wherever it is. One right beside it is the same hole in the other part.)
        let better = |line: &Line, p: &Place| {
            let as_high = (p.seat - here.seat).abs() < 1e-3;
            let as_good = line.on_the_axis && as_high && p.threaded == here.threaded;
            !as_good && (p.threaded || !here.threaded)
        };
        let any_better = |lines: Vec<Line>, backend: &mut _| {
            let others = lines.into_iter();
            let mut others = others.filter(|l| !beside(&l.at, &axis, 0.5 * bolt.nominal));
            others.find_map(|line| match on(line, backend) {
                Some(place) => place.filter(|p| better(&line, p)).map(|_| ()),
                None => Some(()),
            })
        };
        if any_better(found.lines.clone(), backend).is_some() {
            return None;
        }
        for sought in [Sought::Threads, Sought::Any] {
            if sought == Sought::Any && here.threaded {
                break;
            }
            // (Mostly the first one that looks like it is one.)
            for first in [true, false] {
                let seat = here.seat;
                let sought = (sought, Some(OnTheAxis { seat, first }));
                let (lines, end) = found.add(backend, (parts, order), bolt, sought).ok()?;
                if end == End::Other || any_better(lines, backend).is_some() {
                    return None;
                }
                if end == End::All {
                    break;
                }
            }
        }
        let solids = order.map(|k| parts[k].solid);
        let unseen = found.unsure || found.unseen.is_some();
        let known = !unseen && (here.threaded || !elsewhere(backend, solids, bolt).ok()?);
        known.then_some(here.seat)
    };
    let seat = found();
    let _ = backend.arena_truncate(mark);
    seat
}
