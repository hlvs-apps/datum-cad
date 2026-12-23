//! Pulling assemblies apart.
//!
//! In the order of the mounting, the base first and at its place: each unit starts where the body
//! it goes onto has gone, and moves on along its own way until its boxes are clear of all that
//! have found their place before it, and a gap more. A straight line always leads out of a box,
//! so this ends. What is hidden goes along with the body it is on and is in nobody's way.
//!
//! What was put together on the bench ([`Way::bench`]) comes apart there: first around the body that
//! began it, as if there were nothing else, and then all of it moves as one until every box of it is
//! clear. So a nut that goes in with its lid stays below the lid, and is not looked for on the far
//! side of the machine.
//!
//! Units are the single bodies, or first the groups of the source and then the bodies in each. An
//! open group needs more room, so the groups move on while they open.

use std::collections::{BTreeMap, BTreeSet};

use super::pose::norm;
use super::{Arrangement, Explode, Mountings, Moved, Pose, Standing, Units, Way};
use crate::{BBox, Scene};

type Vec3 = [f64; 3];

const NOWHERE: Vec3 = [0.0; 3];

/// The gap around a unit that has moved, of the size of all that is shown.
const GAP: f64 = 0.05;

/// Boxes that share no more than this are beside each other, mm: parts that touch do.
const TOUCH: f64 = 1e-3;

/// So far on the way of [`Units::Groups`] the groups are apart, and each is still closed.
pub const GROUPS_APART: f64 = 0.5;

/// The assemblies of a scene pulled apart, see [`Explosion::new`].
pub fn explode(
    scene: &Scene,
    mountings: Option<&Mountings>,
    explode: Explode,
    spread: f64,
    shown: &dyn Fn(u32) -> bool,
) -> Arrangement {
    Explosion::new(scene, mountings, explode.by, spread, shown).at(explode.amount)
}

/// Where everything goes. To find that every pair of boxes is looked at, to move there none is: for
/// a slider keep this and ask [`Self::at`].
#[derive(Clone, Debug, Default)]
pub struct Explosion {
    /// Each after the one it goes onto.
    bodies: Vec<Body>,
    /// Each after the unit it goes onto.
    units: Vec<Unit>,
    by: Units,
    /// What may be said about the ways of all that is shown.
    pub standing: Standing,
}

#[derive(Clone, Debug)]
struct Body {
    node: u32,
    shown: bool,
    /// Where it is while it is mounted, seen from where the scene has it.
    home: Pose,
    unit: usize,
    /// Its way within its open group.
    within: Leg,
}

/// The way of what moves as one, while the groups are closed and once they are open.
#[derive(Clone, Copy, Debug)]
struct Unit {
    closed: Leg,
    open: Leg,
}

/// From where the body `onto` has gone: by `first`, then so `far` along `out`.
#[derive(Clone, Copy, Debug, Default)]
struct Leg {
    onto: Option<usize>,
    first: Vec3,
    out: Vec3,
    far: f64,
}

impl Leg {
    fn moves(&self) -> bool {
        self.far > 0.0
    }

    /// Where the share `t` of it leads.
    fn at(&self, t: f64) -> Vec3 {
        if t >= 1.0 {
            return add(self.first, self.out.map(|v| v * self.far));
        }
        let corner = norm(self.first);
        let gone = t * (corner + self.far);
        if gone < corner {
            return self.first.map(|v| v * (gone / corner));
        }
        add(self.first, self.out.map(|v| v * (gone - corner)))
    }
}

/// A way before anybody knows how far it goes.
#[derive(Clone, Copy, Debug, Default)]
struct Start {
    onto: Option<usize>,
    first: Vec3,
    out: Option<Vec3>,
    checked: bool,
}

/// What moves as one, before it has a [`Unit`].
struct Lump {
    bodies: Vec<usize>,
    /// `None`: it stays, the base is in it.
    way: Option<Start>,
    /// The body outside of it that all of it was put together with on the bench.
    bench: Option<usize>,
}

impl Explosion {
    /// `mountings`: what is known of the mounting. Without it, and for an assembly without an
    /// order, everything leaves along its connectors. `spread`: 1, or more for wider gaps.
    /// `shown`: whether a body is.
    pub fn new(
        scene: &Scene,
        mountings: Option<&Mountings>,
        by: Units,
        spread: f64,
        shown: &dyn Fn(u32) -> bool,
    ) -> Explosion {
        let mut ways: Vec<Way> = Vec::new();
        let mut bases = BTreeSet::new();
        let mut group_of: BTreeMap<u32, u32> = BTreeMap::new();
        let mut group_ways: BTreeMap<u32, Way> = BTreeMap::new();
        let mut homes: BTreeMap<u32, Pose> = BTreeMap::new();
        for a in &scene.assemblies {
            let proven = mountings.and_then(|m| m.proven(a.node));
            let known = proven.map_or(&[][..], |m| &m.ways);
            let there: BTreeSet<u32> = known.iter().map(|w| w.node).collect();
            // Of an earlier build it may know some of them only.
            let rest = a.ways.iter().filter(|w| !there.contains(&w.node));
            let first = ways.len();
            ways.extend(known.iter().chain(rest));
            bases.extend((ways.len() > first).then_some(first));
            if let Some(m) = proven {
                homes.extend(m.homes.iter().map(|h| (h.node, h.pose)));
                group_ways.extend(m.group_ways.iter().map(|w| (w.node, *w)));
            }
            if by == Units::Groups {
                let bodies = |g: &super::Group| (g.bodies.iter().map(|b| (*b, g.node))).collect();
                group_of.extend(a.groups.iter().flat_map::<Vec<_>, _>(bodies));
            }
        }
        let index: BTreeMap<u32, usize> = ways.iter().zip(0..).map(|(w, i)| (w.node, i)).collect();
        let (boxes, others) = boxes(scene, &ways, &index, &homes, shown);
        let all = boxes.iter().flatten().chain(&others).copied();
        let gap = GAP
            * spread
            * all
                .reduce(BBox::joined)
                .map_or(0.0, |b| norm(sub(b.max, b.min)));

        let start = |w: &Way| Start {
            onto: w.onto.and_then(|o| index.get(&o).copied()),
            first: w.first,
            out: w.out,
            // Which way one without a direction goes is found here, and nobody has checked that.
            checked: w.checked && w.out.is_some(),
        };
        let starts: Vec<Start> = (ways.iter().enumerate())
            .map(|(i, w)| Start {
                onto: start(w).onto.filter(|o| *o < i),
                ..start(w)
            })
            .collect();

        let bench: Vec<Option<usize>> = (ways.iter().enumerate())
            .map(|(i, w)| index.get(&w.bench?).copied().filter(|b| *b < i))
            .collect();
        // The nearest one of those that body was put together with, group in group, that `is` so.
        let put_with = |i: usize, is: &dyn Fn(usize) -> bool| {
            std::iter::successors(bench[i], |b| bench[*b]).find(|b| is(*b))
        };

        let mut lumps: Vec<Lump> = Vec::new();
        let mut lump_of_group: BTreeMap<u32, usize> = BTreeMap::new();
        for (i, w) in ways.iter().enumerate() {
            let group = group_of.get(&w.node);
            if let Some(known) = group.and_then(|g| lump_of_group.get(g)) {
                lumps[*known].bodies.push(i);
                continue;
            }
            lump_of_group.extend(group.map(|g| (*g, lumps.len())));
            lumps.push(Lump {
                bodies: vec![i],
                way: None,
                bench: None,
            });
        }
        let of = lump_of(&lumps, ways.len());
        for (u, lump) in lumps.iter_mut().enumerate() {
            let Lump { bodies, way, bench } = lump;
            if bodies.iter().any(|i| bases.contains(i)) {
                continue;
            }
            let outside = |i: usize| put_with(i, &|b| of[b] != Some(u));
            *bench = outside(bodies[0]).filter(|b| bodies.iter().all(|i| outside(*i) == Some(*b)));
            let group = group_of.get(&ways[bodies[0]].node);
            let as_one = group.and_then(|g| group_ways.get(g)).map(start);
            // Else like the first of them that goes onto something outside.
            let leads = |i: &&usize| match starts[**i].onto {
                Some(o) => !bodies.contains(&o),
                None => starts[**i].out.is_some(),
            };
            let like_one = bodies.iter().find(leads).map(|i| Start {
                checked: starts[*i].checked && group.is_none(),
                ..starts[*i]
            });
            *way = Some(as_one.or(like_one).unwrap_or_default());
        }
        let lumps = in_turn(lumps, ways.len());
        let unit_of = lump_of(&lumps, ways.len());

        // How each group opens.
        let mut checked = true;
        let mut within = vec![Leg::default(); ways.len()];
        let closed = vec![NOWHERE; ways.len()];
        // Those that stay are in each other's way, and what stands about is in theirs. A base never
        // moves, so all of them come first.
        let mut around = Room::new(gap, &others);
        around.taken.extend(bases.iter().flat_map(|b| &boxes[*b]));
        for (u, lump) in lumps.iter().enumerate() {
            let mut alone = Room::new(gap, &[]);
            let room = if lump.way.is_none() {
                &mut around
            } else {
                &mut alone
            };
            let inside = |b: usize| unit_of[b] == Some(u);
            let own = lump.bodies.iter().enumerate().map(|(k, &i)| Lump {
                bodies: vec![i],
                way: (k > 0).then_some(Start {
                    onto: starts[i].onto.filter(|o| inside(*o)),
                    ..starts[i]
                }),
                bench: put_with(i, &inside),
            });
            let own = in_turn(own.collect(), ways.len());
            for (body, leg) in own.iter().zip(settle(&own, &boxes, &closed, room)) {
                let i = body.bodies[0];
                checked &= starts[i].checked || !leg.moves();
                within[i] = leg;
            }
        }
        let open = inner(&within, 1.0);
        let mut place = |inner: &[Vec3]| -> Vec<Leg> {
            let legs = settle(&lumps, &boxes, inner, &mut Room::new(gap, &others));
            let mut all = lumps.iter().zip(&legs);
            checked &= all.all(|(l, leg)| l.way.is_none_or(|w| w.checked) || !leg.moves());
            legs
        };
        let closed = place(&closed);
        let open = match by {
            Units::Parts => closed.clone(),
            Units::Groups => place(&open),
        };

        let bodies = (ways.iter().enumerate()).map(|(i, w)| Body {
            node: w.node,
            shown: !boxes[i].is_empty(),
            home: homes.get(&w.node).copied().unwrap_or(Pose::STILL),
            unit: unit_of[i].unwrap_or_default(),
            within: within[i],
        });
        Explosion {
            bodies: bodies.collect(),
            units: (closed.into_iter().zip(open))
                .map(|(closed, open)| Unit { closed, open })
                .collect(),
            by,
            standing: match (mountings, checked) {
                (None, _) => Standing::NotChecked,
                (Some(_), true) => Standing::Proven,
                (Some(_), false) => Standing::NotProven,
            },
        }
    }

    /// Everything on its way, from 0, assembled, to 1.
    pub fn at(&self, amount: f64) -> Arrangement {
        let amount = match amount.is_nan() {
            true => 0.0,
            false => amount.clamp(0.0, 1.0),
        };
        // It gets into the pose it is mounted in while the groups are still closed.
        let home = match self.by {
            Units::Parts => amount,
            Units::Groups => (2.0 * amount).min(1.0),
        };
        let bodies = self.bodies.iter().zip(self.gone(amount));
        let moved = bodies.filter(|(b, _)| b.shown).map(|(b, gone)| {
            let home = Pose::STILL.toward(&b.home, home);
            Moved {
                node: b.node,
                pose: home.then(&Pose::shifted(gone)),
            }
        });
        let mut moved: Vec<Moved> = moved.filter(|m| !m.pose.is_still()).collect();
        moved.sort_by_key(|m| m.node);
        Arrangement {
            moved,
            ..Arrangement::default()
        }
    }

    /// The way back of a body when all is apart, as shifts from where it is mounted: from where it
    /// is, around the corner of its way, to where it goes onto another. `None` for one that stays
    /// where that one is.
    pub fn trail(&self, node: u32) -> Option<[Vec3; 3]> {
        self.way_back(node, true)
    }

    /// The same at [`GROUPS_APART`].
    pub fn trail_of_group(&self, node: u32) -> Option<[Vec3; 3]> {
        self.way_back(node, false)
    }

    fn way_back(&self, node: u32, open: bool) -> Option<[Vec3; 3]> {
        let i = self.bodies.iter().position(|b| b.node == node)?;
        let Body { unit, within, .. } = self.bodies[i];
        let first = self.bodies.iter().position(|b| b.unit == unit) == Some(i);
        let leg = match open && within.moves() {
            true => within,
            // One line for a group is enough.
            false if first && open => self.units[unit].open,
            false if first => self.units[unit].closed,
            false => return None,
        };
        let gone = self.gone(if open { 1.0 } else { GROUPS_APART })[i];
        let seat = sub(gone, leg.at(1.0));
        leg.moves().then(|| [gone, add(seat, leg.first), seat])
    }

    /// How far every body has gone.
    fn gone(&self, amount: f64) -> Vec<Vec3> {
        let (closed, open) = match self.by {
            Units::Parts => (amount, 0.0),
            Units::Groups => ((2.0 * amount).min(1.0), (2.0 * amount - 1.0).max(0.0)),
        };
        let units = |leg: fn(&Unit) -> Leg, t: f64, inner: &[Vec3]| {
            let mut out: Vec<Vec3> = Vec::with_capacity(self.units.len());
            for leg in self.units.iter().map(leg) {
                let from = |o: usize| add(out[self.bodies[o].unit], inner[o]);
                out.push(add(leg.onto.map_or(NOWHERE, from), leg.at(t)));
            }
            out
        };
        let shut = units(|u| u.closed, closed, &vec![NOWHERE; self.bodies.len()]);
        if open <= 0.0 {
            return self.bodies.iter().map(|b| shut[b.unit]).collect();
        }
        let inner = self.inner(open);
        let wide = units(|u| u.open, 1.0, &self.inner(1.0));
        (self.bodies.iter().zip(inner))
            .map(|(b, inner)| {
                let (from, to) = (shut[b.unit], wide[b.unit]);
                let unit = match open >= 1.0 {
                    true => to,
                    false => add(from, sub(to, from).map(|v| v * open)),
                };
                add(unit, inner)
            })
            .collect()
    }

    /// How far every body has gone within its group.
    fn inner(&self, t: f64) -> Vec<Vec3> {
        let within: Vec<Leg> = self.bodies.iter().map(|b| b.within).collect();
        inner(&within, t)
    }
}

/// How far every body has gone on the share `t` of its way `within` its group.
fn inner(within: &[Leg], t: f64) -> Vec<Vec3> {
    let mut out: Vec<Vec3> = Vec::with_capacity(within.len());
    for leg in within {
        let from = leg.onto.map_or(NOWHERE, |o| out[o]);
        out.push(add(from, leg.at(t)));
    }
    out
}

/// The boxes of every body where it is mounted, and those of what stands about and is no part of
/// an assembly. References are in nobody's way: they are the room the machine stands in.
fn boxes(
    scene: &Scene,
    ways: &[Way],
    index: &BTreeMap<u32, usize>,
    homes: &BTreeMap<u32, Pose>,
    shown: &dyn Fn(u32) -> bool,
) -> (Vec<Vec<BBox>>, Vec<BBox>) {
    let body = scene.nearest(|n| index.get(&n).copied());
    let references = scene.assemblies.iter().flat_map(|a| &a.references);
    let references: BTreeSet<u32> = references.copied().collect();
    let reference = scene.nearest(|n| references.contains(&n).then_some(()));
    let mut boxes: Vec<Vec<BBox>> = vec![Vec::new(); ways.len()];
    let mut others: Vec<BBox> = Vec::new();
    for n in scene.bodies().filter(|n| shown(*n)) {
        let at = n as usize;
        match (scene.nodes[at].bbox, body[at]) {
            (Some(b), Some(i)) => {
                let home = homes.get(&ways[i].node).unwrap_or(&Pose::STILL);
                boxes[i].push(home.boxed(&b));
            }
            (Some(b), None) if reference[at].is_none() => others.push(b),
            _ => {}
        }
    }
    (boxes, others)
}

/// Those that stay first, then each once what it goes onto is there, and what it was put together
/// with. In a circle of groups on each other one has to begin, from where it is.
fn in_turn(mut lumps: Vec<Lump>, bodies: usize) -> Vec<Lump> {
    let of = lump_of(&lumps, bodies);
    // On the bench there is only what is put together there.
    for u in 0..lumps.len() {
        let Some(bench) = lumps[u].bench else {
            continue;
        };
        let onto = lumps[u].way.and_then(|w| w.onto).and_then(|o| of[o]);
        let mut up = std::iter::successors(onto, |v| lumps[*v].bench.and_then(|b| of[b]));
        let with_it = up.any(|v| Some(v) == of[bench]);
        if let Some(way) = lumps[u].way.as_mut().filter(|_| !with_it) {
            way.onto = Some(bench);
        }
    }

    let mut there = vec![false; bodies];
    let mut out: Vec<Lump> = Vec::with_capacity(lumps.len());
    let (stay, mut rest): (Vec<Lump>, Vec<Lump>) = lumps.into_iter().partition(|l| l.way.is_none());
    let mut next = stay.into_iter();
    while let Some(lump) = next.next().or_else(|| {
        let is_in = |b: Option<usize>| b.is_none_or(|b| there[b]);
        let ready = |l: &Lump| is_in(l.bench) && is_in(l.way.and_then(|w| w.onto));
        let at = rest.iter().position(ready);
        let begins = at.or_else(|| rest.iter().position(|l| is_in(l.bench)));
        (!rest.is_empty()).then(|| {
            let mut lump = rest.remove(begins.unwrap_or(0));
            if let (None, Some(way)) = (at, &mut lump.way) {
                way.onto = lump.bench;
            }
            lump
        })
    }) {
        lump.bodies.iter().for_each(|i| there[*i] = true);
        out.push(lump);
    }
    out
}

/// Which of the lumps every body is in.
fn lump_of(lumps: &[Lump], bodies: usize) -> Vec<Option<usize>> {
    let mut out = vec![None; bodies];
    for (u, lump) in lumps.iter().enumerate() {
        lump.bodies.iter().for_each(|i| out[*i] = Some(u));
    }
    out
}

/// Find every lump its place in the `room`, in this order. `boxes`: of every body, and `inner`: how
/// far each has gone within its lump.
fn settle(lumps: &[Lump], boxes: &[Vec<BBox>], inner: &[Vec3], room: &mut Room) -> Vec<Leg> {
    let of = lump_of(lumps, boxes.len());
    let bench = |u: usize| lumps[u].bench.and_then(|b| of[b]);
    // With one: what was put together with it on the bench. The last is the machine.
    let mut with: Vec<Vec<usize>> = vec![Vec::new(); lumps.len() + 1];
    for u in 0..lumps.len() {
        with[bench(u).unwrap_or(lumps.len())].push(u);
    }
    let moved = |i: &usize| {
        let by = Pose::shifted(inner[*i]);
        boxes[*i].iter().map(move |b| by.boxed(b))
    };
    // The boxes of each, with all that is on it by now.
    let own = |l: &Lump| l.bodies.iter().flat_map(moved).collect();
    let mut own: Vec<Vec<BBox>> = lumps.iter().map(own).collect();
    let mut legs = vec![Leg::default(); lumps.len()];
    // How far each has gone from the one it was put together with.
    let mut gone = vec![NOWHERE; lumps.len()];
    // What is on another one comes after it: group in group is pulled apart first, and all of them
    // before they go to the machine.
    let machine = lumps.len();
    for on in (0..machine).rev().chain([machine]) {
        if with[on].is_empty() {
            continue;
        }
        let mut alone = Room::new(room.gap, &[]);
        let room = match on == machine {
            true => &mut *room,
            false => {
                alone.settle(std::mem::take(&mut own[on]), NOWHERE, None);
                &mut alone
            }
        };
        for &u in &with[on] {
            let onto = lumps[u].way.and_then(|w| w.onto);
            let from = onto.map_or(NOWHERE, |o| {
                let up = std::iter::successors(of[o], |v| bench(*v));
                let up = up.take_while(|v| *v != on);
                up.fold(inner[o], |far, v| add(far, gone[v]))
            });
            legs[u] = room.settle(std::mem::take(&mut own[u]), from, lumps[u].way);
            gone[u] = add(from, legs[u].at(1.0));
        }
        if on != machine {
            own[on] = alone.taken;
        }
    }
    legs
}

/// The boxes that have found their place.
struct Room {
    gap: f64,
    taken: Vec<BBox>,
    /// Around them all, where they are while they are mounted.
    before: Option<BBox>,
}

impl Room {
    fn new(gap: f64, taken: &[BBox]) -> Room {
        Room {
            gap,
            taken: taken.to_vec(),
            before: taken.iter().copied().reduce(BBox::joined),
        }
    }

    /// Find a place for `boxes`, which have gone along with another unit as far as `from`.
    fn settle(&mut self, boxes: Vec<BBox>, from: Vec3, way: Option<Start>) -> Leg {
        let onto = way.and_then(|w| w.onto);
        // Alone it has nothing to come off, and what is of a piece stays so.
        let way = way.filter(|w| w.onto.is_none() || w.out.is_some());
        let way = way.filter(|_| !boxes.is_empty() && !self.taken.is_empty());
        let mut leg = Leg {
            onto,
            ..Leg::default()
        };
        if let Some(way) = way {
            leg.first = way.first;
            let corner = Pose::shifted(add(from, way.first));
            let there: Vec<BBox> = boxes.iter().map(|b| corner.boxed(b)).collect();
            leg.out = way.out.unwrap_or_else(|| self.away(&boxes));
            leg.far = clear_along(&there, leg.out, &self.taken, self.gap);
        }
        let gone = Pose::shifted(add(from, leg.at(1.0)));
        self.taken.extend(boxes.iter().map(|b| gone.boxed(b)));
        self.before = boxes.into_iter().chain(self.before).reduce(BBox::joined);
        leg
    }

    /// The axis along which `boxes` are farthest from the middle of the others; up for one in it.
    fn away(&self, boxes: &[BBox]) -> Vec3 {
        let middle = |b: Option<BBox>| b.map_or(NOWHERE, |b| add(b.min, b.max).map(|v| 0.5 * v));
        let d = sub(
            middle(boxes.iter().copied().reduce(BBox::joined)),
            middle(self.before),
        );
        let k = (0..3).fold(2, |k, i| if d[i].abs() > d[k].abs() { i } else { k });
        let mut out = NOWHERE;
        out[k] = if d[k] < 0.0 { -1.0 } else { 1.0 };
        out
    }
}

/// How far `boxes` have to go along the unit vector `out` until they are clear of all of `taken`
/// with `gap` between, at least `gap`. Never negative, and finite for boxes that are.
pub fn clear_along(boxes: &[BBox], out: Vec3, taken: &[BBox], gap: f64) -> f64 {
    let mut blocked = blocked(boxes, out, taken, gap);
    blocked.sort_by(|a, b| a[0].total_cmp(&b[0]));
    let from = gap.max(0.0);
    let far = (blocked.iter()).fold(from, |at, s| if s[0] < at { at.max(s[1]) } else { at });
    finite(far, from)
}

/// The same until there is nothing of `taken` further on either.
pub fn clear_beyond(boxes: &[BBox], out: Vec3, taken: &[BBox], gap: f64) -> f64 {
    let from = gap.max(0.0);
    let blocked = blocked(boxes, out, taken, gap);
    finite(blocked.iter().fold(from, |at, s| at.max(s[1])), from)
}

/// A box without an end cannot be cleared.
fn finite(far: f64, from: f64) -> f64 {
    if far.is_finite() {
        far
    } else {
        from
    }
}

/// From where to where along `out` one of `boxes` is in one of `taken`, or nearer than `gap`.
fn blocked(boxes: &[BBox], out: Vec3, taken: &[BBox], gap: f64) -> Vec<[f64; 2]> {
    let mut blocked: Vec<[f64; 2]> = Vec::new();
    for b in boxes {
        for t in taken {
            let mut span = [f64::NEG_INFINITY, f64::INFINITY];
            for k in 0..3 {
                // The gap is one along the way: beside each other two boxes may be close.
                let gap = gap * out[k].abs() - TOUCH;
                let (low, high) = (t.min[k] - gap - b.max[k], t.max[k] + gap - b.min[k]);
                let [from, to] = if out[k].abs() < 1e-9 {
                    match low < 0.0 && 0.0 < high {
                        true => continue,
                        false => [0.0, 0.0],
                    }
                } else if out[k] > 0.0 {
                    [low / out[k], high / out[k]]
                } else {
                    [high / out[k], low / out[k]]
                };
                span = [span[0].max(from), span[1].min(to)];
            }
            if span[0] < span[1] {
                blocked.push(span);
            }
        }
    }
    blocked
}

fn add(a: Vec3, b: Vec3) -> Vec3 {
    std::array::from_fn(|k| a[k] + b[k])
}

fn sub(a: Vec3, b: Vec3) -> Vec3 {
    std::array::from_fn(|k| a[k] - b[k])
}
