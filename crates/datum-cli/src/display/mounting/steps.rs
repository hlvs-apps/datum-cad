//! The steps of a proven order as the viewer shows them.
//!
//! The compiler has recorded the motion of every step where it wrote its sentence
//! ([`datum_core::mounting::moves`]), in terms of members, hardware and springs. Here these
//! become nodes of the scene, and what comes from outside gets a place to come from: along its
//! way, just clear of everything that is there. Nothing here decides which way something goes.
//!
//! What is put together on its own ([`Place::Bench`]) stands where the step that takes it to the
//! machine begins, with room around it for what is still to be put onto it. For a chain that is
//! beside the machine ([`Move::waits`]). A unit that goes onto something else on the bench first (onto
//! a link of a chain) stands where that step begins until then ([`Stage::apart`]).
//!
//! What is not mounted (`reference(…)`) comes with the step that names it and goes where the part
//! it is on goes. On the machine it is in nobody's way: it is the room that stands in. A bought part
//! that has to go on later than the part it is on has a step and moves in it like a part, but it is
//! no body the assembly is made of ([`Stage::bought`]).

use std::collections::{BTreeMap, BTreeSet};

use datum_core::assembly::{connector_is_located, Transform};
use datum_core::insertion::{HardwareKind, HardwareStep};
use datum_core::mounting::moves::{Come, Item, Move, Place, Step as Told, Wait};
use datum_core::mounting_pose::Deliverable;
use datum_core::spring_pose::resolve_poses;
use datum_view_proto::{
    clear_along, clear_beyond, BBox, Key, Mounting, Moved, Pose, QueryError, Step, Track, Way,
};

use super::super::math::{dot, norm, sub};
use super::{internal, Settled, UNPLACED};

type Vec3 = [f64; 3];

/// What comes from outside starts this far from everything else, of the size of all of it.
const GAP: f64 = 0.05;

/// A way through a corner of less than this is straight on: the cosine.
const STRAIGHT: f64 = 1.0 - 1e-6;

/// Two orientations are the same within rounding, radians.
const SAME_TURN: f64 = 1e-6;

/// So many seconds a quarter turn takes, a way from outside, and one as long as the whole
/// assembly. (The viewer decides how long a step takes; these are the shares of what is done in
/// it.)
const QUARTER: f64 = 0.15;
const LEAST: f64 = 0.4;
const WHOLE: f64 = 1.6;

pub(super) fn steps(settled: &Settled<'_>) -> Result<Mounting, QueryError> {
    let told = &settled.instructions.steps;
    let bodies = Bodies::of(settled);
    let mut stage = Stage {
        told,
        size: bodies.size(),
        bodies: &bodies,
        stands: BTreeMap::new(),
        bench: BTreeMap::new(),
        apart: BTreeMap::new(),
        waiting: BTreeSet::new(),
        far: BTreeMap::new(),
        arrives: BTreeMap::new(),
        comes: BTreeMap::new(),
        onto: BTreeMap::new(),
        home: BTreeSet::new(),
        references: (told.iter().flat_map(|s| &s.references))
            .map(|r| r.item)
            .collect(),
        bought: bought(settled),
    };
    let steps = (0..told.len()).map(|i| stage.step(i));
    let steps: Option<Vec<Step>> = steps.collect();
    let steps = steps.ok_or_else(|| internal("a motion of the order is not rigid".into()))?;
    let ways = stage.ways();
    let group_ways = stage.group_ways(settled, &ways);
    let (checked, not_checked) = looked_at(settled);
    Ok(Mounting {
        assembly: settled.assembled.node,
        no_order: None,
        ways,
        group_ways,
        homes: bodies.homes(&stage.stands),
        steps,
        checked,
        not_checked,
    })
}

/// The environment geometry, and the hardware that joins nothing else.
fn bought(settled: &Settled<'_>) -> BTreeSet<Item> {
    let Deliverable { design, graph, .. } = settled.mounted.unwrap_or(settled.emitted);
    let is = |m: usize| m != 0 && design.is_environment(graph.parts[m].shape);
    let members = (0..graph.parts.len()).filter(|&m| is(m));
    let between = graph.edges.iter().filter(|e| is(e.a) && is(e.b));
    let between = between.map(|e| Item::Hardware(e.connector));
    members.map(Item::Member).chain(between).collect()
}

/// What the search has looked at, and what it has not.
fn looked_at(settled: &Settled<'_>) -> (Vec<String>, Vec<String>) {
    let mut checked = vec!["the way in of every part".to_string()];
    let design = &settled.mounted.unwrap_or(settled.emitted).design;
    let hardware = &settled.order.hardware;
    if !hardware.is_empty() {
        checked.push("of every bolt and nut".into());
    }
    // (A nut is turned by hand, for all the search knows.)
    let is_bolt = |h: &HardwareStep| matches!(h.kind, HardwareKind::Bolt { .. });
    if hardware.iter().any(is_bolt) {
        checked.push("room for the tools".into());
    }
    if !settled.order.spring_steps.is_empty() {
        checked.push("the springs' strokes".into());
    }
    let mut not_checked: Vec<String> = ["joints", "loads", "motion"].map(String::from).to_vec();
    let placed = |h: &HardwareStep| {
        let connector = design.connectors.get(h.connector);
        connector.is_some_and(|c| connector_is_located(design, c))
    };
    if !hardware.iter().all(placed) {
        not_checked.push(UNPLACED.into());
    }
    if let Some(pose) = &settled.order.mounting_pose {
        let named = |m: &usize| settled.assembled.names.get(*m).cloned();
        let past: Vec<String> = pose.redrawn.iter().filter_map(named).collect();
        if !past.is_empty() {
            not_checked.push(format!("the last step past {}", past.join(" and ")));
        }
    }
    (checked, not_checked)
}

/// One thing that is mounted, in the scene.
#[derive(Clone, Debug, Default)]
struct Body {
    /// A bolt after its washer.
    nodes: Vec<u32>,
    /// Where it is while it is mounted, seen from where the scene has it.
    home: Pose,
    /// Its boxes there.
    boxes: Vec<BBox>,
}

/// Everything the steps may name.
struct Bodies(BTreeMap<Item, Body>);

impl Bodies {
    /// The steps name everything as the pose they are written at does: another emitted pose has
    /// the same bodies and joints in the same order, under other numbers.
    fn of(settled: &Settled<'_>) -> Self {
        let Settled {
            assembled,
            emitted,
            mounted,
            known,
            ..
        } = settled;
        let there = mounted.unwrap_or(emitted);
        let placed = &assembled.placed;
        let mut out: BTreeMap<Item, Body> = BTreeMap::new();
        let home = |here: Option<Transform>, at: Option<Transform>| match (here, at) {
            (Some(here), Some(at)) if mounted.is_some() => {
                pose(&at.compose(&here.inverse())).unwrap_or_default()
            }
            _ => Pose::STILL,
        };
        let of_member = |m: usize| home(emitted.solved.placement(m), there.solved.placement(m));
        let mut add = |item: Item, nodes: Vec<u32>, home: Pose| {
            if nodes.is_empty() {
                return;
            }
            let boxes = nodes.iter().filter_map(|n| known.boxes.get(n));
            let boxes = boxes.map(|b| home.boxed(b)).collect();
            out.insert(item, Body { nodes, home, boxes });
        };
        for (m, node) in placed.members.iter().enumerate() {
            add(
                Item::Member(m),
                node.iter().copied().collect(),
                of_member(m),
            );
        }
        for (i, e) in there.graph.edges.iter().enumerate() {
            let here = emitted.graph.edges.get(i).map(|e| e.connector);
            let mut fasteners: Vec<_> = placed.fasteners.iter().filter(|f| f.edge == i).collect();
            fasteners.sort_by_key(|f| !f.washer);
            let nuts = placed.nuts.iter().filter(|n| Some(n.connector) == here);
            let nodes = fasteners.iter().map(|f| f.node);
            let nodes = nodes.chain(nuts.map(|n| n.node)).collect();
            add(Item::Hardware(e.connector), nodes, of_member(e.a));
        }
        let (here, at) = (springs(emitted), springs(there));
        for ((site, frame), (site_there, frame_there)) in here.into_iter().zip(at) {
            let nodes = placed.springs.iter().filter(|s| s.site == site);
            let nodes = nodes.map(|s| s.node).collect();
            let home = home(Some(frame), Some(frame_there));
            add(Item::Spring(site_there), nodes, home);
        }
        Bodies(out)
    }

    /// Of all that is `there`.
    fn homes(&self, there: &BTreeMap<Item, Pose>) -> Vec<Moved> {
        let bodies = self.away(there);
        let of = |b: &Body| {
            let pose = b.home;
            let nodes = b.nodes.clone().into_iter();
            nodes.map(move |node| Moved { node, pose })
        };
        let mut homes: Vec<Moved> = bodies.flat_map(of).collect();
        homes.sort_by_key(|m| m.node);
        homes
    }

    /// What is mounted somewhere else than the scene has it.
    fn away<'a>(&'a self, there: &'a BTreeMap<Item, Pose>) -> impl Iterator<Item = &'a Body> {
        let bodies = self.0.iter().filter(|(x, _)| there.contains_key(x));
        bodies.map(|(_, b)| b).filter(|b| !b.home.is_still())
    }

    /// The boxes of `item` when it stands like `pose`.
    fn boxed(&self, item: &Item, pose: Pose) -> impl Iterator<Item = BBox> + '_ {
        let boxes = self.0.get(item).map(|b| b.boxes.as_slice());
        boxes.unwrap_or_default().iter().map(move |b| pose.boxed(b))
    }

    /// The diagonal of all of it.
    fn size(&self) -> f64 {
        let all = self.0.values().flat_map(|b| &b.boxes).copied();
        let all = all.reduce(BBox::joined);
        all.map_or(0.0, |b| norm(sub(b.max, b.min)))
    }
}

/// The springs of a deliverable, by site, with the frame of the seat each goes onto.
pub(super) fn springs(d: &Deliverable<'_>) -> Vec<(usize, Transform)> {
    let poses = resolve_poses(&d.design, &d.graph, &d.solved);
    let coils = poses.elements.iter().map(|p| (p.site.0, p.mount_frames[0]));
    let others = poses.general.iter().map(|p| (p.site.0, p.frames[0]));
    coils.chain(others).collect()
}

/// The mounting as far as it has come.
struct Stage<'a> {
    told: &'a [Told],
    bodies: &'a Bodies,
    size: f64,
    /// Where everything that is there stands, seen from where it is when all is mounted.
    stands: BTreeMap<Item, Pose>,
    /// Where on the bench what is put together there is.
    bench: BTreeMap<Item, Pose>,
    /// Until which step a unit that goes onto something else there stands apart from that, and where.
    apart: BTreeMap<Item, (usize, Pose)>,
    /// What is still there.
    waiting: BTreeSet<Item>,
    /// How far out what comes from outside starts, by step and stage.
    far: BTreeMap<(usize, usize), Far>,
    /// The step and the stage everything comes to the machine in.
    arrives: BTreeMap<Item, (usize, usize)>,
    /// How everything comes: its way out, on the machine or on the bench, from its place next to
    /// what it goes onto.
    comes: BTreeMap<Item, Out>,
    onto: BTreeMap<Item, Item>,
    /// What has been in its place on the machine once: however it moves then is no part of its
    /// way in.
    home: BTreeSet<Item>,
    /// What is there and is not mounted.
    references: BTreeSet<Item>,
    /// What is none of the bodies the assembly is made of, whether a step brings it or not.
    bought: BTreeSet<Item>,
}

/// How far from the machine something is before it comes.
#[derive(Clone, Copy, Debug, Default)]
struct Far {
    /// Along [`Move::from`], and out as [`Wait::out`] says.
    out: f64,
    /// Along [`Wait::beside`], or against it.
    beside: f64,
}

impl Far {
    fn waiting(&self, w: &Wait) -> Option<Pose> {
        let by = |v: Option<Vec3>, far: f64| v.unwrap_or_default().map(|v| v * far);
        let there = pose(&w.pose)?.then(&Pose::shifted(by(w.out, self.out)));
        Some(there.then(&Pose::shifted(by(w.beside, self.beside))))
    }
}

/// A way out of a place.
#[derive(Clone, Debug, PartialEq)]
struct Out {
    /// Where its legs begin, seen from the place; the first one there.
    corners: Vec<Vec3>,
    /// The direction of the last leg.
    out: Vec3,
    /// Where it ends, when it does not lead outside.
    end: Vec3,
    /// It turns, and not like a screw.
    turns: bool,
}

impl Out {
    /// [`Way::first`], before [`Way::out`].
    fn first(&self) -> Vec3 {
        self.corners.last().copied().unwrap_or_default()
    }

    /// Whether these two are the whole way, not only where it leads.
    fn whole(&self) -> bool {
        !self.turns && self.corners.len() <= 2
    }

    /// The way out along `self` and on along `next`.
    fn then(&self, next: &Out) -> Out {
        let on = match next.corners.as_slice() {
            [a, b, ..] => sub(*b, *a),
            _ => next.out,
        };
        let straight = dot(on, self.out) >= STRAIGHT * norm(on);
        let further = next.corners.iter().skip(usize::from(straight));
        let further = further.map(|c| std::array::from_fn(|k| self.end[k] + c[k]));
        Out {
            corners: self.corners.iter().copied().chain(further).collect(),
            out: next.out,
            end: std::array::from_fn(|k| self.end[k] + next.end[k]),
            turns: self.turns || next.turns,
        }
    }
}

/// The boxes everything takes on the bench, seen from its place next to what it goes onto.
type Room = BTreeMap<Item, Vec<BBox>>;

/// A unit that goes onto something else on the bench.
struct Unit {
    /// The step it goes there in.
    until: usize,
    items: BTreeSet<Item>,
    /// Where it stands until then, seen from its place there.
    at: Pose,
    /// What it takes while it is put together, seen as that is.
    room: Room,
}

/// The `room` of `x` with that `at`.
fn boxed_all(room: &Room, x: &Item, at: Pose) -> Vec<BBox> {
    let room = room.get(x).map(Vec::as_slice).unwrap_or_default();
    room.iter().map(|b| at.boxed(b)).collect()
}

/// [`clear_along`] or [`clear_beyond`].
type Clear = fn(&[BBox], Vec3, &[BBox], f64) -> f64;

/// The motion of one item during a step: runs of keys, each with the point it turns about.
type Runs = Vec<(Vec3, Vec<(f64, Pose)>)>;

impl Stage<'_> {
    /// Step `i`; `None` where a motion is not rigid.
    fn step(&mut self, i: usize) -> Option<Step> {
        let told = &self.told[i];
        let on_bench = told.place == Place::Bench;
        if on_bench {
            self.lay_out(i)?;
        }
        let frame = |stage: &Self, item: &Item| match stage.apart.get(item) {
            _ if !on_bench => Pose::STILL,
            Some((until, there)) if i < *until => *there,
            _ => stage.bench.get(item).copied().unwrap_or_default(),
        };
        for r in &told.references {
            let laid = on_bench && self.bench.contains_key(&r.item);
            let laid = laid.then(|| frame(self, &r.item));
            let on = r.onto.and_then(|o| self.stands.get(&o).copied());
            let stands = laid.or(on).unwrap_or_default();
            if laid.is_some() {
                self.waiting.insert(r.item);
            }
            self.stands.insert(r.item, stands);
        }
        for come in &told.brings {
            self.onto.extend(come.onto.map(|o| (come.item, o)));
            self.stands.insert(come.item, frame(self, &come.item));
            if on_bench {
                self.waiting.insert(come.item);
            }
        }
        // A unit from the bench goes to the machine with all that is on it.
        let from_bench = match on_bench {
            true => BTreeSet::new(),
            false => self.waiting.clone(),
        };
        let mut runs: BTreeMap<Item, Runs> = BTreeMap::new();
        let mut time = 0.0;
        for (k, moves) in told.stages.iter().enumerate() {
            let far = match self.far.get(&(i, k)) {
                Some(far) => *far,
                None => {
                    // What comes from outside in a later stage waits there until then.
                    let later = told.stages[k + 1..].iter().flatten();
                    let later = later.filter(|m| m.from.is_some()).flat_map(|m| &m.items);
                    let away = items(moves).chain(later.copied()).collect();
                    let taken = self.on_the_machine(&away);
                    self.begin((i, k), moves, &taken, clear_beyond)?
                }
            };
            let comes = |m: &Move| m.from.is_some() && m.waits.is_empty();
            let arrives = match moves.iter().any(comes) {
                true => time + self.long(far.out),
                false => time,
            };
            let takes = moves
                .iter()
                .map(|m| self.takes(m, far))
                .collect::<Option<Vec<f64>>>()?;
            let ends = arrives + takes.into_iter().fold(0.0, f64::max);
            for m in moves {
                let at = |share: f64| arrives + share * (ends - arrives);
                let waits = m.waits.iter().map(|w| Some((at(w.at), far.waiting(w)?)));
                let ways = m.way.iter().map(|k| Some((at(k.at), pose(&k.pose)?)));
                let mut way = waits.chain(ways).collect::<Option<Vec<(f64, Pose)>>>()?;
                let from = m.from.filter(|_| comes(m));
                if let (Some(from), Some((_, first))) = (from, way.first().copied()) {
                    let start = first.then(&Pose::shifted(from.map(|v| v * far.out)));
                    way.insert(0, (time, start));
                    way[1].0 = arrives;
                }
                let out = out_of(m)?;
                for item in &m.items {
                    let frame = frame(self, item);
                    let mut way: Vec<(f64, Pose)> =
                        way.iter().map(|(t, p)| (*t, p.then(&frame))).collect();
                    if way.is_empty() {
                        let stands = self.stands.get(item).copied().unwrap_or(frame);
                        way.push((time, stands));
                    } else if let Some(out) = &out {
                        // What it goes onto takes it along without changing how it leaves that.
                        let along = self.onto.get(item).is_some_and(|o| {
                            m.items.contains(o) || [item, o].iter().all(|x| from_bench.contains(x))
                        });
                        self.comes_by(*item, out, on_bench || along);
                    }
                    if let Some((_, end)) = way.last() {
                        self.stands.insert(*item, *end);
                        if !on_bench && end.is_still() {
                            self.home.insert(*item);
                        }
                    }
                    // (What only turns in its place there still waits on the bench.)
                    let leaves = out.is_some() || !self.waiting.contains(item);
                    if !on_bench && !m.way.is_empty() && leaves {
                        self.arrives.entry(*item).or_insert((i, k));
                        self.waiting.remove(item);
                    }
                    runs.entry(*item).or_default().push((m.pivot, way));
                }
            }
            time = ends;
        }
        // What is only laid out on the bench does not move, and is not in its place either.
        for come in told.brings.iter().chain(&told.references) {
            let stands = self.stands.get(&come.item).copied().unwrap_or_default();
            if !runs.contains_key(&come.item) && !stands.is_still() {
                runs.insert(come.item, vec![([0.0; 3], vec![(0.0, stands)])]);
            }
        }
        let mut tracks: Vec<Track> = Vec::new();
        if told.place == Place::Travel {
            // Everything back from its home to where the scene has it.
            for body in self.bodies.away(&self.stands) {
                add_track(&mut tracks, &body.nodes, travel(&body.home));
            }
        }
        for (item, runs) in runs {
            let Some(body) = self.bodies.0.get(&item) else {
                continue;
            };
            let known: BTreeSet<u32> = tracks.iter().flat_map(|t| &t.nodes).copied().collect();
            if !body.nodes.iter().any(|n| known.contains(n)) {
                add_track(&mut tracks, &body.nodes, track(runs, time));
            }
        }
        let nodes = |comes: Vec<&Come>| -> Vec<u32> {
            let bodies = comes.iter().filter_map(|c| self.bodies.0.get(&c.item));
            bodies.flat_map(|b| &b.nodes).copied().collect()
        };
        let is_bought = |c: &&Come| self.bought.contains(&c.item);
        let (bought, brings) = told.brings.iter().partition(is_bought);
        Some(Step {
            text: told.text.clone(),
            brings: nodes(brings),
            references: [nodes(told.references.iter().collect()), nodes(bought)].concat(),
            tracks,
        })
    }

    /// `item` has moved in, `out` the other way round: that is its way, or the end of it when it
    /// had not come all the way before (it was put in lifted, and is lowered now), unless it is
    /// `known` already.
    fn comes_by(&mut self, item: Item, out: &Out, known: bool) {
        let settled = known || self.home.contains(&item);
        match self.comes.get_mut(&item) {
            None => {
                self.comes.insert(item, out.clone());
            }
            Some(known) if !settled => {
                *known = out.then(known);
            }
            Some(_) => {}
        }
    }

    /// Find a place on the bench for what step `i` begins to put together.
    fn lay_out(&mut self, i: usize) -> Option<()> {
        let new = self.told[i].brings.iter().map(|c| c.item);
        let Some(item) = new.into_iter().find(|x| !self.bench.contains_key(x)) else {
            return Some(());
        };
        // The step that takes it to the machine, and all it takes there.
        let takes = |(j, step): (usize, &Told)| {
            let of = |m: &Move| !m.way.is_empty() && m.items.contains(&item);
            let k = step.stages.iter().position(|s| s.iter().any(of))?;
            (step.place == Place::Machine).then_some((j, k))
        };
        let later = self.told.iter().enumerate().skip(i + 1);
        let Some((j, k)) = later.into_iter().find_map(takes) else {
            return Some(());
        };
        let moves: &[Move] = &self.told[j].stages[k];
        let group: BTreeSet<Item> = items(moves).collect();
        // Put together apart from everything else, with the room that takes: first the units that go
        // onto it as one.
        let mut units: Vec<Unit> = Vec::new();
        for u in i..j {
            let Some((k, items)) = self.goes_onto(u, &group) else {
                continue;
            };
            let room = self.put_together(i..u, &items, &[])?.1;
            let others: BTreeSet<Item> = group.difference(&items).copied().collect();
            let there = self.put_together(i..u, &others, &units)?.0;
            let taken = there.iter().flat_map(|x| self.bodies.boxed(x, Pose::STILL));
            let moves = &self.told[u].stages[k];
            let far = self.start(moves, &taken.collect::<Vec<_>>(), clear_beyond, &|x, at| {
                boxed_all(&room, x, at)
            })?;
            self.far.insert((u, k), far);
            let first = moves.iter().find_map(|m| Some((m.from?, m.way.first()?)));
            let (from, first) = first?;
            let at = pose(&first.pose)?.then(&Pose::shifted(from.map(|v| v * far.out)));
            units.push(Unit {
                until: u,
                items,
                at,
                room,
            });
        }
        let room = self.put_together(i..j, &group, &units)?.1;
        // What stands on the machine by then, and the ways of what comes to it until then.
        let mut machine = self.on_the_machine(&BTreeSet::new());
        let mut taken = machine.clone();
        for (s, step) in self.told.iter().enumerate().take(j + 1).skip(i) {
            let before = if s == j { k } else { step.stages.len() };
            let on_it = step.stages.iter().enumerate().take(before);
            for (k, moves) in on_it.filter(|_| step.place == Place::Machine) {
                let far = self.begin((s, k), moves, &machine, clear_beyond)?;
                taken.extend(self.swept(moves, far)?.into_iter().map(|x| x.1));
            }
            let brings = step.brings.iter().filter(|_| step.place == Place::Machine);
            machine.extend(brings.flat_map(|c| self.bodies.boxed(&c.item, Pose::STILL)));
        }
        let far = self.start(moves, &taken, clear_beyond, &|x, at| {
            boxed_all(&room, x, at)
        })?;
        self.far.insert((j, k), far);
        // Each where its first move of that step begins: what turns on the unit before it goes was
        // put on it unturned.
        for (s, moves) in self.told[j].stages[..=k].iter().enumerate() {
            for m in moves {
                let Some(first) = m.way.first() else { continue };
                let far = if s == k { far } else { Far::default() };
                let out = m.from.unwrap_or_default().map(|v| v * far.out);
                let frame = match m.waits.first() {
                    Some(waits) => far.waiting(waits)?,
                    None => pose(&first.pose)?.then(&Pose::shifted(out)),
                };
                for x in m.items.iter().filter(|x| group.contains(x)) {
                    self.bench.entry(*x).or_insert(frame);
                }
            }
        }
        for unit in units {
            for x in unit.items {
                let frame = self.bench.get(&x).copied().unwrap_or_default();
                self.apart.insert(x, (unit.until, unit.at.then(&frame)));
            }
        }
        Some(())
    }

    /// The stage of step `u` in which a unit goes onto something else on the bench, and what of the
    /// `group` it is: what it takes there came in steps before.
    fn goes_onto(&self, u: usize, group: &BTreeSet<Item>) -> Option<(usize, BTreeSet<Item>)> {
        let step = &self.told[u];
        let comes = |m: &&Move| m.from.is_some() && !m.way.is_empty();
        let unit = |moves: &Vec<Move>| -> BTreeSet<Item> {
            let own = moves.iter().filter(comes).flat_map(|m| &m.items);
            own.filter(|x| group.contains(x)).copied().collect()
        };
        let k = step.stages.iter().position(|m| !unit(m).is_empty())?;
        let alone = step.place == Place::Bench && step.brings.is_empty();
        alone.then(|| (k, unit(&step.stages[k])))
    }

    /// What of `own` the `steps` put together on the bench, with the `units` that go onto that; and
    /// the room everything takes there: its place, the ways it comes, and where it stood apart before.
    fn put_together(
        &mut self,
        steps: std::ops::Range<usize>,
        own: &BTreeSet<Item>,
        units: &[Unit],
    ) -> Option<(BTreeSet<Item>, Room)> {
        let mut there: BTreeSet<Item> = BTreeSet::new();
        let mut room = Room::new();
        for s in steps {
            let step = &self.told[s];
            let unit = units.iter().find(|u| u.until == s);
            let apart = |x: &Item| units.iter().any(|u| s < u.until && u.items.contains(x));
            let here = |c: &&Come| own.contains(&c.item) && !apart(&c.item);
            let comes = step.brings.iter().any(|c| here(&c));
            if step.place != Place::Bench || !comes && unit.is_none() {
                continue;
            }
            let come = step.references.iter().filter(here).map(|r| r.item);
            let come: BTreeSet<Item> = come.collect();
            for (k, moves) in step.stages.iter().enumerate() {
                let taken = there.iter().chain(&come);
                let taken = taken.flat_map(|x| self.bodies.boxed(x, Pose::STILL));
                let taken: Vec<BBox> = taken.collect();
                let far = match self.far.get(&(s, k)).filter(|_| unit.is_some()) {
                    Some(far) => *far,
                    None => self.begin((s, k), moves, &taken, clear_along)?,
                };
                for (item, way) in self.swept(moves, far)? {
                    room.entry(item).or_default().push(way);
                }
            }
            if let Some(unit) = unit {
                for x in &unit.items {
                    room.entry(*x)
                        .or_default()
                        .extend(boxed_all(&unit.room, x, unit.at));
                }
            }
            let brings = step.brings.iter().map(|c| c.item);
            let unit = unit.iter().flat_map(|u| &u.items).copied();
            for x in come.into_iter().chain(brings).chain(unit) {
                there.insert(x);
                let boxes = self.bodies.boxed(&x, Pose::STILL);
                room.entry(x).or_default().extend(boxes);
            }
        }
        Some((there, room))
    }

    /// The boxes of what is on the machine, but for the `moving`. What waits on the bench is in
    /// nobody's way: it was put where the ways to the machine are free.
    fn on_the_machine(&self, moving: &BTreeSet<Item>) -> Vec<BBox> {
        let there = self.stands.iter();
        let there = there.filter(|(x, _)| !self.references.contains(x));
        let there = there.filter(|(x, _)| !moving.contains(x) && !self.waiting.contains(x));
        there
            .flat_map(|(x, pose)| self.bodies.boxed(x, *pose))
            .collect()
    }

    /// How far out the `moves` of a stage begin, from now on: also clear of the ways of the stages
    /// before it in the same step, during which they wait there.
    fn begin(
        &mut self,
        (i, k): (usize, usize),
        moves: &[Move],
        taken: &[BBox],
        clear: Clear,
    ) -> Option<Far> {
        let mut taken = taken.to_vec();
        for (before, moves) in self.told[i].stages[..k].iter().enumerate() {
            let far = self.far.get(&(i, before)).copied().unwrap_or_default();
            taken.extend(self.swept(moves, far)?.into_iter().map(|x| x.1));
        }
        let own = |item: &Item, pose| self.bodies.boxed(item, pose).collect();
        let far = self.start(moves, &taken, clear, &own)?;
        self.far.insert((i, k), far);
        Some(far)
    }

    /// The boxes around the straight way everything goes from `far` out, down to its end.
    fn swept(&self, moves: &[Move], far: Far) -> Option<Vec<(Item, BBox)>> {
        let mut out = Vec::new();
        for m in moves {
            let (Some(first), Some(last)) = (m.way.first(), m.way.last()) else {
                continue;
            };
            let by = m.from.unwrap_or_default().map(|v| v * far.out);
            let begins = pose(&first.pose)?.then(&Pose::shifted(by));
            for (item, end) in m.items.iter().map(|x| (x, &last.pose)) {
                let ends = self.bodies.boxed(item, pose(end)?);
                let way = self.bodies.boxed(item, begins).chain(ends);
                out.extend(way.reduce(BBox::joined).map(|b| (*item, b)));
            }
        }
        Some(out)
    }

    /// How far out of the first pose of their ways the `moves` from outside begin, all as far:
    /// each clear of `taken`, and past all of it where it waits beside that and comes over it.
    fn start(
        &self,
        moves: &[Move],
        taken: &[BBox],
        clear: Clear,
        boxes: &dyn Fn(&Item, Pose) -> Vec<BBox>,
    ) -> Option<Far> {
        let gap = GAP * self.size;
        let mut out = 0.0_f64;
        // To the one side or the other.
        let mut beside = [0.0_f64; 2];
        for m in moves {
            let own = |there: Pose| -> Vec<BBox> {
                let own = m.items.iter().flat_map(|x| boxes(x, there));
                own.collect()
            };
            if let (Some(from), Some(first)) = (m.from, m.way.first()) {
                out = out.max(clear(&own(pose(&first.pose)?), from, taken, gap));
            }
            for w in &m.waits {
                let own = own(pose(&w.pose)?);
                if let Some(v) = w.out {
                    out = out.max(past(&own, v, taken, gap));
                }
                if let Some(v) = w.beside {
                    beside[0] = beside[0].max(past(&own, v, taken, gap));
                    beside[1] = beside[1].max(past(&own, v.map(|x| -x), taken, gap));
                }
            }
        }
        let [one, other] = beside;
        let beside = if one <= other { one } else { -other };
        Some(Far { out, beside })
    }

    /// So long a way of so many mm takes.
    fn long(&self, mm: f64) -> f64 {
        LEAST + WHOLE * (mm / self.size.max(1e-9)).min(1.0)
    }

    /// And the one of `m` once it has come, or all of it when it waits beside the machine.
    fn takes(&self, m: &Move, far: Far) -> Option<f64> {
        let (mut mm, mut turn) = (0.0, 0.0);
        for pair in m.waits.windows(2) {
            let [a, b] = [far.waiting(&pair[0])?, far.waiting(&pair[1])?];
            mm += norm(sub(b.point(m.pivot), a.point(m.pivot)));
        }
        for pair in m.way.windows(2) {
            let [a, b] = [&pair[0], &pair[1]].map(|k| &k.pose);
            mm += norm(sub(b.apply(m.pivot), a.apply(m.pivot)));
            turn += b.compose(&a.inverse()).axis_angle()?.1;
        }
        if m.waits.is_empty() && m.way.len() < 2 {
            return Some(0.0);
        }
        let turns = turn / std::f64::consts::FRAC_PI_2 * QUARTER;
        Some(turns.max(self.long(mm)))
    }

    /// Everything in the order it comes to the machine, along the way it came: a group with all
    /// that was put onto it on the bench when it goes in.
    fn ways(&self) -> Vec<Way> {
        let mut out: Vec<Way> = Vec::new();
        let mut known: BTreeSet<u32> = BTreeSet::new();
        let comes = self.told.iter().enumerate();
        let comes = comes.flat_map(|(i, s)| s.brings.iter().map(move |c| (i, c)));
        let mut comes: Vec<_> = (comes.filter(|(_, c)| !self.bought.contains(&c.item))).collect();
        comes.sort_by_key(|(i, c)| self.arrives.get(&c.item).copied().unwrap_or((*i, 0)));
        for (_, come) in comes {
            let Some(body) = self.bodies.0.get(&come.item) else {
                continue;
            };
            let mut onto = come.onto.and_then(|o| self.bodies.0.get(&o)?.nodes.last());
            let leaves = self.comes.get(&come.item).filter(|_| !come.fixed);
            let bench = come
                .bench
                .and_then(|b| self.bodies.0.get(&b)?.nodes.first());
            for node in &body.nodes {
                out.push(Way {
                    node: *node,
                    onto: onto.filter(|o| known.contains(o)).copied(),
                    first: leaves.map_or([0.0; 3], Out::first),
                    out: leaves.map(|l| l.out).filter(|_| !known.is_empty()),
                    bench: bench.filter(|b| known.contains(b)).copied(),
                    checked: leaves.is_none_or(Out::whole),
                });
                known.insert(*node);
                onto = Some(node);
            }
        }
        out
    }

    /// The groups of the source that were put together on their own and go in as one.
    fn group_ways(&self, settled: &Settled<'_>, ways: &[Way]) -> Vec<Way> {
        let mut at = settled.known.assemblies.iter();
        let at = at.position(|a| a.node == settled.assembled.node);
        let groups = at.and_then(|i| settled.known.groups.get(i));
        let machine = self.told.iter().filter(|s| s.place == Place::Machine);
        let moves: Vec<&Move> = machine.flat_map(|s| s.stages.iter().flatten()).collect();
        let mut out = Vec::new();
        for g in groups.into_iter().flatten() {
            let bodies: BTreeSet<u32> = g.bodies.iter().copied().collect();
            let as_one = moves.iter().find(|m| {
                let nodes = m.items.iter().filter_map(|x| self.bodies.0.get(x));
                let nodes: BTreeSet<u32> = nodes.flat_map(|b| &b.nodes).copied().collect();
                m.from.is_some() && nodes == bodies
            });
            // (It goes as the first of them, onto which the others were put.)
            let Some(leaves) = as_one.and_then(|m| self.comes.get(m.items.first()?)) else {
                continue;
            };
            let own = ways.iter().filter(|w| bodies.contains(&w.node));
            let mut onto = own.filter_map(|w| w.onto);
            out.push(Way {
                node: g.node,
                onto: onto.find(|o| !bodies.contains(o)),
                first: leaves.first(),
                out: Some(leaves.out),
                checked: leaves.whole(),
                ..Way::default()
            });
        }
        out
    }
}

/// How far `boxes` have to go along the unit vector `out` until all of them are past everything of
/// `taken`, wherever that is, with `gap` between.
fn past(boxes: &[BBox], out: Vec3, taken: &[BBox], gap: f64) -> f64 {
    let ends = |b: &BBox| {
        let sides = (0..3).map(|k| [b.min[k] * out[k], b.max[k] * out[k]]);
        sides.fold([0.0; 2], |[low, high], [a, b]| {
            [low + a.min(b), high + a.max(b)]
        })
    };
    let low = boxes.iter().map(|b| ends(b)[0]);
    let high = taken.iter().map(|b| ends(b)[1]);
    let far = high.fold(f64::NEG_INFINITY, f64::max) + gap - low.fold(f64::INFINITY, f64::min);
    if far.is_finite() {
        far.max(0.0)
    } else {
        0.0
    }
}

fn items(moves: &[Move]) -> impl Iterator<Item = Item> + '_ {
    moves.iter().flat_map(|m| &m.items).copied()
}

/// `None` for one that is not rigid.
fn pose(t: &Transform) -> Option<Pose> {
    let (axis, angle) = t.axis_angle()?;
    Some(Pose {
        shift: t.trans,
        ..Pose::turned(axis.map(|v| v * angle))
    })
}

/// The way out of `m`, read off its way in: the outer `None` where it is not rigid, the inner one
/// for what does not come from anywhere.
fn out_of(m: &Move) -> Option<Option<Out>> {
    let points: Vec<Vec3> = m.way.iter().rev().map(|k| k.pose.apply(m.pivot)).collect();
    let mut turns = false;
    let mut legs: Vec<Vec3> = Vec::new();
    let mut corners: Vec<Vec3> = Vec::new();
    let mut leg = |to: Vec3, at: Vec3| {
        if legs.last().is_none_or(|l| dot(*l, to) < STRAIGHT) {
            legs.push(to);
            corners.push(at);
        }
    };
    for (pair, keys) in points.windows(2).zip(m.way.windows(2).rev()) {
        let along = sub(pair[1], pair[0]);
        let far = norm(along);
        let (axis, angle) = keys[0].pose.compose(&keys[1].pose.inverse()).axis_angle()?;
        let to = along.map(|v| v / far.max(1e-12));
        // A screw comes out with its turns, whether they are shown or not.
        turns |= angle > SAME_TURN && (far < 1e-9 || dot(axis, to).abs() < STRAIGHT);
        if far > 1e-9 {
            leg(to, pair[0]);
        }
    }
    if let (Some(from), Some(last)) = (m.from, points.last()) {
        leg(from, *last);
    }
    let (Some(out), Some(seat), Some(end)) = (legs.last(), points.first(), points.last()) else {
        return Some(None);
    };
    Some(Some(Out {
        corners: corners.iter().map(|c| sub(*c, *seat)).collect(),
        out: *out,
        end: sub(*end, *seat),
        turns,
    }))
}

/// Straight from `home` back to the place in the scene, a quarter turn at a time.
fn travel(home: &Pose) -> (Vec3, Vec<Key>) {
    let back = home.inverse();
    let turned = 2.0 * back.turn[3].abs().min(1.0).acos();
    let steps = (turned / std::f64::consts::FRAC_PI_2 + 0.5).ceil().max(1.0);
    let key = |i: usize| {
        let at = i as f64 / steps;
        let pose = Pose::STILL.toward(&back, at);
        Key { at, pose }
    };
    ([0.0; 3], (0..=steps as usize).map(key).collect())
}

/// One track for all runs of an item, which end at the moment `all`.
fn track(runs: Runs, all: f64) -> (Vec3, Vec<Key>) {
    let turns = |keys: &[(f64, Pose)]| {
        let mut pairs = keys.windows(2);
        pairs.any(|p| turn_between(&p[0].1, &p[1].1) > SAME_TURN)
    };
    let pivot = runs.iter().find(|(_, keys)| turns(keys));
    let pivot = pivot.or(runs.first()).map_or([0.0; 3], |r| r.0);
    let mut out: Vec<Key> = Vec::new();
    let mut push = |time: f64, pose: &Pose| {
        let at = if all > 0.0 {
            (time / all).min(1.0)
        } else {
            0.0
        };
        let there = pose.point(pivot);
        let key = Key {
            at,
            pose: Pose {
                turn: pose.turn,
                shift: sub(there, pivot),
            },
        };
        // (Where one motion ends the next one begins.)
        let last: Option<&Key> = out.last();
        if last.is_none_or(|l| l.at < at || !near(&l.pose, &key.pose)) {
            out.push(key);
        }
    };
    for (own, keys) in &runs {
        let mut before: Option<&(f64, Pose)> = None;
        for key in keys {
            if let Some((t, from)) = before.filter(|_| *own != pivot) {
                // About another point the pivot of the track goes round: near enough in steps.
                let steps = (turn_between(from, &key.1).to_degrees() / 2.0).ceil();
                for i in 1..steps as usize {
                    let share = i as f64 / steps;
                    let about = |p: &Pose| Pose {
                        turn: p.turn,
                        shift: sub(p.point(*own), *own),
                    };
                    let mid = about(from).toward(&about(&key.1), share);
                    let mid = Pose::about(*own, mid.turn, mid.shift);
                    push(t + (key.0 - t) * share, &mid);
                }
            }
            push(key.0, &key.1);
            before = Some(key);
        }
    }
    (pivot, out)
}

/// The same but for rounding.
fn near(a: &Pose, b: &Pose) -> bool {
    norm(sub(a.shift, b.shift)) < 1e-9 && turn_between(a, b) < SAME_TURN
}

/// The angle between two poses.
fn turn_between(a: &Pose, b: &Pose) -> f64 {
    let dot: f64 = (0..4).map(|k| a.turn[k] * b.turn[k]).sum();
    if a.turn == b.turn {
        return 0.0;
    }
    2.0 * dot.abs().min(1.0).acos()
}

/// What moves alike is one track.
fn add_track(tracks: &mut Vec<Track>, nodes: &[u32], (pivot, keys): (Vec3, Vec<Key>)) {
    let same = tracks.iter_mut();
    let same = same
        .into_iter()
        .find(|t| t.pivot == pivot && t.keys == keys);
    match same {
        Some(track) => track.nodes.extend(nodes),
        None => tracks.push(Track {
            nodes: nodes.to_vec(),
            pivot,
            keys,
        }),
    }
}
