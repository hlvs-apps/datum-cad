//! Taking an assembly apart, piece by piece: who can leave the state it is in
//! ([`Judge`]), and what has left it, in order ([`Dismantling`]).

use super::hardware::{HardwareKind, HardwareStep, StuckHardware};
use super::{
    member_from_pairs, parent_touch, worst, Candidate, LocatedGeom, Mover, OrderSearch, PairMemo,
    PendingPairs, RigidPath,
};
use crate::assembly::AssemblyGraph;
use crate::discharge::Status;
use crate::geom::GeometryBackend;

/// The verdicts of the located search about one body (a member or an item of hardware)
/// leaving a state, by the search it runs.
pub(super) struct Judge {
    /// The pruned search's memos (one per candidate slot) and lazily-built per-body movers.
    pub(super) pruned: Option<Pruned>,
}

pub(super) struct Pruned {
    pub(super) memos: Vec<PairMemo>,
    pub(super) movers: Vec<Option<Mover>>,
    pub(super) pending: PendingPairs,
}

impl Judge {
    pub(super) fn new(geom: &LocatedGeom<'_>, search: OrderSearch) -> Self {
        let bodies = geom.handles.len();
        let slots = geom.cands.iter().map(Vec::len).max().unwrap_or(1);
        Judge {
            pruned: match search {
                OrderSearch::Exhaustive => None,
                OrderSearch::Pruned => Some(Pruned {
                    memos: (0..slots).map(|_| PairMemo::new(bodies)).collect(),
                    movers: vec![None; bodies],
                    pending: PendingPairs::new(bodies),
                }),
            },
        }
    }

    /// Whether `m` can leave the state `present` along one of its ways.
    pub(super) fn status(
        &mut self,
        geom: &LocatedGeom<'_>,
        backend: &mut impl GeometryBackend,
        m: usize,
        present: &[bool],
    ) -> Status {
        let present = &geom.with_own_reference(m, present);
        match &mut self.pruned {
            None => geom.status_exhaustive(backend, m, present),
            Some(p) => geom.status_pruned(
                backend,
                &mut p.memos,
                &mut p.movers,
                &mut p.pending,
                m,
                present,
            ),
        }
    }

    /// The first of `m`'s ways out of the state `present` that is clear.
    pub(super) fn first_clear(
        &mut self,
        geom: &LocatedGeom<'_>,
        backend: &mut impl GeometryBackend,
        m: usize,
        present: &[bool],
    ) -> Option<usize> {
        let present = &geom.with_own_reference(m, present);
        match &mut self.pruned {
            None => geom.first_clear_exhaustive(backend, m, present),
            Some(p) => geom.first_clear_pruned(
                backend,
                &mut p.memos,
                &mut p.movers,
                &mut p.pending,
                m,
                present,
            ),
        }
    }

    /// The verdict of `m`'s way `k` out of the state `present`.
    pub(super) fn along(
        &mut self,
        geom: &LocatedGeom<'_>,
        backend: &mut impl GeometryBackend,
        (m, k): (usize, usize),
        present: &[bool],
    ) -> Status {
        let Some(p) = &mut self.pruned else {
            return geom.status_exhaustive_along(backend, m, k, present);
        };
        if geom.on_its_thread(m, k, present) {
            return Status::Fail;
        }
        let mv = *p.movers[m].get_or_insert_with(|| geom.mover(backend, m));
        let own = geom.to_pass(m, present);
        let seed = match geom.extra[m].press_status(&own) {
            Status::Pass if mv.taint || geom.aboard.turns(m, present) => Status::Indeterminate,
            press => press,
        };
        let pending = &mut p.pending;
        let alone = member_from_pairs(&mut p.memos[k], m, &own, seed, |o| {
            geom.pair_settled(backend, pending, &mv, m, k, o)
        });
        if alone == Status::Fail {
            return alone;
        }
        worst(
            alone,
            geom.status_of_the_load(backend, &mut p.memos[k], (m, k), present),
        )
    }

    /// Forget what is known of the ways of `bodies`.
    pub(super) fn forget(&mut self, bodies: &[usize]) {
        let Some(p) = &mut self.pruned else { return };
        for &m in bodies {
            for memo in &mut p.memos {
                (0..p.movers.len()).for_each(|o| memo.clear(m, o));
            }
            p.movers[m] = None;
            p.pending.map.retain(|&(_, x, _), _| x != m);
        }
    }

    /// The verdict of a way `(m, k)` past `o` alone.
    fn past(
        &mut self,
        geom: &LocatedGeom<'_>,
        backend: &mut impl GeometryBackend,
        way: (usize, usize),
        o: usize,
    ) -> Status {
        let mut pair = vec![false; geom.handles.len()];
        pair[way.0] = true;
        pair[o] = true;
        for &r in geom.aboard.on(way.0) {
            pair[r] = true;
        }
        self.along(geom, backend, way, &pair)
    }

    fn passes(
        &mut self,
        geom: &LocatedGeom<'_>,
        backend: &mut impl GeometryBackend,
        way: (usize, usize),
        o: usize,
    ) -> bool {
        self.past(geom, backend, way, o) == Status::Pass
    }

    /// What of the state `present` is in `m`'s first way out, first of all.
    pub(super) fn in_the_way_of(
        &mut self,
        geom: &LocatedGeom<'_>,
        backend: &mut impl GeometryBackend,
        m: usize,
        present: &[bool],
    ) -> Option<usize> {
        let there = geom.without(m, present);
        let mut others = (0..there.len()).filter(|&o| there[o]);
        others.find(|&o| !self.passes(geom, backend, (m, 0), o))
    }

    /// Whether `x` can leave the state `present`, its own hardware first.
    pub(super) fn leave(
        &mut self,
        geom: &LocatedGeom<'_>,
        backend: &mut impl GeometryBackend,
        x: usize,
        present: &[bool],
    ) -> super::hardware::Leave {
        geom.leave(x, present, &mut |m, state| {
            self.status(geom, backend, m, state)
        })
    }

    /// Hardware that can leave and stands in the way of something the members would let out:
    /// in the mounting order it goes in after that. `None`: no hardware is all that keeps
    /// something in.
    pub(super) fn in_the_way(
        &mut self,
        geom: &LocatedGeom<'_>,
        backend: &mut impl GeometryBackend,
        present: &[bool],
    ) -> Option<usize> {
        let free: Vec<usize> = geom
            .hardware()
            .filter(|&h| present[h])
            .filter(|&h| self.status(geom, backend, h, present) == Status::Pass)
            .collect();
        let waits = |x: &usize| present[*x] && !geom.aboard.goes_along(*x);
        for x in (1..present.len()).filter(waits) {
            let own = geom.fittings(x, present);
            let others: Vec<usize> = free
                .iter()
                .copied()
                .filter(|h| *h != x && !own.contains(h))
                .collect();
            if others.is_empty() {
                continue;
            }
            let mut bare = geom.with_own_reference(x, present);
            for h in geom.hardware().filter(|&h| h != x) {
                bare[h] = false;
            }
            for k in 0..geom.cands[x].len() {
                if self.along(geom, backend, (x, k), &bare) != Status::Pass {
                    continue;
                }
                let blocks = |h: &usize| !self.passes(geom, backend, (x, k), *h);
                if let Some(h) = others.iter().copied().find(blocks) {
                    return Some(h);
                }
            }
        }
        None
    }
}

/// One piece taken out.
#[derive(Clone)]
enum Taken {
    /// A member, and its way when that was one of its candidates.
    Member(usize, Option<usize>),
    Hardware(Box<Fitting>),
}

/// A piece of hardware taken out.
#[derive(Clone)]
struct Fitting {
    h: usize,
    way: Option<usize>,
    /// A panel nut whose part was out: its place is right before that part.
    loose: bool,
    /// It may go in earlier than where it was taken out ([`Dismantling::settle`]).
    movable: bool,
    step: HardwareStep,
}

/// An assembly being taken apart.
pub(super) struct Dismantling<'a> {
    graph: &'a AssemblyGraph,
    parents: &'a [Option<usize>],
    /// What is still in: the members, then the hardware.
    pub(super) present: Vec<bool>,
    /// How many PRESENT members depend on each member (their BFS parent edge touches it): a
    /// member with none is a leaf, preferred for removal so the reversed order lists a part
    /// after the part it mates onto. Kept as counts (decremented on removal) rather than
    /// rescanned per candidate per pass.
    pub(super) dependents: Vec<usize>,
    /// The members taken out, in that order.
    pub(super) removed: Vec<usize>,
    taken: Vec<Taken>,
    /// Where the pieces taken out since the last maneuver begin in `taken`.
    since: usize,
}

impl<'a> Dismantling<'a> {
    pub(super) fn new(
        graph: &'a AssemblyGraph,
        parents: &'a [Option<usize>],
        present: Vec<bool>,
    ) -> Self {
        let n = graph.parts.len();
        let mut dependents = vec![0usize; n];
        for c in 1..n {
            for m in parent_touch(graph, parents, c).into_iter().flatten() {
                if let Some(d) = dependents.get_mut(m) {
                    *d += 1;
                }
            }
        }
        Dismantling {
            graph,
            parents,
            present,
            dependents,
            removed: Vec::new(),
            taken: Vec::new(),
            since: 0,
        }
    }

    /// Leave member `m` out of the search: it is never mounted.
    pub(super) fn leave_out(&mut self, m: usize) {
        self.present[m] = false;
        self.no_step(m);
    }

    /// Member `m` has no step of its own: nobody waits for it.
    pub(super) fn no_step(&mut self, m: usize) {
        for p in parent_touch(self.graph, self.parents, m)
            .into_iter()
            .flatten()
        {
            if let Some(d) = self.dependents.get_mut(p) {
                *d = d.saturating_sub(1);
            }
        }
    }

    /// Member `m` has one after all.
    pub(super) fn a_step(&mut self, m: usize) {
        for p in parent_touch(self.graph, self.parents, m) {
            if let Some(d) = p.and_then(|p| self.dependents.get_mut(p)) {
                *d += 1;
            }
        }
    }

    /// Take member `m` out with what is aboard it, along its candidate way `way` (else some other
    /// one).
    pub(super) fn take(&mut self, geom: &LocatedGeom<'_>, m: usize, way: Option<usize>) {
        self.present = geom.to_pass(m, &self.present);
        self.leave_out(m);
        self.removed.push(m);
        self.taken.push(Taken::Member(m, way));
    }

    /// Take hardware `h` out along its candidate way `way`, `displaced` maneuvers after the
    /// solved pose.
    pub(super) fn take_hardware(
        &mut self,
        geom: &LocatedGeom<'_>,
        h: usize,
        way: usize,
        displaced: usize,
    ) {
        let Candidate {
            axis,
            retraction,
            pre,
        } = geom.cands[h][way];
        let legs = pre.into_iter().chain([(axis, retraction)]).collect();
        self.push(geom, h, Some(way), legs, None, displaced);
    }

    /// [`Self::take_hardware`] of hardware on the bench, whose place in the order is its own.
    pub(super) fn take_bench_hardware(
        &mut self,
        geom: &LocatedGeom<'_>,
        h: usize,
        way: usize,
        displaced: usize,
    ) {
        self.take_hardware(geom, h, way, displaced);
        if let Some(Taken::Hardware(f)) = self.taken.last_mut() {
            f.movable = false;
            f.step.bench = true;
        }
    }

    /// Take hardware `h` out over its `lead` and then along `path`.
    pub(super) fn take_hardware_along(
        &mut self,
        geom: &LocatedGeom<'_>,
        h: usize,
        lead: ([f64; 3], f64),
        path: RigidPath,
        displaced: usize,
    ) {
        self.push(geom, h, None, vec![lead], Some(path), displaced);
    }

    fn push(
        &mut self,
        geom: &LocatedGeom<'_>,
        h: usize,
        way: Option<usize>,
        legs: Vec<([f64; 3], f64)>,
        path: Option<RigidPath>,
        displaced: usize,
    ) {
        let loose = geom.loose(h, &self.present);
        self.present[h] = false;
        let Some(item) = geom.item(h) else { return };
        self.taken.push(Taken::Hardware(Box::new(Fitting {
            h,
            way,
            loose,
            movable: way.is_some() && !loose,
            step: HardwareStep {
                connector: item.connector,
                kind: item.kind,
                members: item.members,
                after: 0,
                bench: false,
                displaced,
                legs,
                engaged: item.engaged,
                path,
            },
        })));
    }

    /// Bring what was taken out since the last maneuver into its mounting order: hardware goes
    /// in as soon as the parts it holds together are in, and later only where it would be in
    /// the way of a part. (Taken out later, it passes at least what it passed before: less is
    /// still there. What leaves before it now has to pass it.) Pieces that go in one after
    /// the other keep their own order ([`LocatedGeom::rank`]) where they do not mind each
    /// other. Called before
    /// a maneuver moves `geom` on, and at the end.
    pub(super) fn settle(
        &mut self,
        geom: &LocatedGeom<'_>,
        judge: &mut Judge,
        backend: &mut impl GeometryBackend,
    ) {
        let taken = &mut self.taken;
        for i in (self.since..taken.len()).rev() {
            let Taken::Hardware(f) = &taken[i] else {
                continue;
            };
            if !f.movable {
                continue;
            }
            let h = f.h;
            let own = geom.item(h).map(|x| x.mounted.clone()).unwrap_or_default();
            let mut to = i;
            for (j, next) in taken.iter().enumerate().skip(i + 1) {
                let (way, member) = match next {
                    Taken::Member(m, Some(k)) if !own.contains(m) => ((*m, *k), true),
                    Taken::Hardware(g) => match g.way {
                        Some(k) => ((g.h, k), false),
                        None => break,
                    },
                    Taken::Member(..) => break,
                };
                if !judge.passes(geom, backend, way, h) {
                    break;
                }
                if member {
                    to = j;
                }
            }
            if to > i {
                let moved = taken.remove(i);
                taken.insert(to, moved);
            }
        }
        // (Taken out in the reverse of the order they go in.)
        for end in (self.since + 1..taken.len()).rev() {
            for i in self.since..end {
                let [Taken::Hardware(a), Taken::Hardware(b)] = &taken[i..i + 2] else {
                    continue;
                };
                let (Some(_), Some(k)) = (a.way, b.way) else {
                    continue;
                };
                if geom.rank(a.h) < geom.rank(b.h)
                    && !(a.loose || b.loose)
                    && a.step.bench == b.step.bench
                    && judge.passes(geom, backend, (b.h, k), a.h)
                {
                    taken.swap(i, i + 1);
                }
            }
        }
        self.since = self.taken.len();
    }

    /// The mounting order of the members, the ground first, and the hardware's steps in it.
    pub(super) fn mounted(&self) -> (Vec<usize>, Vec<HardwareStep>) {
        let mut order = vec![0usize];
        let mut hardware = Vec::new();
        for piece in self.taken.iter().rev() {
            match piece {
                Taken::Member(m, _) => order.push(*m),
                Taken::Hardware(f) => hardware.push(HardwareStep {
                    after: order.len(),
                    ..f.step.clone()
                }),
            }
        }
        (order, hardware)
    }
}

/// Why each piece of hardware still in the state `present` cannot leave it, along its
/// straight way: what its tool or itself runs into. (Read in the mounting order: what keeps
/// it out.)
pub(super) fn stuck_hardware(
    geom: &LocatedGeom<'_>,
    judge: &mut Judge,
    backend: &mut impl GeometryBackend,
    present: &[bool],
) -> Vec<StuckHardware> {
    let names = crate::assembly::member_display_names(geom.design, geom.graph);
    let fitted: Vec<usize> = geom.hardware().filter(|&h| present[h]).collect();
    let mut out = Vec::new();
    for h in fitted {
        let present = &geom.with_own_reference(h, present);
        let Some(item) = geom.item(h) else { continue };
        if judge.status(geom, backend, h, present) == Status::Pass {
            continue;
        }
        // The parts first: hardware in its way could often leave before it.
        let in_way = (0..present.len())
            .filter(|&o| o != h && present[o])
            .filter_map(|o| match judge.past(geom, backend, (h, 0), o) {
                Status::Pass => None,
                st => Some((st != Status::Fail, o)),
            })
            .min();
        let Some((unsure, o)) = in_way else { continue };
        let tool = geom
            .tool_spec(h, o)
            .is_some_and(|spec| geom.swept(backend, &spec) != Status::Pass);
        let what = if tool {
            "the way of its tool"
        } else {
            "its way"
        };
        let (blocker, who) = called(geom, &names, o);
        let shank = !unsure && !tool && geom.shank_hits(backend, h, o);
        let narrow = shank.then(|| geom.narrow_hole(backend, h, o)).flatten();
        out.push(StuckHardware {
            connector: item.connector,
            kind: item.kind,
            blocker,
            why: if let Some([hole, thick]) = narrow {
                format!(
                    "`{}` cannot be put in: its shank is {} mm thick, and {who} leaves it a hole \
                     of only {} mm",
                    item.name,
                    crate::mounting::fmt(thick),
                    crate::mounting::fmt(hole)
                )
            } else if shank {
                format!(
                    "`{}` cannot be put in: {who} has no hole for its shank there, or not one \
                     long and wide enough",
                    item.name
                )
            } else if unsure {
                format!(
                    "`{}` is not shown to go in: {what} past {who} could not be measured",
                    item.name
                )
            } else {
                format!("`{}` cannot be put in: {who} is in {what}", item.name)
            },
        });
    }
    out
}

/// Why hardware `h` cannot leave the state `present`, with the verdict ([`stuck_hardware`]).
pub(super) fn cannot_leave(
    geom: &LocatedGeom<'_>,
    judge: &mut Judge,
    backend: &mut impl GeometryBackend,
    h: usize,
    present: &[bool],
) -> Option<(Status, StuckHardware)> {
    let status = judge.status(geom, backend, h, present);
    let own = geom.item(h)?.connector;
    let mut all = stuck_hardware(geom, judge, backend, present).into_iter();
    Some((status, all.find(|s| s.connector == own)?))
}

/// The bolts of the state `present` that go in nowhere, whatever else is in: not past the two
/// parts they hold themselves, for want of a hole or of room for the tool.
pub(super) fn hopeless_bolts(
    geom: &LocatedGeom<'_>,
    backend: &mut impl GeometryBackend,
    present: &[bool],
) -> Vec<StuckHardware> {
    let mut judge = Judge::new(geom, OrderSearch::Pruned);
    let mut stuck = Vec::new();
    for h in geom.hardware().filter(|&h| present[h]) {
        let bolt = geom.item(h);
        let Some(bolt) = bolt.filter(|i| matches!(i.kind, HardwareKind::Bolt { .. })) else {
            continue;
        };
        let own: Vec<bool> = (0..present.len())
            .map(|x| x == h || bolt.members.contains(&x))
            .collect();
        let found = cannot_leave(geom, &mut judge, backend, h, &own);
        let found = found.filter(|(status, _)| *status == Status::Fail);
        let round = |backend: &mut _| super::advanced::hardware_path(geom, backend, &own).is_some();
        if let Some((_, why)) = found.filter(|_| !round(backend)) {
            stuck.push(why);
        }
    }
    stuck
}

/// Body `o` in words, and its number when it is a member.
pub(super) fn called(
    geom: &LocatedGeom<'_>,
    names: &[String],
    o: usize,
) -> (Option<usize>, String) {
    match (names.get(o), geom.item(o)) {
        (Some(name), _) => (Some(o), format!("`{name}` (part #{o})")),
        (None, Some(other)) => (None, format!("`{}`", other.name)),
        (None, None) => (None, "another part".to_string()),
    }
}

/// What the hardware `h` of one link of a ride (`unit`: the link, what it carries and the
/// hardware between them) runs into in the closed `chain`: put in on the bench, it was judged
/// past its own link alone.
pub(super) fn hits_the_chain(
    geom: &LocatedGeom<'_>,
    backend: &mut impl GeometryBackend,
    h: usize,
    unit: &[usize],
    chain: &[usize],
) -> Option<(Status, StuckHardware)> {
    let item = geom.item(h)?;
    let on_the_chain = |o: &usize| match geom.item(*o) {
        Some(other) => other.mounted.iter().any(|m| chain.contains(m)),
        None => chain.contains(o),
    };
    let (_, st, o) = (0..geom.handles.len())
        .filter(|o| !unit.contains(o) && on_the_chain(o))
        .filter_map(|o| match geom.seated(backend, h, o) {
            Status::Pass => None,
            st => Some((st != Status::Fail, st, o)),
        })
        .min_by_key(|x| (x.0, x.2))?;
    let names = crate::assembly::member_display_names(geom.design, geom.graph);
    let (blocker, who) = called(geom, &names, o);
    let why = match st {
        Status::Fail => format!("`{}` runs into {who} in the closed chain", item.name),
        _ => format!(
            "`{}` is not shown to clear {who} in the closed chain",
            item.name
        ),
    };
    Some((
        st,
        StuckHardware {
            connector: item.connector,
            kind: item.kind,
            blocker,
            why,
        },
    ))
}

/// The worst of the verdicts of the hardware in the state `present`.
pub(super) fn hardware_status(
    geom: &LocatedGeom<'_>,
    judge: &mut Judge,
    backend: &mut impl GeometryBackend,
    present: &[bool],
) -> Status {
    geom.hardware()
        .filter(|&h| present[h])
        .map(|h| judge.status(geom, backend, h, present))
        .fold(Status::Pass, |a, b| match b {
            // (A blocked one says why there is no order; only an open one leaves it open.)
            Status::Indeterminate => worst(a, b),
            _ => a,
        })
}
