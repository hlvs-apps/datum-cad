//! What is BOUGHT and fixed to a part goes where that part goes, and is in the way wherever that is.
//!
//! Environment geometry (`reference(…)`, an import in a mechanism design) is never mounted, so no
//! step says when it goes on. What stays where it is on a part ([`stays_on`]: glue, `attach`, a
//! bolt, a nut, a printed screw, a pocket it is nested in; directly or through more of it) is taken
//! to be on that part from the start: it is ABOARD. In the search's states an aboard body is
//! `present` as long as its part is, an obstacle like any other body, but nothing takes it out by
//! itself: it moves along with its part ([`LocatedGeom::along`]), in every step the searches know.
//! So every place that asks what moves asks [`LocatedGeom::with_hardware`] or
//! [`LocatedGeom::along`], and every place that asks what is in the way reads `present`.
//!
//! Fixed to several parts it goes along with the one nearest to the ground, and the others go onto
//! it like onto a part. But where it joins parts that are held without it (a bridge over two walls),
//! it is on none of them: it is a part like the others, with a step of its own.
//!
//! What stands without being fixed to a part is left out of the search: a workpiece that rests
//! somewhere, and the place the machine stands in with what is drawn there for one pose (the field, a
//! string). A design `attach`es that to the GROUND part, or mounts the ground part through it like
//! through a panel. A bought part on the ground part is glued, nested or bolted there, and counts.
//! Where the ground part is screwed to it, nothing tells a motor with tapped holes from a table under
//! the machine: it counts, and where the machine goes together without it alone, that is said, and
//! the order stays undecided ([`Aboard::without_the_place`]).
//!
//! The search with springs leaves out a plate that several parts stand on as well, fixed to them by
//! anything but `attach`: it would have to get every part of the machine past that.
//!
//! Where nothing gets out with all of it aboard, a bought part may still go on later than its part,
//! or the part be led out from under it: it is taken for a part like the others then
//! ([`set_apart_where_it_helps`]) and has a step of its own. A bought part that turns with a printed
//! screw is not followed round, so such a step is INDETERMINATE.

use super::hardware::Hardware;
use super::threading::{fixes, joined};
use super::{
    box_union, worst, Handle, InsertionOrder, Judge, LocatedGeom, OrderOutcome, PairMemo, SweepSpec,
};
use crate::assembly::{AssemblyEdge, AssemblyGraph};
use crate::discharge::Status;
use crate::geom::{BBox, GeometryBackend, GeometryResult};
use crate::ir::{ConnectorKind, Design};
use std::collections::BTreeSet;

/// Which environment geometry is aboard which part. One entry per body, the hardware included.
#[derive(Clone, Default)]
pub(super) struct Aboard {
    /// What goes along with a member, by member.
    on: Vec<Vec<usize>>,
    /// The part a body goes along with, by body.
    of: Vec<Option<usize>>,
    /// Whether a member is left out of the search: environment geometry that is not aboard.
    stands: Vec<bool>,
    /// The printed screws: `(the part that turns, the other one)`.
    turning: Vec<[usize; 2]>,
    /// How many connectors every member is away from the ground.
    depth: Vec<usize>,
    /// What the ground part is screwed to, and what is on that: the place the machine stands in,
    /// maybe.
    under_the_ground: Vec<usize>,
}

/// Whether the member `x` of `e` stays where it is on the other one: `e` holds it, or it sits in a
/// pocket of that. (What only lies there, turns or slides does not.)
fn stays_on(design: &Design, e: &AssemblyEdge, x: usize) -> bool {
    let kind = design.connectors.get(e.connector).map(|c| c.kind);
    fixes(design, e)
        || match kind {
            Some(ConnectorKind::Nested) => x == e.b,
            Some(ConnectorKind::Dovetail { .. }) => true,
            _ => false,
        }
}

/// Whether `e` keeps two bodies in one place to each other ([`stays_on`]).
fn as_one(design: &Design, e: &AssemblyEdge) -> bool {
    stays_on(design, e, e.a) || stays_on(design, e, e.b)
}

/// The bought bodies counted in one search.
#[derive(Clone, Copy, PartialEq)]
pub(super) enum Count {
    /// On their parts.
    Aboard,
    /// Every one with a step of its own ([`Aboard::all_apart`]).
    Apart,
    /// [`Aboard::without_the_place`].
    WithoutThePlace,
}

impl Aboard {
    /// [`Self::read`], with the bought bodies `count`ed so.
    pub(super) fn counted(design: &Design, graph: &AssemblyGraph, count: Count) -> Aboard {
        let read = Aboard::read(design, graph);
        match count {
            Count::Aboard => read,
            Count::Apart => read.all_apart(design, graph),
            Count::WithoutThePlace => read.without_the_place(),
        }
    }

    pub(super) fn read(design: &Design, graph: &AssemblyGraph) -> Aboard {
        let n = graph.parts.len();
        let env = |m: usize| m != 0 && design.is_environment(graph.parts[m].shape);
        let with_springs = !design.spring_sites.is_empty();
        let mut read = Aboard {
            on: vec![Vec::new(); n],
            of: vec![None; n],
            stands: vec![false; n],
            turning: Vec::new(),
            depth: depths(graph),
            under_the_ground: Vec::new(),
        };
        let mut seen = vec![false; n];
        for start in (1..n).filter(|&m| env(m)) {
            if seen[start] {
                continue;
            }
            let body = joined(graph, &[start], &env, &|e, _| as_one(design, e));
            let ties = graph.edges.iter();
            let ties = ties.flat_map(|e| [(e, e.a, e.b), (e, e.b, e.a)]);
            let ties = ties.filter(|(e, from, _)| stays_on(design, e, *from));
            let mut attached: Vec<usize> = Vec::new();
            let mut is_the_place = false;
            let mut under_the_ground = false;
            let mut holders: Vec<usize> = Vec::new();
            let mut fixed_to: BTreeSet<usize> = BTreeSet::new();
            for (e, _, to) in ties.filter(|(_, from, to)| body[*from] && !body[*to]) {
                holders.push(to);
                if fixes(design, e) {
                    fixed_to.insert(to);
                }
                match design.connectors.get(e.connector).map(|c| c.kind) {
                    Some(ConnectorKind::Attach) => {
                        attached.push(to);
                        is_the_place |= to == 0;
                    }
                    // (The first one is the panel, or has the thread: the other goes onto it.)
                    Some(ConnectorKind::PanelMount) => is_the_place |= to == 0 && e.b == 0,
                    Some(ConnectorKind::Bolted { .. } | ConnectorKind::BoltedWithWasher { .. }) => {
                        under_the_ground |= to == 0 && e.b == 0
                    }
                    _ => {}
                }
            }
            // (A part it only holds itself, a horn on a servo, says nothing about where it is.)
            let held = joined(graph, &[0], &|k| !body[k], &|_, _| true);
            holders.sort_unstable();
            holders.dedup();
            let between = holders.iter().filter(|&&h| held[h]).count() > 1;
            let carries_several = fixed_to.iter().filter(|&&h| held[h]).count() > 1;
            let stands = is_the_place
                || holders.is_empty()
                || carries_several && with_springs && attached.is_empty();
            // (Where the ground part is the field, that is the place.)
            if under_the_ground && !stands && !design.is_environment(graph.parts[0].shape) {
                let all = (start..n).filter(|&m| body[m]);
                read.under_the_ground.extend(all);
            }
            let owner = read.nearest(&holders).filter(|_| !stands);
            for m in (start..n).filter(|&m| body[m]) {
                seen[m] = true;
                read.of[m] = owner;
                read.stands[m] = owner.is_none();
                if let Some(owner) = owner {
                    read.on[owner].push(m);
                }
            }
            if between && !stands {
                let body: Vec<usize> = (start..n).filter(|&m| body[m]).collect();
                read.set_apart(&body);
            }
        }
        for (turns, _, connector) in crate::mechanism::screwed_members(design, graph) {
            let mut edges = graph.edges.iter();
            if let Some(e) = edges.find(|e| e.connector == connector) {
                read.turning
                    .push([turns, if e.a == turns { e.b } else { e.a }]);
            }
        }
        read
    }

    /// The one of `members` nearest to the ground.
    fn nearest(&self, members: &[usize]) -> Option<usize> {
        let members = members.iter().copied();
        members.min_by_key(|&m| (self.depth[m], m))
    }

    /// The names of [`Self::under_the_ground`], in words. `None`: there is none.
    pub(super) fn maybe_the_place(&self, design: &Design, graph: &AssemblyGraph) -> Option<String> {
        let names = crate::assembly::member_display_names(design, graph);
        let all = self.under_the_ground.iter();
        let all: Vec<String> = all
            .map(|&m| crate::assembly::member_in_words(&names, m))
            .collect();
        (!all.is_empty()).then(|| crate::mounting::and_list(&all))
    }

    /// Take [`Self::under_the_ground`] for the place the machine stands in, and leave it out.
    fn without_the_place(mut self) -> Aboard {
        for m in std::mem::take(&mut self.under_the_ground) {
            if let Some(owner) = self.of[m].take() {
                self.on[owner].retain(|&k| k != m);
            }
            self.stands[m] = true;
        }
        self
    }

    /// What is aboard, by the bodies that go along together.
    fn clusters(&self, design: &Design, graph: &AssemblyGraph) -> Vec<Vec<usize>> {
        let mut out = Vec::new();
        let mut seen = vec![false; self.of.len()];
        for m in 0..self.of.len() {
            if self.of[m].is_none() || seen[m] {
                continue;
            }
            let aboard = |k: usize| self.of[k] == self.of[m];
            let body = joined(graph, &[m], &aboard, &|e, _| as_one(design, e));
            let body: Vec<usize> = (0..body.len()).filter(|&k| body[k]).collect();
            body.iter().for_each(|&k| seen[k] = true);
            out.push(body);
        }
        out
    }

    /// The hardware between two bodies that go along together goes along as well: each piece is
    /// made one body with the first of them.
    pub(super) fn bolt_together(
        &self,
        hardware: &[Hardware],
        (handles, boxes): (&mut [Handle], &mut [BBox]),
        backend: &mut impl GeometryBackend,
    ) -> GeometryResult<()> {
        for h in hardware {
            let [a, b] = h.members;
            if !(self.goes_along(a) && self.goes_along(b) && self.part(a) == self.part(b)) {
                continue;
            }
            // (One that could not be measured leaves the whole order undecided.)
            for (solid, bounds) in h.pieces.iter().filter_map(|p| p.solid) {
                handles[a] = backend.compound(&[handles[a], solid])?;
                boxes[a] = box_union(&[boxes[a], bounds], &[0, 1]);
            }
        }
        Ok(())
    }

    /// The part `m` is, or goes along with; `None`: it stands, or it is no member.
    pub(super) fn part(&self, m: usize) -> Option<usize> {
        match self.of.get(m)? {
            Some(owner) => Some(*owner),
            None => (!self.stands[m]).then_some(m),
        }
    }

    /// The parts the hardware between `members` joins. None: nobody puts it in. (Between two that
    /// are bought and go together it is a piece of them.)
    pub(super) fn joins(&self, members: [usize; 2]) -> Vec<usize> {
        let bought = |m: &usize| self.goes_along(*m) || self.stands(*m);
        let [a, b] = members.map(|m| self.part(m));
        if a == b && members.iter().all(bought) {
            return Vec::new();
        }
        let mut parts: Vec<usize> = [a, b].into_iter().flatten().collect();
        parts.dedup();
        parts
    }

    /// Whether member `m` is environment geometry that is left out of the search.
    pub(super) fn stands(&self, m: usize) -> bool {
        self.stands.get(m).copied().unwrap_or(false)
    }

    /// Whether `x` goes along with a part, and has no step of its own.
    pub(super) fn goes_along(&self, x: usize) -> bool {
        self.of.get(x).is_some_and(Option::is_some)
    }

    /// The bodies that go along with `x`, whether they are in or not.
    pub(super) fn on(&self, x: usize) -> &[usize] {
        self.on.get(x).map_or(&[], Vec::as_slice)
    }

    /// What is aboard a part in the state `present`.
    pub(super) fn all_present(&self, present: &[bool]) -> Vec<usize> {
        let aboard = (0..self.of.len()).filter(|&m| self.goes_along(m));
        aboard.filter(|&m| present[m]).collect()
    }

    /// Whether anything is aboard a part.
    pub(super) fn any(&self) -> bool {
        self.of.iter().any(Option::is_some)
    }

    /// Take the bodies of a cluster for a part like the others: the one nearest to the ground, and
    /// the others go along with that. Which one it is.
    fn set_apart(&mut self, cluster: &[usize]) -> Option<usize> {
        let first = self.nearest(cluster)?;
        for &m in cluster {
            if let Some(owner) = self.of[m].take() {
                self.on[owner].retain(|&k| k != m);
            }
            if m != first {
                self.of[m] = Some(first);
                self.on[first].push(m);
            }
        }
        Some(first)
    }

    /// Every bought part with a step of its own.
    fn all_apart(mut self, design: &Design, graph: &AssemblyGraph) -> Aboard {
        for cluster in self.clusters(design, graph) {
            self.set_apart(&cluster);
        }
        self
    }

    /// Every member's box with what goes along with it.
    pub(super) fn reach(&self, boxes: &[BBox]) -> Vec<BBox> {
        let mut out = boxes.to_vec();
        for (m, on) in self.on.iter().enumerate().filter(|(_, on)| !on.is_empty()) {
            let all: Vec<usize> = std::iter::once(m).chain(on.iter().copied()).collect();
            out[m] = box_union(boxes, &all);
        }
        out
    }

    /// Whether something aboard would turn when `m` leaves the state `present`: `m` or its mate in
    /// a printed screw turns, and carries it.
    pub(super) fn turns(&self, m: usize, present: &[bool]) -> bool {
        self.turning.iter().any(|&[turns, mate]| {
            (m == turns && present[mate] || m == mate && present[turns])
                && self.on(turns).iter().any(|&r| present[r])
        })
    }
}

/// The bought parts that every way in was checked with, by the part they are on. `mounted`: what
/// has a step of its own in the order. (Not those that are merely `attach`ed: that may be the room a
/// plug needs, and nobody puts it there.)
pub(crate) fn on_the_parts(
    design: &Design,
    graph: &AssemblyGraph,
    mounted: &dyn Fn(usize) -> bool,
) -> Vec<Vec<usize>> {
    if !super::along_the_mates(design) {
        // (Along `+Z` a bought part goes in like the others.)
        return vec![Vec::new(); graph.parts.len()];
    }
    let mut aboard = Aboard::read(design, graph);
    for cluster in aboard.clusters(design, graph) {
        if cluster.iter().any(|&m| mounted(m)) {
            aboard.set_apart(&cluster);
        }
    }
    let fastened = |k: usize| {
        let mut ties = graph.edges.iter().filter(|e| e.a == k || e.b == k);
        ties.any(|e| {
            let kind = design.connectors.get(e.connector).map(|c| c.kind);
            kind != Some(ConnectorKind::Attach) && stays_on(design, e, k)
        })
    };
    let each = aboard.on.iter_mut();
    each.for_each(|on| on.retain(|&k| fastened(k)));
    aboard.on
}

/// How many connectors every member is away from the ground (unjoined ones last).
fn depths(graph: &AssemblyGraph) -> Vec<usize> {
    let mut depth = vec![usize::MAX; graph.parts.len()];
    let mut next: Vec<usize> = (0..graph.parts.len().min(1)).collect();
    let mut at = 0;
    while !next.is_empty() {
        for m in std::mem::take(&mut next) {
            if depth[m] != usize::MAX {
                continue;
            }
            depth[m] = at;
            let edges = graph.edges.iter().filter(|e| e.a == m || e.b == m);
            next.extend(edges.map(|e| if e.a == m { e.b } else { e.a }));
        }
        at += 1;
    }
    depth
}

impl InsertionOrder {
    /// This verdict of a machine that would go together if `place`, which the ground part is screwed
    /// to, were not there: undecided, as it may be the place that stands in.
    pub(super) fn but_for(self, place: &str) -> InsertionOrder {
        InsertionOrder {
            outcome: OrderOutcome::Indeterminate,
            detail: format!(
                "insertion order is indeterminate: there is one only without {place}, which the \
                 ground part is screwed to: as a part of the machine it is in the way. If it is the \
                 place the machine stands in, `attach` it to the ground part ({})",
                self.detail
            ),
            chain_diagnostics: Vec::new(),
            ..self
        }
    }
}

impl LocatedGeom<'_> {
    /// What goes along when `x` leaves the state `present`.
    pub(super) fn along(&self, x: usize, present: &[bool]) -> Vec<usize> {
        let on = self.aboard.on(x).iter().copied();
        on.filter(|&r| present[r]).collect()
    }

    /// The state `present` without what goes along with `x`: what `x` has to pass.
    pub(super) fn to_pass(&self, x: usize, present: &[bool]) -> Vec<bool> {
        let mut out = present.to_vec();
        for &r in self.aboard.on(x) {
            out[r] = false;
        }
        out
    }

    /// The state `present` once `x` has left it, with what goes along.
    pub(super) fn without(&self, x: usize, present: &[bool]) -> Vec<bool> {
        let mut out = self.to_pass(x, present);
        out[x] = false;
        out
    }

    /// The two parts that connector edge `e` fastens into one unit in the state `present`: its
    /// members, or what those go along with.
    pub(super) fn fastened(&self, e: &AssemblyEdge, present: &[bool]) -> Option<[usize; 2]> {
        let kind = self.design.connectors.get(e.connector)?.kind;
        // (`attach` only fastens what is bought and no part of the place.)
        let stands = self.aboard.stands(e.a) || self.aboard.stands(e.b);
        let fastens = match kind {
            ConnectorKind::Attach => !stands,
            kind => super::binds(kind),
        };
        let there = present[e.a] && present[e.b] && self.joined(e, present);
        let [a, b] = [e.a, e.b].map(|m| self.aboard.part(m).unwrap_or(m));
        (fastens && there && a != b).then_some([a, b])
    }

    /// The parts fastened to `m` in the state `present` ([`Self::fastened`]).
    pub(super) fn fastened_to(&self, m: usize, present: &[bool]) -> Vec<usize> {
        let edges = self.graph.edges.iter();
        let pairs = edges.filter_map(|e| self.fastened(e, present));
        pairs
            .filter_map(|[a, b]| match (a == m, b == m) {
                (true, _) => Some(b),
                (_, true) => Some(a),
                _ => None,
            })
            .collect()
    }

    /// The part that member `c` is mounted onto: the other end of its edge towards the ground
    /// (`parents`), or what that goes along with.
    pub(super) fn leans_on(&self, parents: &[Option<usize>], c: usize) -> Option<usize> {
        let e = self.graph.edges.get((*parents.get(c)?)?)?;
        let onto = self.aboard.part(if e.a == c { e.b } else { e.a })?;
        (onto != c).then_some(onto)
    }

    /// Whether one of `steps` is mounted onto `m`.
    pub(super) fn has_dependents(
        &self,
        parents: &[Option<usize>],
        steps: &[usize],
        m: usize,
    ) -> bool {
        steps.iter().any(|&c| self.leans_on(parents, c) == Some(m))
    }

    /// `members` with everything that is aboard them.
    pub(super) fn with_load(&self, members: &[usize]) -> Vec<usize> {
        let load = members.iter().flat_map(|&m| self.aboard.on(m));
        members.iter().chain(load).copied().collect()
    }

    /// The members in the state `present` that have a step of their own, the ground left out.
    pub(super) fn steps(&self, present: &[bool]) -> Vec<usize> {
        let members = 1..self.graph.parts.len();
        let steps = members.filter(|&m| present[m] && !self.aboard.goes_along(m));
        steps.collect()
    }

    /// Whether `m` is a bought part with a step of its own. Those are tried first, so that they go
    /// on as late as they can: the machine is put together before it is set on its plate.
    pub(super) fn bought(&self, m: usize) -> bool {
        let part = self.graph.parts.get(m);
        let own = !self.aboard.goes_along(m) && !self.aboard.stands(m);
        own && part.is_some_and(|p| self.design.is_environment(p.shape))
    }

    /// How `r` moves along with `lead`: straight, after the turn into its seat `lead` makes.
    pub(super) fn mover_along(
        &self,
        backend: &mut impl GeometryBackend,
        r: usize,
        lead: usize,
    ) -> super::Mover {
        let mut mv = super::Mover {
            moving: self.handles[r],
            bbox: self.sboxes[r],
            taint: false,
            twist: None,
            carved_partner: None,
        };
        if let super::JointMotion::Keyed { axis, loc, angle } = &self.motions[lead] {
            self.turn(backend, &mut mv, r, (*axis, *loc, *angle));
        }
        mv
    }

    /// The verdict of what goes along with `m` on its way `k` out of the state `present`, each
    /// body judged past every other one there as a part of its own is. `memo`: the pair verdicts of
    /// that slot; the rows of what is aboard are about the ways of its part.
    pub(super) fn status_of_the_load(
        &self,
        backend: &mut impl GeometryBackend,
        memo: &mut PairMemo,
        (m, k): (usize, usize),
        present: &[bool],
    ) -> Status {
        let load = self.along(m, present);
        if load.is_empty() {
            return Status::Pass;
        }
        let there = self.without(m, present);
        let mut status = Status::Pass;
        for r in load {
            let mv = self.mover_along(backend, r, m);
            let taint = if mv.taint {
                Status::Indeterminate
            } else {
                Status::Pass
            };
            let row = self.row_verdict(backend, memo, r, &there, taint, &|o| {
                self.specs_along(&mv, r, (m, k), o)
            });
            status = worst(status, row);
            if status == Status::Fail {
                break;
            }
        }
        status
    }

    /// [`Self::status_of_the_load`] of the exhaustive reference search: every sample by the kernel.
    pub(super) fn status_of_the_load_exhaustive(
        &self,
        backend: &mut impl GeometryBackend,
        (m, k): (usize, usize),
        present: &[bool],
    ) -> Status {
        let there = self.without(m, present);
        let mut status = Status::Pass;
        for r in self.along(m, present) {
            let mv = self.mover_along(backend, r, m);
            if mv.taint {
                status = worst(status, Status::Indeterminate);
            }
            for o in (0..there.len()).filter(|&o| there[o]) {
                let pair = self.specs_along(&mv, r, (m, k), o);
                let turn = pair.twist.map_or(Status::Pass, |t| t.status(backend));
                status = worst(status, turn);
                status = worst(status, self.every_sample(backend, &pair.sweeps));
                if status == Status::Fail {
                    return status;
                }
            }
        }
        status
    }

    /// The worst of the `sweeps`, each at every sample by the kernel, up to the first collision.
    pub(super) fn every_sample(
        &self,
        backend: &mut impl GeometryBackend,
        sweeps: &[SweepSpec],
    ) -> Status {
        let mut status = Status::Pass;
        for spec in sweeps {
            let swept = match spec.from.build(backend) {
                Ok(moving) => super::sweep_overlap_status(
                    backend,
                    moving,
                    spec.axis,
                    spec.travel,
                    spec.samples,
                    &[spec.stat],
                    &[spec.excused],
                    false,
                    spec.allowance,
                ),
                Err(()) => Status::Indeterminate,
            };
            status = worst(status, swept);
            if status == Status::Fail {
                break;
            }
        }
        status
    }

    /// The state `left` of parts alone with what is aboard those that are in.
    pub(super) fn loaded(&self, left: &[bool]) -> Vec<bool> {
        let mut out = left.to_vec();
        for m in (0..self.graph.parts.len()).filter(|&m| left[m]) {
            for &r in self.aboard.on(m) {
                out[r] = true;
            }
        }
        out
    }
}

/// Take every bought part in the state `present` for a part like the others, and the hardware on it
/// for that part's: which ones have a step of their own now. (What `judge` knew of their ways was
/// about their part's.)
pub(super) fn set_all_apart(
    geom: &mut LocatedGeom<'_>,
    judge: &mut Judge,
    present: &[bool],
) -> Vec<usize> {
    let clusters = geom.aboard.clusters(geom.design, geom.graph).into_iter();
    let clusters: Vec<Vec<usize>> = clusters.filter(|c| present[c[0]]).collect();
    let mut steps = Vec::new();
    for cluster in clusters {
        steps.extend(geom.aboard.set_apart(&cluster));
        judge.forget(&cluster);
    }
    geom.rebind_hardware();
    steps
}

/// Nothing leaves the state `present`, in which the member `stays` does whatever happens. Where that
/// is for a bought part that goes along with its part, and either of the two could leave without the
/// other, it is a part like the others from here on: which one.
pub(super) fn set_apart_where_it_helps(
    geom: &mut LocatedGeom<'_>,
    judge: &mut Judge,
    backend: &mut impl GeometryBackend,
    (stays, present): (usize, &[bool]),
) -> Option<usize> {
    for cluster in geom.aboard.clusters(geom.design, geom.graph) {
        let part = geom.aboard.part(cluster[0]);
        let Some(part) = part.filter(|_| present[cluster[0]]) else {
            continue;
        };
        let before = (geom.aboard.clone(), geom.items.clone());
        let Some(bought) = geom.aboard.set_apart(&cluster) else {
            continue;
        };
        geom.rebind_hardware();
        judge.forget(&cluster);
        if frees(geom, judge, backend, (stays, present), (part, bought)) {
            return Some(bought);
        }
        (geom.aboard, geom.items) = before;
        judge.forget(&cluster);
    }
    None
}

/// Whether `part` gets out from under the `bought` one that was on it, or something gets out once
/// that is off.
fn frees(
    geom: &LocatedGeom<'_>,
    judge: &mut Judge,
    backend: &mut impl GeometryBackend,
    (stays, present): (usize, &[bool]),
    (part, bought): (usize, usize),
) -> bool {
    let mut out = |m: usize, state: &[bool]| {
        let leave = judge.leave(geom, backend, m, state);
        (leave.status == Status::Pass).then(|| geom.without(m, &leave.left))
    };
    if part != stays && out(part, present).is_some() {
        return true;
    }
    out(bought, present).is_some_and(|left| {
        let mut others = geom.steps(&left).into_iter().filter(|&m| m != stays);
        others.any(|m| out(m, &left).is_some())
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The servo is member 3, 1 an arm that stands on the `base` by itself, 2 a horn.
    fn machine(base: &str, joins: &str) -> (Design, AssemblyGraph) {
        let src = format!(
            "struct S {{ d: Length }}
             fn main() {{
                 process fdm;
                 let m = cylinder(3mm, 1mm, datum_z());
                 let base = {base}(box(40mm, 40mm, 4mm));
                 let arm = move(box(10mm, 10mm, 20mm), 0mm, 0mm, 4mm);
                 let horn = move(box(4mm, 4mm, 4mm), 20mm, 20mm, 14mm);
                 let servo = reference(move(box(10mm, 10mm, 10mm), 20mm, 20mm, 4mm));
                 provide(base.s, S {{ d: 3mm }}, m);
                 provide(arm.s, S {{ d: 3mm }}, m);
                 provide(horn.s, S {{ d: 3mm }}, m);
                 provide(servo.s, S {{ d: 3mm }}, m);
                 glue(provide(base.arm, S {{ d: 3mm }}, m), provide(arm.base, S {{ d: 3mm }}, m));
                 {joins}
                 emit assembly(base, arm, horn, servo);
             }}"
        );
        let compiled = crate::pipeline::compile(&src);
        assert!(compiled.accepted(), "{:?}", compiled.diagnostics);
        let design = compiled.design.expect("a design");
        let graph = crate::assembly::build_graph(&design);
        (design, graph)
    }

    /// Which part the servo goes along with, itself where it has a step of its own: `None` where it
    /// is left out.
    fn servo_is_on(base: &str, joins: &str) -> Option<usize> {
        let (design, graph) = machine(base, joins);
        let aboard = Aboard::read(&design, &graph);
        assert_eq!(aboard.stands(3), aboard.part(3).is_none());
        aboard.part(3)
    }

    // Value: protects=which bought parts count in the insertion order, and with which part they go: fixed
    // to one or nested in it they are on it, whatever else is fixed to them alone, and on a bought ground
    // part as on an own one; between two that hold without them they are parts of their own; what is
    // attached to the ground part, is a panel that goes through or merely rests somewhere is left out;
    // fails_when=a servo on the base, glued, nested or held by its own threads, is taken for the field (parts
    // go through it); why_new=the rule was new; seam=Aboard::read, no kernel
    #[test]
    fn a_bought_part_is_on_the_part_it_is_fixed_to() {
        let on = [
            ("glue(base.s, servo.s);", Some(0)),
            ("bolt(base.s, servo.s, cap_screw(M3, 8));", Some(0)),
            ("attach(arm.s, servo.s);", Some(1)),
            ("bolt(servo.s, arm.s, cap_screw(M3, 8));", Some(1)),
            ("glue(arm.s, servo.s); glue(servo.s, horn.s);", Some(1)),
            ("glue(base.s, servo.s); glue(arm.s, servo.s);", Some(3)),
            ("attach(base.s, servo.s);", None),
            ("attach(base.s, servo.s); glue(arm.s, servo.s);", None),
            ("bolt(servo.s, base.s, cap_screw(M3, 8));", Some(0)),
            ("nest(arm.s, servo.s);", Some(1)),
            // (The base goes through it like through a panel.)
            ("panel_mount(servo.s, base.s);", None),
            ("panel_mount(base.s, servo.s);", Some(0)),
            // (A bought tray with a horn in it is on no part.)
            ("nest(servo.s, horn.s);", None),
            ("nest(servo.s, horn.s); glue(arm.s, servo.s);", Some(1)),
            ("rest(arm.s, servo.s);", None),
            ("rest(arm.s, servo.s); nest(servo.s, horn.s);", None),
            ("", None),
        ];
        for (joins, wanted) in on {
            assert_eq!(servo_is_on("", joins), wanted, "{joins}");
            assert_eq!(
                servo_is_on("reference", joins),
                wanted,
                "{joins}, a bought base"
            );
        }
    }

    // Value: protects=what the ground part is screwed to counts, and is named as what may be the place the
    // machine stands in; left out on request, it is no obstacle; fails_when=a bought motor with tapped holes
    // is taken for the field without a word, or the field for a part of the machine; why_new=nothing in a
    // design tells the two apart; seam=Aboard::read, no kernel; no_claim=the verdict (bought_parts.rs)
    #[test]
    fn what_the_ground_part_is_screwed_to_may_be_the_place() {
        let maybe = |base: &str, joins: &str| {
            let (design, graph) = machine(base, joins);
            let read = Aboard::read(&design, &graph);
            let left = Aboard::counted(&design, &graph, Count::WithoutThePlace);
            let place = read.maybe_the_place(&design, &graph);
            assert_eq!(left.stands(3), read.stands(3) || place.is_some(), "{joins}");
            assert!(left.maybe_the_place(&design, &graph).is_none());
            place
        };
        let screwed = "bolt(servo.s, base.s, cap_screw(M3, 8));";
        assert_eq!(
            maybe("", screwed).as_deref(),
            Some("`servo` (part #3)"),
            "its own threads"
        );
        assert_eq!(maybe("", "bolt(base.s, servo.s, cap_screw(M3, 8));"), None);
        assert_eq!(maybe("", "glue(base.s, servo.s);"), None);
        assert_eq!(maybe("reference", screwed), None, "the base is the field");
    }
}
