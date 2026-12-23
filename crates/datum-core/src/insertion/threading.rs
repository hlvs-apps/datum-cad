//! THREADING a `rail_along` carriage in from an open end of its path: a carriage captured
//! in its guide (a round tenon in a keyhole groove) cannot leave it along any straight mate
//! axis, only along the path. When the straight search is stuck, a carriage that nothing
//! but its `rail_along` still holds is driven along its path from its pose to an open end of the
//! path and on, straight along the end tangent, until it is FREE: its box clear of the box of every
//! other part still present ([`run_clear`] — a guide may run on past the path's end, the path a
//! stretch of a longer guide, and hold it there; a run that only stops being obstructed proves
//! nothing). The run is certified like the motion check certifies a sweep
//! ([`crate::motion_check::travel_clearance`]: refined samples, every interval certified,
//! contacts split at their plane), against every part still present and the hardware in
//! ([`super::hardware`]: a bolt with its washer, a panel nut). A run whose free end
//! cannot be shown is not certified (INDETERMINATE), never threaded. The nearer end is tried
//! first. Mounting reverses it: the carriage is threaded onto the track at that end and run
//! along the path to its seat.
//!
//! A run that is blocked decides nothing (INDETERMINATE), whatever is in the way: a carried part could
//! be put on at another station, held elsewhere on the way or fastened later; an end stop, or the
//! base the track stands on, could be mounted after the threading; past the path's end a guide may
//! end in a loading pocket the carriage is lifted out of. Where the track's own body stops the
//! carriage's at both ends, or the path is closed, it may still go in between them (a pocket, an open
//! top): the straight search tried that at its seat only.
//!
//! A TRACK that hangs on its carriage alone (the carriage fixed to the base) leaves it the same
//! way: the same run, seen from the carriage — the coordinate is still the carriage's, so the end
//! it leaves by is the path's end the carriage comes out of. Mounting threads the track over the
//! carriage, that end first. Every carriage is tried before any track.
//!
//! A part may ride SEVERAL `rail_along`s (a track over two shoes, a carriage between two
//! tracks): it is then driven along the path of each in turn. Round a bend they are not the same
//! run: past the path's end the frame of the first shoe to come out runs straight on while the
//! track still turns round the other. Whichever run is certified past everything else is a way
//! out; it is measured, not assumed, that the others let it go.
//!
//! Where none can leave alone, one leaves TOGETHER with what it still carries: a roof on the track
//! may keep a pinion and its cap on the carriage. The GROUP is every part that would be left
//! hanging on it ([`leaving`]) — joined to it by whatever connector and not to the standing
//! side without it. A part joined to the standing side by anything but a `rail_along` or a `rest`
//! does not leave, alone or loaded; where that is no rigid connector (a slide on a rod beside the
//! track) that is no proof that it cannot (INDETERMINATE, [`guided`]). A bolt or a panel nut that is
//! OUT joins nothing: a part it would hold only lies there ([`State::loose`]). One that is in and
//! holds the group to what stays, or a bolt into a reference, comes off first. The group runs as one: every part of it, with the
//! hardware between them, is swept against every part that stays, until all of it is free, and what
//! moves within it — a pinion the standing rack rolls — against the rest of the group.
//! Mounting puts it together on the bench first, on the threaded part ([`State::bench`]: a certified
//! way on, straight or round one corner, for each part and each bolt with only the group there, or a
//! threading onto a track of the group); a part that has none shown (a snap, a keyed turn, a cap that
//! cannot go on) leaves the threading undecided.
//!
//! ENVIRONMENT geometry (`reference(…)`, imports) is never mounted, so nothing says when it goes on.
//! On a run along a path what hangs on the leaving part or its group (a bought servo on the
//! carriage) goes along like a part of the group ([`leaving`]), and what is on a carriage that STANDS
//! is in the way ([`carried`]): the run of a carriage out of its track and of the track off it are
//! one, and that carriage goes in with the servo on it. What is rigidly fixed to any other part that
//! is in stands with that ([`super::aboard`]). One in the way leaves the run undecided.
//! The field, and what only rests on a carriage, is left out as everywhere. On the bench,
//! what is on the group is in the way of the group's parts and bolts that go on after it
//! ([`Bought`]). What fastens it is on with it, on the run and on the bench, although its bolts go
//! in only when all of it is in its place.
//!
//! Bare parts go before units, so a carriage may be run out from under a part that has no hold without
//! it ([`Removal::left`]): where such a part is stuck in the end, the order is undecided.
//!
//! Only what leaves moves, and what its travel turns (a pinion on the carriage rolls on
//! the track's rack): everything else still in stands where it is ([`RunView::Leaving`]). The
//! design's own solver is not asked: it still knows the connectors of the parts that are out,
//! and a loop one of them closed makes it move the wrong side. A part an earlier maneuver of the
//! search moved aside stands where that left it.
//!
//! Deterministic (edge order, a fixed end order) and bounded (the sweep's sample caps).

use super::advanced::Removal;
use super::bench::{Bought, Piece, Workbench};
use super::dismantle::Judge;
use super::hardware::{take_off, Fitting};
use super::LocatedGeom;
use crate::assembly::{
    located_relative, world_interface_frame, AssemblyEdge, AssemblyGraph, SolveResult, SubPart,
    Transform,
};
use crate::discharge::Status;
use crate::geom::{BBox, GeometryBackend, Handle};
use crate::ir::{ConnectorKind, Design, MechKind};
use crate::motion_check::{Leaving, PairMotion, RunView, Side};

/// The gap (mm) the leaving part's box keeps from every other present part's box where its run
/// out ends ([`run_clear`]).
const CLEAR_MM: f64 = 1.0;

/// How a carriage goes in along its path, or its track over it (see the module docs).
#[derive(Clone, Debug, PartialEq)]
pub struct Threading {
    /// The `rail_along` connector.
    pub connector: usize,
    /// The arc length of the path's end the carriage enters the track at (`0` or the path's
    /// length, mm).
    pub entry: f64,
    /// The arc length the carriage runs to in the track (its seat in the mounted pose, mm).
    pub seat: f64,
    /// How far (mm) past the path's end at `entry`, straight on along its tangent, the threaded
    /// part is clear of everything that was in: where its way in begins.
    pub clear: f64,
    /// The samples the certified sweep took.
    pub samples: usize,
    /// The environment geometry that was in on the run: on what goes in, or on a carriage that
    /// stands ([`carried`]), or on the unit it goes onto.
    pub with: Vec<usize>,
    /// What goes along the path with the threaded part: the rest of its unit, and what of
    /// [`Self::with`] is on that.
    pub along: Vec<usize>,
}

/// What [`thread_out`] found.
pub(super) enum Thread {
    /// This part, with what it carries, can be threaded out (in, when mounting).
    Out(Removal),
    /// Nothing could be certified out; why one could not be decided.
    Unsure(String),
    /// Nothing can come out along its path.
    No,
}

/// The first way a piece of hardware has out of a state.
type WayOff<'a, B> = dyn FnMut(&mut B, usize, &[bool]) -> Option<usize> + 'a;

/// The first part that can leave along a `rail_along`'s path past the `present` members, an open
/// path's nearer end first: one that nothing but `rail_along`s holds to them, then one together
/// with what it still carries. The carriages (in edge order), then the tracks. `present`: the
/// members, then the hardware.
pub(super) fn thread_out<B: GeometryBackend>(
    geom: &LocatedGeom<'_>,
    solved: &SolveResult,
    judge: &mut Judge,
    backend: &mut B,
    present: &[bool],
    maneuvers: &[super::Maneuver],
) -> Thread {
    let (design, graph) = (geom.design, geom.graph);
    let Ok(lowered) = crate::geom::lower_with_placements_with_warnings(design, backend) else {
        return Thread::Unsure("the geometry could not be built".into());
    };
    let of = |p: &SubPart| crate::geom::placement_of(&lowered.placements, p.shape);
    let handles: Vec<_> = graph.parts.iter().map(of).collect();
    // (What is aboard a part is not mounted: the run asks for itself what hangs on what leaves.)
    let mut parts = present.to_vec();
    for k in geom.aboard.all_present(present) {
        parts[k] = false;
    }
    let state = State {
        geom,
        solved,
        now: &moved_aside(solved, maneuvers),
        handles: &handles,
        present: &parts,
        bought: &[],
        fixed: 0,
        on_the_bench: false,
    };
    let mut off = |backend: &mut B, h: usize, left: &[bool]| {
        judge.first_clear(geom, backend, h, &geom.loaded(left))
    };
    let mut unsure = None;
    for loaded in [false, true] {
        match state.out(backend, &mut off, loaded) {
            Thread::Unsure(why) => unsure = unsure.or(Some(why)),
            Thread::No => {}
            out => return out,
        }
    }
    unsure.map_or(Thread::No, Thread::Unsure)
}

/// Whether `e` is a `rail_along`.
fn guides(design: &Design, e: &AssemblyEdge) -> bool {
    let c = design.connectors.get(e.connector);
    c.is_some_and(|c| matches!(c.kind, ConnectorKind::PathRail { .. }))
}

/// Whether one member of `e` only lies on the other.
fn rests(design: &Design, e: &AssemblyEdge) -> bool {
    let c = design.connectors.get(e.connector);
    c.is_some_and(|c| matches!(c.kind, ConnectorKind::Rest { .. }))
}

/// Whether `e` ties its members to each other: a `rail_along` and a `rest` hold nothing.
fn ties(design: &Design, e: &AssemblyEdge) -> bool {
    !rests(design, e) && !guides(design, e)
}

/// Whether `e` fixes its members to each other: neither moves without the other.
pub(super) fn fixes(design: &Design, e: &AssemblyEdge) -> bool {
    let c = design.connectors.get(e.connector);
    c.is_some_and(|c| crate::retention::is_rigid(c.kind))
}

/// Which members are in, which are environment geometry, and which connectors are loose: a bolt or
/// a nut that is out.
type Members<'a> = (
    &'a dyn Fn(usize) -> bool,
    &'a dyn Fn(usize) -> bool,
    &'a dyn Fn(&AssemblyEdge) -> bool,
);

/// Whether the member `to` across `e` hangs on the other one. A part does by any connector, by a
/// `rail_along` only where that one is `loaded`; environment geometry where it rides it or is
/// fastened to it, not where it merely `rest`s there (a workpiece, put on once the machine stands).
fn hangs(
    design: &Design,
    env: &dyn Fn(usize) -> bool,
    loaded: bool,
    (e, to): (&AssemblyEdge, usize),
) -> bool {
    if env(to) {
        ties(design, e) || guides(design, e) && to == e.b
    } else {
        loaded || !guides(design, e)
    }
}

/// The parts, but for environment geometry (`env`) itself, that the environment geometry `k` hangs on
/// ([`hangs`]), directly or through more of it.
pub(crate) fn holders(
    design: &Design,
    graph: &AssemblyGraph,
    env: &dyn Fn(usize) -> bool,
    k: usize,
) -> Vec<bool> {
    // From a part to one that holds it: whatever ties them, and a guide to what rides on it.
    let up = |e: &AssemblyEdge, to: usize| ties(design, e) || guides(design, e) && to == e.a;
    held_by(graph, env, k, &up)
}

/// The same over the edges that lead `up` to the member across.
fn held_by(
    graph: &AssemblyGraph,
    env: &dyn Fn(usize) -> bool,
    k: usize,
    up: &dyn Fn(&AssemblyEdge, usize) -> bool,
) -> Vec<bool> {
    let chain = joined(graph, &[k], env, up);
    let mut out = vec![false; chain.len()];
    for e in &graph.edges {
        for (from, to) in [(e.a, e.b), (e.b, e.a)] {
            out[to] |= chain[from] && !env(to) && up(e, to);
        }
    }
    out
}

/// The part that the environment geometry `k` goes along with: of those it is fixed to the one that
/// is first in `place`, and where it is fixed to none, of those it hangs on ([`holders`]).
pub(crate) fn carrier(
    design: &Design,
    graph: &AssemblyGraph,
    env: &dyn Fn(usize) -> bool,
    place: &dyn Fn(usize) -> Option<usize>,
    k: usize,
) -> Option<usize> {
    let fixed = held_by(graph, env, k, &|e, _| fixes(design, e));
    [fixed, holders(design, graph, env, k)]
        .iter()
        .find_map(|holds| {
            let holds = (0..holds.len()).filter(|&m| holds[m]);
            holds.filter_map(|m| Some((place(m)?, m))).min()
        })
        .map(|(_, m)| m)
}

/// What leaves when `m` is run along its path past `other`. Alone: `m`, where nothing but
/// `rail_along`s joins it to a part that is in (`on`) and leaves with it. `loaded`: `m` with all
/// that would be left hanging on it — the parts joined to it, by whatever connector, and not to
/// `other` or the member that is `fixed` without it (a carriage on a track it carries hangs on it by
/// a `rail_along`). `None` where it holds to the standing side by anything but `rail_along`s and
/// `rest`s (those hold nothing: the sweep decides), or carries nothing.
///
/// The environment geometry (`env`) that hangs on them comes along, and what hangs on them through
/// it; what is rigidly fixed to the standing side stands there and ties nothing (a bushing of the
/// carriage that slides on a rod of the track is not). A `loose` connector ties nothing either.
fn leaving(
    design: &Design,
    graph: &AssemblyGraph,
    (on, env, loose): Members,
    fixed: usize,
    (m, other): (usize, usize),
    loaded: bool,
) -> Option<Vec<bool>> {
    let ties = |e: &AssemblyEdge, _: usize| ties(design, e) && !loose(e);
    let there = [other, fixed];
    let held = joined(graph, &[m], on, &ties);
    if there.iter().any(|&s| held[s]) {
        return None;
    }
    let any = |k: usize| on(k) || env(k);
    let rigid = joined(graph, &there, &|k| any(k) && !held[k], &|e, _| {
        fixes(design, e) && !loose(e)
    });
    let stays = |k: usize, held: &[bool]| rigid[k] || on(k) && !held[k];
    // What is joined to it by anything else can only go where it goes; the rest of what holds to
    // the standing side stays.
    let fast = joined(graph, &there, &|k| stays(k, &held), &ties);
    let held = joined(graph, &[m], &|k| any(k) && !fast[k], &ties);
    let stands = joined(graph, &there, &|k| stays(k, &held), &|_, _| true);
    let group = joined(graph, &[m], &|k| any(k) && !stands[k], &|e, to| {
        hangs(design, env, loaded, (e, to))
    });
    let several = (0..group.len()).filter(|&k| group[k] && on(k)).count() > 1;
    (several == loaded).then_some(group)
}

/// The standing part (one of `there` or tied to them) that `m`, or what is fixed to it, is joined to
/// by a connector that is not rigid, and what that is: `m` is not run along its path, but nothing
/// shows that it could not be. `None` where `m` is not tied to the standing side, or fixed to it.
fn guided(
    design: &Design,
    graph: &AssemblyGraph,
    (on, _, loose): Members,
    there: [usize; 2],
    m: usize,
) -> Option<(usize, &'static str)> {
    let ties = |e: &AssemblyEdge| ties(design, e) && !loose(e);
    let own = joined(graph, &[m], on, &|e, _| fixes(design, e) && !loose(e));
    if there.iter().any(|&s| own[s]) {
        return None;
    }
    let stands = joined(graph, &there, &|k| on(k) && !own[k], &|e, _| ties(e));
    graph.edges.iter().filter(|e| ties(e)).find_map(|e| {
        let to = match (own[e.a] && stands[e.b], own[e.b] && stands[e.a]) {
            (true, _) => e.b,
            (_, true) => e.a,
            _ => return None,
        };
        Some((to, design.connectors.get(e.connector)?.kind.name()))
    })
}

/// What a carriage of a `rail_along` that stands while the `gone` leave carries, itself included:
/// the environment geometry among it was on the carriage when that went in, and is in the way of
/// whatever is run past it. (Not what hangs on the member that is `fixed`, or beyond it, unless
/// that is such a carriage itself: there the machine stands on its field.)
fn carried(
    design: &Design,
    graph: &AssemblyGraph,
    (on, env, _): Members,
    fixed: usize,
    gone: &[bool],
) -> Vec<bool> {
    let guides = graph.edges.iter().filter(|e| guides(design, e));
    let carriages: Vec<usize> = guides.map(|e| e.b).filter(|&k| on(k) && !gone[k]).collect();
    let stands = |k: usize| (on(k) || env(k)) && !gone[k] && (k != fixed || carriages.contains(&k));
    joined(graph, &carriages, &stands, &|e, to| {
        hangs(design, env, false, (e, to))
    })
}

/// The members that are in, where they stand: what a part is threaded out of.
#[derive(Clone, Copy)]
struct State<'a, 'g> {
    geom: &'a LocatedGeom<'g>,
    solved: &'a SolveResult,
    /// Where every member stands ([`moved_aside`]).
    now: &'a SolveResult,
    /// The members' geometry at the solved pose.
    handles: &'a [Option<Handle>],
    /// What is in: the members, then the hardware.
    present: &'a [bool],
    /// On the bench: the environment geometry on those that are in. It stands or goes with them.
    bought: &'a [bool],
    /// The member that stays whatever leaves: the ground, or the base of a group on the bench.
    fixed: usize,
    on_the_bench: bool,
}

impl State<'_, '_> {
    fn on(&self, k: usize) -> bool {
        self.present.get(k).copied().unwrap_or(false)
    }

    fn environment(&self, k: usize) -> bool {
        !self.on(k) && (self.geom.design).is_environment(self.geom.graph.parts[k].shape)
    }

    /// Whether a bolt or a nut between two parts that are in is out. (One that fastens environment
    /// geometry is on with that.)
    fn loose(&self, e: &AssemblyEdge) -> bool {
        self.on(e.a) && self.on(e.b) && self.geom.unfastened(e, self.present)
    }

    /// The first part that can leave, alone or (`loaded`) with what it carries. `off`: how
    /// hardware that holds it leaves.
    fn out<B: GeometryBackend>(
        &self,
        backend: &mut B,
        off: &mut WayOff<'_, B>,
        loaded: bool,
    ) -> Thread {
        let (design, graph) = (self.geom.design, self.geom.graph);
        let mut unsure: Option<String> = None;
        for (e, takes_track) in [false, true]
            .into_iter()
            .flat_map(|t| graph.edges.iter().map(move |e| (e, t)))
        {
            let Some(conn) = design.connectors.get(e.connector) else {
                continue;
            };
            let ConnectorKind::PathRail { joint } = conn.kind else {
                continue;
            };
            let (m, other) = if takes_track { (e.a, e.b) } else { (e.b, e.a) };
            if m == self.fixed || !self.on(m) || !self.on(other) {
                continue;
            }
            let env = |k: usize| self.environment(k);
            let members: Members = (&|k| self.on(k), &env, &|e| self.loose(e));
            let Some(group) = leaving(design, graph, members, self.fixed, (m, other), loaded)
            else {
                if let Some((to, kind)) = guided(design, graph, members, [other, self.fixed], m) {
                    unsure.get_or_insert_with(|| {
                        format!(
                            "#{m} is not run along its path: a {kind} joins it to #{to} as well"
                        )
                    });
                }
                continue;
            };
            match self.run_out(backend, off, (e, joint), m, &group) {
                Thread::Unsure(why) => unsure = unsure.or(Some(why)),
                Thread::No => {}
                out => return out,
            }
        }
        unsure.map_or(Thread::No, Thread::Unsure)
    }

    /// `m`'s run out along the path of `rail_along` joint `joint` (`edge`) with the rest of
    /// `group`, the nearer end first.
    fn run_out<B: GeometryBackend>(
        &self,
        backend: &mut B,
        off: &mut WayOff<'_, B>,
        (edge, joint): (&AssemblyEdge, usize),
        m: usize,
        group: &[bool],
    ) -> Thread {
        let (design, graph) = (self.geom.design, self.geom.graph);
        let Some(spec) = path_rail(design, joint) else {
            return Thread::No;
        };
        let n = graph.parts.len();
        let load: Vec<usize> = (0..n).filter(|&k| k != m && group[k]).collect();
        let (mut who, how, from, other) = if m == edge.a {
            (
                format!("the track #{m}"),
                format!("over its carriage #{} along its path", edge.b),
                "its carriage",
                edge.b,
            )
        } else {
            (
                format!("the carriage #{m}"),
                "along its path".to_string(),
                "its guide",
                edge.a,
            )
        };
        if !load.is_empty() {
            who = format!("{who} (with {} on it)", super::member_list(&load));
        }
        // No proof that it cannot go in: at its seat it was tried straight only.
        let no_end = |why: &str| {
            Thread::Unsure(format!(
                "{who} has no way out {how}: {why}; whether it goes in anywhere between (a loading \
                 pocket, an open top) is not searched"
            ))
        };
        if spec.closed() {
            return no_end("that is closed");
        }
        // The environment geometry on it, and on the carriages that stand, is in for the run.
        let env = |k: usize| self.environment(k);
        let members: Members = (&|k| self.on(k), &env, &|e| self.loose(e));
        let mut on_carriages = carried(design, graph, members, self.fixed, group);
        for (on, bought) in on_carriages.iter_mut().zip(self.bought) {
            *on |= bought;
        }
        let with: Vec<usize> = (0..n)
            .filter(|&k| env(k) && (group[k] || on_carriages[k]))
            .collect();
        // What is fixed to a part that stands is on that ([`super::aboard`]), and in the way as it is.
        let part = |k: usize| self.geom.aboard.part(k).filter(|&p| self.on(p));
        let stands = |k: usize| env(k) && !with.contains(&k) && part(k).is_some();
        let there: Vec<usize> = (0..n).filter(|&k| with.contains(&k) || stands(k)).collect();
        let present: Vec<bool> = (0..n).map(|k| self.on(k) || there.contains(&k)).collect();
        // (The parts of a group are put together, and hardware and environment geometry are, where
        // the solved pose has them.)
        let stands_loaded = with.iter().any(|&k| on_carriages[k]);
        let aside = |k: usize| self.now.placement(k) != self.solved.placement(k);
        let mut its_parts = there.iter().filter_map(|&k| part(k));
        if its_parts.any(aside)
            || (0..n).any(|k| {
                aside(k) && (!load.is_empty() && group[k] || stands_loaded && on_carriages[k])
            })
        {
            return Thread::Unsure(format!(
                "{who}'s run out {how}: a part was moved aside, and what is on it is not searched there"
            ));
        }
        let run = match Run::new(design, graph, self.now, &present, (edge, joint), (m, group)) {
            Ok(run) => run,
            Err(why) => return Thread::Unsure(format!("{who}'s run out {how}: {why}")),
        };
        let s_b = spec.shown(run.u_b);
        let len = spec.length();
        let solved = self.solved;
        let Fittings {
            held,
            inside,
            bodies: hardware,
        } = match self.fittings(backend, group, &there) {
            Ok(fittings) => fittings,
            Err(why) => return Thread::Unsure(format!("{who}'s run out {how}: {why}")),
        };
        let mut way = |h: usize, left: &[bool]| off(backend, h, left);
        // (What cannot come off is reported as what it is: hardware that does not go in.)
        let Some((first, _)) = take_off(held, self.present, &mut way) else {
            return Thread::No;
        };
        // The group's own reach: far enough past the end to be clear of the other side.
        let owned = hardware.iter().filter(|h| group[h.owner]);
        let boxes: Option<Vec<BBox>> = (0..n)
            .filter(|&k| group[k])
            .map(|k| backend.measure_bbox(self.handles[k]?).ok())
            .chain(owned.map(|h| Some(h.solid.1)))
            .collect();
        let Some(boxes) = boxes else {
            return Thread::Unsure(format!("{who} could not be measured"));
        };
        let all = super::box_union(&boxes, &(0..boxes.len()).collect::<Vec<_>>());
        let reach = (0..3)
            .map(|i| (all.max[i] - all.min[i]).powi(2))
            .sum::<f64>()
            .sqrt();
        let mut ends = [(0.0, -1.0), (len, 1.0)];
        if len - s_b < s_b {
            ends.swap(0, 1);
        }
        let movers: Vec<usize> = std::iter::once(m).chain(load.iter().copied()).collect();
        let others: Vec<usize> = (0..n).filter(|&k| present[k] && !group[k]).collect();
        let mut unsure: Option<String> = None;
        for (entry, dir) in ends {
            let u_end = entry - spec.home;
            // On past the end until it is free of every other present part (its guide too).
            let u_out = match run.seen(solved, &hardware, |view| {
                run_clear(
                    design,
                    graph,
                    backend,
                    joint,
                    view,
                    (&movers, &others),
                    (u_end, u_end + dir * (reach + 2.0), dir),
                )
            }) {
                Ok(u) => u,
                Err(why) => {
                    unsure.get_or_insert_with(|| {
                        format!(
                            "{who}'s run out {how} at s = {entry:.4}mm is not shown to leave \
                             {from} ({why})"
                        )
                    });
                    continue;
                }
            };
            let r = run.seen(solved, &hardware, |view| {
                crate::motion_check::travel_clearance(
                    design,
                    graph,
                    backend,
                    joint,
                    (run.u_b, u_out),
                    view,
                    &present,
                    // (What stands still keeps the place it was found clear in.)
                    &|a, b| run.moves(a) || run.moves(b),
                )
            });
            if r.status == Status::Pass {
                // (The same for the other end.)
                return match self.bench(backend, m, group, inside) {
                    Ok((bench, mut threadings)) => {
                        let threading = Threading {
                            connector: edge.connector,
                            entry,
                            seat: s_b,
                            clear: (u_out - u_end).abs(),
                            samples: r.samples,
                            with,
                            along: load,
                        };
                        threadings.push((m, threading));
                        Thread::Out(Removal {
                            first,
                            base: m,
                            bench,
                            path: None,
                            threadings,
                            left: self.left_by(m, group),
                        })
                    }
                    Err(why) => Thread::Unsure(format!(
                        "{who} comes out {how} at s = {entry:.4}mm, but {why}"
                    )),
                };
            }
            // Each pair's first collision along the run, by how far past the path's end it is.
            let hits: Vec<(f64, &PairMotion)> = r
                .pairs
                .iter()
                .filter(|p| p.status == Status::Fail)
                .filter_map(|p| Some((dir * (p.at? - entry), p)))
                .collect();
            // Closed by the two themselves, whatever else could be mounted later.
            let pair = [m.min(other), m.max(other)];
            if hits
                .iter()
                .any(|(past, p)| *past <= 1e-9 && [p.a, p.b] == pair)
            {
                continue;
            }
            let first = hits.into_iter().min_by(|a, b| a.0.total_cmp(&b.0));
            unsure.get_or_insert_with(|| {
                let run = format!("{who}'s run out {how} at s = {entry:.4}mm");
                let Some((past, hit)) = first else {
                    let why = r.worst.map(|p| p.detail).unwrap_or_default();
                    return format!("{run} is not certified ({why})");
                };
                // (A piece of hardware: the part it moves with, and the two it fastens.)
                let of = |k: usize| k.checked_sub(n).map(|i| &hardware[i]);
                let [a, b] = [hit.a, hit.b].map(|k| of(k).map_or(k, |h| h.owner));
                let into = if group[a] { b } else { a };
                let bodies = [hit.a, hit.b].map(|k| of(k).map_or([k; 2], |h| h.members));
                let past_end = if past > 1e-9 {
                    format!(" {past:.4}mm past the path's end")
                } else {
                    String::new()
                };
                let open = if let Some(e) = bodies.into_iter().flatten().find(|&k| !self.on(k)) {
                    format!("part #{e} is environment geometry, never mounted: when it goes on is not known")
                } else if past > 1e-9 {
                    "another way out from there (a loading pocket) is not searched".to_string()
                } else {
                    "whether one of the two could go on at another place along the path, be held \
                     elsewhere on the way or be mounted at another step is not searched"
                        .to_string()
                };
                format!("{run} runs into part #{into}{past_end} ({}); {open}", hit.detail)
            });
        }
        match unsure {
            Some(why) => Thread::Unsure(why),
            None => no_end(&format!("{from} itself closes both ends")),
        }
    }

    /// The parts that nothing but the `group` led by `m` joins to the ones that stay: they might have
    /// gone with it, and are not tried so any more.
    fn left_by(&self, m: usize, group: &[bool]) -> Vec<usize> {
        let graph = self.geom.graph;
        let stays = |k: usize| self.on(k) && !group[k];
        let still = joined(graph, &[self.fixed], &stays, &|_, _| true);
        let hung = joined(graph, &[m], &|k| self.on(k) && !still[k], &|_, _| true);
        (0..group.len()).filter(|&k| hung[k] && !group[k]).collect()
    }

    /// The names of `hardware`, for a sentence.
    fn named(&self, hardware: &[usize]) -> String {
        let name = |&h: &usize| Some(format!("`{}`", self.geom.item(h)?.name));
        let names: Vec<String> = hardware.iter().filter_map(name).collect();
        names.join(", ")
    }

    /// The hardware on the run of `group`, with the environment geometry `with` in. What fastens
    /// that is on with it, whether it is in by now or not. `Err`: why it is not known.
    fn fittings(
        &self,
        backend: &mut impl GeometryBackend,
        group: &[bool],
        with: &[usize],
    ) -> Result<Fittings, String> {
        let geom = self.geom;
        let there = |k: usize| self.on(k) || with.contains(&k);
        let mut out = Fittings::default();
        // (One that could not be measured leaves the whole order undecided.)
        for (h, item) in geom.hardware().filter_map(|h| Some((h, geom.item(h)?))) {
            let on = self.present[h];
            let leaves = item.members.map(|k| group[k]);
            if on && item.mounted.iter().any(|&k| group[k]) {
                // (On the bench nothing goes on together with its own hardware.)
                if leaves != [true; 2] || item.waits() || self.on_the_bench {
                    out.held.push(h);
                } else {
                    out.inside.push(h);
                }
            }
            let fastens_bought =
                item.members.iter().all(|&k| there(k)) && !item.members.iter().all(|&k| self.on(k));
            if leaves[0] != leaves[1] || !(on || fastens_bought) {
                continue;
            }
            let Some(owner) = item.members.into_iter().find(|&k| there(k)) else {
                continue;
            };
            let bounds = super::member_box(backend, item.home);
            let Some(bounds) = bounds.filter(|_| !geom.by_tool_alone(h)) else {
                return Err(format!("where `{}` is in it is not known", item.name));
            };
            out.bodies.push(Fitting {
                name: item.name.clone(),
                owner,
                members: item.members,
                solid: (item.home, bounds),
            });
        }
        Ok(out)
    }

    /// What of `group` is on it before the rest is put together (the instructions say so): its
    /// environment geometry, and what fastens that and is not `inside` the unit itself.
    fn bought_on(&self, group: &[bool], inside: &[usize]) -> Vec<Bought> {
        let geom = self.geom;
        let env = |k: usize| group[k] && self.environment(k);
        let on_unit = |k: usize| -> Vec<usize> {
            let holds = holders(geom.design, geom.graph, &env, k);
            (0..group.len())
                .filter(|&p| group[p] && self.on(p) && holds[p])
                .collect()
        };
        let parts = (0..group.len()).filter(|&k| env(k)).map(|k| Bought {
            body: k,
            holders: on_unit(k),
        });
        let fastening = geom.hardware().filter_map(|h| {
            let [a, b] = geom.item(h)?.members;
            let on_it = group[a] && group[b] && (env(a) || env(b)) && !inside.contains(&h);
            on_it.then(|| Bought {
                body: h,
                holders: match (env(a), env(b)) {
                    (true, true) => [on_unit(a), on_unit(b)].concat(),
                    (true, false) => vec![b],
                    _ => vec![a],
                },
            })
        });
        parts.chain(fastening).collect()
    }

    /// How a `group` is put together on its own, on the bench ([`Workbench`]): the way each part
    /// but `base`, and each piece of the hardware `inside`, leaves the others there, the last
    /// mounted one first, and the threadings of those that go onto a `rail_along` of the group.
    /// `Err`: what could not be shown to go on.
    #[allow(clippy::type_complexity)]
    fn bench<B: GeometryBackend>(
        &self,
        backend: &mut B,
        base: usize,
        group: &[bool],
        inside: Vec<usize>,
    ) -> Result<(Vec<Piece>, Vec<(usize, Threading)>), String> {
        let bought = self.bought_on(group, &inside);
        let members = (0..group.len()).filter(|&k| group[k] && self.on(k));
        let unit: Vec<usize> = members.chain(inside).collect();
        let mut bench = Workbench::new(self.geom, base, &unit, bought);
        let mut threadings = Vec::new();
        loop {
            if bench.member_off(backend) {
                continue;
            }
            let left = bench.left();
            let mut why = String::new();
            if !left.is_empty() {
                let mut on_them = vec![false; group.len()];
                for b in bench.bought.iter().filter(|b| b.body < group.len()) {
                    on_them[b.body] = b.holders.iter().any(|&p| bench.present[p]);
                }
                let alone = State {
                    present: &bench.present,
                    bought: &on_them,
                    fixed: base,
                    on_the_bench: true,
                    ..*self
                };
                let mut off =
                    |backend: &mut B, h: usize, left: &[bool]| bench.way(backend, h, left);
                match alone.out(backend, &mut off, false) {
                    Thread::Out(r) => {
                        for (h, k) in r.first {
                            bench.take(Piece::Hardware(h, k));
                        }
                        bench.take(Piece::Member(r.base, None));
                        threadings.extend(r.threadings);
                        continue;
                    }
                    Thread::Unsure(w) => why = format!(" ({w})"),
                    Thread::No => {}
                }
            }
            if bench.hardware_off(backend) {
                continue;
            }
            let on: Vec<usize> = self.geom.hardware().filter(|&h| bench.present[h]).collect();
            return match (left.is_empty(), on.is_empty()) {
                (true, true) => Ok((bench.off, threadings)),
                (true, false) => Err(format!(
                    "{} could not be shown to go in on the bench",
                    self.named(&on)
                )),
                (false, _) => Err(format!(
                    "{} could not be shown to go onto it on the bench{why}",
                    super::member_list(&left)
                )),
            };
        }
    }
}

/// The hardware as a run along a path meets it ([`State::fittings`]).
#[derive(Default)]
struct Fittings {
    /// What holds the group to what stays, and the bolts into references: it comes off first.
    held: Vec<usize>,
    /// What goes along between the group's own parts.
    inside: Vec<usize>,
    /// The bodies: of what goes along, and of what stands.
    bodies: Vec<Fitting>,
}

/// The solved pose with every member moved as the `maneuvers` made so far moved it.
pub(crate) fn moved_aside(solved: &SolveResult, maneuvers: &[super::Maneuver]) -> SolveResult {
    let mut now = solved.clone();
    for mv in maneuvers {
        let [x, y, z] = mv.axis.map(|a| a * mv.distance);
        for &m in &mv.members {
            if let Some(Some(p)) = now.placements.get_mut(m) {
                *p = Transform::translation(x, y, z).compose(p);
            }
        }
    }
    now
}

/// One part's run along the path of `rail_along` joint `joint` (`edge`) with what goes with it,
/// everything else still in standing still but the pinions the run rolls.
///
/// The parts that leave move as ONE rigid body, but for a pinion on them that the standing rack
/// rolls (and what hangs on it), which also turns about its pivot. That is all [`Side`] tells the
/// path's bound ([`crate::motion_check`]'s `along`): seen from its own side of the path, a member
/// moves not at all or turns about a pivot fixed there, by how far the pitch point runs over the
/// pitch radius; two members of one side therefore move past each other by those turns alone, two
/// of different sides by the path's run and turning as well. Which side stands is not asked: the
/// bound is on their RELATIVE motion.
///
/// The poses are one way to do it, held by hand where nothing forces a part (a pinion off the
/// rack's teeth, a lever on the carriage): a run certified clear on them can be done.
struct Run<'a> {
    design: &'a Design,
    graph: &'a AssemblyGraph,
    /// Where every member stands before the run ([`moved_aside`]).
    now: &'a SolveResult,
    edge: &'a AssemblyEdge,
    joint: usize,
    /// The part that is run along the path, and all that leaves with it (the part included).
    lead: usize,
    out: Vec<bool>,
    /// The coordinate it sits at.
    u_b: f64,
    /// The `rail_along`'s two mate frames before the run.
    frames: (Transform, Transform),
    /// How each member moves.
    sides: Vec<Side>,
    pinions: Vec<Rolled<'a>>,
}

/// A pinion the leaving part's travel turns, with what hangs on it.
struct Rolled<'a> {
    drive: usize,
    sign: f64,
    /// Its `rail_along` (another one than the run's where the part rides several), and the
    /// coordinate there before the run.
    edge: &'a AssemblyEdge,
    joint: usize,
    u_b: f64,
    /// Its pivot, where that is before the run, and the member that holds it.
    pivot: &'a AssemblyEdge,
    axis: [f64; 3],
    post: usize,
    pinion: usize,
    body: Vec<bool>,
}

/// The edge of `graph` that holds mechanism joint `j`.
fn edge_of<'a>(design: &Design, graph: &'a AssemblyGraph, j: usize) -> Option<&'a AssemblyEdge> {
    graph.edges.iter().find(|e| {
        design
            .connectors
            .get(e.connector)
            .and_then(|c| c.kind.mech_joint())
            == Some(j)
    })
}

/// The `rail_along` joint `j` is.
fn path_rail(design: &Design, j: usize) -> Option<&crate::path_rail::PathRailSpec> {
    match design.mech_joints.get(j)?.kind {
        MechKind::PathRail { rail } => design.path_rails.get(rail),
        _ => None,
    }
}

impl<'a> Run<'a> {
    fn new(
        design: &'a Design,
        graph: &'a AssemblyGraph,
        now: &'a SolveResult,
        present: &[bool],
        (edge, joint): (&'a AssemblyEdge, usize),
        (lead, out): (usize, &[bool]),
    ) -> Result<Run<'a>, String> {
        let on = |m: usize| present.get(m).copied().unwrap_or(false);
        let frames_of = |e: &AssemblyEdge| {
            let c = design.connectors.get(e.connector)?;
            Some((
                world_interface_frame(design, graph, now, c.a, e.a)?,
                world_interface_frame(design, graph, now, c.b, e.b)?,
            ))
        };
        // Where a carriage sits on its path: the solver's coordinate, or (a joint that closed a
        // loop has none of its own) as far along as one that does.
        let coord = |j: usize| now.coords.get(j).and_then(|q| q.first().copied());
        let seat = |e: &AssemblyEdge, j: usize| {
            let (wa, wb) = frames_of(e)?;
            let guesses = [coord(j), coord(joint)].into_iter().flatten();
            let guesses = guesses.chain(crate::path_rail::range_grid(design, j));
            path_rail(design, j)?.coordinate_on(&wa.inverse().compose(&wb), guesses)
        };
        let (Some(frames), Some(u_b)) = (frames_of(edge), seat(edge, joint)) else {
            return Err("its place on the path could not be read".into());
        };
        let on_track = lead == edge.a;
        let mut sides: Vec<Side> = out
            .iter()
            .map(|&leaves| {
                if leaves == on_track {
                    Side::Track
                } else {
                    Side::Carriage
                }
            })
            .collect();
        let mut pinions: Vec<Rolled> = Vec::new();
        for (drive, sign) in crate::mechanism::rack_signs(design, graph) {
            let d = &design.rack_drives[drive];
            let rail = edge_of(design, graph, d.rail_joint);
            let pivot = edge_of(design, graph, d.pivot_joint);
            let (Some(rail), Some(pivot)) = (rail, pivot) else {
                continue;
            };
            let (post, pinion) = if d.pinion_is_hub {
                (pivot.a, pivot.b)
            } else {
                (pivot.b, pivot.a)
            };
            // (Without its post, or with the post left behind by its carriage, it is turned by
            // nothing and stands where it is, like any part whose holder is out.)
            if out[rail.a] == out[rail.b]
                || out[post] != out[rail.b]
                || out[pinion] != out[post]
                || ![rail.a, rail.b, post, pinion].map(on)[..]
                    .iter()
                    .all(|x| *x)
            {
                continue;
            }
            let body = joined(
                graph,
                &[pinion],
                &|k| on(k) && out[k] == out[pinion],
                &|e, _| !std::ptr::eq(e, pivot) && !rests(design, e),
            );
            // What that is tied to and does not turn with it: its own post, a part of the other side,
            // another pinion or its post.
            let across = graph
                .edges
                .iter()
                .filter(|e| on(e.a) && on(e.b) && out[e.a] != out[e.b] && !rests(design, e))
                .find_map(|e| match (body[e.a], body[e.b]) {
                    (true, _) => Some(e.b),
                    (_, true) => Some(e.a),
                    _ => None,
                });
            let tied = Some(post).filter(|&k| body[k]).or(across).or_else(|| {
                let other = pinions
                    .iter()
                    .find(|p| p.body[post] || body[p.post] || body[p.pinion]);
                other.map(|p| p.pinion)
            });
            if let Some(k) = tied {
                return Err(format!(
                    "it rolls the pinion #{pinion}, and what that turns is tied to #{k}, which does \
                     not turn with it"
                ));
            }
            let (Some((axis, _)), Some(at)) = (frames_of(pivot), seat(rail, d.rail_joint)) else {
                return Err(format!("the pinion #{pinion} it rolls could not be placed"));
            };
            for (side, _) in sides.iter_mut().zip(&body).filter(|(_, b)| **b) {
                *side = if d.rail_joint == joint {
                    Side::Pinion {
                        drive,
                        axis,
                        on_track: out[post] == on_track,
                    }
                } else {
                    Side::Loose
                };
            }
            pinions.push(Rolled {
                drive,
                sign,
                edge: rail,
                joint: d.rail_joint,
                u_b: at,
                pivot,
                axis: axis.trans,
                post,
                pinion,
                body,
            });
        }
        Ok(Run {
            design,
            graph,
            now,
            edge,
            joint,
            lead,
            out: out.to_vec(),
            u_b,
            frames,
            sides,
            pinions,
        })
    }

    /// Whether member `k` moves on the run: what leaves, a pinion it rolls and what hangs on that.
    fn moves(&self, k: usize) -> bool {
        self.out[k] || self.pinions.iter().any(|p| p.body[k])
    }

    /// The run as the sweeps read it, for `f`.
    fn seen<R>(
        &self,
        solved: &SolveResult,
        hardware: &[Fitting],
        f: impl FnOnce(RunView) -> R,
    ) -> R {
        let turning: Vec<_> = (0..self.out.len())
            .map(|k| self.pinions.iter().find(|p| p.body[k]).map(|p| p.axis))
            .collect();
        f(RunView::Leaving(&Leaving {
            base: &solved.placements,
            now: &self.now.placements,
            pose: &|u| self.pose(u),
            frames: self.frames,
            sides: &self.sides,
            turning: &turning,
            hardware,
        }))
    }

    /// Where the member across `edge` from `from` (placed as in `p`) is with joint `j` at `v`.
    fn across(
        &self,
        p: &[Option<Transform>],
        edge: &AssemblyEdge,
        from: usize,
        (j, v): (usize, f64),
    ) -> Option<Transform> {
        let conn = self.design.connectors.get(edge.connector)?;
        let mut coords = vec![Vec::new(); self.design.mech_joints.len()];
        *coords.get_mut(j)? = vec![v];
        let rel = located_relative(self.design, self.graph, edge, from, conn, &coords)?;
        Some(p.get(from).copied().flatten()?.compose(&rel)).filter(Transform::is_finite)
    }

    /// Every member's placement with the leaving part at coordinate `u`.
    fn pose(&self, u: f64) -> Option<Vec<Option<Transform>>> {
        let still = if self.lead == self.edge.a {
            self.edge.b
        } else {
            self.edge.a
        };
        let now = &self.now.placements;
        let lead = self.across(now, self.edge, still, (self.joint, u))?;
        let run = lead.compose(&self.now.placement(self.lead)?.inverse());
        let mut p = now.clone();
        for (t, _) in p.iter_mut().zip(&self.out).filter(|(_, out)| **out) {
            *t = t.map(|t| run.compose(&t));
        }
        *p.get_mut(self.lead)? = Some(lead);
        for r in &self.pinions {
            let rail = path_rail(self.design, r.joint)?;
            // Along another `rail_along` than the run's: read off where the part is.
            let at = if r.joint == self.joint {
                u
            } else {
                let c = self.design.connectors.get(r.edge.connector)?;
                let frame = |iface: usize, m: usize| {
                    let shape = self.graph.parts.get(m)?.shape;
                    let f = crate::assembly::interface_member_frame(self.design, iface, shape);
                    Some(p.get(m).copied().flatten()?.compose(&f.ok()??))
                };
                let (wa, wb) = (frame(c.a, r.edge.a)?, frame(c.b, r.edge.b)?);
                rail.coordinate_on(&wa.inverse().compose(&wb), [r.u_b + (u - self.u_b)])?
            };
            let d = self.design.rack_drives.get(r.drive)?;
            let turn = (d.pivot_joint, d.turn(rail, at, r.sign));
            let pinion = self.across(&p, r.pivot, r.post, turn)?;
            let turned = pinion.compose(&self.now.placement(r.pinion)?.inverse());
            for ((t, now), _) in p.iter_mut().zip(now).zip(&r.body).filter(|(_, b)| **b) {
                *t = now.map(|now| turned.compose(&now));
            }
        }
        Some(p)
    }
}

/// The run of a [`Threading`] once more, as it was certified, for who shows it.
pub(crate) struct Replay<'a> {
    run: Run<'a>,
    /// The coordinate where the part is clear of everything, and the one of its seat.
    pub(crate) from: f64,
    pub(crate) to: f64,
}

/// Members that move as one on a [`Replay`].
pub(crate) struct Mover {
    pub(crate) members: Vec<usize>,
    /// The point they turn about.
    pub(crate) pivot: [f64; 3],
    /// They come with the threaded part.
    pub(crate) comes: bool,
}

impl<'a> Replay<'a> {
    /// `now`: where the members stand ([`moved_aside`]), those that are `present` with the
    /// threaded member `m` and what goes along.
    pub(crate) fn new(
        design: &'a Design,
        graph: &'a AssemblyGraph,
        now: &'a SolveResult,
        present: &[bool],
        (m, th): (usize, &Threading),
    ) -> Option<Self> {
        let edge = graph.edges.iter().find(|e| e.connector == th.connector)?;
        let joint = design.connectors.get(th.connector)?.kind.mech_joint()?;
        let group: Vec<bool> = (0..graph.parts.len())
            .map(|k| k == m || th.along.contains(&k))
            .collect();
        let present: Vec<bool> = (0..graph.parts.len())
            .map(|k| present.get(k) == Some(&true) || th.with.contains(&k))
            .collect();
        let run = Run::new(design, graph, now, &present, (edge, joint), (m, &group)).ok()?;
        let end = th.entry - path_rail(design, joint)?.home;
        Some(Replay {
            from: end + if th.entry > 0.0 { th.clear } else { -th.clear },
            to: run.u_b,
            run,
        })
    }

    /// The threaded part with all that goes along like it, then each pinion the run rolls with
    /// what hangs on that.
    pub(crate) fn movers(&self) -> Vec<Mover> {
        let run = &self.run;
        let own = match run.lead == run.edge.a {
            true => run.frames.0,
            false => run.frames.1,
        };
        let turns = |k: usize| run.pinions.iter().any(|p| p.body[k]);
        let along = (0..run.out.len()).filter(|&k| k != run.lead && run.out[k] && !turns(k));
        let first = Mover {
            members: std::iter::once(run.lead).chain(along).collect(),
            pivot: own.trans,
            comes: true,
        };
        let rolled = run.pinions.iter().map(|p| {
            let c = run.design.connectors.get(p.pivot.connector);
            let axis = c.and_then(|c| {
                world_interface_frame(run.design, run.graph, run.now, c.a, p.pivot.a)
            });
            Mover {
                members: (0..p.body.len()).filter(|&k| p.body[k]).collect(),
                pivot: axis.unwrap_or(own).trans,
                comes: run.out[p.pinion],
            }
        });
        std::iter::once(first).chain(rolled).collect()
    }

    /// Where every member stands with the threaded part at coordinate `u`.
    pub(crate) fn at(&self, u: f64) -> Option<Vec<Option<Transform>>> {
        self.run.pose(u)
    }
}

/// The members joined to one of `from` through members that are `on`, over the edges that `count`
/// toward the member across.
pub(super) fn joined(
    graph: &AssemblyGraph,
    from: &[usize],
    on: &dyn Fn(usize) -> bool,
    count: &dyn Fn(&AssemblyEdge, usize) -> bool,
) -> Vec<bool> {
    let mut joined = vec![false; graph.parts.len()];
    let mut stack = from.to_vec();
    while let Some(m) = stack.pop() {
        if !on(m) || std::mem::replace(&mut joined[m], true) {
            continue;
        }
        for e in graph.edges.iter().filter(|e| e.a == m || e.b == m) {
            let to = if e.a == m { e.b } else { e.a };
            if count(e, to) {
                stack.push(to);
            }
        }
    }
    joined
}

/// Where the `movers` (one side of `rail_along` joint `joint` with what goes with it, as `view`
/// sees it move past the other), run out past the path's end `u_end` toward `dir`
/// (`±1`), are FREE: the first coordinate
/// from `u_out` on where the box of each is clear (by [`CLEAR_MM`]) of the box of every one of
/// the `others`. No part can hold or obstruct a body whose box is apart from it, so a carriage
/// there has left its guide whatever the guide does past the path's end. (A mover that turns on
/// the way is boxed whichever way it is turned; the hardware is boxed with its owner.) Past the end the
/// carriage's frame runs straight on along the end tangent: a mover's box only translates, along
/// the direction the poses at `u_end` and `u_out` show; each other box it meets is overlapped
/// over one interval of that run, and the free coordinate is the first point outside all of
/// them. The pose there is then solved and the boxes checked apart. `Err` why that could not be
/// shown (a box not measured, a pose not solved, a run past the end that is no straight
/// translation, the boxes not apart). The run-off proof ([`crate::retention`]) ends its search
/// for a stop there too.
pub(crate) fn run_clear(
    design: &Design,
    graph: &AssemblyGraph,
    backend: &mut impl GeometryBackend,
    joint: usize,
    view: RunView,
    (movers, others): (&[usize], &[usize]),
    (u_end, u_out, dir): (f64, f64, f64),
) -> Result<f64, String> {
    let shown = |u: f64| crate::mechanism::shown_value(design, joint, u);
    let lowered = crate::geom::lower_with_placements_with_warnings(design, backend)
        .map_err(|_| "the geometry could not be built".to_string())?;
    let base = view.base(design, graph).placements;
    // The movers first, then the others, each with its hardware.
    let bodies_of = |members: &[usize]| -> Vec<(usize, Option<Handle>)> {
        let own = members.iter().map(|&k| {
            let part = graph.parts.get(k);
            (
                k,
                part.and_then(|p| crate::geom::placement_of(&lowered.placements, p.shape)),
            )
        });
        let hardware = view
            .hardware()
            .iter()
            .filter(|h| members.contains(&h.owner));
        own.chain(hardware.map(|h| (h.owner, Some(h.solid.0))))
            .collect()
    };
    let mut bodies = bodies_of(movers);
    let moving = bodies.len();
    bodies.extend(bodies_of(others));
    // Each one's box in its member's own frame, and how far it reaches past that whichever way it
    // is turned: a mover that turns is the point it turns about and all round it.
    let mut local: Vec<(BBox, f64)> = Vec::with_capacity(bodies.len());
    for (i, &(k, h)) in bodies.iter().enumerate() {
        let b = h
            .and_then(|h| backend.measure_bbox(h).ok())
            .zip(base.get(k).copied().flatten())
            .map(|(b, p)| crate::motion_check::moved_box(&b, &p.inverse()));
        let b = b.ok_or_else(|| format!("part #{k} could not be measured"))?;
        local.push(match view.turns_about(k).filter(|_| i < moving) {
            Some(c) => {
                let far = |i: usize| (b.min[i] - c[i]).abs().max((b.max[i] - c[i]).abs());
                (BBox { min: c, max: c }, far(0).hypot(far(1)).hypot(far(2)))
            }
            None => (b, 0.0),
        });
    }
    // Every body's world box with the carriage at coordinate `u`.
    let boxes_at = |u: f64| -> Result<Vec<BBox>, String> {
        view.pose(design, graph, &base, (joint, u))
            .and_then(|p| {
                bodies
                    .iter()
                    .zip(&local)
                    .map(|(&(k, _), (b, r))| {
                        let t = p.get(k).copied().flatten()?;
                        let b = crate::motion_check::moved_box(b, &t);
                        Some(BBox {
                            min: b.min.map(|x| x - r),
                            max: b.max.map(|x| x + r),
                        })
                    })
                    .collect::<Option<Vec<BBox>>>()
            })
            .ok_or_else(|| format!("the mechanism could not be posed at s = {:.4}mm", shown(u)))
    };
    let at_end = boxes_at(u_end)?;
    let at_out = boxes_at(u_out)?;
    // Each mover's box moves by `w` per mm of its run past the end.
    let run = (u_out - u_end).abs();
    // The stretches of the run (mm past `u_out`) over which a mover's box overlaps another's
    // (grown by the gap): an interval each, the intersection of the three axes' own.
    let mut over: Vec<(f64, f64)> = Vec::new();
    let (out_movers, out_others) = at_out.split_at(moving);
    for (end, b) in at_end.iter().zip(out_movers) {
        let w: [f64; 3] =
            std::array::from_fn(|i| (b.min[i] + b.max[i] - end.min[i] - end.max[i]) / (2.0 * run));
        let speed = w.iter().map(|x| x * x).sum::<f64>().sqrt();
        let rigid =
            (0..3).all(|i| ((b.max[i] - b.min[i]) - (end.max[i] - end.min[i])).abs() <= 1e-6);
        if !(run > 0.0 && speed.is_finite() && (speed - 1.0).abs() <= 1e-3 && rigid) {
            return Err(format!(
                "its run past the path's end at s = {:.4}mm is no straight translation",
                shown(u_end)
            ));
        }
        for c in out_others {
            let (mut enter, mut leave) = (0.0_f64, f64::INFINITY);
            for i in 0..3 {
                // Overlapping on axis `i` while `lo < x·w_i < hi`.
                let lo = c.min[i] - CLEAR_MM - b.max[i];
                let hi = c.max[i] + CLEAR_MM - b.min[i];
                if w[i].abs() <= 1e-9 {
                    if !(lo < 0.0 && 0.0 < hi) {
                        leave = f64::NEG_INFINITY;
                    }
                } else {
                    let (p, q) = (lo / w[i], hi / w[i]);
                    enter = enter.max(p.min(q));
                    leave = leave.min(p.max(q));
                }
            }
            if enter < leave {
                over.push((enter, leave));
            }
        }
    }
    over.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.total_cmp(&b.1)));
    // The first point of the run outside every interval.
    let mut x = 0.0_f64;
    for &(enter, leave) in &over {
        if enter > x {
            break;
        }
        x = x.max(leave);
    }
    if !x.is_finite() {
        return Err("its box is never clear of the other parts' boxes".into());
    }
    let u_free = u_out + dir * x;
    // Checked at its pose.
    let at = boxes_at(u_free)?;
    let apart = |a: &BBox, c: &BBox| (0..3).any(|i| a.min[i] > c.max[i] || c.min[i] > a.max[i]);
    let (free, still) = at.split_at(moving);
    if let Some(k) = still.iter().position(|c| free.iter().any(|b| !apart(b, c))) {
        return Err(format!(
            "at s = {:.4}mm, past the path's end, its box still meets part #{}'s",
            shown(u_free),
            bodies[moving + k].0
        ));
    }
    Ok(u_free)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::assembly::build_graph;
    use crate::insertion::{Maneuver, OrderSearch};

    fn design_of(src: &str) -> Design {
        let r = crate::pipeline::compile(src);
        assert!(r.accepted(), "{:#?}", r.diagnostics);
        r.design.expect("a design")
    }

    fn close(a: &Transform, b: &Transform) -> bool {
        let off = a.inverse().compose(b);
        off.distance_from_origin() < 1e-6 && off.axis_angle().is_some_and(|(_, t)| t < 1e-6)
    }

    #[test]
    fn a_run_carries_what_is_on_the_leaving_part_along() {
        // Value: protects=the poses and the bound a loaded carriage is threaded on: what it carries
        // goes with it, and the pinion on it rolls on the standing rack with what is fixed to it, on
        // the whole way out and past the path's end; fails_when=a carried part stays behind, the
        // pinion turns about where its post was before the run, or a point of two parts of the unit
        // moves further past the other than their interval is certified for; why_new=only one part
        // ever left; seam=Run; no_claim=the clearance of the run
        // (The carriage #1 leaves the track #0 with the pinion #2 on it, a flag #3 on that.)
        let d = design_of(
            &crate::motion_check::MACHINE.replace("ORDER", "track, carriage, pinion, flag"),
        );
        let g = build_graph(&d);
        let solved = crate::assembly::solve(&d, &g);
        let edge = g
            .edges
            .iter()
            .find(|e| (e.a, e.b) == (0, 1))
            .expect("the rail_along");
        let (all, group) = ([true; 4], [false, true, true, true]);
        let run = Run::new(&d, &g, &solved, &all, (edge, 0), (1, &group)).expect("a run");
        for u in [-70.0, -40.0, -7.5, 0.0, 13.0, 110.0] {
            let got = run.pose(u).expect("a pose");
            let sol = crate::mechanism::solve_pose(&d, &g, &[(0, 0, u)]);
            assert!(sol.converged);
            let (want, _) = crate::assembly::walk_with(&d, &g, &sol.coords);
            for (k, (a, b)) in got.iter().zip(&want.placements).enumerate() {
                let (a, b) = (a.expect("placed"), b.expect("placed"));
                assert!(close(&a, &b), "#{k} at {u}: {a:?} for {b:?}");
            }
        }
        let bounded = |run: &Run, what: &str| {
            run.seen(&solved, &[], |view| {
                let RunView::Leaving(leaving) = view else {
                    unreachable!("a run")
                };
                crate::motion_check::a_run_is_bounded(&d, leaving, (-70.0, 110.0), what);
            })
        };
        bounded(&run, "the carriage");
        // The pinion left behind while its post leaves: nothing turns it.
        let alone = [false, true, false, false];
        let run = Run::new(&d, &g, &solved, &all, (edge, 0), (1, &alone)).expect("a run");
        let p = run.pose(-40.0).expect("a pose");
        assert_eq!(p[2..], solved.placements[2..]);
        // What the pinion turns is held to the carriage as well (a gear train): not posed.
        let glue = *g
            .edges
            .iter()
            .find(|e| (e.a, e.b) == (2, 3))
            .expect("the flag's glue");
        let mut tied = build_graph(&d);
        tied.edges.push(AssemblyEdge { a: 1, ..glue });
        let rail = tied
            .edges
            .iter()
            .find(|e| (e.a, e.b) == (0, 1))
            .expect("the rail_along");
        let why = Run::new(&d, &tied, &solved, &all, (rail, 0), (1, &group)).err();
        assert!(why.is_some_and(|w| w.contains("tied to #1, which does not turn with it")));
        // Merely lying on it, the flag turns with the pinion alone.
        let mut lying = d.clone();
        let mut rest = d.connectors[glue.connector].clone();
        rest.kind = ConnectorKind::Rest { joint: 0 };
        lying.connectors.push(rest);
        tied.edges.last_mut().expect("the tie").connector = d.connectors.len();
        let run = Run::new(&lying, &tied, &solved, &all, (edge, 0), (1, &group)).expect("a run");
        assert_eq!(run.pinions[0].body, [false, false, true, true]);
    }

    /// A track with a carriage on it (`rail_along` #0), a second pair of the same on that (#1), and
    /// a plate; `MORE` joins them further.
    const PAIR: &str = r#"
struct Seat { d: Length }
fn main() {
    process fdm;
    let m = cylinder(1mm, 1mm, datum_z());
    let at = rotate(m, 0, 1, 0, 90deg);
    let low = point_path([(0mm,0mm,0mm),(60mm,0mm,0mm)],(0,0,1));
    let high = point_path([(0mm,0mm,20mm),(60mm,0mm,20mm)],(0,0,1));
    let track = move(box(60mm, 10mm, 2mm), 0mm, -5mm, -4mm);
    let carriage = move(box(10mm, 10mm, 4mm), 25mm, -5mm, 0mm);
    rail_along(track, provide(carriage.rail, Seat { d: 1mm }, on_path(m, low, 30mm)), low, 20mm, 40mm);
    let upper = move(box(60mm, 10mm, 2mm), 0mm, -5mm, 16mm);
    let rider = move(box(10mm, 10mm, 4mm), 25mm, -5mm, 20mm);
    rail_along(upper, provide(rider.rail, Seat { d: 1mm }, on_path(m, high, 30mm)), high, 20mm, 40mm);
    let plate = move(box(4mm, 4mm, 4mm), 28mm, -2mm, 4mm);
    let a = move(m, 30mm, 0mm, 4mm);
    let b = move(m, 30mm, 0mm, 16mm);
    let c = move(m, 2mm, 0mm, -2mm);
    pivot(provide(carriage.a, Seat { d: 1mm }, a), provide(plate.a, Seat { d: 1.2mm }, a));
    MORE
    emit assembly(track, carriage, plate, upper, rider);
}
"#;

    #[test]
    fn what_leaves_with_a_carriage_is_all_that_would_be_left_hanging_on_it() {
        // Value: protects=which parts are threaded as one: all that hangs on the leaving part by any
        // connector, a carriage riding on it included, none where it is held to the standing side,
        // and the environment geometry that hangs on them, never what stands; fails_when=a part is
        // left hanging in the air (swept as if it stood), a unit glued to the base is threaded off
        // it, one that merely rests on it is not, or an imported servo on the carriage is not swept;
        // why_new=only a bare part was ever threaded; seam=leaving
        // (`parts`: `x` is in, `e` environment, `.` out; what leaves is marked the same way.)
        let group = |more: &str, parts: &str, (m, other): (usize, usize), loaded: bool| {
            let d = design_of(&PAIR.replace("MORE", more));
            let g = build_graph(&d);
            let is = |c: u8| move |k: usize| parts.as_bytes()[k] == c;
            let group = leaving(
                &d,
                &g,
                (&is(b'x'), &is(b'e'), &|_| false),
                0,
                (m, other),
                loaded,
            )?;
            let mark = |(c, leaves)| if leaves { c } else { '.' };
            Some(parts.chars().zip(group).map(mark).collect::<String>())
        };
        let is = |got: Option<String>, want: &str| assert_eq!(got.as_deref(), Some(want));
        const ON: &str =
            "glue(provide(plate.b, Seat { d: 1mm }, b), provide(upper.b, Seat { d: 1mm }, b));";
        let tie = |kind: &str, part: &str| {
            format!("{kind}(provide(track.c, Seat {{ d: 1mm }}, c), provide({part}.c, Seat {{ d: 1mm }}, c));")
        };
        // The plate turns on the carriage: it is no bare one, and takes the plate along.
        assert_eq!(group("", "xxxxx", (1, 0), false), None);
        is(group("", "xxxxx", (1, 0), true), ".xx..");
        // Bare once the plate is out.
        is(group("", "xx.xx", (1, 0), false), ".x...");
        assert_eq!(group("", "xx.xx", (1, 0), true), None);
        // The upper track on the plate, its own carriage on that: they come along. The upper track
        // leaves that one with all it stands on, off the first track as well.
        is(group(ON, "xxxxx", (1, 0), true), ".xxxx");
        is(group(ON, "xxxxx", (4, 3), false), "....x");
        is(group(ON, "xxxxx", (3, 4), true), ".xxx.");
        // Glued to the track as well: held. Resting on it: not.
        let tied = format!("{ON} {}", tie("glue", "upper"));
        for (m, other) in [(1, 0), (3, 4)] {
            assert_eq!(group(&tied, "xxxxx", (m, other), true), None, "#{m}");
        }
        is(
            group(&tie("rest", "carriage"), "xx.xx", (1, 0), false),
            ".x...",
        );
        is(group(&tie("rest", "plate"), "xxxxx", (1, 0), true), ".xx..");
        // The plate an environment part: it goes along with the bare carriage, unless it is glued
        // to the track (then it stands), and brings what is glued to it.
        is(group("", "xxexx", (1, 0), false), ".xe..");
        is(
            group(&tie("rest", "plate"), "xxexx", (1, 0), false),
            ".xe..",
        );
        is(
            group(&tie("glue", "plate"), "xxexx", (1, 0), false),
            ".x...",
        );
        // (Not where it only slides on the track: a bushing on a rod goes where the carriage does.)
        let rod = "slide(provide(track.c, Seat { d: 1mm }, c), provide(plate.c, Seat { d: 1.2mm }, c), 0mm, 1mm);";
        is(group(rod, "xxexx", (1, 0), false), ".xe..");
        is(group(ON, "xxee.", (1, 0), false), ".xee.");
        assert_eq!(group(ON, "xxexx", (1, 0), false), None);
        is(group(ON, "xxexx", (1, 0), true), ".xexx");
        // Merely lying there it stays out; a part that lies there would be left in the air.
        let d = design_of(&PAIR.replace("pivot(", "rest(").replace("MORE", ""));
        let g = build_graph(&d);
        let lying = |env: bool, loaded: bool| {
            let members: Members = (&|k| k != 2 || !env, &|k| k == 2 && env, &|_| false);
            leaving(&d, &g, members, 0, (1, 0), loaded)
        };
        assert_eq!(
            lying(true, false),
            Some(vec![false, true, false, false, false])
        );
        assert_eq!(
            lying(false, true),
            Some(vec![false, true, true, false, false])
        );
    }

    #[test]
    fn what_is_on_a_standing_carriage_is_in_the_way_of_what_is_run_past_it() {
        // Value: protects=environment geometry on a carriage that stands is in the way of its track
        // and of a second carriage, also what hangs on a part fixed to the carriage; not what hangs
        // on the ground beyond it; fails_when=a bought servo that keeps the carriage from going in
        // lets the track go over it (member order decides), or the field the machine stands on is
        // swept; why_new=what stood was never swept; seam=carried
        // (`x` is in, `e` environment, `.` out; what comes back is marked the same way.)
        let d = design_of(&PAIR.replace(
            "MORE",
            "glue(provide(carriage.b, Seat { d: 1mm }, b), provide(upper.b, Seat { d: 1mm }, b));",
        ));
        let g = build_graph(&d);
        let on_it = |parts: &str, fixed: usize, gone: usize| {
            let is = |c: u8| move |k: usize| parts.as_bytes()[k] == c;
            let gone: Vec<bool> = (0..5).map(|k| k == gone).collect();
            let stand = carried(&d, &g, (&is(b'x'), &is(b'e'), &|_| false), fixed, &gone);
            let marks = parts.chars().zip(stand);
            marks
                .map(|(c, is)| if is { c } else { '.' })
                .collect::<String>()
        };
        // The track over the carriage, the plate and (on the upper track) the rider bought.
        assert_eq!(on_it("xxexe", 1, 0), ".xexe");
        assert_eq!(on_it("xxexe", 3, 0), ".xe..");
        // The rider past the carriage; the carriage itself out: nothing stands on one.
        assert_eq!(on_it("xxexx", 0, 4), ".xex.");
        assert_eq!(on_it("xxe.x", 0, 1), "....x");
    }

    #[test]
    fn a_run_ends_clear_of_every_bolt_that_is_in() {
        // Value: protects=a carriage is out only where the bolts on it are clear as well, of the
        // parts that stay and of the bolts in those; fails_when=the run ends with a bolt of the
        // carriage still in the guide, or on one that sticks out of it; why_new=the runs of the
        // kernel tests end the same either way; seam=run_clear
        let d = design_of(&PAIR.replace("MORE", ""));
        let g = build_graph(&d);
        let solved = crate::assembly::solve(&d, &g);
        let edge = g.edges.iter().find(|e| (e.a, e.b) == (0, 1));
        let (all, one) = ([true; 5], [false, true, false, false, false]);
        let edge = (edge.expect("the rail_along"), 0);
        let run = Run::new(&d, &g, &solved, &all, edge, (1, &one)).expect("a run");
        // (The track is x 0 .. 60, the carriage, 2 mm over it, 25 .. 35 at u = 0; each bolt reaches
        // 5 mm on past its part, and up or down to the other one.)
        let mut boxes = crate::spring_mount::Boxes::default();
        let mut bolt = |x: f64, z: f64, owner: usize| {
            let h = boxes.box3(5.0, 2.0, 2.0).expect("a box");
            let h = boxes.translate(h, x, 0.0, z).expect("a box");
            let solid = (h, boxes.measure_bbox(h).expect("its box"));
            Fitting {
                name: "bolt".into(),
                owner,
                members: [owner; 2],
                solid,
            }
        };
        let (carried, standing) = (bolt(35.0, -4.0, 1), bolt(-5.0, 0.0, 0));
        let mut out = |hardware: &[Fitting]| {
            run.seen(&solved, hardware, |view| {
                let way = (-30.0, -32.0, -1.0);
                run_clear(&d, &g, &mut boxes, 0, view, (&[1], &[0]), way).expect("free")
            })
        };
        assert_eq!(out(&[]), -32.0);
        assert!((out(&[carried]) + 41.0).abs() < 1e-6);
        assert!((out(&[standing]) + 41.0).abs() < 1e-6);
    }

    #[test]
    fn a_loaded_carriage_that_was_moved_aside_is_not_passed() {
        // Value: protects=environment geometry is known where the solved pose has it only: a
        // carriage that a maneuver moved, with a bought part on it, is in nobody's way for certain
        // where that part was; fails_when=the rider is run past the displaced carriage with its bought
        // plate swept at the old place, and leaves; why_new=the kernel tests move aside only what
        // leaves; seam=thread_out, on boxes
        // (The first carriage and the upper track are glued to the first one, the rider leaves.)
        const PLATE: &str = "move(box(4mm, 4mm, 4mm), 28mm, -2mm, 4mm)";
        let glued = |part: &str| {
            format!("glue(provide(track.{part}, Seat {{ d: 1mm }}, c), provide({part}.c, Seat {{ d: 1mm }}, c));")
        };
        let bought = PAIR.replace(PLATE, &format!("reference({PLATE})"));
        let d = design_of(&bought.replace("MORE", &(glued("carriage") + &glued("upper"))));
        let g = build_graph(&d);
        let solved = crate::assembly::solve(&d, &g);
        let mut boxes = crate::spring_mount::Boxes::default();
        let geom = crate::insertion::tests::bare_geom(&d, &g, Vec::new(), Vec::new());
        let mut out = |aside: &[usize]| {
            let lift = |&k: &usize| Maneuver {
                members: vec![k],
                axis: [0.0, 1.0, 0.0],
                distance: 1.0,
                ..Maneuver::default()
            };
            let moved: Vec<Maneuver> = aside.iter().map(lift).collect();
            thread_out(
                &geom,
                &solved,
                &mut Judge::new(&geom, OrderSearch::Pruned),
                &mut boxes,
                &[true, true, false, true, true],
                &moved,
            )
        };
        match out(&[]) {
            Thread::Out(r) => assert_eq!((r.base, &r.threadings[0].1.with), (4, &vec![2])),
            Thread::Unsure(why) => panic!("{why}"),
            Thread::No => panic!("no way out"),
        }
        assert!(matches!(out(&[1]), Thread::Unsure(why) if why.contains("a part was moved aside")));
    }

    #[test]
    fn what_a_carriage_held_alone_is_left_behind_whichever_path_it_leaves_by() {
        // Value: protects=a carriage led out bare names the parts that have no hold without it, so
        // that one of them stuck in the end is not called impossible to mount: here a second track
        // over the carriage, the one it is run out of or not; fails_when=only what rides on the
        // carriage counts, or a part that stands without it does; why_new=nothing was remembered of
        // a bare run; seam=thread_out, on boxes; no_claim=the verdict (path_rail_loaded)
        const LOW: &str = "rail_along(track, provide(carriage.rail, Seat { d: 1mm }, on_path(m, low, 30mm)), low, 20mm, 40mm);";
        const RIDER: &str = "rail_along(upper, provide(rider.rail, Seat { d: 1mm }, on_path(m, high, 30mm)), high, 20mm, 40mm);";
        let over = "rail_along(upper, provide(carriage.high, Seat { d: 1mm }, on_path(m, high, 30mm)), high, 20mm, 40mm);";
        let more =
            "glue(provide(track.c, Seat { d: 1mm }, c), provide(rider.c, Seat { d: 1mm }, c));";
        for (first, then) in [(LOW, over), (over, LOW)] {
            let src = PAIR
                .replace(LOW, "")
                .replace(RIDER, &format!("{first} {then}"));
            let d = design_of(&src.replace("MORE", more));
            let g = build_graph(&d);
            let solved = crate::assembly::solve(&d, &g);
            let geom = crate::insertion::tests::bare_geom(&d, &g, Vec::new(), Vec::new());
            let mut boxes = crate::spring_mount::Boxes::default();
            let on = [true, true, false, true, true];
            let judge = &mut Judge::new(&geom, OrderSearch::Pruned);
            match thread_out(&geom, &solved, judge, &mut boxes, &on, &[]) {
                Thread::Out(r) => assert_eq!((r.base, r.left), (1, vec![3])),
                Thread::Unsure(why) => panic!("{why}"),
                Thread::No => panic!("no way out"),
            }
        }
    }

    #[test]
    fn a_run_moves_what_leaves_and_the_pinion_it_rolls_and_nothing_else() {
        // Value: protects=the poses a threading is certified on: the leaving track goes where the
        // mechanism's solver has it relative to its carriage, its rack rolls the pinion there with
        // what is fixed to it, and every other part stays where it stands, moved aside by an
        // earlier maneuver or not; fails_when=a part standing displaced is certified against at
        // its old place, the pinion stands still under the moving rack, or a carriage that was
        // itself moved off its path is run along it; why_new=the poses came from the solver, which
        // knows neither what is out nor what was moved; seam=Run; no_claim=the clearance of the run
        // (The track #1 leaves the carriage #0 with the pinion #2 on it, a flag #3 on that.)
        let d = design_of(
            &crate::motion_check::MACHINE.replace("ORDER", "carriage, track, pinion, flag"),
        );
        let g = build_graph(&d);
        let solved = crate::assembly::solve(&d, &g);
        let edge = g
            .edges
            .iter()
            .find(|e| (e.a, e.b) == (1, 0))
            .expect("the rail_along");
        let all = [true; 4];
        const ONE: [bool; 4] = [false, true, false, false];
        let run = Run::new(&d, &g, &solved, &all, (edge, 0), (1, &ONE)).expect("a run");
        for u in [-40.0, -7.5, 0.0, 13.0, 90.0] {
            let got = run.pose(u).expect("a pose");
            let sol = crate::mechanism::solve_pose(&d, &g, &[(0, 0, u)]);
            assert!(sol.converged);
            let (want, _) = crate::assembly::walk_with(&d, &g, &sol.coords);
            let want = crate::motion_check::seen_from(0, &solved.placements, want.placements)
                .expect("the carriage is placed");
            for (k, (a, b)) in got.iter().zip(&want).enumerate() {
                let (a, b) = (a.expect("placed"), b.expect("placed"));
                assert!(close(&a, &b), "#{k} at {u}: {a:?} for {b:?}");
            }
        }
        // The flag's own holder out: it stands where it is, moved aside or not.
        let lift = Maneuver {
            members: vec![3],
            axis: [0.0, 0.0, 1.0],
            distance: 5.0,
            ..Maneuver::default()
        };
        let now = moved_aside(&solved, std::slice::from_ref(&lift));
        let run = Run::new(
            &d,
            &g,
            &now,
            &[true, true, false, true],
            (edge, 0),
            (1, &ONE),
        )
        .expect("a run");
        let p = run.pose(30.0).expect("a pose");
        let lifted =
            Transform::translation(0.0, 0.0, 5.0).compose(&solved.placement(3).expect("placed"));
        assert!(close(&p[3].expect("placed"), &lifted));
        assert_eq!(p[0], solved.placement(0));
        assert!(!close(
            &p[1].expect("placed"),
            &solved.placement(1).expect("placed")
        ));
        // What the pinion turns is held to the standing carriage as well: neither may be posed.
        let glue = *g
            .edges
            .iter()
            .find(|e| (e.a, e.b) == (2, 3))
            .expect("the flag's glue");
        let mut tied = build_graph(&d);
        tied.edges.push(AssemblyEdge { a: 0, ..glue });
        let rail = tied.edges.iter().find(|e| (e.a, e.b) == (1, 0));
        let why = Run::new(
            &d,
            &tied,
            &solved,
            &all,
            (rail.expect("the rail_along"), 0),
            (1, &ONE),
        )
        .err()
        .expect("no run");
        assert!(why.contains("tied to #0, which does not turn"), "{why}");
        // The track lifted off its carriage is on no path of it.
        let off = Maneuver {
            members: vec![1],
            ..lift
        };
        let now = moved_aside(&solved, &[off]);
        let why = Run::new(&d, &g, &now, &all, (edge, 0), (1, &ONE))
            .err()
            .expect("no run");
        assert!(why.contains("could not be read"), "{why}");
    }
}
