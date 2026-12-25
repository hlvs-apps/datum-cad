//! The HARDWARE of an assembly — every bolt with its washer, every `panel_mount`'s nut — as
//! ITEMS of the mounting order.
//!
//! Hardware is no member of the assembly graph, but it goes in like one: somewhere in the
//! order, along a way of its own, past what is in by then, and from then on it is in the way
//! of what comes later. The located search ([`super::solve_order_located_on`]) and the
//! spring search give each item an index after the members' (`members..`), with a body,
//! a box and candidate ways like a member's, so every sweep, memo and path between two
//! bodies serves hardware too. Taking the assembly apart:
//!
//! - a bolt HOLDS both its parts, a panel nut its panel: neither can leave while it is in.
//!   The hardware goes first ([`LocatedGeom::leave`]);
//! - an item leaves along its own axis (a bolt toward its head, a nut away from its panel),
//!   straight out or, once it is off its thread, sideways; past everything present, its own
//!   two parts included. Only the THREAD is excepted: against the part it is screwed into a
//!   bolt moves with a shank as thick as its thread's core, so it needs a hole, deep enough,
//!   and a nut with its bore opened to the panel hole's width. The part under a bolt's head has
//!   to let the whole shank through;
//! - a bolt goes in together with its washer. Where only the one after the other gets in (a washer slid
//!   under a roof from the side, then the bolt through a hole in that) no order is found, but none is
//!   ruled out either ([`LocatedGeom::one_after_the_other`]);
//! - a bolt also needs its TOOL there and then ([`crate::accessibility::ToolRoom`]): the
//!   conservative room against other parts, a tool as wide as the head against its own two
//!   parts and other hardware (the key works inside the head, whose counterbore is no
//!   obstacle);
//! - of some hardware one member is a REFERENCE: environment geometry (`reference(…)`, an
//!   import), which stands where the machine is set up, or is bought and goes along with the other
//!   one ([`super::aboard`]), and is never mounted. It is there when the hardware goes in, which has
//!   to pass it ([`LocatedGeom::with_own_reference`]). (Bought and on a third part, it is that part
//!   to the hardware.)
//!   A BOLT into one goes in where its other member stands in the end: never on the bench, never
//!   while that is moved aside ([`Item::waits`]). (A panel nut may: it needs no tool, and holds a
//!   bought part to its panel wherever that is.);
//! - the part a panel nut is threaded onto may be turned out of a nut that stays: a nut that
//!   only gets in sideways through a window goes in BEFORE that part;
//! - a LEGACY bolt (its connector has no position, so it stands on the stack axis) is judged
//!   by its tool room alone, never against its own parts or other hardware, and only its head
//!   is in the way of later parts.
//!
//! What a link of a ride's chain carries is bolted to it on the bench, each piece past the others
//! that are there; in the closed chain such a bolt has to be clear of the other links too. A bolt
//! of the structure that is in the way of the chain goes in after it.
//!
//! A bolt that ends before the part it is screwed into begins ([`super::reach`]) holds nothing
//! together: no order helps, and none is searched ([`out_of_reach`]).
//!
//! What cannot be placed or measured is left out of the search and leaves a found order
//! INDETERMINATE. An assembly without located connectors has its own, simpler search
//! ([`super::stack`]).

use super::aboard::Aboard;
use super::reach::{self, Reach};
use super::rigid_path::Solid;
use super::{
    better, retraction_along, shifted_box, trusted_box, worst, Candidate, InsertionOrder,
    LocatedGeom, RigidPath, SweepFrom, SweepSpec, DIAGONALS, WORLD,
};
use crate::assembly::{AssemblyEdge, AssemblyGraph, SolveResult, Transform};
use crate::assembly_collision::{member_box, spring_hardware, PRESS_FIT_ALLOWANCE};
use crate::discharge::Status;
use crate::geom::{BBox, GeometryBackend, GeometryResult, Handle, Placements};
use crate::ir::{Design, Envelope, Quantity, Signature};

/// What a piece of hardware is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HardwareKind {
    /// A bolt: its screw and the washer under its head (indices into
    /// [`Design::standard_parts`]).
    Bolt { screw: usize, washer: Option<usize> },
    /// The nut of a `panel_mount`.
    PanelNut,
}

/// One piece of hardware going in ([`super::InsertionOrder::hardware`]).
#[derive(Clone, Debug, PartialEq)]
pub struct HardwareStep {
    /// The connector it belongs to (index into [`Design::connectors`]).
    pub connector: usize,
    pub kind: HardwareKind,
    /// The two members it holds together: a bolt's threaded and clamped one, a nut's panel and
    /// the part it is threaded onto.
    pub members: [usize; 2],
    /// How many members of [`super::InsertionOrder::order`] are in when it goes in.
    pub after: usize,
    /// It goes in on the bench: of the members before it, only those are there that belong to
    /// the [`super::Subassembly`] of its own members (to their link of a ride's chain).
    pub bench: bool,
    /// How many of [`super::InsertionOrder::maneuvers`] (the first ones) still stand displaced
    /// when it goes in: it moves to where they put its members, and back with them.
    pub displaced: usize,
    /// Its way OUT of its place, leg by leg (unit world direction, mm); it goes in the other
    /// way round.
    pub legs: Vec<([f64; 3], f64)>,
    /// How much of it (mm) is in its thread: what of that is round it on all sides.
    pub engaged: f64,
    /// How far (mm) it turns at the end of its way in: from where its tip meets the thread. (Farther
    /// than it is engaged where the thread is interrupted.)
    pub turning: f64,
    /// Where no straight leg leads out: the path with turns after the `legs`. Its offsets are
    /// measured from the seated place, the legs included.
    pub path: Option<RigidPath>,
}

impl HardwareStep {
    /// Whether `other` is the same bolt through the same two members, somewhere else.
    pub fn same_as(&self, other: &HardwareStep, design: &Design) -> bool {
        alike(
            design,
            (self.kind, self.members),
            (other.kind, other.members),
        )
    }

    /// Whether `next`, the step right after this one, may be done together with it: the same
    /// hardware of the same two members, side by side all the way in. (Two bodies on one and
    /// the same motion keep the distance they have in place.)
    pub fn joins(&self, next: &HardwareStep, design: &Design) -> bool {
        let same = |a: f64, b: f64| (a - b).abs() <= 1e-9 * (1.0 + a.abs());
        let last = self.legs.len().saturating_sub(1);
        self.same_as(next, design)
            && (self.after, self.bench, self.displaced) == (next.after, next.bench, next.displaced)
            && self.path.is_none()
            && next.path.is_none()
            && self.legs.len() == next.legs.len()
            && self
                .legs
                .iter()
                .zip(&next.legs)
                .enumerate()
                .all(|(i, ((a, la), (b, lb)))| {
                    // (How far out the last leg ends is no part of the motion.)
                    a.iter().zip(b).all(|(x, y)| same(*x, *y)) && (i == last || same(*la, *lb))
                })
    }
}

/// Whether two pieces of hardware are the same bolts through the same two members.
fn alike(
    design: &Design,
    (a, a_members): (HardwareKind, [usize; 2]),
    (b, b_members): (HardwareKind, [usize; 2]),
) -> bool {
    let part = |i: usize| {
        let p = design.standard_parts.get(i)?;
        Some((p.kind, &p.designation))
    };
    let parts = |kind: HardwareKind| match kind {
        HardwareKind::Bolt { screw, washer } => Some((part(screw), washer.map(part))),
        HardwareKind::PanelNut => None,
    };
    a_members == b_members && parts(a).is_some() && parts(a) == parts(b)
}

/// Where each piece of hardware stands among the others when nothing decides their order: the
/// connectors' order, the same bolts through the same two members together.
pub(super) fn ranks(design: &Design, hardware: &[(HardwareKind, [usize; 2])]) -> Vec<usize> {
    (0..hardware.len())
        .map(|i| {
            hardware[..i]
                .iter()
                .position(|h| alike(design, *h, hardware[i]))
                .unwrap_or(i)
        })
        .collect()
}

/// Hardware that cannot go in: why there is no order ([`super::InsertionOrder::stuck_hardware`]).
#[derive(Clone, Debug, PartialEq)]
pub struct StuckHardware {
    pub connector: usize,
    pub kind: HardwareKind,
    /// The first member in its way, when one is known.
    pub blocker: Option<usize>,
    /// What keeps it out, in words.
    pub why: String,
}

/// A piece of hardware in its place that goes where one member goes.
pub(crate) struct Fitting {
    pub name: String,
    /// The member it moves with.
    pub owner: usize,
    pub members: [usize; 2],
    /// Where the assembly was solved.
    pub solid: Solid,
}

/// One solid of a piece of hardware.
pub(crate) struct Piece {
    /// Its name in the assembled STEP.
    pub name: String,
    pub solid: Option<Solid>,
}

/// One piece of hardware in its place: the one model both searches read.
pub(crate) struct Hardware {
    pub connector: usize,
    pub kind: HardwareKind,
    pub members: [usize; 2],
    /// Its line: `+Z` is the way off (a bolt toward its head, a nut away from its panel).
    pub axis: Option<Transform>,
    pub located: bool,
    /// A bolt, then its washer; a nut.
    pub pieces: Vec<Piece>,
    /// How far a bolt gets into the part it is screwed into (`None`: a nut).
    pub reach: Option<Reach>,
}

impl Hardware {
    pub(crate) fn name(&self) -> &str {
        self.pieces.first().map_or("the hardware", |p| &p.name)
    }

    /// Why nothing is known about its way in.
    pub(super) fn unknown(&self) -> String {
        let placed = self.pieces.iter().all(|p| p.solid.is_some());
        let reach = self.reach.as_ref().filter(|_| placed);
        reach
            .and_then(|r| r.unknown(self.name()))
            .unwrap_or_else(|| {
                format!(
                    "`{}` could not be placed or measured, so its way in is not shown",
                    self.name()
                )
            })
    }

    /// Whether it is in, in the state `present`: what its entry after the `members` ones
    /// says, or, in a state of members alone, whether both its members are.
    pub(crate) fn installed(&self, index: usize, members: usize, present: &[bool]) -> bool {
        present.get(members + index).copied().unwrap_or_else(|| {
            self.members
                .iter()
                .all(|&m| present.get(m).copied().unwrap_or(false))
        })
    }
}

/// Every bolt and panel nut of the assembly at its solved place (connector order, bolts
/// first), on the members' placed solids `handles`.
pub(crate) fn hardware(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    handles: &[Option<Handle>],
    backend: &mut impl GeometryBackend,
) -> Vec<Hardware> {
    let mut out: Vec<Hardware> = Vec::new();
    let mut stacked = reach::Stacked::default();
    for h in spring_hardware(design, graph, solved, handles, backend) {
        let piece = Piece {
            solid: h
                .handle
                .ok()
                .and_then(|solid| Some((solid, member_box(backend, solid)?))),
            name: h.name,
        };
        if let Some(whole) = out.iter_mut().find(|x| x.connector == h.connector) {
            whole.pieces.push(piece);
            continue;
        }
        let Some(conn) = design.connectors.get(h.connector) else {
            continue;
        };
        let frame =
            crate::assembly::world_interface_frame(design, graph, solved, conn.a, h.members[0]);
        let located = crate::assembly::connector_is_located(design, conn);
        let (kind, axis, reach) = match conn.fastener() {
            Some(screw) => {
                let solids = h.members.map(|m| handles.get(m).copied().flatten());
                let reach = match (solids, frame, h.pose) {
                    (solids, _, _) if !located => {
                        let parts = [0, 1].map(|k| {
                            let (m, solid) = (h.members[k], solids[k]);
                            crate::stacked_bolt::level(design, graph, solved, m, solid, backend)
                        });
                        stacked.reach(design, conn, parts, backend)
                    }
                    ([Some(into), Some(clamped)], Some(w), Some(pose)) => {
                        reach::located(design, conn, &w, pose.trans, (into, clamped), backend)
                    }
                    _ => Reach::Unknown("it could not be placed".into()),
                };
                let kind = HardwareKind::Bolt {
                    screw,
                    washer: conn.washer(),
                };
                (kind, frame, Some(reach))
            }
            // Only the axis line and its outwards direction matter.
            None => (
                HardwareKind::PanelNut,
                frame.map(|mut f| {
                    for row in &mut f.rot {
                        row[1] = -row[1];
                        row[2] = -row[2];
                    }
                    f
                }),
                None,
            ),
        };
        out.push(Hardware {
            connector: h.connector,
            kind,
            members: h.members,
            axis,
            located,
            pieces: vec![piece],
            reach,
        });
    }
    out
}

/// The verdict on an assembly with bolts that do not reach the part they are screwed into: no
/// order. One that joins no part ([`Aboard::joins`]) is not asked.
pub(super) fn out_of_reach(
    design: &Design,
    graph: &AssemblyGraph,
    hardware: &[Hardware],
    aboard: &Aboard,
) -> Option<InsertionOrder> {
    let names = crate::assembly::member_display_names(design, graph);
    let stuck: Vec<StuckHardware> = hardware
        .iter()
        .filter(|h| !aboard.joins(h.members).is_empty())
        .filter_map(|h| {
            let (blocker, why) = h.reach.as_ref()?.refused(h.name(), h.members, &names)?;
            Some(StuckHardware {
                connector: h.connector,
                kind: h.kind,
                blocker,
                why,
            })
        })
        .collect();
    (!stuck.is_empty()).then(|| reach::no_order(stuck))
}

/// `placements` with `hardware` on them, each piece (the members it is fixed to, its solid) one
/// body with the first of its members, but with what a ride's link carries rather than the link:
/// of a link's own body the checks of the chain leave out its snaps and its neighbours.
pub(crate) fn on_members(
    design: &Design,
    graph: &AssemblyGraph,
    mut placements: Placements,
    hardware: &[(Vec<usize>, Handle)],
    backend: &mut impl GeometryBackend,
) -> GeometryResult<Placements> {
    let links: Vec<usize> = crate::ride::setups(design, graph)
        .into_iter()
        .flatten()
        .flat_map(|s| s.links)
        .collect();
    for (members, solid) in hardware {
        let carried = members.iter().find(|m| !links.contains(m));
        let Some(owner) = carried.or(members.first()) else {
            continue;
        };
        let shape = graph.parts[*owner].shape;
        for (_, body) in placements.iter_mut().filter(|(s, _)| *s == shape) {
            *body = backend.compound(&[*body, *solid])?;
        }
    }
    Ok(placements)
}

type Boxed = (Handle, Option<BBox>);

/// Hardware taken out, in that order, each along its candidate way: `(item, way)`; and what is
/// in then.
pub(super) type Unfastened = (Vec<(usize, usize)>, Vec<bool>);

/// Take the hardware `held` out of the state `present`, in whatever order it leaves: `way` is the
/// first way a piece has out of a state. `None`: some of it stays.
pub(super) fn take_off(
    mut held: Vec<usize>,
    present: &[bool],
    way: &mut dyn FnMut(usize, &[bool]) -> Option<usize>,
) -> Option<Unfastened> {
    let mut left = present.to_vec();
    let mut first = Vec::new();
    while !held.is_empty() {
        let mut next = held.iter().enumerate();
        let (at, k) = next.find_map(|(at, &h)| Some((at, way(h, &left)?)))?;
        let h = held.remove(at);
        left[h] = false;
        first.push((h, k));
    }
    Some((first, left))
}

/// What the located search needs of an item besides a member's tables.
#[derive(Clone)]
pub(super) struct Item {
    pub(super) name: String,
    pub(super) connector: usize,
    pub(super) kind: HardwareKind,
    pub(super) members: [usize; 2],
    /// The parts it joins: its members, or what those go along with ([`super::aboard`]).
    pub(super) mounted: Vec<usize>,
    /// The bought one of its members, when that stands, or goes along with the other one.
    pub(super) reference: Option<usize>,
    /// The members that cannot leave while it is in.
    holds: Vec<usize>,
    /// Its place among the hardware ([`ranks`]).
    pub(super) rank: usize,
    /// Its solid where the assembly was solved (a maneuver moves the search's own copy).
    pub(super) home: Handle,
    legacy: bool,
    /// Its body for a motion along its axis against the member it is threaded with (a bolt: the
    /// one it is screwed into), the thread excepted.
    threaded: Option<(usize, Boxed)>,
    /// A located bolt's shank in the part under its head.
    shank: Option<Shank>,
    /// A located bolt and its washer, each on its own.
    apart: Option<Apart>,
    /// The tool's room: against other parts, and against its own parts and other hardware.
    tool: Option<[Boxed; 2]>,
    /// [`HardwareStep::engaged`] and [`HardwareStep::turning`].
    pub(super) engaged: [f64; 2],
    /// How far (mm) along its axis it comes off its thread: before that it does not go
    /// sideways while the part it is threaded onto is in.
    off_thread: f64,
    /// The unit direction off along its axis.
    off: [f64; 3],
    /// What is wrong with a bolt that does not reach its thread: it has no way in.
    pub(super) short: Option<reach::Wrong>,
}

/// The stretch of a bolt's shank from the mating plane to its seat.
#[derive(Clone, Copy)]
struct Shank {
    /// Its foot on the mating plane, `+Z` toward the head.
    foot: Transform,
    length: f64,
    diameter: f64,
}

/// A bolt and its washer as two bodies.
#[derive(Clone, Copy)]
struct Apart {
    bolt: Boxed,
    /// The bolt as [`Item::threaded`] has the two.
    slim: Boxed,
    washer: Boxed,
}

impl Item {
    /// Whether it goes in only when the part it holds is where it stays: a bolt into a reference.
    pub(super) fn waits(&self) -> bool {
        self.reference.is_some() && matches!(self.kind, HardwareKind::Bolt { .. })
    }

    /// Read off what is `aboard` which parts it joins.
    pub(super) fn bind(&mut self, aboard: &Aboard) {
        let members = self.members;
        self.mounted = aboard.joins(members);
        let stands = members.into_iter().find(|&m| aboard.stands(m));
        let bought = stands.or_else(|| members.into_iter().find(|&m| aboard.goes_along(m)));
        self.reference = bought.filter(|_| self.mounted.len() == 1);
        self.holds = match self.kind {
            HardwareKind::Bolt { .. } => self.mounted.clone(),
            HardwareKind::PanelNut => vec![aboard.part(members[0]).unwrap_or(members[0])],
        };
    }

    /// Whether `way` leads straight off along its axis, all the way out.
    pub(super) fn goes_off_along(&self, way: &Candidate) -> bool {
        way.pre.is_none() && dot(self.off, way.axis) >= 1.0 - 1e-9
    }
}

/// The items of `hardware` for the search tables: the item, its solid with its box, and its
/// ways out. `None` for an unmeasured one.
pub(super) fn items(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    hardware: &[Hardware],
    (handles, boxes): (&[Handle], &[BBox]),
    aboard: &Aboard,
    backend: &mut impl GeometryBackend,
) -> Vec<Option<(Item, Solid, Vec<Candidate>)>> {
    // How far out a way has to lead: past every part and all hardware.
    let reach: Vec<BBox> = boxes
        .iter()
        .copied()
        .chain(
            hardware
                .iter()
                .flat_map(|h| h.pieces.iter().filter_map(|p| Some(p.solid?.1))),
        )
        .collect();
    let all: Vec<_> = hardware.iter().map(|h| (h.kind, h.members)).collect();
    let names = crate::assembly::member_display_names(design, graph);
    hardware
        .iter()
        .zip(ranks(design, &all))
        .map(|(h, rank)| {
            let mark = backend.arena_mark();
            // (Whether it gets far enough or not, the rest of it is judged like any other.)
            let deep = match h.reach {
                Some(Reach::Engaged { deep, turning }) => [deep, turning],
                _ => [0.0; 2],
            };
            let built = match h.kind {
                HardwareKind::Bolt { .. } => {
                    bolt(design, graph, solved, (h, deep), handles, backend)
                }
                HardwareKind::PanelNut => nut(design, h, handles, backend),
            };
            let Some(Body {
                solid,
                threaded,
                shank,
                apart,
                tool,
                engaged,
                off_thread,
                legs,
            }) = built
            else {
                let _ = backend.arena_truncate(mark);
                return None;
            };
            let mut item = Item {
                name: h.name().to_string(),
                connector: h.connector,
                kind: h.kind,
                members: h.members,
                reference: None,
                mounted: Vec::new(),
                holds: Vec::new(),
                rank,
                home: solid.0,
                legacy: !h.located,
                threaded,
                shank,
                apart,
                tool,
                engaged,
                off_thread,
                off: legs.first().map_or([0.0; 3], |l| l.0),
                short: (h.reach.as_ref()).and_then(|r| r.refused(h.name(), h.members, &names)),
            };
            item.bind(aboard);
            let ways = match item.short {
                Some(_) => Vec::new(),
                None => ways(&legs, &solid.1, &reach, h.axis),
            };
            Some((item, solid, ways))
        })
        .collect()
}

/// An item's geometry and the straight first legs it may take (direction, length: `None`
/// straight out).
struct Body {
    solid: Solid,
    threaded: Option<(usize, Boxed)>,
    shank: Option<Shank>,
    apart: Option<Apart>,
    tool: Option<[Boxed; 2]>,
    engaged: [f64; 2],
    off_thread: f64,
    legs: Vec<([f64; 3], Option<f64>)>,
}

/// The candidate ways out over the first `legs`: each straight one, and after each measured one
/// sideways — the world axes and the item's own, then the horizontal diagonals.
fn ways(
    legs: &[([f64; 3], Option<f64>)],
    bounds: &BBox,
    reach: &[BBox],
    frame: Option<Transform>,
) -> Vec<Candidate> {
    let mut out: Vec<Candidate> = Vec::new();
    let own = frame
        .map(|f| [0, 1].map(|c| [f.rot[0][c], f.rot[1][c], f.rot[2][c]]))
        .into_iter()
        .flatten()
        .flat_map(|d| [d, d.map(|x| -x)]);
    let mut sides: Vec<[f64; 3]> = Vec::new();
    for d in WORLD.into_iter().chain(own).chain(DIAGONALS) {
        if !sides.iter().any(|s| dot(*s, d) > 1.0 - 1e-9) {
            sides.push(d);
        }
    }
    for &(axis, length) in legs {
        let Some(l) = length else {
            out.push(Candidate {
                axis,
                retraction: retraction_along(reach, bounds, axis),
                pre: None,
            });
            continue;
        };
        let corner = shifted_box(bounds, axis, l);
        out.extend(
            sides
                .iter()
                .filter(|&&d| dot(d, axis).abs() <= 0.99)
                .map(|&d| Candidate {
                    axis: d,
                    retraction: retraction_along(reach, &corner, d),
                    pre: (l > 0.0).then_some((axis, l)),
                }),
        );
    }
    out
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

/// The extent of `b` along the unit `d`.
fn span(b: &BBox, d: [f64; 3]) -> [f64; 2] {
    let end = |far: bool| -> f64 {
        (0..3)
            .map(|k| {
                d[k] * if (d[k] >= 0.0) == far {
                    b.max[k]
                } else {
                    b.min[k]
                }
            })
            .sum()
    };
    [end(false), end(true)]
}

/// How far (mm) past the end of its thread hardware travels before it turns aside.
const OFF_THREAD_MM: f64 = 1.0;

/// How thick (mm) a bolt's line is where the hole about it is measured from it.
const LINE_MM: f64 = 0.01;

/// How far off its panel (mm) a nut is lowered before it goes sideways, in the order tried: a
/// little play above and below first, a nut that slides along the panel last.
const NUT_DROPS_MM: [f64; 4] = [1.0, 0.5, 2.0, 0.0];

/// How far off its seat (mm) a washer is lifted before it goes sideways, in the order tried.
const WASHER_LIFTS_MM: [f64; 4] = [0.0, 0.5, 1.0, 2.0];

fn bolt(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    (h, engaged): (&Hardware, [f64; 2]),
    handles: &[Handle],
    backend: &mut impl GeometryBackend,
) -> Option<Body> {
    let HardwareKind::Bolt { screw, .. } = h.kind else {
        return None;
    };
    let dims = &design.standard_parts.get(screw)?.dimensions;
    let dim = |k: &str| dims.get(k).map(|q| q.value);
    let (head, height) = (dim("head_diameter")?, dim("head_height")?);
    let solids = h.members.map(|m| handles.get(m).copied());
    let ends = (h.members[0], h.members[1]);
    let room =
        crate::accessibility::tool_room(design, graph, solved, h.connector, ends, solids, backend)
            .ok()?;
    let boxed = |backend: &mut _, h: Handle| (h, member_box(backend, h));
    let tool =
        [room.diameter, head].map(|d| room.build(backend, d).ok().map(|t| boxed(backend, t)));
    let tool = match tool {
        [Some(wide), Some(own)] => Some([wide, own]),
        _ => return None,
    };
    let at =
        |along: f64| -> [f64; 3] { std::array::from_fn(|k| room.origin[k] + room.axis[k] * along) };
    let stand = |backend: &mut _, segments: &[(f64, f64)], from: f64| -> Option<Handle> {
        let envelope = Envelope::StackedCylinders {
            segments: segments
                .iter()
                .map(|&(d, l)| (Quantity::mm(d), Quantity::mm(l)))
                .collect(),
        };
        let solid = crate::geom::lower_envelope(&envelope, backend).ok()?;
        let (x, y, z, angle) = crate::insertion::align_z_to(room.axis);
        GeometryBackend::locate(backend, solid, [x, y, z], angle, at(from)).ok()
    };
    if !h.located {
        let solid = stand(backend, &[(head, height)], 0.0)?;
        return Some(Body {
            solid: (solid, member_box(backend, solid)?),
            threaded: None,
            shank: None,
            apart: None,
            tool,
            engaged,
            off_thread: 0.0,
            legs: vec![(room.axis, None)],
        });
    }
    let length = dim("length")?;
    // The thread's core: a hole tapped, or drilled for a screw that forms its thread, is wider.
    let nominal = dim("nominal")?;
    let core = nominal - 1.25 * dim("pitch")?;
    let washer = h.pieces.get(1).map(|p| p.solid.map(|s| s.0));
    let mut whole = vec![h.pieces.first()?.solid?.0];
    let mut slim = vec![stand(backend, &[(core, length), (head, height)], -length)?];
    let mut apart = None;
    if let Some(ring) = washer {
        let [bolt, slim_bolt, washer] =
            [whole[0], slim[0], ring?].map(|solid| boxed(backend, solid));
        apart = Some(Apart {
            bolt,
            slim: slim_bolt,
            washer,
        });
        whole.push(ring?);
        slim.push(ring?);
    }
    let mut join = |parts: &[Handle]| match parts {
        [one] => Some(*one),
        _ => backend.compound(parts).ok(),
    };
    let (whole, slim) = (join(&whole)?, join(&slim)?);
    let bounds = member_box(backend, whole)?;
    // The first leg of a bent way: the shank out of its hole; or the whole bolt out of the
    // depth its head sits in.
    let off = length + OFF_THREAD_MM;
    let low = span(&bounds, room.axis)[0];
    let clear = h
        .members
        .iter()
        .filter_map(|&m| member_box(backend, *handles.get(m)?))
        .map(|b| span(&b, room.axis)[1] - low + OFF_THREAD_MM)
        .fold(off, f64::max);
    let mut legs = vec![(room.axis, None), (room.axis, Some(off))];
    if clear > off + 1e-6 {
        legs.push((room.axis, Some(clear)));
    }
    let under_head = dot(room.origin, room.axis);
    let clamped = h.axis.map_or(0.0, |w| under_head - dot(w.trans, room.axis));
    Some(Body {
        solid: (whole, bounds),
        // (The head stands on the other one: [`crate::assembly_export::fastener_pose`].)
        threaded: Some((h.members[0], boxed(backend, slim))),
        shank: h.axis.map(|foot| Shank {
            foot,
            length: clamped,
            diameter: nominal,
        }),
        apart,
        tool,
        engaged,
        off_thread: length,
        legs,
    })
}

fn nut(
    design: &Design,
    h: &Hardware,
    handles: &[Handle],
    backend: &mut impl GeometryBackend,
) -> Option<Body> {
    let solid = h.pieces.first()?.solid?;
    let frame = h.axis?;
    let off = frame.z_axis();
    let [_, part] = h.members;
    // The panel hole's width: everything the part is threaded with came through it.
    let conn = design.connectors.get(h.connector)?;
    let bore =
        [conn.a, conn.b]
            .into_iter()
            .find_map(|i| match &design.interfaces.get(i)?.signature {
                Signature::Bore { d, .. } | Signature::Shaft { d, .. } => Some(d.value),
                Signature::Generic { fields, .. } => fields.get("d").map(|q| q.value),
                Signature::GearMesh { .. } => None,
            });
    let threaded = bore.and_then(|d| {
        let [low, high] = span(&solid.1, off);
        let along = high - low + 2.0;
        let on_axis = dot(frame.trans, off);
        let base = std::array::from_fn(|k| frame.trans[k] + off[k] * (low - 1.0 - on_axis));
        let cylinder = backend.cylinder(d, along).ok()?;
        let placed = Transform {
            rot: frame.rot,
            trans: base,
        };
        let core = crate::mechanism::place(backend, cylinder, &placed).ok()?;
        let open = backend.cut(solid.0, core).ok()?;
        Some((part, (open, member_box(backend, open))))
    });
    let mut legs = vec![(off, None)];
    // Off the end of the part's thread, then sideways.
    let end = handles.get(part).and_then(|&p| member_box(backend, p));
    let off_thread = end.map_or(0.0, |b| {
        (span(&b, off)[1] - span(&solid.1, off)[0]).max(0.0)
    });
    if off_thread > 0.0 {
        legs.push((off, Some(off_thread + OFF_THREAD_MM)));
    }
    legs.extend(NUT_DROPS_MM.map(|l| (off, Some(l))));
    Some(Body {
        solid,
        threaded,
        shank: None,
        apart: None,
        tool: None,
        engaged: [off_thread; 2],
        off_thread,
        legs,
    })
}

/// How member or item `x` leaves when its hardware goes first ([`LocatedGeom::unfasten`]).
pub(super) struct Leave {
    pub(super) status: Status,
    /// `x` could leave, but a panel nut threaded onto it could not follow: no way out (`status`
    /// is a `Fail`) as long as there is another. The nut would keep its panel in, while panel,
    /// part and nut may well leave together (a gland in the lid of a box).
    pub(super) strands: bool,
    /// The hardware that leaves before it, in that order.
    pub(super) first: Vec<usize>,
    /// What is in then.
    pub(super) left: Vec<bool>,
}

impl LocatedGeom<'_> {
    pub(super) fn item(&self, x: usize) -> Option<&Item> {
        x.checked_sub(self.graph.parts.len())
            .and_then(|i| self.items.get(i))
            .and_then(Option::as_ref)
    }

    /// The indices of all hardware among the search's bodies.
    pub(super) fn pieces(&self) -> std::ops::Range<usize> {
        let n = self.graph.parts.len();
        n..n + self.items.len()
    }

    /// The hardware that somebody puts in: all but what goes along with a part, a piece of what was
    /// bought ([`super::aboard`]).
    pub(super) fn hardware(&self) -> impl Iterator<Item = usize> + '_ {
        self.pieces().filter(|&h| !self.aboard.goes_along(h))
    }

    /// Whether hardware `h` is there in the finished machine: measured, and on a part of it.
    pub(super) fn is_in(&self, h: usize) -> bool {
        let on_a_part = |i: &Item| !i.mounted.is_empty() || self.aboard.goes_along(h);
        self.item(h).is_some_and(on_a_part)
    }

    /// The parts the hardware `h` is on: those it joins, or the one it goes along with.
    pub(super) fn is_on(&self, h: usize) -> Vec<usize> {
        match self.aboard.part(h).filter(|_| self.aboard.goes_along(h)) {
            Some(part) => vec![part],
            None => self.item(h).map(|i| i.mounted.clone()).unwrap_or_default(),
        }
    }

    /// The hardware about which something is not known, and what: a found order is undecided for it.
    /// `hardware`: what the search was given.
    pub(super) fn undecided(&self, hardware: &[Hardware]) -> Vec<StuckHardware> {
        let of = hardware.iter().zip(&self.items);
        let open = of.filter(|(h, item)| match item {
            Some(item) => matches!(h.reach, Some(Reach::Unknown(_))) && !item.mounted.is_empty(),
            None => true,
        });
        open.map(|(h, _)| StuckHardware {
            connector: h.connector,
            kind: h.kind,
            blocker: None,
            why: h.unknown(),
        })
        .collect()
    }

    /// The `present` hardware of member `m`, the last one first ([`Self::rank`]), so that the
    /// mounting order puts it in in its order.
    pub(super) fn fittings(&self, m: usize, present: &[bool]) -> Vec<usize> {
        let mut out: Vec<usize> = self
            .hardware()
            .filter(|&h| present[h] && self.item(h).is_some_and(|i| i.mounted.contains(&m)))
            .collect();
        out.sort_by_key(|&h| std::cmp::Reverse(self.rank(h)));
        out
    }

    pub(super) fn rank(&self, h: usize) -> (usize, usize) {
        (self.item(h).map_or(h, |i| i.rank), h)
    }

    /// Whether the `present` hardware holds member `m` where it is.
    pub(super) fn held(&self, m: usize, present: &[bool]) -> bool {
        self.fittings(m, present)
            .iter()
            .any(|&h| self.item(h).is_some_and(|i| i.holds.contains(&m)))
    }

    /// `members`, then what is `present` and moves with them: the hardware between them alone (a
    /// bolt that [`Item::waits`] does not: it is out before they move), and what is aboard them
    /// ([`super::aboard`]).
    pub(super) fn with_hardware(&self, members: &[usize], present: &[bool]) -> Vec<usize> {
        let inside = |h: &usize| {
            self.item(*h)
                .filter(|i| !i.waits() && !i.mounted.is_empty())
                .is_some_and(|i| i.mounted.iter().all(|m| members.contains(m)))
        };
        let hardware = self.hardware().filter(|&h| present[h]).filter(inside);
        let load = members.iter().flat_map(|&m| self.along(m, present));
        let load = load.filter(|r| !members.contains(r));
        let with_it = members.iter().copied().chain(hardware);
        with_it.chain(load).collect()
    }

    /// What has to be out before `members` move as one: the `present` hardware that holds one of
    /// them to anything else, the last one first.
    pub(super) fn holding(&self, members: &[usize], present: &[bool]) -> Vec<usize> {
        let inside = self.with_hardware(members, present);
        let held = members.iter().flat_map(|&m| self.fittings(m, present));
        held.filter(|h| !inside.contains(h)).collect()
    }

    /// Whether a `present` bolt ties one of `members` to a reference: until it is out, that
    /// member stays where it is.
    pub(super) fn tied_down(&self, members: &[usize], present: &[bool]) -> bool {
        let fittings = |&m: &usize| self.fittings(m, present);
        let mut all = members.iter().flat_map(fittings);
        all.any(|h| self.item(h).is_some_and(Item::waits))
    }

    /// The state `present` as `x` meets it: hardware into a reference finds that there.
    pub(super) fn with_own_reference(&self, x: usize, present: &[bool]) -> Vec<bool> {
        let mut there = present.to_vec();
        if let Some(reference) = self.item(x).and_then(|i| i.reference) {
            there[reference] = true;
        }
        there
    }

    /// The hardware in, as solids where the assembly was solved, each with the members it is
    /// fixed to.
    pub(super) fn standing_fittings(&self, present: &[bool]) -> Vec<(Vec<usize>, Handle)> {
        self.pieces()
            .filter(|&h| present[h])
            .filter_map(|h| self.item(h).map(|i| (self.is_on(h), i.home)))
            .collect()
    }

    /// Whether connector edge `e` joins its two members in the state `present`: a bolt or a
    /// panel nut only while it is in.
    pub(super) fn joined(&self, e: &AssemblyEdge, present: &[bool]) -> bool {
        self.hardware_of(e).is_none_or(|h| present[h])
    }

    /// Whether `e` is a bolt or a panel nut that is out.
    pub(super) fn unfastened(&self, e: &AssemblyEdge, present: &[bool]) -> bool {
        self.hardware_of(e).is_some_and(|h| !present[h])
    }

    fn hardware_of(&self, e: &AssemblyEdge) -> Option<usize> {
        self.hardware()
            .find(|&h| self.item(h).is_some_and(|i| i.connector == e.connector))
    }

    /// The nut whose part is out already, so nothing keeps it but the room it lies in.
    pub(super) fn loose(&self, h: usize, present: &[bool]) -> bool {
        self.item(h).is_some_and(|i| {
            let part = self.aboard.part(i.members[1]);
            let part = part.filter(|p| i.mounted.contains(p));
            i.kind == HardwareKind::PanelNut && part.is_some_and(|p| !present[p])
        })
    }

    /// The body `x` shows its own thread partner `y` while one of them moves along the
    /// thread, when `x` is hardware with one: the thread is excepted, nothing else.
    pub(super) fn threaded(&self, x: usize, y: usize) -> Option<(Handle, Option<BBox>)> {
        let (onto, body) = self.item(x)?.threaded?;
        (onto == y).then_some(body)
    }

    /// Whether way `k` of `x` turns aside while `x` is a panel nut still on the thread of a part
    /// that is `present`: no way out, and nothing to measure.
    pub(super) fn on_its_thread(&self, x: usize, k: usize, present: &[bool]) -> bool {
        let Some(i) = self.item(x).filter(|i| i.kind == HardwareKind::PanelNut) else {
            return false;
        };
        let way = self.cands[x][k];
        present[i.members[1]]
            && match way.pre {
                Some((_, length)) => length < i.off_thread,
                None => !i.goes_off_along(&way),
            }
    }

    /// Whether `x` is a legacy bolt: judged by its tool room alone, past other parts.
    pub(super) fn by_tool_alone(&self, x: usize) -> bool {
        self.is_legacy(x) && !self.aboard.goes_along(x)
    }

    fn is_legacy(&self, x: usize) -> bool {
        self.item(x).is_some_and(|i| i.legacy)
    }

    /// Whether nothing about the pair `(x, o)` is judged: a legacy bolt stands on the stack
    /// axis, wherever its hole really is, so its place says nothing about its own parts and
    /// other hardware.
    pub(super) fn unjudged(&self, x: usize, o: usize) -> bool {
        let legacy_pair = |h: usize, y: usize| {
            self.is_legacy(h)
                && (self.item(y).is_some() || self.item(h).is_some_and(|i| i.members.contains(&y)))
        };
        legacy_pair(x, o) || legacy_pair(o, x)
    }

    /// The tool room of `x` against `o`, when it is judged ([`Self::unjudged`]).
    pub(super) fn tool_spec(&self, x: usize, o: usize) -> Option<SweepSpec> {
        // (What goes along with a part is in: it needs none.)
        let judged = !self.unjudged(x, o) && !self.aboard.goes_along(x);
        let i = self.item(x).filter(|_| judged)?;
        let [wide, own] = i.tool?;
        let near = self.item(o).is_some() || i.members.contains(&o);
        Some(self.in_place(if near { own } else { wide }, o))
    }

    /// The verdict of bolt `h`, which does not get in together with its washer, for the one after the other: the
    /// washer alone sideways to its place in the state `present`, then the bolt along its axis, its tool behind it.
    pub(super) fn one_after_the_other(
        &self,
        backend: &mut impl GeometryBackend,
        h: usize,
        present: &[bool],
    ) -> Status {
        let Some(item) = self.item(h) else {
            return Status::Fail;
        };
        let (Some(apart), Some(foot)) = (item.apart, item.shank.map(|s| s.foot)) else {
            return Status::Fail;
        };
        let off = item.off;
        let [Some(bolt), Some(washer)] = [apart.bolt.1, apart.washer.1] else {
            return Status::Indeterminate;
        };
        let present = self.to_pass(h, present);
        let others = (0..present.len()).filter(|&o| o != h && present[o]);
        let others: Vec<usize> = others.collect();
        // One body along one leg, from where the leg before it ended.
        let leg = |(body, bounds): (Handle, BBox), before: f64, way: ([f64; 3], f64), o: usize| {
            let mbox = trusted_box(&shifted_box(&bounds, off, before));
            SweepSpec {
                from: match before > 0.0 {
                    true => SweepFrom::corner(body, off, before),
                    false => SweepFrom::Seat(body),
                },
                axis: way.0,
                travel: way.1,
                samples: super::sample_count(way.1),
                ..self.in_place((body, mbox), o)
            }
        };
        // (Up to the first that fails.)
        let mut past = |specs: &mut dyn Iterator<Item = SweepSpec>| -> Status {
            let mut found = Status::Pass;
            while let (true, Some(spec)) = (found != Status::Fail, specs.next()) {
                found = worst(found, self.swept(backend, &spec));
            }
            found
        };
        let tool = past(&mut others.iter().filter_map(|&o| self.tool_spec(h, o)));
        if tool == Status::Fail {
            return tool;
        }
        let out = retraction_along(&self.boxes, &bolt, off);
        let after = past(&mut others.iter().map(|&o| {
            let body = match item.threaded {
                Some((into, _)) if into == o => apart.slim.0,
                _ => apart.bolt.0,
            };
            leg((body, bolt), 0.0, (off, out), o)
        }));
        if after == Status::Fail {
            return after;
        }
        let washer = (apart.washer.0, washer);
        let lifts = WASHER_LIFTS_MM.map(|l| (off, Some(l)));
        let mut first = Status::Fail;
        for way in ways(&lifts, &washer.1, &self.boxes, Some(foot)) {
            let lift = way.pre.map_or(0.0, |(_, l)| l);
            let legs = |&o: &usize| {
                let up = (lift > 0.0).then(|| leg(washer, 0.0, (off, lift), o));
                up.into_iter()
                    .chain([leg(washer, lift, (way.axis, way.retraction), o)])
            };
            first = better(first, past(&mut others.iter().flat_map(legs)));
            if first == Status::Pass {
                break;
            }
        }
        worst(first, worst(tool, after))
    }

    /// Whether bolt `h`, in its place, runs into the material of its own part `m`.
    pub(super) fn shank_hits(
        &self,
        backend: &mut impl GeometryBackend,
        h: usize,
        m: usize,
    ) -> bool {
        let own = |i: &&Item| i.shank.is_some() && i.members.contains(&m);
        if self.item(h).filter(own).is_none() {
            return false;
        }
        let body = self.threaded(h, m);
        let spec = self.in_place(body.unwrap_or((self.handles[h], self.sboxes[h])), m);
        self.swept(backend, &spec) == Status::Fail
    }

    /// How wide (mm) the hole is that part `m`, under the head of bolt `h`, leaves about its
    /// line, and how thick the bolt's shank is, when that is too thick for it.
    pub(super) fn narrow_hole(
        &self,
        backend: &mut impl GeometryBackend,
        h: usize,
        m: usize,
    ) -> Option<[f64; 2]> {
        let item = self.item(h).filter(|i| i.members[1] == m)?;
        let shank = item.shank?;
        let mark = backend.arena_mark();
        let line = backend.cylinder(LINE_MM, shank.length);
        let gap = line
            .and_then(|l| crate::mechanism::place(backend, l, &shank.foot))
            .and_then(|l| backend.separation(l, self.handles[m]));
        backend.arena_truncate(mark).ok()?;
        // (In solid material it is nothing but the kernel's noise.)
        let gap = gap.ok().filter(|&g| g > LINE_MM)?;
        let hole = 2.0 * gap + LINE_MM;
        (hole < shank.diameter).then_some([hole, shank.diameter])
    }

    /// The verdict of item `h` where it sits against `o`, which it is not fixed to.
    pub(super) fn seated(&self, backend: &mut impl GeometryBackend, h: usize, o: usize) -> Status {
        self.swept(
            backend,
            &self.in_place((self.handles[h], self.sboxes[h]), o),
        )
    }

    /// `body` where it is against `o`, as a sweep of no length.
    fn in_place(&self, (body, bounds): Boxed, o: usize) -> SweepSpec {
        SweepSpec {
            from: SweepFrom::Seat(body),
            mbox: bounds,
            axis: [0.0, 0.0, 1.0],
            travel: 0.0,
            samples: 1,
            stat: self.handles[o],
            sbox: self.sboxes[o],
            excused: false,
            allowance: PRESS_FIT_ALLOWANCE,
        }
    }

    /// Whether `x` can leave the state `present`, its own hardware first ([`Self::unfasten`]),
    /// and strands no nut there ([`Leave::strands`]).
    pub(super) fn leave(
        &self,
        x: usize,
        present: &[bool],
        judge: &mut impl FnMut(usize, &[bool]) -> Status,
    ) -> Leave {
        let mut leave = self.unfasten(x, present, judge);
        if leave.status == Status::Pass {
            leave.status = judge(x, &leave.left);
        }
        if leave.status == Status::Pass {
            let out = self.without(x, &leave.left);
            leave.strands = self.hardware().any(|h| {
                out[h]
                    && self.loose(h, &out)
                    && !self.loose(h, &leave.left)
                    && judge(h, &out) != Status::Pass
            });
            if leave.strands {
                leave.status = Status::Fail;
            }
        }
        leave
    }

    /// Take the hardware of `x` out of the state `present`: the pieces that can leave do, each
    /// past what is still there. A piece that holds `x` and cannot leave keeps it in; a panel
    /// nut that cannot leave lets the part it is threaded onto be turned out. `judge` is the
    /// verdict of one body's ways out of a state.
    pub(super) fn unfasten(
        &self,
        x: usize,
        present: &[bool],
        judge: &mut impl FnMut(usize, &[bool]) -> Status,
    ) -> Leave {
        let mut held = if self.item(x).is_some() {
            Vec::new()
        } else {
            self.fittings(x, present)
        };
        let mut left = present.to_vec();
        let mut first = Vec::new();
        let mut unsure;
        loop {
            unsure = false;
            let next = held.iter().position(|&h| match judge(h, &left) {
                Status::Pass => true,
                st => {
                    unsure |= st == Status::Indeterminate;
                    false
                }
            });
            let Some(next) = next else { break };
            let h = held.remove(next);
            left[h] = false;
            first.push(h);
        }
        let status = match (self.held(x, &left), unsure) {
            (false, _) => Status::Pass,
            (true, true) => Status::Indeterminate,
            (true, false) => Status::Fail,
        };
        Leave {
            status,
            strands: false,
            first,
            left,
        }
    }

    /// Move item `h`'s other bodies along with it ([`super::apply_move`]): each located by
    /// `t`, all of them or an error.
    pub(super) fn moved_item(
        &self,
        backend: &mut impl GeometryBackend,
        h: usize,
        t: [f64; 3],
    ) -> crate::geom::GeometryResult<Option<Item>> {
        let Some(mut item) = self.item(h).cloned() else {
            return Ok(None);
        };
        if let Some(shank) = &mut item.shank {
            for (x, by) in shank.foot.trans.iter_mut().zip(t) {
                *x += by;
            }
        }
        let bodies = item
            .threaded
            .iter_mut()
            .map(|(_, b)| b)
            .chain(item.tool.iter_mut().flatten())
            .chain((item.apart.iter_mut()).flat_map(|a| [&mut a.bolt, &mut a.slim, &mut a.washer]));
        for (body, bounds) in bodies {
            *body = backend.locate(*body, [0.0; 3], 0.0, t)?;
            *bounds = bounds.and_then(|b| trusted_box(&shifted_box(&b, t, 1.0)));
        }
        Ok(Some(item))
    }
}
