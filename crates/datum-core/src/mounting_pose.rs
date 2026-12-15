//! The MOUNTING POSE: the pose a spring machine is put together in, when that is not the
//! pose it is emitted at.
//!
//! The mounting search ([`crate::insertion`]) takes a deliverable apart from the pose it is
//! emitted at. A mechanism may be emitted anywhere in its travel: a yoke lifted off the stops
//! its springs press it onto, so that the clearances there can be measured. No part is put in
//! at that pose. The machine is put together where its closing member rests on its stops and
//! is moved afterwards, so a search at the lifted pose finds no order for a machine that has
//! one (the carry, [`crate::spring_mount`]: no stop brings the yoke home there).
//!
//! A deliverable with springs whose own search finds no order is therefore mounted in ANOTHER
//! pose of the same machine when there is one with a verified order and one slide or rail
//! leads from there to the emitted pose:
//!
//! - [`reached_from`]: ANOTHER EMITTED POSE. Two deliverables are the same machine when they
//!   hold, member for member, the same solids made the same way, joined by the same
//!   connectors at the same places of those solids. The other one's slide or rail, moved to
//!   this one's coordinate inside its declared range, must then put every member and every
//!   spring where this deliverable has them. Only a part marked `reference(…)` may differ: it
//!   is drawn for one pose (a string at one height), and no mounting search puts it in. It is
//!   then in no sweep of the travel, so it is named ([`MountingPose::redrawn`]).
//! - [`home`]: the deliverable's OWN pose with its closing members on their end stops, set
//!   back by the one driven slide or rail that holds them off it, within its declared range.
//!
//! The whole search runs at the mounting pose, never one of its rules alone: the strokes, the
//! coil lengths, the stops and every sweep are those of the pose the parts really go in at.
//!
//! The TRAVEL from the mounting pose to the emitted one lies on the motion check's sweep of
//! that slide or rail (a joint with a range and an `at` is always swept over its whole range,
//! [`crate::motion_check`]) with every other driver at its pose: in the deliverable's own
//! motion check for [`home`], in the other deliverable's for [`reached_from`]. Both are part
//! of the run's verdict, so a travel that collides there still fails it. The other
//! deliverable's sweep meets the reference geometry drawn for THAT pose: what the travel does
//! to this pose's redrawn reference parts is proven only where this pose's own slide or rail
//! may run the same way, and every report of the pose says so otherwise.

use std::borrow::Cow;
use std::collections::BTreeMap;

use crate::assembly::{self, AssemblyEdge, AssemblyGraph, SolveResult, Transform};
use crate::insertion::InsertionOrder;
use crate::ir::{ConnectorKind, Design, MechKind, NutRef, ShapeId};
use crate::part_plan::PrintKeys;
use crate::spring::{PartFrame, SpringKind, SpringMembers, SpringMount, SpringSite, SpringSiteId};

/// How far (mm) a joint coordinate may lie from a range end, or from another coordinate, and
/// still be that one.
const COORDINATE_EPS: f64 = 1e-6;
/// How far (mm) the moved machine may put a member or a spring from where the deliverable has
/// it: a tenth of the accepted geometry tolerance.
const PLACE_MM: f64 = 1e-4;
/// How far an entry of the two rotation matrices may differ ([`PLACE_MM`] at 1 m).
const TURN: f64 = 1e-7;

/// Where a deliverable is put together ([`InsertionOrder::mounting_pose`]) and the one motion
/// from there to the pose it is emitted at.
#[derive(Clone, Debug, PartialEq)]
pub struct MountingPose {
    /// The number (from 1) of the emitted pose the parts are put together as; `None`: the
    /// deliverable's own pose set back onto its stops.
    pub emitted: Option<usize>,
    /// The slide or rail that moves, an index into [`Design::mech_joints`]: the other emitted
    /// pose's joint, else the deliverable's own.
    pub joint: usize,
    /// Its coordinate (mm) while the parts go in.
    pub at: f64,
    /// Its coordinate (mm) at the pose the deliverable is emitted at.
    pub to: f64,
    /// The member it moves.
    pub member: usize,
    /// The unit world direction it moves that member in.
    pub direction: [f64; 3],
    /// The members marked `reference(…)` that this deliverable draws differently from the other
    /// emitted pose, ascending, unless its own motion check sweeps the travel: nothing checks
    /// the travel against them.
    pub redrawn: Vec<usize>,
}

impl MountingPose {
    /// How far (mm) the member moves.
    pub fn travel(&self) -> f64 {
        (self.to - self.at).abs()
    }

    /// `"9.28 mm up (+Z) along its guides"`.
    pub(crate) fn travel_words(&self) -> String {
        format!(
            "{} mm {} along its guides",
            crate::mounting::fmt(self.travel()),
            crate::mounting::direction_words(self.direction)
        )
    }

    /// What the travel is not checked against, when there is any; `name` renders a member.
    pub(crate) fn unchecked_words(&self, name: &dyn Fn(usize) -> String) -> Option<String> {
        (!self.redrawn.is_empty()).then(|| {
            let parts: Vec<String> = self.redrawn.iter().map(|&m| name(m)).collect();
            format!(
                "NOT checked on the way: the reference geometry {}, drawn differently for this \
                 pose",
                crate::mounting::and_list(&parts)
            )
        })
    }
}

/// One deliverable: the design scoped to it, its graph and its solved pose.
pub struct Deliverable<'d> {
    pub design: Cow<'d, Design>,
    pub graph: AssemblyGraph,
    pub solved: SolveResult,
}

impl<'d> Deliverable<'d> {
    /// The deliverable `root` of `design` (`None`: the inferred root).
    pub fn new(design: &'d Design, root: Option<ShapeId>) -> Self {
        let design = crate::joint::scoped_design(design, root);
        let graph = assembly::build_graph(&design);
        let solved = assembly::solve(&design, &graph);
        Deliverable {
            design,
            graph,
            solved,
        }
    }

    /// Whether it installs a spring, the only deliverables with a mounting pose of their own.
    pub fn has_springs(&self) -> bool {
        let bindings = crate::spring::SpringBindings::new(&self.design, &self.graph);
        self.design
            .spring_sites
            .iter()
            .any(|site| matches!(bindings.resolve(site), Ok(Some(_))))
    }

    /// The coordinates of its slides and rails, by joint.
    fn travels(&self, solved: &SolveResult) -> BTreeMap<usize, f64> {
        crate::mechanism::joint_values(&self.design, &self.graph, solved)
            .into_iter()
            .enumerate()
            .filter(|&(j, _)| slides(&self.design, j))
            .filter_map(|(j, v)| Some((j, *v?.first()?)))
            .collect()
    }

    /// The pose with `joint` moved from `at` (in `from`, its solved pose there) to `to`.
    fn motion(
        &self,
        emitted: Option<usize>,
        from: &SolveResult,
        (joint, at, to): (usize, f64, f64),
        there: &SolveResult,
    ) -> Option<MountingPose> {
        let edge = self.graph.edges.iter().find(|e| {
            self.design
                .connectors
                .get(e.connector)
                .is_some_and(|c| c.kind.mech_joint() == Some(joint))
        })?;
        let conn = self.design.connectors.get(edge.connector)?;
        let frame =
            assembly::world_interface_frame(&self.design, &self.graph, from, conn.a, edge.a)?;
        // The coordinate grows as `b` moves along the frame's +Z relative to `a`.
        let still = same_place(&from.placement(edge.a)?, &there.placement(edge.a)?);
        let (member, sign) = if still { (edge.b, 1.0) } else { (edge.a, -1.0) };
        let sign = if to > at { sign } else { -sign };
        Some(MountingPose {
            emitted,
            joint,
            at,
            to,
            member,
            direction: frame.z_axis().map(|x| sign * x),
            redrawn: Vec::new(),
        })
    }
}

/// Whether joint `j` is a slide or a rail.
fn slides(design: &Design, j: usize) -> bool {
    design
        .mech_joints
        .get(j)
        .is_some_and(|s| matches!(s.kind, MechKind::Slide | MechKind::Rail))
}

/// The range of joint `j` when it is a driven slide or rail: one with an `at` and a range,
/// which the motion check sweeps from end to end.
fn driven_range(design: &Design, j: usize) -> Option<(f64, f64)> {
    let spec = design.mech_joints.get(j).filter(|_| slides(design, j))?;
    spec.at.and(spec.range)
}

fn same_place(a: &Transform, b: &Transform) -> bool {
    (0..3).all(|i| {
        (a.trans[i] - b.trans[i]).abs() <= PLACE_MM
            && (0..3).all(|k| (a.rot[i][k] - b.rot[i][k]).abs() <= TURN)
    })
}

/// How `here` is reached from the emitted pose `there` (its number `number`, from 1): the same
/// machine, one driven slide or rail of `there` moved inside its declared range (see the
/// module docs). `None` when it is another machine, or no such motion leads here.
pub fn reached_from(
    here: &Deliverable<'_>,
    there: &Deliverable<'_>,
    number: usize,
) -> Option<MountingPose> {
    if !here.design.rides.is_empty() {
        return None;
    }
    let redrawn = same_machine(here, there)?;
    let (mine, theirs) = (here.travels(&here.solved), there.travels(&there.solved));
    here.graph
        .edges
        .iter()
        .zip(&there.graph.edges)
        .find_map(|(h, t)| {
            let joint = |d: &Deliverable<'_>, e: &AssemblyEdge| {
                d.design.connectors.get(e.connector)?.kind.mech_joint()
            };
            let (j, k) = (joint(here, h)?, joint(there, t)?);
            let (&to, &at) = (mine.get(&j)?, theirs.get(&k)?);
            let (lo, hi) = driven_range(&there.design, k)?;
            if (to - at).abs() <= COORDINATE_EPS
                || to < lo - COORDINATE_EPS
                || to > hi + COORDINATE_EPS
            {
                return None;
            }
            let pose = crate::mechanism::solve_pose(&there.design, &there.graph, &[(k, 0, to)]);
            if !pose.converged {
                return None;
            }
            let moved = assembly::walk_with(&there.design, &there.graph, &pose.coords).0;
            if !same_places(here, &moved) || !same_springs(here, there, &moved) {
                return None;
            }
            let pose = there.motion(Some(number), &there.solved, (k, at, to), &moved)?;
            // With the whole travel in its own driven range, this deliverable's motion check
            // sweeps it past its own reference geometry.
            let swept_here = driven_range(&here.design, j)
                .is_some_and(|(lo, hi)| at >= lo - COORDINATE_EPS && at <= hi + COORDINATE_EPS);
            Some(MountingPose {
                redrawn: if swept_here {
                    Vec::new()
                } else {
                    redrawn.clone()
                },
                ..pose
            })
        })
}

/// Whether every member of `here` stands where `moved` puts it.
fn same_places(here: &Deliverable<'_>, moved: &SolveResult) -> bool {
    (0..here.graph.parts.len()).all(|m| {
        here.solved
            .placement(m)
            .zip(moved.placement(m))
            .is_some_and(|(a, b)| same_place(&a, &b))
    })
}

/// Whether `there`, moved to `moved`, has the springs of `here`: the same specification
/// between the same members, mounted the same way at the same places.
fn same_springs(here: &Deliverable<'_>, there: &Deliverable<'_>, moved: &SolveResult) -> bool {
    type Placed = (SpringSiteId, SpringMembers, [Transform; 2]);
    let springs = |d: &Deliverable<'_>, solved: &SolveResult| -> Option<Vec<Placed>> {
        let poses = crate::spring_pose::resolve_poses(&d.design, &d.graph, solved);
        let axial = poses.elements.iter();
        let axial = axial.map(|p| (p.site, p.members, p.mount_frames));
        let general = poses.general.iter().map(|p| (p.site, p.members, p.frames));
        poses
            .diagnostics
            .is_empty()
            .then(|| axial.chain(general).collect())
    };
    let (Some(mine), Some(theirs)) = (springs(here, &here.solved), springs(there, moved)) else {
        return false;
    };
    mine.len() == theirs.len()
        && mine.iter().zip(&theirs).all(|(a, b)| {
            a.1 == b.1
                && a.2.iter().zip(&b.2).all(|(p, q)| same_place(p, q))
                && same_site((here, a.0), (there, b.0), a.1)
        })
}

/// Whether two spring applications between the same `members` of two deliverables hold the same
/// spring by the same mount: its guide, its torsion legs and wind, its gland.
fn same_site(
    (h, x): (&Deliverable<'_>, SpringSiteId),
    (t, y): (&Deliverable<'_>, SpringSiteId),
    members: SpringMembers,
) -> bool {
    let design = &*h.design;
    let site = |id: SpringSiteId| design.spring_sites.get(id.0);
    let (Some(x), Some(y)) = (site(x), site(y)) else {
        return false;
    };
    let kind = |s: &SpringSite| design.springs.get(s.spring.0).map(|s| s.kind);
    let same_frame = |p: PartFrame, q: PartFrame, member: usize| {
        let place = |d: &Deliverable<'_>, frame: PartFrame| {
            let part = d.graph.parts.get(member)?;
            assembly::interface_member_frame(design, frame.interface, part.shape).ok()?
        };
        place(h, p)
            .zip(place(t, q))
            .is_some_and(|(p, q)| same_place(&p, &q))
    };
    let guide = match (x.mount.guide(), y.mount.guide(), members.guide) {
        (None, None, _) => true,
        (Some(p), Some(q), Some(member)) => {
            p.kind == q.kind && p.max_play == q.max_play && same_frame(p.frame, q.frame, member)
        }
        _ => false,
    };
    let mount = match (x.mount, y.mount) {
        (
            SpringMount::Pivot {
                legs: p,
                wind_at_zero: v,
                ..
            },
            SpringMount::Pivot {
                legs: q,
                wind_at_zero: w,
                ..
            },
        ) => v == w && same_frame(p[0], q[0], members.a) && same_frame(p[1], q[1], members.b),
        (SpringMount::Gland(p), SpringMount::Gland(q)) => p == q,
        (p, q) => std::mem::discriminant(&p) == std::mem::discriminant(&q),
    };
    kind(x).is_some() && kind(x) == kind(y) && guide && mount
}

/// Whether two deliverables of one program are the same machine, whatever its pose: member for
/// member the same solids made the same way, imported ones included, and edge for edge the same
/// connectors at the same places of them. A part marked `reference(…)` in both may look
/// different: those that do are returned, ascending. `None`: another machine.
fn same_machine(here: &Deliverable<'_>, there: &Deliverable<'_>) -> Option<Vec<usize>> {
    let (h, t) = (&here.graph, &there.graph);
    if h.parts.len() != t.parts.len() || h.edges.len() != t.edges.len() {
        return None;
    }
    let design = &*here.design;
    let mut solids = Solids {
        design,
        keys: PrintKeys::new(design),
        known: BTreeMap::new(),
    };
    let marked = |id: ShapeId| {
        design.references.contains(&id)
            || design
                .references
                .contains(&crate::history::strip_rigid_transforms(design, id))
    };
    let mut redrawn = Vec::new();
    for (m, (x, y)) in h.parts.iter().zip(&t.parts).enumerate() {
        if marked(x.shape) && marked(y.shape) {
            if !solids.same_solid(x.shape, y.shape) {
                redrawn.push(m);
            }
        } else if !solids.same_part(x.shape, y.shape) {
            return None;
        }
    }
    let same_edge = |(x, y): (&AssemblyEdge, &AssemblyEdge)| {
        (x.a, x.b) == (y.a, y.b) && solids.same_connector((h, x), (t, y))
    };
    h.edges
        .iter()
        .zip(&t.edges)
        .all(same_edge)
        .then_some(redrawn)
}

/// Compares the solids and connectors of two deliverables of one design.
struct Solids<'d> {
    design: &'d Design,
    keys: PrintKeys<'d>,
    /// The compared pairs without a content digest (shapes share subtrees).
    known: BTreeMap<(ShapeId, ShapeId), bool>,
}

impl Solids<'_> {
    /// The same solid made the same way: process, settings, material and print direction.
    fn same_part(&mut self, x: ShapeId, y: ShapeId) -> bool {
        x == y
            || (self.keys.resolver().part(x) == self.keys.resolver().part(y)
                && self.same_solid(x, y))
    }

    /// The same content digest, or, without one (an import under it has none), the same
    /// construction step over the same solids.
    fn same_solid(&mut self, x: ShapeId, y: ShapeId) -> bool {
        if x == y {
            return true;
        }
        match (self.keys.digest(x), self.keys.digest(y)) {
            (Some(a), Some(b)) => return a == b,
            (None, None) => {}
            _ => return false,
        }
        if let Some(&same) = self.known.get(&(x, y)) {
            return same;
        }
        let design = self.design;
        let same = match (design.shapes.get(x.0), design.shapes.get(y.0)) {
            (Some(a), Some(b)) => {
                a.kind == b.kind
                    && a.inputs.len() == b.inputs.len()
                    && a.inputs
                        .iter()
                        .zip(&b.inputs)
                        .all(|(&i, &j)| self.same_solid(i, j))
            }
            _ => false,
        };
        self.known.insert((x, y), same);
        same
    }

    /// The same connector at the same places of its two members, with the same hardware. Its
    /// pose (`at`) and the range declared for it may differ.
    fn same_connector(
        &mut self,
        (h, x): (&AssemblyGraph, &AssemblyEdge),
        (t, y): (&AssemblyGraph, &AssemblyEdge),
    ) -> bool {
        let design = self.design;
        let (Some(c), Some(d)) = (
            design.connectors.get(x.connector),
            design.connectors.get(y.connector),
        ) else {
            return false;
        };
        let purchased = |p: Option<usize>, q: Option<usize>| match (p, q) {
            (None, None) => true,
            (Some(p), Some(q)) => {
                p == q || {
                    let key = |i: usize| design.standard_parts.get(i).map(crate::bom::line_key);
                    key(p).is_some() && key(p) == key(q)
                }
            }
            _ => false,
        };
        let kind = match (c.kind, d.kind) {
            (
                ConnectorKind::Bayonet { lock_angle: p },
                ConnectorKind::Bayonet { lock_angle: q },
            ) => p == q,
            (ConnectorKind::Screw { screw: p }, ConnectorKind::Screw { screw: q }) => design
                .screws
                .get(p)
                .zip(design.screws.get(q))
                .is_some_and(|(p, q)| p.turns() == q.turns()),
            (p, q) => std::mem::discriminant(&p) == std::mem::discriminant(&q),
        };
        let nut = match (&c.panel_nut, &d.panel_nut) {
            (None, None) => true,
            (Some(p), Some(q)) => {
                p.panel_t == q.panel_t
                    && match (p.nut, q.nut) {
                        (NutRef::Standard(p), NutRef::Standard(q)) => purchased(Some(p), Some(q)),
                        (NutRef::Solid(p), NutRef::Solid(q)) => self.same_part(p, q),
                        _ => false,
                    }
            }
            _ => false,
        };
        let place = |g: &AssemblyGraph, iface: usize, member: usize| {
            let part = g.parts.get(member)?;
            assembly::interface_member_frame(design, iface, part.shape).ok()
        };
        let same_interface =
            |(p, m): (usize, usize), (q, n): (usize, usize)| match (place(h, p, m), place(t, q, n))
            {
                (Some(Some(p)), Some(Some(q))) => same_place(&p, &q),
                (Some(None), Some(None)) => true,
                _ => false,
            };
        kind && nut
            && c.cd_override == d.cd_override
            && purchased(c.fastener(), d.fastener())
            && purchased(c.washer(), d.washer())
            && same_interface((c.a, x.a), (d.a, y.a))
            && same_interface((c.b, x.b), (d.b, y.b))
    }
}

/// `here`'s own pose with the closing member of every printed coil that another part guides
/// on its end stops, when one driven slide or rail of those members holds them off it: the
/// coils' push runs that joint to the end of its range, and every slide and rail of them must
/// then be at such an end. `None` when they rest there already, or no such pose exists.
pub fn home(here: &Deliverable<'_>) -> Option<MountingPose> {
    let design = &*here.design;
    if !design.rides.is_empty() {
        return None;
    }
    let poses = crate::spring_pose::resolve_poses(design, &here.graph, &here.solved);
    // The end of each slide / rail the coils push their closing member to, by joint.
    let mut ends: BTreeMap<usize, f64> = BTreeMap::new();
    for p in &poses.general {
        let coil = design
            .spring_sites
            .get(p.site.0)
            .and_then(|s| design.springs.get(s.spring.0))
            .is_some_and(|s| matches!(s.kind, SpringKind::PrintedCoil(_)));
        let closer = p.members.b;
        if !coil
            || p.members
                .guide
                .is_none_or(|g| g == p.members.a || g == closer)
        {
            continue;
        }
        let push = p.frame.z_axis();
        for e in &here.graph.edges {
            if e.a != closer && e.b != closer {
                continue;
            }
            let conn = design.connectors.get(e.connector)?;
            let Some(joint) = conn.kind.mech_joint().filter(|&j| slides(design, j)) else {
                continue;
            };
            let frame =
                assembly::world_interface_frame(design, &here.graph, &here.solved, conn.a, e.a)?;
            // The coordinate grows as `e.b` moves along the frame's +Z relative to `e.a`.
            let along: f64 = frame.z_axis().iter().zip(push).map(|(x, y)| x * y).sum();
            let along = if e.b == closer { along } else { -along };
            let (lo, hi) = design.mech_joints.get(joint)?.range?;
            ends.insert(joint, if along > 0.0 { hi } else { lo });
        }
    }
    let off = |values: &BTreeMap<usize, f64>, j: usize, end: f64| {
        values
            .get(&j)
            .is_none_or(|v| (v - end).abs() > COORDINATE_EPS)
    };
    let values = here.travels(&here.solved);
    let mut drivers = ends
        .iter()
        .filter(|&(&j, &end)| driven_range(design, j).is_some() && off(&values, j, end));
    let (&joint, &at) = drivers.next()?;
    if drivers.next().is_some() {
        return None;
    }
    let back = set_back(design, joint, at);
    let solved = assembly::solve(&back, &here.graph);
    let values = here.travels(&solved);
    if ends.iter().any(|(&j, &end)| off(&values, j, end)) {
        return None;
    }
    let to = *here.travels(&here.solved).get(&joint)?;
    here.motion(None, &solved, (joint, at, to), &here.solved)
}

/// `design` with the driver `joint` at `at`: the design whose search is the mounting order of
/// a [`home`] pose (also for a check view of it).
pub fn set_back(design: &Design, joint: usize, at: f64) -> Design {
    let mut back = design.clone();
    if let Some(spec) = back.mech_joints.get_mut(joint) {
        spec.at = Some(at);
    }
    back
}

/// The order of a deliverable mounted in `pose`, from the ORDERED `order` searched there.
///
/// Of another emitted pose only the sequence of the members is kept, which both number
/// alike: its springs, connectors and paths are that pose's, and its own report lists them.
pub fn mounted_in(order: &InsertionOrder, pose: MountingPose) -> InsertionOrder {
    let then = format!(
        "then #{} moves {} into this pose",
        pose.member,
        pose.travel_words()
    );
    let unchecked = pose
        .unchecked_words(&|m| format!("#{m}"))
        .map_or_else(String::new, |words| format!("; {words}"));
    match pose.emitted {
        Some(number) => InsertionOrder {
            outcome: order.outcome,
            order: order.order.clone(),
            detail: format!(
                "put together as emitted pose #{number}, the same machine, whose insertion order \
                 is verified; {then} (swept by the motion check of emitted pose #{number}){unchecked}"
            ),
            mounting_pose: Some(pose),
            ..Default::default()
        },
        None => InsertionOrder {
            detail: format!(
                "put together with slide #{} set back to {} mm, its end stop: {}; {then}",
                pose.joint,
                crate::mounting::fmt(pose.at),
                order.detail
            ),
            mounting_pose: Some(pose),
            ..order.clone()
        },
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const TWO_POSES: &str = include_str!("../../datum-cli/tests/fixtures/spring_two_poses.datum");

    /// The two emitted poses of the fixture with `edits` applied: the mounting pose the pressed
    /// one is reached from, and its own pose set back onto the stops.
    fn poses(edits: &[(&str, &str)]) -> (Option<MountingPose>, Option<MountingPose>) {
        let mut source = TWO_POSES.to_string();
        for (old, new) in edits {
            assert!(source.contains(old), "the fixture has no `{old}`");
            source = source.replacen(old, new, 1);
        }
        let result = crate::pipeline::compile(&source);
        assert!(result.accepted(), "{edits:?}: {:?}", result.diagnostics);
        let design = result.design.expect("an accepted program has a design");
        let of = |i: usize| Deliverable::new(&design, result.emits[i].shape);
        let (resting, pressed) = (of(0), of(1));
        assert!(pressed.has_springs());
        // Resting on its stops, the machine is no moved pose of anything.
        assert_eq!(home(&resting), None, "{edits:?}");
        (reached_from(&pressed, &resting, 1), home(&pressed))
    }

    /// The slide of the pressed pose held to a hair below its height, as a pose drawn for one
    /// height is: its own stops are out of its reach.
    const PINNED: (&str, &str) = (
        "    } else {\n        slide(guide, bush, -2mm, 0mm, at);",
        "    } else {\n        slide(guide, bush, at, at + 0.001mm, at);",
    );

    // Value: protects=the one motion between two emitted poses, or back onto the stops, with
    // its member, distance and direction, whichever side of the slide the moving part is;
    // fails_when=a pose pinned to its height is refused although the resting pose's travel
    // reaches it, or its own stops are claimed in reach; why_new=issue #28: the lifted
    // Hochhaus-Verschalung holds its slide to 1 um because its string is drawn for that height;
    // seam=`reached_from` and `home`; no_claim=that an order exists there (the search decides).
    #[test]
    fn a_pressed_pose_is_reached_from_the_resting_one_and_from_its_own_stops() {
        let moved = |pose: Option<MountingPose>, emitted: Option<usize>| {
            let pose = pose.expect("a mounting pose");
            assert_eq!(pose.emitted, emitted);
            assert_eq!((pose.at, pose.to, pose.member), (0.0, -1.0, 1));
            assert_eq!(pose.direction, [0.0, 0.0, -1.0]);
        };
        let (other, own) = poses(&[]);
        moved(other, Some(1));
        moved(own, None);
        let (other, own) = poses(&[PINNED]);
        moved(other, Some(1));
        assert_eq!(own, None);
        // Reference geometry is drawn for one pose: another shape of it is no other machine, but
        // the way past it is checked by nothing, so it is named.
        assert_eq!(poses(&[PINNED]).0.unwrap().redrawn, [4]);
        // Not when its own slide runs back to the stops: its own sweep meets it.
        assert_eq!(poses(&[]).0.unwrap().redrawn, [0usize; 0]);
        let still = ("pick(at, 0mm, 2mm)", "0mm");
        assert_eq!(poses(&[PINNED, still]).0.unwrap().redrawn, [0usize; 0]);
        let (other, _) = poses(&[(
            "box(4mm, 4mm, 2mm), 28mm, 2mm",
            "box(4mm, 4mm, pick(at, 2mm, 1mm)), 28mm, 2mm",
        )]);
        moved(other, Some(1));
    }

    // Value: protects=a pose takes the order of another one only as the SAME machine moved by
    // a slide that is swept there; fails_when=a part, its material, a spring, the kind or place
    // of a joint or the members differ, or the pose lies outside the swept range, and the
    // order is taken over all the same (a false pass); why_new=issue #28's two-pose programs;
    // seam=`same_machine`, `same_springs` and the driven range; no_claim=manufacturing beyond
    // what the resolved process and material hold.
    #[test]
    fn another_machine_or_an_unswept_travel_lends_no_order() {
        let cases: &[(&str, &str, &str)] = &[
            (
                "a thicker rod head",
                "fuse(shank2, move(cylinder(24mm, 2mm,",
                "fuse(shank2, move(cylinder(24mm, pick(at, 2mm, 2.5mm),",
            ),
            (
                "another material",
                "    let hole1 =",
                "    if at == 0mm { base.material = petg; } else { base.material = pla; }\n    let hole1 =",
            ),
            ("another coil", "1.2mm, 14mm, 5,", "1.2mm, pick(at, 14mm, 14.5mm), 5,"),
            (
                "another joint kind",
                "    glue(tab_on_lid, tab_foot);",
                "    if at == 0mm { glue(tab_on_lid, tab_foot); } else { nest(tab_on_lid, tab_foot); }",
            ),
            (
                "a joint elsewhere on the same parts",
                "let dab = move(cylinder(1mm, 1mm, datum_z()), 30mm, 26mm, 18mm);",
                "let dab = move(cylinder(1mm, 1mm, datum_z()), pick(at, 30mm, 31mm), 26mm, 18mm);",
            ),
            (
                "a travel the resting pose does not sweep",
                "slide(guide, bush, -2mm, 0mm, at);",
                "slide(guide, bush, -0.5mm, 0mm, at);",
            ),
        ];
        for (what, old, new) in cases {
            let (other, own) = poses(&[PINNED, (old, new)]);
            assert_eq!(other, None, "{what}");
            assert_eq!(own, None, "{what}");
        }
        // An imported part is bought hardware, no drawing: it must stand where it stood.
        let import = (
            "// One machine",
            "import_geometry bar \"bar.step\";\n// One machine",
        );
        let bar = |at: &'static str| {
            (
                "reference(move(box(4mm, 4mm, 2mm), 28mm, 2mm, 4mm + pick(at, 0mm, 2mm)))",
                at,
            )
        };
        let (same, _) = poses(&[PINNED, import, bar("move(bar, 28mm, 2mm, 4mm)")]);
        assert_eq!(same.map(|p| p.redrawn), Some(vec![]));
        let (other, _) = poses(&[
            PINNED,
            import,
            bar("move(bar, 28mm, 2mm, 4mm + pick(at, 0mm, 2mm))"),
        ]);
        assert_eq!(other, None, "another imported part");
    }
}
