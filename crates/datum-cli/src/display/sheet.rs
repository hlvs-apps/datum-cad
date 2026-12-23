//! The exploded sheet, `datum draw --exploded`.
//!
//! ```text
//!  Scene::assemblies ─┐
//!                     ├─► Explosion, all the way ─► bodies moved ─► the hidden lines of each
//!  Mountings ─────────┘     ▲          │                                      │
//!              a wider gap ─┘◄─ a part nobody sees in the triangles?          ▼
//!  the names of the bill of materials ─► part list ─► paper, balloons ─► SheetLayout
//! ```
//!
//! Where every part goes is the business of [`Explosion`], as in the viewer; what hides what is
//! the kernel's, as in every other drawing.

mod balloons;
mod paper;
mod plane;
mod sight;
#[cfg(test)]
mod tests;

use std::collections::{BTreeMap, BTreeSet};

use datum_core::assembly::{connector_is_located, parent_edges, world_interface_frame, Transform};
use datum_core::draw::{dimensions, overall, SheetLayout, ViewDir};
use datum_core::geom::{
    EdgeKind, GeometryBackend, GeometryError, GeometryResult, Handle, Segment2D,
};
use datum_core::ir::{format_value, Design, ShapeId};
use datum_core::mechanism::place;
use datum_core::mounting_pose::Deliverable;
use datum_core::part_list::{Item, PartItems};
use datum_core::profile::Stamp;
use datum_core::ride_assembly::note;
use datum_core::spring_pose::resolve_poses;
use datum_view_proto::{
    Arrangement, Assembly, BBox, Explosion, Group, Mountings, Pose, Scene, Standing, Units,
    GROUPS_APART,
};

use super::build::Built;
use super::mounting::{Assembled, UNPLACED};
use super::ways::Placed;
use paper::{Picture, Row, Shown};

/// How wide the gaps between the parts are made, one after the other, until one sees them all. Wider
/// than in the viewer from the start: nobody can turn a sheet of paper to look behind a part.
const SPREADS: [f64; 4] = [2.0, 3.0, 4.5, 7.0];

/// What is drawn: an assembly of the scene and what it is called.
pub(super) struct Subject<'a> {
    pub title: &'a str,
    pub design: &'a Design,
    pub assembly: &'a Assembly,
    pub assembled: &'a Assembled,
    pub mountings: &'a Mountings,
    pub by: Units,
}

/// The sheet, and what else is to be said about it.
#[derive(Debug)]
pub(super) struct Sheet {
    pub layout: SheetLayout,
    /// How many rows the part list has, and how many bodies these are.
    pub rows: usize,
    pub bodies: usize,
    /// The parts one sees nothing of, each with its number.
    pub hidden: Vec<String>,
}

/// A row of the part list with its bodies.
struct Listed {
    name: String,
    /// The bodies of each piece: one, or all that are of one print, or a whole group.
    pieces: Vec<Vec<u32>>,
}

pub(super) fn draw(built: &mut Built, subject: &Subject<'_>) -> GeometryResult<Sheet> {
    let root = ShapeId(subject.assembled.shape);
    let emitted = Deliverable::new(subject.design, Some(root));
    let list = listed(subject, &emitted, &built.scene);
    if list.iter().map(|l| l.pieces.len()).sum::<usize>() < 2 {
        let why = "there is nothing to pull apart: all of it is one print";
        return Err(GeometryError::new(why).with_code("E0785"));
    }
    let holds = holds(&emitted, &subject.assembled.placed);
    let bodies: Vec<(u32, Handle)> = built.bodies.iter().map(|b| (b.node, b.handle)).collect();
    let mounted: BTreeSet<u32> = list.iter().flat_map(|l| l.pieces.concat()).collect();
    let machine = bodies.iter().filter(|(n, _)| mounted.contains(n));
    let machine: Vec<Handle> = machine.map(|(_, h)| *h).collect();
    let whole = built.backend.compound(&machine)?;
    let size = dimensions(overall(&mut built.backend, whole), "mm");

    let started = Stamp::now();
    let explosion = far_enough(&built.scene, subject, &list)
        .ok_or_else(|| GeometryError::new("internal: nothing was pulled apart"))?;
    note("exploded sheet: how far apart", started);
    let picture = project(built, &bodies, &explosion, subject.by, &list, &holds)?;
    if picture.bodies.iter().all(|b| b.seen.is_empty()) {
        let why = "drawing projection produced no visible edges (degenerate or empty solid)";
        return Err(GeometryError::new(why).with_code("E0470"));
    }

    let units = match subject.by {
        Units::Parts => "parts apart",
        Units::Groups => "groups apart",
    };
    let said = proof(subject, explosion.standing);
    let remark = remark(subject).unwrap_or_default();
    let started = Stamp::now();
    let layout = paper::layout(&picture, |scale| {
        [
            subject.title.to_string(),
            format!("exploded view, {units}; assembled: {size}"),
            said.to_string(),
            remark.clone(),
            format!(
                "scale: {}:1, units: mm, datum cad v{}, sheet 1/1",
                format_value(scale),
                crate::gate_cache::DATUM_VERSION.trim()
            ),
        ]
    });
    let layout = layout
        .ok_or_else(|| GeometryError::new("internal: the parts and their list fit on no sheet"))?;
    note("exploded sheet: layout", started);
    let seen = picture.seen();
    let hidden = (1..).zip(&picture.rows).zip(&seen);
    let hidden = hidden.filter(|(_, seen)| **seen == 0);
    Ok(Sheet {
        layout,
        rows: list.len(),
        bodies: mounted.len(),
        hidden: hidden
            .map(|((n, r), _)| format!("{n} `{}`", r.name))
            .collect(),
    })
}

/// How far the view may be trusted as a way to build it.
fn proof(subject: &Subject<'_>, standing: Standing) -> &'static str {
    let ordered = subject.mountings.proven(subject.assembly.node).is_some();
    if !subject.assembled.whole {
        "not proven: bolts, nuts and springs are missing, they could not be placed"
    } else if !ordered {
        "not proven: no mounting order found"
    } else if standing == Standing::Proven {
        "mounting order proven: every part leaves the way it goes in"
    } else {
        match subject.by {
            Units::Parts => "not proven: not every part goes in the way it leaves here",
            Units::Groups => "not proven: not every group goes in as one",
        }
    }
}

/// What an order says nothing about, though the sheet shows it.
fn remark(subject: &Subject<'_>) -> Option<String> {
    let ordered = subject.mountings.proven(subject.assembly.node)?;
    let unplaced = ordered.not_checked.iter().find(|n| *n == UNPLACED)?;
    Some(format!(
        "not checked: {unplaced} (these bolts stand on the stack axis)"
    ))
}

/// The part list, in the order in which the parts are mounted. A group that stays closed is one
/// row that says what is in it.
fn listed(subject: &Subject<'_>, emitted: &Deliverable<'_>, scene: &Scene) -> Vec<Listed> {
    let placed = &subject.assembled.placed;
    let items = PartItems::new(&emitted.design, &emitted.graph);
    let mounting = subject.mountings.proven(subject.assembly.node);
    let ways = mounting.map_or(&subject.assembly.ways, |m| &m.ways);
    let groups: &[Group] = match subject.by {
        Units::Parts => &[],
        Units::Groups => &subject.assembly.groups,
    };
    let name = |node: u32| match scene.nodes.get(node as usize) {
        Some(n) => n.name.clone(),
        None => String::new(),
    };
    let all: Vec<u32> = ways.iter().map(|w| w.node).collect();
    let alone = |n: &u32| !groups.iter().any(|g| g.bodies.contains(n));
    let mut out = Lines::of(
        all.iter().copied().filter(alone),
        placed,
        emitted,
        &items,
        &name,
    );
    out.tell_apart(&name);
    let mut out: Vec<Listed> = out.0.into_iter().map(Line::listed).collect();
    out.extend(groups.iter().map(|g| {
        let bodies = all.iter().copied().filter(|n| g.bodies.contains(n));
        let inside = Lines::of(bodies, placed, emitted, &items, &name).0;
        let inside = inside
            .iter()
            .map(|l| format!("{} x {}", l.pieces.len(), l.name()));
        Listed {
            name: format!("{}: {}", name(g.node), shortened(inside.collect(), 8, "; ")),
            pieces: vec![g.bodies.clone()],
        }
    }));
    let first = |l: &Listed| all.iter().position(|n| l.pieces[0].contains(n));
    out.sort_by_key(first);
    out
}

/// No more of `all` than so many, and how many more there are.
fn shortened(mut all: Vec<String>, most: usize, between: &str) -> String {
    let more = all.len().saturating_sub(most);
    all.truncate(most);
    match more {
        0 => all.join(between),
        _ => format!("{} and {more} more", all.join(between)),
    }
}

/// The bodies that are the same thing.
struct Line {
    item: Item,
    /// What the source calls them, each name once.
    members: Vec<String>,
    /// Each with [`Item::piece`].
    pieces: Vec<(Option<usize>, Vec<u32>)>,
}

struct Lines(Vec<Line>);

impl Lines {
    fn of(
        bodies: impl Iterator<Item = u32>,
        placed: &Placed,
        emitted: &Deliverable<'_>,
        items: &PartItems<'_>,
        name: &impl Fn(u32) -> String,
    ) -> Lines {
        let mut out: Vec<Line> = Vec::new();
        for node in bodies {
            let item = item(node, placed, emitted, items);
            let item = item.unwrap_or_else(|| Item::alone(name(node), node));
            let at = out.iter().position(|l| l.item.is_like(&item));
            let at = at.unwrap_or_else(|| {
                out.push(Line {
                    item: item.clone(),
                    members: Vec::new(),
                    pieces: Vec::new(),
                });
                out.len() - 1
            });
            let line = &mut out[at];
            if let Some(name) = item.member.filter(|m| !line.members.contains(m)) {
                line.members.push(name);
            }
            let known = line
                .pieces
                .iter_mut()
                .find(|(p, _)| p.is_some() && *p == item.piece);
            match known {
                Some((_, bodies)) => bodies.push(node),
                None => line.pieces.push((item.piece, vec![node])),
            }
        }
        Lines(out)
    }

    /// Different parts with one name are called as in the tree of the viewer, `name` of a node.
    fn tell_apart(&mut self, name: &impl Fn(u32) -> String) {
        let names: Vec<String> = self.0.iter().map(Line::name).collect();
        for (line, own) in self.0.iter_mut().zip(&names) {
            if names.iter().filter(|n| *n == own).count() > 1 {
                let bodies = line.pieces.iter().flat_map(|(_, bodies)| bodies);
                line.members = bodies.map(|n| name(*n)).collect();
            }
        }
    }
}

impl Line {
    fn name(&self) -> String {
        let members = shortened(self.members.clone(), 4, ", ");
        let name = match &self.item.name {
            Some(name) if members.is_empty() => name.clone(),
            Some(name) => format!("{name} ({members})"),
            None => members,
        };
        // A letter the PNG font does not have would be a question mark there.
        let plain = [("Ø", "dia "), ("°", " deg"), ("→", " to "), ("ν", "nu")];
        (plain.iter()).fold(name, |s, (from, to)| s.replace(from, to))
    }

    fn listed(self) -> Listed {
        Listed {
            name: self.name(),
            pieces: self.pieces.into_iter().map(|(_, bodies)| bodies).collect(),
        }
    }
}

/// What the body of a node is.
fn item(
    node: u32,
    placed: &Placed,
    emitted: &Deliverable<'_>,
    items: &PartItems<'_>,
) -> Option<Item> {
    if let Some(member) = placed.members.iter().position(|m| *m == Some(node)) {
        return items.member(member);
    }
    if let Some(f) = placed.fasteners.iter().find(|f| f.node == node) {
        return items.fastener(emitted.graph.edges.get(f.edge)?.connector, f.washer);
    }
    if let Some(nut) = placed.nuts.iter().find(|n| n.node == node) {
        return items.nut(nut.connector);
    }
    let spring = placed.springs.iter().find(|s| s.node == node)?;
    items.spring(spring.site)
}

/// Where a part is held by the connector to the one before it, and a spring by its first seat: on
/// the axis of a pin or a bore, which is seldom the middle of the body. Bolts and nuts lie on
/// theirs.
fn holds(emitted: &Deliverable<'_>, placed: &Placed) -> BTreeMap<u32, [f64; 3]> {
    let (design, graph) = (&emitted.design, &emitted.graph);
    let parents = parent_edges(graph);
    let members = placed.members.iter().enumerate();
    let held = members.filter_map(|(m, node)| {
        let edge = graph.edges.get(parents.get(m).copied().flatten()?)?;
        let connector = design.connectors.get(edge.connector)?;
        let located = connector_is_located(design, connector);
        let side = if edge.a == m {
            connector.a
        } else {
            connector.b
        };
        let frame = world_interface_frame(design, graph, &emitted.solved, side, m);
        Some(((*node)?, frame.filter(|_| located)?.trans))
    });
    let mut out: BTreeMap<u32, [f64; 3]> = held.collect();
    if !placed.springs.is_empty() {
        let poses = resolve_poses(design, graph, &emitted.solved);
        let coils = poses.elements.iter().map(|p| (p.site.0, &p.mount_frames));
        let others = poses.general.iter().map(|p| (p.site.0, &p.frames));
        for (site, seats) in coils.chain(others) {
            let spring = placed.springs.iter().find(|s| s.site == site);
            out.extend(spring.map(|s| (s.node, seats[0].trans)));
        }
    }
    out
}

/// With the first of the gaps that hide the fewest parts.
fn far_enough(scene: &Scene, subject: &Subject<'_>, list: &[Listed]) -> Option<Explosion> {
    let mut best: Option<(usize, Explosion)> = None;
    for spread in SPREADS {
        let mountings = Some(subject.mountings);
        let explosion = Explosion::new(scene, mountings, subject.by, spread, &|_| true);
        let hidden = sight::hidden(scene, &apart(&explosion, subject.by), list);
        if best.as_ref().is_none_or(|(least, _)| hidden < *least) {
            best = Some((hidden, explosion));
        }
        if hidden == 0 {
            break;
        }
    }
    Some(best?.1)
}

/// Everything pulled apart, groups closed.
fn apart(explosion: &Explosion, by: Units) -> Arrangement {
    explosion.at(match by {
        Units::Parts => 1.0,
        Units::Groups => GROUPS_APART,
    })
}

/// The view of everything pulled apart.
fn project(
    built: &mut Built,
    bodies: &[(u32, Handle)],
    explosion: &Explosion,
    by: Units,
    list: &[Listed],
    holds: &BTreeMap<u32, [f64; 3]>,
) -> GeometryResult<Picture> {
    let closed = by == Units::Groups;
    let apart = apart(explosion, by);
    let mut moved = Vec::with_capacity(bodies.len());
    let mut ways: Vec<[[f64; 3]; 2]> = Vec::new();
    for (node, handle) in bodies {
        let pose = apart.pose(*node).copied().unwrap_or(Pose::STILL);
        moved.push(match pose.is_still() {
            true => *handle,
            false => place(&mut built.backend, *handle, &transform(&pose))?,
        });
        // From where it is held, else from its middle, to where that is when it is in its seat.
        let middle = |b: BBox| std::array::from_fn(|k| 0.5 * (b.min[k] + b.max[k]));
        let held = holds.get(node).copied();
        let held = held.or_else(|| built.scene.nodes.get(*node as usize)?.bbox.map(middle));
        let trail = match closed {
            true => explosion.trail_of_group(*node),
            false => explosion.trail(*node),
        };
        if let Some((trail, held)) = trail.zip(held) {
            let from = pose.point(held);
            let at = |i: usize| std::array::from_fn(|k| from[k] - trail[0][k] + trail[i][k]);
            let legs = [[at(0), at(1)], [at(1), at(2)]];
            let long = |[a, b]: &[[f64; 3]; 2]| (0..3).any(|k| (a[k] - b[k]).abs() > 1e-3);
            ways.extend(legs.into_iter().filter(long));
        }
    }
    let array = |(x, y, z): (f64, f64, f64)| [x, y, z];
    let (dir, up) = (array(ViewDir::Iso.dir()), array(ViewDir::Iso.up()));
    let started = Stamp::now();
    let drawn = (built.backend).project_hlr_bodies(&moved, &ways, dir, up);
    let drawn = drawn.map_err(|e| {
        let why = format!("the exploded view could not be projected: {e}");
        GeometryError::new(why).with_code("E0470")
    })?;
    note("exploded sheet: hidden lines", started);
    let lines = |of: &[Segment2D], kind: EdgeKind| -> Vec<plane::Line> {
        let of = of.iter().filter(|s| s.kind == kind);
        of.map(|s| [s.a, s.b]).collect()
    };
    let shown = bodies
        .iter()
        .zip(&drawn.bodies)
        .map(|((node, _), own)| Shown {
            piece: list.iter().enumerate().find_map(|(row, l)| {
                let piece = l.pieces.iter().position(|p| p.contains(node))?;
                Some((row, piece))
            }),
            seen: lines(own, EdgeKind::Visible),
            hidden: lines(own, EdgeKind::Hidden),
        });
    let rows = list.iter().map(|l| Row {
        name: l.name.clone(),
        count: l.pieces.len(),
    });
    Ok(Picture {
        bodies: shown.collect(),
        ways: lines(&drawn.lines, EdgeKind::Visible),
        rows: rows.collect(),
    })
}

fn transform(pose: &Pose) -> Transform {
    let axes = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]].map(|a| pose.direction(a));
    Transform {
        rot: std::array::from_fn(|r| std::array::from_fn(|c| axes[c][r])),
        trans: pose.shift,
    }
}
