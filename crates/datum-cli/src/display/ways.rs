//! Which way every body of an assembly comes off, read off its connectors, so that a viewer can
//! pull it apart at once. The connector graph and the solved poses say it: no kernel and no search
//! has a part in it, and nothing here is checked.

use std::collections::{BTreeMap, BTreeSet};

use datum_core::assembly::{
    connector_is_located, located_withdrawal_axis, parent_edges, world_interface_frame,
    AssemblyGraph, SolveResult,
};
use datum_core::ir::Design;
use datum_core::part_plan::{hinge_prints, HingePrint};
use datum_core::spring_pose::resolve_poses;
use datum_view_proto::{Assembly, Group, Node, NodeRole, Way};
use serde::{Deserialize, Serialize};

use super::tree::Tree;

/// Without a located connector a part comes off upwards, as the search for the mounting order
/// takes it off.
const UP: [f64; 3] = [0.0, 0.0, 1.0];

/// The scene node of everything one deliverable is made of.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub(crate) struct Placed {
    /// By member of the connector graph; `None` for one without a node.
    pub members: Vec<Option<u32>>,
    /// Bolts and washers, by edge; the bolt of an edge comes before its washer. This list and the
    /// two below are empty when the hardware could not be placed.
    pub fasteners: Vec<PlacedFastener>,
    pub nuts: Vec<PlacedNut>,
    pub springs: Vec<PlacedSpring>,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub(crate) struct PlacedFastener {
    pub node: u32,
    /// Into [`AssemblyGraph::edges`]: a bolt and its washer have the same.
    pub edge: usize,
    /// It is the washer under the head, not the bolt.
    pub washer: bool,
}

/// The nut of a `panel_mount`.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub(crate) struct PlacedNut {
    pub node: u32,
    /// Into [`datum_core::ir::Design::connectors`].
    pub connector: usize,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub(crate) struct PlacedSpring {
    pub node: u32,
    /// Into [`datum_core::ir::Design::spring_sites`].
    pub site: usize,
}

/// A bolt, washer, nut or spring on its way into the list.
struct Hardware {
    node: u32,
    /// The members it is between. It goes onto the first.
    between: [usize; 2],
    /// Another one it goes onto instead: the washer of a bolt.
    over: Option<u32>,
    /// `None`: it is of a piece with it.
    out: Option<[f64; 3]>,
    /// It goes in between them, so before the later one.
    inside: bool,
}

/// The assembly below the group `top`; `None` when it is a single body.
pub(crate) fn assembly(
    tree: &Tree,
    top: u32,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    placed: &Placed,
) -> Option<Assembly> {
    let design = tree.design();
    let parents = parent_edges(graph);
    let above = |m: usize| {
        let edge = graph.edges.get(parents.get(m).copied().flatten()?)?;
        Some(if edge.a == m { edge.b } else { edge.a })
    };
    // The base is put down first whatever it is.
    let mounted: Vec<bool> = (graph.parts.iter().enumerate())
        .map(|(m, p)| m == 0 || !design.is_environment(p.shape))
        .collect();
    // Of the halves of a living hinge the second is of a piece with the first.
    let hinges = hinge_prints(design, graph);
    let halves: BTreeMap<usize, usize> = (hinges.iter())
        .map(|h| (h.members.a, h.members.b))
        .map(|(a, b)| (a.max(b), a.min(b)))
        .collect();

    // What joins two parts that only stand there is as little mounted as they are.
    let (hardware, standing): (Vec<Hardware>, Vec<Hardware>) =
        (hardware(design, graph, solved, placed, &hinges).into_iter())
            .partition(|h| h.between.iter().any(|m| mounted[*m]));
    let mut waiting: Vec<&Hardware> = hardware.iter().collect();
    let mut there: BTreeSet<usize> = BTreeSet::new();
    let mut ways: Vec<Way> = Vec::new();
    for m in from_the_base(graph.parts.len(), above) {
        there.insert(m);
        if let Some(node) = placed.members.get(m).copied().flatten() {
            if mounted[m] {
                let half = halves.get(&m).filter(|a| there.contains(a)).copied();
                let axis = located_withdrawal_axis(design, graph, solved, &parents, m);
                let onto = half.or(above(m)).filter(|o| mounted[*o]);
                ways.push(Way {
                    node,
                    onto: onto.and_then(|o| placed.members[o]),
                    out: above(m)
                        .map(|_| axis.unwrap_or(UP))
                        .filter(|_| half.is_none()),
                    ..Way::default()
                });
            }
        }
        waiting.retain(|h| {
            let [a, b] = h.between.map(|m| there.contains(&m));
            let ready = if h.inside { a || b } else { a && b };
            if ready {
                ways.push(h.way(a, placed));
            }
            !ready
        });
    }
    let known: BTreeSet<u32> = ways.iter().map(|w| w.node).collect();
    for w in &mut ways {
        w.onto = w.onto.filter(|o| known.contains(o));
    }
    let references = placed.members.iter().zip(&mounted);
    let references = references.filter(|(_, m)| !**m).filter_map(|(n, _)| *n);
    let references = references.chain(standing.iter().map(|h| h.node));
    let groups = groups(&tree.nodes, top, placed, &hardware, &known);
    (ways.len() > 1).then(|| Assembly {
        node: top,
        ways,
        groups,
        references: references.collect(),
    })
}

/// The members in the order the connectors reach them, the unconnected ones last.
fn from_the_base(count: usize, above: impl Fn(usize) -> Option<usize>) -> Vec<usize> {
    let mut below: Vec<Vec<usize>> = vec![Vec::new(); count];
    let mut loose = Vec::new();
    for m in 0..count {
        match above(m) {
            Some(p) => below[p].push(m),
            None => loose.push(m),
        }
    }
    let mut out = Vec::with_capacity(count);
    for start in loose {
        let first = out.len();
        out.push(start);
        let mut next = first;
        while let Some(&m) = out.get(next) {
            out.extend(&below[m]);
            next += 1;
        }
    }
    out
}

impl Hardware {
    /// `first`: the first of its two members is there.
    fn way(&self, first: bool, placed: &Placed) -> Way {
        let [a, b] = self.between;
        let onto = if first { a } else { b };
        Way {
            node: self.node,
            onto: self.over.or(placed.members.get(onto).copied().flatten()),
            // Seen from the other member it is on the other side.
            out: (self.out).map(|out| if first { out } else { out.map(|v| -v) }),
            ..Way::default()
        }
    }
}

/// All of it, a washer before its bolt.
fn hardware(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    placed: &Placed,
    hinges: &[HingePrint],
) -> Vec<Hardware> {
    let mut out = Vec::new();
    // The axis of the base points to the side of the clamped part, where the head is.
    let axis = |connector: usize, base: usize| {
        let conn = design.connectors.get(connector);
        let located = conn.filter(|c| connector_is_located(design, c));
        let frame = located.and_then(|c| world_interface_frame(design, graph, solved, c.a, base));
        frame.map_or(UP, |w| w.z_axis())
    };
    let washers = placed.fasteners.iter().filter(|f| f.washer);
    let under: BTreeMap<usize, u32> = washers.map(|f| (f.edge, f.node)).collect();
    for washer in [true, false] {
        for f in placed.fasteners.iter().filter(|f| f.washer == washer) {
            let e = &graph.edges[f.edge];
            out.push(Hardware {
                node: f.node,
                between: [e.b, e.a],
                over: under.get(&f.edge).filter(|_| !washer).copied(),
                out: Some(axis(e.connector, e.a)),
                inside: false,
            });
        }
    }
    // A panel nut comes off on the far side of the panel.
    for nut in &placed.nuts {
        let Some(e) = graph.edges.iter().find(|e| e.connector == nut.connector) else {
            continue;
        };
        out.push(Hardware {
            node: nut.node,
            between: [e.a, e.b],
            over: None,
            out: Some(axis(e.connector, e.a).map(|v| -v)),
            inside: false,
        });
    }
    if placed.springs.is_empty() {
        return out;
    }
    // The axis of the first seat points towards the second.
    let poses = resolve_poses(design, graph, solved);
    let coils = (poses.elements.iter()).map(|p| (p.site, p.members, p.mount_frames[0]));
    let others = poses
        .general
        .iter()
        .map(|p| (p.site, p.members, p.frames[0]));
    for (site, members, frame) in coils.chain(others) {
        if let Some(spring) = placed.springs.iter().find(|s| s.site == site.0) {
            out.push(Hardware {
                node: spring.node,
                between: [members.a, members.b],
                over: None,
                out: hinges
                    .iter()
                    .all(|h| h.site != site)
                    .then_some(frame.z_axis()),
                inside: true,
            });
        }
    }
    out
}

/// The groups the source makes right below `top`, or below the one group that holds everything.
fn groups(
    nodes: &[Node],
    mut top: u32,
    placed: &Placed,
    hardware: &[Hardware],
    mounted: &BTreeSet<u32>,
) -> Vec<Group> {
    // The node below `top` that a member is in, if that is not the member itself.
    let group_of = |top: u32, member: u32| {
        let mut at = member;
        while let Some(p) = nodes[at as usize].parent.filter(|p| *p != top) {
            at = p;
        }
        (at != member && nodes[at as usize].role == NodeRole::Group).then_some(at)
    };
    loop {
        let of = |m: usize| {
            let node = placed.members.get(m).copied().flatten()?;
            Some((node, group_of(top, node)))
        };
        let mut groups: BTreeMap<u32, Vec<u32>> = BTreeMap::new();
        let mut alone = 0;
        for (node, group) in (0..placed.members.len()).filter_map(of) {
            if mounted.contains(&node) {
                match group {
                    Some(g) => groups.entry(g).or_default().push(node),
                    None => alone += 1,
                }
            }
        }
        if let (1, 0, Some(only)) = (groups.len(), alone, groups.keys().next()) {
            top = *only;
            continue;
        }
        for h in hardware.iter().filter(|h| mounted.contains(&h.node)) {
            let [a, b] = h.between.map(|m| of(m).and_then(|(_, g)| g));
            if let Some(g) = a.filter(|_| a == b).and_then(|g| groups.get_mut(&g)) {
                g.push(h.node);
            }
        }
        let groups = groups.into_iter().filter(|(_, bodies)| bodies.len() > 1);
        return groups
            .map(|(node, bodies)| Group { node, bodies })
            .collect();
    }
}
