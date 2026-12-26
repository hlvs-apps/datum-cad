// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! MAT_Graph, MAT_Arc, MAT_Node, MAT_BasicElt, MAT_Zone: the bisecting locus as a graph. Arcs are pieces of bisectors,
//! nodes the points where they meet, basic elements the pieces of the contours they separate.

use std::collections::BTreeMap;

use occt_gp::precision;

use super::{BisectorId, Pool, Side, TList};
use crate::{Error, Result};

/// The index of an [`Arc`] in its graph.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct ArcId(usize);
/// The index of a [`Node`] in its graph.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct NodeId(usize);
/// The index of a [`BasicElt`] in its graph.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct EltId(usize);

/// MAT_Arc
#[derive(Clone, Debug)]
pub struct Arc {
    pub index: i32,
    pub geom_index: i32,
    pub first_element: EltId,
    pub second_element: EltId,
    first_node: Option<NodeId>,
    second_node: Option<NodeId>,
    first_arc_left: Option<ArcId>,
    first_arc_right: Option<ArcId>,
    second_arc_right: Option<ArcId>,
    second_arc_left: Option<ArcId>,
}

impl Arc {
    pub fn first_node(&self) -> Result<NodeId> {
        self.first_node.ok_or(Error::NoSuchObject("MAT_Arc::FirstNode"))
    }
    pub fn second_node(&self) -> Result<NodeId> {
        self.second_node.ok_or(Error::NoSuchObject("MAT_Arc::SecondNode"))
    }
    pub fn the_other_node(&self, n: NodeId) -> Result<NodeId> {
        if self.first_node == Some(n) {
            self.second_node()
        } else if self.second_node == Some(n) {
            self.first_node()
        } else {
            Err(Error::Domain("MAT_Arc::TheOtherNode"))
        }
    }
    /// Neighbour(aNode, aSide), None where HasNeighbour is false.
    pub fn neighbour(&self, n: NodeId, side: Side) -> Result<Option<ArcId>> {
        if self.first_node == Some(n) {
            Ok(if side == Side::Left { self.first_arc_left } else { self.first_arc_right })
        } else if self.second_node == Some(n) {
            Ok(if side == Side::Left { self.second_arc_left } else { self.second_arc_right })
        } else {
            Err(Error::Domain("MAT_Arc::Neighbour"))
        }
    }
    fn set_neighbour(&mut self, side: Side, n: NodeId, a: Option<ArcId>) -> Result<()> {
        if self.first_node == Some(n) {
            if side == Side::Left {
                self.first_arc_left = a;
            } else {
                self.first_arc_right = a;
            }
        } else if self.second_node == Some(n) {
            if side == Side::Left {
                self.second_arc_left = a;
            } else {
                self.second_arc_right = a;
            }
        } else {
            return Err(Error::Domain("MAT_Arc::SetNeighbour"));
        }
        Ok(())
    }
}

/// MAT_Node
#[derive(Clone, Debug)]
pub struct Node {
    pub index: i32,
    pub geom_index: i32,
    linked_arc: ArcId,
    pub distance: f64,
}

impl Node {
    pub fn on_basic_elt(&self) -> bool {
        self.distance == 0.0
    }
    pub fn infinite(&self) -> bool {
        self.distance == precision::infinite()
    }
}

/// MAT_BasicElt
#[derive(Clone, Debug)]
pub struct BasicElt {
    start_left_arc: Option<ArcId>,
    end_left_arc: Option<ArcId>,
    pub index: i32,
    pub geom_index: i32,
}

impl BasicElt {
    pub fn start_arc(&self) -> Option<ArcId> {
        self.start_left_arc
    }
    pub fn end_arc(&self) -> Option<ArcId> {
        self.end_left_arc
    }
}

/// What MAT_Graph::FusionOfBasicElts reports: the geometry indices of the arcs it merged.
#[derive(Clone, Copy, Debug, Default)]
pub struct Fusion {
    pub arc1: Option<(i32, i32)>,
    pub arc2: Option<(i32, i32)>,
}

/// MAT_Graph
#[derive(Clone, Debug, Default)]
pub struct Graph {
    arc_pool: Vec<Arc>,
    node_pool: Vec<Node>,
    elt_pool: Vec<BasicElt>,
    arcs: BTreeMap<i32, ArcId>,
    basic_elts: BTreeMap<i32, EltId>,
    nodes: BTreeMap<i32, NodeId>,
    number_of_arcs: i32,
    number_of_nodes: i32,
    number_of_basic_elts: i32,
    number_of_infinite_nodes: i32,
}

impl std::ops::Index<ArcId> for Graph {
    type Output = Arc;
    fn index(&self, i: ArcId) -> &Arc {
        &self.arc_pool[i.0]
    }
}
impl std::ops::Index<NodeId> for Graph {
    type Output = Node;
    fn index(&self, i: NodeId) -> &Node {
        &self.node_pool[i.0]
    }
}
impl std::ops::Index<EltId> for Graph {
    type Output = BasicElt;
    fn index(&self, i: EltId) -> &BasicElt {
        &self.elt_pool[i.0]
    }
}

impl Graph {
    pub fn new() -> Self {
        Self::default()
    }

    fn arc_mut(&mut self, i: ArcId) -> &mut Arc {
        &mut self.arc_pool[i.0]
    }

    fn new_node(&mut self, geom_index: i32, linked_arc: ArcId, distance: f64) -> NodeId {
        self.node_pool.push(Node { index: 0, geom_index, linked_arc, distance });
        NodeId(self.node_pool.len() - 1)
    }

    /// Perform: the graph from the roots of the trees of bisectors.
    pub fn perform(
        &mut self,
        semi_infinite: bool,
        pool: &mut Pool,
        roots: &mut TList<BisectorId>,
        nb_basic_elts: i32,
        nb_arcs: i32,
    ) -> Result<()> {
        let mut ind_tab_arcs = 1;
        let nb_roots;
        if semi_infinite {
            nb_roots = roots.number();
            self.number_of_infinite_nodes = nb_roots;
        } else {
            nb_roots = 1;
            self.number_of_infinite_nodes = 0;
        }
        self.number_of_arcs = nb_arcs;
        self.number_of_basic_elts = nb_basic_elts;
        self.number_of_nodes = nb_roots + nb_arcs;
        let mut ind_tab_nodes = self.number_of_nodes;

        for i in 1..=nb_basic_elts {
            self.elt_pool.push(BasicElt { start_left_arc: None, end_left_arc: None, index: i, geom_index: i });
            self.basic_elts.insert(i, EltId(self.elt_pool.len() - 1));
        }

        // The arcs and nodes, from the root bisectors down.
        if semi_infinite {
            // Several entries at infinity.
            roots.first();
            while roots.more() {
                occt_parallel::tick();
                let current = self.make_arc(pool, roots.current()?, &mut ind_tab_arcs, 0)?;
                let end = self.new_node(0, current, precision::infinite());
                self.node_pool[end.0].index = ind_tab_nodes;
                self.arc_mut(current).second_node = Some(end);
                self.nodes.insert(ind_tab_nodes, end);
                roots.next();
                ind_tab_nodes -= 1;
            }
        } else {
            // One entry: the first arc and the root node.
            roots.first();
            let root = roots.current()?;
            let mut current = self.make_arc(pool, root, &mut ind_tab_arcs, 0)?;
            let edge = pool[root].first_edge.ok_or(Error::NoSuchObject("MAT_Bisector::FirstEdge"))?;
            let dist_ext = pool[edge].distance;
            let ind_ext = pool[root].end_point;
            let end = self.new_node(ind_ext, current, dist_ext);
            self.node_pool[end.0].index = ind_tab_nodes;
            self.arc_mut(current).second_node = Some(end);
            self.nodes.insert(ind_tab_nodes, end);
            ind_tab_nodes -= 1;

            // The other arcs of the root node, each the neighbour of the one before.
            let first = current;
            let mut previous = first;
            roots.next();
            while roots.more() {
                occt_parallel::tick();
                current = self.make_arc(pool, roots.current()?, &mut ind_tab_arcs, 0)?;
                self.arc_mut(current).second_node = Some(end);
                self.arc_mut(current).set_neighbour(Side::Left, end, Some(previous))?;
                self.arc_mut(previous).set_neighbour(Side::Right, end, Some(current))?;
                previous = current;
                roots.next();
            }
            self.arc_mut(first).set_neighbour(Side::Left, end, Some(current))?;
            self.arc_mut(current).set_neighbour(Side::Right, end, Some(first))?;
        }
        self.update_nodes(ind_tab_nodes)
    }

    pub fn arc(&self, index: i32) -> Result<ArcId> {
        self.arcs.get(&index).copied().ok_or(Error::NoSuchObject("MAT_Graph::Arc"))
    }
    pub fn basic_elt(&self, index: i32) -> Result<EltId> {
        self.basic_elts.get(&index).copied().ok_or(Error::NoSuchObject("MAT_Graph::BasicElt"))
    }
    pub fn node(&self, index: i32) -> Result<NodeId> {
        self.nodes.get(&index).copied().ok_or(Error::NoSuchObject("MAT_Graph::Node"))
    }
    pub fn number_of_arcs(&self) -> i32 {
        self.number_of_arcs
    }
    pub fn number_of_nodes(&self) -> i32 {
        self.number_of_nodes
    }
    pub fn number_of_infinite_nodes(&self) -> i32 {
        self.number_of_infinite_nodes
    }
    pub fn number_of_basic_elts(&self) -> i32 {
        self.number_of_basic_elts
    }

    /// MAT_Node::PendingNode: the node ends one arc only.
    pub fn pending_node(&self, n: NodeId) -> Result<bool> {
        Ok(self[self[n].linked_arc].neighbour(n, Side::Left)?.is_none())
    }

    /// MAT_Node::LinkedArcs: the arcs that end at the node, turning left.
    pub fn linked_arcs(&self, n: NodeId) -> Result<Vec<ArcId>> {
        let la = self[n].linked_arc;
        let mut s = vec![la];
        let mut next = self[la].neighbour(n, Side::Left)?;
        while let Some(ca) = next {
            occt_parallel::tick();
            if ca == la || s.len() > self.arc_pool.len() {
                break;
            }
            s.push(ca);
            next = self[ca].neighbour(n, Side::Left)?;
        }
        Ok(s)
    }

    /// MAT_Node::NearElts: the basic elements around the node.
    pub fn near_elts(&self, n: NodeId) -> Result<Vec<EltId>> {
        let mut s = Vec::new();
        for (i, a) in self.linked_arcs(n)?.into_iter().enumerate() {
            // The two elements of every second arc.
            if i == 0 || i >= 2 {
                s.push(self[a].first_element);
                s.push(self[a].second_element);
            }
        }
        Ok(s)
    }

    /// FusionOfBasicElts: the element `index_elt2` becomes a part of `index_elt1`.
    pub fn fusion_of_basic_elts(&mut self, index_elt1: i32, index_elt2: i32) -> Result<Fusion> {
        let mut fusion = Fusion::default();
        let elt1 = self.basic_elt(index_elt1)?;
        let elt2 = self.basic_elt(index_elt2)?;
        if elt1 == elt2 {
            return Ok(fusion);
        }
        let zone2 = Zone::new(self, elt2)?;

        // The arcs of the zone of Elt2 now separate Elt1 from something.
        for &a in zone2.frontier() {
            let first = self[a].first_element == elt2;
            let arc = self.arc(self[a].index)?;
            if first {
                self.arc_mut(arc).first_element = elt1;
            } else {
                self.arc_mut(arc).second_element = elt1;
            }
        }

        // The end arc of Elt1 and the start arc of Elt2 may separate the same elements: they become one arc.
        const NO_ARC: Error = Error::NoSuchObject("MAT_BasicElt: no arc");
        let same = |g: &Graph, a: ArcId, b: ArcId| {
            let (e1, e2) = (g[a].first_element, g[a].second_element);
            let (e3, e4) = (g[b].first_element, g[b].second_element);
            (e1 == e3 || e1 == e4) && (e2 == e3 || e2 == e4)
        };
        let ea1 = self[elt1].end_left_arc.ok_or(NO_ARC)?;
        let sa2 = self[elt2].start_left_arc.ok_or(NO_ARC)?;
        if same(self, ea1, sa2) {
            self.fusion_of_arcs(self.arc(self[ea1].index)?, self.arc(self[sa2].index)?)?;
            fusion.arc1 = Some((self[ea1].geom_index, self[sa2].geom_index));
        }

        // The end of Elt1 becomes the end of Elt2.
        self.elt_pool[elt1.0].end_left_arc = self[elt2].end_left_arc;

        // The end arc and the start arc of Elt1 may separate the same elements as well: a closed contour of one element.
        // With two elements the nodes lie on the contour and nothing is merged.
        let sa1 = self[elt1].start_left_arc.ok_or(NO_ARC)?;
        let ea1 = self[elt1].end_left_arc.ok_or(NO_ARC)?;
        if ea1 != sa1 {
            let on_fig = self[self[ea1].first_node()?].on_basic_elt()
                || self[self[ea1].second_node()?].on_basic_elt()
                || self[self[sa1].first_node()?].on_basic_elt()
                || self[self[sa1].second_node()?].on_basic_elt();
            if same(self, ea1, sa1) && !on_fig {
                self.fusion_of_arcs(self.arc(self[ea1].index)?, self.arc(self[sa1].index)?)?;
                fusion.arc2 = Some((self[ea1].geom_index, self[sa1].geom_index));
            }
        }

        let index2 = self[elt2].index;
        self.basic_elts.remove(&index2);
        self.number_of_basic_elts -= 1;
        Ok(fusion)
    }

    /// FusionOfArcs: Arc1 goes from the second node of Arc2 to the second node of Arc1.
    fn fusion_of_arcs(&mut self, arc1: ArcId, arc2: ArcId) -> Result<()> {
        let old_node1 = self[arc1].first_node()?;
        let old_node2 = self[arc2].first_node()?;
        let node = self[arc2].second_node()?;
        self.arc_mut(arc1).first_node = Some(node);

        // The neighbours around the new first node of Arc1.
        if !self[node].infinite() {
            const NO_NEIGHBOUR: Error = Error::NoSuchObject("MAT_Arc::Neighbour");
            let l = self[arc2].neighbour(node, Side::Left)?.ok_or(NO_NEIGHBOUR)?;
            let r = self[arc2].neighbour(node, Side::Right)?.ok_or(NO_NEIGHBOUR)?;
            self.arc_mut(arc1).first_arc_left = Some(l);
            self.arc_mut(arc1).first_arc_right = Some(r);
            let (l, r) = (self.arc(self[l].index)?, self.arc(self[r].index)?);
            self.arc_mut(l).set_neighbour(Side::Right, node, Some(arc1))?;
            self.arc_mut(r).set_neighbour(Side::Left, node, Some(arc1))?;
        } else {
            self.arc_mut(arc1).first_arc_left = None;
            self.arc_mut(arc1).first_arc_right = None;
        }
        self.node_pool[node.0].linked_arc = arc1;

        // Arc2 and the old nodes go.
        for old in [old_node1, old_node2] {
            let index = self[old].index;
            if self.nodes.remove(&index).is_some() {
                self.number_of_nodes -= 1;
            }
        }
        let index = self[arc2].index;
        self.arcs.remove(&index);
        self.number_of_arcs -= 1;

        for e in [self[arc2].first_element, self[arc2].second_element] {
            let be = self.basic_elt(self[e].index)?;
            let be = &mut self.elt_pool[be.0];
            if be.start_left_arc == Some(arc2) {
                be.start_left_arc = Some(arc1);
            }
            if be.end_left_arc == Some(arc2) {
                be.end_left_arc = Some(arc1);
            }
        }
        Ok(())
    }

    /// CompactArcs: the arcs get the indices 1, 2, 3, ... again.
    pub fn compact_arcs(&mut self) {
        let ids: Vec<ArcId> = self.arcs.values().copied().collect();
        self.arcs.clear();
        for (i, id) in ids.into_iter().enumerate() {
            self.arc_pool[id.0].index = i as i32 + 1;
            self.arcs.insert(i as i32 + 1, id);
        }
    }

    /// CompactNodes: the nodes get the indices 1, 2, 3, ... again.
    pub fn compact_nodes(&mut self) {
        let ids: Vec<NodeId> = self.nodes.values().copied().collect();
        self.nodes.clear();
        for (i, id) in ids.into_iter().enumerate() {
            self.node_pool[id.0].index = i as i32 + 1;
            self.nodes.insert(i as i32 + 1, id);
        }
    }

    /// ChangeBasicElts: takes a new numbering of the elements.
    pub fn change_basic_elts(&mut self, new_map: BTreeMap<i32, EltId>) {
        for (&key, &id) in &new_map {
            self.elt_pool[id.0].index = key;
        }
        self.basic_elts = new_map;
    }

    /// UpDateNodes: numbers the first node of each arc and links it to the arc.
    fn update_nodes(&mut self, mut ind_tab_nodes: i32) -> Result<()> {
        for i in 1..=self.number_of_arcs {
            let arc = self.arc(i)?;
            let end = self[arc].first_node()?;
            self.nodes.insert(ind_tab_nodes, end);
            self.node_pool[end.0].index = ind_tab_nodes;
            ind_tab_nodes -= 1;
            self.node_pool[end.0].linked_arc = arc;
        }
        Ok(())
    }

    /// MakeArc: the arcs of the tree under a bisector.
    fn make_arc(&mut self, pool: &mut Pool, bisector: BisectorId, ind_tab_arcs: &mut i32, depth: usize) -> Result<ArcId> {
        if depth > pool.bisectors.len() {
            return Err(Error::Failure("MAT_Graph: the bisectors are no tree"));
        }
        const NO_EDGE: Error = Error::NoSuchObject("MAT_Bisector: no edge");
        let b = &pool[bisector];
        let first_edge = pool[b.first_edge.ok_or(NO_EDGE)?].edge_number;
        let second_edge = pool[b.second_edge.ok_or(NO_EDGE)?].edge_number;
        let (first_elt, second_elt) = (self.basic_elt(first_edge)?, self.basic_elt(second_edge)?);
        self.arc_pool.push(Arc {
            index: *ind_tab_arcs,
            geom_index: b.bisector_number,
            first_element: first_elt,
            second_element: second_elt,
            first_node: None,
            second_node: None,
            first_arc_left: None,
            first_arc_right: None,
            second_arc_right: None,
            second_arc_left: None,
        });
        let current = ArcId(self.arc_pool.len() - 1);
        let mut dist_ext = b.dist_issue_point;
        if dist_ext == precision::infinite() {
            dist_ext = 1.0;
        }
        let end = self.new_node(b.issue_point, current, dist_ext);
        self.arc_mut(current).first_node = Some(end);

        pool[bisector].list.first();
        if !pool[bisector].list.more() {
            // An arc that starts on the contour.
            self.elt_pool[second_elt.0].start_left_arc = Some(current);
            self.elt_pool[first_elt.0].end_left_arc = Some(current);
        } else {
            let mut previous = current;
            let mut next = current;
            while pool[bisector].list.more() {
                occt_parallel::tick();
                let child = pool[bisector].list.current()?;
                next = self.make_arc(pool, child, ind_tab_arcs, depth + 1)?;
                self.arc_mut(next).second_node = Some(end);
                self.arc_mut(next).set_neighbour(Side::Left, end, Some(previous))?;
                self.arc_mut(previous).set_neighbour(Side::Right, end, Some(next))?;
                previous = next;
                pool[bisector].list.next();
            }
            self.arc_mut(current).set_neighbour(Side::Left, end, Some(next))?;
            self.arc_mut(next).set_neighbour(Side::Right, end, Some(current))?;
        }

        self.arc_mut(current).index = *ind_tab_arcs;
        self.arcs.insert(*ind_tab_arcs, current);
        *ind_tab_arcs += 1;
        Ok(current)
    }
}

/// MAT_Zone: the arcs around the points that are nearest to one basic element.
#[derive(Clone, Debug, Default)]
pub struct Zone {
    frontier: Vec<ArcId>,
    limited: bool,
}

impl Zone {
    /// Perform(aBasicElt)
    pub fn new(g: &Graph, elt: EltId) -> Result<Zone> {
        let mut z = Zone { frontier: Vec::new(), limited: true };
        let Some(end_arc) = g[elt].end_arc() else { return Ok(z) };
        let limit = 2 * g.arc_pool.len() + 2;

        // From the end arc along the left neighbours, to a node that ends one arc only or back to the start.
        let mut current = end_arc;
        z.frontier.push(current);
        let mut next_node = node_for_turn(g, current, elt, Side::Left)?;
        let start_node = g[current].the_other_node(next_node)?;
        while !g.pending_node(next_node)? && next_node != start_node {
            occt_parallel::tick();
            current = g[current].neighbour(next_node, Side::Left)?.ok_or(Error::NoSuchObject("MAT_Zone::Perform"))?;
            z.frontier.push(current);
            next_node = g[current].the_other_node(next_node)?;
            if z.frontier.len() > limit {
                return Err(Error::Failure("MAT_Zone::Perform: the zone does not close"));
            }
        }

        // From infinity on: the start arc and its right neighbours.
        if g[next_node].infinite() {
            z.limited = false;
            current = g[elt].start_arc().ok_or(Error::NoSuchObject("MAT_BasicElt::StartArc"))?;
            z.frontier.push(current);
            next_node = node_for_turn(g, current, elt, Side::Right)?;
            while !g[next_node].infinite() {
                occt_parallel::tick();
                current = g[current].neighbour(next_node, Side::Right)?.ok_or(Error::NoSuchObject("MAT_Zone::Perform"))?;
                z.frontier.push(current);
                next_node = g[current].the_other_node(next_node)?;
                if z.frontier.len() > limit {
                    return Err(Error::Failure("MAT_Zone::Perform: the zone does not close"));
                }
            }
        }
        Ok(z)
    }
    pub fn frontier(&self) -> &[ArcId] {
        &self.frontier
    }
    pub fn no_empty_zone(&self) -> bool {
        !self.frontier.is_empty()
    }
    pub fn limited(&self) -> bool {
        self.limited
    }
}

/// MAT_Zone::NodeForTurn
fn node_for_turn(g: &Graph, arc: ArcId, elt: EltId, side: Side) -> Result<NodeId> {
    let mut node = g[arc].first_node()?;
    let mut neighbour = g[arc].neighbour(node, side)?;
    if neighbour.is_none() {
        node = g[arc].second_node()?;
        neighbour = g[arc].neighbour(node, side)?;
    }
    let Some(n) = neighbour else { return Ok(node) };
    if g[n].first_element == elt || g[n].second_element == elt {
        Ok(node)
    } else {
        g[arc].the_other_node(node)
    }
}
