// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepMesh_OrientedEdge, BRepMesh_Edge, BRepMesh_Triangle, BRepMesh_PairOfIndex, BRepMesh_DataStructureOfDelaun,
//! BRepMesh_SelectorOfDataStructureOfDelaun (ModelingAlgorithms/TKMesh/BRepMesh). Nodes, links and elements are
//! counted from 1. ClearDeleted is left out: nothing in OCCT calls it.

use occt_parallel::work;
use crate::containers::{Cursor, List, Lists, PackedMap};
use crate::error::{Error, Result};
use crate::vertex_tool::{DegreeOfFreedom, MeshVertex, VertexTool};
use std::collections::VecDeque;

/// BRepMesh_OrientedEdge
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct OrientedEdge {
    pub first_node: usize,
    pub last_node: usize,
}

impl OrientedEdge {
    pub fn new(first_node: usize, last_node: usize) -> Self {
        OrientedEdge { first_node, last_node }
    }
}

/// BRepMesh_Edge
#[derive(Clone, Copy, Debug)]
pub struct MeshEdge {
    first_node: u32,
    last_node: u32,
    movability: DegreeOfFreedom,
}

impl MeshEdge {
    pub fn new(first_node: usize, last_node: usize, movability: DegreeOfFreedom) -> Self {
        MeshEdge { first_node: first_node as u32, last_node: last_node as u32, movability }
    }
    #[inline]
    pub fn first_node(&self) -> usize {
        self.first_node as usize
    }
    #[inline]
    pub fn last_node(&self) -> usize {
        self.last_node as usize
    }
    #[inline]
    pub fn movability(&self) -> DegreeOfFreedom {
        self.movability
    }
    #[inline]
    pub fn set_movability(&mut self, m: DegreeOfFreedom) {
        self.movability = m;
    }
    /// The end that is not `node`; the first one for a node that it does not have.
    #[inline]
    pub fn other_node(&self, node: usize) -> usize {
        if self.first_node as usize == node {
            self.last_node as usize
        } else {
            self.first_node as usize
        }
    }
    /// IsSameOrientation
    #[inline]
    pub fn is_same_orientation(&self, other: &MeshEdge) -> bool {
        self.first_node == other.first_node && self.last_node == other.last_node
    }
    /// IsEqual: the same nodes in any order. Never for a deleted one.
    #[inline]
    pub fn is_equal(&self, other: &MeshEdge) -> bool {
        self.movability != DegreeOfFreedom::Deleted
            && other.movability != DegreeOfFreedom::Deleted
            && (self.is_same_orientation(other)
                || (self.first_node == other.last_node && self.last_node == other.first_node))
    }
}

/// BRepMesh_Triangle
#[derive(Clone, Copy, Debug, Default)]
pub struct MeshTriangle {
    edges: [u32; 3],
    pub orientations: [bool; 3],
    pub movability: DegreeOfFreedom,
}

impl MeshTriangle {
    pub fn new(edges: [usize; 3], orientations: [bool; 3], movability: DegreeOfFreedom) -> Self {
        MeshTriangle { edges: edges.map(|e| e as u32), orientations, movability }
    }
    #[inline]
    pub fn edges(&self) -> [usize; 3] {
        self.edges.map(|e| e as usize)
    }
}

/// BRepMesh_PairOfIndex: the elements on a link, two at most.
#[derive(Clone, Copy, Debug)]
pub struct PairOfIndex {
    idx: [i32; 2],
}

impl Default for PairOfIndex {
    fn default() -> Self {
        PairOfIndex { idx: [-1, -1] }
    }
}

impl PairOfIndex {
    pub fn clear(&mut self) {
        self.idx = [-1, -1];
    }
    /// Append: Err where there are two already.
    #[inline]
    pub fn append(&mut self, index: usize) -> Result<()> {
        if self.idx[0] < 0 {
            self.idx[0] = index as i32;
        } else if self.idx[1] < 0 {
            self.idx[1] = index as i32;
        } else {
            return Err(Error::Failure("BRepMesh_PairOfIndex::Append, more than two index to store"));
        }
        Ok(())
    }
    /// Prepend
    pub fn prepend(&mut self, index: usize) -> Result<()> {
        if self.idx[1] >= 0 {
            return Err(Error::Failure("BRepMesh_PairOfIndex::Prepend, more than two index to store"));
        }
        self.idx = [index as i32, self.idx[0]];
        Ok(())
    }
    #[inline]
    pub fn is_empty(&self) -> bool {
        self.idx[0] < 0
    }
    #[inline]
    pub fn extent(&self) -> usize {
        if self.idx[0] < 0 {
            0
        } else {
            1 + (self.idx[1] >= 0) as usize
        }
    }
    /// FirstIndex: -1 where there is none.
    #[inline]
    pub fn first_index(&self) -> i32 {
        self.idx[0]
    }
    pub fn last_index(&self) -> i32 {
        if self.idx[1] < 0 {
            self.idx[0]
        } else {
            self.idx[1]
        }
    }
    /// Index(1 or 2)
    #[inline]
    pub fn index(&self, pos: usize) -> i32 {
        self.idx[pos - 1]
    }
    /// RemoveIndex(1 or 2)
    #[inline]
    pub fn remove_index(&mut self, pos: usize) {
        if pos == 1 {
            self.idx[0] = self.idx[1];
        }
        self.idx[1] = -1;
    }
    /// The elements themselves.
    #[inline]
    pub fn iter(&self) -> impl Iterator<Item = usize> {
        self.idx.into_iter().take_while(|&i| i >= 0).map(|i| i as usize)
    }
}

/// BRepMesh_DataStructureOfDelaun
#[derive(Clone)]
pub struct DataStructureOfDelaun {
    nodes: VertexTool,
    lists: Lists,
    /// The links at each node.
    node_links: Vec<List>,
    links: Vec<(MeshEdge, PairOfIndex)>,
    del_links: VecDeque<usize>,
    links_of_domain: PackedMap,
    elements: Vec<MeshTriangle>,
    elements_of_domain: PackedMap,
}

impl DataStructureOfDelaun {
    pub fn new(reserved_nodes: usize) -> Self {
        DataStructureOfDelaun {
            nodes: VertexTool::new(),
            lists: Lists::default(),
            node_links: Vec::with_capacity(reserved_nodes),
            links: Vec::with_capacity(reserved_nodes * 3),
            del_links: VecDeque::new(),
            links_of_domain: PackedMap::new(),
            elements: Vec::with_capacity(reserved_nodes * 2),
            elements_of_domain: PackedMap::new(),
        }
    }
    /// Data
    pub fn data(&self) -> &VertexTool {
        &self.nodes
    }
    pub fn data_mut(&mut self) -> &mut VertexTool {
        &mut self.nodes
    }

    // ---- nodes

    pub fn nb_nodes(&self) -> usize {
        self.nodes.extent()
    }
    /// AddNode
    pub fn add_node(&mut self, node: MeshVertex, is_force_add: bool) -> usize {
        let id = self.nodes.add(node, is_force_add);
        if self.node_links.len() < id {
            self.node_links.resize(id, List::default());
        }
        id
    }
    /// IndexOf(Vertex)
    pub fn index_of_node(&mut self, node: &MeshVertex) -> usize {
        self.nodes.find_index(node)
    }
    #[inline]
    pub fn get_node(&self, index: usize) -> &MeshVertex {
        self.nodes.find_key(index)
    }
    /// SubstituteNode: false where the new one is a node already.
    pub fn substitute_node(&mut self, index: usize, new_node: MeshVertex) -> bool {
        if self.nodes.find_index(&new_node) != 0 {
            return false;
        }
        self.nodes.substitute(index, new_node);
        true
    }
    /// RemoveNode: only a free one, unless `is_force`, and only one without links.
    pub fn remove_node(&mut self, index: usize, is_force: bool) {
        if (is_force || self.get_node(index).movability() == DegreeOfFreedom::Free) && self.node_links[index - 1].is_empty() {
            self.nodes.delete_vertex(index);
        }
    }
    /// LinksConnectedTo
    #[inline]
    pub fn links_connected_to(&self, node: usize) -> impl Iterator<Item = usize> + '_ {
        self.lists.iter(&self.node_links[node - 1])
    }
    /// An iterator over LinksConnectedTo that stands while links are removed.
    pub fn links_from(&self, node: usize) -> Cursor {
        self.lists.start(&self.node_links[node - 1])
    }
    /// The link at a place in such a list.
    pub fn link_at(&self, at: Cursor) -> Option<usize> {
        self.lists.value(at)
    }
    /// The place after `at`, as it is now.
    pub fn link_after(&self, at: Cursor) -> Cursor {
        self.lists.after(at)
    }

    // ---- links

    pub fn nb_links(&self) -> usize {
        self.links.len()
    }
    /// IndexOf(Edge): 0 where there is none. Two nodes have one link at most, so the shorter list has it too.
    pub fn index_of_link(&self, link: &MeshEdge) -> usize {
        let list = |n: usize| self.node_links.get(n.wrapping_sub(1));
        let (Some(a), Some(b)) = (list(link.first_node()), list(link.last_node())) else { return 0 };
        let shorter = if a.len() <= b.len() { a } else { b };
        self.lists.iter(shorter).find(|&i| self.links[i - 1].0.is_equal(link)).unwrap_or(0)
    }
    /// AddLink: the number of the link between the two nodes, less than 0 where it runs the other way.
    pub fn add_link(&mut self, link: MeshEdge) -> i32 {
        let known = self.index_of_link(&link);
        if known > 0 {
            return if link.is_same_orientation(self.get_link(known)) { known as i32 } else { -(known as i32) };
        }
        let new = (link, PairOfIndex::default());
        let index = match self.del_links.pop_front() {
            Some(i) => {
                self.links[i - 1] = new;
                i
            }
            None => {
                self.links.push(new);
                self.links.len()
            }
        };
        self.lists.append(&mut self.node_links[link.first_node() - 1], index);
        self.lists.append(&mut self.node_links[link.last_node() - 1], index);
        self.links_of_domain.add(index);
        index as i32
    }
    #[inline]
    pub fn get_link(&self, index: usize) -> &MeshEdge {
        &self.links[index - 1].0
    }
    #[inline]
    pub fn get_link_mut(&mut self, index: usize) -> &mut MeshEdge {
        &mut self.links[index - 1].0
    }
    pub fn links_of_domain(&self) -> &PackedMap {
        &self.links_of_domain
    }
    /// SubstituteLink: false where the new one is a link already.
    pub fn substitute_link(&mut self, index: usize, new_link: MeshEdge) -> bool {
        let link = *self.get_link(index);
        if link.movability() != DegreeOfFreedom::Deleted {
            if self.index_of_link(&new_link) != 0 {
                return false;
            }
            self.clean_link(index, &link);
            self.lists.append(&mut self.node_links[new_link.first_node() - 1], index);
            self.lists.append(&mut self.node_links[new_link.last_node() - 1], index);
        }
        self.links[index - 1] = (new_link, PairOfIndex::default());
        true
    }
    /// RemoveLink: only a free one, unless `is_force`, and only one without elements.
    pub fn remove_link(&mut self, index: usize, is_force: bool) {
        let (link, pair) = self.links[index - 1];
        if link.movability() == DegreeOfFreedom::Deleted
            || (!is_force && link.movability() != DegreeOfFreedom::Free)
            || !pair.is_empty()
        {
            return;
        }
        self.clean_link(index, &link);
        self.get_link_mut(index).set_movability(DegreeOfFreedom::Deleted);
        self.links_of_domain.remove(index);
        self.del_links.push_back(index);
    }
    fn clean_link(&mut self, index: usize, link: &MeshEdge) {
        for node in [link.first_node(), link.last_node()] {
            self.lists.remove(&mut self.node_links[node - 1], index);
        }
    }
    /// ElementsConnectedTo(Link)
    #[inline]
    pub fn elements_connected_to(&self, link_index: usize) -> &PairOfIndex {
        &self.links[link_index - 1].1
    }

    // ---- elements

    pub fn nb_elements(&self) -> usize {
        self.elements.len()
    }
    /// AddElement: Err where one of its links has two elements already.
    pub fn add_element(&mut self, element: MeshTriangle) -> Result<usize> {
        // A triangle with its links, nodes and circle stays in memory: a mesh of millions of them is too much work.
        work::ticks(128);
        self.elements.push(element);
        let index = self.elements.len();
        self.elements_of_domain.add(index);
        for e in element.edges() {
            self.links[e - 1].1.append(index)?;
        }
        Ok(index)
    }
    #[inline]
    pub fn get_element(&self, index: usize) -> &MeshTriangle {
        &self.elements[index - 1]
    }
    pub fn elements_of_domain(&self) -> &PackedMap {
        &self.elements_of_domain
    }
    /// SubstituteElement
    pub fn substitute_element(&mut self, index: usize, new_element: MeshTriangle) -> Result<()> {
        let element = *self.get_element(index);
        self.elements[index - 1] = new_element;
        if element.movability != DegreeOfFreedom::Deleted {
            self.clean_element(index, &element);
            for e in new_element.edges() {
                self.links[e - 1].1.append(index)?;
            }
        }
        Ok(())
    }
    /// RemoveElement
    pub fn remove_element(&mut self, index: usize) {
        let element = *self.get_element(index);
        if element.movability == DegreeOfFreedom::Deleted {
            return;
        }
        self.clean_element(index, &element);
        self.elements[index - 1].movability = DegreeOfFreedom::Deleted;
        self.elements_of_domain.remove(index);
    }
    fn clean_element(&mut self, index: usize, element: &MeshTriangle) {
        if element.movability != DegreeOfFreedom::Free {
            return;
        }
        for e in element.edges() {
            let pair = &mut self.links[e - 1].1;
            if let Some(at) = pair.iter().position(|i| i == index) {
                pair.remove_index(at + 1);
            }
        }
    }
    /// ElementNodes
    #[inline]
    pub fn element_nodes(&self, element: &MeshTriangle) -> [usize; 3] {
        let [e, _, last] = element.edges();
        let (link1, link2) = (self.get_link(e), self.get_link(last));
        let (a, b) = (link1.first_node(), link1.last_node());
        let third = if element.orientations[2] { link2.first_node() } else { link2.last_node() };
        if element.orientations[0] {
            [a, b, third]
        } else {
            [b, a, third]
        }
    }

    // ---- all of it

    /// ClearDomain: removes all elements, and the links that are free then.
    pub fn clear_domain(&mut self) {
        let mut free_edges = PackedMap::new();
        for id in self.elements_of_domain.iter().collect::<Vec<_>>() {
            let element = *self.get_element(id);
            for e in element.edges() {
                free_edges.add(e);
            }
            self.clean_element(id, &element);
            self.elements[id - 1].movability = DegreeOfFreedom::Deleted;
        }
        self.elements_of_domain.clear();
        for e in free_edges.iter() {
            self.remove_link(e, false);
        }
    }
}

/// BRepMesh_SelectorOfDataStructureOfDelaun: collects the elements around nodes, links and elements.
#[derive(Clone, Default)]
pub struct Selector {
    elements: PackedMap,
}

impl Selector {
    pub fn new() -> Self {
        Self::default()
    }
    /// Elements
    pub fn elements(&self) -> &PackedMap {
        &self.elements
    }
    /// NeighboursOfNode
    pub fn neighbours_of_node(&mut self, ds: &DataStructureOfDelaun, node: usize) {
        for link in ds.links_connected_to(node) {
            self.elements_of_link(ds, link);
        }
    }
    /// NeighboursOf(Vertex)
    pub fn neighbours_of_vertex(&mut self, ds: &mut DataStructureOfDelaun, node: &MeshVertex) {
        let index = ds.index_of_node(node);
        if index > 0 {
            self.neighbours_of_node(ds, index);
        }
    }
    /// NeighboursOfLink
    pub fn neighbours_of_link(&mut self, ds: &DataStructureOfDelaun, link: usize) {
        self.neighbours_of_node(ds, ds.get_link(link).first_node());
        self.neighbours_of_node(ds, ds.get_link(link).last_node());
    }
    /// NeighboursOfElement
    pub fn neighbours_of_element(&mut self, ds: &DataStructureOfDelaun, element: usize) {
        for n in ds.element_nodes(ds.get_element(element)) {
            self.neighbours_of_node(ds, n);
        }
    }
    /// NeighboursByEdgeOf(Element)
    pub fn neighbours_by_edge_of(&mut self, ds: &DataStructureOfDelaun, element: usize) {
        for e in ds.get_element(element).edges() {
            self.elements_of_link(ds, e);
        }
    }
    fn elements_of_link(&mut self, ds: &DataStructureOfDelaun, link: usize) {
        for id in ds.elements_connected_to(link).iter() {
            self.elements.add(id);
        }
    }
}
