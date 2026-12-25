// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! TKTopAlgo/MAT: the tree of bisectors while it is computed ([`Bisector`], [`Edge`], [`list::TList`]) and the graph of
//! the finished map ([`Graph`], [`Arc`], [`Node`], [`BasicElt`]).
//!
//! OCCT's objects point at each other; here they lie in pools and hold indices.

pub mod graph;
pub mod list;

use occt_gp::precision;

pub use graph::{Arc, ArcId, BasicElt, EltId, Graph, Node, NodeId, Zone};
pub use list::TList;

/// MAT_Side
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Side {
    Left,
    Right,
}

/// The index of a [`Bisector`] in [`Pool::bisectors`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BisectorId(pub(crate) usize);
/// The index of an [`Edge`] in [`Pool::edges`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct EdgeId(pub(crate) usize);

/// MAT_Bisector
#[derive(Clone, Debug)]
pub struct Bisector {
    pub bisector_number: i32,
    pub index_number: i32,
    pub first_edge: Option<EdgeId>,
    pub second_edge: Option<EdgeId>,
    pub list: TList<BisectorId>,
    pub issue_point: i32,
    pub end_point: i32,
    pub first_vector: i32,
    pub second_vector: i32,
    pub sense: f64,
    pub first_parameter: f64,
    pub second_parameter: f64,
    pub dist_issue_point: f64,
}

impl Default for Bisector {
    fn default() -> Self {
        Bisector {
            bisector_number: -1,
            index_number: 0,
            first_edge: None,
            second_edge: None,
            list: TList::new(),
            issue_point: 0,
            end_point: 0,
            first_vector: 0,
            second_vector: 0,
            sense: 0.0,
            first_parameter: precision::infinite(),
            second_parameter: precision::infinite(),
            dist_issue_point: 0.0,
        }
    }
}

/// MAT_Edge
#[derive(Clone, Debug, Default)]
pub struct Edge {
    pub edge_number: i32,
    pub first_bisector: Option<BisectorId>,
    pub second_bisector: Option<BisectorId>,
    pub distance: f64,
    pub intersection_point: i32,
}

/// The bisectors and edges that handles point at in OCCT.
#[derive(Clone, Debug, Default)]
pub struct Pool {
    pub bisectors: Vec<Bisector>,
    pub edges: Vec<Edge>,
}

impl Pool {
    pub fn new_bisector(&mut self) -> BisectorId {
        self.bisectors.push(Bisector::default());
        BisectorId(self.bisectors.len() - 1)
    }
    pub fn new_edge(&mut self, number: i32) -> EdgeId {
        self.edges.push(Edge { edge_number: number, distance: -1.0, ..Edge::default() });
        EdgeId(self.edges.len() - 1)
    }
}

impl std::ops::Index<BisectorId> for Pool {
    type Output = Bisector;
    fn index(&self, i: BisectorId) -> &Bisector {
        &self.bisectors[i.0]
    }
}
impl std::ops::IndexMut<BisectorId> for Pool {
    fn index_mut(&mut self, i: BisectorId) -> &mut Bisector {
        &mut self.bisectors[i.0]
    }
}
impl std::ops::Index<EdgeId> for Pool {
    type Output = Edge;
    fn index(&self, i: EdgeId) -> &Edge {
        &self.edges[i.0]
    }
}
impl std::ops::IndexMut<EdgeId> for Pool {
    fn index_mut(&mut self, i: EdgeId) -> &mut Edge {
        &mut self.edges[i.0]
    }
}
