// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `StepToTopoDS_NMTool`: what is needed to read shells that share faces and edges.

use std::collections::HashMap;

use crate::entities::step_repr::RepresentationItem;
use crate::entities::Ref;
use occt_topo::{Explorer, Shape, ShapeEnum};

#[derive(Default)]
pub struct NmTool {
    /// `Bind`, `Find`: the shapes made of the items of all shells.
    pub shapes: HashMap<Ref<RepresentationItem>, Shape>,
    /// The same by the names of the items, for files of I-DEAS.
    pub shapes_by_name: HashMap<Box<str>, Shape>,
    nm_edges: Vec<Shape>,
    pub ideas_case: bool,
    pub active: bool,
}

fn edges(shape: &Shape) -> impl Iterator<Item = Shape> {
    let mut ex = Explorer::new(shape, ShapeEnum::Edge, ShapeEnum::Shape);
    std::iter::from_fn(move || {
        let edge = ex.more().then(|| ex.current().clone())?;
        ex.next();
        Some(edge)
    })
}

impl NmTool {
    pub fn clean_up(&mut self) {
        self.shapes.clear();
        self.shapes_by_name.clear();
        self.nm_edges.clear();
    }

    /// Notes an edge that more than two faces share.
    pub fn register_nm_edge(&mut self, edge: &Shape) {
        if !self.is_edge_registered_as_nm(edge) {
            self.nm_edges.push(edge.clone());
        }
    }

    /// Whether a shell has only such edges, and one of them belongs to `base`, too.
    pub fn is_suspected_as_closing(&self, base: &Shape, suspected: &Shape) -> bool {
        self.is_pure_nm_shell(suspected) && Self::is_adjacent_shell(base, suspected)
    }

    pub fn is_pure_nm_shell(&self, shell: &Shape) -> bool {
        edges(shell).all(|e| self.is_edge_registered_as_nm(&e))
    }

    fn is_edge_registered_as_nm(&self, edge: &Shape) -> bool {
        self.nm_edges.iter().any(|e| e.is_same(edge))
    }

    fn is_adjacent_shell(a: &Shape, b: &Shape) -> bool {
        !a.is_same(b) && edges(a).any(|e| edges(b).any(|f| e.is_same(&f)))
    }
}
