// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! A ShapeBuild_ReShape that several tools share, as they share a handle in C++.

use std::cell::RefCell;
use std::rc::Rc;

use occt_brepbuilder2::history::History;
use occt_gp::Pnt;
use occt_topo::{Shape, ShapeEnum, Vertex};

use super::ShapeBuildReShape;
use crate::shape_extend::Status;

#[derive(Clone, Default)]
pub struct HReShape(Rc<RefCell<ShapeBuildReShape>>);

impl HReShape {
    pub fn new() -> Self {
        Self::default()
    }
    pub fn from_reshape(r: ShapeBuildReShape) -> Self {
        HReShape(Rc::new(RefCell::new(r)))
    }
    /// A copy of what is recorded so far.
    pub fn reshape(&self) -> ShapeBuildReShape {
        self.0.borrow().clone()
    }
    /// True when both are the same object.
    pub fn is_same(&self, o: &HReShape) -> bool {
        Rc::ptr_eq(&self.0, &o.0)
    }
    pub fn clear(&self) {
        self.0.borrow_mut().clear()
    }
    pub fn remove(&self, s: &Shape) {
        self.0.borrow_mut().remove(s)
    }
    pub fn replace(&self, s: &Shape, n: &Shape) {
        self.0.borrow_mut().replace(s, n)
    }
    pub fn merge(&self, parts: &[Shape], product: &Shape) {
        self.0.borrow_mut().merge(parts, product)
    }
    pub fn is_recorded(&self, s: &Shape) -> bool {
        self.0.borrow().is_recorded(s)
    }
    /// The edges that were replaced or that replace another shape.
    pub fn edges(&self) -> Vec<Shape> {
        let is_edge = |s: &&Shape| !s.is_null() && s.shape_type() == ShapeEnum::Edge;
        self.0.borrow().base().recorded().filter(is_edge).cloned().collect()
    }
    pub fn is_new_shape(&self, s: &Shape) -> bool {
        self.0.borrow().base().is_new_shape(s)
    }
    pub fn value(&self, s: &Shape) -> Shape {
        self.0.borrow().value(s)
    }
    pub fn apply(&self, s: &Shape) -> Shape {
        self.0.borrow_mut().apply(s, ShapeEnum::Shape)
    }
    pub fn apply_until(&self, s: &Shape, until: ShapeEnum) -> Shape {
        self.0.borrow_mut().apply(s, until)
    }
    /// Status(shape, newsh, last): the code and the new shape.
    pub fn status_shape(&self, s: &Shape, last: bool) -> (i32, Shape) {
        self.0.borrow_mut().status_shape(s, last)
    }
    pub fn status(&self, s: Status) -> bool {
        self.0.borrow().status(s)
    }
    pub fn set_mode_consider_location(&self, b: bool) {
        self.0.borrow_mut().set_mode_consider_location(b)
    }
    pub fn mode_consider_location(&self) -> bool {
        self.0.borrow().mode_consider_location()
    }
    pub fn copy_vertex(&self, v: &Vertex, tol: f64) -> crate::Result<Vertex> {
        Ok(self.0.borrow_mut().base_mut().copy_vertex(v, tol)?)
    }
    pub fn copy_vertex_at(&self, v: &Vertex, p: &Pnt, tol: f64) -> crate::Result<Vertex> {
        Ok(self.0.borrow_mut().base_mut().copy_vertex_at(v, p, tol)?)
    }
    pub fn history(&self) -> History {
        self.0.borrow().base().history()
    }
}
