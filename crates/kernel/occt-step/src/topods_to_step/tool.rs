// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `TopoDSToStep_Tool`: which entities were made of the shapes, and where in the shape the writer is.

use crate::entities::step_shape::TopologicalRepresentationItem;
use crate::entities::{Any, EntityClass, Handle, Ref};
use crate::step_data::StepModel;
use occt_topo::{Edge, Face, IndexedDataMapOfShape, Shape, Shell, Vertex, Wire};

#[derive(Default)]
pub struct Tool {
    map: IndexedDataMapOfShape<Ref<Any>>,
    /// Only planes and lines.
    pub faceted: bool,
    /// Whether curves on surfaces are written.
    pub pcurve_mode: bool,
    /// The surface of the face is turned over in the file.
    pub surface_reversed: bool,
    pub current_shell: Option<Shell>,
    pub current_face: Option<Face>,
    pub current_wire: Option<Wire>,
    pub current_edge: Option<Edge>,
    pub current_vertex: Option<Vertex>,
}

impl Tool {
    pub fn new(faceted: bool, pcurve_mode: bool) -> Self {
        Self { faceted, pcurve_mode, ..Self::default() }
    }

    pub fn is_bound(&self, shape: &Shape) -> bool {
        self.map.contains(shape)
    }

    pub fn bind<T: EntityClass>(&mut self, shape: &Shape, entity: Ref<T>) {
        if let Some(there) = self.map.change_seek(shape) {
            *there = entity.any();
        } else {
            self.map.add(shape, entity.any());
        }
    }

    pub fn find(&self, model: &StepModel, shape: &Shape) -> Handle<TopologicalRepresentationItem> {
        model.cast(*self.map.seek(shape)?)
    }

    /// All shapes with their entities, in the order in which they were bound.
    pub fn shapes(&self) -> impl Iterator<Item = (&Shape, Ref<Any>)> {
        self.map.iter().map(|(s, r)| (s, *r))
    }
}
