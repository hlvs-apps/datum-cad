// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepFill_OffsetAncestors: which edge or corner of the spine each edge of an offset wire comes from.

use occt_topo::top_tools::IndexedDataMapOfShape;
use occt_topo::{Edge, Explorer, Shape, ShapeEnum};

use crate::offset_wire::OffsetWire;
use crate::{Error, Result};

/// BRepFill_OffsetAncestors
#[derive(Clone, Default)]
pub struct OffsetAncestors {
    done: bool,
    map: IndexedDataMapOfShape<Shape>,
}

impl OffsetAncestors {
    pub fn new() -> OffsetAncestors {
        OffsetAncestors::default()
    }

    pub fn of(paral: &mut OffsetWire) -> OffsetAncestors {
        let mut a = OffsetAncestors::default();
        a.perform(paral);
        a
    }

    pub fn perform(&mut self, paral: &mut OffsetWire) {
        let spine = paral.spine().as_shape().clone();
        for kind in [ShapeEnum::Edge, ShapeEnum::Vertex] {
            for s in Explorer::find(&spine, kind) {
                for g in paral.generated_shapes(&s) {
                    match self.map.change_seek(g) {
                        Some(v) => *v = s.clone(),
                        None => {
                            self.map.add(g, s.clone());
                        }
                    }
                }
            }
        }
        self.done = true;
    }

    pub fn is_done(&self) -> bool {
        self.done
    }

    pub fn has_ancestor(&self, e: &Edge) -> bool {
        self.map.contains(e.as_shape())
    }

    /// The edge or vertex of the spine that `e` was made from.
    pub fn ancestor(&self, e: &Edge) -> Result<&Shape> {
        if !self.done {
            return Err(Error::NotDone("BRepFill_OffsetAncestors::Ancestor"));
        }
        self.map.seek(e.as_shape()).ok_or(Error::NoSuchObject("BRepFill_OffsetAncestors::Ancestor"))
    }
}
