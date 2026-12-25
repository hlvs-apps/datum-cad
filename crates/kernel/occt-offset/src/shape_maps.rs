// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Names of the maps that `BRepOffset` uses, and what several of its files need of them.

use std::collections::HashMap;

use occt_bop::ShapeKey;
use occt_topo::{DataMapOfShape, IndexedMapOfShape, MapOfShape, Shape};

use crate::interval::ListOfInterval;
use crate::offset::Offset;

/// NCollection_DataMap<TopoDS_Shape, NCollection_List<TopoDS_Shape>, TopTools_ShapeMapHasher>
pub type DataMapOfShapeListOfShape = DataMapOfShape<Vec<Shape>>;
/// NCollection_DataMap<TopoDS_Shape, TopoDS_Shape, TopTools_ShapeMapHasher>
pub type DataMapOfShapeShape = DataMapOfShape<Shape>;
/// NCollection_DataMap<TopoDS_Shape, double, TopTools_ShapeMapHasher>
pub type DataMapOfShapeReal = DataMapOfShape<f64>;
/// NCollection_DataMap<TopoDS_Shape, NCollection_List<BRepOffset_Interval>, TopTools_ShapeMapHasher>
pub type DataMapOfShapeListOfInterval = DataMapOfShape<ListOfInterval>;
/// NCollection_DataMap<TopoDS_Shape, NCollection_Map<TopoDS_Shape, ..>, TopTools_ShapeMapHasher>
pub type DataMapOfShapeMapOfShape = DataMapOfShape<MapOfShape>;
/// BRepOffset_DataMapOfShapeIndexedMapOfShape
pub type DataMapOfShapeIndexedMapOfShape = DataMapOfShape<IndexedMapOfShape>;
/// NCollection_DataMap<TopoDS_Shape, BRepOffset_Offset, TopTools_ShapeMapHasher>
pub type DataMapOfShapeOffset = DataMapOfShape<Offset>;

/// The images or origins of shapes, in the maps of this crate or in those of `BOPAlgo_Builder`.
pub trait ImagesOf {
    /// NCollection_DataMap::Seek
    fn seek_images(&self, s: &Shape) -> Option<&Vec<Shape>>;
}

impl ImagesOf for DataMapOfShapeListOfShape {
    fn seek_images(&self, s: &Shape) -> Option<&Vec<Shape>> {
        self.seek(s)
    }
}

impl ImagesOf for HashMap<ShapeKey, Vec<Shape>> {
    fn seek_images(&self, s: &Shape) -> Option<&Vec<Shape>> {
        self.get(&ShapeKey(s.clone()))
    }
}

/// The shape with another orientation.
#[inline]
pub(crate) fn oriented_clone(s: &Shape, ori: occt_topo::Orientation) -> Shape {
    s.oriented(ori)
}
