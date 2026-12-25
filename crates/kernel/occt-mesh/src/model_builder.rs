// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! IMeshTools_ShapeExplorer, BRepMesh_ShapeVisitor, BRepMesh_ModelBuilder (ModelingAlgorithms/TKMesh), and
//! BRepLib::ReverseSortFaces (ModelingAlgorithms/TKTopAlgo/BRepLib/BRepLib.cxx).

use crate::data::{ModelData, Parameters, STATUS_FAILURE, STATUS_UNORIENTED_WIRE};
use crate::error::Result;
use crate::shape_tool::box_max_dimension;
use occt_bnd::{brep_bnd_lib, BndBox};
use occt_geom::{GeomAdaptorSurface, SurfaceType};
use occt_gp::precision;
use occt_shapeanalysis::shape_analysis::{outer_wire, ShapeAnalysisWire, WireOrder};
use occt_shapeanalysis::shape_extend::{Status, WireData as ExtendWireData};
use occt_topo::brep::tool as bt;
use occt_topo::top_abs::{Orientation, ShapeEnum};
use occt_topo::top_exp::Explorer;
use occt_topo::topods::{Edge, Face, Shape, Wire};
use occt_topo::{IndexedMapOfShape, Location, MapOfShape};

/// BRepLib::ReverseSortFaces: the faces by the kind of their surface: others, tori, spheres, cones, cylinders, planes.
fn reverse_sort_faces(shape: &Shape) -> Vec<Face> {
    let mut faces: Vec<(u8, Face)> = Explorer::new(shape, ShapeEnum::Face, ShapeEnum::Shape)
        .map(|f| {
            let f = Face::from_shape_unchecked(f);
            let kind = bt::surface(&f).0.and_then(|s| Some(GeomAdaptorSurface::new(&s).ok()?.get_type()));
            let rank = match kind.unwrap_or(SurfaceType::OtherSurface) {
                SurfaceType::Torus => 1,
                SurfaceType::Sphere => 2,
                SurfaceType::Cone => 3,
                SurfaceType::Cylinder => 4,
                SurfaceType::Plane => 5,
                _ => 0,
            };
            (rank, f)
        })
        .collect();
    faces.sort_by_key(|(rank, _)| *rank);
    faces.into_iter().map(|(_, f)| f).collect()
}

/// BRepMesh_ShapeVisitor: puts edges and faces into a model.
pub struct ShapeVisitor<'a> {
    model: &'a mut ModelData,
    /// The edges of the model, at the places that they have there.
    edges: IndexedMapOfShape,
}

impl<'a> ShapeVisitor<'a> {
    pub fn new(model: &'a mut ModelData) -> Self {
        ShapeVisitor { model, edges: IndexedMapOfShape::default() }
    }
    /// Visit(Edge)
    pub fn visit_edge(&mut self, edge: &Edge) {
        let before = self.edges.extent();
        if self.edges.add(edge) > before {
            self.model.add_edge(edge.clone());
        }
    }
    /// Visit(Face): its edges have to be in the model already.
    pub fn visit_face(&mut self, face: &Face) -> Result<()> {
        occt_brepbuilder::tools::update(face);
        let face_idx = self.model.add_face(face.clone());
        // The outer wire is the first one in the model.
        let outer = outer_wire(face).map_err(|e| crate::Error::Geom(e.to_string()))?;
        if !self.add_wire(&outer, face_idx)? {
            self.model.faces[face_idx].set_status(STATUS_FAILURE);
            return Ok(());
        }
        for w in Explorer::new(face, ShapeEnum::Wire, ShapeEnum::Shape) {
            let w = Wire::from_shape_unchecked(w);
            if !w.is_same(&outer) && !self.add_wire(&w, face_idx)? {
                // Only the outer wire is needed.
                self.model.faces[face_idx].set_status(STATUS_UNORIENTED_WIRE);
            }
        }
        Ok(())
    }
    /// addWire: with its edges in their order. False where they have none.
    fn add_wire(&mut self, wire: &Wire, face_idx: usize) -> Result<bool> {
        if wire.is_null() {
            return Ok(false);
        }
        let (wire_data, _) = ExtendWireData::from_wire(wire, true, false);
        let mut wire_tool = ShapeAnalysisWire::new();
        wire_tool.load(wire_data.clone());
        wire_tool.set_face(&self.model.faces[face_idx].face).map_err(|e| crate::Error::Geom(e.to_string()))?;
        wire_tool.set_precision(precision::confusion());
        let mut order_tool = WireOrder::new();
        // An edge without vertices has no place in the order.
        let ordered = wire_tool.check_order_with(&mut order_tool, true, false, false);
        if ordered.is_err() || wire_tool.last_check_status(Status::Fail) {
            return Ok(false);
        }
        let face = &mut self.model.faces[face_idx];
        if wire_tool.last_check_status(Status::Done3) {
            face.set_status(STATUS_UNORIENTED_WIRE);
        }
        let edges_nb = order_tool.nb_edges();
        if edges_nb != wire_data.nb_edges() {
            return Ok(false);
        }
        let wire_idx = face.add_wire(wire.clone());
        for i in 1..=edges_nb {
            let edge = wire_data.edge(order_tool.ordered(i));
            if edge.orientation() == Orientation::External {
                continue;
            }
            let edge_idx = self.edges.find_index(&edge);
            if edge_idx == 0 {
                return Err(crate::Error::Failure("NCollection_DataMap::Find"));
            }
            self.model.edges[edge_idx - 1].add_pcurve(face_idx, edge.orientation());
            self.model.faces[face_idx].wires[wire_idx].add_edge(edge_idx - 1, edge.orientation());
        }
        Ok(true)
    }
}

/// visitEdges: those of `shape` that have a curve.
fn visit_edges(visitor: &mut ShapeVisitor, shape: &Shape, is_reset_location: bool, to_avoid: ShapeEnum) {
    for e in Explorer::new(shape, ShapeEnum::Edge, to_avoid) {
        let e = Edge::from_shape_unchecked(e);
        if bt::is_geometric_edge(&e) {
            visitor.visit_edge(&if is_reset_location { e.located(Location::default()) } else { e });
        }
    }
}

/// IMeshTools_ShapeExplorer::Accept: first the edges that are on no face, then each face with its edges, once.
pub fn explore(shape: &Shape, visitor: &mut ShapeVisitor) -> Result<()> {
    visit_edges(visitor, shape, true, ShapeEnum::Face);
    let mut seen = MapOfShape::default();
    for face in reverse_sort_faces(shape) {
        if !seen.add(&face.located(Location::default())) || !bt::is_geometric_face(&face) {
            continue;
        }
        visit_edges(visitor, &face, false, ShapeEnum::Shape);
        visitor.visit_face(&face.oriented(Orientation::Forward))?;
    }
    Ok(())
}

/// BRepMesh_ModelBuilder::performInternal: None for a shape that is nowhere.
pub fn build_model(shape: &Shape, params: &Parameters) -> Result<Option<ModelData>> {
    let mut b = BndBox::new();
    if !shape.is_null() {
        brep_bnd_lib::add(shape, &mut b, false)?;
    }
    let Some(max_dimension) = box_max_dimension(&b) else { return Ok(None) };
    let mut model = ModelData::new(shape.clone());
    model.max_size = if params.relative { max_dimension } else { params.deflection.max(params.deflection_interior) };
    explore(shape, &mut ShapeVisitor::new(&mut model))?;
    Ok(Some(model))
}
