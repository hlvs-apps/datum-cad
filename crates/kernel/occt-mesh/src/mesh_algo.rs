// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The meshing of one face (ModelingAlgorithms/TKMesh/BRepMesh): BRepMesh_BaseMeshAlgo, BRepMesh_ConstrainedBaseMeshAlgo,
//! BRepMesh_DelaunayBaseMeshAlgo, BRepMesh_CustomBaseMeshAlgo, BRepMesh_CustomDelaunayBaseMeshAlgo,
//! BRepMesh_NodeInsertionMeshAlgo, BRepMesh_DelaunayNodeInsertionMeshAlgo, BRepMesh_DelaunayDeflectionControlMeshAlgo,
//! and the factories BRepMesh_MeshAlgoFactory and BRepMesh_DelabellaMeshAlgoFactory that choose among them.
//!
//! OCCT makes each algorithm from templates that derive from each other. Here [`MeshAlgo`] says which parts one has.

use crate::cells::CellHasher;
use crate::classifier::Classifier;
use crate::cslib::norm_estim;
use crate::data::{
    EdgeData, FaceData, MeshAlgoType, Parameters, PCurveData, Triangulation, STATUS_FAILURE, STATUS_OPEN_WIRE,
    STATUS_SELF_INTERSECTING_WIRE, WireData,
};
use crate::delabella;
use crate::delaun::Delaun;
use crate::ds::{DataStructureOfDelaun, MeshEdge};
use crate::error::{Error, Result};
use crate::geom_tool::{cells_count, square_deflection_of_segment};
use crate::mesh_tool::erase_free_links;
use crate::range_splitter::{RangeSplitter, SplitterKind};
use crate::shape_tool::add_in_face;
use crate::vertex_tool::{DegreeOfFreedom, MeshVertex};
use occt_geom::SurfaceType;
use occt_gp::{gp, precision, Pnt, Pnt2d, Vec2d, Vec3, XY};
use occt_topo::brep::tool as bt;
use occt_topo::top_abs::{Orientation, ShapeEnum, State};
use occt_topo::top_exp::Explorer;
use occt_topo::topods::Vertex;
use std::collections::HashSet;
use std::hash::BuildHasherDefault;

/// The nodes that a face found for the points of one of its pcurves: BRepMeshData_PCurve::GetIndex.
#[derive(Clone, Debug)]
pub struct PCurveNodes {
    pub edge_idx: usize,
    pub pcurve_idx: usize,
    pub nodes: Vec<usize>,
}

/// What the meshing of a face gives, to be stored when its turn has come. Faces of one shape that is placed several times
/// share their triangulation: stored while others are meshed, it would be the one of whichever face ended last.
pub struct Meshed {
    pcurve_nodes: Vec<PCurveNodes>,
    triangulation: Option<Triangulation>,
}

impl Meshed {
    /// Puts the triangulation on the face, and the nodes of the pcurves into the edges. In the order of the faces.
    pub fn store(self, face: &mut FaceData, edges: &mut [EdgeData]) {
        PCurveNodes::store(self.on_face(face), edges);
    }

    /// Puts the triangulation on the face. Gives the nodes that belong into the edges.
    pub fn on_face(self, face: &mut FaceData) -> Vec<PCurveNodes> {
        if let Some(t) = self.triangulation {
            if add_in_face(&face.face, t).is_err() && !crate::as_occt() {
                face.set_status(STATUS_FAILURE);
            }
        }
        self.pcurve_nodes
    }
}

impl PCurveNodes {
    /// Puts the nodes into the pcurves they were found for. (A face can be meshed while others that share its edges are,
    /// so it does not do that itself.)
    pub fn store(found: Vec<PCurveNodes>, edges: &mut [EdgeData]) {
        for f in found {
            edges[f.edge_idx].pcurves[f.pcurve_idx].indices = f.nodes;
        }
    }
}

/// An IMeshTools_MeshAlgo.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct MeshAlgo {
    /// The range splitter of BRepMesh_NodeInsertionMeshAlgo: without one there are only the nodes on the edges.
    pub splitter: Option<SplitterKind>,
    /// BRepMesh_DelaunayDeflectionControlMeshAlgo: splits triangles too far from the surface.
    pub is_deflection_control: bool,
    /// The first triangles: false for BRepMesh_DelaunayBaseMeshAlgo, true for BRepMesh_DelabellaBaseMeshAlgo.
    pub is_delabella: bool,
    /// SetPreProcessSurfaceNodes: the nodes inside go into the first triangles, not into the finished mesh.
    pub is_pre_process_surface_nodes: bool,
}

/// BRepMesh_MeshAlgoFactory::GetAlgo
fn watson_algo(surface_type: SurfaceType, params: &Parameters) -> MeshAlgo {
    let is_all = params.enable_control_surface_deflection_all_surfaces;
    let has_nodes = is_all || params.internal_vertices_mode;
    let (splitter, is_deflection_control) = match surface_type {
        SurfaceType::Plane => (has_nodes.then_some(SplitterKind::Default), is_all),
        SurfaceType::Sphere => (Some(SplitterKind::Sphere), is_all),
        SurfaceType::Cylinder => (has_nodes.then_some(SplitterKind::Cylinder), is_all),
        SurfaceType::Cone => (Some(SplitterKind::Cone), is_all),
        SurfaceType::Torus => (Some(SplitterKind::Torus), is_all),
        SurfaceType::SurfaceOfRevolution => (Some(SplitterKind::BoundaryParams), true),
        SurfaceType::SurfaceOfExtrusion => (Some(SplitterKind::Extrusion), true),
        SurfaceType::BezierSurface | SurfaceType::BSplineSurface => (Some(SplitterKind::Nurbs), true),
        SurfaceType::OffsetSurface | SurfaceType::OtherSurface => (Some(SplitterKind::Undefined), true),
    };
    MeshAlgo { splitter, is_deflection_control, is_delabella: false, is_pre_process_surface_nodes: false }
}

/// BRepMesh_DelabellaMeshAlgoFactory::GetAlgo
fn delabella_algo(surface_type: SurfaceType, params: &Parameters) -> MeshAlgo {
    let nodes = |kind| MeshAlgo {
        splitter: Some(kind),
        is_deflection_control: false,
        is_delabella: true,
        is_pre_process_surface_nodes: true,
    };
    let of_edges = |kind| params.internal_vertices_mode.then_some(kind);
    match surface_type {
        SurfaceType::Plane => {
            MeshAlgo { splitter: of_edges(SplitterKind::Default), is_pre_process_surface_nodes: false, ..nodes(SplitterKind::Default) }
        }
        SurfaceType::Cylinder => MeshAlgo {
            splitter: of_edges(SplitterKind::Cylinder),
            is_delabella: false,
            is_pre_process_surface_nodes: false,
            ..nodes(SplitterKind::Cylinder)
        },
        SurfaceType::Sphere => nodes(SplitterKind::Sphere),
        SurfaceType::Cone => nodes(SplitterKind::Cone),
        SurfaceType::Torus => nodes(SplitterKind::Torus),
        SurfaceType::SurfaceOfRevolution => MeshAlgo { is_deflection_control: true, ..nodes(SplitterKind::BoundaryParams) },
        // Other than OCCT (DEPARTURES.md): what a surface without poles needs, as watson_algo has it. OCCT asks such a
        // surface for the number of its poles, that raises, and the face stays without triangles.
        SurfaceType::SurfaceOfExtrusion | SurfaceType::OffsetSurface | SurfaceType::OtherSurface if !crate::as_occt() => {
            MeshAlgo { splitter: watson_algo(surface_type, params).splitter, is_deflection_control: true, ..nodes(SplitterKind::Nurbs) }
        }
        _ => MeshAlgo { is_deflection_control: true, ..nodes(SplitterKind::Nurbs) },
    }
}

impl MeshAlgo {
    /// GetAlgo of the factory for `params.mesh_algo`: the algorithm for the faces on that kind of surface.
    pub fn get_algo(surface_type: SurfaceType, params: &Parameters) -> MeshAlgo {
        match params.mesh_algo {
            MeshAlgoType::Default | MeshAlgoType::Watson => watson_algo(surface_type, params),
            MeshAlgoType::Delabella => delabella_algo(surface_type, params),
        }
    }
    fn mesher<'a>(&self, face_idx: usize, edges: &'a [EdgeData], params: &'a Parameters) -> Mesher<'a> {
        Mesher {
            algo: *self,
            params,
            edges,
            face_idx,
            structure: DataStructureOfDelaun::new(100),
            nodes_map: Vec::with_capacity(256),
            pre_bound: Vec::with_capacity(256),
            splitter: None,
            classifier: Classifier::new(),
            pcurve_nodes: Vec::new(),
            triangulation: None,
        }
    }
    /// Perform: meshes the face, puts the triangulation on it, and gives the nodes on its edges.
    ///
    /// A face whose meshing failed halfway has no triangulation. Other than in OCCT (DEPARTURES.md) its status says so.
    pub fn perform(&self, face: &mut FaceData, face_idx: usize, edges: &[EdgeData], params: &Parameters) -> Meshed {
        let mut m = self.mesher(face_idx, edges, params);
        match m.perform(face) {
            Err(Error::NotImplemented(_)) => face.set_status(STATUS_FAILURE),
            Err(_) if !crate::as_occt() => face.set_status(STATUS_FAILURE),
            _ => {}
        }
        Meshed { pcurve_nodes: m.pcurve_nodes, triangulation: m.triangulation }
    }
}

/// collectWirePoints: without the last point of each pcurve, which is the first of the next one.
pub(crate) fn wire_points(wire: &WireData, face_idx: usize, edges: &[EdgeData]) -> Vec<Pnt2d> {
    let mut points = Vec::new();
    for &(e, orientation) in &wire.edges {
        let Some(p) = edges[e].find_pcurve_index(face_idx, orientation) else { continue };
        let side = &edges[e].pcurves[p];
        let nb = side.points.len();
        if side.is_forward() {
            points.extend_from_slice(&side.points[..nb.saturating_sub(1)]);
        } else {
            points.extend(side.points.iter().skip(1).rev());
        }
    }
    points
}

/// Whether the triangles of a face fill its outline: their sides cancel each other out but for those on the outline, each as
/// often and in the direction that it runs. True where that cannot be told. Nothing is put on the face.
pub(crate) fn is_outline_filled(face: &FaceData, face_idx: usize, edges: &[EdgeData], params: &Parameters) -> bool {
    let Some(surface) = face.surface.as_ref() else { return true };
    let mut face = face.clone();
    let mut m = MeshAlgo::get_algo(surface.get_type(), params).mesher(face_idx, edges, params);
    if !m.start(&mut face).unwrap_or(false) {
        return true;
    }
    if m.generate_mesh(&mut face).is_err() || m.structure.elements_of_domain().is_empty() {
        return false;
    }
    let mut sides: Vec<(usize, usize, i32)> = Vec::new();
    let mut add = |a: usize, b: usize, nb: i32| {
        if a != b {
            sides.push(if a < b { (a, b, nb) } else { (b, a, -nb) });
        }
    };
    for t in m.structure.elements_of_domain().iter() {
        let [a, b, c] = m.structure.element_nodes(m.structure.get_element(t));
        [(a, b), (b, c), (c, a)].into_iter().for_each(|(a, b)| add(a, b, 1));
    }
    for &(e, orientation) in face.wires.iter().filter(|w| !w.is_set(STATUS_SELF_INTERSECTING_WIRE)).flat_map(|w| &w.edges) {
        let Some(side) = edges[e].find_pcurve_index(face_idx, orientation) else { continue };
        let nb = match m.fix_seam_edge_orientation(&edges[e], side) {
            Orientation::Forward => -1,
            Orientation::Reversed => 1,
            _ => continue,
        };
        m.register_side(e, side).windows(2).for_each(|w| add(w[0], w[1], nb));
    }
    sides.sort_unstable_by_key(|&(a, b, _)| (a, b));
    sides.chunk_by(|x, y| (x.0, x.1) == (y.0, y.1)).all(|same| same.iter().map(|s| s.2).sum::<i32>() == 0)
}

/// The state of a BRepMesh_BaseMeshAlgo and those that derive from it.
struct Mesher<'a> {
    algo: MeshAlgo,
    params: &'a Parameters,
    edges: &'a [EdgeData],
    face_idx: usize,
    structure: DataStructureOfDelaun,
    /// The points of the nodes in space.
    nodes_map: Vec<Pnt>,
    /// myUsedNodes of nodes on edges and of fixed ones: these keep their numbers.
    pre_bound: Vec<usize>,
    splitter: Option<RangeSplitter>,
    classifier: Classifier,
    pcurve_nodes: Vec<PCurveNodes>,
    triangulation: Option<Triangulation>,
}

impl Mesher<'_> {
    /// The nodes and links before there are triangles. False where the wires have no range.
    fn start(&mut self, face: &mut FaceData) -> Result<bool> {
        if let Some(kind) = self.algo.splitter {
            self.splitter = Some(RangeSplitter::new(kind, face, self.params)?);
        }
        self.init_data_structure(face)
    }
    fn perform(&mut self, face: &mut FaceData) -> Result<()> {
        if !self.start(face)? {
            return Ok(());
        }
        self.generate_mesh(face)?;
        self.commit_surface_triangulation(face)
    }

    // ---- nodes

    /// registerNode: the number of the node at that place.
    fn register_node(&mut self, p: Pnt, uv: &Pnt2d, movability: DegreeOfFreedom) -> usize {
        // addNodeToStructure
        let at = self.splitter.as_ref().map_or(*uv, |s| s.scale(uv, true));
        let node = self.structure.add_node(MeshVertex::new(at.xy(), self.nodes_map.len() as i32, movability), false);
        if node > self.nodes_map.len() {
            self.nodes_map.push(p);
            if movability != DegreeOfFreedom::Free {
                self.pre_bound.push(node);
            }
        }
        node
    }
    /// BRepMesh_NodeInsertionMeshAlgo::initDataStructure, before that of the base algorithm: false where the wires have no
    /// range.
    fn init_splitter(&mut self, face: &mut FaceData) -> Result<bool> {
        let Some(splitter) = self.splitter.as_mut() else { return Ok(true) };
        let mut wires: Vec<Vec<Pnt2d>> = Vec::with_capacity(face.wires.len());
        for (i, wire) in face.wires.iter().enumerate() {
            if wire.is_set(STATUS_SELF_INTERSECTING_WIRE) || (wire.is_set(STATUS_OPEN_WIRE) && i != 0) {
                continue;
            }
            // Other than OCCT (DEPARTURES.md): edges inside of a face are no border. OCCT takes two that meet for a hole or
            // an outline without area, and then all of the face lies outside.
            if i != 0 && wire.edges.iter().all(|&(_, o)| o == Orientation::Internal) && !crate::as_occt() {
                continue;
            }
            let points = wire_points(wire, self.face_idx, self.edges);
            points.iter().for_each(|p| splitter.add_point(p));
            wires.push(points);
        }
        // Other than OCCT (DEPARTURES.md): an outline that goes beyond the bounds of the surface says where the face is, and the
        // surface goes on there. OCCT cuts the range off at the bounds, and the rest of the face gets no nodes.
        if !crate::as_occt() && splitter.is_beyond_bounds() {
            splitter.is_extended = is_on_continuation(splitter, face, self.face_idx, self.edges);
        }
        splitter.adjust_range()?;
        if !splitter.is_valid {
            face.set_status(STATUS_FAILURE);
            return Ok(false);
        }
        let ((delta_u, delta_v), (tol_u, tol_v)) = (splitter.delta, splitter.tolerance);
        let data = self.structure.data_mut();
        data.set_cell_size_xy(14.0 * tol_u / delta_u, 14.0 * tol_v / delta_v);
        data.set_tolerance_xy(tol_u / delta_u, tol_v / delta_v);
        for points in wires.iter().filter(|w| !w.is_empty()) {
            self.classifier.register_wire(points, splitter.tolerance, splitter.range_u, splitter.range_v)?;
        }
        if self.params.internal_vertices_mode {
            // insertInternalVertices
            for v in Explorer::new(&face.face, ShapeEnum::Vertex, ShapeEnum::Edge) {
                let v = Vertex::from_shape_unchecked(v);
                if v.orientation() != Orientation::Internal {
                    continue;
                }
                let Ok(uv) = bt::parameters(&v, &face.face) else { continue };
                if self.classifier.perform(&uv) == State::In {
                    self.register_node(bt::pnt(&v), &uv, DegreeOfFreedom::Fixed);
                }
            }
        }
        Ok(true)
    }
    /// initDataStructure
    fn init_data_structure(&mut self, face: &mut FaceData) -> Result<bool> {
        if !self.init_splitter(face)? {
            return Ok(false);
        }
        self.add_wires(face);
        if self.algo.is_pre_process_surface_nodes {
            for uv in self.generate_surface_nodes(face)? {
                self.register_surface_node(&uv)?;
            }
        }
        Ok(true)
    }
    /// BRepMesh_BaseMeshAlgo::initDataStructure: the points of the wires and the links between them.
    fn add_wires(&mut self, face: &FaceData) {
        for (w, wire) in face.wires.iter().enumerate() {
            if wire.is_set(STATUS_SELF_INTERSECTING_WIRE) {
                continue;
            }
            for &(e, orientation) in &wire.edges {
                let edge = &self.edges[e];
                let Some(used) = edge.find_pcurve_index(self.face_idx, orientation) else { continue };
                let link_orientation = self.fix_seam_edge_orientation(edge, used);
                let nodes = self.register_side(e, used);
                for pair in nodes.windows(2).filter(|p| p[0] != p[1]) {
                    let links_nb = self.structure.nb_links();
                    let link = self.add_link_to_mesh(pair[0], pair[1], link_orientation);
                    if w != 0 && link <= links_nb {
                        // No holes around a wire without area.
                        self.structure.get_link_mut(link).set_movability(DegreeOfFreedom::Fixed);
                    }
                }
                self.pcurve_nodes.push(PCurveNodes { edge_idx: e, pcurve_idx: used, nodes });
                // The other pcurves of the edge get their nodes too, but only this one is a border of the mesh.
                for other in edge.pcurves_on(self.face_idx).filter(|&p| p != used) {
                    let nodes = self.register_side(e, other);
                    self.pcurve_nodes.push(PCurveNodes { edge_idx: e, pcurve_idx: other, nodes });
                }
            }
        }
    }
    /// The nodes at the points of a pcurve.
    fn register_side(&mut self, edge_idx: usize, pcurve_idx: usize) -> Vec<usize> {
        let edge = &self.edges[edge_idx];
        let points = edge.curve.points.iter().zip(&edge.pcurves[pcurve_idx].points);
        points.map(|(p, uv)| self.register_node(*p, uv, DegreeOfFreedom::Frontier)).collect()
    }
    /// addLinkToMesh
    fn add_link_to_mesh(&mut self, first: usize, last: usize, orientation: Orientation) -> usize {
        let link = match orientation {
            Orientation::Reversed => MeshEdge::new(last, first, DegreeOfFreedom::Frontier),
            Orientation::Internal => MeshEdge::new(first, last, DegreeOfFreedom::Fixed),
            _ => MeshEdge::new(first, last, DegreeOfFreedom::Frontier),
        };
        self.structure.add_link(link).unsigned_abs() as usize
    }
    /// fixSeamEdgeOrientation: a seam whose two sides lie together is an edge inside of the face.
    fn fix_seam_edge_orientation(&self, edge: &EdgeData, used: usize) -> Orientation {
        let side = &edge.pcurves[used];
        let ends = |p: &PCurveData| Some((*p.points.first()?, *p.points.last()?));
        for other in edge.pcurves_on(self.face_idx).filter(|&p| p != used) {
            let (Some((a1, a2)), Some((b1, b2))) = (ends(side), ends(&edge.pcurves[other])) else { continue };
            let near = |a: Pnt2d| a.square_distance(&b1).min(a.square_distance(&b2)) < precision::square_confusion();
            if near(a1) && near(a2) {
                return Orientation::Internal;
            }
        }
        side.orientation
    }
    fn generate_surface_nodes(&mut self, face: &FaceData) -> Result<Vec<Pnt2d>> {
        match self.splitter.as_mut() {
            Some(s) => s.generate_surface_nodes(face, self.face_idx, self.edges, self.params),
            None => Ok(Vec::new()),
        }
    }
    /// A node inside of the face, if the place is inside.
    fn register_surface_node(&mut self, uv: &Pnt2d) -> Result<Option<usize>> {
        let Some(splitter) = self.splitter.as_ref() else { return Ok(None) };
        if self.classifier.perform(uv) != State::In {
            return Ok(None);
        }
        let p = splitter.point(uv)?;
        Ok(Some(self.register_node(p, uv, DegreeOfFreedom::Free)))
    }

    // ---- the mesh

    /// getCellsCount
    fn cells_count(&self, face: &FaceData, vertices_nb: usize) -> Result<(i32, i32)> {
        match &self.splitter {
            Some(s) => cells_count(&s.surface, vertices_nb, face.deflection, s.range_u, s.range_v, s.delta),
            None => Ok((-1, -1)),
        }
    }
    /// generateMesh, of BRepMesh_DelaunayBaseMeshAlgo or BRepMesh_CustomBaseMeshAlgo
    fn generate_mesh(&mut self, face: &mut FaceData) -> Result<()> {
        let mut mesher = if self.algo.is_delabella {
            let nodes_nb = self.structure.nb_nodes();
            delabella::build_base_triangulation(&mut self.structure)?;
            let new_nodes_nb = self.structure.nb_nodes();
            let (u, v) = self.cells_count(face, new_nodes_nb)?;
            let mut mesher = Delaun::from_mesh(std::mem::replace(&mut self.structure, DataStructureOfDelaun::new(0)), u, v, false)?;
            let has_aux = new_nodes_nb > nodes_nb;
            if has_aux {
                mesher.set_aux_vertices((nodes_nb + 1..=new_nodes_nb).collect());
            }
            mesher.process_constraints()?;
            if has_aux {
                mesher.remove_aux_elements();
            }
            erase_free_links(&mut mesher.mesh_data);
            // BRepMesh_CustomDelaunayBaseMeshAlgo::postProcessMesh, which is no base of the plain algorithm.
            if self.splitter.is_some() {
                let (u, v) = self.cells_count(face, mesher.mesh_data.nb_nodes())?;
                mesher.init_circles_tool(u, v)?;
            }
            mesher
        } else {
            let mut vertices: Vec<usize> = (1..=self.nodes_map.len()).collect();
            let (u, v) = self.cells_count(face, vertices.len())?;
            let structure = std::mem::replace(&mut self.structure, DataStructureOfDelaun::new(0));
            let mut mesher = Delaun::with_ds(structure, &mut vertices, u, v)?;
            erase_free_links(&mut mesher.mesh_data);
            mesher
        };
        self.post_process_mesh(face, &mut mesher)?;
        self.structure = mesher.mesh_data;
        Ok(())
    }
    /// postProcessMesh
    fn post_process_mesh(&mut self, face: &mut FaceData, mesher: &mut Delaun) -> Result<()> {
        if self.splitter.is_none() {
            return Ok(());
        }
        if !self.algo.is_pre_process_surface_nodes {
            let nodes = self.generate_surface_nodes(face)?;
            self.insert_nodes(&nodes, mesher)?;
        }
        if self.algo.is_deflection_control
            && self.params.control_surface_deflection
            && !mesher.mesh_data.elements_of_domain().is_empty()
        {
            self.optimize_mesh(face, mesher)?;
        }
        self.insert_nodes(&face.extra_nodes, mesher)?;
        Ok(())
    }
    /// insertNodes: those that lie in the face. False where there are none.
    fn insert_nodes(&mut self, nodes: &[Pnt2d], mesher: &mut Delaun) -> Result<bool> {
        if nodes.is_empty() {
            return Ok(false);
        }
        let mut indices = Vec::with_capacity(nodes.len());
        std::mem::swap(&mut self.structure, &mut mesher.mesh_data);
        let registered = nodes.iter().try_for_each(|uv| -> Result<()> {
            indices.extend(self.register_surface_node(uv)?);
            Ok(())
        });
        std::mem::swap(&mut self.structure, &mut mesher.mesh_data);
        registered?;
        mesher.add_vertices(&mut indices)?;
        Ok(!indices.is_empty())
    }

    // ---- BRepMesh_DelaunayDeflectionControlMeshAlgo

    /// optimizeMesh: nodes in triangles and on links that lie too far from the surface, until none is needed.
    fn optimize_mesh(&mut self, face: &mut FaceData, mesher: &mut Delaun) -> Result<()> {
        const ITERATIONS_NB: usize = 11;
        let sq_deflection = face.deflection * face.deflection;
        let mut c = DeflectionControl {
            sq_deflection,
            is_angle_checked: true,
            sq_min_size: self.params.min_size * self.params.min_size,
            max_sq_deflection: -1.0,
            is_all_degenerated: false,
            couples: HashSet::default(),
            control_nodes: Vec::new(),
        };
        // Other than OCCT (DEPARTURES.md), which stops after its iterations: on a long strip one node in the middle moves
        // the triangles beside it, those get a node, and so on to the ends of the strip. Triangles and links that are still
        // farther off than twice the deflection get nodes for as long as the face has no more than twice the nodes. (A
        // crease would need far more. Nearer ones are left as they are: a wall that winds round many times would get twice
        // the triangles for the last quarter of the deflection.)
        let limit = if crate::as_occt() { ITERATIONS_NB } else { 100 };
        let mut most_nodes = 0;
        for iteration in 0..limit {
            c.max_sq_deflection = -1.0;
            c.is_all_degenerated = true;
            c.control_nodes.clear();
            if iteration == ITERATIONS_NB {
                c.sq_deflection = 4.0 * sq_deflection;
                c.is_angle_checked = false;
                most_nodes = 2 * mesher.mesh_data.nb_nodes();
            }
            let triangles: Vec<usize> = mesher.mesh_data.elements_of_domain().iter().collect();
            if triangles.is_empty() {
                break;
            }
            for t in triangles {
                self.split_triangle_geometry(mesher, t, &mut c)?;
            }
            if iteration >= ITERATIONS_NB && mesher.mesh_data.nb_nodes() + c.control_nodes.len() > most_nodes {
                break;
            }
            let is_inserted = self.insert_nodes(&c.control_nodes, mesher)?;
            if !is_inserted || c.is_all_degenerated {
                break;
            }
        }
        if c.max_sq_deflection >= 0.0 {
            face.deflection = c.max_sq_deflection.sqrt();
        }
        Ok(())
    }
    /// splitTriangleGeometry: a node in the triangle, if that is too far from the surface, and on its links.
    fn split_triangle_geometry(&self, mesher: &mut Delaun, triangle: usize, c: &mut DeflectionControl) -> Result<()> {
        let Some(splitter) = self.splitter.as_ref() else { return Ok(()) };
        let element = *mesher.mesh_data.get_element(triangle);
        if element.movability == DegreeOfFreedom::Deleted {
            return Ok(());
        }
        // getTriangleInfo
        let nodes = mesher.mesh_data.element_nodes(&element);
        let vertices = nodes.map(|n| *mesher.mesh_data.get_node(n));
        let p2 = vertices.map(|v| splitter.scale(&Pnt2d::from_xy(*v.coord()), false).xy());
        let p3 = vertices.map(|v| self.nodes_map[v.location_3d() as usize]);

        // computeTriangleGeometry
        let links: [Vec3; 3] = std::array::from_fn(|i| Vec3::from_points(&p3[i], &p3[(i + 1) % 3]));
        if links.iter().any(|l| l.square_magnitude() < 1.0e-12) {
            return Ok(());
        }
        let link2d = |i: usize| Vec2d::from_xy(p2[i + 1].subtracted(p2[i]));
        if link2d(0).crossed(&link2d(1)).abs() <= 1.0e-9 {
            return Ok(());
        }
        let normal = links[0].crossed(&links[1]);
        if normal.square_magnitude() <= gp::resolution() {
            return Ok(());
        }
        let normal = normal.normalized()?;
        c.is_all_degenerated = false;

        let center = p2[0].added(p2[1]).added(p2[2]).divided(3.0);
        let p = splitter.point(&Pnt2d::from_xy(center))?;
        let deviation = normal.dot(&Vec3::from_points(&p3[0], &p)).abs();
        self.use_point(mesher, splitter, &center, &p, deviation * deviation, c);

        // splitLinks
        let edges = element.edges();
        for i in 0..3 {
            if mesher.mesh_data.get_link(edges[i]).movability() == DegreeOfFreedom::Frontier {
                continue;
            }
            let j = (i + 1) % 3;
            let (first, last) = (nodes[i].min(nodes[j]) as u64, nodes[i].max(nodes[j]) as u64);
            if !c.couples.insert((first << 32) | last) {
                continue;
            }
            let mid = p2[i].added(p2[j]).divided(2.0);
            let p = splitter.point(&Pnt2d::from_xy(mid))?;
            let sq_deviation = square_deflection_of_segment(&p3[i], &p3[j], &p);
            if self.use_point(mesher, splitter, &mid, &p, sq_deviation, c) {
                continue;
            }
            // rejectSplitLinksForMinSize
            if p3[i].square_distance(&p) < c.sq_min_size || p3[j].square_distance(&p) < c.sq_min_size {
                continue;
            }
            if c.is_angle_checked && self.is_turned(splitter, &p2[i], &p2[j]) {
                c.control_nodes.push(Pnt2d::from_xy(mid));
            }
        }
        Ok(())
    }
    /// checkLinkEndsForAngularDeviation: true where the normals at the ends of a link differ too much.
    fn is_turned(&self, splitter: &RangeSplitter, uv1: &XY, uv2: &XY) -> bool {
        let Some(surface) = splitter.surface.geom_surface() else { return false };
        let normal = |uv: &XY| match norm_estim(surface, &Pnt2d::from_xy(*uv), precision::confusion()) {
            (0, n) => n,
            _ => None,
        };
        let Some(n1) = normal(uv1) else { return false };
        normal(uv2).is_some_and(|n2| n1.angle(&n2) > self.params.angle_interior)
    }
    /// usePoint: takes the point as a node, unless it is near enough or too close to a node.
    fn use_point(
        &self,
        mesher: &mut Delaun,
        splitter: &RangeSplitter,
        uv: &XY,
        p: &Pnt,
        sq_deviation: f64,
        c: &mut DeflectionControl,
    ) -> bool {
        // checkDeflectionOfPointAndUpdateCache
        if sq_deviation > c.max_sq_deflection {
            c.max_sq_deflection = sq_deviation;
        }
        if sq_deviation < c.sq_deflection || self.reject_by_min_size(mesher, splitter, uv, p, c.sq_min_size) {
            return false;
        }
        c.control_nodes.push(Pnt2d::from_xy(*uv));
        true
    }
    /// rejectByMinSize: whether one of the triangles around the place has a node near to the point.
    fn reject_by_min_size(&self, mesher: &mut Delaun, splitter: &RangeSplitter, uv: &XY, p: &Pnt, sq_min_size: f64) -> bool {
        let at = splitter.scale(&Pnt2d::from_xy(*uv), true).xy();
        let ds = &mesher.mesh_data;
        mesher.circles.select(&at).iter().any(|&t| {
            let nodes = ds.element_nodes(ds.get_element(t));
            nodes.iter().any(|&n| p.square_distance(&self.nodes_map[ds.get_node(n).location_3d() as usize]) < sq_min_size)
        })
    }

    // ---- the result

    /// commitSurfaceTriangulation
    fn commit_surface_triangulation(&mut self, face: &mut FaceData) -> Result<()> {
        if self.structure.elements_of_domain().is_empty() {
            face.set_status(STATUS_FAILURE);
            return Ok(());
        }
        // collectTriangles: nodes inside of the face get their numbers as triangles use them.
        let mut used = vec![0; self.structure.nb_nodes() + 1];
        self.pre_bound.iter().for_each(|&n| used[n] = n);
        let mut nb = self.pre_bound.len();
        let mut triangles = Vec::with_capacity(self.structure.elements_of_domain().len());
        for t in self.structure.elements_of_domain().iter() {
            triangles.push(self.structure.element_nodes(self.structure.get_element(t)).map(|n| {
                if used[n] == 0 {
                    nb += 1;
                    used[n] = nb;
                }
                used[n]
            }));
        }
        // collectNodes
        let mut t = Triangulation::new(nb, 0, true, false);
        t.triangles = triangles;
        for n in 1..=self.nodes_map.len() {
            if used[n] == 0 {
                continue;
            }
            let vertex = self.structure.get_node(n);
            let uv = Pnt2d::from_xy(*vertex.coord());
            let to = used[n] - 1;
            if to >= nb {
                return Err(Error::OutOfRange("Poly_Triangulation::SetNode"));
            }
            t.nodes[to] = self.nodes_map[vertex.location_3d() as usize];
            t.uv_nodes[to] = self.splitter.as_ref().map_or(uv, |s| s.scale(&uv, false));
        }
        // (BRepLib::UpdateDeflection measures it once the polygons are there.)
        self.triangulation = Some(t);
        Ok(())
    }
}

/// Whether the points of the edges of a face lie on its surface where that is asked for them, beyond its bounds too. They do
/// not where a curve in the parameters is damaged. A ball ends at its poles.
fn is_on_continuation(splitter: &RangeSplitter, face: &FaceData, face_idx: usize, edges: &[EdgeData]) -> bool {
    if splitter.kind == SplitterKind::Sphere {
        return false;
    }
    for &(e, _) in face.wires.iter().flat_map(|w| &w.edges) {
        let edge = &edges[e];
        let tolerance = 2.0 * splitter.face_tolerance.max(splitter.face_deflection).max(bt::tolerance_edge(&edge.edge));
        for side in edge.pcurves_on(face_idx) {
            let mut points = edge.curve.points.iter().zip(&edge.pcurves[side].points);
            if !points.all(|(p, uv)| splitter.point(uv).is_ok_and(|q| q.distance(p) <= tolerance)) {
                return false;
            }
        }
    }
    true
}

/// What BRepMesh_DelaunayDeflectionControlMeshAlgo remembers.
struct DeflectionControl {
    /// What is farther off gets a node.
    sq_deflection: f64,
    /// Whether the normals at the ends of a link may ask for one too.
    is_angle_checked: bool,
    sq_min_size: f64,
    max_sq_deflection: f64,
    is_all_degenerated: bool,
    /// The links that have been looked at, by their nodes.
    couples: HashSet<u64, BuildHasherDefault<CellHasher>>,
    control_nodes: Vec<Pnt2d>,
}
