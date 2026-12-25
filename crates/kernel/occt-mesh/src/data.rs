// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! IMeshData, BRepMeshData, IMeshTools_Parameters (ModelingAlgorithms/TKMesh): the discrete model of a shape, which the
//! steps of meshing hand on.
//!
//! OCCT's model is made of handles that point at each other. Here the model holds its faces and edges in two rows, and
//! wires and pcurves name them by their places there, which count from 0 as OCCT's do.

use occt_brepadaptor::BRepAdaptorSurface;
use occt_geom::SurfaceType;
use occt_gp::{precision, Pnt, Pnt2d};
use occt_topo::brep::tool as bt;
pub use occt_topo::poly::{Polygon3D, PolygonOnTriangulation, Triangulation};
use occt_topo::top_abs::Orientation;
use occt_topo::topods::{Edge, Face, Shape, Wire};
use std::collections::HashMap;
use std::sync::Mutex;

/// `IMeshData_Status` bitmask flags.
pub const STATUS_NO_ERROR: i32 = 0x0;
pub const STATUS_OPEN_WIRE: i32 = 0x1;
pub const STATUS_SELF_INTERSECTING_WIRE: i32 = 0x2;
pub const STATUS_FAILURE: i32 = 0x4;
pub const STATUS_RE_MESH: i32 = 0x8;
pub const STATUS_UNORIENTED_WIRE: i32 = 0x10;
pub const STATUS_TOO_FEW_POINTS: i32 = 0x20;
pub const STATUS_OUTDATED: i32 = 0x40;
pub const STATUS_REUSED: i32 = 0x80;
pub const STATUS_USER_BREAK: i32 = 0x100;

/// `IMeshTools_MeshAlgoType`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum MeshAlgoType {
    #[default]
    Default = -1,
    Watson = 0,
    Delabella = 1,
}

/// `IMeshTools_Parameters`.
#[derive(Clone, Debug)]
pub struct Parameters {
    pub mesh_algo: MeshAlgoType,
    pub angle: f64,
    pub deflection: f64,
    pub angle_interior: f64,
    pub deflection_interior: f64,
    pub min_size: f64,
    /// Mesh the faces at the same time. On by default, unlike in OCCT, as the result is the same either way;
    /// `occt_parallel::set_threads` sets how many threads are used.
    pub in_parallel: bool,
    pub relative: bool,
    pub internal_vertices_mode: bool,
    pub control_surface_deflection: bool,
    pub enable_control_surface_deflection_all_surfaces: bool,
    pub clean_model: bool,
    pub adjust_min_size: bool,
    pub force_face_deflection: bool,
    pub allow_quality_decrease: bool,
}

impl Default for Parameters {
    fn default() -> Self {
        Parameters {
            mesh_algo: MeshAlgoType::Default,
            angle: 0.5,
            deflection: 0.001,
            angle_interior: -1.0,
            deflection_interior: -1.0,
            min_size: -1.0,
            in_parallel: true,
            relative: false,
            internal_vertices_mode: true,
            control_surface_deflection: true,
            enable_control_surface_deflection_all_surfaces: false,
            clean_model: true,
            adjust_min_size: false,
            force_face_deflection: false,
            allow_quality_decrease: false,
        }
    }
}

impl Parameters {
    /// RelMinSize: the default of `min_size` as a part of the deflection.
    pub fn rel_min_size() -> f64 {
        0.1
    }
    /// BRepMesh_IncrementalMesh::initParameters: what was not given follows from what was.
    pub fn init(&mut self) {
        if self.deflection_interior < precision::confusion() {
            self.deflection_interior = self.deflection;
        }
        if self.min_size < precision::confusion() {
            self.min_size = (Self::rel_min_size() * self.deflection.min(self.deflection_interior)).max(precision::confusion());
        }
        if self.angle_interior < precision::angular() {
            self.angle_interior = 2.0 * self.angle;
        }
    }
}

/// The meshes of a shape beside it: what BRepMesh_IncrementalMesh put on its faces and edges.
#[derive(Clone, Debug, Default)]
pub struct MeshResult {
    pub status: i32,
    /// The faces of the model, each with its triangulation as it lies in the face: the face's location moves the nodes.
    pub faces: Vec<(Face, Option<Triangulation>)>,
    /// The polygons of an edge on a face, by their places in the model: two for a seam.
    pub face_edge_polygons: HashMap<(usize, usize), Vec<PolygonOnTriangulation>>,
    /// The same by the face.
    pub edge_polys_by_face: Vec<Vec<(Edge, Vec<PolygonOnTriangulation>)>>,
    pub free_edge_polys: Vec<(Edge, Polygon3D)>,
}

impl MeshResult {
    pub fn triangulation_of(&self, face_index: usize) -> Option<&Triangulation> {
        self.faces.get(face_index).and_then(|(_, t)| t.as_ref())
    }
    /// The triangulation of a face of the shape, moved to where that face is.
    pub fn triangulation_for_face(&self, face: &Face) -> Option<Triangulation> {
        let (_, t) = self.faces.iter().find(|(f, _)| f.is_partner(face))?;
        let mut t = t.clone()?;
        if !face.location().is_identity() {
            let trsf = face.location().transformation();
            t.nodes.iter_mut().for_each(|p| p.transform(trsf));
            t.cached_min_max = None;
        }
        Some(t)
    }
}

/// IMeshData_Curve / BRepMeshData_Curve: an edge in space.
#[derive(Clone, Debug, Default)]
pub struct CurveData {
    pub points: Vec<Pnt>,
    pub parameters: Vec<f64>,
}

impl CurveData {
    /// ParametersNb
    pub fn len(&self) -> usize {
        self.parameters.len()
    }
    pub fn is_empty(&self) -> bool {
        self.parameters.is_empty()
    }
    pub fn add_point(&mut self, p: Pnt, t: f64) {
        self.points.push(p);
        self.parameters.push(t);
    }
    pub fn insert_point(&mut self, index: usize, p: Pnt, t: f64) {
        self.points.insert(index, p);
        self.parameters.insert(index, t);
    }
    pub fn remove_point(&mut self, index: usize) {
        self.points.remove(index);
        self.parameters.remove(index);
    }
    /// Clear
    pub fn clear(&mut self, is_keep_end_points: bool) {
        clear(&mut self.points, is_keep_end_points);
        clear(&mut self.parameters, is_keep_end_points);
    }
}

fn clear<T>(v: &mut Vec<T>, is_keep_end_points: bool) {
    if !is_keep_end_points {
        v.clear();
    } else if v.len() > 2 {
        v.drain(1..v.len() - 1);
    }
}

/// IMeshData_PCurve / BRepMeshData_PCurve: an edge in the parameters of a face.
#[derive(Clone, Debug)]
pub struct PCurveData {
    /// The face, by its place in the model.
    pub face_idx: usize,
    pub orientation: Orientation,
    pub points: Vec<Pnt2d>,
    pub parameters: Vec<f64>,
    /// The nodes of the face's triangulation at the points, counted from 1.
    pub indices: Vec<usize>,
}

impl PCurveData {
    pub fn new(face_idx: usize, orientation: Orientation) -> Self {
        PCurveData { face_idx, orientation, points: Vec::new(), parameters: Vec::new(), indices: Vec::new() }
    }
    /// IsForward: all but a reversed one.
    pub fn is_forward(&self) -> bool {
        self.orientation != Orientation::Reversed
    }
    pub fn is_internal(&self) -> bool {
        self.orientation == Orientation::Internal
    }
    pub fn len(&self) -> usize {
        self.parameters.len()
    }
    pub fn is_empty(&self) -> bool {
        self.parameters.is_empty()
    }
    pub fn add_point(&mut self, p: Pnt2d, t: f64) {
        self.points.push(p);
        self.parameters.push(t);
        self.indices.push(0);
    }
    pub fn insert_point(&mut self, index: usize, p: Pnt2d, t: f64) {
        self.points.insert(index, p);
        self.parameters.insert(index, t);
        self.indices.insert(index, 0);
    }
    pub fn remove_point(&mut self, index: usize) {
        self.points.remove(index);
        self.parameters.remove(index);
        self.indices.remove(index);
    }
    /// Clear
    pub fn clear(&mut self, is_keep_end_points: bool) {
        clear(&mut self.points, is_keep_end_points);
        clear(&mut self.parameters, is_keep_end_points);
        clear(&mut self.indices, is_keep_end_points);
    }
}

/// IMeshData_Edge / BRepMeshData_Edge
#[derive(Clone, Debug)]
pub struct EdgeData {
    pub edge: Edge,
    pub status: i32,
    pub deflection: f64,
    pub ang_deflection: f64,
    pub same_param: bool,
    pub same_range: bool,
    pub degenerated: bool,
    pub curve: CurveData,
    pub pcurves: Vec<PCurveData>,
}

impl EdgeData {
    pub fn new(edge: Edge) -> Self {
        let (same_param, same_range, degenerated) =
            (bt::same_parameter(&edge), bt::same_range(&edge), bt::degenerated(&edge));
        EdgeData {
            edge,
            status: STATUS_NO_ERROR,
            deflection: f64::MAX,
            ang_deflection: f64::MAX,
            same_param,
            same_range,
            degenerated,
            curve: CurveData::default(),
            pcurves: Vec::new(),
        }
    }
    pub fn set_status(&mut self, s: i32) {
        self.status |= s;
    }
    pub fn is_set(&self, s: i32) -> bool {
        self.status & s != 0
    }
    /// IsFree: on no face.
    pub fn is_free(&self) -> bool {
        self.pcurves.is_empty()
    }
    /// AddPCurve: gives its place.
    pub fn add_pcurve(&mut self, face_idx: usize, orientation: Orientation) -> usize {
        self.pcurves.push(PCurveData::new(face_idx, orientation));
        self.pcurves.len() - 1
    }
    /// GetPCurves(Face): their places.
    pub fn pcurves_on(&self, face_idx: usize) -> impl Iterator<Item = usize> + '_ {
        self.pcurves.iter().enumerate().filter(move |(_, p)| p.face_idx == face_idx).map(|(i, _)| i)
    }
    /// GetPCurve(Face, Orientation): the first one on the face if it has that orientation, else the last one.
    pub fn find_pcurve_index(&self, face_idx: usize, orientation: Orientation) -> Option<usize> {
        let first = self.pcurves_on(face_idx).next()?;
        if self.pcurves[first].orientation == orientation {
            return Some(first);
        }
        self.pcurves_on(face_idx).last()
    }
    /// Clear
    pub fn clear(&mut self, is_keep_end_points: bool) {
        self.curve.clear(is_keep_end_points);
        for pc in &mut self.pcurves {
            pc.clear(is_keep_end_points);
        }
    }
}

/// IMeshData_Wire / BRepMeshData_Wire
#[derive(Clone, Debug)]
pub struct WireData {
    pub wire: Wire,
    pub status: i32,
    pub deflection: f64,
    /// The edges, by their places in the model, each with its orientation in the wire.
    pub edges: Vec<(usize, Orientation)>,
}

impl WireData {
    pub fn new(wire: Wire) -> Self {
        WireData { wire, status: STATUS_NO_ERROR, deflection: f64::MAX, edges: Vec::new() }
    }
    pub fn set_status(&mut self, s: i32) {
        self.status |= s;
    }
    pub fn is_set(&self, s: i32) -> bool {
        self.status & s != 0
    }
    /// AddEdge
    pub fn add_edge(&mut self, edge_idx: usize, orientation: Orientation) {
        self.edges.push((edge_idx, orientation));
    }
}

/// The surface of a face, for all threads. An adaptor remembers what it computed last, so each takes one of its own.
#[derive(Debug)]
pub struct FaceSurface {
    kind: SurfaceType,
    adaptor: Mutex<BRepAdaptorSurface>,
}

impl FaceSurface {
    pub fn new(adaptor: BRepAdaptorSurface) -> Self {
        FaceSurface { kind: adaptor.get_type(), adaptor: Mutex::new(adaptor) }
    }
    /// GetType
    pub fn get_type(&self) -> SurfaceType {
        self.kind
    }
    pub fn adaptor(&self) -> BRepAdaptorSurface {
        self.adaptor.lock().unwrap_or_else(|e| e.into_inner()).clone()
    }
}

impl Clone for FaceSurface {
    fn clone(&self) -> Self {
        FaceSurface { kind: self.kind, adaptor: Mutex::new(self.adaptor()) }
    }
}

/// IMeshData_Face / BRepMeshData_Face
#[derive(Clone, Debug)]
pub struct FaceData {
    pub face: Face,
    pub status: i32,
    pub deflection: f64,
    /// None where the face has a surface that cannot be adapted.
    pub surface: Option<FaceSurface>,
    pub wires: Vec<WireData>,
    /// Places in the parameters where the mesh is to have nodes in any case.
    pub extra_nodes: Vec<Pnt2d>,
}

impl FaceData {
    pub fn new(face: Face) -> Self {
        let surface = BRepAdaptorSurface::new(&face, false).ok().map(FaceSurface::new);
        FaceData { face, status: STATUS_NO_ERROR, deflection: f64::MAX, surface, wires: Vec::new(), extra_nodes: Vec::new() }
    }
    pub fn set_status(&mut self, s: i32) {
        self.status |= s;
    }
    pub fn is_set(&self, s: i32) -> bool {
        self.status & s != 0
    }
    /// AddWire: gives its place.
    pub fn add_wire(&mut self, wire: Wire) -> usize {
        self.wires.push(WireData::new(wire));
        self.wires.len() - 1
    }
}

/// IMeshData_Model / BRepMeshData_Model. Threads can read one model at the same time.
#[derive(Clone, Debug)]
pub struct ModelData {
    pub shape: Shape,
    pub max_size: f64,
    pub faces: Vec<FaceData>,
    pub edges: Vec<EdgeData>,
}

impl ModelData {
    pub fn new(shape: Shape) -> Self {
        ModelData { shape, max_size: 0.0, faces: Vec::new(), edges: Vec::new() }
    }
    /// AddFace: gives its place.
    pub fn add_face(&mut self, face: Face) -> usize {
        self.faces.push(FaceData::new(face));
        self.faces.len() - 1
    }
    /// AddEdge: gives its place.
    pub fn add_edge(&mut self, edge: Edge) -> usize {
        self.edges.push(EdgeData::new(edge));
        self.edges.len() - 1
    }
    /// The faces of the shape that the faces of the model stand for.
    pub(crate) fn topo_faces(&self) -> Vec<Face> {
        self.faces.iter().map(|f| f.face.clone()).collect()
    }
}
