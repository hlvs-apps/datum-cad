// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepMesh_DegreeOfFreedom, BRepMesh_Vertex, BRepMesh_VertexInspector, BRepMesh_VertexTool
//! (ModelingAlgorithms/TKMesh/BRepMesh): the nodes of a mesh in the plane, each place once.

use crate::cells::Cells;
use occt_gp::{precision, XY};
use std::collections::VecDeque;

/// BRepMesh_DegreeOfFreedom
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
#[repr(u8)]
pub enum DegreeOfFreedom {
    #[default]
    Free,
    InVolume,
    OnSurface,
    OnCurve,
    Fixed,
    Frontier,
    Deleted,
}

/// BRepMesh_Vertex: a place in the plane, and the number of its point in space.
#[derive(Clone, Copy, Debug, Default)]
pub struct MeshVertex {
    uv: XY,
    location_3d: i32,
    movability: DegreeOfFreedom,
}

impl MeshVertex {
    pub fn new(uv: XY, location_3d: i32, movability: DegreeOfFreedom) -> Self {
        MeshVertex { uv, location_3d, movability }
    }
    #[inline]
    pub fn coord(&self) -> &XY {
        &self.uv
    }
    #[inline]
    pub fn location_3d(&self) -> i32 {
        self.location_3d
    }
    #[inline]
    pub fn movability(&self) -> DegreeOfFreedom {
        self.movability
    }
    #[inline]
    pub fn set_movability(&mut self, m: DegreeOfFreedom) {
        self.movability = m;
    }
    /// IsEqual: never for a deleted one.
    pub fn is_equal(&self, other: &MeshVertex) -> bool {
        self.movability != DegreeOfFreedom::Deleted
            && other.movability != DegreeOfFreedom::Deleted
            && self.uv.is_equal(&other.uv, precision::p_confusion())
    }
}

/// BRepMesh_VertexTool, with the BRepMesh_VertexInspector that it asks. Nodes are counted from 1.
#[derive(Clone)]
pub struct VertexTool {
    cells: Cells,
    tolerance: [f64; 2],
    /// The inspector's: squares, the second one 0 where a distance is to be compared and not each coordinate.
    sq_tolerance: [f64; 2],
    vertices: Vec<MeshVertex>,
    del_nodes: VecDeque<usize>,
}

impl Default for VertexTool {
    fn default() -> Self {
        Self::new()
    }
}

impl VertexTool {
    pub fn new() -> Self {
        let tol = precision::confusion();
        let size = tol + 0.05 * tol;
        VertexTool {
            cells: Cells::new(size, size),
            tolerance: [tol, tol],
            sq_tolerance: [tol * tol, tol * tol],
            vertices: Vec::new(),
            del_nodes: VecDeque::new(),
        }
    }
    /// SetCellSize(X, Y): takes out all nodes.
    pub fn set_cell_size_xy(&mut self, size_x: f64, size_y: f64) {
        self.cells = Cells::new(size_x, size_y);
        self.vertices.clear();
        self.del_nodes.clear();
    }
    pub fn set_cell_size(&mut self, size: f64) {
        self.set_cell_size_xy(size, size);
    }
    pub fn set_tolerance_xy(&mut self, tol_x: f64, tol_y: f64) {
        self.tolerance = [tol_x, tol_y];
        self.sq_tolerance = [tol_x * tol_x, tol_y * tol_y];
    }
    pub fn set_tolerance(&mut self, tol: f64) {
        self.tolerance = [tol, tol];
        self.sq_tolerance = [tol * tol, 0.0];
    }
    pub fn get_tolerance(&self) -> (f64, f64) {
        (self.tolerance[0], self.tolerance[1])
    }
    /// expandPoint
    fn expand_point(&self, p: &XY) -> (XY, XY) {
        let [x, y] = self.tolerance;
        (XY::new(p.x() - x, p.y() - y), XY::new(p.x() + x, p.y() + y))
    }
    /// FindIndex: the nearest node within the tolerance, 0 if there is none.
    pub fn find_index(&mut self, v: &MeshVertex) -> usize {
        let tol = self.sq_tolerance;
        let (mut found, mut least) = (0, f64::MAX);
        let (vertices, del_nodes, p) = (&self.vertices, &mut self.del_nodes, *v.coord());
        self.cells.inspect(v.coord(), |target| {
            let vertex = &vertices[target - 1];
            if vertex.movability == DegreeOfFreedom::Deleted {
                del_nodes.push_back(target);
                return false;
            }
            let vec = p.subtracted(vertex.uv);
            let in_tol = if tol[1].abs() < precision::confusion() {
                vec.square_modulus() < tol[0]
            } else {
                vec.x() * vec.x() < tol[0] && vec.y() * vec.y() < tol[1]
            };
            if in_tol {
                let d = vec.square_modulus();
                if d < least {
                    least = d;
                    found = target;
                }
            }
            true
        });
        found
    }
    /// Add: the number of the node at that place, a new one if there is none yet or `is_force_add`.
    pub fn add(&mut self, v: MeshVertex, is_force_add: bool) -> usize {
        let mut index = if is_force_add { 0 } else { self.find_index(&v) };
        if index == 0 {
            index = match self.del_nodes.pop_front() {
                Some(i) => {
                    self.vertices[i - 1] = v;
                    i
                }
                None => {
                    self.vertices.push(v);
                    self.vertices.len()
                }
            };
            let (min, max) = self.expand_point(v.coord());
            self.cells.add(index, &min, &max);
        }
        index
    }
    /// DeleteVertex
    pub fn delete_vertex(&mut self, index: usize) {
        let (min, max) = self.expand_point(self.vertices[index - 1].coord());
        self.cells.remove(index, &min, &max);
        self.vertices[index - 1].set_movability(DegreeOfFreedom::Deleted);
        self.del_nodes.push_back(index);
    }
    /// Substitute
    pub fn substitute(&mut self, index: usize, v: MeshVertex) {
        let (min, max) = self.expand_point(self.vertices[index - 1].coord());
        self.cells.remove(index, &min, &max);
        self.vertices[index - 1] = v;
        let (min, max) = self.expand_point(v.coord());
        self.cells.add(index, &min, &max);
    }
    /// RemoveLast
    pub fn remove_last(&mut self) {
        self.delete_vertex(self.vertices.len());
    }
    /// FindKey
    #[inline]
    pub fn find_key(&self, index: usize) -> &MeshVertex {
        &self.vertices[index - 1]
    }
    pub fn extent(&self) -> usize {
        self.vertices.len()
    }
    pub fn is_empty(&self) -> bool {
        self.vertices.is_empty()
    }
    /// GetListOfDelNodes
    pub fn del_nodes_mut(&mut self) -> &mut VecDeque<usize> {
        &mut self.del_nodes
    }
}
