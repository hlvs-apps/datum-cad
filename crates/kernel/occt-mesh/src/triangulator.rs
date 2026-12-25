// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepMesh_Triangulator (ModelingAlgorithms/TKMesh/BRepMesh): triangles between closed rows of points in a plane.

use crate::delaun::Delaun;
use crate::ds::{DataStructureOfDelaun, MeshEdge};
use crate::error::{Error, Result};
use crate::vertex_tool::{DegreeOfFreedom, MeshVertex};
use occt_gp::{elslib, precision, Dir, Pln, Pnt, XYZ};
use occt_topo::poly::Triangulation;

/// BRepMesh_Triangulator
pub struct Triangulator<'a> {
    points: &'a [XYZ],
    /// Each wire names its points by their places, which count from 0.
    wires: &'a [Vec<usize>],
    plane: Pln,
}

impl<'a> Triangulator<'a> {
    pub fn new(points: &'a [XYZ], wires: &'a [Vec<usize>], norm: Dir) -> Self {
        Triangulator { points, wires, plane: Pln::from_pnt_dir(Pnt::new(0.0, 0.0, 0.0), norm) }
    }
    /// ToPolyTriangulation
    pub fn to_poly_triangulation(nodes: Vec<Pnt>, triangles: Vec<[usize; 3]>) -> Triangulation {
        Triangulation::from_nodes(nodes, triangles)
    }
    fn point(&self, i: usize) -> Result<XYZ> {
        self.points.get(i).copied().ok_or(Error::OutOfRange("BRepMesh_Triangulator: no such point"))
    }
    /// Perform: the triangles, whose points count from 1.
    pub fn perform(&self) -> Result<Vec<[usize; 3]>> {
        match self.wires {
            [wire] if wire.len() < 5 => self.triangles34(wire),
            _ => self.triangulate(),
        }
    }
    /// addTriange34: a wire of three or four points.
    fn triangles34(&self, w: &[usize]) -> Result<Vec<[usize; 3]>> {
        let &[a, b, c, ref rest @ ..] = w else { return Ok(Vec::new()) };
        let Some(&d) = rest.first() else { return Ok(vec![[a + 1, b + 1, c + 1]]) };
        let p = |i: usize| self.point(i);
        let d13 = p(a)?.subtracted(p(c)?).square_modulus();
        let d24 = p(b)?.subtracted(p(d)?).square_modulus();
        // The shorter diagonal, unless there is an inner corner.
        let use13 = if d24 < d13 { self.check_condition([b, d, a, c])? } else { !self.check_condition([a, c, b, d])? };
        let triangles = if use13 { [[a, b, c], [c, d, a]] } else { [[a, b, d], [b, c, d]] };
        Ok(triangles.map(|t| t.map(|i| i + 1)).to_vec())
    }
    /// checkCondition: whether the last two points lie on the same side of the line through the first two.
    fn check_condition(&self, nodes: [usize; 4]) -> Result<bool> {
        let from = self.point(nodes[0])?;
        let to = |i: usize| -> Result<XYZ> { Ok(self.point(nodes[i])?.subtracted(from)) };
        let (cross1, cross2) = (to(1)?.crossed(to(2)?), to(1)?.crossed(to(3)?));
        Ok(cross1.square_modulus() < precision::square_confusion()
            || cross2.square_modulus() < precision::square_confusion()
            || Dir::from_xyz(cross1)?.is_equal(&Dir::from_xyz(cross2)?, 0.01))
    }
    /// prepareMeshStructure and triangulate
    fn triangulate(&self) -> Result<Vec<[usize; 3]>> {
        let mut structure = DataStructureOfDelaun::new(100);
        let mut indices = Vec::new();
        // The point of each vertex, in the order of the wires.
        let mut point_of = Vec::new();
        for wire in self.wires {
            let offset = indices.len();
            for &i in wire {
                let (u, v) = elslib::parameters_pln(&self.plane, &Pnt(self.point(i)?));
                let vertex = MeshVertex::new(occt_gp::XY::new(u, v), indices.len() as i32, DegreeOfFreedom::Frontier);
                indices.push(structure.add_node(vertex, false));
                point_of.push(i + 1);
            }
            for k in 0..wire.len() {
                let (first, last) = (indices[offset + k], indices[offset + (k + 1) % wire.len()]);
                structure.add_link(MeshEdge::new(first, last, DegreeOfFreedom::Frontier));
            }
        }
        let mesh = Delaun::with_ds(structure, &mut indices, -1, -1)?.mesh_data;
        if mesh.elements_of_domain().is_empty() {
            return Err(Error::Failure("BRepMesh_Triangulator: no triangles"));
        }
        // (OCCT takes the number of a node for that of its vertex, which it is not after points in one place.)
        let point = |n: usize| point_of.get(n - 1).copied().ok_or(Error::OutOfRange("BRepMesh_Triangulator: no such node"));
        mesh.elements_of_domain()
            .iter()
            .map(|t| {
                let [a, b, c] = mesh.element_nodes(mesh.get_element(t));
                Ok([point(a)?, point(b)?, point(c)?])
            })
            .collect()
    }
}
