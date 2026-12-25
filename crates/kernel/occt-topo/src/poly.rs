// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Poly (FoundationClasses/TKMath/Poly): the triangulations and polygons that BRep keeps on faces and edges.
//!
//! | OCCT | Rust |
//! |---|---|
//! | Poly_Triangulation | [`Triangulation`], shared as [`HTriangulation`] |
//! | Poly_TriangulationParameters | [`TriangulationParameters`] |
//! | Poly_MeshPurpose | [`mesh_purpose`] |
//! | Poly_Polygon2D, Poly_Polygon3D, Poly_PolygonOnTriangulation | [`Polygon2D`], [`Polygon3D`], [`PolygonOnTriangulation`] |
//!
//! OCCT changes a triangulation in place through any handle to it, and an edge finds its polygon by the handle. So
//! the handle is a pointer to a lock: `read` and `write` give the triangulation, `same` compares the pointers.
//! Polygons are not changed once they are on an edge: they are shared as `Arc`.
//!
//! Left out: nodes in single precision, data loaded later from a file (RWMesh), DumpJson. The box of the cached
//! min - max range is six numbers here, because Bnd_Box lies in a crate above this one.

use crate::error::{Error, Result};
use occt_gp::{Dir, Pnt, Pnt2d};
use std::sync::{Arc, RwLock, RwLockReadGuard, RwLockWriteGuard};

/// Poly_MeshPurpose: bits that say what a triangulation is for.
pub mod mesh_purpose {
    pub const NONE: u32 = 0;
    pub const CALCULATION: u32 = 0x0001;
    pub const PRESENTATION: u32 = 0x0002;
    /// The active one in the list of a face.
    pub const ACTIVE: u32 = 0x0004;
    pub const LOADED: u32 = 0x0008;
    /// Any other one, if none has the asked purpose.
    pub const ANY_FALLBACK: u32 = 0x0010;
    pub const USER: u32 = 0x0020;
}

/// Poly_TriangulationParameters: what a triangulation was asked for. A negative value is one that was not given.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TriangulationParameters {
    pub deflection: f64,
    pub angle: f64,
    pub min_size: f64,
}

impl Default for TriangulationParameters {
    fn default() -> Self {
        TriangulationParameters { deflection: -1.0, angle: -1.0, min_size: -1.0 }
    }
}

impl TriangulationParameters {
    pub fn has_deflection(&self) -> bool {
        // OCCT's !(x < 0.): true for NaN.
        !matches!(self.deflection.partial_cmp(&0.0), Some(std::cmp::Ordering::Less))
    }
    pub fn has_angle(&self) -> bool {
        !matches!(self.angle.partial_cmp(&0.0), Some(std::cmp::Ordering::Less))
    }
    pub fn has_min_size(&self) -> bool {
        !matches!(self.min_size.partial_cmp(&0.0), Some(std::cmp::Ordering::Less))
    }
}

/// Poly_Triangulation. The arrays are public, and the methods keep OCCT's names and its indices, which start at 1.
#[derive(Clone, Debug, Default)]
pub struct Triangulation {
    pub nodes: Vec<Pnt>,
    /// Empty, or one for each node.
    pub uv_nodes: Vec<Pnt2d>,
    /// Empty, or one for each node.
    pub normals: Vec<[f32; 3]>,
    /// The three nodes of each triangle, counted from 1.
    pub triangles: Vec<[usize; 3]>,
    pub deflection: f64,
    /// `mesh_purpose` bits.
    pub purpose: u32,
    pub parameters: Option<Arc<TriangulationParameters>>,
    /// The least and the greatest coordinates of the nodes, if they have been stored.
    pub cached_min_max: Option<(Pnt, Pnt)>,
}

impl Triangulation {
    /// Poly_Triangulation(NbNodes, NbTriangles, HasUVNodes, HasNormals): room for that many, all zero.
    pub fn new(nb_nodes: usize, nb_triangles: usize, has_uv_nodes: bool, has_normals: bool) -> Self {
        let mut t = Triangulation {
            nodes: vec![Pnt::new(0.0, 0.0, 0.0); nb_nodes],
            triangles: vec![[0; 3]; nb_triangles],
            ..Triangulation::default()
        };
        if has_uv_nodes {
            t.add_uv_nodes();
        }
        if has_normals {
            t.add_normals();
        }
        t
    }
    /// Poly_Triangulation(Nodes, Triangles)
    pub fn from_nodes(nodes: Vec<Pnt>, triangles: Vec<[usize; 3]>) -> Self {
        Triangulation { nodes, triangles, ..Triangulation::default() }
    }
    /// Poly_Triangulation(Nodes, UVNodes, Triangles)
    pub fn from_nodes_uv(nodes: Vec<Pnt>, uv_nodes: Vec<Pnt2d>, triangles: Vec<[usize; 3]>) -> Self {
        Triangulation { nodes, uv_nodes, triangles, ..Triangulation::default() }
    }
    /// Clear: the arrays only, as OCCT.
    pub fn clear(&mut self) {
        self.nodes = Vec::new();
        self.triangles = Vec::new();
        self.remove_uv_nodes();
        self.remove_normals();
    }
    pub fn has_geometry(&self) -> bool {
        !self.nodes.is_empty() && !self.triangles.is_empty()
    }
    pub fn nb_nodes(&self) -> usize {
        self.nodes.len()
    }
    pub fn nb_triangles(&self) -> usize {
        self.triangles.len()
    }
    pub fn has_uv_nodes(&self) -> bool {
        !self.uv_nodes.is_empty()
    }
    pub fn has_normals(&self) -> bool {
        !self.normals.is_empty()
    }
    /// Node(i), i from 1.
    pub fn node(&self, i: usize) -> Option<Pnt> {
        self.nodes.get(i.wrapping_sub(1)).copied()
    }
    /// UVNode(i), i from 1.
    pub fn uv_node(&self, i: usize) -> Option<Pnt2d> {
        self.uv_nodes.get(i.wrapping_sub(1)).copied()
    }
    /// Triangle(i), i from 1.
    pub fn triangle(&self, i: usize) -> Option<[usize; 3]> {
        self.triangles.get(i.wrapping_sub(1)).copied()
    }
    /// Normal(i), i from 1.
    pub fn normal(&self, i: usize) -> Option<[f32; 3]> {
        self.normals.get(i.wrapping_sub(1)).copied()
    }
    /// SetNormal(i, D), i from 1.
    pub fn set_normal(&mut self, i: usize, d: &Dir) -> Result<()> {
        let n = self.normals.get_mut(i.wrapping_sub(1)).ok_or(Error::Domain("Poly_Triangulation::SetNormal"))?;
        *n = [d.x() as f32, d.y() as f32, d.z() as f32];
        Ok(())
    }
    /// ResizeNodes: new ones are zero, for UV nodes and normals too where there are any.
    pub fn resize_nodes(&mut self, nb: usize, to_copy_old: bool) {
        fn resize<T: Clone>(v: &mut Vec<T>, nb: usize, keep: bool, zero: T) {
            if !keep {
                v.clear();
            }
            v.resize(nb, zero);
        }
        resize(&mut self.nodes, nb, to_copy_old, Pnt::new(0.0, 0.0, 0.0));
        if self.has_uv_nodes() {
            resize(&mut self.uv_nodes, nb, to_copy_old, Pnt2d::new(0.0, 0.0));
        }
        if self.has_normals() {
            resize(&mut self.normals, nb, to_copy_old, [0.0; 3]);
        }
    }
    /// ResizeTriangles
    pub fn resize_triangles(&mut self, nb: usize, to_copy_old: bool) {
        if !to_copy_old {
            self.triangles.clear();
        }
        self.triangles.resize(nb, [0; 3]);
    }
    /// AddUVNodes
    pub fn add_uv_nodes(&mut self) {
        if self.uv_nodes.len() != self.nodes.len() {
            self.uv_nodes = vec![Pnt2d::new(0.0, 0.0); self.nodes.len()];
        }
    }
    pub fn remove_uv_nodes(&mut self) {
        self.uv_nodes = Vec::new();
    }
    /// AddNormals
    pub fn add_normals(&mut self) {
        if self.normals.len() != self.nodes.len() {
            self.normals = vec![[0.0; 3]; self.nodes.len()];
        }
    }
    pub fn remove_normals(&mut self) {
        self.normals = Vec::new();
    }
    /// ComputeNormals: at each node the sum of the cross products of its triangles, made a unit vector.
    pub fn compute_normals(&mut self) -> Result<()> {
        self.normals = vec![[0.0; 3]; self.nodes.len()];
        for t in &self.triangles {
            let p = |k: usize| self.nodes.get(t[k].wrapping_sub(1)).ok_or(Error::Domain("Poly_Triangulation::ComputeNormals"));
            let (a, b, c) = (p(0)?, p(1)?, p(2)?);
            let n = b.xyz().subtracted(a.xyz()).crossed(c.xyz().subtracted(a.xyz()));
            for &k in t {
                let to = &mut self.normals[k - 1];
                to[0] += n.x() as f32;
                to[1] += n.y() as f32;
                to[2] += n.z() as f32;
            }
        }
        for n in &mut self.normals {
            let size = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
            // NCollection_Vec3<float> divides by multiplying with the reciprocal.
            let inverse = 1.0 / size;
            *n = if size == 0.0 { [0.0, 0.0, 1.0] } else { n.map(|x| x * inverse) };
        }
        Ok(())
    }
    /// UpdateCachedMinMax: the range of the nodes, none where there are no nodes.
    pub fn update_cached_min_max(&mut self) {
        let mut nodes = self.nodes.iter();
        self.cached_min_max = nodes.next().map(|p| {
            nodes.fold((*p, *p), |(lo, hi), q| {
                (
                    Pnt::new(lo.x().min(q.x()), lo.y().min(q.y()), lo.z().min(q.z())),
                    Pnt::new(hi.x().max(q.x()), hi.y().max(q.y()), hi.z().max(q.z())),
                )
            })
        });
    }
}

/// Handle(Poly_Triangulation).
#[derive(Clone, Debug)]
pub struct HTriangulation(Arc<RwLock<Triangulation>>);

impl HTriangulation {
    pub fn new(t: Triangulation) -> Self {
        HTriangulation(Arc::new(RwLock::new(t)))
    }
    /// The triangulation, to look at. A thread that panicked while it held the lock does not stop the others.
    pub fn read(&self) -> RwLockReadGuard<'_, Triangulation> {
        self.0.read().unwrap_or_else(|e| e.into_inner())
    }
    /// The triangulation, to change in place for everyone who shares it.
    pub fn write(&self) -> RwLockWriteGuard<'_, Triangulation> {
        self.0.write().unwrap_or_else(|e| e.into_inner())
    }
    /// The same object (handle equality).
    #[inline]
    pub fn same(&self, other: &HTriangulation) -> bool {
        Arc::ptr_eq(&self.0, &other.0)
    }
    /// Poly_Triangulation::Copy: an object of its own.
    pub fn copy(&self) -> HTriangulation {
        HTriangulation::new(self.read().clone())
    }
    /// A number for the object, the same for all its handles.
    pub fn addr(&self) -> usize {
        Arc::as_ptr(&self.0) as usize
    }
}

/// Handle equality of two triangulations that may be null.
#[inline]
pub(crate) fn same_triangulation(a: Option<&HTriangulation>, b: Option<&HTriangulation>) -> bool {
    match (a, b) {
        (None, None) => true,
        (Some(x), Some(y)) => x.same(y),
        _ => false,
    }
}

/// Poly_Polygon2D
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Polygon2D {
    pub nodes: Vec<Pnt2d>,
    pub deflection: f64,
}

/// Poly_Polygon3D
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Polygon3D {
    pub nodes: Vec<Pnt>,
    /// Empty, or one for each node.
    pub parameters: Vec<f64>,
    pub deflection: f64,
}

impl Polygon3D {
    pub fn has_parameters(&self) -> bool {
        !self.parameters.is_empty()
    }
}

/// Poly_PolygonOnTriangulation
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PolygonOnTriangulation {
    /// Nodes of the triangulation, counted from 1.
    pub nodes: Vec<usize>,
    /// Empty, or one for each node.
    pub parameters: Vec<f64>,
    pub deflection: f64,
}

impl PolygonOnTriangulation {
    pub fn has_parameters(&self) -> bool {
        !self.parameters.is_empty()
    }
}
