//! Triangles: for the user, for STL files and for the search for collisions.

// Gone with the last function that is only declared.
#![allow(unused_variables, clippy::ptr_arg)]

// For what is only declared here.
use occt_io as _;

use crate::context::OcctCtx;
use crate::error::{called, not_yet, Result};

impl OcctCtx {
    /// How many faces each shape has: what meshing it costs. 0 for a stale handle.
    pub fn face_counts(&self, hs: &[usize]) -> Result<Vec<usize>> {
        called("face_counts", || {
            Ok(hs.iter().map(|&h| self.cost(&[h])).collect())
        })
    }

    /// The triangles of `h`: their corners, and which three make each.
    pub fn triangulate(
        &mut self,
        h: usize,
        deflection: f64,
        out_positions: &mut Vec<f64>,
        out_indices: &mut Vec<u32>,
    ) -> Result<()> {
        not_yet("triangulate")
    }

    /// Writes an STL file; how many triangles it has.
    pub fn write_stl(&self, h: usize, path: &str, deflection: f64) -> Result<usize> {
        not_yet("write_stl")
    }

    /// The mesh that collisions are looked for on. It is made of a copy of `h` where it stands by
    /// itself, and `out_pose` (row-major 3x4) tells where `h` is. By face, `out_faces` gets `[1
    /// proven, normal, inplane, tol]`: how far the face and its triangles may be apart. The result
    /// is how far they were seen to be (mm).
    pub fn collision_mesh(
        &self,
        h: usize,
        deflection: f64,
        out_positions: &mut Vec<f64>,
        out_indices: &mut Vec<u32>,
        out_pose: &mut Vec<f64>,
        out_faces: &mut Vec<f64>,
        out_tri_faces: &mut Vec<u32>,
    ) -> Result<f64> {
        not_yet("collision_mesh")
    }

    /// The same of the solids of `h` alone.
    pub fn solids_collision_mesh(
        &self,
        h: usize,
        deflection: f64,
        out_positions: &mut Vec<f64>,
        out_indices: &mut Vec<u32>,
        out_pose: &mut Vec<f64>,
        out_faces: &mut Vec<f64>,
        out_tri_faces: &mut Vec<u32>,
    ) -> Result<f64> {
        not_yet("solids_collision_mesh")
    }

    /// What the bounds of a collision mesh are held against: ten numbers for each face.
    pub fn collision_face_bounds(&self, h: usize, deflection: f64) -> Result<Vec<f64>> {
        not_yet("collision_face_bounds")
    }
}

/// The triangles of the faces of `h` that belong to no solid, nine numbers each. None when one of
/// these faces is no triangle.
pub fn mesh_triangles(ctx: &OcctCtx, h: usize) -> Result<Vec<f64>> {
    not_yet("mesh_triangles")
}

/// Whether every face of `h` belongs to a solid.
pub fn all_solid(ctx: &OcctCtx, h: usize) -> Result<bool> {
    not_yet("all_solid")
}

/// How many faces have no triangles once those smaller than `area` (mm²) lost theirs.
pub fn missing_without_small_faces(
    ctx: &OcctCtx,
    h: usize,
    deflection: f64,
    area: f64,
) -> Result<usize> {
    not_yet("missing_without_small_faces")
}
