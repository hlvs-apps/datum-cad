//! Fillets, chamfers, shells and grown solids.

// Gone with the last function that is only declared.
#![allow(unused_variables, clippy::ptr_arg)]

// For what is only declared here.
use occt_fillet as _;
use occt_offset as _;

use crate::context::OcctCtx;
use crate::error::{not_yet, Result};

impl OcctCtx {
    /// Solid `h` with all its edges rounded.
    pub fn fillet(&mut self, h: usize, radius: f64) -> Result<usize> {
        not_yet("fillet")
    }

    /// Solid `h` with all its edges bevelled, by the same distance on both sides.
    pub fn chamfer(&mut self, h: usize, distance: f64) -> Result<usize> {
        not_yet("chamfer")
    }

    /// Solid `h` with the edges `[x, y, z, length]*` rounded: each names the edge whose middle is
    /// nearest.
    pub fn fillet_edges(&mut self, h: usize, edges: &[f64], radius: f64) -> Result<usize> {
        not_yet("fillet_edges")
    }

    /// The same edges bevelled.
    pub fn chamfer_edges(&mut self, h: usize, edges: &[f64], distance: f64) -> Result<usize> {
        not_yet("chamfer_edges")
    }

    /// Solid `h` with the sharp edges that lie in or on one solid of `region` rounded, or bevelled
    /// when `chamfer`. `E0483` when there is none.
    pub fn round_in(&mut self, h: usize, region: usize, size: f64, chamfer: bool) -> Result<usize> {
        not_yet("round_in")
    }

    /// Solid `h` grown by `dist` (mm) on all sides, its corners rounded. An error unless it has
    /// more volume than before.
    pub fn offset_shape(&mut self, h: usize, dist: f64) -> Result<usize> {
        not_yet("offset_shape")
    }

    /// Solid `h` hollowed to a wall of `thickness` (mm), without the faces `[x, y, z, nx, ny,
    /// nz]*`: each names the face whose centre is nearest.
    pub fn shell(&mut self, h: usize, open_faces: &[f64], thickness: f64) -> Result<usize> {
        not_yet("shell")
    }
}
