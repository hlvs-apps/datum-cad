//! Free-form faces, and solids made of them.

// Gone with the last function that is only declared.
#![allow(unused_variables, clippy::ptr_arg)]

use occt_brepadaptor::BRepAdaptorSurface;
use occt_topo::Face;

use crate::context::OcctCtx;
use crate::error::{called, not_yet, Result};
use crate::history::faces_of;

impl OcctCtx {
    /// The kind of surface of every face of `h`: 0 plane, 1 cylinder, 2 cone, 3 sphere, 4 torus, 5 Bezier,
    /// 6 B-spline, 7 revolution, 8 extrusion, 9 offset, 10 other.
    pub fn face_surface_types(&mut self, h: usize, out: &mut Vec<u8>) -> Result<()> {
        called("face_surface_types", || {
            for face in faces_of(self.shape(h)?).iter() {
                let face = Face::from_shape_unchecked(face.clone());
                out.push(BRepAdaptorSurface::new(&face, true)?.get_type() as u8);
            }
            Ok(())
        })
    }

    /// The spline surface with this net of poles (x, y and z each, `cols` in a row), of degree 3 or
    /// less, as a face.
    pub fn surface_patch(&mut self, cols: usize, poles: &[f64]) -> Result<usize> {
        not_yet("surface_patch")
    }

    /// The part of face `h` between these parts, 0 to 1, of its ranges in u and v.
    pub fn trim_surface(&mut self, h: usize, u0: f64, u1: f64, v0: f64, v1: f64) -> Result<usize> {
        not_yet("trim_surface")
    }

    /// The solid that `faces` bound, sewn together.
    pub fn stitch(&mut self, faces: &[usize]) -> Result<usize> {
        not_yet("stitch")
    }

    /// Face `face` made a solid of this thickness (mm), to the side of its normal.
    pub fn thicken(&mut self, face: usize, distance: f64) -> Result<usize> {
        not_yet("thicken")
    }
}
