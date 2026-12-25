//! Flat faces in the plane z = 0, and the solids that are drawn or turned from them.
// Gone with the last function that is only declared.
#![allow(unused_variables)]

// For what is only declared here.
use occt_fillet2d as _;

use occt_brepbuilder::{FaceError, MakePolygon};
use occt_brepbuilder2::find_surface::make_face_wire;
use occt_gp::{Pnt, Vec3};
use occt_prim::prism::MakePrism;
use occt_topo::{Shape, Wire};

use crate::context::{private_copy, OcctCtx};
use crate::error::{called, fail, not_yet, Answer, Result};
use crate::history::FaceHist;
use crate::primitives::{finite, positive};

/// The flat face that `wire` bounds.
pub(crate) fn flat_face(wire: &Wire) -> Answer<Shape> {
    match make_face_wire(wire, true)? {
        (FaceError::FaceDone, Some(face)) => Ok(face.into_shape()),
        (why, _) => fail!("could not build the section face ({why:?})"),
    }
}

/// The flat face inside the closed polygon through `corners`, the first of them not repeated.
pub(crate) fn polygon_face(corners: impl IntoIterator<Item = Pnt>) -> Answer<Shape> {
    let corners: Vec<Pnt> = corners.into_iter().collect();
    let polygon = MakePolygon::from_points(&corners, true)?;
    if !polygon.is_done() {
        fail!("could not build the section wire");
    }
    flat_face(polygon.wire()?)
}

/// The solid that `face` makes, drawn along `by`. (Of a copy: the kernel writes the curves on the new walls
/// into the edges it draws.)
pub(crate) fn drawn(face: &Shape, by: [f64; 3]) -> Answer<Shape> {
    let [x, y, z] = by;
    let solid = MakePrism::new(&private_copy(face)?, &Vec3::new(x, y, z), false, true)?.shape;
    if solid.is_null() {
        fail!("produced a null solid");
    }
    Ok(solid)
}

impl OcctCtx {
    /// The face inside a polygon: x and y of each corner, counterclockwise, the first not repeated.
    pub fn profile(&mut self, pts: &[f64]) -> Result<usize> {
        called("profile", || {
            let (corners, []) = pts.as_chunks::<2>() else {
                fail!("polygon needs at least 3 (x, y) points");
            };
            if corners.len() < 3 {
                fail!("polygon needs at least 3 (x, y) points");
            }
            if !finite(pts) {
                fail!("non-finite polygon point");
            }
            let face = polygon_face(corners.iter().map(|&[x, y]| Pnt::new(x, y, 0.0)))?;
            self.push(face, FaceHist::New)
        })
    }

    /// Face `h` drawn up along Z.
    pub fn extrude(&mut self, h: usize, height: f64) -> Result<usize> {
        called("extrude", || {
            if !positive(&[height]) {
                fail!("height must be positive and finite");
            }
            let solid = drawn(self.shape(h)?, [0.0, 0.0, height])?;
            self.push(solid, FaceHist::New)
        })
    }

    /// Face `h` turned about the line through (`ax`, `ay`) along (`dx`, `dy`) in its plane, by
    /// `angle` (rad), and set so that this line is the Z axis: its point goes to the origin, its
    /// direction to +Z, and the profile to x >= 0. An error when the profile reaches across the
    /// axis by more than 1e-6 mm.
    pub fn revolve_profile(
        &mut self,
        h: usize,
        ax: f64,
        ay: f64,
        dx: f64,
        dy: f64,
        angle: f64,
    ) -> Result<usize> {
        not_yet("revolve_profile")
    }

    /// The face inside an ellipse with these radii along X and Y. It begins at +X, whichever is the
    /// larger.
    pub fn profile_ellipse(&mut self, rx: f64, ry: f64) -> Result<usize> {
        not_yet("profile_ellipse")
    }

    /// The face inside the closed C2 spline through 3 to 1024 points (x and y each), one edge from
    /// point to point. An error when it crosses itself.
    pub fn profile_spline(&mut self, pts: &[f64]) -> Result<usize> {
        not_yet("profile_spline")
    }

    /// The face inside one loop. By corner 7 numbers, `[x, y, kind, ax, ay, bx, by]`: the edge from
    /// it is a line (0), the arc of a circle through a (1), or the Bezier curve with the control
    /// point a (2) or a and b (3). An arc is a true circle, so what is turned from it is a true
    /// torus or sphere.
    pub fn profile_outline(&mut self, pts: &[f64]) -> Result<usize> {
        not_yet("profile_outline")
    }

    /// The same with holes: the corners of all loops, and how many each has. The first is the outer
    /// one, counterclockwise; holes run clockwise. Loops that touch in a corner share its vertex.
    pub fn profile_area(&mut self, pts: &[f64], loops: &[usize]) -> Result<usize> {
        not_yet("profile_area")
    }

    /// Face `h` with its outline moved outwards by `distance` (mm), corners rounded; inwards when
    /// negative. An error when nothing is left, or several outlines are.
    pub fn offset_profile(&mut self, h: usize, distance: f64) -> Result<usize> {
        not_yet("offset_profile")
    }

    /// Face `h` with the corners `[x, y, radius]*` rounded; without any, all corners at which the
    /// outline is not smooth, by `radius`.
    pub fn fillet_profile(&mut self, h: usize, radius: f64, corners: &[f64]) -> Result<usize> {
        not_yet("fillet_profile")
    }
}
