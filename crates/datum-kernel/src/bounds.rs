//! Boxes and extents.

// Gone with the last function that is only declared.
#![allow(unused_variables, clippy::ptr_arg)]

use std::pin::Pin;

use occt_bnd::brep_bnd_lib;
use occt_bndbase::BndBox;
use occt_brepbnd::add_optimal;
use occt_gp::{Dir, XYZ};
use occt_topo::Shape;

use crate::context::OcctCtx;
use crate::error::{called, fail, not_yet, Answer, Result};
use crate::primitives::finite;
use crate::types::BBoxResult;

/// Adds to `out` the box of `s` that `add` gives from the exact geometry. A mesh without surfaces has
/// none, and gets that of its triangles. (Never the triangles where there are surfaces: a coarse mesh on
/// a shape would make its box too large.)
fn box_of(s: &Shape, add: impl Fn(&Shape, &mut BndBox) -> Answer<()>) -> Answer<BndBox> {
    let mut out = BndBox::default();
    add(s, &mut out)?;
    if out.is_void() {
        brep_bnd_lib::add(s, &mut out, true)?;
    }
    if out.is_void() {
        fail!("the shape has an empty bounding box");
    }
    Ok(out)
}

/// A box that holds `s` with its tolerances. It may be larger.
pub(crate) fn wide_box(s: &Shape) -> Answer<BndBox> {
    box_of(s, |s, out| Ok(brep_bnd_lib::add(s, out, false)?))
}

/// The box of the geometry of `s`, without its tolerances.
pub(crate) fn tight_box(s: &Shape) -> Answer<BndBox> {
    box_of(s, |s, out| Ok(add_optimal(s, out, false, false)?))
}

fn told(b: &BndBox) -> Answer<BBoxResult> {
    let (min_x, min_y, min_z, max_x, max_y, max_z) = b.get()?;
    if !finite(&[min_x, min_y, min_z, max_x, max_y, max_z]) {
        fail!("measured a non-finite corner");
    }
    Ok(BBoxResult {
        min_x,
        min_y,
        min_z,
        max_x,
        max_y,
        max_z,
    })
}

/// A box that holds shape `h`.
pub fn measure_bbox(ctx: Pin<&mut OcctCtx>, h: usize) -> Result<BBoxResult> {
    called("measure_bbox", || told(&wide_box(ctx.shape(h)?)?))
}

/// The box of the geometry of shape `h`: for a size that is told to the user.
pub fn measure_bbox_tight(ctx: Pin<&mut OcctCtx>, h: usize) -> Result<BBoxResult> {
    called("measure_bbox_tight", || told(&tight_box(ctx.shape(h)?)?))
}

impl OcctCtx {
    /// How long the box of `h` is along a direction (mm).
    pub fn bounding_extent(&mut self, h: usize, dx: f64, dy: f64, dz: f64) -> Result<f64> {
        called("bounding_extent", || {
            if !finite(&[dx, dy, dz]) || XYZ::new(dx, dy, dz).modulus() < 1e-12 {
                fail!("the direction must be finite and non-zero");
            }
            let along = Dir::new(dx, dy, dz)?;
            let b = told(&wide_box(self.shape(h)?)?)?;
            // The corners that are farthest out both ways.
            let reach = |d: f64, low: f64, high: f64| d.abs() * (high - low);
            Ok(reach(along.x(), b.min_x, b.max_x)
                + reach(along.y(), b.min_y, b.max_y)
                + reach(along.z(), b.min_z, b.max_z))
        })
    }

    /// What of `h` is no solid (faces outside of solids, edges outside of faces, corners outside of
    /// edges): `[1 there is any, 1 all of it has a proven box, that box]`.
    pub fn loose_geometry(&self, h: usize, out: &mut Vec<f64>) -> Result<()> {
        not_yet("loose_geometry")
    }
}
