//! Where parts bear on each other and guide each other, and what rays hit.

// Gone with the last function that is only declared.
#![allow(unused_variables, clippy::ptr_arg)]

use crate::context::OcctCtx;
use crate::error::{not_yet, Result};

impl OcctCtx {
    /// Where the flat ends of `coil` lie on `seat` near a plane (a point, the direction out of the
    /// coil, and that into the seat): `area` (mm²) and `offset` (mm) of its centre from the point.
    /// The handle is the contact as a solid.
    pub fn planar_bearing(
        &mut self,
        coil: usize,
        seat: usize,
        plane: &[f64],
        tolerance: f64,
        area: &mut f64,
        offset: &mut f64,
    ) -> Result<usize> {
        not_yet("planar_bearing")
    }

    /// The same without a new shape: whether they touch, the area and the offset.
    pub fn planar_bearing_measure(
        &self,
        coil: usize,
        seat: usize,
        plane: &[f64],
        tolerance: f64,
        area: &mut f64,
        offset: &mut f64,
    ) -> Result<bool> {
        not_yet("planar_bearing_measure")
    }

    /// The cylinders of `member` near this radius, inner ones when `bore`: eight numbers each, the
    /// radius, where the axis crosses z = 0, its direction, and both ends along it.
    pub fn cylindrical_spans(
        &self,
        member: usize,
        nominal_radius: f64,
        bore: bool,
    ) -> Result<Vec<f64>> {
        not_yet("cylindrical_spans")
    }

    /// The whole rings of cones: nine numbers each, the radius at both ends, and then as above.
    pub fn conical_spans(
        &self,
        member: usize,
        nominal_radius: f64,
        bore: bool,
    ) -> Result<Vec<f64>> {
        not_yet("conical_spans")
    }

    /// By ray `[origin, direction]`: how many faces of `h` it crosses, and where along it.
    pub fn ray_hits(&mut self, h: usize, rays: &[f64]) -> Result<Vec<f64>> {
        not_yet("ray_hits")
    }
}
