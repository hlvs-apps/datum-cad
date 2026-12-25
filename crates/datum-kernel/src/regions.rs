//! What of a shape lies in a region, for `fillet_in` and for the loads and supports of a FEM.

// Gone with the last function that is only declared.
#![allow(unused_variables, clippy::ptr_arg)]

use crate::context::OcctCtx;
use crate::error::{not_yet, Result};

impl OcctCtx {
    /// How many edges `round_in` would take.
    pub fn edges_in_region(&mut self, h: usize, region: usize) -> Result<usize> {
        not_yet("edges_in_region")
    }

    /// By point (x, y and z each): 0 outside of every solid of `region`, 1 within `tol` (mm) of its
    /// surface, 2 inside.
    pub fn classify_points(&mut self, region: usize, pts: &[f64], tol: f64) -> Result<Vec<u8>> {
        not_yet("classify_points")
    }

    /// The faces of `h` that lie in or on one solid of `region`, six numbers each: the place in the
    /// face map, the centre, the area and how far that may be off.
    pub fn faces_in_region(&mut self, h: usize, region: usize, out: &mut Vec<f64>) -> Result<()> {
        not_yet("faces_in_region")
    }

    /// What the faces of `h` share with the solids of `region`: the area, how far that may be off,
    /// and its box; zeros when there is nothing.
    pub fn region_overlap(&mut self, h: usize, region: usize, out: &mut Vec<f64>) -> Result<()> {
        not_yet("region_overlap")
    }

    /// How `h` bends within `reach` (mm) of a point: the smallest radius of a curved face (0: all
    /// are flat), and 1 when a sharp inner edge is there, else 0.
    pub fn surface_curvature_near(
        &mut self,
        h: usize,
        x: f64,
        y: f64,
        z: f64,
        reach: f64,
        out: &mut Vec<f64>,
    ) -> Result<()> {
        not_yet("surface_curvature_near")
    }
}
