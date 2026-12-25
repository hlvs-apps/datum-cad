//! Sweeps, lofts, threads and gears.

// Gone with the last function that is only declared.
#![allow(unused_variables, clippy::ptr_arg)]

use crate::context::OcctCtx;
use crate::error::{not_yet, Result};

impl OcctCtx {
    /// A closed polygon (x and y each) drawn up along Z, turned by `twist` (rad) in all on the way.
    pub fn gear_prism(&mut self, pts: &[f64], height: f64, twist: f64) -> Result<usize> {
        not_yet("gear_prism")
    }

    /// Face `h` swept along an arc (`kind` 0: `radius`, `angle`) or a helix (`kind` 1: `radius`,
    /// `pitch`, `turns`). Along a helix the profile stays in the plane through the axis, so a V
    /// makes a true thread.
    pub fn sweep(
        &mut self,
        h: usize,
        kind: usize,
        radius: f64,
        angle: f64,
        pitch: f64,
        turns: f64,
        path_pts: &[f64],
    ) -> Result<usize> {
        not_yet("sweep")
    }

    /// A sweep through several `profiles`, evenly spaced over `angle`, along an arc (`pitch` 0) or
    /// a helix.
    pub fn analytic_sweep_sections(
        &mut self,
        profiles: &[usize],
        radius: f64,
        angle: f64,
        pitch: f64,
    ) -> Result<usize> {
        not_yet("analytic_sweep_sections")
    }

    /// The `profiles` swept along the C2 spline through points (x, y and z each), upright to it at
    /// every place and with the local Y towards `up_dirs` (one direction, or one for each point).
    /// `u_from` and `u_to` cut a stretch out of the path; NaN for all of it.
    pub fn sweep_point_path(
        &mut self,
        profiles: &[usize],
        path_pts: &[f64],
        closed: bool,
        up_dirs: &[f64],
        u_from: f64,
        u_to: f64,
    ) -> Result<usize> {
        not_yet("sweep_point_path")
    }

    /// Face `profile` swept along lines (`kinds` 0), arcs (1) and splines (2). `joints` has nine
    /// numbers for each section: the origin, the local X and the tangent; `data` the numbers of
    /// each piece.
    pub fn sweep_segment_path(
        &mut self,
        profile: usize,
        joints: &[f64],
        kinds: &[usize],
        data: &[f64],
    ) -> Result<usize> {
        not_yet("sweep_segment_path")
    }

    /// The spline of `sweep_point_path` at these parameters: the point and the derivative.
    pub fn sample_point_path_spine(
        &self,
        path_pts: &[f64],
        closed: bool,
        params: &[f64],
    ) -> Result<Vec<f64>> {
        not_yet("sample_point_path_spine")
    }

    /// A solid through the faces `sections`, in their order.
    pub fn loft(&mut self, sections: &[usize], check_intersections: bool) -> Result<usize> {
        not_yet("loft")
    }
}
