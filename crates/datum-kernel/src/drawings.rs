//! Drawings, sections and outlines.

// Gone with the last function that is only declared.
#![allow(unused_variables, clippy::ptr_arg)]

// For what is only declared here.
use occt_hlr as _;

use crate::context::OcctCtx;
use crate::error::{not_yet, Result};

impl OcctCtx {
    /// The outline of solid `h` seen along a direction, grown by `clearance` (mm) and drawn along
    /// that direction by `length` (mm): the way that a part needs to get in.
    pub fn swept_outline(
        &mut self,
        h: usize,
        dx: f64,
        dy: f64,
        dz: f64,
        length: f64,
        clearance: f64,
    ) -> Result<usize> {
        not_yet("swept_outline")
    }

    /// The edges of `h` seen along `d`, with `u` upwards on the page: five numbers for each
    /// segment, `[x1, y1, x2, y2, kind]`, `kind` 0 when it is visible.
    pub fn project_hlr(
        &mut self,
        h: usize,
        dx: f64,
        dy: f64,
        dz: f64,
        ux: f64,
        uy: f64,
        uz: f64,
    ) -> Result<Vec<f64>> {
        not_yet("project_hlr")
    }

    /// The same of several bodies that hide each other, and of the segments `lines` between them,
    /// which hide nothing. By body, and then for all lines, how many numbers follow, and these.
    pub fn project_hlr_bodies(
        &mut self,
        bodies: &[usize],
        lines: &[f64],
        dx: f64,
        dy: f64,
        dz: f64,
        ux: f64,
        uy: f64,
        uz: f64,
    ) -> Result<Vec<f64>> {
        not_yet("project_hlr_bodies")
    }

    /// The part of `h` above (or below) the plane `p[axis] = offset`. `out_faces` gets the outlines
    /// of the cut faces, seven numbers for each segment: which face, and both ends. `E0484` when
    /// the plane cuts nothing or lies on a face.
    pub fn section(
        &mut self,
        h: usize,
        axis: usize,
        offset: f64,
        keep_above: bool,
        out_faces: &mut Vec<f64>,
    ) -> Result<usize> {
        not_yet("section")
    }

    /// Whether that plane lies on a flat face of `h`.
    pub fn section_plane_on_face(&mut self, h: usize, axis: usize, offset: f64) -> Result<bool> {
        not_yet("section_plane_on_face")
    }

    /// The curves in which that plane cuts `h`.
    pub fn section_curves(&mut self, h: usize, axis: u8, offset: f64) -> Result<Vec<f64>> {
        not_yet("section_curves")
    }

    /// The outline of plate `h`, for cutting it out of a sheet.
    pub fn laser_profile(&mut self, h: usize) -> Result<Vec<f64>> {
        not_yet("laser_profile")
    }
}
