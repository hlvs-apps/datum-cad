//! STEP files, written.
// Gone with the last function that is only declared.
#![allow(unused_variables)]

// For what is only declared here.
use occt_step as _;

use crate::context::OcctCtx;
use crate::error::{not_yet, Result};

impl OcctCtx {
    /// Writes a STEP file of `h`.
    pub fn write_step(&mut self, h: usize, path: &str) -> Result<()> {
        not_yet("write_step")
    }

    /// Writes compound `h` as a tree of named products: how many members each has, in the order of
    /// the tree, and the names, one on a line.
    pub fn write_step_named(
        &mut self,
        h: usize,
        counts: &[u32],
        names: &str,
        path: &str,
    ) -> Result<()> {
        not_yet("write_step_named")
    }

    /// Writes one product for each handle, named and coloured, in one assembly.
    pub fn write_step_assembly(
        &mut self,
        handles: &[usize],
        names: &str,
        rgb: &[f64],
        top_name: &str,
        path: &str,
    ) -> Result<()> {
        not_yet("write_step_assembly")
    }

    /// What a STEP file of `h` has to hold: solids, shells, faces, outlines of faces.
    pub fn step_contents(&self, h: usize) -> Result<Vec<u64>> {
        not_yet("step_contents")
    }
}
