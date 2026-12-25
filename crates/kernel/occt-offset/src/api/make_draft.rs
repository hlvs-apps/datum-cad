// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepOffsetAPI_MakeDraft.{hxx,cxx}`: a draft surface along a wire, from `BRepFill_Draft`.
//!
//! `BRepFill_Draft` is not ported, so every `perform_*` returns `NotImplemented`.

// The functions that are not ported do not read their arguments.
#![allow(unused_variables, dead_code)]

use occt_brepfill::enums::TransitionMode;
use occt_geom::HSurface;
use occt_gp::Dir;
use occt_topo::{Shape, Shell};

use crate::error::{Error::NotImplemented, Result};

/// `BRepOffsetAPI_MakeDraft`
pub struct MakeDraft {
    shape: Shape,
    dir: Dir,
    angle: f64,
    style: TransitionMode,
    angle_min: f64,
    angle_max: f64,
    is_internal: bool,
}

impl MakeDraft {
    /// `shape`: a wire, or a face or shell whose free border is taken. `angle` is in radians.
    pub fn new(shape: &Shape, dir: &Dir, angle: f64) -> Self {
        Self {
            shape: shape.clone(),
            dir: *dir,
            angle,
            style: TransitionMode::Right,
            angle_min: 0.01,
            angle_max: 3.0,
            is_internal: false,
        }
    }

    /// C++ defaults: `style` = Right, `angle_min` = 0.01, `angle_max` = 3.0.
    pub fn set_options(&mut self, style: TransitionMode, angle_min: f64, angle_max: f64) {
        self.style = style;
        self.angle_min = angle_min;
        self.angle_max = angle_max;
    }

    /// Whether the draft runs inwards. C++ default: false.
    pub fn set_draft(&mut self, is_internal: bool) {
        self.is_internal = is_internal;
    }

    /// `Perform(LengthMax)`
    pub fn perform_length(&mut self, length_max: f64) -> Result<()> {
        Err(NotImplemented("BRepFill_Draft::Perform"))
    }

    /// `Perform(Surface, KeepInsideSurface)`. C++ default: `keep_inside_surface` = true.
    pub fn perform_surface(&mut self, surface: &HSurface, keep_inside_surface: bool) -> Result<()> {
        Err(NotImplemented("BRepFill_Draft::Perform"))
    }

    /// `Perform(StopShape, KeepOutSide)`. C++ default: `keep_out_side` = true.
    pub fn perform_stop_shape(&mut self, stop_shape: &Shape, keep_out_side: bool) -> Result<()> {
        Err(NotImplemented("BRepFill_Draft::Perform"))
    }

    /// The draft surface without the bottom.
    pub fn shell(&self) -> Result<Shell> {
        Err(NotImplemented("BRepFill_Draft::Shell"))
    }

    /// The faces made from the edge or vertex `s`.
    pub fn generated(&mut self, s: &Shape) -> Result<&[Shape]> {
        Err(NotImplemented("BRepFill_Draft::Generated"))
    }
}
