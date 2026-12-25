// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepOffsetAPI_MakeDraft`.

use occt_geom::HSurface;
use occt_gp::Dir;
use occt_topo::topods::{Shape, Shell};

use crate::draft::Draft;
use crate::enums::{TransitionMode, TransitionStyle};
use crate::Result;

/// `BRepOffsetAPI_MakeDraft`.
pub struct MakeDraft {
    draft: Draft,
}

impl MakeDraft {
    pub fn new(shape: &Shape, dir: &Dir, angle: f64) -> Result<Self> {
        Ok(Self { draft: Draft::new(shape, dir, angle)? })
    }

    /// `SetOptions`: corners are right unless they are asked to be round.
    pub fn set_options(&mut self, style: TransitionMode, angle_min: f64, angle_max: f64) {
        let style = if style == TransitionMode::Round { TransitionStyle::Round } else { TransitionStyle::Right };
        self.draft.set_options(style, angle_min, angle_max);
    }

    pub fn set_draft(&mut self, is_internal: bool) {
        self.draft.set_draft(is_internal);
    }

    pub fn perform_length(&mut self, length_max: f64) -> Result<()> {
        self.draft.perform_length(length_max)
    }

    pub fn perform_surface(&mut self, surface: &HSurface, keep_inside_surface: bool) -> Result<()> {
        self.draft.perform_surface(surface, keep_inside_surface)
    }

    pub fn perform_shape(&mut self, stop_shape: &Shape, keep_outside: bool) -> Result<()> {
        self.draft.perform_shape(stop_shape, keep_outside)
    }

    pub fn is_done(&self) -> bool {
        self.draft.is_done()
    }

    pub fn shape(&self) -> &Shape {
        self.draft.shape()
    }

    pub fn shell(&self) -> &Shell {
        self.draft.shell()
    }

    pub fn generated(&self, s: &Shape) -> Result<Option<Shape>> {
        self.draft.generated(s)
    }
}
