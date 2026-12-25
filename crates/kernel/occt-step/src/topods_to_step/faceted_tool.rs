// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `TopoDSToStep_FacetedTool`.
#![allow(unused_variables, dead_code)] // Until the functions are ported.

use super::FacetedError;
use crate::error::{Result, StepError};
use occt_topo::Shape;

/// `TopoDSToStep_FacetedTool::CheckTopoDSShape`.
pub fn check_topods_shape(shape: &Shape) -> Result<std::result::Result<(), FacetedError>> {
    Err(StepError::NotImplemented("TopoDSToStep_FacetedTool::CheckTopoDSShape"))
}
