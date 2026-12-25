// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `TopoDSToStep_MakeGeometricCurveSet`.
#![allow(unused_variables, dead_code)] // Until the functions are ported.

use crate::entities::step_shape as ss;
use crate::entities::Ref;
use crate::error::{Result, StepError};
use crate::step_data::{StepFactors, StepModel};
use crate::transfer::FinderProcess;
use occt_topo::Shape;

/// `TopoDSToStep_MakeGeometricCurveSet`.
pub fn make_geometric_curve_set(
    model: &mut StepModel,
    s: &Shape,
    fp: &mut FinderProcess,
    factors: &StepFactors,
) -> Result<Option<Ref<ss::GeometricCurveSet>>> {
    Err(StepError::NotImplemented("TopoDSToStep_MakeGeometricCurveSet"))
}
