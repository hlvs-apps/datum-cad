// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `StepToTopoDS_GeometricTool`.
#![allow(unused_variables, dead_code)] // Until the functions are ported.

use crate::entities::step_geom as sg;
use crate::entities::step_shape as ss;
use crate::entities::Ref;
use crate::error::{Result, StepError};
use crate::step_data::StepModel;
use occt_geom::Curve;

/// `StepToTopoDS_GeometricTool::PCurve`.
pub fn pcurve(
    model: &StepModel,
    curve: Ref<sg::SurfaceCurve>,
    surface: Ref<sg::Surface>,
    last: i32,
) -> Result<(i32, Option<Ref<sg::Pcurve>>)> {
    Err(StepError::NotImplemented("StepToTopoDS_GeometricTool::PCurve"))
}

/// `StepToTopoDS_GeometricTool::IsSeamCurve`.
pub fn is_seam_curve(
    model: &StepModel,
    curve: Ref<sg::SurfaceCurve>,
    surface: Ref<sg::Surface>,
    edge: Ref<ss::Edge>,
    edge_loop: Ref<ss::EdgeLoop>,
) -> Result<bool> {
    Err(StepError::NotImplemented("StepToTopoDS_GeometricTool::IsSeamCurve"))
}

/// `StepToTopoDS_GeometricTool::IsLikeSeam`.
pub fn is_like_seam(
    model: &StepModel,
    curve: Ref<sg::SurfaceCurve>,
    surface: Ref<sg::Surface>,
    edge: Ref<ss::Edge>,
    edge_loop: Ref<ss::EdgeLoop>,
) -> Result<bool> {
    Err(StepError::NotImplemented("StepToTopoDS_GeometricTool::IsLikeSeam"))
}

/// The parameters may come back changed. `None`: they cannot be made to fit the curve.
/// `StepToTopoDS_GeometricTool::UpdateParam3d`.
pub fn update_param3d(curve: &Curve, w1: f64, w2: f64, preci: f64) -> Result<Option<(f64, f64)>> {
    Err(StepError::NotImplemented("StepToTopoDS_GeometricTool::UpdateParam3d"))
}
