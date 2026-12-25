// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! GCPnts_TangentialDeflection (GCPnts_TangentialDeflection.cxx/.pxx, GCPnts_DistFunction) with the curve
//! interface of GCPnts_TCurveTypes.hxx: a private copy of occt-brepbuilder2's `gcpnts` modules `tangential` and
//! `curve`, for Extrema_Curve2dTool::DeflCurvIntervals. The copies should merge when GCPnts moves to a lower crate.
#![allow(dead_code)]

pub mod curve;
pub mod tangential;

pub use curve::{GcCurve, PolyFacts};
pub use tangential::TangentialDeflection;
