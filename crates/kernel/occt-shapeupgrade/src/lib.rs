// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Port of OCCT 8.0.2 TKShHealing/ShapeUpgrade
// Copyright (c) 1999-2014 OPEN CASCADE SAS
// Licensed under LGPL-2.1-only WITH OCCT-exception-1.0

//! Port of OCCT 8.0.2 `TKShHealing/ShapeUpgrade`:
//! - `ShapeUpgrade` static helpers (`c0_bspline_to_sequence_of_c1_bspline_curve_3d/2d`)
//! - `ShapeUpgrade_Tool`
//! - `ShapeUpgrade_SplitCurve`, `SplitCurve2d`, `SplitCurve2dContinuity`,
//!   `SplitCurve3d`, `SplitCurve3dContinuity`
//! - `ShapeUpgrade_SplitSurface`, `SplitSurfaceAngle`, `SplitSurfaceArea`,
//!   `SplitSurfaceContinuity`
//! - `ShapeUpgrade_EdgeDivide`, `ClosedEdgeDivide`
//! - `ShapeUpgrade_WireDivide`
//! - `ShapeUpgrade_FaceDivide`, `ClosedFaceDivide`, `FaceDivideArea`
//! - `ShapeUpgrade_ShapeDivide`, `ShapeDivideAngle`, `ShapeDivideArea`,
//!   `ShapeDivideClosed`, `ShapeDivideClosedEdges`, `ShapeDivideContinuity`
//! - `ShapeUpgrade_RemoveInternalWires`
//! - `ShapeUpgrade_UnifySameDomain` (with `BRepTools_History` tracking)
//!
//! See `docs/occt-shapeupgrade.md` for ported files, agreement numbers, quirks and follow-ups.

#![allow(
    clippy::needless_range_loop,
    clippy::neg_cmp_op_on_partial_ord,
    clippy::too_many_arguments,
    clippy::int_plus_one,
    clippy::manual_clamp,
    clippy::collapsible_match,
    clippy::collapsible_else_if,
    clippy::type_complexity,
    clippy::many_single_char_names,
    clippy::mutable_key_type
)]

pub mod error;
pub mod unify_same_domain;

pub use error::{Error, Result};
pub use unify_same_domain::UnifySameDomain;
