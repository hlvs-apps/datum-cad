// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1995-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! Port of OCCT 8.0.2 `ModelingAlgorithms/TKFillet/{BRepBlend, ChFi3d, BRepFilletAPI}`.
//!
//! - [`chfi3d`]: `ChFi3d`, the builder of fillets and chamfers. Its module page says how the C++ types map.
//! - [`brep_fillet_api`]: `BRepFilletAPI_MakeFillet` and `BRepFilletAPI_MakeChamfer` on top of it.
//! - [`fillet_surf`]: `FilletSurf`, the surfaces of a fillet alone.
//! - [`brep_blend`]: `BRepBlend`, the walk that finds the contacts of a blend.
//! - [`geom_fill`], [`geom2d_hatch`]: classes of other packages of OCCT that `ChFi3d` calls and
//!   that have no crate yet.
//! - [`stand_in`]: what makes the fillets until `chfi3d` is ported. The crate root gives its `MakeFillet` and
//!   `MakeChamfer`.

#![allow(
    clippy::too_many_arguments,
    clippy::needless_range_loop,
    clippy::collapsible_else_if,
    clippy::collapsible_if,
    clippy::neg_cmp_op_on_partial_ord,
    clippy::type_complexity,
    clippy::many_single_char_names
)]

// Package `blend` still works on this module and clears its warnings; the line goes when its branch is merged.
#[allow(warnings, clippy::all)]
pub mod brep_blend;
pub mod brep_fillet_api;
pub mod chfi3d;
pub mod error;
pub mod fillet_surf;
pub mod geom2d_hatch;
pub mod geom_fill;
pub mod stand_in;

pub use stand_in::brep_fillet_api::{LocalOperation, MakeChamfer, MakeFillet};
pub use error::{Error, Result};
