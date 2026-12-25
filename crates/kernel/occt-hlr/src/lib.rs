// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1995-1999 Matra Datavision
// Copyright (c) 1999-2014 OPEN CASCADE SAS
//
// This file is part of Open CASCADE Technology software library.
// (Rust port, derived from OCCT 8.0.2 ModelingAlgorithms/TKHLR.)
//
// Licensed under LGPL-2.1-only WITH OCCT-exception-1.0.

//! Port of OCCT 8.0.2 `ModelingAlgorithms/TKHLR`:
//! - [`hlralgo`]: `HLRAlgo` (projection, hiding data structures, edge status/visibility intervals,
//!   polygonal hiding algorithm).
//! - [`contap`]: `Contap` (analytic and parametric contour/silhouette/outline finder).
//! - [`hlrtopobrep`]: `HLRTopoBRep` (a shape with its outlines and iso lines as edges).
//! - [`hlrbrep`]: `HLRBRep` (exact and polygonal hidden line removal, and its results as shapes).
//! - [`hlrappli`]: `HLRAppli` (outlines as edges in space).

#![allow(
    clippy::neg_cmp_op_on_partial_ord,
    clippy::needless_range_loop,
    clippy::too_many_arguments,
    clippy::collapsible_else_if,
    clippy::collapsible_if,
    clippy::type_complexity,
    clippy::approx_constant
)]

pub mod brep_top_adaptor;
pub mod contap;
pub mod error;
pub mod hlralgo;
pub mod hlrappli;
pub mod hlrbrep;
pub mod hlrtopobrep;

pub use error::{Error, Result};
