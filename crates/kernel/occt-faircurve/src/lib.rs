// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1996-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! Port of OCCT 8.0.2 `ModelingAlgorithms/TKGeomAlgo/FairCurve`, as far as `FairCurve_Batten` needs it: the curve that a
//! batten takes when it is bent between two points, with given directions there.
//!
//! - [`Batten`] is `FairCurve_Batten`.
//! - `energy` has `FairCurve_Energy` and `FairCurve_EnergyOfBatten`, what the curve minimises.
//! - `distribution` has `FairCurve_DistributionOfTension` and `FairCurve_DistributionOfSagging`, the energy at one parameter.
//!
//! Not here: `FairCurve_MinimalVariation` with `FairCurve_EnergyOfMVC` and `FairCurve_DistributionOfJerk`.

#![allow(clippy::too_many_arguments, clippy::needless_range_loop, clippy::neg_cmp_op_on_partial_ord)]

mod batten;
mod distribution;
mod energy;
pub mod error;

pub use batten::{AnalysisCode, Batten};
pub use error::{Error, Result};
