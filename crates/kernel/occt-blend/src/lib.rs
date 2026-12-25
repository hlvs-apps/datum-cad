// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1995-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! Port of OCCT 8.0.2 `ModelingAlgorithms/TKFillet/{Blend, BlendFunc, ChFiDS, ChFiKPart}`.

pub mod blend;
pub mod blend_func;
pub mod chfids;
pub mod chfikpart;
pub mod error;
pub mod linear;

pub use error::{Error, Result};
pub use occt_topopebrep::Handle;
