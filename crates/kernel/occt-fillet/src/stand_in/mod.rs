// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! The fillets and chamfers that recognise shapes. They serve until the port in [`crate::chfi3d`] runs, and go with the
//! merge of its parts.

pub(crate) mod axisym_chamfer;
pub mod brep_fillet_api;
pub mod builder;
pub mod ch_builder;
pub mod fil_builder;
pub(crate) mod general_builder;
pub(crate) mod polyhedron_fillet;
pub(crate) mod rolling_ball;
pub mod solid_builder;

pub use builder::{search_sing, ChFi3dBuilder, FilletShape};
pub use ch_builder::ChFi3dChBuilder;
pub use fil_builder::ChFi3dFilBuilder;
pub use solid_builder::{classify_edge_concavity, ChamferEdgeSpec, FilletEdgeSpec, FilletHistory};
