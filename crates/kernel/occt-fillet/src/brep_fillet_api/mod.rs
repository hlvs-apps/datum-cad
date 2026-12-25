// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `BRepFilletAPI`: fillets and chamfers for the one who only wants the new shape.
//!
//! `BRepFilletAPI_LocalOperation` is the trait [`LocalOperation`]. What `BRepFilletAPI_MakeFillet` and
//! `BRepFilletAPI_MakeChamfer` do in the same way (nearly all of it asks `ChFi3d_Builder`) are functions the trait
//! gives; each class adds what it has alone.

mod local_operation;
mod make_chamfer;
mod make_fillet;

pub use local_operation::{LocalOperation, MakeShape};
pub use make_chamfer::MakeChamfer;
pub use make_fillet::MakeFillet;
