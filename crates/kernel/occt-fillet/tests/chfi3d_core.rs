// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `ChFi3d.cxx` and `ChFi3d_Builder_0.cxx` against OCCT.

#[path = "chfi3d_core/common.rs"]
mod common;
#[path = "chfi3d_core/topo.rs"]
mod topo;
#[path = "chfi3d_core/spine.rs"]
mod spine;
#[path = "chfi3d_core/geom.rs"]
mod geom;
#[path = "chfi3d_core/ds.rs"]
mod ds;
#[path = "chfi3d_core/below.rs"]
mod below;
