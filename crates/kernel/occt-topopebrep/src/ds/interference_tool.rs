// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_InterferenceTool.{hxx,cxx}`: the functions of `TopOpeBRepDS_InterferenceTool` that `HBuilder` reaches

use super::EdgeVertexInterference;
use crate::ds::{Config, HInterference, Kind, Transition};
use crate::error::{Error, Result};

/// `MakeEdgeVertexInterference(Transition, EdgeI, VertexI, VertexIsBound, C, param)`.
pub fn make_edge_vertex_interference(
    t: Transition,
    edge_i: i32,
    vertex_i: i32,
    vertex_is_bound: bool,
    c: Config,
    param: f64,
) -> HInterference {
    EdgeVertexInterference::new(t, edge_i, vertex_i, vertex_is_bound, c, param)
}

/// `TopOpeBRepDS_InterferenceTool::MakeEdgeInterference`, TopOpeBRepDS_InterferenceTool.cxx line 29.
pub fn make_edge_interference(t: &Transition, sk: Kind, si: i32, gk: Kind, gi: i32, p: f64) -> Result<HInterference> {
    Err(Error::NotImplemented("TopOpeBRepDS_InterferenceTool::MakeEdgeInterference"))
}
