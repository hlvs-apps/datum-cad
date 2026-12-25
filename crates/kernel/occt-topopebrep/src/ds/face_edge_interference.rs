// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_FaceEdgeInterference.{hxx,cxx}`.

use super::{Config, HInterference, Interference, InterferenceClass, Kind, ShapeShapeInterference, Transition};
use crate::handle::Handle;

/// `TopOpeBRepDS_FaceEdgeInterference`: a `ShapeShapeInterference` of an edge on a face, without members of its own.
pub struct FaceEdgeInterference;

impl FaceEdgeInterference {
    /// `new TopOpeBRepDS_FaceEdgeInterference(T, S, G, GIsBound, C)`.
    #[allow(clippy::new_ret_no_self)]
    pub fn new(t: Transition, s: i32, g: i32, g_is_bound: bool, c: Config) -> HInterference {
        let class = InterferenceClass::FaceEdge(ShapeShapeInterference::members(g_is_bound, c));
        Handle::new(Interference::with_class(t, Kind::Face, s, Kind::Edge, g, class))
    }
}
