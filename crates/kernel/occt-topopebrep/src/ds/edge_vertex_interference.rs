// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_EdgeVertexInterference.{hxx,cxx}`.

use super::{Config, HInterference, Interference, InterferenceClass, Kind, ShapeShapeInterference, Transition};
use crate::handle::Handle;

/// What `TopOpeBRepDS_EdgeVertexInterference` adds to the base class.
#[derive(Clone, Copy, Debug)]
pub struct EdgeVertexInterference {
    base: ShapeShapeInterference,
    parameter: f64,
}

impl EdgeVertexInterference {
    /// `new TopOpeBRepDS_EdgeVertexInterference(T, ST, S, G, GIsBound, C, P)`.
    pub fn with_support_type(
        t: Transition,
        st: Kind,
        s: i32,
        g: i32,
        g_is_bound: bool,
        c: Config,
        p: f64,
    ) -> HInterference {
        let class = InterferenceClass::EdgeVertex(EdgeVertexInterference {
            base: ShapeShapeInterference::members(g_is_bound, c),
            parameter: p,
        });
        Handle::new(Interference::with_class(t, st, s, Kind::Vertex, g, class))
    }

    /// `new TopOpeBRepDS_EdgeVertexInterference(T, S, G, GIsBound, C, P)`: the support is an edge.
    #[allow(clippy::new_ret_no_self)]
    pub fn new(t: Transition, s: i32, g: i32, g_is_bound: bool, c: Config, p: f64) -> HInterference {
        Self::with_support_type(t, Kind::Edge, s, g, g_is_bound, c, p)
    }

    pub fn parameter(&self) -> f64 {
        self.parameter
    }

    /// `Parameter(P)`.
    pub fn set_parameter(&mut self, p: f64) {
        self.parameter = p;
    }

    pub(crate) fn shape_shape(&self) -> &ShapeShapeInterference {
        &self.base
    }

    pub(crate) fn shape_shape_mut(&mut self) -> &mut ShapeShapeInterference {
        &mut self.base
    }
}
