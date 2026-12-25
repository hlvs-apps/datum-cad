// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_CurvePointInterference.{hxx,cxx}`.

use super::{HInterference, Interference, InterferenceClass, Kind, Transition};
use crate::handle::Handle;

/// What `TopOpeBRepDS_CurvePointInterference` adds to the base class.
#[derive(Clone, Copy, Debug)]
pub struct CurvePointInterference {
    parameter: f64,
}

impl CurvePointInterference {
    /// `new TopOpeBRepDS_CurvePointInterference(T, ST, S, GT, G, P)`.
    #[allow(clippy::new_ret_no_self)]
    pub fn new(t: Transition, st: Kind, s: i32, gt: Kind, g: i32, p: f64) -> HInterference {
        let class = InterferenceClass::CurvePoint(CurvePointInterference { parameter: p });
        Handle::new(Interference::with_class(t, st, s, gt, g, class))
    }

    pub fn parameter(&self) -> f64 {
        self.parameter
    }

    /// `Parameter(P)`.
    pub fn set_parameter(&mut self, p: f64) {
        self.parameter = p;
    }
}
