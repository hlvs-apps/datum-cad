// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_SurfaceCurveInterference.{hxx,cxx}`.

use occt_geom::geom2d::HCurve2d;

use super::{HInterference, Interference, InterferenceClass, Kind, Transition};
use crate::handle::Handle;

/// What `TopOpeBRepDS_SurfaceCurveInterference` adds to the base class.
#[derive(Clone, Debug, Default)]
pub struct SurfaceCurveInterference {
    pcurve: Option<HCurve2d>,
}

impl SurfaceCurveInterference {
    /// `new TopOpeBRepDS_SurfaceCurveInterference(T, ST, S, GT, G, PC)`.
    #[allow(clippy::new_ret_no_self)]
    pub fn new(t: Transition, st: Kind, s: i32, gt: Kind, g: i32, pc: Option<HCurve2d>) -> HInterference {
        let class = InterferenceClass::SurfaceCurve(SurfaceCurveInterference { pcurve: pc });
        Handle::new(Interference::with_class(t, st, s, gt, g, class))
    }

    /// `new TopOpeBRepDS_SurfaceCurveInterference(I)`: the base class part of `I`, without a curve.
    pub fn from_interference(i: &Interference) -> HInterference {
        let mut n = Interference::from_interference(i);
        n.set_class(InterferenceClass::SurfaceCurve(SurfaceCurveInterference::default()));
        Handle::new(n)
    }

    pub fn pcurve(&self) -> Option<&HCurve2d> {
        self.pcurve.as_ref()
    }

    /// `PCurve(PC)`.
    pub fn set_pcurve(&mut self, pc: Option<HCurve2d>) {
        self.pcurve = pc;
    }
}
