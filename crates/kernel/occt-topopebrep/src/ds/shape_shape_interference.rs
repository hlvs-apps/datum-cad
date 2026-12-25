// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_ShapeShapeInterference.{hxx,cxx}`.

use super::{Config, HInterference, Interference, InterferenceClass, Kind, Transition};
use crate::handle::Handle;

/// What `TopOpeBRepDS_ShapeShapeInterference` adds to the base class.
#[derive(Clone, Copy, Debug)]
pub struct ShapeShapeInterference {
    g_bound: bool,
    config: Config,
}

impl ShapeShapeInterference {
    /// `new TopOpeBRepDS_ShapeShapeInterference(T, ST, S, GT, G, GBound, C)`.
    #[allow(clippy::new_ret_no_self)]
    pub fn new(t: Transition, st: Kind, s: i32, gt: Kind, g: i32, g_bound: bool, c: Config) -> HInterference {
        let class = InterferenceClass::ShapeShape(Self::members(g_bound, c));
        Handle::new(Interference::with_class(t, st, s, gt, g, class))
    }

    pub(crate) fn members(g_bound: bool, config: Config) -> Self {
        Self { g_bound, config }
    }

    pub fn config(&self) -> Config {
        self.config
    }

    pub fn g_bound(&self) -> bool {
        self.g_bound
    }

    pub fn set_g_bound(&mut self, b: bool) {
        self.g_bound = b;
    }
}
