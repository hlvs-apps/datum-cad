// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_SolidSurfaceInterference.{hxx,cxx}`.

use super::{HInterference, Interference, InterferenceClass, Kind, Transition};
use crate::handle::Handle;

/// `TopOpeBRepDS_SolidSurfaceInterference`: a class without members of its own.
pub struct SolidSurfaceInterference;

impl SolidSurfaceInterference {
    /// `new TopOpeBRepDS_SolidSurfaceInterference(T, ST, S, GT, G)`.
    #[allow(clippy::new_ret_no_self)]
    pub fn new(t: Transition, st: Kind, s: i32, gt: Kind, g: i32) -> HInterference {
        Handle::new(Interference::with_class(t, st, s, gt, g, InterferenceClass::SolidSurface))
    }
}
