// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_Surface.{hxx,cxx}`.

use occt_geom::HSurface;

/// A surface with its tolerance.
#[derive(Clone, Debug, Default)]
pub struct Surface {
    surface: Option<HSurface>,
    tolerance: f64,
    keep: bool,
}

impl Surface {
    /// `TopOpeBRepDS_Surface(P, T)`.
    pub fn new(s: Option<HSurface>, t: f64) -> Self {
        Self { surface: s, tolerance: t, keep: false }
    }

    pub fn assign(&mut self, other: &Surface) {
        *self = other.clone();
    }

    pub fn surface(&self) -> Option<&HSurface> {
        self.surface.as_ref()
    }

    pub fn tolerance(&self) -> f64 {
        self.tolerance
    }

    /// `Tolerance(theTol)`.
    pub fn set_tolerance(&mut self, t: f64) {
        self.tolerance = t;
    }

    pub fn keep(&self) -> bool {
        self.keep
    }

    pub fn change_keep(&mut self, b: bool) {
        self.keep = b;
    }
}
