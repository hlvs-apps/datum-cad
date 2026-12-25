// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_Point.{hxx,cxx}`.

use occt_gp::Pnt;
use occt_topo::Shape;

use crate::error::Result;
use crate::tool::shape_tool;

/// A point with its tolerance.
#[derive(Clone, Copy, Debug)]
pub struct Point {
    point: Pnt,
    tolerance: f64,
    keep: bool,
}

impl Default for Point {
    /// `TopOpeBRepDS_Point()`. The C++ leaves the tolerance unwritten.
    fn default() -> Self {
        Self { point: Pnt::default(), tolerance: 0.0, keep: true }
    }
}

impl Point {
    /// `TopOpeBRepDS_Point(P, T)`.
    pub fn new(p: Pnt, t: f64) -> Self {
        Self { point: p, tolerance: t, keep: true }
    }

    /// `TopOpeBRepDS_Point(S)`: the point of a vertex. The C++ leaves `Keep` unwritten.
    pub fn from_shape(s: &Shape) -> Result<Self> {
        Ok(Self::new(shape_tool::pnt(s)?, shape_tool::tolerance(s)?))
    }

    pub fn is_equal(&self, other: &Point) -> bool {
        let t = self.tolerance.max(other.tolerance);
        self.point.is_equal(&other.point, t)
    }

    pub fn point(&self) -> &Pnt {
        &self.point
    }

    pub fn change_point(&mut self) -> &mut Pnt {
        &mut self.point
    }

    pub fn tolerance(&self) -> f64 {
        self.tolerance
    }

    /// `Tolerance(Tol)`.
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
