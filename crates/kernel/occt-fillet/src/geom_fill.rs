// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `GeomFill_Boundary`, its classes and `GeomFill_ConstrainedFilling` of `TKGeomAlgo`, as `ChFi3d` uses them for corners.
//!
//! Declared here because `occt-geomfill` does not have them yet: package `sweeps` ports them there. When it has, its
//! types take the place of these, and this file goes.

// For the functions that are not ported yet.
#![allow(dead_code, unused_variables)]

use occt_brepadaptor::{CurveAdaptor, CurveOnSurface};
use occt_geom::HSurface;
use occt_topopebrep::Handle;

use crate::error::{Error, Result};

/// `occ::handle<GeomFill_Boundary>`.
pub type HBoundary = Handle<Boundary>;

/// The curve of a `GeomFill_Boundary`: one of the two classes that `ChFi3d` makes.
#[derive(Clone, Debug)]
pub enum BoundaryCurve {
    /// `GeomFill_SimpleBound`: a curve in space.
    Simple(CurveAdaptor),
    /// `GeomFill_BoundWithSurf`: a curve on a surface, whose tangent planes the filling follows.
    WithSurf(Box<CurveOnSurface>),
}

/// `GeomFill_Boundary`.
#[derive(Clone, Debug)]
pub struct Boundary {
    pub curve: BoundaryCurve,
    pub tol3d: f64,
    pub tolang: f64,
}

impl Boundary {
    /// `new GeomFill_SimpleBound(Curve, Tol3d, Tolang)`.
    pub fn simple_bound(curve: CurveAdaptor, tol3d: f64, tolang: f64) -> HBoundary {
        Handle::new(Self { curve: BoundaryCurve::Simple(curve), tol3d, tolang })
    }

    /// `new GeomFill_BoundWithSurf(CurveOnSurf, Tol3d, Tolang)`.
    pub fn bound_with_surf(curve: CurveOnSurface, tol3d: f64, tolang: f64) -> HBoundary {
        Handle::new(Self { curve: BoundaryCurve::WithSurf(Box::new(curve)), tol3d, tolang })
    }
}

/// `GeomFill_ConstrainedFilling`.
#[derive(Clone, Debug)]
pub struct ConstrainedFilling {
    max_deg: i32,
    max_seg: i32,
}

impl ConstrainedFilling {
    /// `GeomFill_ConstrainedFilling(MaxDeg, MaxSeg)`.
    pub fn new(max_deg: i32, max_seg: i32) -> Self {
        Self { max_deg, max_seg }
    }

    /// `GeomFill_ConstrainedFilling::Init(B1, B2, B3, NoCheck = false)`.
    pub fn init3(&mut self, b1: &HBoundary, b2: &HBoundary, b3: &HBoundary, no_check: bool) -> Result<()> {
        Err(Error::NotImplemented("GeomFill_ConstrainedFilling::Init"))
    }

    /// `GeomFill_ConstrainedFilling::Init(B1, B2, B3, B4, NoCheck = false)`.
    pub fn init4(
        &mut self,
        b1: &HBoundary,
        b2: &HBoundary,
        b3: &HBoundary,
        b4: &HBoundary,
        no_check: bool,
    ) -> Result<()> {
        Err(Error::NotImplemented("GeomFill_ConstrainedFilling::Init"))
    }

    /// `GeomFill_ConstrainedFilling::Surface()`.
    pub fn surface(&self) -> Result<HSurface> {
        Err(Error::NotImplemented("GeomFill_ConstrainedFilling::Surface"))
    }
}
