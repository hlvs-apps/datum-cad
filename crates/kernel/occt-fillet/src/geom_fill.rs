// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `GeomFill_ConstrainedFilling` of `occt-geomfill` on borders that are handles, as `ChFi3d` uses it for corners:
//! `Init` changes the parameters of the borders, and `ChFi3d` looks at them again afterwards.

use std::sync::Arc;

use occt_geom::{HSurface, Surface};
use occt_geomfill::coons;
use occt_topopebrep::Handle;

use crate::error::{Error, Result};

pub use occt_geomfill::coons::Boundary;

/// `occ::handle<GeomFill_Boundary>`.
pub type HBoundary = Handle<Boundary>;

/// `GeomFill_ConstrainedFilling`.
pub struct ConstrainedFilling(coons::ConstrainedFilling);

impl ConstrainedFilling {
    /// `GeomFill_ConstrainedFilling(MaxDeg, MaxSeg)`.
    pub fn new(max_deg: i32, max_seg: i32) -> Self {
        Self(coons::ConstrainedFilling::new(max_deg, max_seg))
    }

    /// `GeomFill_ConstrainedFilling::Init(B1, B2, B3, NoCheck = false)`.
    pub fn init3(&mut self, b1: &HBoundary, b2: &HBoundary, b3: &HBoundary, no_check: bool) -> Result<()> {
        let given = [b1, b2, b3];
        self.0.init3(given.map(|b| (*b.get()).clone()), no_check)?;
        self.give_back(&given);
        Ok(())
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
        let given = [b1, b2, b3, b4];
        self.0.init4(given.map(|b| (*b.get()).clone()), no_check)?;
        self.give_back(&given);
        Ok(())
    }

    fn give_back(&self, given: &[&HBoundary]) {
        for (i, b) in given.iter().enumerate() {
            if let Some(changed) = self.0.given(i) {
                b.set(changed.clone());
            }
        }
    }

    /// `GeomFill_ConstrainedFilling::Surface()`.
    pub fn surface(&self) -> Result<HSurface> {
        let s = self.0.surface().ok_or(Error::NotDone("GeomFill_ConstrainedFilling::Surface"))?;
        Ok(Arc::new(Surface::BSpline(s.clone())))
    }
}
