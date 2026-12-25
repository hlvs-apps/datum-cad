// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_CurveIterator.{hxx,cxx}`.

use std::ops::{Deref, DerefMut};

use occt_geom::geom2d::HCurve2d;
use occt_topo::{Orientation, State};

use super::interference_iterator::Matches;
use super::{HInterference, InterferenceIterator};
use crate::error::{Error, Result};

/// Goes through the interferences whose geometry is a curve.
#[derive(Clone, Debug)]
pub struct CurveIterator(InterferenceIterator);

impl Deref for CurveIterator {
    type Target = InterferenceIterator;
    fn deref(&self) -> &InterferenceIterator {
        &self.0
    }
}

impl DerefMut for CurveIterator {
    fn deref_mut(&mut self) -> &mut InterferenceIterator {
        &mut self.0
    }
}

impl CurveIterator {
    /// `TopOpeBRepDS_CurveIterator(L)`.
    pub fn new(l: &[HInterference]) -> Self {
        CurveIterator(InterferenceIterator::with_matches(l, Matches::Curves))
    }

    fn at(&self) -> Result<&HInterference> {
        self.0.value().ok_or(Error::NoSuchObject("TopOpeBRepDS_CurveIterator::Value"))
    }

    /// `Current()`: the index of the curve.
    pub fn current(&self) -> Result<i32> {
        Ok(self.at()?.get().geometry())
    }

    pub fn orientation(&self, s: State) -> Result<Orientation> {
        Ok(self.at()?.get().transition().orientation(s))
    }

    /// `PCurve()`. The C++ casts without a check: another class than `SurfaceCurveInterference` is an error here.
    pub fn pcurve(&self) -> Result<Option<HCurve2d>> {
        let i = self.at()?.get();
        let c = i.as_surface_curve().ok_or(Error::Program("TopOpeBRepDS_CurveIterator::PCurve"))?;
        Ok(c.pcurve().cloned())
    }

    /// Gives the current interference another curve, where the C++ changes the one it has.
    pub fn set_pcurve(&self, pc: HCurve2d) {
        if let Some(i) = self.0.value() {
            i.change(|i| {
                if let Some(c) = i.as_surface_curve_mut() {
                    c.set_pcurve(Some(pc));
                }
            });
        }
    }
}
