// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_SurfaceIterator.{hxx,cxx}`.

use std::ops::{Deref, DerefMut};

use occt_topo::{Orientation, State};

use super::{HInterference, InterferenceIterator, Kind};
use crate::error::{Error, Result};

/// Goes through the interferences whose geometry is a surface.
#[derive(Clone, Debug)]
pub struct SurfaceIterator(InterferenceIterator);

impl Deref for SurfaceIterator {
    type Target = InterferenceIterator;
    fn deref(&self) -> &InterferenceIterator {
        &self.0
    }
}

impl DerefMut for SurfaceIterator {
    fn deref_mut(&mut self) -> &mut InterferenceIterator {
        &mut self.0
    }
}

impl SurfaceIterator {
    /// `TopOpeBRepDS_SurfaceIterator(L)`. As in the C++, the first interference of the list is not looked at: the
    /// kind to match is set after the base class has stopped at it.
    pub fn new(l: &[HInterference]) -> Self {
        let mut it = InterferenceIterator::new(l);
        it.geometry_kind(Kind::Surface);
        SurfaceIterator(it)
    }

    fn at(&self) -> Result<&HInterference> {
        self.0.value().ok_or(Error::NoSuchObject("TopOpeBRepDS_SurfaceIterator::Value"))
    }

    /// `Current()`: the index of the surface.
    pub fn current(&self) -> Result<i32> {
        Ok(self.at()?.get().geometry())
    }

    pub fn orientation(&self, s: State) -> Result<Orientation> {
        Ok(self.at()?.get().transition().orientation(s))
    }
}
