// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_SurfaceExplorer.{hxx,cxx}`.

use super::{DataStructure, Surface};
use crate::error::Result;

/// Goes through the surfaces of a data structure by their index.
#[derive(Debug)]
pub struct SurfaceExplorer<'a> {
    index: i32,
    max: i32,
    ds: &'a DataStructure,
    found: bool,
    find_keep: bool,
}

impl<'a> SurfaceExplorer<'a> {
    /// `TopOpeBRepDS_SurfaceExplorer(DS, FindOnlyKeep = true)`.
    pub fn new(ds: &'a DataStructure, find_only_keep: bool) -> Result<Self> {
        let mut e = Self { index: 1, max: ds.nb_surfaces(), ds, found: false, find_keep: find_only_keep };
        e.find()?;
        Ok(e)
    }

    /// `Init(DS, FindOnlyKeep = true)`.
    pub fn init(&mut self, ds: &'a DataStructure, find_only_keep: bool) -> Result<()> {
        *self = Self::new(ds, find_only_keep)?;
        Ok(())
    }

    fn find(&mut self) -> Result<()> {
        self.found = false;
        while self.index <= self.max {
            occt_parallel::tick();
            self.found = if self.find_keep { self.is_surface_keep(self.index)? } else { self.is_surface(self.index) };
            if self.found {
                break;
            }
            self.index += 1;
        }
        Ok(())
    }

    pub fn more(&self) -> bool {
        self.found
    }

    #[allow(clippy::should_implement_trait)]
    pub fn next(&mut self) -> Result<()> {
        self.index += 1;
        self.find()
    }

    /// `Surface()`: the current surface, an empty one past the end.
    pub fn surface(&self) -> Result<Surface> {
        if self.found {
            Ok(self.ds.surface(self.index))
        } else {
            Ok(Surface::default())
        }
    }

    /// `IsSurface(I)`.
    pub fn is_surface(&self, i: i32) -> bool {
        self.ds.is_surface_bound(i)
    }

    /// `IsSurfaceKeep(I)`.
    pub fn is_surface_keep(&self, i: i32) -> Result<bool> {
        Ok(self.is_surface(i) && self.ds.surface(i).keep())
    }

    /// `Surface(I)`: an empty one when there is none with this index.
    pub fn surface_at(&self, i: i32) -> Result<Surface> {
        if self.is_surface(i) {
            Ok(self.ds.surface(i))
        } else {
            Ok(Surface::default())
        }
    }

    /// `NbSurface()`: counts them, and leaves the explorer at its end.
    pub fn nb_surface(&mut self) -> Result<i32> {
        self.index = 1;
        self.max = self.ds.nb_surfaces();
        self.find()?;
        let mut n = 0;
        while self.more() {
            occt_parallel::tick();
            n += 1;
            self.next()?;
        }
        Ok(n)
    }

    pub fn index(&self) -> i32 {
        self.index
    }
}
