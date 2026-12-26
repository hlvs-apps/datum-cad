// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_CurveExplorer.{hxx,cxx}`.

use super::{Curve, DataStructure};
use crate::error::Result;

/// Goes through the curves of a data structure by their index.
#[derive(Debug)]
pub struct CurveExplorer<'a> {
    index: i32,
    max: i32,
    ds: &'a DataStructure,
    found: bool,
    find_keep: bool,
}

impl<'a> CurveExplorer<'a> {
    /// `TopOpeBRepDS_CurveExplorer(DS, FindOnlyKeep = true)`.
    pub fn new(ds: &'a DataStructure, find_only_keep: bool) -> Result<Self> {
        let mut e = Self { index: 1, max: ds.nb_curves(), ds, found: false, find_keep: find_only_keep };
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
            self.found = if self.find_keep { self.is_curve_keep(self.index)? } else { self.is_curve(self.index) };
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

    /// `Curve()`: the current curve, an empty one past the end.
    pub fn curve(&self) -> Result<Curve> {
        if self.found {
            Ok(self.ds.curve(self.index))
        } else {
            Ok(Curve::default())
        }
    }

    /// `IsCurve(I)`.
    pub fn is_curve(&self, i: i32) -> bool {
        self.ds.is_curve_bound(i)
    }

    /// `IsCurveKeep(I)`.
    pub fn is_curve_keep(&self, i: i32) -> Result<bool> {
        Ok(self.is_curve(i) && self.ds.curve(i).keep())
    }

    /// `Curve(I)`: an empty one when there is none with this index.
    pub fn curve_at(&self, i: i32) -> Result<Curve> {
        if self.is_curve(i) {
            Ok(self.ds.curve(i))
        } else {
            Ok(Curve::default())
        }
    }

    /// `NbCurve()`: counts them, and leaves the explorer at its end.
    pub fn nb_curve(&mut self) -> Result<i32> {
        self.index = 1;
        self.max = self.ds.nb_curves();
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
