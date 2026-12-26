// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_PointExplorer.{hxx,cxx}`.

use super::{DataStructure, Point};
use crate::error::Result;

/// Goes through the points of a data structure by their index.
#[derive(Debug)]
pub struct PointExplorer<'a> {
    index: i32,
    max: i32,
    ds: &'a DataStructure,
    found: bool,
    find_keep: bool,
}

impl<'a> PointExplorer<'a> {
    /// `TopOpeBRepDS_PointExplorer(DS, FindOnlyKeep = true)`.
    pub fn new(ds: &'a DataStructure, find_only_keep: bool) -> Result<Self> {
        let mut e = Self { index: 1, max: ds.nb_points(), ds, found: false, find_keep: find_only_keep };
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
            self.found = if self.find_keep { self.is_point_keep(self.index)? } else { self.is_point(self.index) };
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

    /// `Point()`: the current point, an empty one past the end.
    pub fn point(&self) -> Result<Point> {
        if self.found {
            self.ds.point(self.index)
        } else {
            Ok(Point::default())
        }
    }

    /// `IsPoint(I)`.
    pub fn is_point(&self, i: i32) -> bool {
        self.ds.is_point_bound(i)
    }

    /// `IsPointKeep(I)`.
    pub fn is_point_keep(&self, i: i32) -> Result<bool> {
        Ok(self.is_point(i) && self.ds.point(i)?.keep())
    }

    /// `Point(I)`: an empty one when there is none with this index.
    pub fn point_at(&self, i: i32) -> Result<Point> {
        if self.is_point(i) {
            self.ds.point(i)
        } else {
            Ok(Point::default())
        }
    }

    /// `NbPoint()`: counts them, and leaves the explorer at its end.
    pub fn nb_point(&mut self) -> Result<i32> {
        self.index = 1;
        self.max = self.ds.nb_points();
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
