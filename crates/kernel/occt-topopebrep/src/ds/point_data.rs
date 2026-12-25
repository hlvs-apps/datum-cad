// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_PointData.{hxx,cxx}`.

use super::{GeometryData, Point};

/// A point of the data structure and its interferences.
#[derive(Clone, Debug, Default)]
pub struct PointData {
    pub(crate) geometry: GeometryData,
    pub(crate) point: Point,
    s1: i32,
    s2: i32,
}

impl PointData {
    /// `TopOpeBRepDS_PointData(P)`.
    pub fn new(p: Point) -> Self {
        Self::with_shapes(p, 0, 0)
    }

    /// `TopOpeBRepDS_PointData(P, I1, I2)`.
    pub fn with_shapes(p: Point, i1: i32, i2: i32) -> Self {
        Self { geometry: GeometryData::new(), point: p, s1: i1, s2: i2 }
    }

    pub fn set_shapes(&mut self, i1: i32, i2: i32) {
        self.s1 = i1;
        self.s2 = i2;
    }

    /// `GetShapes(I1, I2)`.
    pub fn get_shapes(&self) -> (i32, i32) {
        (self.s1, self.s2)
    }
}
