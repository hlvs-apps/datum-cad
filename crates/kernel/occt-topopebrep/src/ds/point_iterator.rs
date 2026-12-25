// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_PointIterator.{hxx,cxx}`.

use std::ops::{Deref, DerefMut};

use occt_topo::{Orientation, State};

use super::interference_iterator::Matches;
use super::{Config, HInterference, InterferenceClass, InterferenceIterator, Kind};
use crate::error::{Error, Result};

/// Goes through the interferences whose geometry is a point or a vertex.
#[derive(Clone, Debug)]
pub struct PointIterator(InterferenceIterator);

impl Deref for PointIterator {
    type Target = InterferenceIterator;
    fn deref(&self) -> &InterferenceIterator {
        &self.0
    }
}

impl DerefMut for PointIterator {
    fn deref_mut(&mut self) -> &mut InterferenceIterator {
        &mut self.0
    }
}

impl PointIterator {
    /// `TopOpeBRepDS_PointIterator(L)`.
    pub fn new(l: &[HInterference]) -> Self {
        PointIterator(InterferenceIterator::with_matches(l, Matches::PointsAndVertices))
    }

    fn at(&self) -> Result<&HInterference> {
        self.0.value().ok_or(Error::NoSuchObject("TopOpeBRepDS_PointIterator::Value"))
    }

    /// `Current()`: the index of the point or vertex.
    pub fn current(&self) -> Result<i32> {
        Ok(self.at()?.get().geometry())
    }

    pub fn orientation(&self, s: State) -> Result<Orientation> {
        Ok(self.at()?.get().transition().orientation(s))
    }

    pub fn parameter(&self) -> Result<f64> {
        match self.at()?.get().class() {
            InterferenceClass::CurvePoint(c) => Ok(c.parameter()),
            InterferenceClass::EdgeVertex(c) => Ok(c.parameter()),
            _ => Err(Error::Program("TopOpeBRepDS_PointIterator::Parameter()")),
        }
    }

    pub fn is_vertex(&self) -> Result<bool> {
        Ok(self.at()?.get().geometry_type() == Kind::Vertex)
    }

    pub fn is_point(&self) -> Result<bool> {
        Ok(self.at()?.get().geometry_type() == Kind::Point)
    }

    pub fn diff_oriented(&self) -> Result<bool> {
        match self.at()?.get().as_edge_vertex() {
            Some(c) => Ok(c.shape_shape().config() == Config::DiffOriented),
            None => Err(Error::Program("TopOpeBRepDS_PointIterator::DiffOriented()")),
        }
    }

    pub fn same_oriented(&self) -> Result<bool> {
        match self.at()?.get().as_edge_vertex() {
            Some(c) => Ok(c.shape_shape().config() == Config::SameOriented),
            None => Err(Error::Program("TopOpeBRepDS_PointIterator::SameOriented()")),
        }
    }

    /// `Support()` of the current interference; it hides the filter of the base class.
    pub fn current_support(&self) -> Result<i32> {
        Ok(self.at()?.get().support())
    }
}
