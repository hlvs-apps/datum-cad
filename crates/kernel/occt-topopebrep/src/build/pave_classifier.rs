// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepBuild_PaveClassifier.{hxx,cxx}`.

use occt_topo::{Edge, Orientation, Shape, State};

use crate::build::{HLoop, LoopClassifier};
use crate::error::{Error, Result};

/// Compares vertices on an edge by their parameter and orientation.
#[derive(Clone, Debug)]
pub struct PaveClassifier {
    edge: Edge,
    edge_periodic: bool,
    first: f64,
    period: f64,
    same_parameters: bool,
    closed_vertices: bool,
    p1: f64,
    p2: f64,
    o1: Orientation,
    o2: Orientation,
    cas1: i32,
    cas2: i32,
}

impl PaveClassifier {
    /// `ClosedVertices(B)`.
    pub fn closed_vertices(&mut self, b: bool) {
        self.closed_vertices = b;
    }
}

impl LoopClassifier for PaveClassifier {
    /// `TopOpeBRepBuild_PaveClassifier::Compare`, TopOpeBRepBuild_PaveClassifier.cxx line 313.
    fn compare(&mut self, l1: &HLoop, l2: &HLoop) -> Result<State> {
        Err(Error::NotImplemented("TopOpeBRepBuild_PaveClassifier::Compare"))
    }
}

impl PaveClassifier {
    /// `TopOpeBRepBuild_PaveClassifier::TopOpeBRepBuild_PaveClassifier`, TopOpeBRepBuild_PaveClassifier.cxx line 35.
    pub fn new(e: &Shape) -> Result<Self> {
        Err(Error::NotImplemented("TopOpeBRepBuild_PaveClassifier::TopOpeBRepBuild_PaveClassifier"))
    }

    /// `TopOpeBRepBuild_PaveClassifier::CompareOnNonPeriodic`, TopOpeBRepBuild_PaveClassifier.cxx line 102.
    pub fn compare_on_non_periodic(&mut self) -> Result<State> {
        Err(Error::NotImplemented("TopOpeBRepBuild_PaveClassifier::CompareOnNonPeriodic"))
    }

    /// `TopOpeBRepBuild_PaveClassifier::AdjustCase`, TopOpeBRepBuild_PaveClassifier.cxx line 181.
    pub fn adjust_case(p1: f64, o: Orientation, first: f64, period: f64, tol: f64, cas: &mut i32) -> Result<f64> {
        Err(Error::NotImplemented("TopOpeBRepBuild_PaveClassifier::AdjustCase"))
    }

    /// `TopOpeBRepBuild_PaveClassifier::AdjustOnPeriodic`, TopOpeBRepBuild_PaveClassifier.cxx line 221.
    pub fn adjust_on_periodic(&mut self) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_PaveClassifier::AdjustOnPeriodic"))
    }

    /// `TopOpeBRepBuild_PaveClassifier::ToAdjustOnPeriodic`, TopOpeBRepBuild_PaveClassifier.cxx line 266.
    pub fn to_adjust_on_periodic(&self) -> Result<bool> {
        Err(Error::NotImplemented("TopOpeBRepBuild_PaveClassifier::ToAdjustOnPeriodic"))
    }

    /// `TopOpeBRepBuild_PaveClassifier::CompareOnPeriodic`, TopOpeBRepBuild_PaveClassifier.cxx line 274.
    pub fn compare_on_periodic(&mut self) -> Result<State> {
        Err(Error::NotImplemented("TopOpeBRepBuild_PaveClassifier::CompareOnPeriodic"))
    }

    /// `TopOpeBRepBuild_PaveClassifier::SetFirstParameter`, TopOpeBRepBuild_PaveClassifier.cxx line 366.
    pub fn set_first_parameter(&mut self, p: f64) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_PaveClassifier::SetFirstParameter"))
    }
}
