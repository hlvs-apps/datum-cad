// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepTool_SolidClassifier.{hxx,cxx}`.

use occt_gp::Pnt;
use occt_topo::{IndexedDataMapOfShape, Shell, Solid, State};

use crate::error::{Error, Result};

/// Classifies points against solids and shells, with a classifier for each shape it has seen.
pub struct SolidClassifier {
    shape_classifier_map: IndexedDataMapOfShape<occt_classify::brep_class3d::SolidClassifier>,
    state: State,
    shell: Shell,
    solid: Solid,
}

impl Default for SolidClassifier {
    /// `TopOpeBRepTool_SolidClassifier()`.
    fn default() -> Self {
        Self {
            shape_classifier_map: IndexedDataMapOfShape::new(),
            state: State::Unknown,
            shell: Shell::default(),
            solid: Solid::default(),
        }
    }
}

impl SolidClassifier {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn clear(&mut self) {
        self.shape_classifier_map.clear();
    }

    pub fn state(&self) -> State {
        self.state
    }
}

impl SolidClassifier {
    /// `TopOpeBRepTool_SolidClassifier::LoadSolid`, TopOpeBRepTool_SolidClassifier.cxx line 47.
    pub fn load_solid(&mut self, sol: &Solid) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepTool_SolidClassifier::LoadSolid"))
    }

    /// `TopOpeBRepTool_SolidClassifier::LoadShell`, TopOpeBRepTool_SolidClassifier.cxx line 64.
    pub fn load_shell(&mut self, she: &Shell) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepTool_SolidClassifier::LoadShell"))
    }

    /// `TopOpeBRepTool_SolidClassifier::Classify`, TopOpeBRepTool_SolidClassifier.cxx line 99.
    pub fn classify_in_solid(&mut self, sol: &Solid, p: &Pnt, tol: f64) -> Result<State> {
        Err(Error::NotImplemented("TopOpeBRepTool_SolidClassifier::Classify"))
    }

    /// `TopOpeBRepTool_SolidClassifier::Classify`, TopOpeBRepTool_SolidClassifier.cxx line 164.
    pub fn classify_in_shell(&mut self, she: &Shell, p: &Pnt, tol: f64) -> Result<State> {
        Err(Error::NotImplemented("TopOpeBRepTool_SolidClassifier::Classify"))
    }
}
