// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepTool_SolidClassifier.{hxx,cxx}`.

use occt_classify::brep_class3d;
use occt_gp::Pnt;
use occt_topo::{Builder, IndexedDataMapOfShape, Orientation, Shape, Shell, Solid, State};

use crate::error::Result;

/// Classifies points against solids and shells, with a classifier for each shape it has seen.
pub struct SolidClassifier {
    shape_classifier_map: IndexedDataMapOfShape<brep_class3d::SolidClassifier>,
    state: State,
}

impl Default for SolidClassifier {
    /// `TopOpeBRepTool_SolidClassifier()`.
    fn default() -> Self {
        Self { shape_classifier_map: IndexedDataMapOfShape::new(), state: State::Unknown }
    }
}

impl SolidClassifier {
    pub fn new() -> Self {
        Self::default()
    }

    /// `Clear()`.
    pub fn clear(&mut self) {
        self.shape_classifier_map.clear();
        self.state = State::Unknown;
    }

    pub fn state(&self) -> State {
        self.state
    }

    /// The index in the map of the classifier for the solid `sol`, which is kept for the shape `key`.
    fn load(&mut self, key: &Shape, sol: impl FnOnce() -> Result<Solid>) -> Result<usize> {
        let i = self.shape_classifier_map.find_index(key);
        if i != 0 {
            return Ok(i);
        }
        Ok(self.shape_classifier_map.add(key, brep_class3d::SolidClassifier::new(sol()?.as_shape())?))
    }

    /// `LoadSolid(SOL)`: makes the classifier of the solid, if there is none yet. Gives its place in the map.
    pub fn load_solid(&mut self, sol: &Solid) -> Result<usize> {
        self.load(sol, || Ok(sol.clone()))
    }

    /// `LoadShell(SHE)`: makes the classifier of a solid with this shell, if there is none yet.
    pub fn load_shell(&mut self, she: &Shell) -> Result<usize> {
        self.load(she, || {
            let sol = Builder.make_solid();
            Builder.add(&sol, she)?;
            Ok(sol)
        })
    }

    /// `Classify(SOL, P, Tol)`: where the nearest face is EXTERNAL or INTERNAL, its orientation decides.
    pub fn classify_in_solid(&mut self, sol: &Solid, p: &Pnt, tol: f64) -> Result<State> {
        self.state = State::Unknown;
        let i = self.load_solid(sol)?;
        let c = self.shape_classifier_map.change_from_index(i);
        c.perform(p, tol)?;
        self.state = c.state();
        if self.state != State::On {
            match c.face().map(|f| f.orientation()) {
                Some(Orientation::External) => self.state = State::Out,
                Some(Orientation::Internal) => self.state = State::In,
                _ => {}
            }
        }
        Ok(self.state)
    }

    /// `Classify(SHE, P, Tol)`.
    pub fn classify_in_shell(&mut self, she: &Shell, p: &Pnt, tol: f64) -> Result<State> {
        self.state = State::Unknown;
        let i = self.load_shell(she)?;
        let c = self.shape_classifier_map.change_from_index(i);
        c.perform(p, tol)?;
        self.state = c.state();
        Ok(self.state)
    }
}
