// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of OCCT 8.0.2 `ModelingAlgorithms/TKBO/BRepAlgoAPI/BRepAlgoAPI_Defeaturing.{hxx,cxx}`.
//! Licensed under LGPL-2.1-only WITH OCCT-exception-1.0.

use std::ops::{Deref, DerefMut};

use occt_topo::Shape;

use crate::bopalgo::RemoveFeatures;
use crate::brepalgoapi::builder_algo::BuilderAlgo;

/// Removes features (holes, bosses, rounds, bevels, grooves, slots, flats) from solids (`BRepAlgoAPI_Defeaturing`). The
/// options and the result are those of `BuilderAlgo`.
#[derive(Default)]
pub struct Defeaturing {
    base: BuilderAlgo,
    input_shape: Shape,
    faces_to_remove: Vec<Shape>,
}

impl Deref for Defeaturing {
    type Target = BuilderAlgo;
    fn deref(&self) -> &BuilderAlgo {
        &self.base
    }
}

impl DerefMut for Defeaturing {
    fn deref_mut(&mut self) -> &mut BuilderAlgo {
        &mut self.base
    }
}

impl Defeaturing {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn set_shape(&mut self, shape: Shape) {
        self.input_shape = shape;
    }

    pub fn input_shape(&self) -> &Shape {
        &self.input_shape
    }

    /// Adds a face, or a compound or shell of faces, to remove.
    pub fn add_face_to_remove(&mut self, face: impl Into<Shape>) {
        self.faces_to_remove.push(face.into());
    }

    pub fn add_faces_to_remove<I, S>(&mut self, faces: I)
    where
        I: IntoIterator<Item = S>,
        S: Into<Shape>,
    {
        self.faces_to_remove.extend(faces.into_iter().map(Into::into));
    }

    pub fn faces_to_remove(&self) -> &[Shape] {
        &self.faces_to_remove
    }

    pub fn build(&mut self) {
        self.base.clear();
        let mut rf = RemoveFeatures::new();
        rf.set_shape(self.input_shape.clone());
        rf.add_faces_to_remove(self.faces_to_remove.iter().cloned());
        self.base.set_options_of_features(&mut rf);
        rf.perform();
        self.base.report_mut().merge(rf.report());
        if !rf.has_errors() {
            self.base.set_result(rf.shape().clone(), rf.history().cloned());
        }
    }
}
