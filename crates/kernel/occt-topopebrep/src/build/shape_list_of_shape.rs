// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepBuild_ShapeListOfShape.{hxx,cxx}`.

use occt_topo::Shape;

/// A shape and a list of shapes that belongs to it.
#[derive(Clone, Debug, Default)]
pub struct ShapeListOfShape {
    list: Vec<Shape>,
    shape: Shape,
}

impl ShapeListOfShape {
    /// `TopOpeBRepBuild_ShapeListOfShape(S)`.
    pub fn new(s: &Shape) -> Self {
        Self::with_list(s, &[])
    }

    /// `TopOpeBRepBuild_ShapeListOfShape(S, L)`.
    pub fn with_list(s: &Shape, l: &[Shape]) -> Self {
        Self { list: l.to_vec(), shape: s.clone() }
    }

    pub fn list(&self) -> &Vec<Shape> {
        &self.list
    }

    pub fn change_list(&mut self) -> &mut Vec<Shape> {
        &mut self.list
    }

    pub fn shape(&self) -> &Shape {
        &self.shape
    }

    pub fn change_shape(&mut self) -> &mut Shape {
        &mut self.shape
    }
}
