// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepTool_ShapeClassifier.{hxx,cxx}`.

use occt_gp::{Pnt, Pnt2d};
use occt_topo::{Edge, Face, IndexedMapOfShape, Shape, State};

use crate::error::{Error, Result};
use crate::tool::SolidClassifier;

/// Classifies a shape against a reference shape, with a point of it that avoids given shapes.
pub struct ShapeClassifier {
    s: Shape,
    ref_: Shape,
    av_s: Shape,
    /// The C++ keeps a pointer to the list.
    p_av_ls: Option<Vec<Shape>>,
    map_av_s: IndexedMapOfShape,
    mre: IndexedMapOfShape,
    mre_n: i32,
    mre_done: bool,
    state: State,
    edge: Edge,
    face: Face,
    p3d_def: bool,
    p3d: Pnt,
    p2d_def: bool,
    p2d: Pnt2d,
    solid_classifier: SolidClassifier,
    same_domain: i32,
}

impl std::fmt::Debug for ShapeClassifier {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("ShapeClassifier").field("ref", &self.ref_).field("state", &self.state).finish_non_exhaustive()
    }
}

impl Default for ShapeClassifier {
    /// `TopOpeBRepTool_ShapeClassifier()`.
    fn default() -> Self {
        Self {
            s: Shape::default(),
            ref_: Shape::default(),
            av_s: Shape::default(),
            p_av_ls: None,
            map_av_s: IndexedMapOfShape::new(),
            mre: IndexedMapOfShape::new(),
            mre_n: 0,
            mre_done: false,
            state: State::Unknown,
            edge: Edge::default(),
            face: Face::default(),
            p3d_def: false,
            p3d: Pnt::default(),
            p2d_def: false,
            p2d: Pnt2d::default(),
            solid_classifier: SolidClassifier::new(),
            same_domain: 0,
        }
    }
}

impl ShapeClassifier {
    pub fn new() -> Self {
        Self::default()
    }

    /// `SameDomain()`.
    pub fn same_domain(&self) -> i32 {
        self.same_domain
    }

    /// `SameDomain(samedomain)`.
    pub fn set_same_domain(&mut self, same_domain: i32) {
        self.same_domain = same_domain;
    }

    pub fn change_solid_classifier(&mut self) -> &mut SolidClassifier {
        &mut self.solid_classifier
    }

    pub fn state(&self) -> State {
        self.state
    }

    /// `P2D()`.
    pub fn p2d(&self) -> &Pnt2d {
        &self.p2d
    }

    /// `P3D()`.
    pub fn p3d(&self) -> &Pnt {
        &self.p3d
    }

    /// `HasAvLS()`.
    pub fn has_av_ls(&self) -> bool {
        self.p_av_ls.as_ref().is_some_and(|l| !l.is_empty())
    }
}

impl ShapeClassifier {
    /// `TopOpeBRepTool_ShapeClassifier::ClearCurrent`, TopOpeBRepTool_ShapeClassifier.cxx line 78.
    pub fn clear_current(&mut self) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepTool_ShapeClassifier::ClearCurrent"))
    }

    /// `TopOpeBRepTool_ShapeClassifier::SetReference`, TopOpeBRepTool_ShapeClassifier.cxx line 110.
    pub fn set_reference(&mut self, s_ref: &Shape) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepTool_ShapeClassifier::SetReference"))
    }

    /// `TopOpeBRepTool_ShapeClassifier::MapRef`, TopOpeBRepTool_ShapeClassifier.cxx line 118.
    pub fn map_ref(&mut self) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepTool_ShapeClassifier::MapRef"))
    }

    /// `TopOpeBRepTool_ShapeClassifier::StateShapeShape`, TopOpeBRepTool_ShapeClassifier.cxx line 143.
    /// C++ defaults: `samedomain = 0`.
    pub fn state_shape_shape(&mut self, s: &Shape, s_ref: &Shape, samedomain: i32) -> Result<State> {
        Err(Error::NotImplemented("TopOpeBRepTool_ShapeClassifier::StateShapeShape"))
    }

    /// `TopOpeBRepTool_ShapeClassifier::StateShapeShape`, TopOpeBRepTool_ShapeClassifier.cxx line 159.
    pub fn state_shape_shape_avoiding(&mut self, s: &Shape, av_s: &Shape, s_ref: &Shape) -> Result<State> {
        Err(Error::NotImplemented("TopOpeBRepTool_ShapeClassifier::StateShapeShape"))
    }

    /// `TopOpeBRepTool_ShapeClassifier::StateShapeShape`, TopOpeBRepTool_ShapeClassifier.cxx line 174.
    pub fn state_shape_shape_avoiding_list(&mut self, s: &Shape, av_ls: &[Shape], s_ref: &Shape) -> Result<State> {
        Err(Error::NotImplemented("TopOpeBRepTool_ShapeClassifier::StateShapeShape"))
    }

    /// `TopOpeBRepTool_ShapeClassifier::StateShapeReference`, TopOpeBRepTool_ShapeClassifier.cxx line 190.
    pub fn state_shape_reference(&mut self, s: &Shape, av_s: &Shape) -> Result<State> {
        Err(Error::NotImplemented("TopOpeBRepTool_ShapeClassifier::StateShapeReference"))
    }

    /// `TopOpeBRepTool_ShapeClassifier::StateShapeReference`, TopOpeBRepTool_ShapeClassifier.cxx line 202.
    pub fn state_shape_reference_avoiding_list(&mut self, s: &Shape, av_ls: &[Shape]) -> Result<State> {
        Err(Error::NotImplemented("TopOpeBRepTool_ShapeClassifier::StateShapeReference"))
    }

    /// `TopOpeBRepTool_ShapeClassifier::FindEdge`, TopOpeBRepTool_ShapeClassifier.cxx line 222.
    pub fn find_edge(&mut self) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepTool_ShapeClassifier::FindEdge"))
    }

    /// `TopOpeBRepTool_ShapeClassifier::FindEdge`, TopOpeBRepTool_ShapeClassifier.cxx line 241.
    pub fn find_edge_of(&mut self, s: &Shape) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepTool_ShapeClassifier::FindEdge"))
    }

    /// `TopOpeBRepTool_ShapeClassifier::FindFace`, TopOpeBRepTool_ShapeClassifier.cxx line 289.
    pub fn find_face(&mut self, s: &Shape) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepTool_ShapeClassifier::FindFace"))
    }

    /// `TopOpeBRepTool_ShapeClassifier::Perform`, TopOpeBRepTool_ShapeClassifier.cxx line 318.
    pub fn perform(&mut self) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepTool_ShapeClassifier::Perform"))
    }

    /// `TopOpeBRepTool_ShapeClassifier::StateEdgeReference`, TopOpeBRepTool_ShapeClassifier.cxx line 487.
    pub fn state_edge_reference(&mut self) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepTool_ShapeClassifier::StateEdgeReference"))
    }

    /// `TopOpeBRepTool_ShapeClassifier::StateP2DReference`, TopOpeBRepTool_ShapeClassifier.cxx line 585.
    pub fn state_p2d_reference(&mut self, p2d: &Pnt2d) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepTool_ShapeClassifier::StateP2DReference"))
    }

    /// `TopOpeBRepTool_ShapeClassifier::StateP3DReference`, TopOpeBRepTool_ShapeClassifier.cxx line 641.
    pub fn state_p3d_reference(&mut self, p3d: &Pnt) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepTool_ShapeClassifier::StateP3DReference"))
    }
}
