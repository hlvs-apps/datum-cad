// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_Filter.{hxx,cxx}`.

use std::rc::Rc;

use crate::ds::{DataMapOfShapeListOfShapeOn1State, HDataStructure};
use crate::error::{Error, Result};
use crate::tool::ShapeClassifier;

/// Reduces the interferences of the faces, edges and curves of a data structure. The part that works on one face is in
/// `filter_face_interferences.rs`.
#[derive(Debug)]
pub struct Filter<'a> {
    pub(crate) hds: Rc<HDataStructure>,
    pub(crate) p_shape_classif: Option<&'a mut ShapeClassifier>,
}

impl<'a> Filter<'a> {
    /// `TopOpeBRepDS_Filter(HDS, pClassif = nullptr)`.
    pub fn new(hds: &Rc<HDataStructure>, p_classif: Option<&'a mut ShapeClassifier>) -> Self {
        Self { hds: Rc::clone(hds), p_shape_classif: p_classif }
    }
}

impl Filter<'_> {
    /// `TopOpeBRepDS_Filter::ProcessFaceInterferences`, TopOpeBRepDS_Filter.cxx line 60.
    pub fn process_face_interferences(&mut self, m_esp: &DataMapOfShapeListOfShapeOn1State) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepDS_Filter::ProcessFaceInterferences"))
    }
}
