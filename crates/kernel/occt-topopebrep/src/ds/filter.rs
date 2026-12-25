// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_Filter.{hxx,cxx}`.

use std::rc::Rc;

use occt_topo::ShapeEnum;

use crate::ds::{DataMapOfShapeListOfShapeOn1State, DataStructure, HDataStructure};
use crate::error::Result;
use crate::tool::ShapeClassifier;

/// Reduces the interferences of the faces, edges and curves of a data structure. The parts that work on one face, edge or
/// curve are in `filter_face_interferences.rs`, `filter_edge_interferences.rs` and `filter_curve_interferences.rs`.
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
    /// `TopOpeBRepDS_Filter::ProcessInterferences`, TopOpeBRepDS_Filter.cxx line 31.
    pub fn process_interferences(&mut self) -> Result<()> {
        self.process_edge_interferences()?;
        self.process_curve_interferences();
        Ok(())
    }

    /// `TopOpeBRepDS_Filter::ProcessEdgeInterferences`, TopOpeBRepDS_Filter.cxx line 39.
    pub fn process_edge_interferences(&mut self) -> Result<()> {
        for i in indices_of_type(self.hds.ds(), ShapeEnum::Edge) {
            self.process_edge_interferences_of(i)?;
        }
        Ok(())
    }

    /// `TopOpeBRepDS_Filter::ProcessFaceInterferences`, TopOpeBRepDS_Filter.cxx line 60.
    pub fn process_face_interferences(&mut self, m_esp: &DataMapOfShapeListOfShapeOn1State) -> Result<()> {
        for i in indices_of_type(self.hds.ds(), ShapeEnum::Face) {
            self.process_face_interferences_of(i, m_esp)?;
        }
        Ok(())
    }

    /// `TopOpeBRepDS_Filter::ProcessCurveInterferences`, TopOpeBRepDS_Filter.cxx line 84.
    pub fn process_curve_interferences(&mut self) {
        for i in 1..=self.hds.ds().nb_curves() {
            self.process_curve_interferences_of(i);
        }
    }
}

/// The indices of the shapes of one type that the data structure holds now and keeps.
pub(crate) fn indices_of_type(bds: &DataStructure, t: ShapeEnum) -> Vec<i32> {
    (1..=bds.nb_shapes())
        .filter(|&i| {
            let s = bds.shape(i, true);
            !s.is_null() && s.shape_type() == t
        })
        .collect()
}
