// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_ShapeData.{hxx,cxx}`.

use occt_topo::{Orientation, Shape};

use super::{Config, ListOfInterference};

/// What the data structure knows about a shape.
#[derive(Clone, Debug)]
pub struct ShapeData {
    pub(crate) interferences: ListOfInterference,
    pub(crate) same_domain: Vec<Shape>,
    pub(crate) same_domain_ref: i32,
    pub(crate) same_domain_ori: Config,
    pub(crate) same_domain_ind: i32,
    pub(crate) orientation: Orientation,
    pub(crate) orientation_def: bool,
    pub(crate) ancestor_rank: i32,
    pub(crate) keep: bool,
}

impl Default for ShapeData {
    /// `TopOpeBRepDS_ShapeData()`.
    fn default() -> Self {
        Self {
            interferences: Vec::new(),
            same_domain: Vec::new(),
            same_domain_ref: 0,
            same_domain_ori: Config::UnshGeometry,
            same_domain_ind: 0,
            orientation: Orientation::Forward,
            orientation_def: false,
            ancestor_rank: 0,
            keep: true,
        }
    }
}

impl ShapeData {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn interferences(&self) -> &ListOfInterference {
        &self.interferences
    }

    pub fn change_interferences(&mut self) -> &mut ListOfInterference {
        &mut self.interferences
    }

    pub fn keep(&self) -> bool {
        self.keep
    }

    pub fn change_keep(&mut self, b: bool) {
        self.keep = b;
    }
}
