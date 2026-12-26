// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_Explorer.{hxx,cxx}`.

use std::rc::Rc;

use occt_topo::topods;
use occt_topo::{Edge, Face, Shape, ShapeEnum, Vertex};

use super::HDataStructure;
use crate::error::Result;

/// Goes through the shapes of a data structure that have a given type.
#[derive(Clone, Debug)]
pub struct Explorer {
    hds: Rc<HDataStructure>,
    t: ShapeEnum,
    i: i32,
    n: i32,
    b: bool,
    fk: bool,
}

impl Explorer {
    /// `TopOpeBRepDS_Explorer(HDS, T = TopAbs_SHAPE, findkeep = true)`.
    pub fn new(hds: &Rc<HDataStructure>, t: ShapeEnum, find_keep: bool) -> Self {
        let mut e = Self { hds: Rc::clone(hds), t, i: 1, n: hds.nb_shapes(), b: false, fk: find_keep };
        e.find();
        e
    }

    /// `Type()`.
    pub fn shape_type(&self) -> ShapeEnum {
        self.t
    }

    fn find(&mut self) {
        self.b = false;
        while self.i <= self.n && !self.b {
            occt_parallel::tick();
            let ds = self.hds.ds();
            if ds.keep_shape(self.i, self.fk) {
                let t = ds.shape(self.i, false).shape_type();
                self.b = t == self.t || self.t == ShapeEnum::Shape;
            }
            if !self.b {
                self.i += 1;
            }
        }
    }

    pub fn more(&self) -> bool {
        self.b
    }

    #[allow(clippy::should_implement_trait)]
    pub fn next(&mut self) {
        self.i += 1;
        self.find();
    }

    pub fn current(&self) -> Shape {
        self.hds.shape(self.i, true)
    }

    pub fn index(&self) -> i32 {
        self.i
    }

    pub fn face(&self) -> Result<Face> {
        Ok(topods::face(&self.current())?)
    }

    pub fn edge(&self) -> Result<Edge> {
        Ok(topods::edge(&self.current())?)
    }

    pub fn vertex(&self) -> Result<Vertex> {
        Ok(topods::vertex(&self.current())?)
    }
}
