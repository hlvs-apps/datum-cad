// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepBuild_Pave.{hxx,cxx}`.

use occt_topo::Shape;

use super::{HLoop, Loop};
use crate::ds::Kind;

/// `occ::handle<TopOpeBRepBuild_Pave>`: a loop for which `as_pave` is not `None`.
pub type HPave = HLoop;

/// A vertex on an edge with its parameter.
#[derive(Clone, Debug)]
pub struct Pave {
    vertex: Shape,
    param: f64,
    is_shape: bool,
    has_same_domain: bool,
    same_domain: Shape,
    int_type: Kind,
}

impl Pave {
    /// `new TopOpeBRepBuild_Pave(V, P, bound)`. `bound` says whether the vertex is one of the edge that is split.
    #[allow(clippy::new_ret_no_self)]
    pub fn new(v: &Shape, p: f64, bound: bool) -> HPave {
        Loop::from_pave(Self {
            vertex: v.clone(),
            param: p,
            is_shape: bound,
            has_same_domain: false,
            same_domain: Shape::default(),
            int_type: Kind::Face,
        })
    }

    /// `HasSameDomain(b)`.
    pub fn set_has_same_domain(&mut self, b: bool) {
        self.has_same_domain = b;
    }

    /// `SameDomain(VSD)`.
    pub fn set_same_domain(&mut self, vsd: &Shape) {
        self.same_domain = vsd.clone();
    }

    pub fn has_same_domain(&self) -> bool {
        self.has_same_domain
    }

    pub fn same_domain(&self) -> &Shape {
        &self.same_domain
    }

    pub fn vertex(&self) -> &Shape {
        &self.vertex
    }

    pub fn change_vertex(&mut self) -> &mut Shape {
        &mut self.vertex
    }

    pub fn parameter(&self) -> f64 {
        self.param
    }

    /// `Parameter(Par)`.
    pub fn set_parameter(&mut self, p: f64) {
        self.param = p;
    }

    /// `InterferenceType()`.
    pub fn interference_type(&self) -> Kind {
        self.int_type
    }

    /// `InterferenceType()`, a reference in the C++.
    pub fn set_interference_type(&mut self, k: Kind) {
        self.int_type = k;
    }

    pub(crate) fn is_shape(&self) -> bool {
        self.is_shape
    }

    pub(crate) fn shape(&self) -> &Shape {
        &self.vertex
    }
}
