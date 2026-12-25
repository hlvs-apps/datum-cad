// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepTool_C2DF.{hxx,cxx}`.

use std::sync::Arc;

use occt_geom::geom2d::HCurve2d;
use occt_topo::Face;

/// A curve on a face with its range and tolerance.
#[derive(Clone, Debug, Default)]
pub struct C2DF {
    pc: Option<HCurve2d>,
    f2d: f64,
    l2d: f64,
    tol: f64,
    face: Face,
}

impl C2DF {
    /// `TopOpeBRepTool_C2DF(PC, f2d, l2d, tol, F)`.
    pub fn new(pc: Option<HCurve2d>, f2d: f64, l2d: f64, tol: f64, f: &Face) -> Self {
        Self { pc, f2d, l2d, tol, face: f.clone() }
    }

    pub fn set_pc(&mut self, pc: Option<HCurve2d>, f2d: f64, l2d: f64, tol: f64) {
        self.pc = pc;
        self.f2d = f2d;
        self.l2d = l2d;
        self.tol = tol;
    }

    pub fn set_face(&mut self, f: &Face) {
        self.face = f.clone();
    }

    /// `PC(f2d, l2d, tol)`: the curve, its range and its tolerance.
    pub fn pc(&self) -> (Option<HCurve2d>, f64, f64, f64) {
        (self.pc.clone(), self.f2d, self.l2d, self.tol)
    }

    pub fn face(&self) -> &Face {
        &self.face
    }

    pub fn is_pc(&self, pc: Option<&HCurve2d>) -> bool {
        match (&self.pc, pc) {
            (Some(a), Some(b)) => Arc::ptr_eq(a, b),
            (None, None) => true,
            _ => false,
        }
    }

    pub fn is_face(&self, f: &Face) -> bool {
        f.is_equal(&self.face)
    }
}
