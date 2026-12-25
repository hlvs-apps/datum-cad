// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_FaceInterferenceTool.{hxx,cxx}`.

use std::rc::Rc;

use occt_gp::{Dir, Pnt, Pnt2d};
use occt_topo::{Orientation, Shape};

use crate::ds::{HDataStructure, HInterference};
use crate::error::{Error, Result};
use crate::top_trans::SurfaceTransition;

/// Computes the transition of an edge on a face from the faces around the edge.
#[derive(Clone, Debug)]
pub struct FaceInterferenceTool {
    hds: Rc<HDataStructure>,
    ref_def: bool,
    face_orientation: Orientation,
    face_oriented: i32,
    tool: SurfaceTransition,
    edge: Shape,
    is_line: bool,
    pnt_on_ed: Pnt,
    par_on_ed: f64,
    on_ed_def: bool,
    tole: f64,
}

impl FaceInterferenceTool {
    /// `TopOpeBRepDS_FaceInterferenceTool(P)`: the C++ takes a pointer to the `DataStructure`.
    pub fn new(hds: &Rc<HDataStructure>) -> Self {
        Self {
            hds: Rc::clone(hds),
            ref_def: false,
            face_orientation: Orientation::Forward,
            face_oriented: 0,
            tool: SurfaceTransition::new(),
            edge: Shape::default(),
            is_line: false,
            pnt_on_ed: Pnt::default(),
            par_on_ed: 0.0,
            on_ed_def: false,
            tole: 0.0,
        }
    }

    pub fn set_edge_pnt_par(&mut self, p: &Pnt, par: f64) {
        self.pnt_on_ed = *p;
        self.par_on_ed = par;
        self.on_ed_def = true;
    }

    /// `GetEdgePntPar(P, par)`: an error when it was not set.
    pub fn get_edge_pnt_par(&self) -> Result<(Pnt, f64)> {
        if !self.on_ed_def {
            return Err(Error::Program("TopOpeBRepDS_FaceInterferenceTool::GetEdgePntPar"));
        }
        Ok((self.pnt_on_ed, self.par_on_ed))
    }

    pub fn is_edge_pnt_par_def(&self) -> bool {
        self.on_ed_def
    }
}

/// `FUN_Parameters`, TopOpeBRepDS_FaceInterferenceTool.cxx line 46.
pub fn fun_parameters(pnt: &Pnt, f: &Shape, u: &mut f64, v: &mut f64) -> Result<bool> {
    Err(Error::NotImplemented("FUN_Parameters"))
}

/// `FUN_ComputeGeomData`, TopOpeBRepDS_FaceInterferenceTool.cxx line 72.
pub fn fun_compute_normal(f: &Shape, uv: &Pnt2d, norm: &mut Dir) -> Result<()> {
    Err(Error::NotImplemented("FUN_ComputeGeomData"))
}

/// `FUN_sphere`, TopOpeBRepDS_FaceInterferenceTool.cxx line 79.
pub(crate) fn fun_sphere(f: &Shape) -> Result<bool> {
    Err(Error::NotImplemented("FUN_sphere"))
}

/// `FUN_ComputeGeomData`, TopOpeBRepDS_FaceInterferenceTool.cxx line 87.
pub fn fun_compute_geom_data(
    f: &Shape,
    uv: &Pnt2d,
    norm: &mut Dir,
    d1: &mut Dir,
    d2: &mut Dir,
    cur1: &mut f64,
    cur2: &mut f64,
) -> Result<()> {
    Err(Error::NotImplemented("FUN_ComputeGeomData"))
}

impl FaceInterferenceTool {
    /// `TopOpeBRepDS_FaceInterferenceTool::Init`, TopOpeBRepDS_FaceInterferenceTool.cxx line 177.
    pub fn init(&mut self, ffi: &Shape, ee: &Shape, e_eisnew: bool, iin: &HInterference) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepDS_FaceInterferenceTool::Init"))
    }

    /// `TopOpeBRepDS_FaceInterferenceTool::Add`, TopOpeBRepDS_FaceInterferenceTool.cxx line 277.
    pub fn add(&mut self, ffi: &Shape, fft: &Shape, ee: &Shape, e_eisnew: bool, iin: &HInterference) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepDS_FaceInterferenceTool::Add"))
    }

    /// `TopOpeBRepDS_FaceInterferenceTool::Transition`, TopOpeBRepDS_FaceInterferenceTool.cxx line 396.
    pub fn transition(&self, i: &HInterference) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepDS_FaceInterferenceTool::Transition"))
    }
}
