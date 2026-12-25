// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `ChFi3d_Builder_C1.cxx`: the end of one stripe at a vertex.

use occt_blend::chfids::{ChFiDSCommonPoint, ChFiDSFaceInterference, HStripe};
use occt_brepadaptor::{BRepAdaptorSurface, Curve2dAdaptor, CurveAdaptor, SurfaceAdaptor};
use occt_geom::geom2d::HCurve2d;
use occt_geom::{Geom2dAdaptorCurve, GeomAdaptorSurface, HCurve, HSurface};
use occt_gp::Pnt2d;
use occt_topo::{Edge, Face, Shape, Vertex};

use super::Builder;
use crate::error::{Error, Result};

/// `recadre`, ChFi3d_Builder_C1.cxx line 118.
pub(crate) fn recadre(p: f64, ref_: f64, isfirst: bool, first: f64, last: f64) -> Result<f64> {
    Err(Error::NotImplemented("recadre"))
}

/// `Update`, ChFi3d_Builder_C1.cxx line 147.
pub(crate) fn update_curves(
    fb: &SurfaceAdaptor,
    pcfb: &Curve2dAdaptor,
    surf: &SurfaceAdaptor,
    fi: &mut ChFiDSFaceInterference,
    cp: &mut ChFiDSCommonPoint,
    p2dbout: &mut Pnt2d,
    isfirst: bool,
    pared: &mut f64,
    wop: &mut f64,
    tol: f64,
) -> Result<bool> {
    Err(Error::NotImplemented("Update"))
}

/// `Update`, ChFi3d_Builder_C1.cxx line 191.
pub(crate) fn update_surface_curve(
    fb: &SurfaceAdaptor,
    ct: &CurveAdaptor,
    fi: &mut ChFiDSFaceInterference,
    cp: &mut ChFiDSCommonPoint,
    p2dbout: &mut Pnt2d,
    isfirst: bool,
    wop: &mut f64,
) -> Result<bool> {
    Err(Error::NotImplemented("Update"))
}

/// `IntersUpdateOnSame`, ChFi3d_Builder_C1.cxx line 292.
pub(crate) fn inters_update_on_same(
    h_gs: &mut GeomAdaptorSurface,
    h_bs: &mut BRepAdaptorSurface,
    c3d_fi: &HCurve,
    fop: &Face,
    fprol: &Face,
    eprol: &Edge,
    vtx: &Vertex,
    is_first: bool,
    tol: f64,
    f_iop: &mut ChFiDSFaceInterference,
    c_pop: &mut ChFiDSCommonPoint,
    fprol_uv: &mut Pnt2d,
    c3d_u: &mut f64,
) -> Result<bool> {
    Err(Error::NotImplemented("IntersUpdateOnSame"))
}

/// `Update`, ChFi3d_Builder_C1.cxx line 349.
pub(crate) fn update_edge(
    face: &SurfaceAdaptor,
    edonface: &Curve2dAdaptor,
    surf: &SurfaceAdaptor,
    fi: &mut ChFiDSFaceInterference,
    cp: &mut ChFiDSCommonPoint,
    isfirst: bool,
) -> Result<bool> {
    Err(Error::NotImplemented("Update"))
}

/// `ChFi3d_ExtendSurface`, ChFi3d_Builder_C1.cxx line 421.
pub(crate) fn extend_surface(s: &mut Option<HSurface>, prol: &mut i32) -> Result<()> {
    Err(Error::NotImplemented("ChFi3d_ExtendSurface"))
}

/// `ComputeCurve2d`, ChFi3d_Builder_C1.cxx line 456.
pub(crate) fn compute_curve2d(ct: &HCurve, face: &mut Face, c2d: &mut Option<HCurve2d>) -> Result<()> {
    Err(Error::NotImplemented("ComputeCurve2d"))
}

/// `ChFi3d_Recale`, ChFi3d_Builder_C1.cxx line 487.
pub(crate) fn recale(bs: &BRepAdaptorSurface, p1: &mut Pnt2d, p2: &mut Pnt2d, refon1: bool) -> Result<()> {
    Err(Error::NotImplemented("ChFi3d_Recale"))
}

/// `ChFi3d_SelectStripe`, ChFi3d_Builder_C1.cxx line 558.
pub fn select_stripe(stripes: &[HStripe], it: &mut usize, vtx: &Vertex, the_prepare_on_same: bool) -> Result<bool> {
    Err(Error::NotImplemented("ChFi3d_SelectStripe"))
}

/// `cherche_face`, ChFi3d_Builder_C1.cxx line 1660.
pub(crate) fn cherche_face(map: &[Shape], e: &Edge, f1: &Face, f2: &Face, f3: &Face, f: &mut Face) -> Result<()> {
    Err(Error::NotImplemented("cherche_face"))
}

/// `cherche_edge1`, ChFi3d_Builder_C1.cxx line 1701.
pub(crate) fn cherche_edge1(f1: &Face, f2: &Face, edge: &mut Edge) -> Result<()> {
    Err(Error::NotImplemented("cherche_edge1"))
}

/// `containV`, ChFi3d_Builder_C1.cxx line 1737.
pub(crate) fn contain_v(f1: &Face, v: &Vertex) -> Result<bool> {
    Err(Error::NotImplemented("containV"))
}

/// `containE`, ChFi3d_Builder_C1.cxx line 1764.
pub(crate) fn contain_e(f1: &Face, e: &Edge) -> Result<bool> {
    Err(Error::NotImplemented("containE"))
}

/// `IsShrink`, ChFi3d_Builder_C1.cxx line 1792.
pub(crate) fn is_shrink(pc: &Geom2dAdaptorCurve, pf: f64, pl: f64, param: f64, is_u: bool, tol: f64) -> Result<bool> {
    Err(Error::NotImplemented("IsShrink"))
}

impl Builder {
    /// `ChFi3d_Builder::PerformOneCorner`, ChFi3d_Builder_C1.cxx line 611.
    /// C++ defaults: `the_prepare_on_same = false`.
    pub fn perform_one_corner(&mut self, index: i32, the_prepare_on_same: bool) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_Builder::PerformOneCorner"))
    }

    /// `ChFi3d_Builder::PerformIntersectionAtEnd`, ChFi3d_Builder_C1.cxx line 1828.
    pub fn perform_intersection_at_end(&mut self, index: i32) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_Builder::PerformIntersectionAtEnd"))
    }

    /// `ChFi3d_Builder::PerformMoreSurfdata`, ChFi3d_Builder_C1.cxx line 3771.
    pub fn perform_more_surfdata(&mut self, index: i32) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_Builder::PerformMoreSurfdata"))
    }

    /// `ChFi3d_Builder::FindFace`, ChFi3d_Builder_C1.cxx line 4533.
    pub fn find_face(&self, v: &Vertex, p1: &ChFiDSCommonPoint, p2: &ChFiDSCommonPoint, fv: &mut Face) -> Result<bool> {
        Err(Error::NotImplemented("ChFi3d_Builder::FindFace"))
    }

    /// `ChFi3d_Builder::FindFace`, ChFi3d_Builder_C1.cxx line 4542.
    pub fn find_face_avoiding(
        &self,
        v: &Vertex,
        p1: &ChFiDSCommonPoint,
        p2: &ChFiDSCommonPoint,
        fv: &mut Face,
        favoid: &Face,
    ) -> Result<bool> {
        Err(Error::NotImplemented("ChFi3d_Builder::FindFace"))
    }

    /// `ChFi3d_Builder::MoreSurfdata`, ChFi3d_Builder_C1.cxx line 4601.
    pub fn more_surfdata(&self, index: i32) -> Result<bool> {
        Err(Error::NotImplemented("ChFi3d_Builder::MoreSurfdata"))
    }

    /// `ChFi3d_Builder::IntersectMoreCorner`, ChFi3d_Builder_C1.cxx line 4708.
    pub fn intersect_more_corner(&mut self, index: i32) -> Result<()> {
        Err(Error::NotImplemented("ChFi3d_Builder::IntersectMoreCorner"))
    }
}
