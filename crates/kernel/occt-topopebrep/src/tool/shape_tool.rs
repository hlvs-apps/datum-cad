// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepTool_ShapeTool.{hxx,cxx}`.

use std::sync::Arc;

use occt_bnd::brep_bnd_lib::uv_bounds;
use occt_brepadaptor::{BRepAdaptorCurve, BRepAdaptorSurface};
use occt_extrema2::gen_ext_ps::{ExtAlgo, ExtFlag};
use occt_geom::{CurveType, GeomAdaptorSurface, GeomSurface, HCurve, HSurface, SurfaceType};
use occt_gp::{elclib, precision, Dir, Pnt, Pnt2d, Vec3};
use occt_topo::brep::tool as brep_tool;
use occt_topo::{topods, Edge, Face, Orientation, Shape, ShapeEnum};

use crate::error::{Error, Result};
use crate::tool::fun_tool_proj_pon_s;

/// `Tolerance(S)`: of a face, an edge or a vertex; 0 for a null shape.
pub fn tolerance(s: &Shape) -> Result<f64> {
    if s.is_null() {
        return Ok(0.0);
    }
    Ok(match s.shape_type() {
        ShapeEnum::Face => brep_tool::tolerance_face(&topods::face(s)?),
        ShapeEnum::Edge => brep_tool::tolerance_edge(&topods::edge(s)?),
        ShapeEnum::Vertex => brep_tool::tolerance_vertex(&topods::vertex(s)?),
        _ => return Err(Error::Program("TopOpeBRepTool_ShapeTool : Shape has no tolerance")),
    })
}

/// `Pnt(S)`: the point of a vertex.
pub fn pnt(s: &Shape) -> Result<Pnt> {
    if s.is_null() || s.shape_type() != ShapeEnum::Vertex {
        return Err(Error::Program("TopOpeBRepTool_ShapeTool::Pnt"));
    }
    Ok(brep_tool::pnt(&topods::vertex(s)?))
}

/// `BASISCURVE(C)`: the curve without offsets and trims.
pub fn basis_curve(c: &HCurve) -> HCurve {
    let mut c = Arc::clone(c);
    loop {
        occt_parallel::tick();
        let next = match &*c {
            occt_geom::Curve::Offset(o) => Arc::clone(o.basis_curve()),
            occt_geom::Curve::Trimmed(t) => Arc::clone(t.basis_curve()),
            _ => return c,
        };
        c = next;
    }
}

/// `BASISCURVE(E)`: `None` for an edge without a 3D curve.
pub fn basis_curve_of_edge(e: &Edge) -> Result<Option<HCurve>> {
    Ok(brep_tool::curve_transformed(e)?.0.as_ref().map(basis_curve))
}

/// `BASISSURFACE(S)`: the surface without offsets and trims.
pub fn basis_surface(s: &HSurface) -> HSurface {
    let mut s = Arc::clone(s);
    loop {
        occt_parallel::tick();
        let next = match &*s {
            occt_geom::Surface::Offset(o) => Arc::clone(o.basis_surface()),
            occt_geom::Surface::RectangularTrimmed(t) => Arc::clone(t.basis_surface()),
            _ => return s,
        };
        s = next;
    }
}

/// `BASISSURFACE(F)`: without the location of the face.
pub fn basis_surface_of_face(f: &Face) -> Option<HSurface> {
    brep_tool::surface(f).0.as_ref().map(basis_surface)
}

/// `AdjustOnPeriodic(F, u, v)`: moves the parameters into the period that starts where the face does.
pub fn adjust_on_periodic(f: &Shape, u: &mut f64, v: &mut f64) -> Result<()> {
    let ff = topods::face(f)?;
    let surf = brep_tool::surface(&ff).0.ok_or(Error::NullObject("TopOpeBRepTool_ShapeTool::AdjustOnPeriodic"))?;
    if !surf.is_u_periodic() && !surf.is_v_periodic() {
        return Ok(());
    }
    let (uf_first, _, vf_first, _) = uv_bounds(&ff)?;
    let tol = precision::p_confusion();
    let adjust = |x: &mut f64, first: f64, period: f64| {
        if (*x - first - period).abs() > tol {
            *x = elclib::in_period(*x, first, first + period);
        }
    };
    if surf.is_u_periodic() {
        adjust(u, uf_first, surf.u_period()?);
    }
    if surf.is_v_periodic() {
        adjust(v, vf_first, surf.v_period()?);
    }
    Ok(())
}

/// Is one of the orientations neither FORWARD nor REVERSED?
fn one_is_unbound(o1: Orientation, o2: Orientation) -> bool {
    [o1, o2].iter().any(|o| matches!(o, Orientation::External | Orientation::Internal))
}

/// `ShapesSameOriented(S1, S2)`: do two shapes of one type on the same geometry point the same way? Solids do.
pub fn shapes_same_oriented(s1: &Shape, s2: &Shape) -> Result<bool> {
    let (o1, o2) = (s1.orientation(), s2.orientation());
    if s1.is_same(s2) && !one_is_unbound(o1, o2) {
        return Ok(o1 == o2);
    }
    if s1.is_null() || s2.is_null() {
        return Err(Error::NullObject("TopOpeBRepTool_ShapeTool::ShapesSameOriented"));
    }
    match (s1.shape_type(), s2.shape_type()) {
        (ShapeEnum::Face, ShapeEnum::Face) => faces_same_oriented(s1, s2),
        (ShapeEnum::Edge, ShapeEnum::Edge) => edges_same_oriented(s1, s2),
        (ShapeEnum::Vertex, ShapeEnum::Vertex) => Ok(one_is_unbound(o1, o2) || o1 == o2),
        _ => Ok(true),
    }
}

/// The normal `D1U ^ D1V` at the parameters.
fn normal(s: &BRepAdaptorSurface, u: f64, v: f64) -> Result<Vec3> {
    let r = s.d1(u, v)?;
    Ok(r.d1u.crossed(&r.d1v))
}

/// `SurfacesSameOriented(S1, Sref)`: compares the normals of two planes or two cylinders. Other surfaces count as the
/// same, as in the C++.
pub fn surfaces_same_oriented(s1: &BRepAdaptorSurface, sref: &BRepAdaptorSurface) -> Result<bool> {
    let s2 = sref;
    match (s1.get_type(), s2.get_type()) {
        (SurfaceType::Plane, SurfaceType::Plane) => {
            let n1 = normal(s1, s1.first_u_parameter(), s1.first_v_parameter())?;
            let n2 = normal(s2, s2.first_u_parameter(), s2.first_v_parameter())?;
            Ok(n1.dot(&n2) > 0.0)
        }
        (SurfaceType::Cylinder, SurfaceType::Cylinder) => {
            let r = s1.d1(0.0, 0.0)?;
            let n1 = r.d1u.crossed(&r.d1v);
            let hs2 = s2.geom_surface_transformed()?.cloned();
            let hs2 = hs2.ok_or(Error::NullObject("TopOpeBRepTool_ShapeTool::SurfacesSameOriented"))?;
            let (mut p22d, mut dp2) = (Pnt2d::default(), 0.0);
            if !fun_tool_proj_pon_s(&r.p, &hs2, &mut p22d, &mut dp2, ExtFlag::MinMax, ExtAlgo::Grad)? {
                return Ok(true);
            }
            let n2 = normal(s2, p22d.x(), p22d.y())?;
            Ok(n1.dot(&n2) > 0.0)
        }
        _ => Ok(true),
    }
}

/// `FacesSameOriented(S1, Sref)`: do the surfaces with the orientations of the faces point the same way?
pub fn faces_same_oriented(s1: &Shape, sref: &Shape) -> Result<bool> {
    let (f1, f2) = (topods::face(s1)?, topods::face(sref)?);
    let (o1, o2) = (f1.orientation(), f2.orientation());
    if one_is_unbound(o1, o2) {
        return Ok(true);
    }
    let bas1 = BRepAdaptorSurface::new(&f1, false)?;
    let bas2 = BRepAdaptorSurface::new(&f2, false)?;
    let so = f1.is_same(&f2) || surfaces_same_oriented(&bas1, &bas2)?;
    Ok(if o1 != o2 { !so } else { so })
}

/// `CurvesSameOriented(C1, Cref)`: compares the tangents of two lines. Other curves count as the same, as in the C++.
pub fn curves_same_oriented(c1: &BRepAdaptorCurve, cref: &BRepAdaptorCurve) -> Result<bool> {
    let c2 = cref;
    if c1.get_type() != CurveType::Line || c2.get_type() != CurveType::Line {
        return Ok(true);
    }
    let tangent = |c: &BRepAdaptorCurve| -> Result<Dir> {
        let (mut t, mut n, mut k) = (Dir::DZ, Dir::DZ, 0.0);
        edge_data(c, c.first_parameter(), &mut t, &mut n, &mut k)?;
        Ok(t)
    };
    Ok(tangent(c1)?.dot(&tangent(c2)?) > 0.0)
}

/// `EdgesSameOriented(S1, Sref)`: do the curves with the orientations of the edges point the same way?
pub fn edges_same_oriented(s1: &Shape, sref: &Shape) -> Result<bool> {
    let (e1, e2) = (topods::edge(s1)?, topods::edge(sref)?);
    let (o1, o2) = (e1.orientation(), e2.orientation());
    if one_is_unbound(o1, o2) {
        return Ok(true);
    }
    let so = curves_same_oriented(&BRepAdaptorCurve::new(&e1)?, &BRepAdaptorCurve::new(&e2)?)?;
    Ok(if o1 != o2 { !so } else { so })
}

/// `EdgeData(BAC, P, T, N, C)`: the tangent and the curvature at the parameter, and the tolerance they are computed
/// with. The normal stays as it is: the C++ computes it only for a curvature above the largest number.
pub fn edge_data(bac: &BRepAdaptorCurve, p: f64, t: &mut Dir, n: &mut Dir, c: &mut f64) -> Result<f64> {
    let _ = n;
    let tol = precision::angular();
    let tol_sq = tol * tol;
    let r = bac.d2(p)?;
    let (d1, d2) = (r.d1, r.d2);
    if d1.square_magnitude() > tol_sq {
        *t = Dir::from_vec(d1)?;
        let (dd1, dd2) = (d1.square_magnitude(), d2.square_magnitude());
        let k = d1.cross_square_magnitude(&d2);
        *c = if dd2 <= tol_sq || k / dd1 / dd2 <= tol_sq { 0.0 } else { k.sqrt() / dd1 / dd1.sqrt() };
        return Ok(tol);
    }
    // The first derivative that is not zero gives the direction, a chord its sense.
    let mut v = d2;
    if v.square_magnitude() <= tol_sq {
        v = bac.d3(p)?.d3;
        if v.square_magnitude() <= tol_sq {
            return Err(Error::Domain("LProp_NotDefined"));
        }
    }
    let (uinf, usup) = (bac.first_parameter(), bac.last_parameter());
    let du = if usup >= f64::MAX || uinf <= f64::MIN { 0.0 } else { usup - uinf };
    let delta = (du * 1.0e-3).max(1.0e-7);
    let other = if p - uinf < delta { p + delta } else { p - delta };
    let chord = Vec3::from_points(&bac.d0(p.min(other))?, &bac.d0(p.max(other))?);
    if v.dot(&chord) < 0.0 {
        v.reverse();
    }
    *t = Dir::from_vec(v)?;
    *c = f64::MAX;
    Ok(tol)
}

/// `EdgeData(E, P, T, N, C)`.
pub fn edge_data_of_edge(e: &Shape, p: f64, t: &mut Dir, n: &mut Dir, c: &mut f64) -> Result<f64> {
    edge_data(&BRepAdaptorCurve::new(&topods::edge(e)?)?, p, t, n, c)
}

/// A small length: 1 leaves the range of a torus.
const R3D_UNIT: f64 = 0.00001;

/// `Resolution3dU(SU, Tol2d)`: the length in space of a step in u.
pub fn resolution3d_u(su: &HSurface, tol2d: f64) -> Result<f64> {
    let ru = GeomAdaptorSurface::new(su)?.u_resolution(R3D_UNIT);
    Ok(R3D_UNIT * (tol2d / ru))
}

/// `Resolution3dV(SU, Tol2d)`.
pub fn resolution3d_v(su: &HSurface, tol2d: f64) -> Result<f64> {
    let rv = GeomAdaptorSurface::new(su)?.v_resolution(R3D_UNIT);
    Ok(R3D_UNIT * (tol2d / rv))
}

/// `Resolution3d(SU, Tol2d)`: the larger of the two.
pub fn resolution3d(su: &HSurface, tol2d: f64) -> Result<f64> {
    Ok(resolution3d_u(su, tol2d)?.max(resolution3d_v(su, tol2d)?))
}

/// `Resolution3d(F, Tol2d)`.
pub fn resolution3d_of_face(f: &Face, tol2d: f64) -> Result<f64> {
    let su = brep_tool::surface(f).0.ok_or(Error::NullObject("TopOpeBRepTool_ShapeTool::Resolution3d"))?;
    resolution3d(&su, tol2d)
}
