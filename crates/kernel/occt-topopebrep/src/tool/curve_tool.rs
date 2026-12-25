// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepTool_CurveTool.{hxx,cxx}`.

use std::f64::consts::PI;
use std::sync::Arc;

use occt_bnd::brep_bnd_lib::uv_bounds;
use occt_brepadaptor::{BRepAdaptorSurface, CurveAdaptor};
use occt_geom::geom2d::{Circle2d, Curve2d, Ellipse2d, GeomCurve2d, HCurve2d, Hyperbola2d, Line2d, Parabola2d};
use occt_geom::{CurveType, GeomAdaptorCurve, GeomSurface, HCurve, Surface, SurfaceType};
use occt_gp::{precision, Ax2d, Dir2d, Pnt2d, Trsf2d, Vec2d};
use occt_projapprox::projected_curve::ProjectedCurve;
use occt_topo::brep::tool as bt;
use occt_topo::{topods, Face, Shape};

use crate::error::{Error, Result};
use crate::tool::GeomTool;

/// Makes the curves of an intersection line.
///
/// Of the file, the static functions around `BRepApprox_Approx` (`CheckApproxResults` line 142,
/// `MakeCurve3DfromWLineApprox` line 230, `MakeCurve2DfromWLineApproxAndPlane` line 253, `MakeCurve2DfromWLineApprox`
/// line 276) have no declaration: `MakeCurves` calls them, and `BRepApprox_Approx` has no port.
#[derive(Clone, Copy, Debug, Default)]
pub struct CurveTool {
    geom_tool: GeomTool,
}

impl CurveTool {
    /// `TopOpeBRepTool_CurveTool(GT)`.
    pub fn new(gt: &GeomTool) -> Self {
        Self { geom_tool: *gt }
    }

    pub fn change_geom_tool(&mut self) -> &mut GeomTool {
        &mut self.geom_tool
    }

    pub fn get_geom_tool(&self) -> &GeomTool {
        &self.geom_tool
    }

    pub fn set_geom_tool(&mut self, gt: &GeomTool) {
        self.geom_tool = *gt;
    }
}

/// `MakePCurve(PC)`: the curve that a projection gave. `None` where the C++ gives a null handle.
pub fn make_pcurve(pc: &ProjectedCurve) -> Result<Option<HCurve2d>> {
    let c2d = match pc.get_type() {
        CurveType::Line => Curve2d::Line(Line2d::from_lin2d(&pc.line()?)),
        CurveType::Circle => Curve2d::Circle(Circle2d::from_circ2d(&pc.circle()?)),
        CurveType::Ellipse => Curve2d::Ellipse(Ellipse2d::from_elips2d(&pc.ellipse()?)),
        CurveType::Parabola => Curve2d::Parabola(Parabola2d::from_parab2d(&pc.parabola()?)),
        CurveType::Hyperbola => Curve2d::Hyperbola(Hyperbola2d::from_hypr2d(&pc.hyperbola()?)),
        CurveType::BSplineCurve => return Ok(pc.bspline()?),
        _ => return Err(Error::Failure("CurveTool::MakePCurve")),
    };
    Ok(Some(Arc::new(c2d)))
}

/// `CheckPCurve`: do 23 points of the curve lie in the box of the face, up to a hundredth of its size?
fn check_p_curve(a_pc: &HCurve2d, a_face: &Face) -> Result<bool> {
    const N_POINTS: i32 = 23;
    let (mut umin, mut umax, mut vmin, mut vmax) = uv_bounds(a_face)?;
    let tol_u = ((umax - umin) * 0.01).max(precision::confusion());
    let tol_v = ((vmax - vmin) * 0.01).max(precision::confusion());
    let (fp, lp) = (a_pc.first_parameter(), a_pc.last_parameter());
    let step = (lp - fp) / f64::from(N_POINTS + 1);

    let a_surf = bt::surface(a_face).0.ok_or(Error::NullObject("CheckPCurve"))?;
    let a_surf = match &*a_surf {
        Surface::RectangularTrimmed(t) => Arc::clone(t.basis_surface()),
        _ => a_surf,
    };
    let pnt = a_pc.d0((fp + lp) / 2.0)?;
    // Moves the box to the period in which the middle of the curve lies.
    let shift = |x: f64, min: &mut f64, max: &mut f64, period: f64| {
        let mut nshift = ((x - *min) / period) as i32;
        if x < *min + period * f64::from(nshift) {
            nshift -= 1;
        }
        *min += period * f64::from(nshift);
        *max += period * f64::from(nshift);
    };
    if a_surf.is_u_periodic() {
        shift(pnt.x(), &mut umin, &mut umax, a_surf.u_period()?);
    }
    if a_surf.is_v_periodic() {
        shift(pnt.y(), &mut vmin, &mut vmax, a_surf.v_period()?);
    }
    for i in 1..=N_POINTS {
        let pnt = a_pc.d0(fp + f64::from(i) * step)?;
        let (u, v) = (pnt.x(), pnt.y());
        if umin - u > tol_u || u - umax > tol_u || vmin - v > tol_v || v - vmax > tol_v {
            return Ok(false);
        }
    }
    Ok(true)
}

impl CurveTool {
    /// `TopOpeBRepTool_CurveTool::MakeCurves`, TopOpeBRepTool_CurveTool.cxx line 300.
    pub fn make_curves(
        &self,
        parmin: f64,
        parmax: f64,
        c3d: &HCurve,
        pc1: Option<&HCurve2d>,
        pc2: Option<&HCurve2d>,
        s1: &Shape,
        s2: &Shape,
        c3dnew: &mut Option<HCurve>,
        pc1new: &mut Option<HCurve2d>,
        pc2new: &mut Option<HCurve2d>,
        tol_reached3d: &mut f64,
        tol_reached2d: &mut f64,
    ) -> Result<bool> {
        Err(Error::NotImplemented("TopOpeBRepTool_CurveTool::MakeCurves"))
    }

    /// `MakePCurveOnFace(S, C3D, TolReached2d, first = 0.0, last = 0.0)`: projects the curve, or its part between
    /// `first` and `last` when `first` is the smaller one, on the face, and moves the result to where the face lies.
    pub fn make_pcurve_on_face(
        s: &Shape,
        c3d: &HCurve,
        tol_reached2d: &mut f64,
        first: f64,
        last: f64,
    ) -> Result<Option<HCurve2d>> {
        let f = topods::face(s)?;
        let bas = BRepAdaptorSurface::new(&f, false)?;
        let gac = if first < last {
            GeomAdaptorCurve::with_bounds(c3d, first, last)?
        } else {
            GeomAdaptorCurve::new(c3d)?
        };
        let projcurv =
            ProjectedCurve::with_default_tolerance(&bas.to_surface(), &CurveAdaptor::Geom(gac.clone()))?;
        let mut c2d = make_pcurve(&projcurv)?.ok_or(Error::NullObject("MakePCurveOnFace"))?;
        *tol_reached2d = projcurv.get_tolerance();
        let (umin, umax, vmin, vmax) = uv_bounds(&f)?;
        let t = (gac.first_parameter() + gac.last_parameter()) * 0.5;
        let mut p2 = c2d.d0(t)?;

        if bas.get_type() == SurfaceType::Sphere {
            let mincond = p2.y() < bas.first_v_parameter();
            let maxcond = p2.y() > bas.last_v_parameter();
            if mincond || maxcond {
                // Beyond a pole: mirrored at the pole, and half a turn on.
                let pct = Arc::make_mut(&mut c2d);
                let po = Pnt2d::new(0.0, if maxcond { PI / 2.0 } else { -PI / 2.0 });
                let mut a_trsf = Trsf2d::new();
                a_trsf.set_mirror_ax2d(&Ax2d::new(po, Dir2d::DX));
                pct.transform(&a_trsf)?;
                let mut vec = Vec2d::new(PI, 0.0);
                if p2.x() - bas.first_u_parameter() - PI > -1.0e-7 {
                    vec.reverse();
                }
                pct.translate(&vec)?;
                p2 = c2d.d0(t)?;
            }
        }

        // One period towards the face.
        let shift = |x: f64, min: f64, max: f64, period: f64| {
            if min - x > 1.0e-7 {
                period
            } else if x - max > 1.0e-7 {
                -period
            } else {
                0.0
            }
        };
        let du = if bas.is_u_periodic() { shift(p2.x(), umin, umax, bas.u_period()?) } else { 0.0 };
        let dv = if bas.is_v_periodic() { shift(p2.y(), vmin, vmax, bas.v_period()?) } else { 0.0 };
        if du != 0.0 || dv != 0.0 {
            Arc::make_mut(&mut c2d).translate(&Vec2d::new(du, dv))?;
        }
        Ok(Some(c2d))
    }
}
