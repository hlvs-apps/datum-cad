// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1995-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! Port of OCCT 8.0.2 `ModelingAlgorithms/TKFillet/ChFiKPart/ChFiKPart_ComputeData_Fcts.{hxx,cxx}`.

use std::sync::Arc;

use occt_geom::geom2d::{BSplineCurve2d, Curve2d, GeomCurve2d, Line2d};
use occt_geom::{Curve, CurveType, GeomAdaptorCurve, GeomAdaptorSurface, Surface, SurfaceType};
use occt_gp::{Pnt2d, Vec2d};
use occt_projapprox::projected_curve::ProjectedCurve;
use occt_topopebrep::ds::{self, DataStructure};

use crate::error::{Error, Result};
use crate::linear::MAX_TURNS;

/// `ChFiKPart_IndexSurfaceInDS`: puts a surface into the data structure and gives its index.
pub fn index_surface_in_ds(s: Surface, dstr: &DataStructure) -> i32 {
    dstr.add_surface(&ds::Surface::new(Some(Arc::new(s)), 0.0))
}

/// `ChFiKPart_IndexCurveInDS`: the same for a curve, which may be null.
pub fn index_curve_in_ds(c: Option<Curve>, dstr: &DataStructure) -> i32 {
    dstr.add_curve(&mut ds::Curve::new(c.map(Arc::new), 0.0, false))
}

/// `ChFiKPart_InPeriod`. A parameter further away than `MAX_TURNS` periods is an error: the C++ goes on for ever where a
/// period no longer changes the number.
pub fn in_period(u: f64, u_first: f64, u_last: f64, eps: f64) -> Result<f64> {
    let mut u_val = u;
    let period = u_last - u_first;
    let mut turns = 0;
    while eps < (u_first - u_val) && turns < MAX_TURNS {
        occt_parallel::tick();
        u_val += period;
        turns += 1;
    }
    while eps > (u_last - u_val) && turns < MAX_TURNS {
        occt_parallel::tick();
        u_val -= period;
        turns += 1;
    }
    if turns == MAX_TURNS {
        return Err(Error::OutOfRange("ChFiKPart_InPeriod"));
    }
    if u_val < u_first {
        u_val = u_first;
    }
    Ok(u_val)
}

/// `ChFiKPart_PCurve`: straight line in BSpline form to guarantee parameters.
pub fn pcurve(uv1: Pnt2d, uv2: Pnt2d, pardeb: f64, parfin: f64) -> Result<Curve2d> {
    let poles = [uv1, uv2];
    let knots = [pardeb, parfin];
    let mults = [2, 2];
    Ok(Curve2d::BSpline(BSplineCurve2d::new(
        poles.to_vec(),
        knots.to_vec(),
        mults.to_vec(),
        1,
        false,
    )?))
}

/// `ChFiKPart_ProjPC`: the projection of a circle on a surface, for the contours of a spherical corner that are no isos.
pub fn proj_pc(cg: &GeomAdaptorCurve, sg: &Surface) -> Result<Curve2d> {
    let sg = GeomAdaptorSurface::new(&Arc::new(sg.clone()))?;
    if (sg.get_type() as i32) >= (SurfaceType::BezierSurface as i32) {
        return Err(Error::NotImplemented("approximate pcurve on the left surface"));
    }
    let proj = ProjectedCurve::with_default_tolerance(&sg.into(), &cg.clone().into())?;
    match proj.get_type() {
        CurveType::Line => return Ok(Curve2d::Line(Line2d::from_lin2d(&proj.line()?))),
        CurveType::BezierCurve => {
            if let Some(c) = proj.bezier()? {
                return Ok((*c).clone());
            }
        }
        CurveType::BSplineCurve => {
            if let Some(Curve2d::BSpline(b)) = proj.bspline()?.as_deref() {
                // Built again from the poles: the result is not periodic, whatever the projection is.
                let (poles, knots) = (b.poles().to_vec(), b.knots().to_vec());
                let (mults, degree) = (b.multiplicities().to_vec(), b.degree());
                return Ok(Curve2d::BSpline(if b.is_rational() {
                    BSplineCurve2d::new_rational(poles, b.weights().to_vec(), knots, mults, degree, false)?
                } else {
                    BSplineCurve2d::new(poles, knots, mults, degree, false)?
                }));
            }
        }
        _ => {}
    }
    Err(Error::NotImplemented("failed approximation of the pcurve"))
}

/// Translate a `Curve2d` by `v` (used by `ChFiKPart_Sphere`).
pub(crate) fn translate_curve2d(c: &mut Curve2d, v: Vec2d) {
    let _ = c.translate(&v);
}
