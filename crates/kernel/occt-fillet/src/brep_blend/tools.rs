// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! Port of `BRepBlend_BlendTool`, and of `NbSamples` of `BRepBlend_HCurveTool` and `BRepBlend_HCurve2dTool`. The other
//! functions of the two curve tools are the methods of the adaptors.

use std::sync::Arc;

use occt_blend::error::Result;
use occt_brepadaptor::{Curve2dAdaptor, CurveAdaptor};
use occt_extrema2::ext_pc2d::GenExtPC2d;
use occt_geom::geom2d::{Curve2d, GeomCurve2d, Line2d};
use occt_geom::{CurveType, Geom2dAdaptorCurve, GeomCurve};
use occt_gp::{Dir2d, Pnt2d, Vec2d};
use occt_int2d::GInter;

use super::{ext, HArc, HVertex};

/// Port of `BRepBlend_HCurveTool`.
pub struct HCurveTool;

/// Port of `BRepBlend_HCurve2dTool`.
pub struct HCurve2dTool;

/// The number of samples of a B-spline: knots times degree, for the part from `u0` to `u1` of the whole length.
fn samples_of_bspline(nb_knots: i32, degree: i32, length: f64, u0: f64, u1: f64) -> f64 {
    let mut nbs = f64::from(nb_knots);
    nbs *= f64::from(degree);
    nbs *= length;
    nbs /= u1 - u0;
    if nbs < 2.0 {
        nbs = 2.0;
    }
    nbs
}

fn at_most_50(nbs: f64) -> i32 {
    if nbs > 50.0 {
        50
    } else {
        nbs as i32
    }
}

impl HCurveTool {
    pub fn nb_samples(c: &CurveAdaptor, u0: f64, u1: f64) -> Result<i32> {
        let nbs = match c.get_type() {
            CurveType::Line => 2.0,
            CurveType::BezierCurve => f64::from(3 + c.nb_poles()?),
            CurveType::BSplineCurve => {
                let b = c.bspline()?;
                let length = b.last_parameter() - b.first_parameter();
                samples_of_bspline(b.nb_knots(), b.degree(), length, u0, u1)
            }
            _ => 10.0,
        };
        Ok(at_most_50(nbs))
    }
}

impl HCurve2dTool {
    pub fn nb_samples(c: &Curve2dAdaptor, u0: f64, u1: f64) -> Result<i32> {
        let nbs = match c.get_type() {
            CurveType::Line => 2.0,
            CurveType::BezierCurve => f64::from(3 + c.nb_poles()?),
            CurveType::BSplineCurve => {
                let b = c.bspline()?;
                let length = b.last_parameter() - b.first_parameter();
                samples_of_bspline(b.nb_knots(), b.degree(), length, u0, u1)
            }
            _ => 10.0,
        };
        Ok(at_most_50(nbs))
    }
}

/// The curve as a `Geom2dAdaptor_Curve`, which the intersection and the extrema take.
pub(crate) fn as_geom2d(c: &Curve2dAdaptor) -> Result<Geom2dAdaptorCurve> {
    Ok(match c {
        Curve2dAdaptor::Geom(g) => g.clone(),
        Curve2dAdaptor::BRep(c) => c.adaptor().clone(),
        Curve2dAdaptor::Line(l) => {
            let line = Arc::new(Curve2d::Line(Line2d::from_lin2d(&l.line())));
            Geom2dAdaptorCurve::with_bounds(&line, l.first_parameter(), l.last_parameter())?
        }
        Curve2dAdaptor::Other(_) => {
            return Err(occt_blend::Error::DomainError("BRepBlend: an arc that is no edge and no bound of a surface"))
        }
    })
}

/// Port of `BRepBlend_BlendTool`.
pub struct BlendTool;

impl BlendTool {
    /// `Project(P, S, C, Paramproj, Dist)`: the parameter of the nearest point of the arc and its distance.
    pub fn project(p: Pnt2d, c: &HArc) -> Result<(f64, f64)> {
        let curve = c.curve();
        let mut paramproj = curve.first_parameter();
        let mut dist = curve.value(paramproj)?.distance(&p);
        let t = curve.last_parameter();
        let at_end = curve.value(t)?.distance(&p);
        if at_end < dist {
            paramproj = t;
            dist = at_end;
        }

        const EPS_X: f64 = 1.0e-8;
        const NBU: i32 = 20;
        const TOL: f64 = 1.0e-5;
        let g = c.geom();
        let mut extrema = GenExtPC2d::with_curve(g).map_err(ext)?;
        extrema.initialize(NBU, g.first_parameter(), g.last_parameter(), EPS_X, TOL);
        extrema.perform(p).map_err(ext)?;
        if !extrema.is_done() {
            return Ok((paramproj, dist));
        }
        let mut dist2 = dist * dist;
        for i in 1..=extrema.nb_ext().map_err(ext)? {
            if extrema.square_distance(i) < dist2 {
                dist2 = extrema.square_distance(i);
                paramproj = extrema.point(i).parameter();
            }
        }
        Ok((paramproj, dist2.sqrt()))
    }

    /// `Inters(P1, P2, S, C, Param, Dist)`: where the segment from `p1` to `p2`, a little longer at both ends, meets the
    /// arc: the parameter on the arc and the distance from `p1`.
    pub fn inters(p1: Pnt2d, p2: Pnt2d, c: &HArc) -> Result<Option<(f64, f64)>> {
        const TOL: f64 = 1.0e-8;
        let v = Vec2d::from_points(&p1, &p2);
        let mag = v.magnitude();
        if mag < TOL {
            return Ok(None);
        }
        let d = Dir2d::from_vec(&v)?;
        let bid = Arc::new(Curve2d::Line(Line2d::from_pnt_dir(p1, d)));
        let seg = Geom2dAdaptorCurve::with_bounds(&bid, -0.01 * mag, 1.01 * mag)?;
        let mut inter = GInter::new();
        inter.perform(&seg, c.geom(), TOL, TOL).map_err(ext)?;
        if !inter.is_done() || inter.nb_points().map_err(ext)? == 0 {
            return Ok(None);
        }
        let ip = inter.point(1).map_err(ext)?;
        Ok(Some((ip.param_on_second(), p1.distance(ip.value()))))
    }

    /// `Tolerance(V, A)`.
    pub fn tolerance(v: &HVertex, a: &HArc) -> Result<f64> {
        v.resolution(a)
    }

    /// `Parameter(V, A)`.
    pub fn parameter(v: &HVertex, a: &HArc) -> Result<f64> {
        v.parameter(a)
    }

    /// `Bounds(C, UFirst, ULast)`.
    pub fn bounds(c: &HArc) -> (f64, f64) {
        (c.curve().first_parameter(), c.curve().last_parameter())
    }
}
