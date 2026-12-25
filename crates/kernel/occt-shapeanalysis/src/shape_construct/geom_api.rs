// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! GeomAPI::To3d and To2d: a 2D curve in a plane, and back.

use std::sync::Arc;

use occt_brepadaptor::{Curve2dAdaptor, CurveAdaptor, CurveOnSurface, SurfaceAdaptor};
use occt_geom::{Circle, CurveType, Ellipse, Geom2dAdaptorCurve, GeomAdaptorCurve, GeomAdaptorSurface, Hyperbola, Line, Parabola, Plane, TrimmedCurve};
use occt_gp::Pln;
use occt_projapprox::projected_curve::ProjectedCurve;

use crate::prelude::*;
use crate::{Error, Result};

fn plane_adaptor(p: &Pln) -> Result<SurfaceAdaptor> {
    Ok(SurfaceAdaptor::Geom(GeomAdaptorSurface::new(&Arc::new(Surface::Plane(Plane::from_pln(p))))?))
}

/// GeomAdaptor::MakeCurve: the curve behind an adaptor, trimmed to the range of the adaptor.
pub fn make_curve(hc: &CurveAdaptor) -> Result<Curve> {
    let c = match hc.get_type() {
        CurveType::Line => Curve::Line(Line::from_lin(&hc.line()?)),
        CurveType::Circle => Curve::Circle(Circle::from_circ(&hc.circle()?)),
        CurveType::Ellipse => Curve::Ellipse(Ellipse::from_elips(&hc.ellipse()?)),
        CurveType::Parabola => Curve::Parabola(Parabola::from_parab(&hc.parabola()?)),
        CurveType::Hyperbola => Curve::Hyperbola(Hyperbola::from_hypr(&hc.hyperbola()?)),
        CurveType::BezierCurve => Curve::Bezier(hc.bezier()?),
        CurveType::BSplineCurve => Curve::BSpline(hc.bspline()?),
        _ => return Err(Error::Domain("GeomAdaptor::MakeCurve : OtherCurve")),
    };
    let (f, l) = (hc.first_parameter(), hc.last_parameter());
    if f != c.first_parameter() || l != c.last_parameter() {
        return Ok(Curve::Trimmed(TrimmedCurve::new(Arc::new(c), f, l, true, false)?));
    }
    Ok(c)
}

pub fn to_3d(c: &HCurve2d, p: &Pln) -> Result<Curve> {
    let cos = CurveOnSurface::new(Curve2dAdaptor::Geom(Geom2dAdaptorCurve::new(c)?), plane_adaptor(p)?)?;
    make_curve(&CurveAdaptor::OnSurface(Box::new(cos)))
}

/// None when the curve has no 2D form.
pub fn to_2d(c: &HCurve, p: &Pln) -> Result<Option<HCurve2d>> {
    let proj = ProjectedCurve::with_default_tolerance(&plane_adaptor(p)?, &CurveAdaptor::Geom(GeomAdaptorCurve::new(c)?))?;
    if matches!(proj.get_type(), CurveType::OffsetCurve | CurveType::OtherCurve) {
        return Ok(None);
    }
    Ok(Some(proj.make_curve()?))
}
