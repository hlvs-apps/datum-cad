// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! GeomAPI::To2d and GeomAPI::To3d (TKGeomAlgo/GeomAPI/GeomAPI.cxx) with GeomAdaptor::MakeCurve (TKG3d/GeomAdaptor).

use std::sync::Arc;

use occt_brepadaptor::{Curve2dAdaptor, CurveAdaptor, CurveOnSurface, SurfaceAdaptor};
use occt_geom::geom2d::HCurve2d;
use occt_geom::{
    Circle, Curve, CurveType, Ellipse, Geom2dAdaptorCurve, GeomAdaptorCurve, GeomAdaptorSurface, GeomCurve, HCurve,
    Hyperbola, Line, Parabola, Plane, Surface, TrimmedCurve,
};
use occt_gp::Pln;

use crate::projected_curve::ProjectedCurve;
use crate::{Error, Result};

fn plane_adaptor(p: &Pln) -> Result<SurfaceAdaptor> {
    Ok(SurfaceAdaptor::Geom(GeomAdaptorSurface::new(&Arc::new(Surface::Plane(Plane::from_pln(p))))?))
}

/// GeomAPI::To2d(C, P): a curve in the plane, as a curve of the plane's coordinates. None for a curve of no kind.
pub fn to2d(c: &HCurve, p: &Pln) -> Result<Option<HCurve2d>> {
    let proj = ProjectedCurve::with_default_tolerance(&plane_adaptor(p)?, &CurveAdaptor::Geom(GeomAdaptorCurve::new(c)?))?;
    match proj.get_type() {
        CurveType::OffsetCurve | CurveType::OtherCurve => Ok(None),
        _ => Ok(Some(proj.make_curve()?)),
    }
}

/// GeomAPI::To3d(C, P): a curve of the plane's coordinates as a curve in space.
pub fn to3d(c: &HCurve2d, p: &Pln) -> Result<HCurve> {
    let curve = Curve2dAdaptor::Geom(Geom2dAdaptorCurve::new(c)?);
    make_curve(&CurveAdaptor::OnSurface(Box::new(CurveOnSurface::new(curve, plane_adaptor(p)?)?)))
}

/// GeomAdaptor::MakeCurve: the curve an adaptor shows, trimmed to its bounds when they differ.
pub fn make_curve(hc: &CurveAdaptor) -> Result<HCurve> {
    let c: HCurve = Arc::new(match hc.get_type() {
        CurveType::Line => Curve::Line(Line::from_lin(&hc.line()?)),
        CurveType::Circle => Curve::Circle(Circle::from_circ(&hc.circle()?)),
        CurveType::Ellipse => Curve::Ellipse(Ellipse::from_elips(&hc.ellipse()?)),
        CurveType::Parabola => Curve::Parabola(Parabola::from_parab(&hc.parabola()?)),
        CurveType::Hyperbola => Curve::Hyperbola(Hyperbola::from_hypr(&hc.hyperbola()?)),
        CurveType::BezierCurve => Curve::Bezier(hc.bezier()?),
        CurveType::BSplineCurve => Curve::BSpline(hc.bspline()?),
        _ => return Err(Error::Domain("GeomAdaptor::MakeCurve : OtherCurve")),
    });
    let (first, last) = (hc.first_parameter(), hc.last_parameter());
    if first != c.first_parameter() || last != c.last_parameter() {
        return Ok(Arc::new(Curve::Trimmed(TrimmedCurve::new(c, first, last, true, false)?)));
    }
    Ok(c)
}
