// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! GeomAdaptor and Geom2dAdaptor (TKG3d, TKG2d): the curve or the surface that an adaptor shows.

use crate::{Curve2dAdaptor, CurveAdaptor, Error, Result, SurfaceAdaptor};
use occt_geom::geom2d::{Curve2d, HCurve2d, Line2d};
use occt_geom::{
    adaptor2d, Circle, ConicalSurface, Curve, CurveType, CylindricalSurface, Ellipse, Geom2dAdaptorCurve, GeomCurve,
    GeomSurface, HCurve, HSurface, Hyperbola, Line, OffsetSurface, Parabola, Plane, RectangularTrimmedSurface,
    SphericalSurface, Surface, SurfaceOfLinearExtrusion, SurfaceOfRevolution, SurfaceType, ToroidalSurface, TrimmedCurve,
};
use std::sync::Arc;

/// GeomAdaptor::MakeCurve, trimmed to the adaptor's range where the curve goes on. An offset curve is refused, as in
/// OCCT.
pub fn make_curve(c: &CurveAdaptor) -> Result<HCurve> {
    let made: HCurve = Arc::new(match c.get_type() {
        CurveType::Line => Curve::Line(Line::from_lin(&c.line()?)),
        CurveType::Circle => Curve::Circle(Circle::from_circ(&c.circle()?)),
        CurveType::Ellipse => Curve::Ellipse(Ellipse::from_elips(&c.ellipse()?)),
        CurveType::Parabola => Curve::Parabola(Parabola::from_parab(&c.parabola()?)),
        CurveType::Hyperbola => Curve::Hyperbola(Hyperbola::from_hypr(&c.hyperbola()?)),
        CurveType::BezierCurve => Curve::Bezier(c.bezier()?),
        CurveType::BSplineCurve => Curve::BSpline(c.bspline()?),
        _ => return Err(Error::Domain("GeomAdaptor::MakeCurve : OtherCurve")),
    });
    let (first, last) = (c.first_parameter(), c.last_parameter());
    if (first, last) == (made.first_parameter(), made.last_parameter()) {
        return Ok(made);
    }
    Ok(Arc::new(Curve::Trimmed(TrimmedCurve::new(made, first, last, true, false)?)))
}

/// Geom2dAdaptor::MakeCurve.
pub fn make_curve2d(c: &Curve2dAdaptor) -> Result<HCurve2d> {
    match c {
        Curve2dAdaptor::Geom(g) => Ok(adaptor2d::make_curve(g)?),
        Curve2dAdaptor::BRep(b) => Ok(adaptor2d::make_curve(b.adaptor())?),
        Curve2dAdaptor::Line(l) => {
            let line: HCurve2d = Arc::new(Curve2d::Line(Line2d::from_lin2d(&l.line())));
            let g = Geom2dAdaptorCurve::with_bounds(&line, l.first_parameter(), l.last_parameter())?;
            Ok(adaptor2d::make_curve(&g)?)
        }
        Curve2dAdaptor::Other(_) => Err(Error::Domain("Geom2dAdaptor::MakeCurve, OtherCurve")),
    }
}

/// GeomAdaptor::MakeSurface. With `trim`, trimmed to the adaptor's range where the surface goes on.
pub fn make_surface(s: &SurfaceAdaptor, trim: bool) -> Result<HSurface> {
    let made: HSurface = match s.get_type()? {
        SurfaceType::BezierSurface | SurfaceType::BSplineSurface => free_form(s)?,
        t => Arc::new(other(s, t)?),
    };
    let range = (s.first_u_parameter(), s.last_u_parameter(), s.first_v_parameter(), s.last_v_parameter());
    if !trim || range == made.bounds() {
        return Ok(made);
    }
    let t = RectangularTrimmedSurface::new(made, range.0, range.1, range.2, range.3, true, true)?;
    Ok(Arc::new(Surface::RectangularTrimmed(t)))
}

/// The spline or Bezier surface below the trimmed ones: a surface is not changed any more, so that no copy is needed.
fn free_form(s: &SurfaceAdaptor) -> Result<HSurface> {
    let shown = match s {
        SurfaceAdaptor::Geom(g) => g.surface(),
        SurfaceAdaptor::Transformed(t) => t.geom_surface_transformed()?,
        SurfaceAdaptor::Extrusion(_) | SurfaceAdaptor::Revolution(_) => None,
    };
    let mut h = shown.ok_or(Error::NullObject("GeomAdaptor::MakeSurface"))?;
    while let Surface::RectangularTrimmed(t) = &**h {
        occt_parallel::tick();
        h = t.basis_surface();
    }
    Ok(h.clone())
}

fn other(s: &SurfaceAdaptor, t: SurfaceType) -> Result<Surface> {
    Ok(match t {
        SurfaceType::Plane => Surface::Plane(Plane::from_pln(&s.plane()?)),
        SurfaceType::Cylinder => Surface::Cylinder(CylindricalSurface::from_cylinder(&s.cylinder()?)),
        SurfaceType::Cone => Surface::Cone(ConicalSurface::from_cone(&s.cone()?)),
        SurfaceType::Sphere => Surface::Sphere(SphericalSurface::from_sphere(&s.sphere()?)),
        SurfaceType::Torus => Surface::Torus(ToroidalSurface::from_torus(&s.torus()?)),
        SurfaceType::SurfaceOfRevolution => {
            Surface::Revolution(SurfaceOfRevolution::new(make_curve(&s.basis_curve()?)?, &s.axe_of_revolution()?))
        }
        SurfaceType::SurfaceOfExtrusion => {
            Surface::LinearExtrusion(SurfaceOfLinearExtrusion::new(make_curve(&s.basis_curve()?)?, s.direction()?))
        }
        SurfaceType::OffsetSurface => {
            Surface::Offset(OffsetSurface::new(make_surface(&s.basis_surface()?, true)?, s.offset_value()?, false)?)
        }
        _ => return Err(Error::Domain("GeomAdaptor::MakeSurface : OtherSurface")),
    })
}
