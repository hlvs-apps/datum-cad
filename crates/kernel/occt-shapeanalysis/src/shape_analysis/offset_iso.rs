// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `Adaptor3d_IsoCurve` of an offset surface: an isoline that is evaluated on the surface, not approximated.

use occt_extrema::{curve_tool::CurveTool, Error, Result};
use occt_geom::{BSplineCurve, BezierCurve, CurveType, GeomAdaptorSurface, Shape};
use occt_gp::{elclib, precision, Circ, Elips, Hypr, Lin, Parab, Pnt, Vec3};

use super::curve::ProjectableCurve;

pub(super) struct OffsetIso<'a> {
    surface: &'a GeomAdaptorSurface,
    /// Whether U stays the same.
    is_u: bool,
    parameter: f64,
    first: f64,
    last: f64,
}

impl<'a> OffsetIso<'a> {
    /// `Adaptor3d_IsoCurve::Load(Iso, Param)`.
    pub fn new(surface: &'a GeomAdaptorSurface, is_u: bool, mut parameter: f64) -> Result<Self> {
        let (u1, u2, v1, v2) = surface.bounds();
        let (mut first, mut last) = if is_u { (v1, v2) } else { (u1, u2) };
        let confusion = precision::confusion();
        if surface.is_u_periodic() {
            let end = u1 + surface.u_period()?;
            let tol = surface.u_resolution(confusion);
            if is_u {
                parameter = elclib::adjust_periodic(u1, end, tol, parameter, parameter).0;
            } else {
                (first, last) = elclib::adjust_periodic(u1, end, tol, first, last);
            }
        }
        if surface.is_v_periodic() {
            let end = v1 + surface.v_period()?;
            let tol = surface.v_resolution(confusion);
            if is_u {
                (first, last) = elclib::adjust_periodic(v1, end, tol, first, last);
            } else {
                parameter = elclib::adjust_periodic(v1, end, tol, parameter, parameter).0;
            }
        }
        Ok(Self { surface, is_u, parameter, first, last })
    }

    fn at(&self, t: f64) -> (f64, f64) {
        if self.is_u { (self.parameter, t) } else { (t, self.parameter) }
    }
}

const NO_CONIC: Error = Error::Construction("an isoline of an offset surface is no conic or spline");

impl CurveTool for OffsetIso<'_> {
    fn first_parameter(&self) -> f64 {
        self.first
    }
    fn last_parameter(&self) -> f64 {
        self.last
    }
    fn get_type(&self) -> CurveType {
        CurveType::OtherCurve
    }
    fn nb_intervals(&self, s: Shape) -> Result<i32> {
        Ok(self.intervals(s)?.len() as i32 - 1)
    }
    fn intervals(&self, s: Shape) -> Result<Vec<f64>> {
        let all = if self.is_u { self.surface.v_intervals(s)? } else { self.surface.u_intervals(s)? };
        let inside = all.into_iter().filter(|&t| t > self.first && t < self.last);
        Ok(std::iter::once(self.first).chain(inside).chain([self.last]).collect())
    }
    fn is_periodic(&self) -> Result<bool> {
        Ok(if self.is_u { self.surface.is_v_periodic() } else { self.surface.is_u_periodic() })
    }
    fn period(&self) -> Result<f64> {
        Ok(if self.is_u { self.surface.v_period()? } else { self.surface.u_period()? })
    }
    fn resolution(&self, r3d: f64) -> f64 {
        precision::parametric(r3d)
    }
    fn value(&self, t: f64) -> Result<Pnt> {
        let (u, v) = self.at(t);
        Ok(self.surface.d0(u, v)?)
    }
    fn d1(&self, t: f64) -> Result<(Pnt, Vec3)> {
        let (u, v) = self.at(t);
        let d = self.surface.d1(u, v)?;
        Ok((d.p, if self.is_u { d.d1v } else { d.d1u }))
    }
    fn d2(&self, t: f64) -> Result<(Pnt, Vec3, Vec3)> {
        let (u, v) = self.at(t);
        let d = self.surface.d2(u, v)?;
        Ok(if self.is_u { (d.p, d.d1v, d.d2v) } else { (d.p, d.d1u, d.d2u) })
    }
    fn dn(&self, t: f64, n: i32) -> Result<Vec3> {
        let (u, v) = self.at(t);
        Ok(if self.is_u { self.surface.dn(u, v, 0, n)? } else { self.surface.dn(u, v, n, 0)? })
    }
    fn line(&self) -> Result<Lin> {
        Err(NO_CONIC)
    }
    fn circle(&self) -> Result<Circ> {
        Err(NO_CONIC)
    }
    fn ellipse(&self) -> Result<Elips> {
        Err(NO_CONIC)
    }
    fn hyperbola(&self) -> Result<Hypr> {
        Err(NO_CONIC)
    }
    fn parabola(&self) -> Result<Parab> {
        Err(NO_CONIC)
    }
    fn bezier(&self) -> Result<&BezierCurve> {
        Err(NO_CONIC)
    }
    fn bspline(&self) -> Result<&BSplineCurve> {
        Err(NO_CONIC)
    }
}

impl ProjectableCurve for OffsetIso<'_> {
    fn is_closed_curve(&self) -> bool {
        if self.is_u { self.surface.is_v_closed() } else { self.surface.is_u_closed() }
    }
}
