// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Adaptor3d_IsoCurve: the curve on a surface where one of its two parameters stays the same.

use std::sync::OnceLock;

use occt_extrema::curve_tool::CurveTool;
use occt_geom::{BSplineCurve, BezierCurve, Curve, CurveD1, CurveD2, CurveD3, CurveType, GeomCurve, GeomSurface, Shape, SurfaceType};
use occt_gp::{elclib, elslib, precision, Ax2, Ax3, Circ, Dir, Elips, Hypr, Lin, Parab, Pnt, Vec3};

use crate::{CurveAdaptor, Error, Result, SurfaceAdaptor};

/// Adaptor3d_IsoCurve. `is_u` is GeomAbs_IsoU: the first parameter is fixed, and the curve runs along the second.
#[derive(Clone, Debug)]
pub struct IsoCurve<'a> {
    surface: &'a SurfaceAdaptor,
    is_u: bool,
    first: f64,
    last: f64,
    parameter: f64,
    bezier: OnceLock<BezierCurve>,
    bspline: OnceLock<BSplineCurve>,
}

const NO_CURVE: Error = Error::NoSuchObject("Adaptor3d_IsoCurve");

impl<'a> IsoCurve<'a> {
    /// Adaptor3d_IsoCurve(S, Iso, Param): over the whole surface.
    pub fn new(surface: &'a SurfaceAdaptor, is_u: bool, param: f64) -> Result<Self> {
        let (first, last) = if is_u {
            (surface.first_v_parameter(), surface.last_v_parameter())
        } else {
            (surface.first_u_parameter(), surface.last_u_parameter())
        };
        Self::with_bounds(surface, is_u, param, first, last)
    }

    /// Adaptor3d_IsoCurve(S, Iso, Param, WFirst, WLast)
    pub fn with_bounds(surface: &'a SurfaceAdaptor, is_u: bool, param: f64, first: f64, last: f64) -> Result<Self> {
        let s = surface;
        let (lo, hi) = if is_u { (s.first_v_parameter(), s.last_v_parameter()) } else { (s.first_u_parameter(), s.last_u_parameter()) };
        let mut c = IsoCurve {
            surface,
            is_u,
            first: if first < lo { lo } else { first },
            last: if hi < last { hi } else { last },
            parameter: param,
            bezier: OnceLock::new(),
            bspline: OnceLock::new(),
        };
        let mut adjust = |is_u_direction: bool, from: f64, period: f64, tol: f64| {
            if is_u_direction == is_u {
                c.parameter = elclib::adjust_periodic(from, from + period, tol, c.parameter, param).0;
            } else {
                (c.first, c.last) = elclib::adjust_periodic(from, from + period, tol, c.first, c.last);
            }
        };
        if s.is_u_periodic()? {
            adjust(true, s.first_u_parameter(), s.u_period()?, s.u_resolution(precision::confusion())?);
        }
        if s.is_v_periodic()? {
            adjust(false, s.first_v_parameter(), s.v_period()?, s.v_resolution(precision::confusion())?);
        }
        Ok(c)
    }

    /// Trim(First, Last)
    pub fn trim(&self, first: f64, last: f64) -> Result<IsoCurve<'a>> {
        Self::with_bounds(self.surface, self.is_u, self.parameter, first, last)
    }
    pub fn surface(&self) -> &'a SurfaceAdaptor {
        self.surface
    }
    pub fn is_u_iso(&self) -> bool {
        self.is_u
    }
    pub fn parameter(&self) -> f64 {
        self.parameter
    }
    pub fn first_parameter(&self) -> f64 {
        self.first
    }
    pub fn last_parameter(&self) -> f64 {
        self.last
    }
    pub fn continuity(&self) -> Result<Shape> {
        if self.is_u { self.surface.v_continuity() } else { self.surface.u_continuity() }
    }

    /// The bounds of the intervals of the surface and the places of those inside the curve.
    fn surface_intervals(&self, s: Shape) -> Result<Vec<f64>> {
        let t = if self.is_u { self.surface.v_intervals(s)? } else { self.surface.u_intervals(s)? };
        if t.len() <= 2 {
            return Ok(vec![self.first, self.last]);
        }
        let mut inside = vec![self.first];
        inside.extend(t.into_iter().skip_while(|&x| x <= self.first).take_while(|&x| !(x >= self.last)));
        inside.push(self.last);
        Ok(inside)
    }
    pub fn nb_intervals(&self, s: Shape) -> Result<i32> {
        Ok(self.surface_intervals(s)?.len() as i32 - 1)
    }
    pub fn intervals(&self, s: Shape) -> Result<Vec<f64>> {
        self.surface_intervals(s)
    }

    pub fn is_closed(&self) -> Result<bool> {
        if self.is_u { self.surface.is_v_closed() } else { self.surface.is_u_closed() }
    }
    pub fn is_periodic(&self) -> Result<bool> {
        if self.is_u { self.surface.is_v_periodic() } else { self.surface.is_u_periodic() }
    }
    pub fn period(&self) -> Result<f64> {
        if self.is_u { self.surface.v_period() } else { self.surface.u_period() }
    }
    pub fn resolution(&self, r3d: f64) -> f64 {
        precision::parametric(r3d)
    }

    fn uv(&self, u: f64) -> (f64, f64) {
        if self.is_u { (self.parameter, u) } else { (u, self.parameter) }
    }
    pub fn d0(&self, u: f64) -> Result<Pnt> {
        let (u, v) = self.uv(u);
        self.surface.d0(u, v)
    }
    pub fn d1(&self, u: f64) -> Result<CurveD1> {
        let (u, v) = self.uv(u);
        let d = self.surface.d1(u, v)?;
        Ok(CurveD1 { p: d.p, d1: if self.is_u { d.d1v } else { d.d1u } })
    }
    pub fn d2(&self, u: f64) -> Result<CurveD2> {
        let (u, v) = self.uv(u);
        let d = self.surface.d2(u, v)?;
        let (d1, d2) = if self.is_u { (d.d1v, d.d2v) } else { (d.d1u, d.d2u) };
        Ok(CurveD2 { p: d.p, d1, d2 })
    }
    pub fn d3(&self, u: f64) -> Result<CurveD3> {
        let (u, v) = self.uv(u);
        let d = self.surface.d3(u, v)?;
        let (d1, d2, d3) = if self.is_u { (d.d1v, d.d2v, d.d3v) } else { (d.d1u, d.d2u, d.d3u) };
        Ok(CurveD3 { p: d.p, d1, d2, d3 })
    }
    pub fn dn(&self, u: f64, n: i32) -> Result<Vec3> {
        if self.is_u { self.surface.dn(self.parameter, u, 0, n) } else { self.surface.dn(u, self.parameter, n, 0) }
    }

    pub fn get_type(&self) -> CurveType {
        let basis = || self.surface.basis_curve().map_or(CurveType::OtherCurve, |c| c.get_type());
        match (self.surface.eval_type(), self.is_u) {
            (SurfaceType::Plane, _) => CurveType::Line,
            (SurfaceType::Cylinder | SurfaceType::Cone | SurfaceType::SurfaceOfExtrusion, true) => CurveType::Line,
            (SurfaceType::Cylinder | SurfaceType::Cone | SurfaceType::SurfaceOfRevolution, false) => CurveType::Circle,
            (SurfaceType::Sphere | SurfaceType::Torus, _) => CurveType::Circle,
            (SurfaceType::BezierSurface, _) => CurveType::BezierCurve,
            (SurfaceType::BSplineSurface, _) => CurveType::BSplineCurve,
            (SurfaceType::SurfaceOfRevolution, true) | (SurfaceType::SurfaceOfExtrusion, false) => basis(),
            _ => CurveType::OtherCurve,
        }
    }

    pub fn line(&self) -> Result<Lin> {
        let d = self.d1(0.)?;
        Ok(Lin::from_pnt_dir(d.p, Dir::from_vec(d.d1)?))
    }
    fn way(&self) -> Result<Vec3> {
        Ok(Vec3::from_dir(&self.surface.direction()?).multiplied(self.parameter))
    }
    pub fn circle(&self) -> Result<Circ> {
        let (s, p) = (self.surface, self.parameter);
        match (s.eval_type(), self.is_u) {
            (SurfaceType::Cylinder, false) => {
                let c = s.cylinder()?;
                Ok(elslib::cylinder_v_iso(c.position(), c.radius(), p))
            }
            (SurfaceType::Cone, false) => {
                let c = s.cone()?;
                Ok(elslib::cone_v_iso(c.position(), c.ref_radius(), c.semi_angle(), p))
            }
            (SurfaceType::Sphere, is_u) => {
                let c = s.sphere()?;
                Ok(if is_u { elslib::sphere_u_iso(c.position(), c.radius(), p) } else { elslib::sphere_v_iso(c.position(), c.radius(), p) })
            }
            (SurfaceType::Torus, is_u) => {
                let c = s.torus()?;
                let (a, b) = (c.major_radius(), c.minor_radius());
                Ok(if is_u { elslib::torus_u_iso(c.position(), a, b, p) } else { elslib::torus_v_iso(c.position(), a, b, p) })
            }
            (SurfaceType::SurfaceOfRevolution, false) => {
                let from = self.d0(0.)?;
                let ax = s.axe_of_revolution()?;
                if Lin::new(ax).contains(&from, precision::confusion()) {
                    return Ok(Circ::new(Ax2::from_pnt_dir(from, *ax.direction()), 0.)?);
                }
                let towards = Vec3::from_points(ax.location(), &from);
                let mut axes = Ax3::new(*ax.location(), *ax.direction(), Dir::from_vec(towards)?)?;
                let v = Vec3::from_points(axes.location(), &from);
                let (h, radius) = (v.dot(&Vec3::from_dir(axes.direction())), v.dot(&Vec3::from_dir(axes.x_direction())));
                axes.translate(&Vec3::from_dir(axes.direction()).multiplied(h));
                Ok(Circ::new(axes.ax2()?, radius)?)
            }
            (SurfaceType::SurfaceOfRevolution, true) => Ok(s.basis_curve()?.circle()?.rotated(&s.axe_of_revolution()?, p)),
            (SurfaceType::SurfaceOfExtrusion, _) => Ok(s.basis_curve()?.circle()?.translated(&self.way()?)),
            _ => Err(NO_CURVE),
        }
    }
    pub fn ellipse(&self) -> Result<Elips> {
        if self.surface.eval_type() != SurfaceType::SurfaceOfExtrusion {
            return Err(NO_CURVE);
        }
        Ok(self.surface.basis_curve()?.ellipse()?.translated(&self.way()?))
    }
    pub fn hyperbola(&self) -> Result<Hypr> {
        Err(NO_CURVE)
    }
    pub fn parabola(&self) -> Result<Parab> {
        Err(NO_CURVE)
    }

    /// The profile that the curve is a copy of, on a turned or drawn surface.
    fn profile(&self) -> Result<CurveAdaptor> {
        match (self.surface.eval_type(), self.is_u) {
            (SurfaceType::SurfaceOfRevolution, true) | (SurfaceType::SurfaceOfExtrusion, false) => self.surface.basis_curve(),
            _ => Err(NO_CURVE),
        }
    }
    fn is_of_poles(&self) -> bool {
        matches!(self.surface.eval_type(), SurfaceType::BezierSurface | SurfaceType::BSplineSurface)
    }
    pub fn degree(&self) -> Result<i32> {
        if !self.is_of_poles() {
            return self.profile()?.degree();
        }
        if self.is_u { self.surface.v_degree() } else { self.surface.u_degree() }
    }
    pub fn is_rational(&self) -> Result<bool> {
        if !self.is_of_poles() {
            return self.profile()?.is_rational();
        }
        if self.is_u { self.surface.is_v_rational() } else { self.surface.is_u_rational() }
    }
    pub fn nb_poles(&self) -> Result<i32> {
        if !self.is_of_poles() {
            return self.profile()?.nb_poles();
        }
        if self.is_u { self.surface.nb_v_poles() } else { self.surface.nb_u_poles() }
    }
    pub fn nb_knots(&self) -> Result<i32> {
        if self.surface.eval_type() != SurfaceType::BSplineSurface {
            return self.profile()?.nb_knots();
        }
        let s = self.surface.bspline()?;
        Ok(if self.is_u { s.nb_v_knots() } else { s.nb_u_knots() })
    }

    /// A spline of the profile, where the curve lies.
    fn placed(&self, mut c: Curve) -> Result<Curve> {
        if self.surface.eval_type() == SurfaceType::SurfaceOfRevolution {
            c.rotate(&self.surface.axe_of_revolution()?, self.parameter)?;
        } else {
            c.translate(&self.way()?)?;
        }
        Ok(c)
    }
    pub fn bezier(&self) -> Result<&BezierCurve> {
        if let Some(c) = self.bezier.get() {
            return Ok(c);
        }
        let _aside = occt_parallel::work::Aside::begin();
        let c = match self.surface.eval_type() {
            SurfaceType::SurfaceOfRevolution | SurfaceType::SurfaceOfExtrusion => {
                self.placed(Curve::Bezier(self.surface.basis_curve()?.bezier()?))?
            }
            _ if self.is_u => self.surface.bezier()?.u_iso(self.parameter)?,
            _ => self.surface.bezier()?.v_iso(self.parameter)?,
        };
        let Curve::Bezier(c) = c else { return Err(NO_CURVE) };
        Ok(self.bezier.get_or_init(|| c))
    }
    pub fn bspline(&self) -> Result<&BSplineCurve> {
        if let Some(c) = self.bspline.get() {
            return Ok(c);
        }
        let _aside = occt_parallel::work::Aside::begin();
        let c = match self.surface.eval_type() {
            SurfaceType::SurfaceOfRevolution | SurfaceType::SurfaceOfExtrusion => {
                self.placed(Curve::BSpline(self.surface.basis_curve()?.bspline()?))?
            }
            _ if self.is_u => self.surface.bspline()?.u_iso(self.parameter)?,
            _ => self.surface.bspline()?.v_iso(self.parameter)?,
        };
        let Curve::BSpline(c) = c else { return Err(NO_CURVE) };
        Ok(self.bspline.get_or_init(|| c))
    }
}

impl CurveTool for IsoCurve<'_> {
    fn first_parameter(&self) -> f64 {
        self.first
    }
    fn last_parameter(&self) -> f64 {
        self.last
    }
    fn get_type(&self) -> CurveType {
        self.get_type()
    }
    fn nb_intervals(&self, s: Shape) -> occt_extrema::Result<i32> {
        Ok(self.nb_intervals(s)?)
    }
    fn intervals(&self, s: Shape) -> occt_extrema::Result<Vec<f64>> {
        Ok(self.intervals(s)?)
    }
    fn is_periodic(&self) -> occt_extrema::Result<bool> {
        Ok(self.is_periodic()?)
    }
    fn period(&self) -> occt_extrema::Result<f64> {
        Ok(self.period()?)
    }
    fn resolution(&self, r3d: f64) -> f64 {
        self.resolution(r3d)
    }
    fn value(&self, u: f64) -> occt_extrema::Result<Pnt> {
        Ok(self.d0(u)?)
    }
    fn d1(&self, u: f64) -> occt_extrema::Result<(Pnt, Vec3)> {
        let d = self.d1(u)?;
        Ok((d.p, d.d1))
    }
    fn d2(&self, u: f64) -> occt_extrema::Result<(Pnt, Vec3, Vec3)> {
        let d = self.d2(u)?;
        Ok((d.p, d.d1, d.d2))
    }
    fn dn(&self, u: f64, n: i32) -> occt_extrema::Result<Vec3> {
        Ok(self.dn(u, n)?)
    }
    fn line(&self) -> occt_extrema::Result<Lin> {
        Ok(self.line()?)
    }
    fn circle(&self) -> occt_extrema::Result<Circ> {
        Ok(self.circle()?)
    }
    fn ellipse(&self) -> occt_extrema::Result<Elips> {
        Ok(self.ellipse()?)
    }
    fn hyperbola(&self) -> occt_extrema::Result<Hypr> {
        Ok(self.hyperbola()?)
    }
    fn parabola(&self) -> occt_extrema::Result<Parab> {
        Ok(self.parabola()?)
    }
    fn bezier(&self) -> occt_extrema::Result<&BezierCurve> {
        Ok(self.bezier()?)
    }
    fn bspline(&self) -> occt_extrema::Result<&BSplineCurve> {
        Ok(self.bspline()?)
    }
}
