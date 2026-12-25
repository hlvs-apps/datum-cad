// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomFill_Pipe.{hxx,lxx,cxx}`: the surface of a pipe.
//!
//! Two of its constructors are here: a circle along a path, and the arc round a path between two curves, which the
//! offset of shells needs. The others sweep given sections.

use std::f64::consts::PI;
use std::sync::Arc;

use occt_brepadaptor::CurveAdaptor;
use occt_geom::{
    BSplineSurface, Circle, Curve, CurveType, CylindricalSurface, GeomAdaptorCurve, GeomCurve, HCurve, HSurface,
    RectangularTrimmedSurface, Shape, Surface, ToroidalSurface,
};
use occt_gp::{elclib, gp, precision, Ax1, Ax2, Ax3, Dir, Lin, Pnt, Torus, Vec3};

use crate::circular_blend_func::CircularBlendFunc;
use crate::error::{Error, Result};
use crate::location::{CurveAndTrihedron, LocationLaw};
use crate::section::UniformSection;
use crate::sweep::{ApproxStyle, Sweep};
use crate::sweep_approx::SweepApproximation;
use crate::trihedron::{CorrectedFrenet, PipeError};

/// What the pipe is made of.
enum Law {
    /// myType 1: a section moved along the path.
    Section { loc: Box<CurveAndTrihedron>, sec: Box<UniformSection> },
    /// myType 4: arcs round the path between two curves: the path, the first and the last curve.
    Between(Box<[CurveAdaptor; 3]>),
}

/// `GeomFill_Pipe`.
pub struct Pipe {
    radius: f64,
    error: f64,
    law: Law,
    surface: Option<HSurface>,
    exch_uv: bool,
    k_part: bool,
    status: PipeError,
}

impl Pipe {
    fn of(law: Law, radius: f64) -> Pipe {
        Pipe { radius, error: 0., law, surface: None, exch_uv: false, k_part: true, status: PipeError::PipeNotOk }
    }

    /// `GeomFill_Pipe(Path, Radius)`: a circle along the path.
    pub fn round(path: &HCurve, radius: f64) -> Result<Pipe> {
        let mut c = Circle::new(gp::XOY, radius)?;
        c.rotate(&gp::OZ, PI / 2.)?;
        let sec = UniformSection::new(&Curve::Circle(c), path.first_parameter(), path.last_parameter())?;
        let mut loc = CurveAndTrihedron::new(Box::new(CorrectedFrenet::new(false)));
        // The law takes a GeomAdaptor_Curve or any Adaptor3d_Curve.
        #[allow(clippy::useless_conversion)]
        loc.set_curve(&GeomAdaptorCurve::new(path)?.into())?;
        Ok(Self::of(Law::Section { loc: Box::new(loc), sec: Box::new(sec) }, radius))
    }

    /// `GeomFill_Pipe(Path, Curve1, Curve2, Radius)`: the arcs of radius `radius` round the path that go from the first
    /// curve to the second.
    pub fn between(path: &CurveAdaptor, curve1: &CurveAdaptor, curve2: &CurveAdaptor, radius: f64) -> Pipe {
        Self::of(Law::Between(Box::new([path.clone(), curve1.clone(), curve2.clone()])), radius)
    }

    /// `Perform(Tol, Polynomial, Conti, MaxDegree, NbMaxSegment)`. C++ defaults: C1, 11, 30. `Perform()` without
    /// arguments is `perform(1.0e-4, false, C1, 11, 30)` for a section along a path.
    pub fn perform(&mut self, tol: f64, polynomial: bool, conti: Shape, deg_max: i32, nb_max_segment: i32) -> Result<()> {
        let the_conti = match conti {
            Shape::C0 => Shape::C0,
            Shape::G1 | Shape::C1 => Shape::C1,
            _ => Shape::C2,
        };
        match &mut self.law {
            Law::Between(curves) => {
                let [path, first, last] = &**curves;
                if let Some((surface, exch_uv)) = k_part_t4(path, first, last, self.radius)? {
                    self.surface = Some(Arc::new(surface));
                    self.exch_uv = exch_uv;
                    self.status = PipeError::PipeOk;
                    return Ok(());
                }
                let mut func = CircularBlendFunc::new(path, first, last, self.radius, polynomial)?;
                let mut app = SweepApproximation::new(&mut func);
                app.perform(
                    path.first_parameter(),
                    path.last_parameter(),
                    tol,
                    tol,
                    0.,
                    0.01,
                    the_conti,
                    deg_max,
                    nb_max_segment,
                )?;
                if app.is_done() {
                    let s = BSplineSurface::new_rational(
                        app.surf_poles(),
                        app.surf_weights(),
                        app.nb_v_poles(),
                        app.u_knots(),
                        app.v_knots(),
                        app.u_mults(),
                        app.v_mults(),
                        app.u_degree(),
                        app.v_degree(),
                        false,
                        false,
                    )?;
                    self.surface = Some(Arc::new(Surface::BSpline(s)));
                    self.error = app.max_error_on_surf()?;
                    self.status = PipeError::PipeOk;
                }
            }
            Law::Section { loc, sec } => {
                let mut sweep = Sweep::new(&mut **loc, self.k_part);
                sweep.set_tolerance(tol, 1., 1.0e-5, 1.);
                sweep.build(&mut **sec, ApproxStyle::Location, the_conti, deg_max, nb_max_segment)?;
                if sweep.is_done() {
                    let s = sweep.surface().ok_or(Error::NullObject("GeomFill_Sweep::Surface"))?;
                    self.surface = Some(Arc::new(s.clone()));
                    self.error = sweep.error_on_surface();
                    self.status = PipeError::PipeOk;
                }
            }
        }
        Ok(())
    }

    pub fn surface(&self) -> Option<&HSurface> {
        self.surface.as_ref()
    }
    /// The path runs along u: the section along v.
    pub fn exchange_uv(&self) -> bool {
        self.exch_uv
    }
    /// `GenerateParticularCase(B)`: whether a path that allows it gives a cylinder, a torus and the like.
    pub fn set_generate_particular_case(&mut self, b: bool) {
        self.k_part = b;
    }
    pub fn error_on_surf(&self) -> f64 {
        self.error
    }
    pub fn is_done(&self) -> bool {
        self.status == PipeError::PipeOk
    }
    pub fn status(&self) -> PipeError {
        self.status
    }
}

/// `KPartT4`: a cylinder from three parallel lines, a torus from three circles of one axis. The flag says that the
/// path runs along u.
fn k_part_t4(path: &CurveAdaptor, first: &CurveAdaptor, last: &CurveAdaptor, radius: f64) -> Result<Option<(Surface, bool)>> {
    let (f0, l0) = (path.first_parameter(), path.last_parameter());
    let length = |c: &CurveAdaptor| c.last_parameter() - c.first_parameter();
    let start = |c: &CurveAdaptor| c.value(c.first_parameter());
    let towards = |a: &Pnt, b: &Pnt| Dir::from_vec(Vec3::from_points(a, b));
    let (ang, conf) = (precision::angular(), precision::confusion());

    if [path, first, last].iter().all(|c| c.get_type() == CurveType::Line) {
        let a0: Ax1 = *path.line()?.position();
        let d0 = *a0.direction();
        let d1 = *first.line()?.direction();
        let d2 = *last.line()?.direction();
        if !d0.is_equal(&d1, ang) || !d1.is_equal(&d2, ang) {
            return Ok(None);
        }
        let len0 = length(path);
        if (length(first) - len0).abs() > conf || (length(last) - len0).abs() > conf {
            return Ok(None);
        }
        // The first points lie across the path.
        let (p0, p1, p2) = (start(path)?, start(first)?, start(last)?);
        let v1 = towards(&p0, &p1)?;
        let v2 = towards(&p0, &p2)?;
        if v1.dot(&d0).abs() > conf || v2.dot(&d0).abs() > conf {
            return Ok(None);
        }
        let z_ref = v1.crossed(&v2)?;
        let mut axis = Ax3::new(*a0.location(), d0, v1)?;
        if z_ref.dot(&d0) < 0. {
            axis.y_reverse();
        }
        // The iso u = 0 is not to lie in the result.
        axis.rotate(&Ax1::new(p0, z_ref), -PI / 2.);
        let cylinder = Surface::Cylinder(CylindricalSurface::new(axis, radius)?);
        let alpha = v1.angle_with_ref(&v2, &z_ref);
        let s = RectangularTrimmedSurface::with_bounds(cylinder, PI / 2., PI / 2. + alpha, f0, l0)?;
        return Ok(Some((Surface::RectangularTrimmed(s), false)));
    }

    if [path, first, last].iter().all(|c| c.get_type() == CurveType::Circle) {
        // The three arcs have the same angle, one axis, and start in one section.
        let turn = |c: &CurveAdaptor| c.first_parameter() - c.last_parameter();
        let alp0 = turn(path);
        if (alp0 - turn(first)).abs() > ang || (alp0 - turn(last)).abs() > ang {
            return Ok(None);
        }
        let ci = path.circle()?;
        let a0: Ax2 = *ci.position();
        let a1: Ax2 = *first.circle()?.position();
        let a2: Ax2 = *last.circle()?.position();
        let (p0, p1, p2) = (start(path)?, start(first)?, start(last)?);
        if !a0.direction().is_equal(a1.direction(), ang) || !a1.direction().is_equal(a2.direction(), ang) {
            return Ok(None);
        }
        let l = Lin::new(*a0.axis());
        if !l.contains(a1.location(), conf) || !l.contains(a2.location(), conf) {
            return Ok(None);
        }
        let v1 = towards(&p0, &p1)?;
        let v2 = towards(&p0, &p2)?;
        let y_ref = Dir::from_vec(elclib::circle_dn(f0, &a0, ci.radius(), 1))?;
        if v1.dot(&y_ref).abs() > conf || v2.dot(&y_ref).abs() > conf {
            return Ok(None);
        }
        let mut t = Torus::new(Ax3::from_ax2(&a0), ci.radius(), radius)?;
        let x_ref = towards(a0.location(), &p0)?;
        // The torus opens by at most PI in v.
        let mut vv1 = v1.angle_with_ref(&x_ref, &y_ref);
        let mut vv2 = v2.angle_with_ref(&x_ref, &y_ref);
        let delta_v = v2.angle_with_ref(&v1, &y_ref);
        if delta_v < 0. {
            t.v_reverse();
            vv1 = -vv1;
            vv2 = 2. * PI + vv1 - delta_v;
        }
        let torus = Surface::Torus(ToroidalSurface::from_torus(&t));
        let s = RectangularTrimmedSurface::with_bounds(torus, f0, l0, vv1, vv2)?;
        return Ok(Some((Surface::RectangularTrimmed(s), true)));
    }
    Ok(None)
}
