// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomFill_Pipe.{hxx,lxx,cxx}`: the surface of a pipe: a circle or given sections along a path, or the arc round a
//! path between two curves.

use std::f64::consts::PI;
use std::sync::Arc;

use occt_brepadaptor::{Curve2dAdaptor, CurveAdaptor, CurveOnSurface, SurfaceAdaptor};
use occt_geom::geom2d::HCurve2d;
use occt_geom::{
    BSplineSurface, Circle, Curve, CurveType, CylindricalSurface, Geom2dAdaptorCurve, GeomAdaptorCurve, GeomAdaptorSurface,
    GeomCurve, HCurve, HSurface, RectangularTrimmedSurface, Shape, Surface, ToroidalSurface,
};
use occt_gp::{elclib, gp, precision, Ax1, Ax2, Ax3, Dir, Lin, Pnt, Torus, Vec3};
use occt_projapprox::project_on_plane::CLProps3d;

use crate::app_blend::{AppBlendApprox, AppSurf};
use crate::circular_blend_func::CircularBlendFunc;
use crate::error::{Error, Result};
use crate::geomlib::axe_of_inertia;
use crate::location::{CurveAndTrihedron, GuideTrihedron, LocationGuide, LocationLaw};
use crate::profiler::GeomFillLine;
use crate::section::{NSections, SectionLaw, UniformSection};
use crate::section_placement::{Section, SectionPlacement};
use crate::sweep::{ApproxStyle, Sweep};
use crate::sweep_approx::SweepApproximation;
use crate::sweep_section_generator::SweepSectionGenerator;
use crate::trihedron::{
    ConstantBiNormal, CorrectedFrenet, Darboux, Fixed, Frenet, GuideTrihedronAC, GuideTrihedronPlan, PipeError, TrihedronKind,
    TrihedronLaw,
};

/// What the pipe is made of.
enum Law {
    /// Sections moved along the path. None when the path has no frame.
    Section(Option<(Box<dyn LocationLaw>, Box<dyn SectionLaw>)>),
    /// myType 4: arcs round the path (the first of the three) between two curves.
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
        let loc = along(Box::new(CorrectedFrenet::new(false)), &adaptor(path)?)?;
        Ok(Self::of(Law::Section(Some((Box::new(loc), Box::new(sec)))), radius))
    }

    /// A pipe of one section, put at its place on the path.
    fn uniform(mut loc: impl LocationLaw + 'static, path: &CurveAdaptor, section: &HCurve) -> Result<Pipe> {
        let (moved, _) = placed(&mut loc, path, section)?;
        let sec = UniformSection::new(&moved, path.first_parameter(), path.last_parameter())?;
        Ok(Self::of(Law::Section(Some((Box::new(loc), Box::new(sec)))), 0.))
    }

    /// `GeomFill_Pipe(Path, FirstSect, Option)`: a section along the path, in the frame named by the option.
    pub fn with_section(path: &HCurve, section: &HCurve, option: TrihedronKind) -> Result<Pipe> {
        const EPS: f64 = 1.0e-9;
        let on_path = adaptor(path)?;
        let law: Box<dyn TrihedronLaw> = match option {
            TrihedronKind::CorrectedFrenet => Box::new(CorrectedFrenet::new(false)),
            TrihedronKind::Darboux | TrihedronKind::Frenet => Box::new(Frenet::new()),
            TrihedronKind::Fixed => {
                let (tangent, normal) = frame_at(path, path.first_parameter(), EPS)?;
                Box::new(Fixed::new(&tangent.unwrap_or(Vec3::new(0., 0., 1.)), &normal.unwrap_or(Vec3::new(0., 1., 0.)))?)
            }
            TrihedronKind::ConstantNormal => {
                let mut frenet = along(Box::new(Frenet::new()), &on_path)?;
                let (_, place) = placed(&mut frenet, &on_path, section)?;
                let (_, normal) = frame_at(section, place.parameter_on_section(), EPS)?;
                Box::new(ConstantBiNormal::new(&normal.map_or(Ok(Dir::DY), Dir::from_vec)?))
            }
            _ => return Err(Error::Construction("GeomFill::Init : Unknown Option")),
        };
        Self::uniform(along(law, &on_path)?, &on_path, section)
    }

    /// `GeomFill_Pipe(Path, Support, FirstSect)`: a section along a path on a surface, in its Darboux frame.
    pub fn on_surface(path: &HCurve2d, support: &HSurface, section: &HCurve) -> Result<Pipe> {
        let on = CurveOnSurface::new(
            Curve2dAdaptor::Geom(Geom2dAdaptorCurve::new(path)?),
            SurfaceAdaptor::Geom(GeomAdaptorSurface::new(support)?),
        )?;
        let on_path = CurveAdaptor::OnSurface(Box::new(on));
        Self::uniform(along(Box::new(Darboux::new()), &on_path)?, &on_path, section)
    }

    /// `GeomFill_Pipe(Path, Curve1, Direction)`: a section along the path, whose frame keeps a direction.
    pub fn with_direction(path: &HCurve, section: &HCurve, direction: &Dir) -> Result<Pipe> {
        let on_path = adaptor(path)?;
        Self::uniform(along(Box::new(ConstantBiNormal::new(direction)), &on_path)?, &on_path, section)
    }

    /// `GeomFill_Pipe(Path, Guide, FirstSect, byACR, rotat)`: a section along the path, turned by a guide. Points
    /// of the two curves belong together by their lengths, or by the plane across the path; with `rotat` the
    /// section keeps touching the guide.
    pub fn with_guide(path: &HCurve, guide: &CurveAdaptor, section: &HCurve, by_acr: bool, rotat: bool) -> Result<Pipe> {
        let on_path = adaptor(path)?;
        let law = if by_acr {
            GuideTrihedron::Ac(Box::new(GuideTrihedronAC::new(guide)?))
        } else {
            GuideTrihedron::Plan(Box::new(GuideTrihedronPlan::new(guide)?))
        };
        let mut loc = LocationGuide::new(law)?;
        loc.set_curve(&on_path)?;
        let (moved, _) = placed(&mut loc, &on_path, section)?;
        let (first, last) = (on_path.first_parameter(), on_path.last_parameter());
        let sec = UniformSection::new(&moved, first, last)?;
        if rotat {
            loc.set(Box::new(UniformSection::new(&moved, first, last)?), rotat, first, last, 0.)?;
        }
        Ok(Self::of(Law::Section(Some((Box::new(loc), Box::new(sec)))), 0.))
    }

    /// `GeomFill_Pipe(Path, NSections)`: sections along the path, each where it lies.
    pub fn with_sections(path: &HCurve, sections: &[HCurve]) -> Result<Pipe> {
        let on_path = adaptor(path)?;
        let mut loc = along(Box::new(CorrectedFrenet::new(false)), &on_path)?;
        let mut curves = Vec::new();
        let mut params = Vec::new();
        for s in sections {
            let (moved, place) = placed(&mut loc, &on_path, s)?;
            curves.push(moved);
            params.push(place.parameter_on_path());
        }
        check_sense(&mut curves)?;
        let mut again = true;
        while again {
            occt_parallel::tick();
            again = false;
            for i in 0..params.len() {
                for j in i..params.len() {
                    if params[i] > params[j] {
                        params.swap(i, j);
                        curves.swap(i, j);
                        again = true;
                    }
                }
            }
        }
        if params.windows(2).any(|p| (p[1] - p[0]).abs() < precision::p_confusion()) {
            return Err(Error::Construction("GeomFill_Pipe::Init with NSections : invalid parameters"));
        }
        Self::between_sections(loc, curves, params, path)
    }

    /// `GeomFill_Pipe(Path, FirstSect, LastSect)`: from the first section at the start of the path to the last one
    /// at its end.
    pub fn from_to(path: &HCurve, first: &HCurve, last: &HCurve) -> Result<Pipe> {
        let on_path = adaptor(path)?;
        let mut loc = CurveAndTrihedron::new(Box::new(CorrectedFrenet::new(false)));
        if !loc.set_curve(&on_path)? {
            let mut pipe = Self::of(Law::Section(None), 0.);
            pipe.status = PipeError::ImpossibleContact;
            return Ok(pipe);
        }
        let mut curves = Vec::new();
        for s in [first, last] {
            let mut place = SectionPlacement::new(&Section::Curve(s.clone()))?;
            // As in OCCT both are placed at the start.
            place.perform_at(&on_path, path.first_parameter(), precision::confusion())?;
            curves.push(place.section(&mut loc, false, false)?);
        }
        check_sense(&mut curves)?;
        Self::between_sections(loc, curves, vec![path.first_parameter(), path.last_parameter()], path)
    }

    fn between_sections(loc: CurveAndTrihedron, curves: Vec<Curve>, params: Vec<f64>, path: &HCurve) -> Result<Pipe> {
        let first = curves.first().ok_or(Error::NoSuchObject("GeomFill_Pipe: no section"))?;
        let (uf, ul) = (first.first_parameter(), first.last_parameter());
        let sec = NSections::with_bounds(curves, params, uf, ul, path.first_parameter(), path.last_parameter())?;
        Ok(Self::of(Law::Section(Some((Box::new(loc), Box::new(sec)))), 0.))
    }

    /// `GeomFill_Pipe(Path, Curve1, Curve2, Radius)`: the arcs of radius `radius` round the path that go from the first
    /// curve to the second.
    pub fn between(path: &CurveAdaptor, curve1: &CurveAdaptor, curve2: &CurveAdaptor, radius: f64) -> Pipe {
        Self::of(Law::Between(Box::new([path.clone(), curve1.clone(), curve2.clone()])), radius)
    }

    /// `Perform(WithParameters, Polynomial)`: the arcs of a type 4 pipe are approximated section by section; with
    /// parameters, the sections keep those of the path.
    pub fn perform_sections(&mut self, with_parameters: bool, polynomial: bool) -> Result<()> {
        let (path, first, last) = match &self.law {
            Law::Between(curves) => {
                let [path, first, last] = &**curves;
                (path, first, last)
            }
            Law::Section(Some(_)) => return self.perform(1.0e-4, polynomial, Shape::C1, 11, 30),
            Law::Section(None) => return Err(Error::Construction("GeomFill_Pipe")),
        };
        if polynomial {
            // The polynomial arcs have one pole more than OCCT's generator says. The weights are then read from
            // before the start of an array, and what stands there ends the approximation without a surface.
            return Ok(());
        }
        if let Some((surface, exch_uv)) = k_part_t4(path, first, last, self.radius)? {
            self.surface = Some(Arc::new(surface));
            self.exch_uv = exch_uv;
            self.status = PipeError::PipeOk;
            return Ok(());
        }
        let sections = SweepSectionGenerator::new(path, first, last, self.radius)?;
        let line = GeomFillLine::new(sections.nb_sections());
        let mut app = AppSurf::with_params(4, 8, precision::approximation(), precision::p_approximation(), 0, with_parameters);
        app.perform_with_max_p(&line, &sections, 30)?;
        if app.is_done() {
            let s = BSplineSurface::new_rational(
                app.surf_poles(),
                app.surf_weights(),
                app.nb_v_poles(),
                app.surf_u_knots(),
                app.surf_v_knots(),
                app.surf_u_mults(),
                app.surf_v_mults(),
                app.u_degree(),
                app.v_degree(),
                false,
                false,
            )?;
            self.surface = Some(Arc::new(Surface::BSpline(s)));
            self.error = app.tol_reached().0;
            self.status = PipeError::PipeOk;
        }
        Ok(())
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
            // OCCT returns at once when the path has no frame.
            Law::Section(None) => {}
            Law::Section(Some((loc, sec))) => {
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

fn adaptor(c: &HCurve) -> Result<CurveAdaptor> {
    Ok(CurveAdaptor::Geom(GeomAdaptorCurve::new(c)?))
}

fn along(law: Box<dyn TrihedronLaw>, path: &CurveAdaptor) -> Result<CurveAndTrihedron> {
    let mut loc = CurveAndTrihedron::new(law);
    loc.set_curve(path)?;
    Ok(loc)
}

/// The section in the frame of the path at the place where it lies.
fn placed(loc: &mut dyn LocationLaw, path: &CurveAdaptor, section: &HCurve) -> Result<(Curve, SectionPlacement)> {
    let mut place = SectionPlacement::new(&Section::Curve(section.clone()))?;
    place.perform(path, precision::confusion())?;
    Ok((place.section(loc, false, false)?, place))
}

/// Tangent and normal of a curve; where the curve is straight, any normal. None where there is no tangent.
fn frame_at(c: &HCurve, u: f64, eps: f64) -> Result<(Option<Vec3>, Option<Vec3>)> {
    let eval = |u: f64, order: i32| -> occt_projapprox::Result<(Pnt, [Vec3; 3])> {
        Ok(match order {
            0 => (c.d0(u)?, [Vec3::default(); 3]),
            1 => c.d1(u).map(|d| (d.p, [d.d1, Vec3::default(), Vec3::default()]))?,
            2 => c.d2(u).map(|d| (d.p, [d.d1, d.d2, Vec3::default()]))?,
            _ => c.d3(u).map(|d| (d.p, [d.d1, d.d2, d.d3]))?,
        })
    };
    let mut props = CLProps3d::new(&eval, 2, eps);
    props.set_parameter(u)?;
    if !props.is_tangent_defined()? {
        return Ok((None, None));
    }
    let tangent = props.tangent(c.first_parameter(), c.last_parameter())?;
    let normal =
        if props.curvature()? > eps { props.normal()? } else { *Ax2::from_pnt_dir(Pnt::new(0., 0., 0.), tangent).x_direction() };
    Ok((Some(Vec3::from_dir(&tangent).normalized()?), Some(Vec3::from_dir(&normal).normalized()?)))
}

/// `CheckSense`: turns the sections that go round the other way than the first. Of a straight section the sense is
/// not known; then it and those after it stay.
fn check_sense(curves: &mut [Curve]) -> Result<()> {
    const NB: usize = 21;
    let Some((first, others)) = curves.split_first_mut() else {
        return Ok(());
    };
    let h = (first.first_parameter() - first.last_parameter()).abs() / 20.;
    let inertia = |c: &Curve| -> Result<(Ax2, bool)> {
        let (f, l) = (c.first_parameter(), c.last_parameter());
        let mut u = f;
        let mut points = Vec::with_capacity(NB);
        for _ in 0..NB {
            points.push(c.d0(u)?);
            u += h;
            if (u - f) * (u - l) > 0. {
                u = l;
            }
        }
        axe_of_inertia(&points, 1.0e-7)
    };
    // The angles of three steps in the middle, seen from the centre.
    let angles = |c: &Curve, centre: &Pnt, axis: &Dir| -> Result<[f64; 3]> {
        let mut u = (c.first_parameter() + c.last_parameter() - h) / 2. - h;
        let mut from = c.d0(u)?;
        let mut turns = [0.; 3];
        for turn in &mut turns {
            u += h;
            let to = c.d0(u)?;
            *turn = Vec3::from_points(centre, &from).angle_with_ref(&Vec3::from_points(centre, &to), &Vec3::from_dir(axis))?;
            from = to;
        }
        Ok(turns)
    };
    let (reference, mut straight) = inertia(first)?;
    let axis = *reference.direction();
    let alpha = angles(first, reference.location(), &axis)?;
    for c in others {
        let (frame, singular) = inertia(c)?;
        straight |= singular;
        let beta = angles(c, frame.location(), &axis)?;
        let turns = |a: f64| a.abs() > precision::confusion();
        let known: Vec<bool> = (0..3).filter(|&i| turns(alpha[i]) && turns(beta[i])).map(|i| alpha[i] * beta[i] > 0.).collect();
        let same = match known[..] {
            [a, b, c] => (a && (b || c)) || (b && c),
            [a, b] => a || b,
            [a] => a,
            _ => true,
        };
        if !straight && !same {
            c.reverse();
        }
    }
    Ok(())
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
