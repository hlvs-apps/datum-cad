// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeCustom_BSplineRestriction and ShapeCustom_RestrictionParameters: splines of at most a given degree and number of
//! segments, on demand without weights, by approximation.

use std::cell::Cell;
use std::sync::Arc;

use occt_approx2::approx_curve::ApproxCurve3d;
use occt_approx2::approx_surface::ApproxSurface;
use occt_brepbuilder2::modifier::{Modification, NewSurface};
use occt_convert::ParameterisationType::QuasiAngular;
use occt_geom::geom2d::{BSplineCurve2d, OffsetCurve2d, TrimmedCurve2d};
use occt_geom::{
    BSplineCurve, BSplineSurface, GeomAdaptorCurve, GeomAdaptorSurface, OffsetCurve, OffsetSurface, RectangularTrimmedSurface, Shape as Smoothness,
    SurfaceOfLinearExtrusion, SurfaceOfRevolution, TrimmedCurve,
};
use occt_gp::Trsf;
use occt_projapprox::geom2d_convert_approx::ApproxCurve2dConvert;
use occt_shapeanalysis::prelude::*;
use occt_shapeanalysis::shape_analysis::ShapeAnalysisCurve;
use occt_shapeanalysis::shape_construct::{convert_curve_to_bspline, curve_to_bspline, curve_to_bspline_2d};
use occt_topo::brep::Continuity;

use super::{failed, pcurves_of, Answer, NewCurve};
use crate::{Error, Result};

/// ShapeCustom_RestrictionParameters: which geometry becomes a spline, and how far degree and segments may grow.
#[derive(Clone, Copy, Debug)]
pub struct RestrictionParameters {
    pub max_degree: i32,
    pub max_segments: i32,
    pub plane: bool,
    pub cone: bool,
    pub sphere: bool,
    pub cylinder: bool,
    pub torus: bool,
    pub bezier_surface: bool,
    pub revolution: bool,
    pub extrusion: bool,
    pub offset_surface: bool,
    /// Only the part of a surface under the face is converted.
    pub segment_surface: bool,
    pub curve3d: bool,
    pub offset_curve3d: bool,
    pub curve2d: bool,
    pub offset_curve2d: bool,
}

impl Default for RestrictionParameters {
    fn default() -> Self {
        RestrictionParameters {
            max_degree: 15,
            max_segments: 10000,
            plane: false,
            cone: false,
            sphere: false,
            cylinder: false,
            torus: false,
            bezier_surface: false,
            revolution: true,
            extrusion: true,
            offset_surface: true,
            segment_surface: true,
            curve3d: true,
            offset_curve3d: true,
            curve2d: true,
            offset_curve2d: true,
        }
    }
}

/// What ShapeCustom_BSplineRestriction is asked for.
#[derive(Clone, Copy, Debug)]
pub struct Restriction {
    pub approx_surface: bool,
    pub approx_curve3d: bool,
    pub approx_curve2d: bool,
    pub tol3d: f64,
    pub tol2d: f64,
    pub continuity3d: Smoothness,
    pub continuity2d: Smoothness,
    pub max_degree: i32,
    pub max_segments: i32,
    /// The degree is kept and the number of segments may grow; else the other way round.
    pub priority_degree: bool,
    /// Rational splines become polynomial ones.
    pub convert_rational: bool,
    pub parameters: RestrictionParameters,
}

pub struct BSplineRestriction {
    pub options: Restriction,
    converted: Cell<bool>,
    surface_error: Cell<f64>,
    curve3d_error: Cell<f64>,
    curve2d_error: Cell<f64>,
    nb_of_span: Cell<i32>,
}

impl Default for Restriction {
    fn default() -> Self {
        Restriction {
            approx_surface: true,
            approx_curve3d: true,
            approx_curve2d: true,
            tol3d: 0.01,
            tol2d: 1e-6,
            continuity3d: Smoothness::C1,
            continuity2d: Smoothness::C2,
            max_degree: 9,
            max_segments: 10000,
            priority_degree: true,
            convert_rational: false,
            parameters: RestrictionParameters::default(),
        }
    }
}

/// IntegerToGeomAbsShape.
fn smoothness(i: i32) -> Smoothness {
    match i {
        0 => Smoothness::C0,
        1 => Smoothness::C1,
        2 => Smoothness::C2,
        3 => Smoothness::C3,
        _ => Smoothness::CN,
    }
}

/// ContToInteger.
fn order(c: Smoothness) -> i32 {
    match c {
        Smoothness::C0 | Smoothness::G1 => 0,
        Smoothness::C1 | Smoothness::G2 => 1,
        Smoothness::C2 => 2,
        Smoothness::C3 => 3,
        Smoothness::CN => 4,
    }
}

fn max(a: f64, b: f64) -> f64 {
    if a < b { b } else { a }
}

fn min(a: f64, b: f64) -> f64 {
    if b < a { b } else { a }
}

/// What a curve is.
enum Kind<C> {
    Trimmed(C),
    Offset(C),
    Line,
    Conic,
    Bezier { degree: i32, rational: bool },
    BSpline { degree: i32, segments: i32, rational: bool },
    Other,
}

/// An approximation as a spline.
struct Approximation<C> {
    curve: C,
    degree: i32,
    segments: i32,
    done: bool,
    max_error: f64,
}

/// What the restriction needs of a curve in space or in the plane of the parameters.
trait Restricted: Clone {
    /// The tolerance of a curve that stays as it is.
    const PRECISION: f64;
    const IS_2D: bool;
    fn kind(&self) -> Kind<Self>;
    fn ends(&self) -> (f64, f64);
    fn smoothness(&self) -> Smoothness;
    fn is_periodic(&self) -> bool;
    fn copied(&self) -> Self;
    fn trimmed(&self, first: f64, last: f64) -> Result<Self>;
    /// The same offset of another curve.
    fn offset_of(&self, basis: Self) -> Result<Self>;
    /// The spline of degree 1 between two points.
    fn straight(&self, first: f64, last: f64) -> Result<Self>;
    fn to_bspline(&self) -> Result<Self>;
    fn approximated(&self, tol: f64, cont: Smoothness, segments: i32, degree: i32) -> Result<Option<Approximation<Self>>>;
    /// A spline with all knots moved.
    fn shifted(self, by: f64) -> Result<Self>;
}

impl Restricted for HCurve {
    const PRECISION: f64 = CONFUSION;
    const IS_2D: bool = false;
    fn kind(&self) -> Kind<Self> {
        match &**self {
            Curve::Trimmed(t) => Kind::Trimmed(t.basis_curve().clone()),
            Curve::Offset(o) => Kind::Offset(o.basis_curve().clone()),
            Curve::Line(_) => Kind::Line,
            Curve::Circle(_) | Curve::Ellipse(_) | Curve::Hyperbola(_) | Curve::Parabola(_) => Kind::Conic,
            Curve::Bezier(b) => Kind::Bezier { degree: b.degree(), rational: b.is_rational() },
            Curve::BSpline(b) => Kind::BSpline { degree: b.degree(), segments: b.nb_knots() - 1, rational: b.is_rational() },
            #[allow(unreachable_patterns)]
            _ => Kind::Other,
        }
    }
    fn ends(&self) -> (f64, f64) {
        (self.first_parameter(), self.last_parameter())
    }
    fn smoothness(&self) -> Smoothness {
        self.continuity()
    }
    fn is_periodic(&self) -> bool {
        ShapeAnalysisCurve::is_periodic(self)
    }
    fn copied(&self) -> Self {
        Arc::new((**self).clone())
    }
    fn trimmed(&self, first: f64, last: f64) -> Result<Self> {
        Ok(Arc::new(Curve::Trimmed(TrimmedCurve::new(self.clone(), first, last, true, true)?)))
    }
    fn offset_of(&self, basis: Self) -> Result<Self> {
        let Curve::Offset(o) = &**self else { return Err(Error::InvalidInput("not an offset curve")) };
        Ok(Arc::new(Curve::Offset(OffsetCurve::new(basis, o.offset(), *o.direction(), false)?)))
    }
    fn straight(&self, first: f64, last: f64) -> Result<Self> {
        let poles = vec![self.value(first)?, self.value(last)?];
        Ok(Arc::new(Curve::BSpline(BSplineCurve::new(poles, vec![first, last], vec![2, 2], 1, false)?)))
    }
    fn to_bspline(&self) -> Result<Self> {
        Ok(Arc::new(Curve::BSpline(curve_to_bspline(self, QuasiAngular)?)))
    }
    fn approximated(&self, tol: f64, cont: Smoothness, segments: i32, degree: i32) -> Result<Option<Approximation<Self>>> {
        let a = ApproxCurve3d::new(&GeomAdaptorCurve::new(self)?, tol, cont, segments, degree)?;
        Ok(a.curve().map(|b| Approximation {
            degree: b.degree(),
            segments: b.nb_knots() - 1,
            curve: Arc::new(Curve::BSpline(b.clone())),
            done: a.is_done(),
            max_error: a.max_error(),
        }))
    }
    fn shifted(self, by: f64) -> Result<Self> {
        let Curve::BSpline(b) = &*self else { return Ok(self) };
        let mut b = b.clone();
        let knots: Vec<f64> = b.knots().iter().map(|k| k + by).collect();
        b.set_knots(&knots)?;
        Ok(Arc::new(Curve::BSpline(b)))
    }
}

impl Restricted for HCurve2d {
    const PRECISION: f64 = P_CONFUSION;
    const IS_2D: bool = true;
    fn kind(&self) -> Kind<Self> {
        match &**self {
            Curve2d::Trimmed(t) => Kind::Trimmed(t.basis_curve().clone()),
            Curve2d::Offset(o) => Kind::Offset(o.basis_curve().clone()),
            Curve2d::Line(_) => Kind::Line,
            Curve2d::Circle(_) | Curve2d::Ellipse(_) | Curve2d::Hyperbola(_) | Curve2d::Parabola(_) => Kind::Conic,
            Curve2d::Bezier(b) => Kind::Bezier { degree: b.degree(), rational: b.is_rational() },
            Curve2d::BSpline(b) => Kind::BSpline { degree: b.degree(), segments: b.nb_knots() - 1, rational: b.is_rational() },
            #[allow(unreachable_patterns)]
            _ => Kind::Other,
        }
    }
    fn ends(&self) -> (f64, f64) {
        (self.first_parameter(), self.last_parameter())
    }
    fn smoothness(&self) -> Smoothness {
        self.continuity()
    }
    fn is_periodic(&self) -> bool {
        ShapeAnalysisCurve::is_periodic_2d(self)
    }
    fn copied(&self) -> Self {
        Arc::new((**self).clone())
    }
    fn trimmed(&self, first: f64, last: f64) -> Result<Self> {
        Ok(Arc::new(Curve2d::Trimmed(TrimmedCurve2d::new(self.clone(), first, last, true, true)?)))
    }
    fn offset_of(&self, basis: Self) -> Result<Self> {
        let Curve2d::Offset(o) = &**self else { return Err(Error::InvalidInput("not an offset curve")) };
        Ok(Arc::new(Curve2d::Offset(OffsetCurve2d::new(basis, o.offset(), false)?)))
    }
    fn straight(&self, first: f64, last: f64) -> Result<Self> {
        let poles = vec![self.value(first)?, self.value(last)?];
        Ok(Arc::new(Curve2d::BSpline(BSplineCurve2d::new(poles, vec![first, last], vec![2, 2], 1, false)?)))
    }
    fn to_bspline(&self) -> Result<Self> {
        Ok(Arc::new(Curve2d::BSpline(curve_to_bspline_2d(self, QuasiAngular)?)))
    }
    fn approximated(&self, tol: f64, cont: Smoothness, segments: i32, degree: i32) -> Result<Option<Approximation<Self>>> {
        let a = ApproxCurve2dConvert::from_geom(self, tol, cont, segments, degree)?;
        Ok(a.curve().map(|b| Approximation {
            degree: b.degree(),
            segments: b.nb_knots() - 1,
            curve: Arc::new(Curve2d::BSpline(b.clone())),
            done: a.is_done(),
            max_error: a.max_error(),
        }))
    }
    fn shifted(self, by: f64) -> Result<Self> {
        let Curve2d::BSpline(b) = &*self else { return Ok(self) };
        let mut b = b.clone();
        let knots: Vec<f64> = b.knots().iter().map(|k| k + by).collect();
        b.set_knots(&knots)?;
        Ok(Arc::new(Curve2d::BSpline(b)))
    }
}

/// The answer to ConvertCurve.
enum Converted<C> {
    No,
    /// None is an empty handle, which a slip in OCCT leaves for an offset curve in the plane.
    Yes(Option<C>),
}

impl BSplineRestriction {
    pub fn new(options: Restriction) -> Self {
        BSplineRestriction {
            options,
            converted: Cell::new(false),
            surface_error: Cell::new(CONFUSION),
            curve3d_error: Cell::new(CONFUSION),
            curve2d_error: Cell::new(P_CONFUSION),
            nb_of_span: Cell::new(0),
        }
    }

    /// MaxErrors: of the surfaces, of the curves in space and of those in the parameters.
    pub fn max_errors(&self) -> (f64, f64, f64) {
        (self.surface_error.get(), self.curve3d_error.get(), self.curve2d_error.get())
    }

    pub fn nb_of_span(&self) -> i32 {
        self.nb_of_span.get()
    }

    /// IsConvertCurve3d and IsConvertCurve2d.
    fn is_convert_curve<C: Restricted>(&self, c: &C) -> bool {
        let p = &self.options.parameters;
        let (all, offsets) = if C::IS_2D { (p.curve2d, p.offset_curve2d) } else { (p.curve3d, p.offset_curve3d) };
        if all {
            return true;
        }
        match c.kind() {
            Kind::Trimmed(b) => self.is_convert_curve(&b),
            Kind::Offset(b) => offsets || self.is_convert_curve(&b),
            Kind::BSpline { degree, segments, rational } => {
                let many = if C::IS_2D { segments > self.options.max_segments } else { segments >= self.options.max_segments };
                degree > self.options.max_degree || many || (self.options.convert_rational && rational)
            }
            Kind::Bezier { degree, rational } => degree > self.options.max_degree || (self.options.convert_rational && rational),
            _ => false,
        }
    }

    fn is_convert_surface(&self, s: &HSurface) -> bool {
        let p = &self.options.parameters;
        let too_much = |ud: i32, vd: i32, rational: bool| ud > self.options.max_degree || vd > self.options.max_degree || (self.options.convert_rational && rational);
        match &**s {
            Surface::Plane(_) => p.plane,
            Surface::Cone(_) => p.cone,
            Surface::Sphere(_) => p.sphere,
            Surface::Cylinder(_) => p.cylinder,
            Surface::Torus(_) => p.torus,
            Surface::Revolution(r) => p.revolution || self.is_convert_curve(r.basis_curve()),
            Surface::LinearExtrusion(e) => p.extrusion || self.is_convert_curve(e.basis_curve()),
            Surface::RectangularTrimmed(t) => self.is_convert_surface(t.basis_surface()),
            Surface::Offset(o) => p.offset_surface || self.is_convert_surface(o.basis_surface()),
            Surface::BSpline(b) => {
                too_much(b.u_degree(), b.v_degree(), b.is_u_rational() || b.is_v_rational()) || (b.nb_u_knots() - 1) * (b.nb_v_knots() - 1) > self.options.max_segments
            }
            Surface::Bezier(b) => p.bezier_surface || too_much(b.u_degree(), b.v_degree(), b.is_u_rational() || b.is_v_rational()),
        }
    }

    /// Does an edge lie on a surface, or has it a pcurve, that is converted?
    fn is_convert_edge(&self, e: &Edge) -> bool {
        pcurves_of(e).iter().any(|(c, s, _)| (self.options.approx_surface && self.is_convert_surface(s)) || (self.options.approx_curve2d && self.is_convert_curve(c)))
    }

    /// ConvertCurve and ConvertCurve2d. With `is_convert` a curve that need not change is copied. `is_of` leaves an
    /// offset curve one, on a converted basis.
    fn convert_curve<C: Restricted>(&self, c: &C, is_convert: bool, first: f64, last: f64, tol: &mut f64, is_of: bool) -> Result<Converted<C>> {
        let all = if C::IS_2D { self.options.parameters.curve2d } else { self.options.parameters.curve3d };
        let keep = |tol: &mut f64| {
            if !is_convert {
                return Converted::No;
            }
            *tol = C::PRECISION;
            Converted::Yes(Some(c.copied()))
        };
        let my_tol = if C::IS_2D { self.options.tol2d } else { self.options.tol3d };
        // A spline that stands for the curve, itself converted when that is needed.
        let restricted = |s: C, tol: &mut f64| -> Result<Converted<C>> {
            Ok(match self.convert_curve(&s, is_convert, first, last, tol, false)? {
                Converted::No => {
                    *tol = P_CONFUSION;
                    Converted::Yes(Some(s))
                }
                yes => yes,
            })
        };
        match c.kind() {
            Kind::Trimmed(basis) => Ok(match self.convert_curve(&basis, is_convert, first, last, tol, is_of)? {
                Converted::No => keep(tol),
                yes => yes,
            }),
            Kind::Line if all => Ok(Converted::Yes(Some(c.straight(first, last)?))),
            Kind::Conic if all => {
                let t = c.trimmed(first, last)?;
                // The smoothness of the curves in the parameters serves for both.
                let spline = match t.approximated(my_tol, self.options.continuity2d, self.options.max_segments, 6)? {
                    Some(a) => a.curve,
                    None => t.to_bspline()?,
                };
                let shift = first - spline.ends().0;
                restricted(if shift.abs() > P_CONFUSION { spline.shifted(shift)? } else { spline }, tol)
            }
            Kind::Bezier { .. } if all => restricted(c.to_bspline()?, tol),
            Kind::Offset(basis) if is_of => match self.convert_curve(&basis, is_convert, first, last, tol, true)? {
                Converted::No => Ok(keep(tol)),
                Converted::Yes(None) => Err(Error::InvalidInput("ShapeCustom_BSplineRestriction: an offset curve without a basis")),
                Converted::Yes(Some(b)) if b.smoothness() != Smoothness::C0 => Ok(Converted::Yes(Some(c.offset_of(b)?))),
                Converted::Yes(_) => Ok(match self.convert_curve(c, is_convert, first, last, tol, false)? {
                    Converted::No => keep(tol),
                    Converted::Yes(_) if C::IS_2D => Converted::Yes(None),
                    yes => yes,
                }),
            },
            Kind::BSpline { degree, segments, rational } if !(self.options.convert_rational && rational) && degree <= self.options.max_degree && segments <= self.options.max_segments => {
                Ok(keep(tol))
            }
            Kind::Bezier { degree, rational } if !(self.options.convert_rational && rational) && degree <= self.options.max_degree => Ok(keep(tol)),
            Kind::BSpline { .. } | Kind::Bezier { .. } | Kind::Offset(_) => self.approximate(c, first, last, tol, my_tol, keep),
            _ => Ok(keep(tol)),
        }
    }

    /// The approximation in ConvertCurve: with less and less continuity, and once with more segments or a higher degree.
    fn approximate<C: Restricted>(&self, c: &C, first: f64, last: f64, tol: &mut f64, my_tol: f64, keep: impl Fn(&mut f64) -> Converted<C>) -> Result<Converted<C>> {
        let (pf, pl) = c.ends();
        let mut part = c.clone();
        if c.is_periodic() && first != last {
            part = c.trimmed(first, last)?;
        } else if pf < first - P_CONFUSION || pl > last + P_CONFUSION {
            let (f, l) = (max(first, pf), min(last, pl));
            if f != l {
                part = c.trimmed(f, l)?;
            }
        }
        let wanted = order(if C::IS_2D { self.options.continuity2d } else { self.options.continuity3d });
        let mut at_first = wanted.min(order(c.smoothness()));
        if at_first == 0 {
            at_first = wanted;
        }
        let p = &self.options.parameters;
        let (mut max_seg, mut max_deg) = (self.options.max_segments, self.options.max_degree);
        let mut cont = at_first;
        while cont >= 0 {
            occt_parallel::tick();
            let cont_2d = cont;
            for _ in 0..2 {
                // An exception asks for less continuity.
                let Ok(Some(a)) = part.approximated(my_tol, smoothness(if C::IS_2D { cont_2d } else { cont }), max_seg, max_deg) else { break };
                let is_bad = !a.done || a.max_error >= max(*tol, my_tol);
                let mut keeps = false;
                if self.options.priority_degree && (a.degree > max_deg || is_bad) {
                    if max_seg < p.max_segments {
                        max_seg = p.max_segments;
                        cont = at_first;
                        continue;
                    }
                    keeps = true;
                }
                let is_long = if C::IS_2D { a.segments >= max_seg } else { a.segments > p.max_segments };
                if !self.options.priority_degree && (is_long || is_bad) {
                    if max_deg < p.max_degree {
                        max_deg = p.max_degree;
                        cont = at_first;
                        continue;
                    }
                    keeps = true;
                }
                if keeps {
                    if let Converted::Yes(c) = keep(tol) {
                        return Ok(Converted::Yes(c));
                    }
                }
                self.converted.set(true);
                *tol = a.max_error;
                let error = if C::IS_2D { &self.curve2d_error } else { &self.curve3d_error };
                error.set(max(error.get(), a.max_error));
                return Ok(Converted::Yes(Some(a.curve)));
            }
            cont -= 1;
        }
        Ok(Converted::No)
    }

    fn curve_of_surface(&self, c: &HCurve, is_convert: bool, f: f64, l: f64, is_of: bool) -> Result<Option<HCurve>> {
        let mut tol = CONFUSION;
        Ok(match self.convert_curve(c, is_convert, max(f, c.first_parameter()), min(l, c.last_parameter()), &mut tol, is_of)? {
            Converted::Yes(c) => c,
            Converted::No => None,
        })
    }

    fn convert_surface(&self, surface: &HSurface, u: (f64, f64), v: (f64, f64), is_of: bool) -> Result<Option<HSurface>> {
        if !self.is_convert_surface(surface) {
            return Ok(None);
        }
        let p = &self.options.parameters;
        let mut s = surface.clone();
        match &**surface {
            Surface::Plane(pln) => {
                let poles = [pln.value(u.0, v.0)?, pln.value(u.0, v.1)?, pln.value(u.1, v.0)?, pln.value(u.1, v.1)?];
                let b = BSplineSurface::new(&poles, 2, &[u.0, u.1], &[v.0, v.1], &[2, 2], &[2, 2], 1, 1, false, false)?;
                return Ok(Some(Arc::new(Surface::BSpline(b))));
            }
            Surface::Revolution(r) => {
                let basis = r.basis_curve();
                let new = |c: HCurve| Arc::new(Surface::Revolution(SurfaceOfRevolution::new(c, &r.axis())));
                if !p.revolution {
                    return Ok(self.curve_of_surface(basis, false, v.0, v.1, is_of)?.map(new));
                }
                if matches!(&**basis, Curve::Offset(_)) {
                    if let Some(c) = self.curve_of_surface(basis, false, v.0, v.1, false)? {
                        s = new(c);
                    }
                }
            }
            Surface::LinearExtrusion(e) => {
                let basis = e.basis_curve();
                if !p.extrusion {
                    let c = self.curve_of_surface(basis, false, u.0, u.1, is_of)?;
                    return Ok(c.map(|c| Arc::new(Surface::LinearExtrusion(SurfaceOfLinearExtrusion::new(c, *e.direction())))));
                }
                let cnt = surface.continuity().min(Smoothness::C2);
                let b = convert_curve_to_bspline(basis, u.0, u.1, CONFUSION, cnt, self.options.max_segments, self.options.max_degree)?;
                let c = self.curve_of_surface(&Arc::new(Curve::BSpline(b)), true, u.0, u.1, is_of)?;
                let Some(Curve::BSpline(b)) = c.as_deref() else { return Err(Error::InvalidInput("ShapeCustom_BSplineRestriction: an extrusion without a spline")) };
                let shift = |to: f64| -> Result<Trsf> {
                    let mut t = Trsf::default();
                    t.set_translation_2p(&e.value(u.0, 0.)?, &e.value(u.0, to)?);
                    Ok(t)
                };
                return Ok(Some(Arc::new(Surface::BSpline(extruded(b, &shift(v.0)?, &shift(v.1)?, v)?))));
            }
            Surface::RectangularTrimmed(t) => {
                let (u1, u2, v1, v2) = t.bounds();
                return self.convert_surface(t.basis_surface(), (u1, u2), (v1, v2), is_of);
            }
            Surface::Offset(o) if is_of => {
                return match self.convert_surface(o.basis_surface(), u, v, true)? {
                    None => Ok(None),
                    Some(b) if b.continuity() != Smoothness::C0 => Ok(Some(Arc::new(Surface::Offset(OffsetSurface::new(b, o.offset(), false)?)))),
                    Some(_) => self.convert_surface(surface, u, v, false),
                };
            }
            Surface::Bezier(b) if p.bezier_surface => {
                let (ud, vd) = (b.u_degree(), b.v_degree());
                let (poles, weights) = (b.poles(), b.weights());
                let ends = [0., 1.];
                let b = BSplineSurface::new_rational(&poles, &weights, vd as usize + 1, &ends, &ends, &[ud + 1; 2], &[vd + 1; 2], ud, vd, false, false)?;
                let b: HSurface = Arc::new(Surface::BSpline(b));
                return Ok(Some(self.convert_surface(&b, u, v, is_of)?.unwrap_or(b)));
            }
            _ => {}
        }
        self.approximate_surface(surface, s, u, v)
    }

    /// The approximation in ConvertSurface.
    fn approximate_surface(&self, surface: &HSurface, mut s: HSurface, (uf, ul): (f64, f64), (vf, vl): (f64, f64)) -> Result<Option<HSurface>> {
        let p = &self.options.parameters;
        let wanted = if matches!(&*s, Surface::Offset(_)) { Smoothness::C0 } else { self.options.continuity3d };
        let (mut u1, mut u2, mut v1, mut v2) = s.bounds();
        let (mut shift_u, mut shift_v) = (0., 0.);
        let off = |a: f64, b: f64| (a - b).abs() > P_CONFUSION;
        if off(u1, uf) || off(u2, ul) || off(v1, vf) || off(v2, vl) {
            let mut is_trimmed = false;
            if !s.is_u_periodic() {
                (u1, u2) = (max(u1, uf), min(u2, ul));
                is_trimmed = true;
            }
            if !s.is_v_periodic() {
                (v1, v2) = (max(v1, vf), min(v2, vl));
                is_trimmed = true;
            }
            if is_trimmed && u1 != u2 && v1 != v2 {
                let t = RectangularTrimmedSurface::with_bounds(s, u1, u2, v1, v2)?;
                let (ur, _, vr, _) = t.bounds();
                (shift_u, shift_v) = (u1 - ur, v1 - vr);
                s = Arc::new(Surface::RectangularTrimmed(t));
            }
        }
        let mut cont = order(wanted).min(order(s.continuity()));
        if cont == 0 {
            cont = order(wanted);
        }
        let (mut cont_u, mut cont_v) = (cont, cont);
        let (mut max_seg, mut max_deg) = (self.options.max_segments, self.options.max_degree);
        loop {
            occt_parallel::tick();
            let (mut prev, mut new) = (precision::REAL_LAST, 0.);
            for i in 1..=10 {
                while cont_u >= 0 || cont_v >= 0 {
                    occt_parallel::tick();
                    let tol = self.options.tol3d * f64::from(i) / 2.;
                    let conts = [smoothness(cont_u), smoothness(cont_v)];
                    let sizes = (max_deg.max(0) as usize, max_seg.max(0) as usize);
                    let found = ApproxSurface::new(&s, tol, conts, [sizes.0; 2], sizes.1, 0).map_err(Error::from).and_then(|a| {
                        new = a.max_error();
                        match a.surface() {
                            Some(b) if a.is_done() && a.max_error() <= self.options.tol3d => self.finish_surface(surface, b.clone(), (shift_u, shift_v), a.max_error()).map(Some),
                            _ => Ok(None),
                        }
                    });
                    match found {
                        Ok(Some(b)) => return Ok(Some(b)),
                        Ok(None) => break,
                        // An exception asks for less continuity.
                        Err(_) if cont_u == 0 && cont_v == 0 => break,
                        Err(_) => (cont_u, cont_v) = (less(cont_u), less(cont_v)),
                    }
                }
                if prev <= new {
                    break;
                }
                prev = new;
            }
            if self.options.priority_degree {
                if max_seg >= p.max_segments {
                    return Ok(None);
                }
                if cont_u != 0 || cont_v != 0 {
                    (cont_u, cont_v) = (less(cont_u), less(cont_v));
                } else {
                    max_seg *= 2;
                }
                max_seg = max_seg.min(p.max_segments);
            } else {
                if max_deg >= p.max_degree {
                    return Ok(None);
                }
                max_deg = p.max_degree;
            }
        }
    }

    /// An approximation that is good enough: periodic as the surface was, and over its parameters.
    fn finish_surface(&self, surface: &HSurface, mut b: BSplineSurface, (shift_u, shift_v): (f64, f64), error: f64) -> Result<HSurface> {
        let spans = (b.nb_u_knots() - 1) * (b.nb_v_knots() - 1);
        if surface.is_u_periodic() {
            b.set_u_periodic();
        }
        if surface.is_v_periodic() {
            b.set_v_periodic();
        }
        self.converted.set(true);
        self.nb_of_span.set(self.nb_of_span.get() + spans);
        self.surface_error.set(max(self.surface_error.get(), error));
        let moved = |k: &[f64], by: f64| k.iter().map(|k| k + by).collect::<Vec<_>>();
        if shift_u.abs() > P_CONFUSION {
            b.set_u_knots(1, &moved(b.u_knots(), shift_u))?;
        }
        if shift_v.abs() > P_CONFUSION {
            b.set_v_knots(1, &moved(b.v_knots(), shift_v))?;
        }
        Ok(Arc::new(Surface::BSpline(b)))
    }
}

fn less(cont: i32) -> i32 {
    if cont > 0 { cont - 1 } else { cont }
}

/// ConvertExtrusion.
fn extruded(b: &BSplineCurve, shift_f: &Trsf, shift_l: &Trsf, v: (f64, f64)) -> Result<BSplineSurface> {
    let poles: Vec<Pnt> = b.poles().iter().flat_map(|p| [p.transformed(shift_f), p.transformed(shift_l)]).collect();
    let weights: Vec<f64> = b.weights().iter().flat_map(|w| [*w; 2]).collect();
    Ok(BSplineSurface::new_rational(&poles, &weights, 2, b.knots(), &[v.0, v.1], b.multiplicities(), &[2, 2], b.degree(), 1, b.is_periodic(), false)?)
}

impl Modification for BSplineRestriction {
    fn new_surface(&self, f: &Face) -> Answer<NewSurface> {
        if !self.options.approx_surface {
            return Ok(None);
        }
        self.converted.set(false);
        let (Some(s), loc) = bt::surface(f) else { return Ok(None) };
        let (mut uf, mut ul, mut vf, mut vl) = s.bounds();
        let (umin, umax, vmin, vmax) = occt_bnd::brep_bnd_lib::uv_bounds(f).map_err(failed)?;
        let part = self.options.parameters.segment_surface;
        if part || precision::is_infinite(uf) || precision::is_infinite(ul) {
            (uf, ul) = (umin, umax);
        }
        if part || precision::is_infinite(vf) || precision::is_infinite(vl) {
            (vf, vl) = (vmin, vmax);
        }
        let new = self.convert_surface(&s, (uf, ul), (vf, vl), !self.options.parameters.offset_surface).map_err(failed)?;
        Ok(new.map(|n| NewSurface { surface: Some(n), loc, tol: CONFUSION, rev_wires: false, rev_face: false }))
    }

    fn new_curve(&self, e: &Edge) -> Answer<NewCurve> {
        if !self.options.approx_curve3d {
            return Ok(None);
        }
        let (c, loc, first, last) = bt::curve(e);
        let mut tol = bt::tolerance_edge(e);
        let is_convert = self.is_convert_edge(e);
        let Some(c) = c else { return Ok(is_convert.then_some((None, loc, tol))) };
        match self.convert_curve(&c, is_convert, first, last, &mut tol, !self.options.parameters.offset_curve3d).map_err(failed)? {
            Converted::No => Ok(None),
            Converted::Yes(c) => Ok(Some((c, loc, bt::tolerance_edge(e)))),
        }
    }

    fn new_point(&self, v: &Vertex) -> Answer<(Pnt, f64)> {
        Ok(self.converted.get().then(|| (bt::pnt(v), bt::tolerance_vertex(v))))
    }

    fn new_curve2d(&self, e: &Edge, f: &Face, new_e: &Edge, _: Option<&Face>) -> Answer<(Option<HCurve2d>, f64)> {
        if !self.options.approx_curve2d && !self.options.approx_surface {
            return Ok(None);
        }
        let Some(s) = bt::surface(f).0 else { return Ok(None) };
        let ads = GeomAdaptorSurface::new(&s)?;
        let tol_edge = bt::tolerance_edge(e);
        let mut tol = min(ads.u_resolution(tol_edge), ads.v_resolution(tol_edge));
        let (Some(c), first, last) = pcurve(e, f) else { return Ok(None) };
        let is_convert = (self.options.approx_surface && self.is_convert_surface(&s))
            || (self.options.approx_curve3d && bt::curve(e).0.is_some_and(|c| self.is_convert_curve(&c)))
            || self.is_convert_edge(e);
        if !self.options.approx_curve2d {
            return Ok(is_convert.then(|| (Some(c.copied()), tol_edge)));
        }
        match self.convert_curve(&c, is_convert, first, last, &mut tol, !self.options.parameters.offset_curve2d).map_err(failed)? {
            Converted::Yes(c) => Ok(Some((c, tol_edge))),
            Converted::No => {
                if !new_e.is_same(e) {
                    Builder.range(new_e, first, last, false)?;
                }
                Ok(None)
            }
        }
    }

    fn new_parameter(&self, _: &Vertex, _: &Edge) -> Answer<(f64, f64)> {
        Ok(None)
    }

    fn continuity(&self, e: &Edge, f1: &Face, f2: &Face, _: &Edge, _: &Face, _: &Face) -> occt_brepbuilder2::Result<Continuity> {
        Ok(bt::continuity_faces(e, f1, f2))
    }
}
