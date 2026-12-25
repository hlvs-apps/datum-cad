// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! GeomFill_SweepSectionGenerator: the sections that GeomFill_AppSweep makes a surface of.
//!
//! OCCT makes only one kind of them, the arcs round a path between two curves (myType 0). The kinds that move a
//! section along the path have no caller there and are not here.

use occt_brepadaptor::CurveAdaptor;
use occt_brepbuilder2::gcpnts::QuasiUniformDeflection;
use occt_convert::geom_convert::curve_to_bspline_curve;
use occt_convert::ParameterisationType;
use occt_geom::{BSplineCurve, Circle, Curve, CurveType, Ellipse, GeomAdaptorCurve, GeomCurve, HCurve, Hyperbola, Line, Parabola, Shape, TrimmedCurve};
use occt_gp::precision::{angular, confusion, is_infinite};
use occt_gp::{elclib, Ax2, Dir, Pnt, Pnt2d, Vec2d, Vec3};
use std::sync::Arc;

use crate::app_blend::SectionGenerator;
use crate::{Error, Result};

/// GeomAdaptor::MakeCurve
fn make_curve(c: &CurveAdaptor) -> Result<HCurve> {
    let curve = match c.get_type() {
        CurveType::Line => Curve::Line(Line::from_lin(&c.line()?)),
        CurveType::Circle => Curve::Circle(Circle::from_circ(&c.circle()?)),
        CurveType::Ellipse => Curve::Ellipse(Ellipse::from_elips(&c.ellipse()?)),
        CurveType::Hyperbola => Curve::Hyperbola(Hyperbola::from_hypr(&c.hyperbola()?)),
        CurveType::Parabola => Curve::Parabola(Parabola::from_parab(&c.parabola()?)),
        CurveType::BezierCurve => Curve::Bezier(c.bezier()?),
        CurveType::BSplineCurve => Curve::BSpline(c.bspline()?),
        _ => return Err(Error::Domain("GeomAdaptor::MakeCurve : OtherCurve")),
    };
    let (first, last) = (c.first_parameter(), c.last_parameter());
    if first != curve.first_parameter() || last != curve.last_parameter() {
        return Ok(Arc::new(Curve::Trimmed(TrimmedCurve::new(Arc::new(curve), first, last, true, false)?)));
    }
    Ok(Arc::new(curve))
}

/// The arcs of one radius round a path, from a first curve to a last one.
#[derive(Clone, Debug)]
pub struct SweepSectionGenerator {
    path: BSplineCurve,
    adaptors: [CurveAdaptor; 3],
    radius: f64,
    nb_sections: i32,
}

impl SweepSectionGenerator {
    /// The generator with its Perform(): one section after the other, evenly along the path, as many as
    /// a polygon near the path has points, and 21 for each of its spans at least.
    pub fn new(path: &CurveAdaptor, first: &CurveAdaptor, last: &CurveAdaptor, radius: f64) -> Result<Self> {
        let bspline = curve_to_bspline_curve(&*make_curve(path)?, ParameterisationType::TgtThetaOver2)?;
        let on_path = GeomAdaptorCurve::new(&Arc::new(Curve::BSpline(bspline.clone())))?;
        let (u1, u2) = (bspline.first_parameter(), bspline.last_parameter());
        let (p1, p2, p3) = (on_path.value(u1)?, on_path.value((u1 + u2) / 2.)?, on_path.value(u2)?);
        let length = p1.distance(&p2) + p2.distance(&p3);
        let polygon = QuasiUniformDeflection::new_all(&on_path, 1.0e-5 * length, Shape::C1)?;
        let mut nb_sections = 21 * (bspline.nb_knots() - 1);
        if polygon.is_done() {
            nb_sections = nb_sections.max(polygon.nb_points()?);
        }
        Ok(SweepSectionGenerator { path: bspline, adaptors: [path.clone(), first.clone(), last.clone()], radius, nb_sections })
    }

    pub fn nb_sections(&self) -> i32 {
        self.nb_sections
    }
}

impl SectionGenerator for SweepSectionGenerator {
    fn get_shape(&self) -> (usize, usize, i32, usize) {
        (7, 2, 6, 0)
    }

    fn knots(&self, tknots: &mut [f64]) {
        tknots.copy_from_slice(&[0., 1.]);
    }

    fn mults(&self, tmults: &mut [i32]) {
        tmults.copy_from_slice(&[7, 7]);
    }

    /// Without derivatives: the answer is always false.
    fn section_d1(
        &self,
        p: i32,
        poles: &mut [Pnt],
        _dpoles: &mut [Vec3],
        poles2d: &mut [Pnt2d],
        _dpoles2d: &mut [Vec2d],
        weights: &mut [f64],
        _dweights: &mut [f64],
    ) -> Result<bool> {
        self.section(p, poles, poles2d, weights)?;
        Ok(false)
    }

    fn section(&self, p: i32, poles: &mut [Pnt], _poles2d: &mut [Pnt2d], weights: &mut [f64]) -> Result<()> {
        let [path, first, last] = &self.adaptors;
        let coef = (p as f64 - 1.) / (self.nb_sections as f64 - 1.);
        let u = (1. - coef) * path.first_parameter() + coef * path.last_parameter();
        let on_path = path.value(u)?;
        let mut alpha = u - path.first_parameter();
        alpha /= path.last_parameter() - path.first_parameter();
        let at = |c: &CurveAdaptor| -> Result<Pnt> {
            let (f, l) = (c.first_parameter(), c.last_parameter());
            let mut u = (1. - alpha) * f + alpha * l;
            if c.get_type() == CurveType::Line && (is_infinite(f) || is_infinite(l)) {
                u = elclib::parameter_lin(&c.line()?, &on_path);
            }
            Ok(c.value(u)?)
        };
        let (p1, p2) = (at(first)?, at(last)?);
        let mut arc = None;
        if p1.distance(&p2) >= confusion() {
            let to_first = Vec3::from_points(&on_path, &p1);
            let normal = to_first.crossed(&Vec3::from_points(&on_path, &p2));
            let axis = Ax2::new(on_path, Dir::from_vec(normal)?, Dir::from_vec(to_first)?)?;
            let angle = elclib::circle_parameter(&axis, &p2);
            if angle >= angular() {
                arc = Some((axis, angle));
            }
        }
        let Some((axis, angle)) = arc else {
            poles.fill(p1);
            weights.fill(1.);
            return Ok(());
        };
        let circle = Arc::new(Curve::Circle(Circle::new(axis, self.radius)?));
        let arc = Arc::new(Curve::Trimmed(TrimmedCurve::with_defaults(circle, 0., angle)?));
        let arc = curve_to_bspline_curve(&arc, ParameterisationType::QuasiAngular)?;
        for (to, from) in poles.iter_mut().zip(arc.poles()) {
            *to = *from;
        }
        for (to, from) in weights.iter_mut().zip(arc.weights()) {
            *to = from;
        }
        Ok(())
    }

    fn parameter(&self, p: i32) -> f64 {
        let (u1, u2) = (self.path.first_parameter(), self.path.last_parameter());
        if p == 1 {
            u1
        } else if p == self.nb_sections {
            u2
        } else {
            ((self.nb_sections - p) as f64 * u1 + (p - 1) as f64 * u2) / (self.nb_sections - 1) as f64
        }
    }
}
