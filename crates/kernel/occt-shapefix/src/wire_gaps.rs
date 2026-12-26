// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeFix_Wire, the gaps (ShapeFix_Wire_1.cxx): the ends of neighbouring curves are brought together, by other
//! ranges of the curves or, with `convert`, by B-splines whose end poles move.

use std::f64::consts::PI;
use std::sync::Arc;

use occt_approx2::approx_curve::{ApproxCurve2d, ApproxCurve3d};
use occt_brepadaptor::{Curve2dAdaptor, CurveAdaptor};
use occt_convert::{geom2d_convert, geom_convert, ParameterisationType};
use occt_extrema::geom_api::ProjectPointOnCurve;
use occt_extrema2::ext_cc::ExtremaCurveCurve;
use occt_extrema2::ext_cc2d::ExtremaCurveCurve2d;
use occt_extrema2::extrema2d::ProjectPointOnCurve2d;
use occt_geom::geom2d::{BSplineCurve2d, Line2d, OffsetCurve2d, TrimmedCurve2d};
use occt_geom::{BSplineCurve, Geom2dAdaptorCurve, GeomAdaptorCurve, OffsetCurve, TrimmedCurve};
use occt_gp::{Dir, Dir2d};
use occt_int2d::ginter::GInter;
use occt_int2d::intres2d::{Domain, IntersectionPoint};
use occt_shapeanalysis::prelude::*;
use occt_shapeanalysis::shape_analysis::{ShapeAnalysisCurve, ShapeAnalysisEdge, TransferParametersProj};
use occt_shapeanalysis::shape_construct::{curve_to_bspline, curve_to_bspline_2d};

use crate::shape_tolerance::ShapeFixShapeTolerance;
use crate::wire::ShapeFixWire;
use crate::{Error, Result};

fn enc(s: Status) -> i32 {
    encode_status(s)
}
fn max(a: f64, b: f64) -> f64 {
    if a < b {
        b
    } else {
        a
    }
}
fn min(a: f64, b: f64) -> f64 {
    if b < a {
        b
    } else {
        a
    }
}

/// AdjustOnPeriodic3d and 2d: the parameter moved by the period to the side of the range that is extended.
fn adjust_on_periodic(period: Option<f64>, takefirst: bool, first: f64, last: f64, param: f64) -> f64 {
    let Some(t) = period else { return param };
    let mut shift = -(first / t).trunc() * t;
    if first < 0. {
        shift += t;
    }
    let (sfirst, slast) = (first + shift, last + shift);
    if takefirst && param > slast && param > sfirst {
        return param - t - shift;
    }
    if !takefirst && param < slast && param < sfirst {
        return param + t - shift;
    }
    param
}

/// One of the two curves at a gap. `first` < `last` whatever the orientation of the edge.
struct End<C> {
    curve: C,
    first: f64,
    last: f64,
    reversed: bool,
    trimmed: bool,
    done: bool,
}

impl<C> End<C> {
    fn new(curve: C, cfirst: f64, clast: f64, reversed: bool, trimmed: bool) -> Self {
        let (first, last) = if reversed { (clast, cfirst) } else { (cfirst, clast) };
        End { curve, first, last, reversed, trimmed, done: false }
    }
    fn inside(&self, u: f64) -> bool {
        u > self.first && u < self.last
    }
}

type End3 = End<HCurve>;
type End2 = End<HCurve2d>;

impl End3 {
    fn period(&self) -> Option<f64> {
        if ShapeAnalysisCurve::is_periodic(&self.curve) {
            self.curve.period().ok()
        } else {
            None
        }
    }
    /// The range in which the curve is looked at; `at_first` when the gap is at its first parameter.
    fn domain(&self, at_first: bool) -> (f64, f64) {
        let diff = self.last - self.first;
        match &*self.curve {
            Curve::BSpline(_) | Curve::Bezier(_) => (self.curve.first_parameter(), self.curve.last_parameter()),
            Curve::Line(_) | Curve::Parabola(_) | Curve::Hyperbola(_) if at_first => (self.first - 10. * diff, self.last),
            Curve::Line(_) | Curve::Parabola(_) | Curve::Hyperbola(_) => (self.first, self.last + 10. * diff),
            Curve::Circle(_) | Curve::Ellipse(_) => (0., 2. * PI),
            _ => (self.first, self.last),
        }
    }
    /// The curve as a B-spline of its own. None when that fails.
    fn to_bspline(&self, preci: f64) -> Result<Option<BSplineCurve>> {
        let (first, last) = (self.first, self.last);
        Ok(match &*self.curve {
            Curve::BSpline(b) => {
                let (f, l) = (b.first_parameter(), b.last_parameter());
                if first > f || last < l {
                    Some(geom_convert::split_bspline_curve_params(b, max(first, f), min(last, l), CONFUSION, true)?)
                } else {
                    Some(b.clone())
                }
            }
            Curve::Circle(_) | Curve::Ellipse(_) | Curve::Hyperbola(_) | Curve::Parabola(_) => {
                let a = CurveAdaptor::Geom(GeomAdaptorCurve::with_bounds(&self.curve, first, last)?);
                let conv = ApproxCurve3d::new(&a, preci, occt_geom::Shape::C1, 9, 1000)?;
                if conv.is_done() || conv.has_result() {
                    conv.curve().cloned()
                } else {
                    None
                }
            }
            c => {
                let (f, l) = if self.period().is_some() { (first, last) } else { (max(first, c.first_parameter()), min(last, c.last_parameter())) };
                TrimmedCurve::new(self.curve.clone(), f, l, true, true)
                    .ok()
                    .and_then(|t| curve_to_bspline(&Arc::new(Curve::Trimmed(t)), ParameterisationType::TgtThetaOver2).ok())
            }
        })
    }
}

impl End2 {
    fn period(&self) -> Option<f64> {
        if ShapeAnalysisCurve::is_periodic_2d(&self.curve) {
            self.curve.period().ok()
        } else {
            None
        }
    }
    fn domain(&self, at_first: bool) -> (f64, f64) {
        let diff = self.last - self.first;
        match &*self.curve {
            Curve2d::BSpline(_) | Curve2d::Bezier(_) => (self.curve.first_parameter(), self.curve.last_parameter()),
            Curve2d::Line(_) | Curve2d::Parabola(_) | Curve2d::Hyperbola(_) if at_first => (self.first - 10. * diff, self.last),
            Curve2d::Line(_) | Curve2d::Parabola(_) | Curve2d::Hyperbola(_) => (self.first, self.last + 10. * diff),
            Curve2d::Circle(_) | Curve2d::Ellipse(_) => (0., 2. * PI),
            _ => (self.first, self.last),
        }
    }
    fn to_bspline(&self, tolu: f64, tolv: f64) -> Result<Option<BSplineCurve2d>> {
        let (first, last) = (self.first, self.last);
        Ok(match &*self.curve {
            Curve2d::BSpline(b) => {
                let (f, l) = (b.first_parameter(), b.last_parameter());
                if first > f || last < l {
                    Some(geom2d_convert::split_bspline_curve_params(b, max(first, f), min(last, l), P_CONFUSION, true)?)
                } else {
                    Some(b.clone())
                }
            }
            Curve2d::Circle(_) | Curve2d::Ellipse(_) | Curve2d::Hyperbola(_) | Curve2d::Parabola(_) => {
                let a = Curve2dAdaptor::Geom(Geom2dAdaptorCurve::with_bounds(&self.curve, first, last)?);
                let conv = ApproxCurve2d::new(&a, first, last, tolu, tolv, occt_geom::Shape::C1, 9, 1000)?;
                if conv.is_done() || conv.has_result() {
                    conv.curve().cloned()
                } else {
                    None
                }
            }
            c => {
                let (f, l) = if self.period().is_some() { (first, last) } else { (max(first, c.first_parameter()), min(last, c.last_parameter())) };
                TrimmedCurve2d::new(self.curve.clone(), f, l, true, true)
                    .ok()
                    .and_then(|t| curve_to_bspline_2d(&Arc::new(Curve2d::Trimmed(t)), ParameterisationType::TgtThetaOver2).ok())
            }
        })
    }
}

/// The basis of trimmed and offset curves, with the offsets added up.
fn basic_curve(c: &HCurve) -> Result<(HCurve, bool)> {
    let mut c = c.clone();
    let mut trimmed = false;
    let mut offset: Option<XYZ> = None;
    loop {
        occt_parallel::tick();
        let next = match &*c {
            Curve::Trimmed(t) => {
                trimmed = true;
                t.basis_curve().clone()
            }
            Curve::Offset(o) => {
                offset = Some(offset.unwrap_or(XYZ::new(0., 0., 0.)).added(o.direction().xyz().multiplied(o.offset())));
                o.basis_curve().clone()
            }
            _ => break,
        };
        c = next;
    }
    if let Some(v) = offset {
        c = Arc::new(Curve::Offset(OffsetCurve::new(c, v.modulus(), Dir::from_xyz(v)?, false)?));
    }
    Ok((c, trimmed))
}

fn basic_curve_2d(c: &HCurve2d) -> Result<(HCurve2d, bool)> {
    let mut c = c.clone();
    let mut trimmed = false;
    let mut offset: Option<f64> = None;
    loop {
        occt_parallel::tick();
        let next = match &*c {
            Curve2d::Trimmed(t) => {
                trimmed = true;
                t.basis_curve().clone()
            }
            Curve2d::Offset(o) => {
                offset = Some(offset.unwrap_or(0.) + o.offset());
                o.basis_curve().clone()
            }
            _ => break,
        };
        c = next;
    }
    if let Some(v) = offset {
        c = Arc::new(Curve2d::Offset(OffsetCurve2d::new(c, v, false)?));
    }
    Ok((c, trimmed))
}

/// The parameter of the point of the curve nearest to `p`.
fn nearest(p: &Pnt, c: &HCurve, dom: (f64, f64)) -> Result<Option<f64>> {
    let proj = ProjectPointOnCurve::with_range(p, c, dom.0, dom.1)?;
    let mut best: Option<(f64, i32)> = None;
    for i in 1..=proj.nb_points() {
        let dist = p.distance(&proj.point(i)?);
        if best.is_none_or(|b| b.0 > dist) {
            best = Some((dist, i));
        }
    }
    best.map(|b| proj.parameter(b.1).map_err(Into::into)).transpose()
}

fn nearest_2d(p: &Pnt2d, c: &HCurve2d, dom: (f64, f64)) -> Result<Option<(f64, Pnt2d)>> {
    let proj = ProjectPointOnCurve2d::init(p, c, dom.0, dom.1)?;
    let mut best: Option<(f64, i32)> = None;
    for i in 1..=proj.nb_points() {
        let dist = p.distance(&proj.point(i)?);
        if best.is_none_or(|b| b.0 > dist) {
            best = Some((dist, i));
        }
    }
    let Some((_, i)) = best else { return Ok(None) };
    Ok(Some((proj.parameter(i)?, proj.point(i)?)))
}

/// Keeps the smaller distance and where it was found.
fn keep_smaller<T: Copy>(best: &mut Option<(f64, T)>, dist: f64, at: T) {
    if best.is_none_or(|b| b.0 > dist) {
        *best = Some((dist, at));
    }
}

/// Every point where two curves meet: the points (0), then the first (1) and the last (2) of each common piece.
fn meeting_points(inter: &GInter) -> Result<Vec<(IntersectionPoint, u8)>> {
    let mut v = Vec::new();
    for i in 1..=inter.nb_points()? {
        v.push((*inter.point(i)?, 0));
    }
    for i in 1..=inter.nb_segments()? {
        let is = inter.segment(i)?;
        if is.has_first_point() {
            v.push((*is.first_point()?, 1));
        }
        if is.has_last_point() {
            v.push((*is.last_point()?, 2));
        }
    }
    Ok(v)
}

const TOLINT: f64 = P_CONFUSION;

fn domain_2d(c: &HCurve2d, a: f64, b: f64) -> Result<Domain> {
    Ok(Domain::new(&c.value(a)?, a, TOLINT, &c.value(b)?, b, TOLINT))
}

impl ShapeFixWire {
    pub fn fix_gaps3d(&mut self) -> Result<bool> {
        self.statuses.gaps3d = 0;
        let start = if self.modes.closed_wire { 1 } else { 2 };
        for convert in [false, true] {
            if convert || self.modes.fix_gaps_by_ranges {
                for i in start..=self.nb_edges() {
                    self.fix_gap3d(i, convert)?;
                    self.statuses.gaps3d |= self.statuses.last_fix;
                }
            }
        }
        Ok(decode_status(self.statuses.gaps3d, Status::Done))
    }

    pub fn fix_gaps2d(&mut self) -> Result<bool> {
        self.statuses.gaps2d = 0;
        let start = if self.modes.closed_wire { 1 } else { 2 };
        for convert in [false, true] {
            if convert || self.modes.fix_gaps_by_ranges {
                for i in start..=self.nb_edges() {
                    self.fix_gap2d(i, convert)?;
                    self.statuses.gaps2d |= self.statuses.last_fix;
                }
            }
        }
        Ok(decode_status(self.statuses.gaps2d, Status::Done))
    }

    fn own_context(&mut self) -> HReShape {
        if let Some(c) = self.context() {
            return c;
        }
        let c = HReShape::new();
        self.root.set_context(Some(c.clone()));
        c
    }

    /// FixGap3d(num, convert).
    pub fn fix_gap3d(&mut self, num: i32, convert: bool) -> Result<bool> {
        self.statuses.last_fix = 0;
        let ctx = self.own_context();
        let preci = self.root.precision();
        let nb = self.nb_edges();
        let n2 = if num > 0 { num } else { nb };
        let n1 = if n2 > 1 { n2 - 1 } else { nb };
        let e1 = as_e(&ctx.apply(&self.analyzer.edge(n1)));
        let e2 = as_e(&ctx.apply(&self.analyzer.edge(n2)));
        let sae = ShapeAnalysisEdge::new();
        let ((Some(cc1), cfirst1, clast1), (Some(cc2), cfirst2, clast2)) = (sae.curve3d(&e1, true), sae.curve3d(&e2, true)) else {
            self.statuses.last_fix |= enc(Status::Fail1);
            return Ok(false);
        };
        let (cpnt1, cpnt2) = (cc1.value(clast1)?, cc2.value(cfirst2)?);
        let gap = cpnt1.distance(&cpnt2);
        if !convert && gap <= preci {
            return Ok(false);
        }
        let (v1, v2) = (sae.last_vertex(&e1), sae.first_vertex(&e2));
        let mut vpnt = if v1.is_same(&v2) { point_of(&v1)? } else { Pnt::from_xyz(point_of(&v1)?.xyz().added(point_of(&v2)?.xyz()).multiplied(0.5)) };
        let (c1, trimmed1) = basic_curve(&cc1)?;
        let (c2, trimmed2) = basic_curve(&cc2)?;
        let mut s1 = End::new(c1, cfirst1, clast1, e1.orientation() == Orientation::Reversed, trimmed1);
        let mut s2 = End::new(c2, cfirst2, clast2, e2.orientation() == Orientation::Reversed, trimmed2);
        if convert {
            let near1 = cpnt1.distance(&vpnt) < preci;
            let near2 = cpnt2.distance(&vpnt) < preci;
            if near1 && near2 {
                return Ok(false);
            }
            let prec = self.analyzer.precision();
            let mut bsp1 = if near1 && n1 != n2 { None } else { s1.to_bspline(prec)? };
            let mut bsp2 = if near2 || n1 == n2 { None } else { s2.to_bspline(prec)? };
            if bsp1.is_none() {
                vpnt = cpnt1;
            } else if bsp2.is_none() {
                vpnt = cpnt2;
            }
            for (bsp, s, at_first) in [(&mut bsp1, &mut s1, true), (&mut bsp2, &mut s2, false)] {
                let Some(mut b) = bsp.take() else { continue };
                if b.degree() == 1 {
                    b.increase_degree(2)?;
                }
                let both = n1 == n2;
                if both || s.reversed == at_first {
                    b.set_pole(1, vpnt)?;
                }
                if both || s.reversed != at_first {
                    b.set_pole(b.nb_poles(), vpnt)?;
                }
                (s.first, s.last) = (b.first_parameter(), b.last_parameter());
                s.curve = Arc::new(Curve::BSpline(b));
                s.done = true;
            }
        } else if n1 == n2 {
            if matches!(&*s1.curve, Curve::Circle(_) | Curve::Ellipse(_)) {
                let diff = PI - (clast1 - cfirst2).abs() * 0.5;
                s1.first -= diff;
                s1.last += diff;
                s1.done = true;
            }
        } else {
            let mut dom1 = s1.domain(s1.reversed);
            let mut dom2 = s2.domain(!s2.reversed);
            let (mut ipar1, mut ipar2) = (clast1, cfirst2);
            let adjust1 = |s1: &End3, u: f64| adjust_on_periodic(s1.period(), s1.reversed, s1.first, s1.last, u);
            let adjust2 = |s2: &End3, u: f64| adjust_on_periodic(s2.period(), !s2.reversed, s2.first, s2.last, u);
            // Do the curves meet better at these parameters than now?
            let better = |s1: &End3, s2: &End3, u1: f64, u2: f64| -> Result<bool> {
                let (p1, p2) = (s1.curve.value(u1)?, s2.curve.value(u2)?);
                Ok(p1.distance(&p2) <= gap
                    && (cfirst1 - u1).abs() > P_CONFUSION
                    && (clast2 - u2).abs() > P_CONFUSION
                    && (s1.inside(u1) || s2.inside(u2) || cpnt1.distance(&p1) <= gap || cpnt2.distance(&p2) <= gap))
            };
            let u1 = adjust1(&s1, nearest(&vpnt, &s1.curve, dom1)?.unwrap_or(ipar1));
            let u2 = adjust2(&s2, nearest(&vpnt, &s2.curve, dom2)?.unwrap_or(ipar2));
            if better(&s1, &s2, u1, u2)? {
                (ipar1, ipar2) = (u1, u2);
                (s1.done, s2.done) = (true, true);
            }
            if !s1.done {
                dom1 = if s1.reversed { (ipar1, s1.last) } else { (s1.first, ipar1) };
                dom2 = if s2.reversed { (s2.first, ipar2) } else { (ipar2, s2.last) };
                let extr = ExtremaCurveCurve::with_ranges(&s1.curve, &s2.curve, dom1.0, dom1.1, dom2.0, dom2.1)?;
                if extr.nb_extrema() > 0 {
                    let find = || -> Result<Option<(f64, f64)>> {
                        let (mut near1, mut near2) = (None, None);
                        for i in 1..=extr.nb_extrema() {
                            let (uu1, uu2) = extr.parameters(i)?;
                            let (uu1, uu2) = (adjust1(&s1, uu1), adjust2(&s2, uu2));
                            if s1.curve.value(uu1)?.distance(&s2.curve.value(uu2)?) < CONFUSION {
                                keep_smaller(&mut near1, (cfirst1 - uu1).abs(), i);
                                keep_smaller(&mut near2, (clast2 - uu2).abs(), i);
                            }
                        }
                        let (uu1, uu2) = if let (Some((_, mut i1)), Some((_, i2))) = (near1, near2) {
                            if i1 != i2 {
                                let mid = |i: i32| -> Result<Pnt> {
                                    let (a, b) = extr.parameters(i)?;
                                    Ok(Pnt::from_xyz(s1.curve.value(a)?.xyz().added(s2.curve.value(b)?.xyz()).multiplied(0.5)))
                                };
                                if mid(i2)?.distance(&vpnt) < mid(i1)?.distance(&vpnt) {
                                    i1 = i2;
                                }
                            }
                            extr.parameters(i1)?
                        } else {
                            extr.lower_distance_parameters()?
                        };
                        let (uu1, uu2) = (adjust1(&s1, uu1), adjust2(&s2, uu2));
                        Ok(better(&s1, &s2, uu1, uu2)?.then_some((uu1, uu2)))
                    };
                    if let Ok(Some(u)) = find() {
                        (ipar1, ipar2) = u;
                        (s1.done, s2.done) = (true, true);
                    }
                }
            }
            // A curve that cannot be trimmed ends the work on both.
            for (s, ipar, old, at_first) in [(&mut s1, ipar1, clast1, true), (&mut s2, ipar2, cfirst2, false)] {
                if !s.done {
                    continue;
                }
                if ipar == old {
                    s.done = false;
                    continue;
                }
                if s.reversed == at_first {
                    s.first = ipar;
                } else {
                    s.last = ipar;
                }
                if s.trimmed {
                    match TrimmedCurve::new(s.curve.clone(), s.first, s.last, true, true) {
                        Ok(t) => s.curve = Arc::new(Curve::Trimmed(t)),
                        Err(_) => break,
                    }
                }
            }
        }
        if s1.done || s2.done {
            let (new_v1, new_v2) = self.new_gap_vertices(&ctx, &v1, &v2)?;
            let null = Shape::default();
            let b = Builder;
            for (s, e, n, v1, v2) in [(&s1, &e1, n1, &null, new_v1.as_shape()), (&s2, &e2, n2, new_v2.as_shape(), &null)] {
                if !s.done {
                    continue;
                }
                let new_e = ShapeBuildEdge.copy_replace_vertices(e, v1, v2);
                let fwd = new_e.oriented(Orientation::Forward);
                b.update_edge_curve(&fwd, Some(s.curve.clone()), &Location::default(), 0.)?;
                ShapeBuildEdge.set_range_3d(&fwd, s.first, s.last);
                self.finish_gap_edge(&ctx, e, &new_e, n)?;
            }
            self.statuses.last_fix |= enc(Status::Done1);
        } else if convert {
            self.statuses.last_fix |= enc(Status::Fail2);
        }
        Ok(s1.done || s2.done)
    }

    /// Copies of the vertices at a gap, with the smallest tolerance.
    fn new_gap_vertices(&self, ctx: &HReShape, v1: &Vertex, v2: &Vertex) -> Result<(Vertex, Vertex)> {
        if v1.is_null() || v2.is_null() {
            return Err(Error::NullObject("ShapeFix_Wire::FixGaps: an edge without vertices"));
        }
        let sfst = ShapeFixShapeTolerance;
        let new_v2 = as_v(&v2.empty_copied());
        sfst.set_tolerance(&new_v2, CONFUSION, ShapeEnum::Shape);
        ctx.replace(v2, &new_v2);
        if v1.is_same(v2) {
            return Ok((new_v2.oriented(Orientation::Reversed), new_v2));
        }
        let new_v1 = as_v(&v1.empty_copied());
        sfst.set_tolerance(&new_v1, CONFUSION, ShapeEnum::Shape);
        ctx.replace(v1, &new_v1);
        Ok((new_v1, new_v2))
    }

    /// The new edge gets the inner vertices of the old one and takes its place.
    fn finish_gap_edge(&mut self, ctx: &HReShape, old: &Edge, new_e: &Edge, n: i32) -> Result<()> {
        ShapeFixShapeTolerance.set_tolerance(new_e, CONFUSION, ShapeEnum::Edge);
        Builder.same_range(new_e, false)?;
        for v in TIter::new(old, false, true) {
            if matches!(v.orientation(), Orientation::Internal | Orientation::External) {
                let new_v = TransferParametersProj::copy_nm_vertex_edge(&as_v(&v), new_e, old)?;
                Builder.add(new_e, &new_v)?;
                ctx.replace(&v, &new_v);
            }
        }
        ctx.replace(old, new_e);
        self.wire_data().set(new_e, n);
        Ok(())
    }

    /// FixGap2d(num, convert).
    pub fn fix_gap2d(&mut self, num: i32, convert: bool) -> Result<bool> {
        self.statuses.last_fix = 0;
        if !self.is_ready() {
            return Ok(false);
        }
        let ctx = self.own_context();
        let preci = P_CONFUSION;
        let nb = self.nb_edges();
        let n2 = if num > 0 { num } else { nb };
        let n1 = if n2 > 1 { n2 - 1 } else { nb };
        let e1 = as_e(&ctx.apply(&self.analyzer.edge(n1)));
        let e2 = as_e(&ctx.apply(&self.analyzer.edge(n2)));
        let face = self.face();
        let sae = ShapeAnalysisEdge::new();
        let ((Some(pc1), cfirst1, clast1), (Some(pc2), cfirst2, clast2), false) =
            (sae.pcurve_face(&e1, &face, true), sae.pcurve_face(&e2, &face, true), self.wire_data().is_seam(n1) || self.wire_data().is_seam(n2))
        else {
            self.statuses.last_fix |= enc(Status::Fail1);
            return Ok(false);
        };
        let (cpnt1, cpnt2) = (pc1.value(clast1)?, pc2.value(cfirst2)?);
        let gap = cpnt1.distance(&cpnt2);
        if gap <= preci {
            return Ok(false);
        }
        let middle = Pnt2d::new((cpnt1.x() + cpnt2.x()) * 0.5, (cpnt1.y() + cpnt2.y()) * 0.5);
        let (c1, trimmed1) = basic_curve_2d(&pc1)?;
        let (c2, trimmed2) = basic_curve_2d(&pc2)?;
        let mut s1 = End::new(c1, cfirst1, clast1, e1.orientation() == Orientation::Reversed, trimmed1);
        let mut s2 = End::new(c2, cfirst2, clast2, e2.orientation() == Orientation::Reversed, trimmed2);
        if convert {
            let (mut tolu, mut tolv) = (0., 0.);
            if let Some(s) = self.surface() {
                let s = s.borrow();
                tolu = s.adaptor3d().u_resolution(self.analyzer.precision());
                tolv = s.adaptor3d().v_resolution(self.analyzer.precision());
            }
            let mut bsp1 = s1.to_bspline(tolu, tolv)?;
            let mut bsp2 = if n1 == n2 { None } else { s2.to_bspline(tolu, tolv)? };
            let mpnt = if bsp1.is_none() {
                cpnt1
            } else if bsp2.is_none() {
                cpnt2
            } else {
                middle
            };
            for (bsp, s, at_first) in [(&mut bsp1, &mut s1, true), (&mut bsp2, &mut s2, false)] {
                let Some(mut b) = bsp.take() else { continue };
                if b.degree() == 1 {
                    b.increase_degree(2)?;
                }
                let both = n1 == n2;
                if both || s.reversed == at_first {
                    b.set_pole(1, mpnt)?;
                }
                if both || s.reversed != at_first {
                    b.set_pole(b.nb_poles(), mpnt)?;
                }
                (s.first, s.last) = (b.first_parameter(), b.last_parameter());
                s.curve = Arc::new(Curve2d::BSpline(b));
                s.done = true;
            }
        } else if n1 == n2 {
            if matches!(&*s1.curve, Curve2d::Circle(_) | Curve2d::Ellipse(_)) {
                let diff = PI - (clast1 - cfirst2).abs() * 0.5;
                s1.first -= diff;
                s1.last += diff;
                s1.done = true;
            }
        } else {
            self.fix_gap2d_by_ranges(&mut s1, &mut s2, (cfirst1, clast1), (cfirst2, clast2), &cpnt1, &cpnt2, &middle)?;
        }
        if s1.done || s2.done {
            let (v1, v2) = (sae.last_vertex(&e1), sae.first_vertex(&e2));
            let (new_v1, new_v2) = self.new_gap_vertices(&ctx, &v1, &v2)?;
            let null = Shape::default();
            let b = Builder;
            for (s, e, n, v1, v2) in [(&s1, &e1, n1, &null, new_v1.as_shape()), (&s2, &e2, n2, new_v2.as_shape(), &null)] {
                if !s.done {
                    continue;
                }
                let new_e = ShapeBuildEdge.copy_replace_vertices(e, v1, v2);
                let fwd = new_e.oriented(Orientation::Forward);
                b.update_edge_pcurve_face(&fwd, Some(s.curve.clone()), &face, 0.)?;
                b.range_face(&fwd, &face, s.first, s.last)?;
                self.finish_gap_edge(&ctx, e, &new_e, n)?;
            }
            self.statuses.last_fix |= enc(Status::Done1);
        } else if convert {
            self.statuses.last_fix |= enc(Status::Fail2);
        }
        Ok(s1.done || s2.done)
    }

    /// The part of FixGap2d that looks for a common point: where the curves cross, where they are nearest, or where
    /// the ends fall on the other curve.
    #[allow(clippy::too_many_arguments)]
    fn fix_gap2d_by_ranges(&self, s1: &mut End2, s2: &mut End2, (cfirst1, clast1): (f64, f64), (cfirst2, clast2): (f64, f64), cpnt1: &Pnt2d, cpnt2: &Pnt2d, middle: &Pnt2d) -> Result<()> {
        let gap = cpnt1.distance(cpnt2);
        let dom1 = s1.domain(s1.reversed);
        let dom2 = s2.domain(!s2.reversed);
        let (mut ipar1, mut ipar2) = (clast1, cfirst2);
        let adjust1 = |s1: &End2, u: f64| adjust_on_periodic(s1.period(), s1.reversed, s1.first, s1.last, u);
        let adjust2 = |s2: &End2, u: f64| adjust_on_periodic(s2.period(), !s2.reversed, s2.first, s2.last, u);
        let better = |s1: &End2, s2: &End2, u1: f64, u2: f64| -> Result<bool> {
            let (p1, p2) = (s1.curve.value(u1)?, s2.curve.value(u2)?);
            Ok(p1.distance(&p2) <= gap
                && (cfirst1 - u1).abs() > P_CONFUSION
                && (clast2 - u2).abs() > P_CONFUSION
                && (s1.inside(u1) || s2.inside(u2) || cpnt1.distance(&p1) <= gap || cpnt2.distance(&p2) <= gap))
        };
        let mut inter = GInter::new();
        inter.perform_domains(
            &Geom2dAdaptorCurve::new(&s1.curve)?,
            &domain_2d(&s1.curve, dom1.0, dom1.1)?,
            &Geom2dAdaptorCurve::new(&s2.curve)?,
            &domain_2d(&s2.curve, dom2.0, dom2.1)?,
            TOLINT,
            TOLINT,
        )?;
        if inter.is_done() {
            let points = meeting_points(&inter)?;
            let (mut near1, mut near2) = (None, None);
            for (i, (ip, _)) in points.iter().enumerate() {
                keep_smaller(&mut near1, (cfirst1 - adjust1(s1, ip.param_on_first())).abs(), i);
                keep_smaller(&mut near2, (clast2 - adjust2(s2, ip.param_on_second())).abs(), i);
            }
            if let (Some((_, mut i1)), Some((_, i2))) = (near1, near2) {
                if i1 != i2 && points[i2].0.value().distance(middle) < points[i1].0.value().distance(middle) {
                    i1 = i2;
                }
                let u1 = adjust1(s1, points[i1].0.param_on_first());
                let u2 = adjust2(s2, points[i1].0.param_on_second());
                if better(s1, s2, u1, u2)? {
                    (ipar1, ipar2) = (u1, u2);
                    (s1.done, s2.done) = (true, true);
                }
            }
        }
        if !s1.done {
            let extr = ExtremaCurveCurve2d::new(&s1.curve, &s2.curve, dom1.0, dom1.1, dom2.0, dom2.1)?;
            if extr.nb_extrema() > 0 {
                let (u1, u2) = extr.lower_distance_parameters()?;
                let (u1, u2) = (adjust1(s1, u1), adjust2(s2, u2));
                if better(s1, s2, u1, u2)? {
                    (ipar1, ipar2) = (u1, u2);
                    (s1.done, s2.done) = (true, true);
                }
            }
        }
        if !s1.done {
            let (mut u1, mut ipnt1) = nearest_2d(cpnt2, &s1.curve, dom1)?.unwrap_or((ipar1, *cpnt1));
            let (mut u2, mut ipnt2) = nearest_2d(cpnt1, &s2.curve, dom2)?.unwrap_or((ipar2, *cpnt2));
            u1 = adjust1(s1, u1);
            u2 = adjust2(s2, u2);
            // Do both curves become shorter, or both longer?
            let shorter1 = if s1.reversed { u1 > clast1 } else { u1 < clast1 };
            let longer1 = if s1.reversed { u1 < clast1 } else { u1 > clast1 };
            let shorter2 = if s2.reversed { u2 < cfirst2 } else { u2 > cfirst2 };
            let longer2 = if s2.reversed { u2 > cfirst2 } else { u2 < cfirst2 };
            if (shorter1 && shorter2) || (longer1 && longer2) {
                (u1, ipnt1) = nearest_2d(middle, &s1.curve, dom1)?.unwrap_or((ipar1, ipnt1));
                (u2, ipnt2) = nearest_2d(middle, &s2.curve, dom2)?.unwrap_or((ipar2, ipnt2));
                let _ = (ipnt1, ipnt2);
            } else if cpnt1.distance(&ipnt2) < cpnt2.distance(&ipnt1) {
                u1 = ipar1;
            } else {
                u2 = ipar2;
            }
            u1 = adjust1(s1, u1);
            u2 = adjust2(s2, u2);
            if better(s1, s2, u1, u2)? {
                (ipar1, ipar2) = (u1, u2);
                (s1.done, s2.done) = (true, true);
            }
        }
        let outside = |s: &End2, u: f64| u < s.first || u > s.last;
        if s1.done && (outside(s1, ipar1) || outside(s2, ipar2)) {
            self.stay_on_surface(s1, s2, cfirst1, clast2, &mut ipar1, &mut ipar2)?;
        }
        for (s, ipar, old, at_first) in [(s1, ipar1, clast1, true), (s2, ipar2, cfirst2, false)] {
            if !s.done {
                continue;
            }
            if ipar == old {
                s.done = false;
                continue;
            }
            if s.reversed == at_first {
                s.first = ipar;
            } else {
                s.last = ipar;
            }
            if s.trimmed {
                match TrimmedCurve2d::new(s.curve.clone(), s.first, s.last, true, true) {
                    Ok(t) => s.curve = Arc::new(Curve2d::Trimmed(t)),
                    Err(_) => break,
                }
            }
        }
        Ok(())
    }

    /// A curve that is made longer must not leave the bounds of the surface: it ends where it crosses them.
    fn stay_on_surface(&self, s1: &End2, s2: &End2, cfirst1: f64, clast2: f64, ipar1: &mut f64, ipar2: &mut f64) -> Result<()> {
        let Some(surf) = self.surface() else { return Ok(()) };
        let (mut umin, mut umax, mut vmin, mut vmax) = surf.borrow().surface().bounds();
        if [umin, umax, vmin, vmax].into_iter().any(precision::is_infinite) {
            let (fumin, fumax, fvmin, fvmax) = occt_bnd::brep_bnd_lib::uv_bounds(self.analyzer.face())?;
            for (b, f) in [(&mut umin, fumin - P_CONFUSION), (&mut umax, fumax + P_CONFUSION), (&mut vmin, fvmin - P_CONFUSION), (&mut vmax, fvmax + P_CONFUSION)] {
                if precision::is_infinite(*b) {
                    *b = f;
                }
            }
        }
        for (s, ipar, cend, takefirst, at_first) in [(s1, ipar1, cfirst1, s1.reversed, true), (s2, ipar2, clast2, !s2.reversed, false)] {
            if *ipar >= s.first && *ipar <= s.last {
                continue;
            }
            let mut ipnt = s.curve.value(*ipar)?;
            for k in 0..2 {
                let (u, v) = (ipnt.x(), ipnt.y());
                let p = Pnt2d::new;
                let (p1, p2) = if k == 0 {
                    if u < umin {
                        (p(umin, vmin), p(umin, vmax))
                    } else if u > umax {
                        (p(umax, vmin), p(umax, vmax))
                    } else {
                        continue;
                    }
                } else if v < vmin {
                    (p(umin, vmin), p(umax, vmin))
                } else if v > vmax {
                    (p(umin, vmax), p(umax, vmax))
                } else {
                    continue;
                };
                let lin: HCurve2d = Arc::new(Curve2d::Line(Line2d::from_pnt_dir(p1, Dir2d::from_vec(&Vec2d::from_points(&p1, &p2))?)));
                let (fpar, lpar) = if cend < *ipar { (cend, *ipar) } else { (*ipar, cend) };
                let mut inter = GInter::new();
                inter.perform_domains(
                    &Geom2dAdaptorCurve::new(&lin)?,
                    &Domain::new(&p1, 0., TOLINT, &p2, p1.distance(&p2), TOLINT),
                    &Geom2dAdaptorCurve::new(&s.curve)?,
                    &domain_2d(&s.curve, fpar, lpar)?,
                    TOLINT,
                    TOLINT,
                )?;
                if !inter.is_done() {
                    continue;
                }
                let points = meeting_points(&inter)?;
                let mut near = None;
                for (i, (ip, end)) in points.iter().enumerate() {
                    // For the ends of common pieces OCCT chooses the curve by the number of the end.
                    let first = if *end == 0 { at_first } else { *end == 1 };
                    let uu = adjust_on_periodic(s.period(), if first { s1.reversed } else { !s2.reversed }, fpar, lpar, ip.param_on_second());
                    keep_smaller(&mut near, ((if first { cfirst1 } else { clast2 }) - uu).abs(), i);
                }
                let Some((_, i)) = near else { continue };
                let uu = adjust_on_periodic(s.period(), takefirst, fpar, lpar, points[i].0.param_on_second());
                if (cend - uu).abs() > P_CONFUSION {
                    *ipar = uu;
                    ipnt = *points[i].0.value();
                }
            }
            if s.reversed == at_first {
                if *ipar > s.first {
                    *ipar = s.first;
                }
            } else if *ipar < s.last {
                *ipar = s.last;
            }
        }
        Ok(())
    }
}
