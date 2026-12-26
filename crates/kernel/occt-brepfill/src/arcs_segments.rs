// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Geom2dConvert_ApproxArcsSegments, with Geom2dConvert_PPoint: a 2D curve as a sequence of arcs and segments that
//! stays within a tolerance.

use occt_brepbuilder2::gcpnts::QuasiUniformDeflection;
use occt_geom::geom2d::{Circle2d, Curve2d, GeomCurve2d, Line2d, TrimmedCurve2d};
use occt_geom::{CurveType, Geom2dAdaptorCurve, Shape as Continuity};
use occt_gp::{elclib, gp, precision, Ax22d, Ax2d, Circ2d, Dir2d, Lin2d, Pnt2d, Vec2d, XY};
use occt_intana::ana2d::AnaIntersection;
use std::f64::consts::PI;

use crate::{Error, Result};

const MAX_POINTS: usize = 100;
const CURVATURE_TOLERANCE: f64 = 0.0001;
/// Halvings of the parameter range before the search for arcs gives up. OCCT stops when the range is shorter than
/// Precision::PConfusion, which takes fewer steps for every range below 1e9.
const MAX_DEPTH: u32 = 100;

/// Geom2dConvert_PPoint: a point of the curve, its parameter and the tangent there.
#[derive(Clone, Copy, Debug)]
struct PPoint {
    parameter: f64,
    point: XY,
    d1: XY,
}

impl PPoint {
    fn new(parameter: f64, c: &Geom2dAdaptorCurve) -> Result<PPoint> {
        let d = c.d1(parameter)?;
        Ok(PPoint { parameter, point: d.p.xy(), d1: d.d1.xy() })
    }
    /// operator==: the same parameter.
    fn same(&self, o: &PPoint) -> bool {
        (self.parameter - o.parameter).abs() <= precision::p_confusion()
    }
}

/// gce_MakeCirc2d(P1, P2, P3): the circle through three points; none when the bisectors do not meet.
fn circle_through(p1: &Pnt2d, p2: &Pnt2d, p3: &Pnt2d) -> Result<Option<Circ2d>> {
    let (dist1, dist2, dist3) = (p1.distance(p2), p1.distance(p3), p2.distance(p3));
    let res = gp::resolution();
    if dist1 < res && dist2 < res && dist3 < res {
        return Ok(Some(Circ2d::new(&Ax2d::new(*p1, Dir2d::new(1.0, 0.0)?), 0.0, true)?));
    }
    let bisector = |a: &Pnt2d, b: &Pnt2d, at: Pnt2d| -> Result<Lin2d> {
        Ok(Lin2d::new(at, Dir2d::new(a.y() - b.y(), b.x() - a.x())?))
    };
    let middle = |a: &Pnt2d, b: &Pnt2d| Pnt2d::from_xy((a.xy() + b.xy()).divided(2.0));
    let mut l1 = if dist1 > res { Some(bisector(p1, p2, middle(p1, p2))?) } else { None };
    let mut l2 = if dist2 > res { Some(bisector(p1, p3, middle(p1, p3))?) } else { None };
    if dist2 <= res {
        l2 = Some(bisector(p1, p2, *p1)?);
    } else if dist1 <= res {
        l1 = Some(bisector(p1, p3, *p1)?);
    } else if dist3 <= res {
        l2 = Some(bisector(p1, p2, *p1)?);
    }
    let (Some(l1), Some(l2)) = (l1, l2) else { return Ok(None) };
    let inter = AnaIntersection::lin_lin(&l1, &l2);
    let Some(pi) = inter.points().first().map(|p| *p.value()) else { return Ok(None) };
    let radius = (p1.distance(&pi) + p2.distance(&pi) + p3.distance(&pi)) / 3.0;
    let (xc, yc) = (pi.x(), pi.y());
    let d1 = Dir2d::new(p1.x() - xc, p1.y() - yc)?;
    let d2 = Dir2d::new(xc - p3.x(), yc - p3.y())?;
    let mut c = Circ2d::from_ax22d(&Ax22d::new(pi, d1, d2), radius)?;
    let alpha = |p: &Pnt2d| elclib::parameter_circ2d(&c, p);
    let (a1, a2, a3) = (alpha(p1), alpha(p2), alpha(p3));
    if a1 > a2 || a2 > a3 {
        c.reverse();
    }
    Ok(Some(c))
}

/// GC_MakeArcOfCircle2d(P1, P2, P3): the arc from P1 over P2 to P3.
fn arc_through(p1: &Pnt2d, p2: &Pnt2d, p3: &Pnt2d) -> Result<Option<TrimmedCurve2d>> {
    let Some(c) = circle_through(p1, p2, p3)? else { return Ok(None) };
    let (a1, a2) = (elclib::parameter_circ2d(&c, p1), elclib::parameter_circ2d(&c, p3));
    Ok(Some(TrimmedCurve2d::with_defaults(Curve2d::Circle(Circle2d::from_circ2d(&c)), a1, a2)?))
}

fn check_continuity(c1: &Option<TrimmedCurve2d>, c2: &Option<TrimmedCurve2d>, angle_tol: f64) -> Result<bool> {
    let (Some(c1), Some(c2)) = (c1, c2) else {
        return Err(Error::NullObject("Geom2dConvert_ApproxArcsSegments: checkContinuity"));
    };
    let v1 = c1.d1(c1.last_parameter())?.d1;
    let v2 = c2.d1(c2.first_parameter())?.d1;
    Ok(v1.is_parallel(&v2, angle_tol)?)
}

/// getParameter: the parameter of the curve near a point, by halving.
fn nearest(xy: XY, first: f64, last: f64, c: &Geom2dAdaptorCurve) -> Result<PPoint> {
    let conf = precision::confusion();
    let (mut af1, mut af2, mut prev) = (first, last, first);
    let mut min_dist = f64::MAX;
    for _ in 0..MAX_POINTS {
        let r1 = PPoint::new(af1, c)?;
        let d1 = (xy - r1.point).modulus();
        if d1 < conf {
            return Ok(r1);
        }
        let r2 = PPoint::new(af2, c)?;
        let d2 = (xy - r2.point).modulus();
        if d2 < conf {
            return Ok(r2);
        }
        if min_dist <= d2 - conf && min_dist <= d1 - conf {
            break;
        }
        if d1 < d2 - conf {
            prev = af1;
            min_dist = d1;
            af2 = (af1 + af2) * 0.5;
        } else {
            prev = af2;
            min_dist = d2;
            af1 = (af1 + af2) * 0.5;
        }
    }
    PPoint::new(prev, c)
}

/// The curvature at a parameter, the point and the tangent.
fn curvature(u: f64, c: &Geom2dAdaptorCurve) -> Result<(f64, Pnt2d, Vec2d)> {
    let d = c.d2(u)?;
    let sq = d.d1.xy().square_modulus();
    Ok((d.d1.xy().crossed(d.d2.xy()).abs() / (sq * sq.sqrt()), d.p, d.d1))
}

fn is_inflection(u: f64, c: &Geom2dAdaptorCurve) -> Result<bool> {
    Ok(curvature(u, c)?.0 < CURVATURE_TOLERANCE)
}

/// Whether the curve is straight at `u` and points from `first` to there.
fn is_inflection_from(u: f64, first: &PPoint, c: &Geom2dAdaptorCurve, angle_tol: f64) -> Result<bool> {
    let (k, p, d1) = curvature(u, c)?;
    let a = Vec2d::from_xy(p.xy() - first.point).angle(&d1)?.abs();
    let a = c_min(a, (PI - a).abs());
    Ok(k < CURVATURE_TOLERANCE && a < angle_tol)
}

/// std::min
fn c_min(a: f64, b: f64) -> f64 {
    if b < a {
        b
    } else {
        a
    }
}

/// Geom2dConvert_ApproxArcsSegments
pub struct ApproxArcsSegments<'a> {
    curve: &'a Geom2dAdaptorCurve,
    ext: [PPoint; 2],
    tolerance: f64,
    angle_tolerance: f64,
    params: Vec<PPoint>,
    curves: Vec<Option<TrimmedCurve2d>>,
    failed: bool,
}

impl<'a> ApproxArcsSegments<'a> {
    pub fn new(curve: &'a Geom2dAdaptorCurve, tolerance: f64, angle_tolerance: f64) -> Result<ApproxArcsSegments<'a>> {
        let ext = [PPoint::new(curve.first_parameter(), curve)?, PPoint::new(curve.last_parameter(), curve)?];
        let mut s = ApproxArcsSegments {
            curve,
            ext,
            tolerance,
            angle_tolerance,
            params: Vec::new(),
            curves: Vec::new(),
            failed: false,
        };
        match curve.get_type() {
            CurveType::Line => {
                let dist = Pnt2d::from_xy(ext[0].point).distance(&Pnt2d::from_xy(ext[1].point));
                if dist > precision::confusion() {
                    let dir = Dir2d::from_xy(ext[1].point - ext[0].point)?;
                    let line = Line2d::new(Ax2d::new(Pnt2d::from_xy(ext[0].point), dir));
                    s.curves.push(Some(TrimmedCurve2d::with_defaults(Curve2d::Line(line), 0.0, dist)?));
                }
            }
            CurveType::Circle => {
                let mid = PPoint::new(0.5 * (ext[0].parameter + ext[1].parameter), curve)?;
                if let Some(c) = s.make_circle(&ext[0], &mid)? {
                    s.curves.push(Some(c));
                    if let Some(c) = s.make_circle(&mid, &ext[1])? {
                        s.curves.push(Some(c));
                    }
                }
            }
            _ => s.make_freeform()?,
        }
        Ok(s)
    }

    /// The curves in the order of the parameter. A gap stands for a piece that is a point.
    pub fn result(&self) -> &[Option<TrimmedCurve2d>] {
        &self.curves
    }

    /// Whether the whole curve was converted.
    pub fn is_done(&self) -> bool {
        !self.failed && !self.curves.is_empty()
    }

    fn make_circle(&self, first: &PPoint, last: &PPoint) -> Result<Option<TrimmedCurve2d>> {
        let pm = self.curve.d0((first.parameter + last.parameter) * 0.5)?;
        arc_through(&Pnt2d::from_xy(first.point), &pm, &Pnt2d::from_xy(last.point))
    }

    /// makeArc: the arc through both points with the tangent of the first. It sets the tangent of the second.
    fn make_arc(p1: &PPoint, p2: &mut PPoint, is_first: bool) -> Result<Option<TrimmedCurve2d>> {
        let (a, b) = (p1.point, p2.point);
        let v = if is_first { p1.d1 } else { -p1.d1 };
        let delta = b - a;
        let vxd = v.crossed(delta);
        let mut sense = if vxd > precision::angular() {
            1.0
        } else if vxd < -precision::angular() {
            -1.0
        } else {
            return Ok(None);
        };
        let middle = (b + a) * 0.5;
        let prod_pv = a.dot(v);
        let prod_dm = delta.dot(middle);
        if vxd.abs() <= gp::resolution() {
            return Ok(None);
        }
        let center = Pnt2d::new(
            (prod_pv * delta.y() - prod_dm * v.y()) / vxd,
            (prod_dm * v.x() - prod_pv * delta.x()) / vxd,
        );
        let (pa, pb) = (Pnt2d::from_xy(a), Pnt2d::from_xy(b));
        let rad = (center.distance(&pa) + center.distance(&pb)) * 0.5;
        let axis = Ax22d::new(center, Dir2d::new(1.0, 0.0)?, Dir2d::new(0.0, 1.0)?);
        let cir = Circ2d::from_ax22d(&axis, rad)?;
        let mut circ = Circle2d::from_circ2d(&cir);
        let (mut a1, mut a2) = (elclib::parameter_circ2d(&cir, &pa), elclib::parameter_circ2d(&cir, &pb));
        if !is_first {
            std::mem::swap(&mut a1, &mut a2);
            sense = -sense;
        }
        if (a1 - a2).abs() < 1e-100 {
            return Ok(None);
        }
        if sense < 0.0 {
            a1 = circ.reversed_parameter(a1);
            a2 = circ.reversed_parameter(a2);
            circ.reverse();
        }
        let c = TrimmedCurve2d::with_defaults(Curve2d::Circle(circ), a1, a2)?;
        let r = b - center.xy();
        p2.d1 = XY::new(-r.y() * sense, r.x() * sense);
        Ok(Some(c))
    }

    /// makeLine: the segment between both points when it is near enough to the curve. It sets both tangents.
    fn make_line(&self, first: &mut PPoint, last: &mut PPoint, check: bool) -> Result<Option<TrimmedCurve2d>> {
        let slope = last.point - first.point;
        if slope.square_modulus().abs() < gp::resolution() {
            return Ok(None);
        }
        let dir = Dir2d::from_xy(slope)?;
        if check {
            if first.d1.square_modulus() < gp::resolution() || last.d1.square_modulus() < gp::resolution() {
                return Ok(None);
            }
            // At the ends of the whole curve the tangent may differ.
            let mut angle = [0.0, 0.0];
            if !first.same(&self.ext[0]) {
                angle[0] = dir.angle(&Dir2d::from_xy(first.d1)?).abs();
            }
            if !last.same(&self.ext[1]) {
                angle[1] = dir.angle(&Dir2d::from_xy(last.d1)?).abs();
            }
            let tol = self.angle_tolerance.max(0.01);
            if angle[0] > tol || angle[1] > tol {
                return Ok(None);
            }
        }
        let (p1, p2) = (Pnt2d::from_xy(first.point), Pnt2d::from_xy(last.point));
        let dist = p1.distance(&p2);
        if dist <= gp::resolution() {
            return Ok(None);
        }
        let line = Line2d::new(Ax2d::new(p1, Dir2d::from_xy(p2.xy() - p1.xy())?));
        let c = TrimmedCurve2d::with_defaults(Curve2d::Line(line), 0.0, dist)?;
        if !self.check_curve(&c, first.parameter, last.parameter)? {
            return Ok(None);
        }
        let d1 = last.point - first.point;
        first.d1 = d1;
        last.d1 = d1;
        Ok(Some(c))
    }

    fn make_freeform(&mut self) -> Result<()> {
        let mut seq = self.linear_parts()?;
        let no_inflection = seq.is_empty();

        let mut lines = Vec::new();
        for pair in seq.chunks_exact_mut(2) {
            if let [p0, p1] = pair {
                lines.push(if p0.same(p1) { None } else { self.make_line(p0, p1, false)? });
            }
        }

        // The point where the part done so far ends.
        let mut prev = self.ext[0];
        for (pair, line) in seq.chunks_exact_mut(2).zip(lines) {
            let [p0, p1] = pair else { continue };
            if !p0.same(&prev) && !self.approximate_on(&mut prev, p0)? {
                self.failed = true;
                return Ok(());
            }
            match line {
                Some(l) => self.curves.push(Some(l)),
                None => {
                    if !self.approximate_on(p0, p1)? {
                        self.failed = true;
                        return Ok(());
                    }
                }
            }
            prev = *p1;
        }

        let mut end = self.ext[1];
        if !prev.same(&end) {
            let closed = (self.ext[0].point - end.point).modulus() < self.tolerance;
            let done = if no_inflection && closed {
                let mut mid = PPoint::new(0.5 * (prev.parameter + end.parameter), self.curve)?;
                self.make_approximation(&mut prev, &mut mid, 0)? && self.make_approximation(&mut mid, &mut end, 0)?
            } else {
                self.make_approximation(&mut prev, &mut end, 0)?
            };
            if !done {
                self.failed = true;
            }
        }
        Ok(())
    }

    /// makeApproximation between two points, and whether the first new curve goes on from the one before it.
    fn approximate_on(&mut self, first: &mut PPoint, last: &mut PPoint) -> Result<bool> {
        let n = self.curves.len();
        if !self.make_approximation(first, last, 0)? {
            return Ok(false);
        }
        if n > 0 && self.curves.len() > n {
            if let (Some(a), Some(b)) = (self.curves.get(n - 1), self.curves.get(n)) {
                return check_continuity(a, b, self.angle_tolerance);
            }
        }
        Ok(true)
    }

    /// getLinearParts: pairs of points between which the curve is straight.
    fn linear_parts(&mut self) -> Result<Vec<PPoint>> {
        let mut seq = Vec::new();
        self.params.clear();
        let q = QuasiUniformDeflection::new_all(self.curve, self.tolerance * 0.5, Continuity::C1)?;
        if q.is_done() {
            for i in 1..=q.nb_points()? {
                self.params.push(PPoint::new(q.parameter(i)?, self.curve)?);
            }
        } else {
            let step = (self.ext[1].parameter - self.ext[0].parameter) / MAX_POINTS as f64;
            for i in 1..=MAX_POINTS {
                self.params.push(PPoint::new(self.ext[0].parameter + step * i as f64, self.curve)?);
            }
        }

        // The whole curve may be a line.
        let mut dir = self.ext[1].point - self.ext[0].point;
        let mod2 = dir.square_modulus();
        if mod2 > precision::confusion() {
            dir.divide(mod2.sqrt());
            let half = self.tolerance * 0.5;
            let far = |p: &PPoint| {
                let d = dir.crossed(p.point - self.ext[0].point);
                d > half || d < -half
            };
            if !self.params.iter().any(far) {
                seq.extend(self.ext);
                return Ok(seq);
            }
        }

        let (c, tol) = (self.curve, self.angle_tolerance);
        // The index from 1 on of the point where a straight part began; 0 outside one.
        let mut start = 0;
        let mut last_infl = self.ext[0];
        let mut first_infl = self.ext[0];
        for (i, cur) in self.params.iter().enumerate() {
            let i = i + 1;
            if start != 0 {
                let mut still = is_inflection_from(first_infl.parameter, cur, c, tol)?;
                if is_inflection_from(cur.parameter, &first_infl, c, tol)? {
                    last_infl = *cur;
                    while !still {
                        occt_parallel::tick();
                        start += 1;
                        if start >= i {
                            start = 0;
                            break;
                        }
                        let Some(p) = self.params.get(start - 1) else { break };
                        first_infl = *p;
                        still = is_inflection_from(first_infl.parameter, cur, c, tol)?;
                    }
                } else {
                    last_infl = self.find_inflection(&last_infl, cur)?;
                    if !is_inflection_from(first_infl.parameter, &last_infl, c, tol)? {
                        first_infl = self.find_inflection(&last_infl, &first_infl)?;
                    }
                    let dist = (first_infl.point - last_infl.point).modulus();
                    if first_infl.parameter < last_infl.parameter && dist > 10.0 * self.tolerance {
                        seq.push(first_infl);
                        seq.push(last_infl);
                    }
                    start = 0;
                }
            } else if is_inflection(cur.parameter, c)? {
                last_infl = *cur;
                if let Some(before) = i.checked_sub(2).and_then(|k| self.params.get(k)) {
                    first_infl = self.find_inflection(cur, before)?;
                }
                start = i;
            }
        }
        let dist = (first_infl.point - self.ext[1].point).modulus();
        if start != 0 && dist > 10.0 * self.tolerance {
            seq.push(first_infl);
            seq.push(self.ext[1]);
        }
        Ok(seq)
    }

    /// findInflection: the end of the straight part between two points, by three halvings.
    fn find_inflection(&self, is_infl: &PPoint, no_infl: &PPoint) -> Result<PPoint> {
        let (mut lower, mut upper) = (is_infl.parameter, no_infl.parameter);
        let mut test = 0.0;
        for _ in 0..3 {
            test = (lower + upper) * 0.5;
            if is_inflection_from(test, is_infl, self.curve, self.angle_tolerance)? {
                lower = test;
            } else {
                upper = test;
            }
        }
        PPoint::new(test, self.curve)
    }

    fn make_approximation(&mut self, first: &mut PPoint, last: &mut PPoint, depth: u32) -> Result<bool> {
        if last.same(first) || depth > MAX_DEPTH {
            return Ok(false);
        }
        let distance = (first.point - last.point).modulus();
        if distance < self.tolerance {
            let c = self.make_line(first, last, true)?;
            let mut done = c.is_some();
            if done {
                if let Some(before) = self.curves.last() {
                    done = check_continuity(before, &c, self.angle_tolerance)?;
                }
            }
            if done || distance < precision::confusion() {
                self.curves.push(c);
                return Ok(done);
            }
        }
        if self.calculate_bi_arcs(first, last)? {
            return Ok(true);
        }
        let mut mid = PPoint::new(first.parameter + (last.parameter - first.parameter) * 0.55, self.curve)?;
        Ok(self.make_approximation(first, &mut mid, depth + 1)? && self.make_approximation(&mut mid, last, depth + 1)?)
    }

    /// calculateBiArcs: one arc, or two arcs that touch, between two points with their tangents (Ahmad H. Nasri et
    /// al., "A Recursive Subdivision Algorithm for Piecewise Circular Spline", 2001).
    fn calculate_bi_arcs(&mut self, first: &mut PPoint, last: &mut PPoint) -> Result<bool> {
        if first.d1.square_modulus() < gp::resolution() || last.d1.square_modulus() < gp::resolution() {
            return Ok(false);
        }
        let pnt = [first.point, last.point];
        let mut dir = [Dir2d::from_xy(first.d1)?, Dir2d::from_xy(last.d1)?];
        let delta = Vec2d::from_xy(pnt[1] - pnt[0]);
        let angle1 = delta.angle(&Vec2d::from_dir(&dir[0]))?.abs();
        let angle2 = delta.angle(&Vec2d::from_dir(&dir[1]))?.abs();
        let whole = first.same(&self.ext[0]) && last.same(&self.ext[1]);
        let threshold = if whole { precision::angular() * 10.0 } else { self.angle_tolerance * 0.1 };
        if (angle1 - angle2).abs() < threshold {
            let mut l = *last;
            let Some(c) = Self::make_arc(first, &mut l, true)? else { return Ok(false) };
            if self.check_curve(&c, first.parameter, l.parameter)? {
                *last = l;
                self.curves.push(Some(c));
                return Ok(true);
            }
        }

        dir[1] = dir[1].reversed();
        let d = [dir[0].xy(), dir[1].xy()];
        let prod = [pnt[0].crossed(d[0]), pnt[1].crossed(d[1]), d[1].crossed(d[0])];
        let meet = XY::new(
            (prod[0] * d[1].x() - prod[1] * d[0].x()) / prod[2],
            (prod[0] * d[1].y() - prod[1] * d[0].y()) / prod[2],
        );
        let diff = [meet - pnt[0], meet - pnt[1]];
        if diff[0].dot(d[0]) < 0.0 || diff[1].dot(d[1]) < 0.0 {
            return Ok(false);
        }
        let (ad1, ad2, ad12) = (diff[0].modulus(), diff[1].modulus(), delta.magnitude());
        let b1 = ad1 / (ad1 + ad2);
        if (b1 - 0.5).abs() < 0.0001 {
            return Ok(false);
        }
        let xy = [
            pnt[0] + (d[0] * ad12 * ad1).divided(ad12 + ad1 + ad2),
            pnt[1] + (d[1] * ad12 * ad2).divided(ad12 + ad1 + ad2),
        ];
        let mut mid = nearest(xy[0] + (xy[1] - xy[0]) * b1, first.parameter, last.parameter, self.curve)?;
        let Some(c1) = Self::make_arc(first, &mut mid, true)? else { return Ok(false) };
        if !self.check_curve(&c1, first.parameter, mid.parameter)? {
            return Ok(false);
        }
        if let Some(c2) = Self::make_arc(last, &mut mid, false)? {
            if self.check_curve(&c2, mid.parameter, last.parameter)? {
                self.curves.push(Some(c1));
                self.curves.push(Some(c2));
                return Ok(true);
            }
        }
        Ok(false)
    }

    /// checkCurve: whether the points of the curve between two parameters are within the tolerance of a line or
    /// circle.
    fn check_curve(&self, c: &TrimmedCurve2d, first: f64, last: f64) -> Result<bool> {
        enum Conic {
            Line(Lin2d),
            Circle(Circ2d),
        }
        let conic = match c.basis_curve().as_ref() {
            Curve2d::Line(l) => Conic::Line(l.lin2d()),
            Curve2d::Circle(l) => Conic::Circle(l.circ2d()),
            _ => return Ok(false),
        };
        let pc = precision::p_confusion();
        let step = (last - first) / MAX_POINTS as f64;
        let n = if self.params.is_empty() { MAX_POINTS } else { self.params.len() };
        for i in 0..n {
            let u = self.params.get(i).map_or(first + (i + 1) as f64 * step, |p| p.parameter);
            if u < first - pc || u > last + pc {
                continue;
            }
            let p = self.curve.d0(u)?;
            let q = match &conic {
                Conic::Line(l) => elclib::value_lin2d(elclib::parameter_lin2d(l, &p), l),
                Conic::Circle(c) => elclib::value_circ2d(elclib::parameter_circ2d(c, &p), c),
            };
            // A distance that is not a number is no.
            if !(q.distance(&p) < self.tolerance + pc) {
                return Ok(false);
            }
        }
        Ok(true)
    }
}
