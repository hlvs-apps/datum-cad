// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepFill_TrimEdgeTool: the points where a bisector cuts the parallels of the two elements it separates.

use std::f64::consts::PI;
use std::sync::Arc;

use occt_brepadaptor::BRepAdaptorCurve;
use occt_extrema2::extrema2d::ProjectPointOnCurve2d;
use occt_geom::geom2d::{Curve2d, GeomCurve2d, HCurve2d, TrimmedCurve2d};
use occt_geom::{CurveType, Geom2dAdaptorCurve};
use occt_gp::{elclib, precision, Pnt2d};
use occt_int2d::GInter;
use occt_mat2d::bisector::{Bisec, BisectorCurve};
use occt_mat2d::mat2d::Geometry;
use occt_mat2d::JoinType;
use occt_topo::brep::tool as bt;
use occt_topo::top_exp::vertices;
use occt_topo::{topods, Edge, Shape, ShapeEnum, Vertex};

use crate::{Error, Result};

/// A crossing: its parameters on the bisector and on the two parallels (a gp_Pnt in OCCT).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Crossing {
    pub on_bisector: f64,
    pub on_first: f64,
    pub on_second: f64,
}

/// BRepFill_TrimEdgeTool
#[derive(Clone, Debug)]
pub struct TrimEdgeTool {
    s1: Geometry,
    s2: Geometry,
    offset: f64,
    bis: Geom2dAdaptorCurve,
    only_nearest: bool,
    only_met: bool,
    exact: bool,
}

/// The distance of a point from a curve or point.
pub(crate) fn distance_to(p: &Pnt2d, g: &Geometry) -> Result<f64> {
    let c = match g {
        Geometry::Point(q) => return Ok(p.distance(q)),
        Geometry::Curve(c) => c,
    };
    let (f, l) = (c.first_parameter(), c.last_parameter());
    let mut d = p.distance(&c.d0(f)?).min(p.distance(&c.d0(l)?));
    let projector = ProjectPointOnCurve2d::init(p, c, f, l)?;
    if projector.nb_points() > 0 {
        d = d.min(projector.lower_distance()?);
    }
    Ok(d)
}

/// The ends of an open spine (null vertices for a closed one).
pub(crate) type Ends = [Vertex; 2];

/// EvalParameters and EvalParametersBis: the crossings of the bisector with a parallel (`on_first`), in the order of
/// the parameters on the bisector.
fn eval_parameters(bis: &Geom2dAdaptorCurve, ac: &Geom2dAdaptorCurve, tol: f64) -> Result<Vec<Crossing>> {
    let mut inter = GInter::new();
    inter.perform(ac, bis, tol, tol)?;
    if !inter.is_done() {
        return Err(Error::NotDone("BRepFill_TrimSurfaceTool::IntersectWith"));
    }
    let new = |u1: f64, u2: f64| Crossing { on_bisector: u1, on_first: u2, on_second: 0. };
    let mut params: Vec<Crossing> =
        inter.points().iter().map(|p| new(p.param_on_second(), p.param_on_first())).collect();
    for seg in inter.segments() {
        let (f, l) = (seg.first_point()?, seg.last_point()?);
        let (u1, u_last) = (f.param_on_second(), l.param_on_second());
        if (u1 - bis.first_parameter()).abs() <= tol && (u_last - bis.last_parameter()).abs() <= tol {
            params.push(new(u1, f.param_on_first()));
            params.push(new(u_last, l.param_on_first()));
        } else {
            params.push(new((u1 + u_last) / 2., (f.param_on_first() + l.param_on_first()) / 2.));
        }
    }
    // Bubble
    params.sort_by(|a, b| a.on_bisector.partial_cmp(&b.on_bisector).unwrap_or(std::cmp::Ordering::Equal));
    Ok(params)
}

/// Points of two curves that are so near are one.
const TOL: f64 = 10. * precision::confusion();

/// The parameter at which a curve goes through a place: `u` if it does it there.
fn param_at(place: &Pnt2d, c: &Geom2dAdaptorCurve, u: f64) -> Result<Option<f64>> {
    if c.value(u)?.is_equal(place, TOL) {
        return Ok(Some(u));
    }
    let Some(curve) = c.curve() else { return Ok(None) };
    let projector = ProjectPointOnCurve2d::init(place, curve, c.first_parameter(), c.last_parameter())?;
    if projector.nb_points() > 0 && projector.nearest_point()?.is_equal(place, TOL) {
        return Ok(Some(projector.lower_distance_parameter()?));
    }
    Ok(None)
}

/// The curve of a parallel edge, which is its only pcurve, with its range.
pub(crate) fn pcurve(e: &Edge) -> Result<(HCurve2d, f64, f64)> {
    let (c, _, _, f, l) = bt::curve_on_surface_first(e);
    Ok((c.ok_or(Error::NullObject("BRep_Tool::CurveOnSurface"))?, f, l))
}

/// The nearer end of a parallel, for a crossing that was found on the other one only.
fn nearest_end(bis: &Geom2dAdaptorCurve, ac: &Geom2dAdaptorCurve, offset: f64, t_bis: f64) -> Result<Option<Crossing>> {
    let dmax = 0.25 * offset * offset;
    let p_bis = bis.value(t_bis)?;
    let new = |t: f64| Some(Crossing { on_bisector: t_bis, on_first: t, on_second: 0. });
    let mut r = None;
    let t = ac.first_parameter();
    let dmin = ac.value(t)?.square_distance(&p_bis);
    if dmin < dmax {
        r = new(t);
    }
    let t = ac.last_parameter();
    let dmin1 = ac.value(t)?.square_distance(&p_bis);
    if dmin > dmin1 && dmin1 < dmax {
        r = new(t);
    }
    Ok(r)
}

/// SimpleExpression: a bisector that is a line or a conic, as that curve.
pub(crate) fn simple_expression(bisec: &Bisec) -> Result<TrimmedCurve2d> {
    let t = bisec.value();
    Ok(match BisectorCurve::of(t.basis_curve()) {
        Some(BisectorCurve::Ana(a)) => TrimmedCurve2d::with_defaults(a.geom2d_curve().clone(), t.first_parameter(), t.last_parameter())?,
        _ => t.clone(),
    })
}

impl TrimEdgeTool {
    /// BRepFill_TrimEdgeTool(Bisec, S1, S2, Offset)
    pub fn new(bisec: &Bisec, s1: &Geometry, s2: &Geometry, offset: f64) -> Result<TrimEdgeTool> {
        let bis: HCurve2d = Arc::new(Curve2d::Trimmed(simple_expression(bisec)?));
        Ok(TrimEdgeTool { s1: s1.clone(), s2: s2.clone(), offset, bis: Geom2dAdaptorCurve::new(&bis)?, only_nearest: false, only_met: false, exact: false })
    }

    /// The parallel of a curve that bends more than the offset allows turns back on itself. From now on only those of
    /// its points are crossings that have no nearer point on the curve.
    pub fn only_nearest(mut self, yes: bool) -> TrimEdgeTool {
        self.only_nearest = yes;
        self
    }

    /// From now on parallels that pass each other closely do not cross.
    pub fn only_met(mut self, yes: bool) -> TrimEdgeTool {
        self.only_met = yes;
        self
    }

    /// From now on the crossings are where the parallels themselves cross, not only where a bisector does that is known to
    /// about 1e-3.
    pub fn exact(mut self, yes: bool) -> TrimEdgeTool {
        self.exact = yes;
        self
    }

    /// The crossings of the bisector with the parallel of an element.
    fn crossings(&self, ac: &Geom2dAdaptorCurve, element: &Geometry, tol: f64) -> Result<Vec<Crossing>> {
        let all = eval_parameters(&self.bis, ac, tol)?;
        if !self.only_nearest {
            return Ok(all);
        }
        let mut r = Vec::with_capacity(all.len());
        for c in all {
            if distance_to(&ac.value(c.on_first)?, element)? > self.offset.abs() - 1.0e-6 {
                r.push(c);
            }
        }
        Ok(r)
    }

    /// The two parallels stay away from a straight bisector: there is nothing to look for.
    fn is_far(&self, ac: &Geom2dAdaptorCurve, dmax: f64) -> Result<bool> {
        let line = self.bis.line()?;
        let mut d = f64::MAX;
        for u in [ac.first_parameter(), ac.last_parameter()] {
            let p = ac.d0(u)?;
            let par = elclib::parameter_lin2d(&line, &p);
            if par >= self.bis.first_parameter() && par <= self.bis.last_parameter() {
                let sq = line.square_distance(&p);
                d = if d < sq { d } else { sq };
            }
        }
        Ok(d > dmax)
    }

    /// IntersectWith: the crossings of the bisector with both parallels, in rising order along the bisector.
    #[allow(clippy::too_many_arguments)]
    pub fn intersect_with(
        &self,
        edge1: &Edge,
        edge2: &Edge,
        init_shape1: &Shape,
        init_shape2: &Shape,
        ends: &Ends,
        join_type: JoinType,
        is_open_result: bool,
    ) -> Result<Vec<Crossing>> {
        let (c1, f, l) = pcurve(edge1)?;
        let ac1 = Geom2dAdaptorCurve::with_bounds(&c1, f, l)?;
        let (c2, f, l) = pcurve(edge2)?;
        let ac2 = Geom2dAdaptorCurve::with_bounds(&c2, f, l)?;

        let conf = precision::confusion();
        let mut params = self.crossings(&ac1, &self.s1, conf)?;
        let mut points2 = self.crossings(&ac2, &self.s2, conf)?;

        let simple = |a: &Geom2dAdaptorCurve| matches!(a.get_type(), CurveType::Circle | CurveType::Line);
        let (mut tol_init, nn) = if simple(&ac1) && simple(&ac2) { (1.0e-9, 7) } else { (1.0e-8, 6) };

        if params.is_empty() && points2.is_empty() && self.bis.get_type() == CurveType::Line {
            let mut dmax = tol_init;
            for _ in 0..nn {
                dmax *= 10.0;
            }
            dmax *= dmax;
            if self.is_far(&ac1, dmax)? && self.is_far(&ac2, dmax)? {
                return Ok(params);
            }
        }

        // Both parallels have to be cut as often; else try with larger tolerances.
        let mut tries = 0;
        while tries < nn && (points2.len() != params.len() || (points2.is_empty() && params.is_empty())) {
            occt_parallel::tick();
            tol_init *= 10.0;
            params = self.crossings(&ac1, &self.s1, tol_init)?;
            points2 = self.crossings(&ac2, &self.s2, tol_init)?;
            tries += 1;
        }

        if self.only_met && tries > 0 && simple(&ac1) && simple(&ac2) {
            // With the large tolerances of the tries, parallels that pass each other closely look as if they met. OCCT
            // takes these for crossings.
            const FAR: f64 = 100. * precision::confusion();
            for (list, ac) in [(&mut params, &ac1), (&mut points2, &ac2)] {
                let mut near = Vec::with_capacity(list.len());
                for p in list.iter() {
                    if self.bis.value(p.on_bisector)?.distance(&ac.value(p.on_first)?) < FAR {
                        near.push(*p);
                    } else if let Some(touch) = self.touch_near(ac, p)? {
                        near.push(touch);
                    }
                }
                *list = near;
            }
            // On large parts a touch is missed on one of the parallels or on both.
            let (from, to) = (self.bis.first_parameter(), self.bis.last_parameter());
            let is_finite = !precision::is_infinite(from) && !precision::is_infinite(to);
            if is_finite && (params.len() != points2.len() || params.is_empty()) {
                if let Some(on_bisector) = self.touch_between(from, to)? {
                    let place = self.bis.value(on_bisector)?;
                    for (list, ac) in [(&mut params, &ac1), (&mut points2, &ac2)] {
                        let at = param_at(&place, ac, ac.first_parameter())?;
                        *list = at.map(|on_first| Crossing { on_bisector, on_first, on_second: 0. }).into_iter().collect();
                    }
                }
            }
        }

        if params.is_empty() && points2.len() == 1 {
            params.extend(nearest_end(&self.bis, &ac1, self.offset, points2[0].on_bisector)?);
        } else if params.len() == 1 && points2.is_empty() {
            points2.extend(nearest_end(&self.bis, &ac2, self.offset, params[0].on_bisector)?);
        }

        // Keep the crossings that both parallels have at the same place of the bisector.
        const SAME: f64 = 4. * 100. * precision::p_confusion();
        if params.len() == 1 && points2.len() == 1 {
            params[0].on_second = points2[0].on_first;
            self.settle(&ac1, &ac2, &mut params)?;
            self.refine(&ac1, &ac2, &mut params)?;
            return Ok(params);
        }
        let mut i = 0;
        while i < params.len().min(points2.len()) {
            occt_parallel::tick();
            let (x1, x2) = (params[i].on_bisector, points2[i].on_bisector);
            let d = (x1 - x2).abs();
            if d > SAME && d <= tol_init {
                if x1 < x2 {
                    params.remove(i);
                } else {
                    points2.remove(i);
                }
            } else {
                i += 1;
            }
        }
        let nb = params.len().min(points2.len());
        params.truncate(nb);
        points2.truncate(nb);

        if nb > 1 && join_type == JoinType::Intersection {
            // Of several crossings the first on the bisector counts, and those within the range the edge had before it was
            // prolonged.
            let (init_fpar, init_lpar) = initial_range(&ac1, init_shape1, init_shape2, ends, is_open_result)?;
            let mut imin = 0;
            for i in 1..nb {
                if params[i].on_bisector < params[imin].on_bisector {
                    imin = i;
                }
            }
            let mut i = 0;
            let mut keep = |p: &Crossing| {
                i += 1;
                i - 1 == imin || (p.on_first >= init_fpar && p.on_first <= init_lpar)
            };
            (params, points2) = params.iter().zip(points2).filter(|(p, _)| keep(p)).unzip();
        }
        for (p, q) in params.iter_mut().zip(&points2) {
            p.on_second = q.on_first;
        }
        self.settle(&ac1, &ac2, &mut params)?;
        self.refine(&ac1, &ac2, &mut params)?;
        Ok(params)
    }

    /// Where between two parameters the bisector touches the parallels: the place nearest to the elements, if it has the
    /// offset for its distance.
    fn touch_between(&self, from: f64, to: f64) -> Result<Option<f64>> {
        const N: i32 = 16;
        let distance = |u: f64| self.distance(&self.bis.value(u)?);
        let step = (to - from) / f64::from(N);
        let (mut best, mut gap) = ((f64::MAX, from), 0f64);
        let mut last: Option<Pnt2d> = None;
        for i in 0..=N {
            let u = from + step * f64::from(i);
            let p = self.bis.value(u)?;
            let d = self.distance(&p)?;
            if d < best.0 {
                best = (d, u);
            }
            gap = last.map_or(gap, |q| gap.max(q.distance(&p)));
            last = Some(p);
        }
        // The distance changes by no more than the way that the point goes.
        if best.0 - gap > self.offset.abs() {
            return Ok(None);
        }
        let (mut from, mut to) = (from.max(best.1 - step), to.min(best.1 + step));
        for _ in 0..60 {
            let (a, b) = (from + (to - from) / 3., to - (to - from) / 3.);
            if distance(a)? < distance(b)? {
                to = b;
            } else {
                from = a;
            }
        }
        let u = (from + to) / 2.;
        Ok(((distance(u)? - self.offset.abs()).abs() < precision::confusion()).then_some(u))
    }

    /// The touch near a crossing that was found with a large tolerance: its places may be far beside it.
    fn touch_near(&self, ac: &Geom2dAdaptorCurve, p: &Crossing) -> Result<Option<Crossing>> {
        let half = 0.25 * self.offset.abs() / self.bis.d1(p.on_bisector)?.d1.magnitude();
        let from = (p.on_bisector - half).max(self.bis.first_parameter());
        let to = (p.on_bisector + half).min(self.bis.last_parameter());
        let Some(on_bisector) = self.touch_between(from, to)? else { return Ok(None) };
        let on_first = param_at(&self.bis.value(on_bisector)?, ac, p.on_first)?;
        Ok(on_first.map(|on_first| Crossing { on_bisector, on_first, on_second: 0. }))
    }

    /// Whether no point of the two elements is nearer to a place than the offset.
    fn is_at_offset(&self, p: &Pnt2d) -> Result<bool> {
        let least = self.offset.abs() - 1.0e-6;
        Ok(distance_to(p, &self.s1)? > least && distance_to(p, &self.s2)? > least)
    }

    /// Where a bisector only touches the parallels, the tolerance of the search lets each of the three places be up to 0.2
    /// beside the others. If one of them is on all three curves it is the crossing. And the parallel of a curve meets the
    /// circle about the end of the curve, or the parallel of a curve that goes on without a corner, in its own end and
    /// without an angle, unless it bends too much there. OCCT leaves the places as they are.
    fn settle(&self, ac1: &Geom2dAdaptorCurve, ac2: &Geom2dAdaptorCurve, params: &mut [Crossing]) -> Result<()> {
        for p in params {
            let (first, second) = (ac1.value(p.on_first)?, ac2.value(p.on_second)?);
            let mut is_settled = false;
            for place in [self.bis.value(p.on_bisector)?, first, second] {
                let on_bisector = param_at(&place, &self.bis, p.on_bisector)?;
                let (on_first, on_second) = (param_at(&place, ac1, p.on_first)?, param_at(&place, ac2, p.on_second)?);
                if let (Some(on_bisector), Some(on_first), Some(on_second)) = (on_bisector, on_first, on_second) {
                    *p = Crossing { on_bisector, on_first, on_second };
                    is_settled = true;
                    break;
                }
            }
            if is_settled || first.is_equal(&second, TOL) {
                continue;
            }
            for end in [ac1.first_parameter(), ac1.last_parameter()] {
                let place = ac1.value(end)?;
                if self.is_at_offset(&place)? && place.distance(&first) < 0.05 * self.offset.abs() {
                    if let Some(at) = param_at(&place, ac2, p.on_second)? {
                        (p.on_first, p.on_second) = (end, at);
                    }
                }
            }
            for end in [ac2.first_parameter(), ac2.last_parameter()] {
                let place = ac2.value(end)?;
                if self.is_at_offset(&place)? && place.distance(&second) < 0.05 * self.offset.abs() {
                    if let Some(at) = param_at(&place, ac1, p.on_first)? {
                        (p.on_first, p.on_second) = (at, end);
                    }
                }
            }
        }
        Ok(())
    }

    /// The crossings lie on a bisector that is computed to about 1e-3 only, unless both elements are lines, circles or
    /// points. Newton's method finds the exact place.
    fn refine(&self, ac1: &Geom2dAdaptorCurve, ac2: &Geom2dAdaptorCurve, params: &mut [Crossing]) -> Result<()> {
        let simple = |a: &Geom2dAdaptorCurve| matches!(a.get_type(), CurveType::Circle | CurveType::Line);
        if !self.exact || (simple(ac1) && simple(ac2)) {
            return Ok(());
        }
        for p in params {
            let (mut u, mut v) = (p.on_first, p.on_second);
            for _ in 0..20 {
                let (a, b) = (ac1.d1(u)?, ac2.d1(v)?);
                let gap = b.p.xy() - a.p.xy();
                let (ta, tb) = (a.d1.xy(), b.d1.xy());
                let det = ta.crossed(tb);
                if det.abs() < 1.0e-6 * ta.modulus() * tb.modulus() {
                    // Parallels that touch.
                    break;
                }
                let (du, dv) = (gap.crossed(tb) / det, gap.crossed(ta) / det);
                u += du;
                v += dv;
                if du.abs() < precision::p_confusion() && dv.abs() < precision::p_confusion() {
                    if ac1.value(u)?.distance(&ac1.value(p.on_first)?) < 0.05 * self.offset.abs() {
                        (p.on_first, p.on_second) = (u, v);
                    }
                    break;
                }
            }
        }
        Ok(())
    }

    /// AddOrConfuse: an end of the bisector that lies on the parallels joins the crossings, unless it is there already.
    pub fn add_or_confuse(&self, start: bool, edge1: &Edge, edge2: &Edge, params: &mut Vec<Crossing>) -> Result<()> {
        let (c1, f, l) = pcurve(edge1)?;
        let ac1 = Geom2dAdaptorCurve::with_bounds(&c1, f, l)?;
        let (c2, f2, l2) = pcurve(edge2)?;
        let ac2 = Geom2dAdaptorCurve::with_bounds(&c2, f2, l2)?;
        let u_bis = if start { self.bis.first_parameter() } else { self.bis.last_parameter() };
        let p_bis = self.bis.value(u_bis)?;
        if let Some(p) = if start { params.first_mut() } else { params.last_mut() } {
            if p_bis.is_equal(&ac1.value(p.on_first)?, TOL) {
                p.on_second = param_at(&p_bis, &ac2, p.on_second)?.unwrap_or(p.on_second);
                return Ok(());
            }
        }
        let projector1 = ProjectPointOnCurve2d::init(&p_bis, &c1, f, l)?;
        let projector2 = ProjectPointOnCurve2d::init(&p_bis, &c2, f2, l2)?;
        for p in [&projector1, &projector2] {
            if p.nb_points() == 0 || !p.nearest_point()?.is_equal(&p_bis, TOL) {
                return Ok(());
            }
        }
        let p = Crossing {
            on_bisector: u_bis,
            on_first: projector1.lower_distance_parameter()?,
            on_second: projector2.lower_distance_parameter()?,
        };
        if start {
            params.insert(0, p);
        } else {
            params.push(p);
        }
        Ok(())
    }

    /// IsInside: the point is nearer to the elements than the offset.
    pub fn is_inside(&self, p: &Pnt2d) -> Result<bool> {
        Ok(self.distance(p)? < self.offset.abs() - precision::confusion())
    }

    /// No piece of the bisector between two crossings is farther from the elements than the offset: nothing is left
    /// between the two parallels. Where they lie on each other all along it, the crossings are no places of their own.
    pub fn is_flat(&self, params: &[Crossing]) -> Result<bool> {
        let mut from = self.bis.first_parameter();
        for to in params.iter().map(|p| p.on_bisector).chain([self.bis.last_parameter()]) {
            if self.distance(&self.bis.value((from + to) * 0.5)?)? >= self.offset.abs() + precision::confusion() {
                return Ok(false);
            }
            from = to;
        }
        Ok(true)
    }

    /// Whether the bisector leaves the parallels between two crossings. If it does not, they are one touch.
    pub fn is_apart(&self, a: &Crossing, b: &Crossing) -> Result<bool> {
        let middle = self.bis.value((a.on_bisector + b.on_bisector) * 0.5)?;
        Ok(self.distance(&middle)? >= self.offset.abs() + precision::confusion())
    }

    /// The distance of a point of the bisector from the elements.
    fn distance(&self, p: &Pnt2d) -> Result<f64> {
        if let Geometry::Point(p1) = &self.s1 {
            return Ok(p.distance(p1));
        }
        if let Geometry::Point(p2) = &self.s2 {
            return Ok(p.distance(p2));
        }
        distance_to(p, &self.s1)
    }
}

/// The range of the first edge before BRepFill_OffsetWire::MakeOffset prolonged its circle.
fn initial_range(
    ac1: &Geom2dAdaptorCurve,
    init_shape1: &Shape,
    init_shape2: &Shape,
    ends: &Ends,
    is_open_result: bool,
) -> Result<(f64, f64)> {
    let all = (-f64::MAX, f64::MAX);
    if init_shape1.shape_type() == ShapeEnum::Vertex || init_shape2.shape_type() == ShapeEnum::Vertex {
        return Ok(all);
    }
    let init_edge1 = topods::edge(init_shape1)?;
    let (first, last) = extends(&init_edge1, ends, is_open_result);
    let ic1 = BRepAdaptorCurve::new(&init_edge1)?;
    if ic1.get_type() != CurveType::Circle {
        return Ok(all);
    }
    let delta = 2. * PI - ic1.last_parameter() + ic1.first_parameter();
    let fpar = match (first, last) {
        (true, true) => ac1.first_parameter() + delta / 2.,
        (true, false) => ac1.first_parameter() + delta,
        (false, true) => ac1.first_parameter(),
        (false, false) => all.0,
    };
    Ok((fpar, fpar + ic1.last_parameter() - ic1.first_parameter()))
}

/// Whether the parallel of an edge is prolonged at its first and at its last parameter: not at the ends of an open
/// spine.
pub(crate) fn extends(e: &Edge, ends: &Ends, is_open_result: bool) -> (bool, bool) {
    if !is_open_result {
        return (true, true);
    }
    let (v1, v2) = vertices(e, false);
    let is_end = |v: &Vertex| v.is_same(&ends[0]) || v.is_same(&ends[1]);
    (!is_end(&v1), !is_end(&v2))
}
