// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of IntStart_SearchOnBoundaries.gxx with IntStart_PathPoint.gxx and IntStart_Segment.gxx: IntPatch_TheSOnBounds
//! (TheFunction = IntPatch_ArcFunction, TheTopolTool = Adaptor3d_TopolTool) and Contap_TheSearch (Contap_ArcFunction,
//! BRepTopAdaptor_TopolTool). TheArc is Adaptor2d_Curve2d in both; the vertices are the domain's.
//!
//! For each restriction arc it finds the points where the arc's image on the surface meets the quadric
//! (|F| <= tolerance, F = ArcFunction) and the parameter intervals where the image lies on the quadric.
//!
//! `all_roots` holds math_FunctionSample and math_FunctionAllRoots with their state numbers.

use super::all_roots::{FunctionAllRoots, FunctionSample};
use crate::adaptor::hsurface_tool::real_to_int_x86;
use crate::adaptor::{ArcDomain, HCurve2d, HVertexHandle, Surface};
use crate::intpatch::arc_function::ArcFunction;
use crate::intpatch::hinter_tool;
use crate::intsurf::quadric::Quadric;
use crate::{Error, Result};
use occt_brepadaptor::curve_on_surface::CurveOnSurface;
use occt_brepadaptor::{BRepAdaptorCurve, CurveAdaptor};
use occt_extrema2::curve::AdCurve;
use occt_extrema2::ext_cc::ExtCC;
use occt_extrema2::int_cs::{HInter, IntersectionPoint};
use occt_geom::elementary::{ConicalSurface, CylindricalSurface, Plane, SphericalSurface};
use occt_geom::{Curve, CurveType, GeomAdaptorCurve, GeomAdaptorSurface, GeomCurve, HCurve, Line, Surface as GSurface, SurfaceType};
use occt_gp::{precision, Lin, Pnt};
use occt_math::function::{Function, FunctionWithDerivative};
use occt_math::BrentMinimum;
use occt_topo::brep::tool;
use std::sync::Arc;

/// `TheFunction`: how far the image of an arc is from the solution.
pub trait BoundaryFunction: FunctionWithDerivative {
    /// Set(A)
    fn set_arc(&mut self, a: &HCurve2d);
    fn nb_samples(&self) -> Result<i32>;
    /// Valpoint(Index), 1-based.
    fn valpoint(&self, index: i32) -> Result<Pnt>;
    fn last_computed_point(&self) -> Pnt;
    fn quadric(&self) -> Quadric;
    fn surface(&self) -> Option<&Surface>;
    /// The first evaluation error since the last call.
    fn take_error(&mut self) -> Option<Error>;
}

impl BoundaryFunction for ArcFunction<'_> {
    fn set_arc(&mut self, a: &HCurve2d) {
        ArcFunction::set_arc(self, a)
    }
    fn nb_samples(&self) -> Result<i32> {
        ArcFunction::nb_samples(self)
    }
    fn valpoint(&self, index: i32) -> Result<Pnt> {
        ArcFunction::valpoint(self, index)
    }
    fn last_computed_point(&self) -> Pnt {
        *ArcFunction::last_computed_point(self)
    }
    fn quadric(&self) -> Quadric {
        *ArcFunction::quadric(self)
    }
    fn surface(&self) -> Option<&Surface> {
        ArcFunction::surface(self)
    }
    fn take_error(&mut self) -> Option<Error> {
        ArcFunction::take_error(self)
    }
}

/// IntPatch_ThePathPointOfTheSOnBounds, Contap_ThePathPointOfTheSearch
#[derive(Clone, Debug)]
pub struct PathPoint<V = HVertexHandle> {
    pub point: Pnt,
    pub tol: f64,
    pub isnew: bool,
    pub vtx: Option<V>,
    pub arc: HCurve2d,
    pub param: f64,
}

impl<V> PathPoint<V> {
    /// (P, Tol, V, A, Parameter): a point on a vertex.
    pub fn on_vertex(p: Pnt, tol: f64, v: V, a: HCurve2d, param: f64) -> Self {
        PathPoint { point: p, tol, isnew: false, vtx: Some(v), arc: a, param }
    }
    /// (P, Tol, A, Parameter): a new point. OCCT's SetValue keeps the old vertex handle; it is unreadable then.
    pub fn new_point(p: Pnt, tol: f64, a: HCurve2d, param: f64) -> Self {
        PathPoint { point: p, tol, isnew: true, vtx: None, arc: a, param }
    }
    pub fn value(&self) -> &Pnt {
        &self.point
    }
    pub fn tolerance(&self) -> f64 {
        self.tol
    }
    pub fn is_new(&self) -> bool {
        self.isnew
    }
    /// Vertex(): DomainError on a new point.
    pub fn vertex(&self) -> Result<&V> {
        if self.isnew {
            return Err(Error::Domain("IntPatch_ThePathPointOfTheSOnBounds::Vertex"));
        }
        self.vtx.as_ref().ok_or(Error::Domain("IntPatch_ThePathPointOfTheSOnBounds::Vertex"))
    }
    pub fn arc(&self) -> &HCurve2d {
        &self.arc
    }
    pub fn parameter(&self) -> f64 {
        self.param
    }
}

/// IntPatch_TheSegmentOfTheSOnBounds, Contap_TheSegmentOfTheSearch
#[derive(Clone, Debug)]
pub struct Segment<V = HVertexHandle> {
    pub arc: HCurve2d,
    pub first: Option<PathPoint<V>>,
    pub last: Option<PathPoint<V>>,
}

impl<V: Clone> Segment<V> {
    fn new(arc: &HCurve2d) -> Self {
        Segment { arc: arc.clone(), first: None, last: None }
    }
    pub fn curve(&self) -> &HCurve2d {
        &self.arc
    }
    pub fn has_first_point(&self) -> bool {
        self.first.is_some()
    }
    pub fn has_last_point(&self) -> bool {
        self.last.is_some()
    }
    pub fn first_point(&self) -> Result<&PathPoint<V>> {
        self.first.as_ref().ok_or(Error::Domain("IntPatch_TheSegmentOfTheSOnBounds::FirstPoint"))
    }
    pub fn last_point(&self) -> Result<&PathPoint<V>> {
        self.last.as_ref().ok_or(Error::Domain("IntPatch_TheSegmentOfTheSOnBounds::LastPoint"))
    }
    /// SetLimitPoint(V, First)
    pub fn set_limit_point(&mut self, v: &PathPoint<V>, first: bool) {
        if first {
            self.first = Some(v.clone());
        } else {
            self.last = Some(v.clone());
        }
    }
}

/// IntPatch_TheSOnBounds, Contap_TheSearch
#[derive(Clone, Debug)]
pub struct SearchOnBoundaries<V = HVertexHandle> {
    done: bool,
    all: bool,
    spnt: Vec<PathPoint<V>>,
    sseg: Vec<Segment<V>>,
}

impl<V> Default for SearchOnBoundaries<V> {
    fn default() -> Self {
        SearchOnBoundaries { done: false, all: false, spnt: Vec::new(), sseg: Vec::new() }
    }
}

/// RealToInt: clamped to the int range; a NaN converts to INT_MIN on x86.
fn real_to_int(x: f64) -> i32 {
    if x < i32::MIN as f64 {
        i32::MIN
    } else if x > i32::MAX as f64 {
        i32::MAX
    } else {
        real_to_int_x86(x)
    }
}

fn check<F: BoundaryFunction>(func: &mut F) -> Result<()> {
    match func.take_error() {
        Some(e) => Err(e),
        None => Ok(()),
    }
}

/// MinFunction: F(t)^2 for math_BrentMinimum.
struct MinFunction<'f, F: BoundaryFunction> {
    func: &'f mut F,
}

impl<F: BoundaryFunction> Function for MinFunction<'_, F> {
    fn value(&mut self, x: f64, f: &mut f64) -> bool {
        if !self.func.value(x, f) {
            return false;
        }
        *f *= *f;
        true
    }
    fn get_state_number(&mut self) -> i32 {
        0
    }
}

fn find_vertex<D: ArcDomain, F: BoundaryFunction>(
    a: &HCurve2d,
    domain: &mut D,
    func: &mut F,
    pnt: &mut Vec<PathPoint<D::Vertex>>,
    toler: f64,
) -> Result<()> {
    domain.initialize_arc(a)?;
    domain.init_vertex_iterator();
    while domain.more_vertex() {
        occt_parallel::tick();
        let vtx = domain.vertex()?;
        let param = domain.vertex_parameter(&vtx, a)?;
        let mut valf = 0.0;
        func.value(param, &mut valf);
        check(func)?;
        if valf.abs() <= toler {
            let itemp = func.get_state_number();
            pnt.push(PathPoint::on_vertex(func.valpoint(itemp)?, toler, vtx, a.clone(), param));
        }
        domain.next_vertex();
    }
    Ok(())
}

/// A circle whose radius is as good as nothing.
fn is_degenerated_curve(c: &CurveOnSurface) -> Result<bool> {
    Ok(c.get_type() == CurveType::Circle && c.circle()?.radius() <= precision::confusion())
}

/// The quadric as a surface. A torus is not asked for here.
fn quadric_surface(q: &Quadric) -> Result<Surface> {
    let g = match q.type_quadric() {
        SurfaceType::Plane => GSurface::Plane(Plane::from_pln(&q.plane())),
        SurfaceType::Cylinder => GSurface::Cylinder(CylindricalSurface::from_cylinder(&q.cylinder()?)),
        SurfaceType::Cone => GSurface::Cone(ConicalSurface::from_cone(&q.cone()?)),
        SurfaceType::Sphere => GSurface::Sphere(SphericalSurface::from_sphere(&q.sphere()?)),
        _ => return Err(Error::Failure("IntStart_SearchOnBoundaries: no such quadric")),
    };
    Ok(Surface::Geom(GeomAdaptorSurface::new(&Arc::new(g))?))
}

fn is_degenerated_quadric(q: &Quadric) -> Result<bool> {
    if q.type_quadric() == SurfaceType::Cone {
        let a = q.cone()?.semi_angle().abs();
        if !(0.02..=1.55).contains(&a) {
            return Ok(true);
        }
    }
    Ok(false)
}

#[derive(Clone, Copy, Debug)]
struct SolInfo {
    index: usize,
    value: f64,
}

#[allow(clippy::too_many_arguments)]
fn bounded_arc<D: ArcDomain, F: BoundaryFunction>(
    a: &HCurve2d,
    domain: &mut D,
    pdeb: f64,
    pfin: f64,
    func: &mut F,
    pnt: &mut Vec<PathPoint<D::Vertex>>,
    seg: &mut Vec<Segment<D::Vertex>>,
    tol_boundary: f64,
    tol_tangency: f64,
    recheck_on_regularity: bool,
) -> Result<bool> {
    let mut nbi = 0usize;
    let mut nbp = 0usize;
    let (mut pardeb, mut parfin) = (0.0, 0.0);
    let mut eps_x = 1.0e-10;
    let mut nb_echant = func.nb_samples()?;
    if nb_echant < 100 {
        nb_echant = 100;
    }
    let mut n_tol_tangency = tol_tangency;
    if (pfin - pdeb) < (tol_tangency * 10.0) {
        n_tol_tangency = (pfin - pdeb) * 0.1;
    }
    if eps_x > (n_tol_tangency + n_tol_tangency) {
        eps_x = n_tol_tangency * 0.1;
    }

    // Rejection: bound F on [Pdeb, Pfin] from 6 samples and their slopes.
    let mut rejection = true;
    let mut minr = f64::MAX;
    let mut maxr = -minr;
    let mut maxdr = -minr;
    let mut dur = (pfin - pdeb) * 0.2;
    let mut ur = pdeb;
    for _ in 1..=6 {
        let (mut f, mut d) = (0.0, 0.0);
        if func.values(ur, &mut f, &mut d) {
            if d < 0.0 {
                d = -d;
            }
            d *= dur + dur;
            if d > maxdr {
                maxdr = d;
            }
            let lminr = f - d;
            let lmaxr = f + d;
            if lminr < minr {
                minr = lminr;
            }
            if lmaxr > maxr {
                maxr = lmaxr;
            }
            if minr < 0.0 && maxr > 0.0 {
                rejection = false;
                break;
            }
        }
        check(func)?;
        ur += dur;
    }
    if rejection {
        dur = 0.001 + maxdr + (maxr - minr) * 0.1;
        minr -= dur;
        maxr += dur;
        if minr < 0.0 && maxr > 0.0 {
            rejection = false;
        }
    }
    let mut arcsol = false;
    if rejection {
        return Ok(arcsol);
    }

    let quadric = func.quadric();
    let type_quad = quadric.type_quadric();
    let mut type_con_s = CurveType::OtherCurve;
    let mut int_cs: Option<Vec<IntersectionPoint>> = None;
    let mut is_int_cs_done = false;
    let mut p_sol: Option<FunctionAllRoots> = None;
    let echant = FunctionSample::new(pdeb, pfin, nb_echant);

    let mut aelargir = true;
    let mut maxdist = tol_boundary + tol_tangency;
    let mut i = 1;
    while i <= nb_echant && aelargir {
        occt_parallel::tick();
        let u = echant.get_parameter(i);
        let mut dist = 0.0;
        if func.value(u, &mut dist) && (dist > maxdist || -dist > maxdist) {
            aelargir = false;
        }
        check(func)?;
        i += 1;
    }
    if !(aelargir && maxdist < 0.01) {
        maxdist = tol_boundary;
    }

    if type_quad != SurfaceType::OtherSurface {
        let surf = func.surface().ok_or(Error::Failure("IntPatch_ArcFunction: no surface"))?;
        let cons = CurveOnSurface::new((**a).clone(), surf.clone())?;
        type_con_s = cons.get_type();
        let conic = matches!(
            type_con_s,
            CurveType::Line | CurveType::Circle | CurveType::Ellipse | CurveType::Parabola | CurveType::Hyperbola
        );
        if conic && type_quad != SurfaceType::Torus && !is_degenerated_curve(&cons)? && !is_degenerated_quadric(&quadric)? {
            let gahsurf = quadric_surface(&quadric)?;
            let c = AdCurve::new(CurveAdaptor::OnSurface(Box::new(cons)))?;
            let pts = HInter::perform(&c, &gahsurf)?.points;
            nbp = pts.len();
            int_cs = Some(pts);
            is_int_cs_done = true;
        }
        if nbp == 0 && nbi == 0 {
            is_int_cs_done = false;
        }
    }

    if !is_int_cs_done {
        let sol = FunctionAllRoots::new(func, &echant, eps_x, maxdist, maxdist);
        check(func)?;
        if !sol.is_done() {
            return Err(Error::Failure("IntStart_SearchOnBoundaries: math_FunctionAllRoots"));
        }
        nbp = sol.nb_points();
        p_sol = Some(sol);
    }

    // An arc between two faces that are smooth there and that comes near the solution everywhere is one.
    if recheck_on_regularity && nbp > 0 && domain.edge().is_some_and(occt_topo::brep::tool::has_continuity) {
        let the_tol = 5.0e-4;
        let again = FunctionAllRoots::new(func, &echant, eps_x, the_tol, the_tol);
        check(func)?;
        if !again.is_done() {
            return Err(Error::Failure("IntStart_SearchOnBoundaries: math_FunctionAllRoots"));
        }
        if again.nb_intervals() > 0 {
            const NB_SAMPLES: i32 = 10;
            let delta = (pfin - pdeb) / NB_SAMPLES as f64;
            let global_tol = the_tol * 10.0;
            let mut sol_on_boundary = true;
            for i in 0..=NB_SAMPLES {
                let mut value = 0.0;
                func.value(pdeb + i as f64 * delta, &mut value);
                check(func)?;
                if value.abs() > global_tol {
                    sol_on_boundary = false;
                    break;
                }
            }
            if sol_on_boundary {
                for i in 1..=again.nb_intervals() {
                    let mut newseg = Segment::new(a);
                    (pardeb, parfin) = again.get_interval(i);
                    if (pardeb - pdeb).abs() <= precision::p_confusion() {
                        pardeb = pdeb;
                    }
                    if (parfin - pfin).abs() <= precision::p_confusion() {
                        parfin = pfin;
                    }
                    let (ideb, ifin) = again.get_interval_state(i);
                    let ptdeb = func.valpoint(ideb)?;
                    let ptfin = func.valpoint(ifin)?;
                    let ranged = point_process(&ptdeb, pardeb, a, domain, pnt, the_tol)?;
                    newseg.set_limit_point(&pnt[ranged - 1], true);
                    let rangef = point_process(&ptfin, parfin, a, domain, pnt, the_tol)?;
                    newseg.set_limit_point(&pnt[rangef - 1], false);
                    seg.push(newseg);
                }
                return Ok(true);
            }
        }
    }

    if nbp > 0 {
        let mut a_si: Vec<SolInfo> = (1..=nbp)
            .map(|k| SolInfo {
                index: k,
                value: if is_int_cs_done {
                    int_cs.as_ref().unwrap()[k - 1].w
                } else {
                    p_sol.as_ref().unwrap().get_point(k)
                },
            })
            .collect();
        // std::sort on operator<; for up to 16 entries it is an insertion sort, which is stable like this one.
        a_si.sort_by(|x, y| x.value.partial_cmp(&y.value).unwrap_or(std::cmp::Ordering::Equal));
        let touches = treat_lc(a, domain, &quadric, tol_boundary, pnt)?;
        if !touches {
            for i in 0..nbp - 1 {
                let mut parap1 = a_si[i + 1].value;
                let mut para = a_si[i].value;
                let mut param = (para + parap1) * 0.5;
                let (mut yf, mut ym, mut yl) = (0.0, 0.0, 0.0);
                let okm = func.value(param, &mut ym);
                check(func)?;
                if okm && ym.abs() < maxdist {
                    let sm = 1f64.copysign(ym);
                    let mut a_tang = func.value(para, &mut yf) && func.value(parap1, &mut yl);
                    check(func)?;
                    if a_tang {
                        a_tang = a_tang && yf.abs() < maxdist && yl.abs() < maxdist;
                    }
                    if a_tang && is_int_cs_done && type_con_s == CurveType::Line {
                        let sf = 1f64.copysign(yf);
                        let sl = 1f64.copysign(yl);
                        a_tang = a_tang && (sm == sf) && (sm == sl);
                    }
                    if a_tang {
                        let mut a_tol = tol_boundary * 1000.0;
                        if a_tol > 0.001 {
                            a_tol = 0.001;
                        }
                        parap1 = if parap1.abs() < 1.0e9 { parap1 } else if parap1 >= 0.0 { 1.0e9 } else { -1.0e9 };
                        para = if para.abs() < 1.0e9 { para } else if para >= 0.0 { 1.0e9 } else { -1.0e9 };
                        let a_nb_nodes = real_to_int(((parap1 - para) / a_tol).ceil());
                        let mut a_val = f64::MAX;
                        let mut a_val_max = 0.0;
                        let a_delta = (parap1 - para) / (a_nb_nodes as f64 + 1.0);
                        // `ii <= aNbNodes + 1` in int: for aNbNodes = INT_MAX (RealToInt of a huge node count, as on
                        // an arc whose bounds came from ComputeBoundsfromInfinite) the sum overflows to INT_MIN and
                        // OCCT's loop does not run. Signed overflow is UB; the release build wraps.
                        let last = a_nb_nodes.wrapping_add(1);
                        let mut ii: i32 = 0;
                        while ii <= last {
                            occt_parallel::tick();
                            let a_cur_par = if ii < last { para + ii as f64 * a_delta } else { parap1 };
                            let mut a_cur_val = 0.0;
                            if func.value(a_cur_par, &mut a_cur_val) {
                                let an_abs_val = a_cur_val.abs();
                                if an_abs_val < a_val {
                                    a_val = an_abs_val;
                                    param = a_cur_par;
                                }
                                if an_abs_val > a_val_max {
                                    a_val_max = an_abs_val;
                                }
                            }
                            check(func)?;
                            ii += 1;
                        }
                        if is_int_cs_done && a_nb_nodes > 1 {
                            a_tang = (param - para).abs() > eps_x
                                && (parap1 - param).abs() > eps_x
                                && 0.01 * a_val_max <= a_val;
                        }
                        if a_tang {
                            a_si[i].value = pdeb - 1.0;
                            a_si[i + 1].value = param;
                        }
                    }
                }
            }
            for i in 0..nbp {
                let mut para = a_si[i].value;
                if (para - pdeb) < eps_x || (pfin - para) < eps_x {
                    continue;
                }
                let mut dist = 0.0;
                let ok = func.value(para, &mut dist);
                check(func)?;
                if !ok {
                    continue;
                }
                dist = dist.abs();
                let mut an_indx = -1;
                let a_param = a_si[i].value;
                if dist < maxdist
                    && !is_int_cs_done
                    && ((a_param - pdeb).abs() <= precision::p_confusion()
                        || (a_param - pfin).abs() <= precision::p_confusion())
                {
                    an_indx = p_sol.as_ref().unwrap().get_point_state(a_si[i].index);
                }
                let mut a_pnt = if an_indx < 0 { func.last_computed_point() } else { func.valpoint(an_indx)? };
                if dist > 0.1 * precision::confusion() {
                    let a_f_par = if i == 0 { pdeb } else { (para + a_si[i - 1].value) / 2.0 };
                    let a_l_par = if i == nbp - 1 { pfin } else { (para + a_si[i + 1].value) / 2.0 };
                    let mut a_min = BrentMinimum::new(precision::confusion(), 100, 1.0e-12);
                    a_min.perform(&mut MinFunction { func: &mut *func }, a_f_par, para, a_l_par);
                    check(func)?;
                    if a_min.is_done() {
                        para = a_min.location()?;
                        let p2d = a.value(para)?;
                        let s = func.surface().ok_or(Error::Failure("IntPatch_ArcFunction: no surface"))?;
                        a_pnt = s.value(p2d.x(), p2d.y())?;
                    }
                }
                point_process(&a_pnt, para, a, domain, pnt, tol_boundary)?;
            }
        }
    }

    if !is_int_cs_done {
        nbi = p_sol.as_ref().unwrap().nb_intervals();
    }
    if !recheck_on_regularity && nbp > 0 {
        nbi = 0;
    }
    for i in 1..=nbi {
        // IntCurveSurface_HInter never appends a segment (AppendSegment is empty), so only math_FunctionAllRoots
        // intervals reach this loop.
        let sol = p_sol.as_ref().ok_or(Error::Failure("IntStart_SearchOnBoundaries: segment without roots"))?;
        let mut newseg = Segment::new(a);
        (pardeb, parfin) = sol.get_interval(i);
        let (ideb, ifin) = sol.get_interval_state(i);
        let ptdeb = func.valpoint(ideb)?;
        let ptfin = func.valpoint(ifin)?;
        let ranged = point_process(&ptdeb, pardeb, a, domain, pnt, tol_boundary)?;
        newseg.set_limit_point(&pnt[ranged - 1], true);
        let rangef = point_process(&ptfin, parfin, a, domain, pnt, tol_boundary)?;
        newseg.set_limit_point(&pnt[rangef - 1], false);
        seg.push(newseg);
    }
    if nbi == 1 && (pardeb - pdeb).abs() < precision::p_confusion() && (parfin - pfin).abs() < precision::p_confusion() {
        arcsol = true;
    }
    Ok(arcsol)
}

/// ComputeBoundsfromInfinite: finite bounds for an infinite arc from the linear behaviour of F.
fn compute_bounds_from_infinite<F: BoundaryFunction>(func: &mut F) -> Result<(f64, f64)> {
    let (pdeb, pfin);
    let mut u0 = 0.0;
    let du = 0.001;
    let (mut dist0, mut dist1) = (0.0, 0.0);
    func.value(u0, &mut dist0);
    func.value(u0 + du, &mut dist1);
    check(func)?;
    let mut d_dist = dist1 - dist0;
    if d_dist != 0.0 {
        u0 -= du * dist0 / d_dist;
        let mut umin = u0 - 1e5;
        func.value(umin, &mut dist0);
        func.value(umin + du, &mut dist1);
        check(func)?;
        d_dist = dist1 - dist0;
        if d_dist != 0.0 {
            umin -= du * dist0 / d_dist;
        } else {
            umin -= 10.0;
        }
        let mut umax = u0 + 1e8;
        func.value(umax, &mut dist0);
        func.value(umax + du, &mut dist1);
        check(func)?;
        d_dist = dist1 - dist0;
        if d_dist != 0.0 {
            umax -= du * dist0 / d_dist;
        } else {
            umax += 10.0;
        }
        if umin > u0 {
            umin = u0 - 10.0;
        }
        if umax < u0 {
            umax = u0 + 10.0;
        }
        pfin = umax + 10. * (umax - umin);
        pdeb = umin - 10. * (umax - umin);
    } else {
        pdeb = 1e10;
        pfin = -1e10;
    }
    Ok((pdeb, pfin))
}

/// PointProcess: the index (1-based) in `pnt` of the point at `para` on `a`, added if new.
fn point_process<D: ArcDomain>(
    pt: &Pnt,
    para: f64,
    a: &HCurve2d,
    domain: &mut D,
    pnt: &mut Vec<PathPoint<D::Vertex>>,
    tol: f64,
) -> Result<usize> {
    let nbsol = pnt.len();
    domain.initialize_arc(a)?;
    domain.init_vertex_iterator();
    let mut found = false;
    let mut goon = domain.more_vertex();
    let mut range = 0;
    while goon {
        occt_parallel::tick();
        let vtx = domain.vertex()?;
        let dist = (para - domain.vertex_parameter(&vtx, a)?).abs();
        let toler = domain.vertex_tolerance(&vtx, a)?;
        if dist <= toler {
            let mut k = 1;
            let mut fnd = k > nbsol;
            while !fnd {
                occt_parallel::tick();
                let ptsol = &pnt[k - 1];
                if !ptsol.is_new()
                    && domain.identical(ptsol.vertex()?, &vtx)
                    && Arc::ptr_eq(ptsol.arc(), a)
                    && (ptsol.parameter() - para).abs() <= toler
                {
                    fnd = true;
                } else {
                    k += 1;
                    fnd = k > nbsol;
                }
            }
            if k <= nbsol {
                range = k;
            } else {
                pnt.push(PathPoint::on_vertex(*pt, tol, vtx, a.clone(), para));
                range = pnt.len();
            }
            found = true;
            goon = false;
        } else {
            domain.next_vertex();
            goon = domain.more_vertex();
        }
    }
    if !found {
        let mut found_internal = false;
        for (k, ptsol) in pnt.iter().enumerate() {
            if !Arc::ptr_eq(ptsol.arc(), a) || !ptsol.is_new() {
                continue;
            }
            if (ptsol.parameter() - para).abs() <= precision::p_confusion() {
                found_internal = true;
                range = k + 1;
            }
        }
        if !found_internal {
            let mut tol2 = tol * 1000.0;
            if tol2 > 0.005 {
                tol2 = 0.005;
            }
            pnt.push(PathPoint::new_point(*pt, tol2, a.clone(), para));
            range = pnt.len();
        }
    }
    Ok(range)
}

/// TreatLC: whether a line edge touches a cylinder, which the roots cannot show. The point goes into `pnt`.
fn treat_lc<D: ArcDomain>(
    a: &HCurve2d,
    domain: &D,
    quadric: &Quadric,
    tol_boundary: f64,
    pnt: &mut Vec<PathPoint<D::Vertex>>,
) -> Result<bool> {
    let Some(e) = domain.edge() else { return Ok(false) };
    if tool::degenerated(e) || quadric.type_quadric() != SurfaceType::Cylinder {
        return Ok(false);
    }
    let on_edge = BRepAdaptorCurve::new(e)?;
    if on_edge.get_type() != CurveType::Line {
        return Ok(false);
    }
    let (Some(c_edge), f, l) = tool::curve_transformed(e)? else { return Ok(false) };
    let cyl = quadric.cylinder()?;
    let axis: HCurve = Arc::new(Curve::Line(Line::from_lin(&Lin::new(*cyl.axis()))));
    let (c1, c2) = (GeomAdaptorCurve::new(&axis)?, GeomAdaptorCurve::new(&c_edge)?);
    let (u1, v1) = (axis.first_parameter(), axis.last_parameter());
    let (u2, v2) = (c_edge.first_parameter(), c_edge.last_parameter());
    let tol = precision::p_confusion();
    let nearest = ExtCC::with_ranges(&c1, &c2, u1, v1, u2, v2, tol, tol)?;
    if nearest.nb_ext()? != 1 {
        return Ok(false);
    }
    let (on_axis, on_edge) = nearest.points(1)?;
    let off = (on_edge.p.distance(&on_axis.p) - cyl.radius()).abs() / cyl.radius();
    if off > tol_boundary || on_edge.u < f + tol_boundary || on_edge.u > l - tol_boundary {
        return Ok(false);
    }
    pnt.push(PathPoint::new_point(on_edge.p, (1000. * tol_boundary).min(0.001), a.clone(), on_edge.u));
    Ok(true)
}

impl<V: Clone + std::fmt::Debug> SearchOnBoundaries<V> {
    pub fn new() -> Self {
        Self::default()
    }

    /// Perform(Func, Domain, TolBoundary, TolTangency, RecheckOnRegularity)
    pub fn perform<D: ArcDomain<Vertex = V>, F: BoundaryFunction>(
        &mut self,
        func: &mut F,
        domain: &mut D,
        tol_boundary: f64,
        tol_tangency: f64,
        recheck_on_regularity: bool,
    ) -> Result<()> {
        self.done = false;
        self.spnt.clear();
        self.sseg.clear();
        domain.init();
        self.all = domain.more();
        while domain.more() {
            occt_parallel::tick();
            let a = domain.value()?;
            // HasBeenSeen is always false for IntPatch_HInterTool: the "known points" branch is dead.
            func.set_arc(&a);
            find_vertex(&a, domain, func, &mut self.spnt, tol_boundary)?;
            let (mut pdeb, mut pfin) = hinter_tool::bounds(&a);
            if precision::is_negative_infinite(pdeb) || precision::is_positive_infinite(pfin) {
                (pdeb, pfin) = compute_bounds_from_infinite(func)?;
            }
            let arcsol = bounded_arc(
                &a,
                domain,
                pdeb,
                pfin,
                func,
                &mut self.spnt,
                &mut self.sseg,
                tol_boundary,
                tol_tangency,
                recheck_on_regularity,
            )?;
            self.all = self.all && arcsol;
            domain.next();
        }
        self.done = true;
        Ok(())
    }

    pub fn is_done(&self) -> bool {
        self.done
    }
    /// AllArcSolution: NotDone before Perform.
    pub fn all_arc_solution(&self) -> Result<bool> {
        if !self.done {
            return Err(Error::NotDone("IntStart_SearchOnBoundaries::AllArcSolution"));
        }
        Ok(self.all)
    }
    pub fn nb_points(&self) -> usize {
        self.spnt.len()
    }
    /// Point(Index), 1-based.
    pub fn point(&self, index: usize) -> Result<&PathPoint<V>> {
        if index < 1 {
            return Err(Error::OutOfRange("IntStart_SearchOnBoundaries::Point"));
        }
        self.spnt.get(index - 1).ok_or(Error::OutOfRange("IntStart_SearchOnBoundaries::Point"))
    }
    pub fn points(&self) -> &[PathPoint<V>] {
        &self.spnt
    }
    pub fn nb_segments(&self) -> usize {
        self.sseg.len()
    }
    /// Segment(Index), 1-based.
    pub fn segment(&self, index: usize) -> Result<&Segment<V>> {
        if index < 1 {
            return Err(Error::OutOfRange("IntStart_SearchOnBoundaries::Segment"));
        }
        self.sseg.get(index - 1).ok_or(Error::OutOfRange("IntStart_SearchOnBoundaries::Segment"))
    }
    pub fn segments(&self) -> &[Segment<V>] {
        &self.sseg
    }
}
