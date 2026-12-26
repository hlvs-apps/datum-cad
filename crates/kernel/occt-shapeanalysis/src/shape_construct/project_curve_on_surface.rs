// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeConstruct_ProjectCurveOnSurface: the 2D image of a 3D curve on a surface, by a formula for planes, along an
//! isoline, as a line, or through projected points. The points are straightened over the periods of the surface and
//! at its singular points.

use std::sync::Arc;

use occt_approx::interpolate::Geom2dApiInterpolate;
use occt_brepadaptor::{CurveAdaptor, SurfaceAdaptor};
use occt_geom::geom2d::{BSplineCurve2d, Line2d};
use occt_geom::{BSplineCurve, GeomAdaptorCurve, TrimmedCurve};
use occt_gp::{elclib, Dir, Dir2d, Lin, Lin2d};
use occt_int2d::conic_conic::IntConicConic;
use occt_int2d::intres2d::Domain;
use occt_projapprox::projected_curve::ProjectedCurve;

use crate::prelude::*;
use crate::shape_analysis::{adjust_to_period, HSurfaceAnalysis, ShapeAnalysisCurve, ShapeAnalysisSurface};
use crate::Result;

const NCONTROL: usize = 23;

/// The basis of trimmed curves, when it is a B-spline.
fn extract_bspline(c: &Curve) -> Option<&BSplineCurve> {
    match c {
        Curve::Trimmed(t) => extract_bspline(t.basis_curve()),
        Curve::BSpline(b) => Some(b),
        _ => None,
    }
}

fn coord(p: &Pnt2d, index: i32) -> f64 {
    if index == 1 {
        p.x()
    } else {
        p.y()
    }
}
fn set_coord(p: &mut Pnt2d, index: i32, v: f64) {
    if index == 1 {
        p.set_x(v)
    } else {
        p.set_y(v)
    }
}

/// SurfaceProjectorWithCache: knows the corners of a B-spline surface.
struct Projector<'a> {
    surf: &'a mut ShapeAnalysisSurface,
    corners: Vec<(Pnt, Pnt2d)>,
}

impl<'a> Projector<'a> {
    fn new(surf: &'a mut ShapeAnalysisSurface) -> Result<Self> {
        let mut corners = Vec::new();
        if let Surface::BSpline(s) = &**surf.surface() {
            let (nu, nv) = (s.nb_u_poles(), s.nb_v_poles());
            let (ku, kv) = (s.nb_u_knots(), s.nb_v_knots());
            let u_clamped = [s.u_multiplicity(1)? > s.u_degree(), s.u_multiplicity(ku)? > s.u_degree()];
            let v_clamped = [s.v_multiplicity(1)? > s.v_degree(), s.v_multiplicity(kv)? > s.v_degree()];
            let (u, v) = ([s.u_knot(1)?, s.u_knot(ku)?], [s.v_knot(1)?, s.v_knot(kv)?]);
            for j in 0..2 {
                for i in 0..2 {
                    if u_clamped[i] && v_clamped[j] {
                        corners.push((s.pole([1, nu][i], [1, nv][j])?, Pnt2d::new(u[i], v[j])));
                    }
                }
            }
        }
        Ok(Projector { surf, corners })
    }
    fn corner(&self, p: &Pnt, tol_sq: f64) -> Option<Pnt2d> {
        self.corners.iter().find(|c| c.0.square_distance(p) < tol_sq).map(|c| c.1)
    }
    fn value_of_uv(&mut self, p: &Pnt, tol: f64, tol_sq: f64) -> Result<Pnt2d> {
        match self.corner(p, tol_sq) {
            Some(c) => self.surf.next_value_of_uv(c, *p, tol, tol),
            None => self.surf.value_of_uv(*p, tol),
        }
    }
    fn next_value_of_uv(&mut self, hint: Pnt2d, p: &Pnt, tol: f64, tol_sq: f64, step: f64) -> Result<Pnt2d> {
        match self.corner(p, tol_sq) {
            Some(c) => self.surf.next_value_of_uv(c, *p, tol, tol),
            None => self.surf.next_value_of_uv(hint, *p, tol, step),
        }
    }
}

fn adjust_second_to_first_point(first: &Pnt2d, second: &mut Pnt2d, surf: &Surface) -> Result<()> {
    if surf.is_u_periodic() {
        let p = surf.u_period()?;
        second.set_x(elclib::in_period(second.x(), first.x() - p / 2., first.x() + p / 2.));
    }
    if surf.is_v_periodic() {
        let p = surf.v_period()?;
        second.set_y(elclib::in_period(second.y(), first.y() - p / 2., first.y() + p / 2.));
    }
    Ok(())
}

/// Brings four points of a line into one period; false when they do not jump.
fn fix_periodicity_troubles(pnt: &mut [Pnt2d; 4], idx: i32, period: f64, saved: Option<(usize, f64)>) -> bool {
    let (saved_point, saved_param) = saved.unwrap_or((0, 0.5 * period));
    let (mut min_param, mut max_param) = (0.0, period);
    if saved.is_some() {
        while min_param > saved_param {
            occt_parallel::tick();
            min_param -= period;
            max_param -= period;
        }
        while max_param < saved_param {
            occt_parallel::tick();
            min_param += period;
            max_param += period;
        }
    }
    let mut fix_iso_param = min_param;
    let mut is_iso_line = false;
    if max_param - saved_param < P_CONFUSION || saved_param - min_param < P_CONFUSION {
        fix_iso_param = saved_param;
        is_iso_line = true;
    }
    for p in pnt.iter_mut() {
        let mut param = coord(p, idx);
        param += adjust_to_period(param, min_param, max_param);
        if is_iso_line {
            if max_param - param < P_CONFUSION || param - min_param < P_CONFUSION {
                param = fix_iso_param;
            }
        } else {
            if max_param - param < P_CONFUSION {
                param = max_param;
            }
            if param - min_param < P_CONFUSION {
                param = min_param;
            }
        }
        set_coord(p, idx, param);
    }
    let mut is_jump = false;
    let mut prev_diff = 0.0;
    let mut sum_diff = 1.0;
    for i in 0..3 {
        let diff = coord(&pnt[i + 1], idx) - coord(&pnt[i], idx);
        if diff < -P_CONFUSION {
            sum_diff *= -1.0;
        }
        if diff * prev_diff < -P_CONFUSION {
            is_jump = true;
        }
        prev_diff = diff;
    }
    if !is_jump {
        return false;
    }
    for (i, j) in (1..=saved_point).rev().map(|i| (i, i - 1)).chain((saved_point..3).map(|i| (i, i + 1))) {
        let (a, b) = (coord(&pnt[i], idx), coord(&pnt[j], idx));
        let before = j < i;
        if sum_diff > 0. {
            if before && a > b {
                set_coord(&mut pnt[j], idx, b + period);
            } else if !before && a < b {
                set_coord(&mut pnt[j], idx, b - period);
            }
        } else if before && a < b {
            set_coord(&mut pnt[j], idx, b - period);
        } else if !before && a > b {
            set_coord(&mut pnt[j], idx, b + period);
        }
    }
    true
}

/// A B-spline whose speed differs too much between its knots to be sampled evenly.
fn is_bspline_curve_invalid(curve: &HCurve, first: f64, last: f64) -> Result<bool> {
    let Some(bspline) = extract_bspline(curve) else { return Ok(false) };
    let nb_knots = bspline.nb_knots();
    let mut first_param = first;
    let mut idx = 1;
    while idx <= nb_knots && first_param < last {
        occt_parallel::tick();
        if bspline.knot(idx)? > first {
            break;
        }
        idx += 1;
    }
    let adaptor = GeomAdaptorCurve::new(curve)?;
    let mut min_par_speed = INFINITE;
    let mut coeffs: Vec<f64> = Vec::new();
    while idx <= nb_knots && first_param < last {
        occt_parallel::tick();
        let knot = bspline.knot(idx)?;
        let last_param = if knot < last { knot } else { last };
        let mut nb_int_pnts = NCONTROL as i32;
        if idx > 1 {
            let len_thres = 1.0e-2;
            let len_ratio = (last_param - first_param) / (knot - bspline.knot(idx - 1)?);
            if len_ratio < len_thres {
                nb_int_pnts = (len_ratio / len_thres * f64::from(nb_int_pnts)) as i32;
                if nb_int_pnts < 2 {
                    nb_int_pnts = 2;
                }
            }
        }
        let step = (last_param - first_param) / f64::from(nb_int_pnts - 1);
        let mut p1 = adaptor.d0(first_param)?;
        let mut length3d = 0.0;
        for i in 1..nb_int_pnts {
            let p2 = adaptor.d0(first_param + step * f64::from(i))?;
            let dist = p2.distance(&p1);
            length3d += dist;
            p1 = p2;
            if dist / step < min_par_speed {
                min_par_speed = dist / step;
            }
        }
        let coeff = length3d / (last_param - first_param);
        if coeff.abs() > gp::resolution() {
            coeffs.push(coeff);
        }
        first_param = last_param;
        idx += 1;
    }
    let mut evenly_coeff = 0.;
    if !coeffs.is_empty() {
        evenly_coeff = coeffs.iter().fold(coeffs[0], |a, &b| if a < b { b } else { a }) / coeffs.iter().fold(coeffs[0], |a, &b| if b < a { b } else { a });
    }
    Ok(evenly_coeff > 1500.0 && min_par_speed > CONFUSION)
}

/// The points of the curve that are projected, with their parameters.
fn generate_curve_points(curve: &HCurve, first: f64, last: f64) -> Result<(Vec<Pnt>, Vec<f64>)> {
    let mut nb = NCONTROL;
    if let Some(b) = extract_bspline(curve) {
        let mut used_knots = 0;
        for i in 1..b.nb_knots() {
            if b.knot(i + 1)? > first && b.knot(i)? < last {
                used_knots += 1;
            }
        }
        let min_pnt = used_knots * (b.degree() as usize + 1);
        while nb < min_pnt {
            occt_parallel::tick();
            nb += NCONTROL - 1;
        }
    }
    let delta = (last - first) / (nb - 1) as f64;
    let params: Vec<f64> = (1..=nb)
        .map(|i| {
            if i == 1 {
                first
            } else if i == nb {
                last
            } else {
                first + (i - 1) as f64 * delta
            }
        })
        .collect();
    let points = params.iter().map(|&t| curve.d0(t)).collect::<std::result::Result<_, _>>()?;
    Ok((points, params))
}

/// Points of the 3D curve, their parameters and their images.
struct Points {
    p3d: Vec<Pnt>,
    params: Vec<f64>,
    p2d: Vec<Pnt2d>,
}

/// What isAnIsoparametric found. The curve runs along an isoline when `is` is set.
struct Iso {
    is: bool,
    type_u: bool,
    p1_on_iso: bool,
    value_p1: Pnt2d,
    p2_on_iso: bool,
    value_p2: Pnt2d,
    /// The isoline has the parameters of the curve.
    par2d3d: bool,
    c_iso: Option<HCurve>,
    t1: f64,
    t2: f64,
    params: Vec<f64>,
}

#[derive(Clone)]
pub struct ProjectCurveOnSurface {
    surf: Option<HSurfaceAnalysis>,
    preci: f64,
    status: i32,
    adjust_over_degen: i32,
    /// The ends of the curve before, and their images.
    cache: Vec<(Pnt, Pnt2d)>,
}

/// The image of a point near a pole where the curve begins, looked for beside that of the one before. At the pole every `u` is
/// as good as any other, so the search may end on the other side of it. Then all of the surface is searched.
fn point_after_pole(surf: &mut ShapeAnalysisSurface, from: Pnt2d, p: Pnt, preci: f64, farthest: f64) -> Result<Pnt2d> {
    let near = surf.next_value_of_uv(from, p, preci, farthest)?;
    let gap = surf.gap();
    if gap <= farthest + CONFUSION {
        return Ok(near);
    }
    let found = surf.value_of_uv(p, preci)?;
    if surf.gap() < gap {
        return Ok(found);
    }
    surf.next_value_of_uv(from, p, preci, farthest)
}

impl Default for ProjectCurveOnSurface {
    fn default() -> Self {
        ProjectCurveOnSurface { surf: None, preci: CONFUSION, status: encode_status(Status::Ok), adjust_over_degen: 1, cache: Vec::new() }
    }
}

impl ProjectCurveOnSurface {
    pub fn new() -> Self {
        Self::default()
    }
    pub fn init(&mut self, surf: &HSurface, preci: f64) -> Result<()> {
        self.init_analysis(&HSurfaceAnalysis::from_surface(surf)?, preci);
        Ok(())
    }
    pub fn init_analysis(&mut self, surf: &HSurfaceAnalysis, preci: f64) {
        self.set_surface(surf);
        self.preci = preci;
    }
    /// SetSurface: another surface forgets the ends of the last curve.
    pub fn set_surface(&mut self, surf: &HSurfaceAnalysis) {
        if self.surf.as_ref().is_some_and(|s| s.is_same(surf)) {
            return;
        }
        self.surf = Some(surf.clone());
        self.cache.clear();
    }
    pub fn set_precision(&mut self, preci: f64) {
        self.preci = preci;
    }
    /// AdjustOverDegenMode: where a curve over a pole lies: 1 on the first bound, 0 on the last, -1 not moved.
    pub fn set_adjust_over_degen_mode(&mut self, mode: i32) {
        self.adjust_over_degen = mode;
    }
    pub fn adjust_over_degen_mode(&self) -> i32 {
        self.adjust_over_degen
    }
    pub fn status(&self, s: Status) -> bool {
        decode_status(self.status, s)
    }

    pub fn perform(&mut self, c3d: &HCurve, first: f64, last: f64, tol_first: f64, tol_last: f64) -> Result<Option<HCurve2d>> {
        self.status = encode_status(Status::Ok);
        let Some(handle) = self.surf.clone() else {
            self.status |= encode_status(Status::Fail1);
            return Ok(None);
        };
        let trimmed = match &**c3d {
            Curve::Bezier(_) | Curve::BSpline(_) | Curve::Trimmed(_) => c3d.clone(),
            _ => Arc::new(Curve::Trimmed(TrimmedCurve::new(c3d.clone(), first, last, true, true)?)),
        };
        let mut surf = handle.borrow_mut();
        if let Some(c) = project_analytic(&trimmed, &surf)? {
            self.status |= encode_status(Status::Done1);
            return Ok(Some(c));
        }
        if is_bspline_curve_invalid(c3d, first, last)? {
            if let Some(c) = self.by_proj_lib(&surf, c3d, first, last) {
                return Ok(Some(c));
            }
        }
        let (p3d, params) = generate_curve_points(c3d, first, last)?;
        let mut pts = Points { p2d: vec![Pnt2d::new(0., 0.); p3d.len()], p3d, params };
        let mut c2d = self.approx_pcurve(&mut surf, c3d, tol_first, tol_last, &mut pts)?;
        if c2d.is_some() {
            self.status |= encode_status(Status::Done2);
            return Ok(c2d);
        }
        c2d = self.interpolate_pcurve(&pts);
        self.status |= encode_status(if c2d.is_none() { Status::Fail1 } else { Status::Done2 });
        Ok(c2d)
    }

    /// PerformByProjLib.
    pub fn perform_by_proj_lib(&mut self, c3d: &HCurve, first: f64, last: f64) -> Option<HCurve2d> {
        let Some(handle) = self.surf.clone() else {
            self.status = encode_status(Status::Fail1);
            return None;
        };
        let surf = handle.borrow();
        self.by_proj_lib(&surf, c3d, first, last)
    }

    fn by_proj_lib(&mut self, surf: &ShapeAnalysisSurface, c3d: &HCurve, first: f64, last: f64) -> Option<HCurve2d> {
        let s = SurfaceAdaptor::Geom(surf.adaptor3d().clone());
        let projected = GeomAdaptorCurve::with_bounds(c3d, first, last)
            .ok()
            .and_then(|c| ProjectedCurve::with_default_tolerance(&s, &CurveAdaptor::Geom(c)).ok());
        let Some(projected) = projected else {
            self.status = encode_status(Status::Fail3);
            return None;
        };
        use occt_geom::CurveType as T;
        let c2d = match projected.get_type() {
            T::Line | T::Circle | T::Ellipse | T::Parabola | T::Hyperbola | T::BSplineCurve => match projected.make_curve() {
                // The curve of an adaptor that is bounded comes with its bounds.
                Ok(c) => Some(match &*c {
                    Curve2d::Trimmed(t) => t.basis_curve().clone(),
                    _ => c.clone(),
                }),
                Err(occt_projapprox::Error::NullObject(_)) => None,
                Err(_) => {
                    self.status = encode_status(Status::Fail3);
                    return None;
                }
            },
            _ => None,
        };
        self.status = encode_status(if c2d.is_none() { Status::Fail2 } else { Status::Done1 });
        c2d
    }

    /// getLine: the line between the images of the ends, when the curve follows it. Second: the period had to be
    /// repaired; third: the first end was known.
    fn get_line(&self, surf: &mut ShapeAnalysisSurface, pts: &mut Points) -> Result<(Option<HCurve2d>, bool, bool)> {
        let nb = pts.p3d.len();
        let p = [pts.p3d[0], pts.p3d[1], pts.p3d[nb - 2], pts.p3d[nb - 1]];
        let mut p2d = [Pnt2d::new(0., 0.); 4];
        let mut tol = self.preci;
        let mut tol2 = tol * tol;
        let gs = surf.surface().clone();
        let (periodic_u, periodic_v) = (gs.is_u_periodic(), gs.is_v_periodic());
        if tol2 > 1.0 {
            tol = CONFUSION;
            tol2 = tol * tol;
        }
        if tol2 < precision::square_confusion() {
            tol2 = precision::square_confusion();
        }
        let old_tol2 = tol2;
        let mut saved: Option<(usize, Pnt2d)> = None;
        let mut is_recompute = false;
        let mut is_from_cache = false;
        {
            let mut projector = Projector::new(surf)?;
            let order: &[usize] = if periodic_u || periodic_v { &[0, 3, 1, 2] } else { &[0, 3] };
            for &i in order {
                p2d[i] = match self.cache.iter().find(|c| c.0.square_distance(&p[i]) < tol2) {
                    Some(c) => {
                        saved = Some((i, c.1));
                        if i == 0 {
                            is_from_cache = true;
                        }
                        projector.next_value_of_uv(c.1, &p[i], tol, tol2, tol)?
                    }
                    None => projector.value_of_uv(&p[i], tol, tol2)?,
                };
                let dist = projector.surf.gap();
                if tol2 < dist * dist {
                    tol2 = dist * dist;
                }
            }
        }
        if periodic_u {
            is_recompute = fix_periodicity_troubles(&mut p2d, 1, gs.u_period()?, saved.map(|s| (s.0, s.1.x())));
        }
        if periodic_v {
            is_recompute = fix_periodicity_troubles(&mut p2d, 2, gs.v_period()?, saved.map(|s| (s.0, s.1.y())));
        }
        let none = Ok((None, is_recompute, is_from_cache));
        if is_recompute && matches!(*gs, Surface::Sphere(_)) {
            return none;
        }
        pts.p2d[0] = p2d[0];
        pts.p2d[nb - 1] = p2d[3];
        tol2 = old_tol2;
        let params = &pts.params;
        let d_par = params[nb - 1] - params[0];
        if d_par.abs() < P_CONFUSION {
            return none;
        }
        let vec0 = Vec2d::from_points(&p2d[0], &p2d[3]);
        let (vx, vy) = (vec0.x() / d_par, vec0.y() / d_par);
        let at = |t: f64| (p2d[0].x() + vx * (t - params[0]), p2d[0].y() + vy * (t - params[0]));
        let mut is_normal_check = gs.is_cnu(1)? && gs.is_cnv(1)?;
        if is_normal_check {
            for i in 0..nb {
                let (u, v) = at(params[i]);
                let d = gs.d1(u, v)?;
                let normal = d.d1u.crossed(&d.d1v);
                if normal.square_magnitude() < precision::square_confusion() {
                    is_normal_check = false;
                    break;
                }
                let line = Lin::from_pnt_dir(d.p, Dir::from_vec(normal)?);
                if line.distance(&pts.p3d[i]) > tol {
                    return none;
                }
            }
        }
        if !is_normal_check {
            let first_point_dist = gs.value(p2d[0].x(), p2d[0].y())?.square_distance(&pts.p3d[0]);
            let wider = tol2 * 2. * first_point_dist;
            if tol2 < wider {
                tol2 = wider;
            }
            for i in 1..nb - 1 {
                let (u, v) = at(params[i]);
                let dist1 = gs.d0(u, v)?.square_distance(&pts.p3d[i]);
                if (first_point_dist - dist1).abs() > tol2 {
                    return none;
                }
            }
        }
        let length = vec0.magnitude();
        let curve = if (length - d_par).abs() <= P_CONFUSION {
            let (dx, dy) = (vec0.x() / length, vec0.y() / length);
            let start = Pnt2d::new(p2d[0].x() - params[0] * dx, p2d[0].y() - params[0] * dy);
            Curve2d::Line(Line2d::from_pnt_dir(start, Dir2d::new(dx, dy)?))
        } else {
            Curve2d::BSpline(BSplineCurve2d::new(vec![p2d[0], p2d[3]], vec![params[0], params[nb - 1]], vec![2, 2], 1, false)?)
        };
        Ok((Some(Arc::new(curve)), is_recompute, is_from_cache))
    }

    /// Remembers the ends of the curve for the next one.
    fn keep_ends(&mut self, pts: &Points, change_cycle: bool) {
        let n = pts.p3d.len() - 1;
        let (a, b) = ((pts.p3d[0], pts.p2d[0]), (pts.p3d[n], pts.p2d[n]));
        self.cache = if change_cycle { vec![a, b] } else { vec![b, a] };
    }

    /// approxPCurve: the line, or the images of the points in `pts`.
    fn approx_pcurve(&mut self, surf: &mut ShapeAnalysisSurface, c3d: &HCurve, tol_first: f64, tol_last: f64, pts: &mut Points) -> Result<Option<HCurve2d>> {
        let nb = pts.p3d.len();
        let nearer_last = |cache: &[(Pnt, Pnt2d)], pts: &Points| {
            cache.first().is_some_and(|c| {
                let to_last = c.0.distance(&pts.p3d[nb - 1]);
                c.0.distance(&pts.p3d[0]) > to_last && to_last < CONFUSION
            })
        };
        let mut is_pole = [false; 2];
        for (pole, p) in is_pole.iter_mut().zip([pts.p3d[0], pts.p3d[nb - 1]]) {
            *pole = surf.degenerated_values(p, self.preci)?.is_some();
        }
        let (line, is_recompute, is_from_cache_line) = self.get_line(surf, pts)?;
        if line.is_some() {
            let change_cycle = nearer_last(&self.cache, pts);
            self.keep_ends(pts, change_cycle);
            return Ok(line);
        }
        let gs = surf.surface().clone();
        let is_analytic = !matches!(*gs, Surface::Bezier(_) | Surface::BSpline(_));
        let (uf, ul, vf, vl) = gs.bounds();
        let preci = self.preci;
        let mut iso = self.is_an_isoparametric(surf, pts);
        let (mut iso_value, mut iso_par1, mut iso_par2) = (0., 0., 0.);
        if iso.is {
            let iso_closed;
            let (parf, parl);
            if iso.type_u {
                iso_value = iso.value_p1.x();
                iso_par1 = iso.value_p1.y();
                iso_par2 = iso.value_p2.y();
                iso_closed = surf.is_v_closed(preci)?;
                (parf, parl) = (vf, vl);
            } else {
                iso_value = iso.value_p1.y();
                iso_par1 = iso.value_p1.x();
                iso_par2 = iso.value_p2.x();
                iso_closed = surf.is_u_closed(preci)?;
                (parf, parl) = (uf, ul);
            }
            if !iso.par2d3d && !is_analytic {
                let along = if iso.type_u { 2 } else { 1 };
                let tdeb = iso.params[1];
                let tfin = iso.params[nb - 2];
                if iso_closed && (iso_par1 == parf || iso_par1 == parl) {
                    iso_par1 = if (tdeb - parf).abs() < (tdeb - parl).abs() { parf } else { parl };
                    set_coord(&mut iso.value_p1, along, iso_par1);
                }
                if iso_closed && (iso_par2 == parf || iso_par2 == parl) {
                    iso_par2 = if (tfin - parf).abs() < (tfin - parl).abs() { parf } else { parl };
                    set_coord(&mut iso.value_p2, along, iso_par2);
                }
                if !iso_closed && (tdeb - iso_par1).abs() > (tdeb - iso_par2).abs() && (tfin - iso_par2).abs() > (tfin - iso_par1).abs() {
                    std::mem::swap(&mut iso.value_p1, &mut iso.value_p2);
                    iso_value = coord(&iso.value_p1, 3 - along);
                    iso_par1 = coord(&iso.value_p1, along);
                    iso_par2 = coord(&iso.value_p2, along);
                }
            }
        }

        let (up, vp) = (ul - uf, vl - vf);
        let mut gap = preci;
        let mut is_from_cache = false;
        let mut saved_point = Pnt2d::new(0., 0.);
        let change_cycle = nearer_last(&self.cache, pts);
        let (mut need_resolve_u, mut need_resolve_v) = (false, false);
        let mut prev_p3d = Pnt::new(0., 0., 0.);
        let mut prev_p2d = Pnt2d::new(0., 0.);
        let mut p2d = Pnt2d::new(0., 0.);
        let from_pole = if change_cycle { is_pole[1] } else { is_pole[0] };
        // The second point is looked for from the first, the third from both.
        let next = |surf: &mut ShapeAnalysisSurface, ii: usize, from, p, farthest| {
            if from_pole && ii <= 3 {
                point_after_pole(surf, from, p, preci, farthest)
            } else {
                surf.next_value_of_uv(from, p, preci, farthest)
            }
        };
        for ii in 1..=nb {
            let ix = if change_cycle { nb - ii + 1 } else { ii };
            let p3d = pts.p3d[ix - 1];
            if iso.is {
                let mut t_par = 0.;
                if iso.par2d3d {
                    t_par = if iso_par2 > iso_par1 { pts.params[ix - 1] } else { iso.t1 + iso.t2 - pts.params[ix - 1] };
                } else if !is_analytic {
                    t_par = if ix == 1 {
                        iso_par1
                    } else if ix == nb {
                        iso_par2
                    } else {
                        iso.params[ix - 1]
                    };
                }
                if !iso.par2d3d && is_analytic {
                    if ix == 1 {
                        p2d = iso.value_p1;
                    } else if ix == nb {
                        p2d = iso.value_p2;
                    } else {
                        p2d = next(surf, ii, p2d, p3d, CONFUSION + 1000. * gap)?;
                        gap = surf.gap();
                    }
                } else if iso.type_u {
                    p2d = Pnt2d::new(iso_value, t_par);
                } else {
                    p2d = Pnt2d::new(t_par, iso_value);
                }
            } else {
                if ix == 1 && iso.p1_on_iso {
                    p2d = iso.value_p1;
                } else if ix == nb && iso.p2_on_iso {
                    p2d = iso.value_p2;
                } else {
                    if ix == 1 || ix == nb {
                        if !is_recompute {
                            p2d = pts.p2d[ix - 1];
                            gap = surf.gap();
                            if ix == 1 {
                                is_from_cache = is_from_cache_line;
                                saved_point = p2d;
                            }
                            continue;
                        }
                        match self.cache.iter().find(|c| c.0.square_distance(&p3d) < preci * preci) {
                            Some(c) => {
                                p2d = surf.next_value_of_uv(c.1, p3d, preci, CONFUSION + gap)?;
                                if ix == 1 {
                                    is_from_cache = true;
                                    saved_point = c.1;
                                }
                            }
                            None => p2d = surf.value_of_uv(p3d, preci)?,
                        }
                    } else {
                        p2d = next(surf, ii, p2d, p3d, CONFUSION + 1000. * gap)?;
                    }
                    gap = surf.gap();
                }
            }
            pts.p2d[ix - 1] = p2d;
            if nb > 23 && ii > 2 && ii < nb {
                let mut jump = |d: f64, period: f64, closed: &dyn Fn(&mut ShapeAnalysisSurface) -> Result<bool>| -> Result<bool> {
                    Ok(d.abs() > 0.95 * period
                        && prev_p3d.distance(&p3d) < preci
                        && !closed(surf)?
                        && surf.nb_singularities(preci)? > 0
                        && matches!(*gs, Surface::BSpline(_)))
                };
                need_resolve_u |= jump(p2d.x() - prev_p2d.x(), up, &|s| s.is_u_closed(preci))?;
                need_resolve_v |= jump(p2d.y() - prev_p2d.y(), vp, &|s| s.is_v_closed(preci))?;
            }
            prev_p3d = p3d;
            prev_p2d = p2d;
            if ii > 1 {
                // The next point is looked for where the last two point to.
                let q = pts.p2d[if change_cycle { ix } else { ix - 2 }];
                p2d = Pnt2d::new(2. * p2d.x() - q.x(), 2. * p2d.y() - q.y());
            }
        }

        if !iso.par2d3d {
            surf.project_degenerated_seq(&pts.p3d, &mut pts.p2d, preci, true)?;
            surf.project_degenerated_seq(&pts.p3d, &mut pts.p2d, preci, false)?;
        }
        let (point_first, point_last) = (pts.p3d[0], pts.p3d[nb - 1]);
        let tol_first = if tol_first < 0. { CONFUSION } else { tol_first };
        let tol_last = if tol_last < 0. { CONFUSION } else { tol_last };
        let mut i = 1;
        while let Some((s_preci, p3d, first_p2d, _, _, _, is_uiso)) = surf.singularity(i)? {
            occt_parallel::tick();
            if s_preci <= CONFUSION && point_first.distance(&p3d) <= tol_first {
                self.correct_extremity(surf, c3d, pts, true, &first_p2d, is_uiso)?;
            }
            if s_preci <= CONFUSION && point_last.distance(&p3d) <= tol_last {
                self.correct_extremity(surf, c3d, pts, false, &first_p2d, is_uiso)?;
            }
            i += 1;
        }

        let is_sphere = matches!(*gs, Surface::Sphere(_));
        let saved = is_from_cache.then_some(saved_point);
        if surf.is_u_closed(preci)? || need_resolve_u {
            self.straighten(surf, c3d, pts, 1, (uf, ul), gs.is_u_periodic(), saved)?;
        }
        if surf.is_v_closed(preci)? || need_resolve_v || is_sphere {
            self.straighten(surf, c3d, pts, 2, (vf, vl), gs.is_v_periodic(), saved)?;
        }
        if surf.is_v_closed(preci)? || is_sphere {
            // A jump over the bound that is left: the point nearest to a bound is put on it.
            for k in 1..pts.p2d.len() {
                if (pts.p2d[k].y() - pts.p2d[k - 1].y()).abs() <= vp / 2. {
                    continue;
                }
                let near = [(k - 1, vf), (k - 1, vl), (k, vf), (k, vl)];
                let d = near.map(|(j, v)| (pts.p2d[j].y() - v).abs());
                let mut m = 0;
                for j in 1..4 {
                    if d[j] < d[m] {
                        m = j;
                    }
                }
                pts.p2d[near[m].0].set_y(near[m].1);
            }
        }
        if self.adjust_over_degen != -1 {
            if surf.is_u_closed(preci)? {
                self.adjust_over_pole(surf, pts, 1, (uf, ul))?;
            } else if surf.is_v_closed(preci)? {
                self.adjust_over_pole(surf, pts, 2, (vf, vl))?;
            }
        }
        self.keep_ends(pts, change_cycle);
        Ok(None)
    }

    /// Points that jump over the bound of a closed surface are put beside each other, and the whole into the bounds.
    fn straighten(&self, surf: &mut ShapeAnalysisSurface, c3d: &HCurve, pts: &mut Points, index: i32, (min, max): (f64, f64), periodic: bool, saved: Option<Pnt2d>) -> Result<()> {
        let period = max - min;
        let tol_on_period = CONFUSION * period;
        let mut first = coord(&pts.p2d[0], index);
        if saved.is_none() {
            while first < min {
                occt_parallel::tick();
                first += period;
                set_coord(&mut pts.p2d[0], index, first);
            }
            while first > max {
                occt_parallel::tick();
                first -= period;
                set_coord(&mut pts.p2d[0], index, first);
            }
        }
        if let (true, Some(saved)) = (periodic, saved) {
            let at = coord(&saved, index);
            let (mut min_param, mut max_param) = (min, max);
            while min_param > at {
                occt_parallel::tick();
                min_param -= period;
                max_param -= period;
            }
            while max_param < at {
                occt_parallel::tick();
                min_param += period;
                max_param += period;
            }
            first += adjust_to_period(first, min_param, max_param);
            set_coord(&mut pts.p2d[0], index, first);
        }
        let mut prev = first;
        let (mut lowest, mut highest) = (first, first);
        let mut to_adjust = false;
        let mut k = 2;
        while k <= pts.p2d.len() {
            occt_parallel::tick();
            let mut cur = coord(&pts.p2d[k - 1], index);
            if (cur - prev).abs() > period / 2. {
                self.insert_additional_point_or_adjust(surf, &mut to_adjust, index, period, tol_on_period, &mut cur, prev, c3d, &mut k, pts)?;
            }
            prev = cur;
            if lowest > cur {
                lowest = cur;
            } else if highest < cur {
                highest = cur;
            }
            k += 1;
        }
        if saved.is_none() {
            let mid = 0.5 * (lowest + highest);
            let shift = if mid > max {
                -period
            } else if mid < min {
                period
            } else {
                return Ok(());
            };
            for p in &mut pts.p2d {
                let c = coord(p, index);
                set_coord(p, index, c + shift);
            }
        }
        Ok(())
    }

    /// A curve that runs over a pole changes its other parameter by half a period there: the part on a bound is put on
    /// the bound that is asked for.
    fn adjust_over_pole(&mut self, surf: &mut ShapeAnalysisSurface, pts: &mut Points, index: i32, (min, max): (f64, f64)) -> Result<()> {
        let period = max - min;
        surf.is_degenerated_pnt(Pnt::new(0., 0., 0.), self.preci)?;
        if surf.nb_singularities(self.preci)? <= 0 {
            return Ok(());
        }
        let n = pts.p2d.len();
        let mut prev = 0.;
        let (mut on_bound, mut prev_on_bound) = (false, false);
        let mut start = true;
        let mut ind = 1;
        while ind <= n {
            occt_parallel::tick();
            let cur = coord(&pts.p2d[ind - 1], index);
            if !surf.is_degenerated_pnt(pts.p3d[ind - 1], CONFUSION)? {
                on_bound = ((cur - 0.5 * (max + min)).abs() - period / 2.).abs() <= P_CONFUSION;
                if !start && ((cur - prev).abs() - period / 2.).abs() <= 0.01 * period {
                    break;
                }
                start = false;
                prev = cur;
                prev_on_bound = on_bound;
            }
            ind += 1;
        }
        if ind > n {
            return Ok(());
        }
        prev = if self.adjust_over_degen != 0 { min } else { max };
        let half = period / 2. + P_CONFUSION;
        let mut bring = |j: usize| {
            let mut cur = coord(&pts.p2d[j - 1], index);
            while cur < prev - half {
                occt_parallel::tick();
                cur += period;
                set_coord(&mut pts.p2d[j - 1], index, cur);
            }
            while cur > prev + half {
                occt_parallel::tick();
                cur -= period;
                set_coord(&mut pts.p2d[j - 1], index, cur);
            }
        };
        if prev_on_bound {
            (1..ind - 1).rev().for_each(&mut bring);
            set_coord(&mut pts.p2d[ind - 2], index, prev);
        } else if on_bound {
            (ind + 1..=n).for_each(&mut bring);
            set_coord(&mut pts.p2d[ind - 1], index, prev);
        }
        self.status |= encode_status(Status::Done4);
        Ok(())
    }

    /// correctExtremity: an end in a singular point is moved along the isoline to where the curve comes from.
    fn correct_extremity(&self, surf: &mut ShapeAnalysisSurface, c3d: &HCurve, pts: &mut Points, is_first: bool, point_on_iso_line: &Pnt2d, is_uiso: bool) -> Result<()> {
        let n = pts.p2d.len();
        let ind = if is_uiso { 2 } else { 1 };
        let other = 3 - ind;
        let gs = surf.surface().clone();
        let singularity_coord = coord(point_on_iso_line, other);
        let (end_at, second_at, first_at) = if is_first { (0, 1, 2) } else { (n - 1, n - 2, n - 3) };
        let end_point = pts.p2d[end_at];
        let finish_coord = coord(&end_point, other);
        let iso_line = Lin2d::new(end_point, if is_uiso { Dir2d::new(0., 1.)? } else { Dir2d::new(1., 0.)? });
        let is_periodic = if is_uiso { gs.is_v_periodic() } else { gs.is_u_periodic() };
        let mut first_point = pts.p2d[first_at];
        let mut second_point = pts.p2d[second_at];
        let finish_param = pts.params[end_at];
        let mut second_param = pts.params[second_at];
        if singularity_coord > finish_coord && coord(&second_point, other) > finish_coord {
            return Ok(());
        }
        if singularity_coord < finish_coord && coord(&second_point, other) < finish_coord {
            return Ok(());
        }
        let prev_dist = (coord(&second_point, ind) - coord(&first_point, ind)).abs();
        let cur_dist = (coord(&end_point, ind) - coord(&second_point, ind)).abs();
        if cur_dist <= 2. * prev_dist {
            return Ok(());
        }
        let beside = |p: &Pnt2d| if is_uiso { Pnt2d::new(finish_coord, p.y()) } else { Pnt2d::new(p.x(), finish_coord) };
        let mut finish_point = beside(&second_point);
        // The parameter halves its way to the end, so the loop comes to its end long before the limit.
        for _ in 0..1100 {
            if (coord(&second_point, other) - finish_coord).abs() <= 2. * P_CONFUSION {
                break;
            }
            let vec = Vec2d::from_points(&first_point, &second_point);
            if vec.square_magnitude() <= 1.0e-32 {
                break;
            }
            let line = Lin2d::new(first_point, Dir2d::new(vec.x(), vec.y())?);
            let mut inter = IntConicConic::new();
            inter.perform_lin_lin(&iso_line, &Domain::default(), &line, &Domain::default(), 1.0e-10, 1.0e-10)?;
            finish_point = if inter.is_done() && !inter.is_empty()? { *inter.point(1)?.value() } else { beside(&second_point) };
            let prev_point = first_point;
            first_point = second_point;
            let first_param = second_param;
            second_param = (first_param + finish_param) / 2.;
            if (second_param - first_param).abs() <= 2. * P_CONFUSION {
                break;
            }
            let p3d = c3d.d0(second_param)?;
            second_point = surf.next_value_of_uv(first_point, p3d, self.preci, CONFUSION)?;
            if is_periodic {
                adjust_second_to_first_point(&first_point, &mut second_point, &gs)?;
            }
            let prev_dist = (coord(&first_point, ind) - coord(&prev_point, ind)).abs();
            let cur_dist = (coord(&second_point, ind) - coord(&first_point, ind)).abs();
            if cur_dist > 2. * prev_dist {
                break;
            }
        }
        pts.p2d[end_at] = finish_point;
        Ok(())
    }

    /// insertAdditionalPointOrAdjust: between points that lie more than half a period apart, either the second is moved
    /// by the period or a point between them is added.
    fn insert_additional_point_or_adjust(&self, surf: &mut ShapeAnalysisSurface, to_adjust: &mut bool, ind_coord: i32, period: f64, tol_on_period: f64, cur_coord: &mut f64, prev_coord: f64, c3d: &HCurve, index: &mut usize, pts: &mut Points) -> Result<()> {
        let corrected = elclib::in_period(*cur_coord, prev_coord - period / 2., prev_coord + period / 2.);
        if !*to_adjust {
            let cur_par = pts.params[*index - 1];
            let prev_par = pts.params[*index - 2];
            let mut mid_par = (prev_par + cur_par) / 2.;
            let mut mid_p3d = c3d.d0(mid_par)?;
            let mut mid_p2d = surf.value_of_uv(mid_p3d, self.preci)?;
            let mut mid_coord = elclib::in_period(coord(&mid_p2d, ind_coord), prev_coord - period / 2., prev_coord + period / 2.);
            let (mut first_coord, mut last_coord) = (prev_coord, corrected);
            if last_coord < first_coord {
                std::mem::swap(&mut first_coord, &mut last_coord);
            }
            if last_coord - first_coord <= tol_on_period || (first_coord <= mid_coord && mid_coord <= last_coord) {
                *to_adjust = true;
            } else {
                let mut success = true;
                let (mut first_t, mut last_t) = (prev_par, cur_par);
                mid_coord = coord(&mid_p2d, ind_coord);
                while (mid_coord - prev_coord).abs() >= period / 2. - tol_on_period || (*cur_coord - mid_coord).abs() >= period / 2. - tol_on_period {
                    occt_parallel::tick();
                    if mid_par - first_t <= P_CONFUSION || last_t - mid_par <= P_CONFUSION {
                        success = false;
                        break;
                    }
                    if (mid_coord - prev_coord).abs() >= period / 2. - tol_on_period {
                        last_t = (first_t + last_t) / 2.;
                    } else {
                        first_t = (first_t + last_t) / 2.;
                    }
                    mid_par = (first_t + last_t) / 2.;
                    mid_p3d = c3d.d0(mid_par)?;
                    mid_p2d = surf.value_of_uv(mid_p3d, self.preci)?;
                    mid_coord = coord(&mid_p2d, ind_coord);
                }
                if success {
                    pts.p3d.insert(*index - 1, mid_p3d);
                    pts.params.insert(*index - 1, mid_par);
                    pts.p2d.insert(*index - 1, mid_p2d);
                    *index += 1;
                } else {
                    *to_adjust = true;
                }
            }
        }
        if *to_adjust {
            *cur_coord = corrected;
            set_coord(&mut pts.p2d[*index - 1], ind_coord, corrected);
        }
        Ok(())
    }

    fn interpolate_pcurve(&self, pts: &Points) -> Option<HCurve2d> {
        let mut preci = self.preci / (100 * pts.p3d.len()) as f64;
        let (p2d, params) = check_points2d(&pts.p2d, &pts.params, &mut preci);
        if p2d.len() < 2 {
            return None;
        }
        let mut inter = Geom2dApiInterpolate::with_parameters(&p2d, &params, false, preci).ok()?;
        inter.perform().ok()?;
        if !inter.is_done() {
            return None;
        }
        Some(Arc::new(Curve2d::BSpline(inter.curve().ok()?)))
    }

    /// isAnIsoparametric: does the curve run along a bound of the surface?
    fn is_an_isoparametric(&self, surf: &mut ShapeAnalysisSurface, pts: &Points) -> Iso {
        let zero = Pnt2d::new(0., 0.);
        let mut iso = Iso {
            is: false,
            type_u: false,
            p1_on_iso: false,
            value_p1: zero,
            p2_on_iso: false,
            value_p2: zero,
            par2d3d: false,
            c_iso: None,
            t1: 0.,
            t2: 0.,
            params: vec![0.; pts.p3d.len()],
        };
        // An exception on the way means that it does not.
        iso.is = self.find_iso(surf, pts, &mut iso).unwrap_or(false);
        iso
    }

    fn find_iso(&self, surf: &mut ShapeAnalysisSurface, pts: &Points, iso: &mut Iso) -> Result<bool> {
        let prec = CONFUSION;
        let nb = pts.p3d.len();
        let gs = surf.surface().clone();
        let (u1, u2, v1, v2) = if matches!(*gs, Surface::RectangularTrimmed(_)) { gs.bounds() } else { surf.bounds() };
        let sac = ShapeAnalysisCurve::new();
        let ends = [pts.p3d[0], pts.p3d[nb - 1]];
        let mut mpt = [0; 2];
        let mut tpar = [0.0; 2];
        let mut iso_value = 0.;
        let mut mindist2 = 4. * prec * prec;
        let mut mind2 = [mindist2; 2];
        for (j, iso_val) in [u1, u2, v1, v2].into_iter().enumerate() {
            if precision::is_infinite(iso_val) {
                continue;
            }
            let iso_u = j < 2;
            let c = if iso_u { surf.u_iso(iso_val) } else { surf.v_iso(iso_val) };
            let bx = *match j {
                0 => surf.box_uf(),
                1 => surf.box_ul(),
                2 => surf.box_vf(),
                _ => surf.box_vl(),
            };
            let Some(c) = c else { continue };
            let (tt1, tt2) = if iso_u { (v1, v2) } else { (u1, u2) };
            let ext1 = c.d0(tt1)?;
            let ext2 = c.d0(tt2)?;
            let extmi = c.d0((tt1 + tt2) / 2.)?;
            if ext1.is_equal(&ext2, prec) && ext1.is_equal(&extmi, prec) {
                continue;
            }
            let (mut on_ext1, mut on_ext2) = (false, false);
            let mut currd2 = [0.0; 2];
            let mut tp = [0.0; 2];
            let mut mp = [0; 2];
            for i in 0..2 {
                currd2[i] = ends[i].square_distance(&ext1);
                if currd2[i] <= prec * prec && !on_ext1 {
                    (mp[i], tp[i], on_ext1) = (1, tt1, true);
                    continue;
                }
                currd2[i] = ends[i].square_distance(&ext2);
                if currd2[i] <= prec * prec && !on_ext2 {
                    (mp[i], tp[i], on_ext2) = (2, tt2, true);
                    continue;
                }
                if (matches!(*gs, Surface::Sphere(_)) && !iso_u) || bx.is_out_pnt(&ends[i]) {
                    continue;
                }
                let (cf, cl) = finite_range(&c);
                let (dist, _, t) = sac.project_range(&c, &ends[i], prec, cf, cl, true)?;
                currd2[i] = dist * dist;
                if dist <= prec && t >= cf && t <= cl {
                    (mp[i], tp[i]) = (3, t);
                }
            }
            if mp[0] > 0 && mp[1] > 0 && (tp[0] - tp[1]).abs() < P_CONFUSION {
                continue;
            }
            let at = |t: f64| if iso_u { Pnt2d::new(iso_val, t) } else { Pnt2d::new(t, iso_val) };
            if mp[0] > 0 && (!iso.p1_on_iso || currd2[0] < mind2[0]) {
                iso.p1_on_iso = true;
                mind2[0] = currd2[0];
                iso.value_p1 = at(tp[0]);
            }
            if mp[1] > 0 && (!iso.p2_on_iso || currd2[1] < mind2[1]) {
                iso.p2_on_iso = true;
                mind2[1] = currd2[1];
                iso.value_p2 = at(tp[1]);
            }
            if mp[0] <= 0 || mp[1] <= 0 {
                continue;
            }
            let md2 = currd2[0] + currd2[1];
            if mindist2 <= md2 {
                continue;
            }
            mindist2 = md2;
            mpt = mp;
            tpar = tp;
            iso.type_u = iso_u;
            iso_value = iso_val;
            iso.c_iso = Some(c);
            (iso.t1, iso.t2) = (tt1, tt2);
        }
        let (Some(c), true) = (iso.c_iso.clone(), mpt[0] > 0 && mpt[1] > 0) else { return Ok(false) };
        iso.p1_on_iso = true;
        iso.p2_on_iso = true;
        let at = |t: f64| if iso.type_u { Pnt2d::new(iso_value, t) } else { Pnt2d::new(t, iso_value) };
        iso.value_p1 = at(tpar[0]);
        iso.value_p2 = at(tpar[1]);
        if mpt[0] != 3 && mpt[1] != 3 {
            iso.par2d3d = true;
            for i in 1..nb - 1 {
                let t = if tpar[1] > tpar[0] { pts.params[i] } else { iso.t1 + iso.t2 - pts.params[i] };
                if !pts.p3d[i].is_equal(&c.d0(t)?, prec) {
                    iso.par2d3d = false;
                    break;
                }
            }
        }
        if iso.par2d3d {
            return Ok(true);
        }
        let mut prev_param = tpar[0];
        let (cf, cl) = finite_range(&c);
        for i in 1..nb - 1 {
            let (dist, _, t) = sac.next_project_range(prev_param, &c, &pts.p3d[i], prec, cf, cl, false)?;
            prev_param = t;
            iso.params[i] = t;
            if dist > prec || t < cf || t > cl {
                return Ok(false);
            }
        }
        Ok(true)
    }
}

/// The range of a curve, cut at 1000 where it is infinite.
fn finite_range(c: &Curve) -> (f64, f64) {
    let (mut cf, mut cl) = (c.first_parameter(), c.last_parameter());
    if precision::is_infinite(cf) {
        cf = -1000.;
    }
    if precision::is_infinite(cl) {
        cl = 1000.;
    }
    (cf, cl)
}

/// projectAnalytic: on a plane, also a trimmed or offset one, by the projection of the plane.
fn project_analytic(c3d: &HCurve, surf: &ShapeAnalysisSurface) -> Result<Option<HCurve2d>> {
    fn plane(s: &Surface) -> Option<&occt_geom::Plane> {
        match s {
            Surface::Plane(p) => Some(p),
            _ => None,
        }
    }
    let plane = match &**surf.surface() {
        Surface::RectangularTrimmed(t) => plane(t.basis_surface()),
        Surface::Offset(o) => plane(o.basis_surface()),
        s => plane(s),
    };
    let Some(plane) = plane else { return Ok(None) };
    let pos = plane.position();
    let Some(proj_on_plane) = occt_extrema::geom_proj_lib::project_on_plane(c3d, pos, pos.direction(), true)? else { return Ok(None) };
    let c = CurveAdaptor::Geom(GeomAdaptorCurve::new(&proj_on_plane)?);
    let proj = ProjectedCurve::with_default_tolerance(&SurfaceAdaptor::Geom(surf.adaptor3d().clone()), &c)?;
    let result = proj.make_curve()?;
    Ok(Some(match &*result {
        Curve2d::Trimmed(t) => t.basis_curve().clone(),
        _ => result.clone(),
    }))
}

/// checkPoints2d: without points that fall together; `preci` becomes a little less than the smallest distance.
fn check_points2d(p2d: &[Pnt2d], params: &[f64], preci: &mut f64) -> (Vec<Pnt2d>, Vec<f64>) {
    let last = p2d.len() - 1;
    let mut keep = vec![true; p2d.len()];
    let mut dropped = 0;
    let mut last_valid = 0;
    let mut dist_min2 = precision::REAL_LAST;
    let mut prev = p2d[0];
    for i in 1..=last {
        let cur_dist2 = prev.square_distance(&p2d[i]);
        if cur_dist2 < gp::resolution() {
            dropped += 1;
            keep[if i == last { last_valid } else { i }] = false;
        } else {
            if cur_dist2 < dist_min2 {
                dist_min2 = cur_dist2;
            }
            last_valid = i;
            prev = p2d[i];
        }
    }
    if dist_min2 < precision::REAL_LAST {
        *preci = 0.9 * dist_min2.sqrt();
    }
    let mut p2d = p2d.to_vec();
    if dropped == 0 {
        return (p2d, params.to_vec());
    }
    if p2d.len() - dropped < 2 {
        // All fell together: the ends stay, a little apart.
        keep[0] = true;
        keep[last] = true;
        p2d[last] = Pnt2d::new(p2d[last].x() + *preci, p2d[last].y() + *preci);
    }
    let kept = |i: &usize| keep[*i];
    ((0..=last).filter(kept).map(|i| p2d[i]).collect(), (0..=last).filter(kept).map(|i| params[i]).collect())
}
