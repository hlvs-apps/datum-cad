// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ProjLib_CompProjectedCurve / ProjLib_HCompProjectedCurve (ModelingData/TKGeomBase/ProjLib/
//! ProjLib_CompProjectedCurve.cxx), also as a 2D curve adaptor for Approx_CurveOnSurface.

use std::sync::Arc;

use occt_approx2::approx_curve_on_surface::ApproxCurveOnSurface;
use occt_approx2::geomlib::tools::fuse_intervals;
use occt_brepadaptor::{Curve2dAdaptor, CurveAdaptor, CurveOnSurface, Error as AdaptorError, OtherCurve2d, Result as AdaptorResult, SurfaceAdaptor};
use occt_extrema2::curve::AdCurve;
use occt_extrema2::ext_cc::ExtCC;
use occt_extrema2::ext_cs::ExtCS;
use occt_extrema2::ext_ps::ExtPS;
use occt_extrema2::gen_ext_ps::{ExtAlgo, ExtFlag};
use occt_geom::geom2d::{Curve2d, HCurve2d, Line2d, TrimmedCurve2d};
use occt_geom::{
    Curve, Curve2dD1, Curve2dD2, CurveD1, Geom2dAdaptorCurve, CurveD2, HCurve, Shape, SurfD2, SurfD3, SurfaceType,
};
use occt_gp::{elclib, precision, Ax2d, Dir2d, Lin, Mat2d, Pnt, Pnt2d, Vec2d, Vec3, XY};

use crate::app_cont::{cmax, cmin};
use crate::prj_resolve::PrjResolve;
use crate::{Error, Result};

const FUNC_TOL: f64 = 1.0e-10;

/// The parameter on the basis curve of a surface of revolution of a point on its axis (Extrema_ExtPC, else
/// ElCLib::Parameter on the axis).
pub(crate) fn singular_parameter(s: &SurfaceAdaptor, p: &Pnt, l: &Lin, tol: f64) -> Result<f64> {
    let basis = s.basis_curve()?;
    let ad = AdCurve::new(basis)?;
    let ext = occt_extrema::ext_pc::ExtPC::new(p, &ad, tol)?;
    if ext.is_done() {
        let mut min_dist = f64::MAX;
        let mut v_sing = 0.0;
        for idx in 1..=ext.nb_ext()? {
            if ext.is_min(idx)? && ext.square_distance(idx)? < min_dist {
                min_dist = ext.square_distance(idx)?;
                v_sing = ext.point(idx)?.parameter();
            }
        }
        Ok(v_sing)
    } else {
        Ok(elclib::line_parameter(l.position(), p))
    }
}

/// projectionDerivative (ProjLib_CompProjectedCurve.cxx:148)
fn projection_derivative(
    curve_d1: &Vec3,
    su: &Vec3,
    sv: &Vec3,
    suu: &Vec3,
    svv: &Vec3,
    suv: &Vec3,
    offset: &Vec3,
) -> Option<(f64, Vec2d)> {
    let normal = su.crossed(sv);
    let auu = offset.dot(suu);
    let avv = offset.dot(svv);
    let auv = offset.dot(suv);
    let det = normal.square_magnitude()
        + su.square_magnitude() * avv
        + sv.square_magnitude() * auu
        - 2.0 * su.dot(sv) * auv
        + auu * avv
        - auv * auv;
    if det.abs() < precision::REAL_SMALL {
        return None;
    }
    let curve_u = curve_d1.dot(su);
    let curve_v = curve_d1.dot(sv);
    let adu = curve_d1.crossed(sv).dot(&normal) + avv * curve_u - auv * curve_v;
    let adv = su.crossed(curve_d1).dot(&normal) + auu * curve_v - auv * curve_u;
    Some((det, Vec2d::new(adu / det, adv / det)))
}

/// projectionSecondDerivative (ProjLib_CompProjectedCurve.cxx:180)
fn projection_second_derivative(surf: &SurfD3, curv: &CurveD2) -> Option<(Vec2d, Vec2d)> {
    let offset = Vec3::from_points(&curv.p, &surf.p);
    let (det, d1) = projection_derivative(&curv.d1, &surf.d1u, &surf.d1v, &surf.d2u, &surf.d2v, &surf.d2uv, &offset)?;

    let adu = XY::new(surf.d1u.dot(&surf.d1u) + offset.dot(&surf.d2u), surf.d1u.dot(&surf.d1v) + offset.dot(&surf.d2uv));
    let adv = XY::new(surf.d1v.dot(&surf.d1u) + offset.dot(&surf.d2uv), surf.d1v.dot(&surf.d1v) + offset.dot(&surf.d2v));
    let inv = Mat2d::from_cols(
        XY::new(adv.y() / det, -adu.y() / det),
        XY::new(-adv.x() / det, adu.x() / det),
    );

    let curve_term = Vec2d::new((-curv.d2).dot(&surf.d1u), (-curv.d2).dot(&surf.d1v));
    let mixed_u = Vec2d::new((-curv.d1).dot(&surf.d2u), (-curv.d1).dot(&surf.d2uv));
    let mixed_v = Vec2d::new((-curv.d1).dot(&surf.d2uv), (-curv.d1).dot(&surf.d2v));
    let mixed_term = Vec2d::new(mixed_u.dot(&d1), mixed_v.dot(&d1)) * 2.0;

    let auuv = (surf.d1u * 2.0).dot(&surf.d2uv) + surf.d1v.dot(&surf.d2u) + offset.dot(&surf.d3uuv);
    let auvv = surf.d2v.dot(&surf.d1u) + (surf.d1v * 2.0).dot(&surf.d2uv) + offset.dot(&surf.d3uvv);
    let row_uu = Vec2d::new((surf.d1u * 3.0).dot(&surf.d2u) + offset.dot(&surf.d3u), auuv);
    let row_uv = Vec2d::new(auuv, auvv);
    let row_vv = Vec2d::new(auvv, (surf.d1v * 3.0).dot(&surf.d2v) + offset.dot(&surf.d3v));
    let surf_term = Vec2d::new(
        d1.dot(&Vec2d::new(row_uu.dot(&d1), row_uv.dot(&d1))),
        d1.dot(&Vec2d::new(row_uv.dot(&d1), row_vv.dot(&d1))),
    );
    let sum = curve_term + mixed_term + surf_term;
    let r1 = Vec2d::from_xy(inv.row(1).ok()?);
    let r2 = Vec2d::from_xy(inv.row(2).ok()?);
    let d2 = -Vec2d::new(r1.dot(&sum), r2.dot(&sum));
    Some((d1, d2))
}

fn eval_d1(t: f64, u: f64, v: f64, curve: &CurveAdaptor, surface: &SurfaceAdaptor) -> Result<Vec2d> {
    let sd: SurfD2 = surface.d2(u, v)?;
    let cd: CurveD1 = curve.d1(t)?;
    let offset = Vec3::from_points(&cd.p, &sd.p);
    let (_, d1) = projection_derivative(&cd.d1, &sd.d1u, &sd.d1v, &sd.d2u, &sd.d2v, &sd.d2uv, &offset)
        .ok_or(Error::Construction("ProjLib_CompProjectedCurve: degenerate projection derivative"))?;
    Ok(d1)
}

fn eval_d2(t: f64, u: f64, v: f64, curve: &CurveAdaptor, surface: &SurfaceAdaptor) -> Result<(Vec2d, Vec2d)> {
    let sd = surface.d3(u, v)?;
    let cd = curve.d2(t)?;
    projection_second_derivative(&sd, &cd)
        .ok_or(Error::Construction("ProjLib_CompProjectedCurve: degenerate projection second derivative"))
}

fn eval_d2_curv_on_surf(t: f64, u: f64, v: f64, curve: &CurveAdaptor, surface: &SurfaceAdaptor) -> Result<(Vec3, Vec3)> {
    let sd = surface.d3(u, v)?;
    let cd = curve.d2(t)?;
    let (v12d, v22d) = projection_second_derivative(&sd, &cd)
        .ok_or(Error::Construction("ProjLib_CompProjectedCurve: degenerate projection second derivative"))?;
    let v1 = sd.d1u * v12d.x() + sd.d1v * v12d.y();
    let v2 = (sd.d2u * v12d.x()) * v12d.x()
        + sd.d1u * v22d.x()
        + ((sd.d2uv * 2.0) * v12d.x()) * v12d.y()
        + (sd.d2v * v12d.y()) * v12d.y()
        + sd.d1v * v22d.y();
    Ok((v1, v2))
}

fn exact_bound(
    sol: &mut Pnt,
    not_sol: f64,
    tol: f64,
    tol_u: f64,
    tol_v: f64,
    curve: &CurveAdaptor,
    surface: &SurfaceAdaptor,
) -> Result<bool> {
    let (u0, v0) = (sol.y(), sol.z());
    let (first_u, last_u) = (surface.first_u_parameter(), surface.last_u_parameter());
    let (first_v, last_v) = (surface.first_v_parameter(), surface.last_v_parameter());
    let d2d = eval_d1(sol.x(), u0, v0, curve, surface)?;
    let (ru1, ru2, rv1, rv2) = if d2d.x().abs() < precision::REAL_SMALL {
        (precision::infinite(), precision::infinite(), v0 - first_v, last_v - v0)
    } else if d2d.y().abs() < precision::REAL_SMALL {
        (u0 - first_u, last_u - u0, precision::infinite(), precision::infinite())
    } else {
        let p0 = Pnt2d::new(u0, v0);
        (
            p0.distance(&Pnt2d::new(first_u, v0 + (first_u - u0) * d2d.y() / d2d.x())),
            p0.distance(&Pnt2d::new(last_u, v0 + (last_u - u0) * d2d.y() / d2d.x())),
            p0.distance(&Pnt2d::new(u0 + (first_v - v0) * d2d.x() / d2d.y(), first_v)),
            p0.distance(&Pnt2d::new(u0 + (last_v - v0) * d2d.x() / d2d.y(), last_v)),
        )
    };
    let mut seq = [
        (first_u, ru1, 2i32),
        (last_u, ru2, 2i32),
        (first_v, rv1, 3i32),
        (last_v, rv2, 3i32),
    ];
    for i in 0..3 {
        for j in 0..(3 - i) {
            if seq[j].1 < seq[j + 1].1 {
                seq.swap(j, j + 1);
            }
        }
    }
    let t = sol.x();
    let t1 = cmin(sol.x(), not_sol);
    let t2 = cmax(sol.x(), not_sol);
    let mut list = seq.to_vec();
    while let Some((val, _, fix)) = list.pop() {
        occt_parallel::tick();
        let mut prj = PrjResolve::new(curve, surface, fix)?;
        if fix == 2 {
            prj.perform(t, val, v0, Pnt2d::new(tol, tol_v), Pnt2d::new(t1, first_v), Pnt2d::new(t2, last_v), FUNC_TOL, false)?;
            if !prj.is_done() {
                continue;
            }
            let p_on_s = prj.solution()?;
            *sol = Pnt::new(p_on_s.x(), val, p_on_s.y());
            return Ok(true);
        } else {
            prj.perform(t, u0, val, Pnt2d::new(tol, tol_u), Pnt2d::new(t1, first_u), Pnt2d::new(t2, last_u), FUNC_TOL, false)?;
            if !prj.is_done() {
                continue;
            }
            let p_on_s = prj.solution()?;
            *sol = Pnt::new(p_on_s.x(), p_on_s.y(), val);
            return Ok(true);
        }
    }
    Ok(false)
}

/// DichExactBound: halves the way from `sol` to a parameter without a place on the surface, until it is shorter than `tol`.
/// Where the numbers lie further apart than `tol` it ends when nothing lies between the two; OCCT does not end there.
fn dich_exact_bound(
    sol: &mut Pnt,
    not_sol: f64,
    tol: f64,
    tol_u: f64,
    tol_v: f64,
    curve: &CurveAdaptor,
    surface: &SurfaceAdaptor,
) -> Result<()> {
    let (mut u0, mut v0) = (sol.y(), sol.z());
    let mut prj = PrjResolve::new(curve, surface, 1)?;
    let inf = Pnt2d::new(surface.first_u_parameter(), surface.first_v_parameter());
    let sup = Pnt2d::new(surface.last_u_parameter(), surface.last_v_parameter());
    let tol2d = Pnt2d::new(tol_u, tol_v);
    let mut a_not_sol = not_sol;
    let mut way = (sol.x() - a_not_sol).abs();
    while way > tol {
        occt_parallel::tick();
        let t = (sol.x() + a_not_sol) / 2.0;
        prj.perform(t, u0, v0, tol2d, inf, sup, FUNC_TOL, true)?;
        if prj.is_done() {
            let p = prj.solution()?;
            *sol = Pnt::new(t, p.x(), p.y());
            u0 = sol.y();
            v0 = sol.z();
        } else {
            a_not_sol = t;
        }
        let before = std::mem::replace(&mut way, (sol.x() - a_not_sol).abs());
        if way >= before {
            break;
        }
    }
    Ok(())
}

/// How far a place on the surface may lie from the curve.
#[derive(Clone, Copy, Debug)]
struct Reach {
    /// MaxDist, the largest distance. Not above 0 when there is none.
    max_dist: f64,
    /// The curve lies on the surface within this distance. 0 when that is not known.
    on_surface: f64,
}

/// The box of a surface that is cut out of a periodic one, a hundredth wider over its cut borders. None without such borders
/// or when the curve is not known to lie on the surface.
fn widened(s: &SurfaceAdaptor, reach: Reach) -> Result<Option<(Pnt2d, Pnt2d)>> {
    let cut = [s.is_u_periodic()? && !has_seam(s, false)?, s.is_v_periodic()? && !has_seam(s, true)?];
    if reach.on_surface <= 0. || cut == [false; 2] {
        return Ok(None);
    }
    let low = Pnt2d::new(s.first_u_parameter(), s.first_v_parameter());
    let upp = Pnt2d::new(s.last_u_parameter(), s.last_v_parameter());
    let du = if cut[0] { 0.01 * (upp.x() - low.x()) } else { 0. };
    let dv = if cut[1] { 0.01 * (upp.y() - low.y()) } else { 0. };
    Ok(Some((Pnt2d::new(low.x() - du, low.y() - dv), Pnt2d::new(upp.x() + du, upp.y() + dv))))
}

/// ProjLib_PrjResolve::Perform from (u0, v0) over the whole surface. A curve that runs along the border of a surface cut out
/// of a periodic one can lie a little beyond it: when that is less than its distance from the surface may be, the place on
/// the border is taken. OCCT does so only within TolU and TolV, which do not grow with the tolerance on a surface of
/// revolution, and then breaks the curve into pieces or never ends.
fn project(prj: &mut PrjResolve<'_>, s: &SurfaceAdaptor, t: f64, start: Pnt2d, a_tol: Pnt2d, reach: Reach, strict_inside: bool) -> Result<Option<Pnt2d>> {
    let low = Pnt2d::new(s.first_u_parameter(), s.first_v_parameter());
    let upp = Pnt2d::new(s.last_u_parameter(), s.last_v_parameter());
    prj.perform(t, start.x(), start.y(), a_tol, low, upp, FUNC_TOL, strict_inside)?;
    if prj.is_done() {
        return Ok(Some(prj.solution()?));
    }
    let Some((wide_low, wide_upp)) = widened(s, reach)? else { return Ok(None) };
    prj.perform(t, start.x(), start.y(), a_tol, wide_low, wide_upp, FUNC_TOL, strict_inside)?;
    if !prj.is_done() {
        return Ok(None);
    }
    let beyond = prj.solution()?;
    let place = Pnt2d::new(cmin(cmax(beyond.x(), low.x()), upp.x()), cmin(cmax(beyond.y(), low.y()), upp.y()));
    let off = s.d0(beyond.x(), beyond.y())?.distance(&s.d0(place.x(), place.y())?);
    Ok((off <= reach.on_surface).then_some(place))
}

fn initial_point(
    point: &Pnt,
    t: f64,
    c: &CurveAdaptor,
    s: &SurfaceAdaptor,
    tol_u: f64,
    tol_v: f64,
    reach: Reach,
) -> Result<Option<(f64, f64)>> {
    let mut prj = PrjResolve::new(c, s, 1)?;
    let inf = Pnt2d::new(s.first_u_parameter(), s.first_v_parameter());
    let sup = Pnt2d::new(s.last_u_parameter(), s.last_v_parameter());
    let ext = ExtPS::with_bounds(point, s, inf.x(), sup.x(), inf.y(), sup.y(), tol_u, tol_v, ExtFlag::Min, ExtAlgo::Grad)?;
    let max_d2 = if reach.max_dist > 0.0 { reach.max_dist * reach.max_dist } else { -1.0 };
    let mut argmin = 0i32;
    let mut min_d2 = 0.0;
    if ext.is_done() && ext.nb_ext()? > 0 {
        for i in 1..=ext.nb_ext()? {
            let d2 = ext.square_distance(i)?;
            if max_d2 > 0.0 && max_d2 < d2 {
                continue;
            }
            let (pu, pv) = ext.point(i)?.parameter();
            let found = project(&mut prj, s, t, Pnt2d::new(pu, pv), Pnt2d::new(tol_u, tol_v), reach, true)?;
            if found.is_some() && (argmin == 0 || d2 < min_d2) {
                argmin = i;
                min_d2 = d2;
            }
        }
    }
    if argmin != 0 {
        return Ok(Some(ext.point(argmin)?.parameter()));
    }
    // The nearest place can lie a little beyond a cut border, where the extrema above end.
    let Some((low, upp)) = widened(s, reach)? else { return Ok(None) };
    let ext = ExtPS::with_bounds(point, s, low.x(), upp.x(), low.y(), upp.y(), tol_u, tol_v, ExtFlag::Min, ExtAlgo::Grad)?;
    let mut nearest: Option<(f64, Pnt2d)> = None;
    if ext.is_done() {
        for i in 1..=ext.nb_ext()? {
            let d2 = ext.square_distance(i)?;
            if (max_d2 > 0.0 && max_d2 < d2) || nearest.is_some_and(|n| n.0 <= d2) {
                continue;
            }
            let (pu, pv) = ext.point(i)?.parameter();
            if let Some(place) = project(&mut prj, s, t, Pnt2d::new(pu, pv), Pnt2d::new(tol_u, tol_v), reach, true)? {
                nearest = Some((d2, place));
            }
        }
    }
    Ok(nearest.map(|(_, place)| place.coord()))
}

/// SplitDS: what the search for the crossings with a seam needs.
struct SplitSearch<'a> {
    curve: &'a CurveAdaptor,
    ad: AdCurve,
    ext_ps: ExtPS,
    /// How far from the seam a curve still lies on it, or 0 when that is not asked for.
    tolerance: f64,
    splits: Vec<f64>,
}

/// Whether the surface meets itself in a seam in u, or in v. OCCT asks only whether it is periodic. When it is cut to less
/// than its period, OCCT looks for crossings with its border, and a curve that ends at or runs near the border loses all
/// but its first part.
fn has_seam(s: &SurfaceAdaptor, in_v: bool) -> Result<bool> {
    let (periodic, range) = if in_v {
        (s.is_v_periodic()?, s.last_v_parameter() - s.first_v_parameter())
    } else {
        (s.is_u_periodic()?, s.last_u_parameter() - s.first_u_parameter())
    };
    Ok(periodic && range > if in_v { s.v_period()? } else { s.u_period()? } - precision::p_confusion())
}

/// The largest number of crossings with one seam. FindSplitPoint takes them to be at least a hundredth of the curve apart.
/// A curve that runs along the seam and weaves about it has them everywhere, and OCCT's search does not end in any useful
/// time.
const MAX_SPLITS: usize = 100;

/// BuildCurveSplits: the parameters at which the curve crosses the seam of the surface in u, or in v. A curve that begins or
/// ends on the seam crosses it there only by its inaccuracy. OCCT then splits it beside its end.
fn build_curve_splits(curve: &CurveAdaptor, s: &SurfaceAdaptor, tol_u: f64, tol_v: f64, reach: Reach, in_v: bool) -> Result<Vec<f64>> {
    let mut ext_ps = ExtPS::empty(s);
    ext_ps.initialize(s, s.first_u_parameter(), s.last_u_parameter(), s.first_v_parameter(), s.last_v_parameter(), tol_u, tol_v)?;
    ext_ps.set_flag(ExtFlag::Min);
    let tolerance = if reach.on_surface <= 0. { 0. } else if in_v { tol_v } else { tol_u };
    let mut search = SplitSearch { curve, ad: AdCurve::new(curve.clone())?, ext_ps, tolerance, splits: vec![] };
    search.split_on_direction(s, in_v)?;
    if search.splits.len() > MAX_SPLITS {
        search.splits.clear();
    }
    Ok(search.splits)
}

impl SplitSearch<'_> {
    /// The parameter, in u or in v, of the nearest place that the last projection has found.
    fn nearest(&self, in_v: bool) -> Result<f64> {
        let (mut min_idx, mut min_sq_dist) = (-1, f64::MAX);
        for i in 1..=self.ext_ps.nb_ext()? {
            let d = self.ext_ps.square_distance(i)?;
            if d < min_sq_dist {
                min_sq_dist = d;
                min_idx = i;
            }
        }
        let (u, v) = self.ext_ps.point(min_idx)?.parameter();
        Ok(if in_v { v } else { u })
    }

    /// Whether a crossing beside an end of the curve is none: the curve lies on the seam from its end up to there, and
    /// crosses it only by its inaccuracy.
    fn stays_on_seam(&mut self, end: f64, crossing: f64, in_v: bool, bounds: (f64, f64)) -> Result<bool> {
        const SAMPLES: i32 = 4;
        if self.tolerance <= 0. || (crossing - end).abs() > 0.01 * (self.curve.last_parameter() - self.curve.first_parameter()) {
            return Ok(false);
        }
        for i in 0..SAMPLES {
            let p = self.curve.value(end + (crossing - end) * f64::from(i) / f64::from(SAMPLES))?;
            self.ext_ps.perform(&p)?;
            if !self.ext_ps.is_done() || self.ext_ps.nb_ext()? == 0 {
                return Ok(false);
            }
            let x = self.nearest(in_v)?;
            if (x - bounds.0).abs().min((x - bounds.1).abs()) > self.tolerance {
                return Ok(false);
            }
        }
        Ok(true)
    }

    /// SplitOnDirection: with the seam as a curve in space. `in_v`: the surface is periodic in v.
    fn split_on_direction(&mut self, s: &SurfaceAdaptor, in_v: bool) -> Result<()> {
        let (u0, u1) = (s.first_u_parameter(), s.last_u_parameter());
        let (v0, v1) = (s.first_v_parameter(), s.last_v_parameter());
        let (dir, bounds, last_2d) = if in_v { (Dir2d::new(1., 0.)?, (v0, v1), u1 - u0) } else { (Dir2d::new(0., 1.)?, (u0, u1), v1 - v0) };
        let line: HCurve2d = Arc::new(Curve2d::Line(Line2d::new(Ax2d::new(Pnt2d::new(u0, v0), dir))));
        let c2d = Geom2dAdaptorCurve::with_bounds(&line, 0., last_2d)?;
        let seam = AdCurve::new(CurveOnSurface::new(c2d.into(), s.clone())?.into())?;
        let (first, last) = (self.curve.first_parameter(), self.curve.last_parameter());
        self.find_split_point(&seam, last_2d, in_v, bounds, first, last)
    }

    /// FindSplitPoint: the crossing nearest to the seam, then those on its two sides. More than [`MAX_SPLITS`] end the
    /// search.
    fn find_split_point(&mut self, seam: &AdCurve, last_2d: f64, in_v: bool, bounds: (f64, f64), min_param: f64, max_param: f64) -> Result<()> {
        if self.splits.len() > MAX_SPLITS {
            return Ok(());
        }
        let found = {
            let mut ext_cc = ExtCC::initialized(seam, &self.ad, 0., last_2d, min_param, max_param, 1.0e-10, 1.0e-10);
            ext_cc.set_single_solution_flag(true);
            ext_cc.perform()?;
            if !ext_cc.is_done() || ext_cc.is_parallel()? {
                return Ok(());
            }
            (1..=ext_cc.nb_ext()?).map(|i| Ok(ext_cc.points(i)?.1)).collect::<Result<Vec<_>>>()?
        };
        for on_curve in found {
            self.ext_ps.perform(&on_curve.value())?;
            if !self.ext_ps.is_done() {
                return Ok(());
            }
            // The nearest point on the surface has to lie on the seam.
            let proj_param = self.nearest(in_v)?;
            let near = |b: f64| (proj_param - b).abs() < precision::p_confusion();
            if near(bounds.0) || near(bounds.1) {
                let param = on_curve.parameter();
                let (first, last) = (self.curve.first_parameter(), self.curve.last_parameter());
                if param > first + precision::p_confusion()
                    && param < last - precision::p_confusion()
                    && !self.stays_on_seam(first, param, in_v, bounds)?
                    && !self.stays_on_seam(last, param, in_v, bounds)?
                {
                    self.splits.push(param);
                }
                let delta = (max_param - min_param + last - first) * 0.01;
                if param - delta > min_param + precision::p_confusion() {
                    self.find_split_point(seam, last_2d, in_v, bounds, min_param, param - delta)?;
                }
                if param + delta < max_param - precision::p_confusion() {
                    self.find_split_point(seam, last_2d, in_v, bounds, param + delta, max_param)?;
                }
            }
        }
        Ok(())
    }
}

/// The largest number of parts that begin at or before one that was there already. With a tolerance larger than the parts
/// the bounds of a part are found behind it, and OCCT finds the same parts for ever.
const MAX_REPEATS: usize = 100;

/// The parameter a step further, at least the next number. Far from 0 a step can be smaller than the distance between two
/// numbers; OCCT then stays where it is and does not end.
fn further(t: f64, step: f64) -> f64 {
    cmax(t + step, t.next_up())
}

/// ProjLib_CompProjectedCurve.
#[derive(Clone, Debug)]
pub struct CompProjectedCurve {
    surface: SurfaceAdaptor,
    curve: CurveAdaptor,
    nb_curves: i32,
    sequence: Vec<Vec<Pnt>>,
    u_iso: Vec<bool>,
    v_iso: Vec<bool>,
    sngl_pnts: Vec<bool>,
    max_distance: Vec<f64>,
    tol3d: f64,
    continuity: Shape,
    max_degree: i32,
    max_seg: i32,
    proj2d: bool,
    proj3d: bool,
    reach: Reach,
    tol_u: f64,
    tol_v: f64,
    result_is_point: Vec<bool>,
    result_2d_u_err: Vec<f64>,
    result_2d_v_err: Vec<f64>,
    result_3d_err: Vec<f64>,
    result_3d_point: Vec<Pnt>,
    result_2d_point: Vec<Pnt2d>,
    result_3d_curve: Vec<Option<HCurve>>,
    result_2d_curve: Vec<Option<HCurve2d>>,
}

impl CompProjectedCurve {
    /// ProjLib_CompProjectedCurve(S, C, TolU, TolV)
    pub fn with_tols(s: &SurfaceAdaptor, c: &CurveAdaptor, tol_u: f64, tol_v: f64) -> Result<Self> {
        Self::new(s, c, tol_u, tol_v, -1.0)
    }

    /// ProjLib_CompProjectedCurve(S, C, TolU, TolV, MaxDist)
    pub fn new(s: &SurfaceAdaptor, c: &CurveAdaptor, tol_u: f64, tol_v: f64, max_dist: f64) -> Result<Self> {
        Self::with_reach(s, c, tol_u, tol_v, Reach { max_dist, on_surface: 0. })
    }

    /// The same for a curve that is known to lie on the surface within `tolerance`, as those of ProjLib_ProjectedCurve. What
    /// OCCT does with curves along seams and borders is repaired for them.
    pub fn of_curve_on_surface(s: &SurfaceAdaptor, c: &CurveAdaptor, tol_u: f64, tol_v: f64, max_dist: f64, tolerance: f64) -> Result<Self> {
        Self::with_reach(s, c, tol_u, tol_v, Reach { max_dist, on_surface: tolerance })
    }

    fn with_reach(s: &SurfaceAdaptor, c: &CurveAdaptor, tol_u: f64, tol_v: f64, reach: Reach) -> Result<Self> {
        let mut p = Self {
            surface: s.clone(),
            curve: c.clone(),
            nb_curves: 0,
            sequence: Vec::new(),
            u_iso: Vec::new(),
            v_iso: Vec::new(),
            sngl_pnts: Vec::new(),
            max_distance: Vec::new(),
            tol3d: 1.0e-6,
            continuity: Shape::C2,
            max_degree: 14,
            max_seg: 16,
            proj2d: true,
            proj3d: false,
            reach,
            tol_u,
            tol_v,
            result_is_point: Vec::new(),
            result_2d_u_err: Vec::new(),
            result_2d_v_err: Vec::new(),
            result_3d_err: Vec::new(),
            result_3d_point: Vec::new(),
            result_2d_point: Vec::new(),
            result_3d_curve: Vec::new(),
            result_2d_curve: Vec::new(),
        };
        p.init()?;
        Ok(p)
    }

    /// ProjLib_CompProjectedCurve(Tol3d, S, C, MaxDist = -1)
    pub fn with_tol3d(tol3d: f64, s: &SurfaceAdaptor, c: &CurveAdaptor, max_dist: f64) -> Result<Self> {
        let tol_u = cmax(precision::p_confusion(), s.u_resolution(tol3d)?);
        let tol_v = cmax(precision::p_confusion(), s.v_resolution(tol3d)?);
        let mut p = Self::new(s, c, tol_u, tol_v, max_dist)?;
        p.tol3d = tol3d;
        Ok(p)
    }

    pub fn set_tol3d(&mut self, tol3d: f64) {
        self.tol3d = tol3d;
    }
    pub fn set_continuity(&mut self, c: Shape) {
        self.continuity = c;
    }
    pub fn set_max_degree(&mut self, d: i32) {
        if d >= 1 {
            self.max_degree = d;
        }
    }
    pub fn set_max_seg(&mut self, n: i32) {
        if n >= 1 {
            self.max_seg = n;
        }
    }
    pub fn set_proj2d(&mut self, b: bool) {
        self.proj2d = b;
    }
    pub fn set_proj3d(&mut self, b: bool) {
        self.proj3d = b;
    }
    pub fn load_surface(&mut self, s: &SurfaceAdaptor) {
        self.surface = s.clone();
    }
    pub fn load_curve(&mut self, c: &CurveAdaptor) {
        self.curve = c.clone();
    }
    pub fn get_surface(&self) -> &SurfaceAdaptor {
        &self.surface
    }
    pub fn get_curve(&self) -> &CurveAdaptor {
        &self.curve
    }
    pub fn get_tolerance(&self) -> (f64, f64) {
        (self.tol_u, self.tol_v)
    }
    pub fn nb_curves(&self) -> i32 {
        self.nb_curves
    }
    pub fn first_parameter(&self) -> f64 {
        self.curve.first_parameter()
    }
    pub fn last_parameter(&self) -> f64 {
        self.curve.last_parameter()
    }

    pub fn bounds(&self, index: i32) -> Result<(f64, f64)> {
        if index < 1 || index > self.nb_curves {
            return Err(Error::NoSuchObject("ProjLib_CompProjectedCurve::Bounds"));
        }
        let s = &self.sequence[(index - 1) as usize];
        Ok((s[0].x(), s[s.len() - 1].x()))
    }

    pub fn is_single_pnt(&self, index: i32) -> Result<(bool, Pnt2d)> {
        if index < 1 || index > self.nb_curves {
            return Err(Error::NoSuchObject("ProjLib_CompProjectedCurve::IsSinglePnt"));
        }
        let p = &self.sequence[(index - 1) as usize][0];
        Ok((self.sngl_pnts[(index - 1) as usize], Pnt2d::new(p.y(), p.z())))
    }

    pub fn is_u_iso(&self, index: i32) -> Result<(bool, f64)> {
        if index < 1 || index > self.nb_curves {
            return Err(Error::NoSuchObject("ProjLib_CompProjectedCurve::IsUIso"));
        }
        Ok((self.u_iso[(index - 1) as usize], self.sequence[(index - 1) as usize][0].y()))
    }

    pub fn is_v_iso(&self, index: i32) -> Result<(bool, f64)> {
        if index < 1 || index > self.nb_curves {
            return Err(Error::NoSuchObject("ProjLib_CompProjectedCurve::IsVIso"));
        }
        Ok((self.v_iso[(index - 1) as usize], self.sequence[(index - 1) as usize][0].z()))
    }

    pub fn max_distance(&self, index: i32) -> Result<f64> {
        if index < 1 || index > self.nb_curves {
            return Err(Error::NoSuchObject("ProjLib_CompProjectedCurve::MaxDistance"));
        }
        Ok(self.max_distance[(index - 1) as usize])
    }

    pub fn result_is_point(&self, index: i32) -> bool {
        self.result_is_point[(index - 1) as usize]
    }
    pub fn get_result_2d_u_approx_error(&self, index: i32) -> f64 {
        self.result_2d_u_err[(index - 1) as usize]
    }
    pub fn get_result_2d_v_approx_error(&self, index: i32) -> f64 {
        self.result_2d_v_err[(index - 1) as usize]
    }
    pub fn get_result_3d_approx_error(&self, index: i32) -> f64 {
        self.result_3d_err[(index - 1) as usize]
    }
    pub fn get_result_2d_c(&self, index: i32) -> Option<&HCurve2d> {
        self.result_2d_curve[(index - 1) as usize].as_ref()
    }
    pub fn get_result_3d_c(&self, index: i32) -> Option<&HCurve> {
        self.result_3d_curve[(index - 1) as usize].as_ref()
    }
    pub fn get_result_2d_p(&self, index: i32) -> Result<Pnt2d> {
        if !self.result_is_point[(index - 1) as usize] {
            return Err(Error::Failure("ProjLib_CompProjectedCurve: result is not a point 2d"));
        }
        Ok(self.result_2d_point[(index - 1) as usize])
    }
    pub fn get_result_3d_p(&self, index: i32) -> Result<Pnt> {
        if !self.result_is_point[(index - 1) as usize] {
            return Err(Error::Failure("ProjLib_CompProjectedCurve: result is not a point 3d"));
        }
        Ok(self.result_3d_point[(index - 1) as usize])
    }

    pub fn get_sequence(&self) -> &[Vec<Pnt>] {
        &self.sequence
    }

    fn update_triple_by_trap_criteria(&self, pt: &mut Pnt) -> Result<()> {
        let mut possible = false;
        let stype = self.surface.get_type()?;
        if stype == SurfaceType::SurfaceOfRevolution {
            let vres = self.surface.v_resolution(precision::confusion())?;
            let max_tol = cmax(precision::p_confusion(), vres);
            if (pt.z() - self.surface.first_v_parameter()).abs() < max_tol
                || (pt.z() - self.surface.last_v_parameter()).abs() < max_tol
            {
                possible = true;
            }
        }
        if stype == SurfaceType::Sphere
            && ((pt.z() - self.surface.first_v_parameter()).abs() < precision::p_confusion()
                || (pt.z() - self.surface.last_v_parameter()).abs() < precision::p_confusion()
                || (pt.y() - self.surface.first_u_parameter()).abs() < precision::p_confusion()
                || (pt.y() - self.surface.last_u_parameter()).abs() < precision::p_confusion())
        {
            possible = true;
        }
        if !possible {
            return Ok(());
        }
        let cp = self.curve.value(pt.x())?;
        if let Some((mut u, mut v)) = initial_point(
            &cp,
            pt.x(),
            &self.curve,
            &self.surface,
            precision::p_confusion(),
            precision::p_confusion(),
            self.reach,
        )? {
            // The same place on the other side of a seam is no other place. OCCT asks for PConfusion only, and a curve along a
            // seam hops between its two sides.
            let same = |tol: f64| if self.reach.on_surface > 0. { cmax(precision::p_confusion(), tol) } else { precision::p_confusion() };
            if self.surface.is_u_periodic()? && ((u - pt.y()).abs() - self.surface.u_period()?).abs() < same(self.tol_u) {
                u = pt.y();
            }
            if self.surface.is_v_periodic()? && ((v - pt.z()).abs() - self.surface.v_period()?).abs() < same(self.tol_v) {
                v = pt.z();
            }
            pt.set_y(u);
            pt.set_z(v);
        }
        Ok(())
    }

    /// Whether the curve is said to lie on the surface, and its ends and its middle do.
    fn lies_on_surface(&self) -> Result<bool> {
        let (first, last) = (self.curve.first_parameter(), self.curve.last_parameter());
        if self.reach.on_surface <= 0. || precision::is_infinite(first) || precision::is_infinite(last) {
            return Ok(false);
        }
        for t in [first, 0.5 * (first + last), last] {
            let p = self.curve.d0(t)?;
            let place = initial_point(&p, t, &self.curve, &self.surface, self.tol_u, self.tol_v, self.reach)?;
            let Some((u, v)) = place else { return Ok(false) };
            if self.surface.d0(u, v)?.distance(&p) > self.reach.on_surface {
                return Ok(false);
            }
        }
        Ok(true)
    }

    /// The way on which the curve leaves the seam at (u, v): above 0 when the parameter grows, below 0 when it falls. OCCT
    /// takes the derivative, whose sign says nothing about a curve that starts along the seam. Then the first of a few places
    /// further on that lies off the seam tells it.
    fn way_from_seam(&self, t: f64, u: f64, v: f64, in_v: bool) -> Result<f64> {
        let (surface, last) = (&self.surface, self.curve.last_parameter());
        let along = |u: f64, v: f64| if in_v { v } else { u };
        let d1 = eval_d1(t, u, v, &self.curve, surface)?;
        let way = along(d1.x(), d1.y());
        let tol = along(self.tol_u, self.tol_v);
        let mut step = 0.01 * (last - self.curve.first_parameter());
        if self.reach.on_surface <= 0. || way.abs() * step > tol {
            return Ok(way);
        }
        let low = along(surface.first_u_parameter(), surface.first_v_parameter());
        let upp = along(surface.last_u_parameter(), surface.last_v_parameter());
        while step > 0. && t + step <= last {
            occt_parallel::tick();
            let p = self.curve.value(t + step)?;
            if let Some((u, v)) = initial_point(&p, t + step, &self.curve, surface, self.tol_u, self.tol_v, self.reach)? {
                let x = along(u, v);
                if x - low > tol && upp - x > tol {
                    return Ok((upp - x) - (x - low));
                }
            }
            step *= 2.;
        }
        Ok(way)
    }

    pub fn init(&mut self) -> Result<()> {
        self.sequence.clear();
        self.nb_curves = 0;
        let a_tol_ext = precision::p_confusion();
        let ad = AdCurve::new(self.curve.clone())?;
        let c_ext = ExtCS::new(&ad, &self.surface, a_tol_ext, a_tol_ext)?;
        // OCCT uses the extrema as start points only when there is a largest distance.
        let mut n_end = 0;
        if c_ext.is_done()
            && c_ext.nb_ext()? > 0
            && self.reach.max_dist > 0.0
            && self.surface.get_type()? != SurfaceType::SurfaceOfExtrusion
        {
            let mut min_val2 = c_ext.square_distance(1)?;
            n_end = c_ext.nb_ext()?;
            for i in 2..=n_end {
                let d2 = c_ext.square_distance(i)?;
                if d2 < min_val2 {
                    min_val2 = d2;
                }
            }
            if min_val2 > self.reach.max_dist * self.reach.max_dist {
                // OCCT gives up here. Of a curve that lies on the surface the extrema can be only those far away.
                if !self.lies_on_surface()? {
                    return Ok(());
                }
                n_end = 0;
            }
        }

        let first_u = self.curve.first_parameter();
        let last_u = self.curve.last_parameter();
        let global_min_step = 1.0e-4;
        let min_step = 0.01 * (last_u - first_u);
        let max_step = 0.1 * (last_u - first_u);
        let search_step = 10.0 * min_step;
        let mut step = search_step;
        // Two steps to the end that differ by less are one. OCCT takes PConfusion, which rounding exceeds far from 0; it then
        // tries the end again and again.
        let same_step = cmax(precision::p_confusion(), 2.0 * (last_u.next_up() - last_u));

        let low = Pnt2d::new(self.surface.first_u_parameter(), self.surface.first_v_parameter());
        let upp = Pnt2d::new(self.surface.last_u_parameter(), self.surface.last_v_parameter());
        let a_tol = Pnt2d::new(self.tol_u, self.tol_v);
        let mut prj = PrjResolve::new(&self.curve, &self.surface, 1)?;

        let mut t = first_u;
        let mut from_last_u = false;
        let mut prev_deb = 0.0;
        let mut same_deb = false;
        let mut triple = Pnt::default();
        let mut prev_triple;
        let is_par = c_ext.is_done() && c_ext.is_parallel()?;
        let mut splits: Vec<f64> = vec![];
        // Whether a point so far lies off the seam in u and in v, and which seams have been searched for crossings.
        let off = |x: f64, lo: f64, hi: f64, tol: f64| (x - lo).abs().min((x - hi).abs()) > cmax(tol, precision::p_confusion());
        let (tol_u, tol_v) = (self.tol_u, self.tol_v);
        let left = |before: [bool; 2], p: &Pnt| {
            [before[0] || off(p.y(), low.x(), upp.x(), tol_u), before[1] || off(p.z(), low.y(), upp.y(), tol_v)]
        };
        let mut off_seam = [false; 2];
        let mut seams_searched = [false; 2];
        let mut split_index = 0;
        let (mut furthest_start, mut repeats) = (f64::NEG_INFINITY, 0);

        while t <= last_u {
            occt_parallel::tick();
            let mut new_part = false;
            if t > first_u && (t - prev_deb).abs() <= precision::p_confusion() {
                same_deb = true;
            }
            while t <= last_u && !new_part && !from_last_u && !same_deb {
                occt_parallel::tick();
                prev_deb = t;
                if t == last_u {
                    from_last_u = true;
                }
                let mut found_init = false;
                let mut u = 0.0;
                let mut v = 0.0;
                let mut c_point = Pnt::default();

                if n_end != 0 && !is_par {
                    for i in 1..=n_end {
                        let (p1, p2) = c_ext.points(i)?;
                        let par_t = p1.parameter();
                        let (par_u, par_v) = p2.parameter();
                        prj.perform(par_t, par_u, par_v, a_tol, low, upp, FUNC_TOL, true)?;
                        if prj.is_done()
                            && par_t > cmax(first_u, t - step + precision::p_confusion())
                            && par_t <= t
                        {
                            t = par_t;
                            u = par_u;
                            v = par_v;
                            c_point = p1.value();
                            found_init = true;
                            break;
                        }
                    }
                }
                if !found_init {
                    c_point = self.curve.d0(t)?;
                    if let Some((iu, iv)) =
                        initial_point(&c_point, t, &self.curve, &self.surface, self.tol_u, self.tol_v, self.reach)?
                    {
                        u = iu;
                        v = iv;
                        found_init = true;
                    }
                }
                if found_init {
                    // A start on a seam goes to the side to which the curve leaves. OCCT asks whether the surface is whole in u or
                    // in v, and then moves a start on the border in the other direction too.
                    let is_up = self.surface.is_u_periodic()?
                        && (upp.x() - low.x() - self.surface.u_period()?).abs() < precision::confusion();
                    let is_vp = self.surface.is_v_periodic()?
                        && (upp.y() - low.y() - self.surface.v_period()?).abs() < precision::confusion();
                    if is_up && (u - low.x()).abs() < self.surface.u_resolution(precision::p_confusion())? {
                        if self.way_from_seam(t, u, v, false)? < 0.0 {
                            u = upp.x();
                        }
                    } else if is_up
                        && (u - upp.x()).abs() < self.surface.u_resolution(precision::p_confusion())?
                        && self.way_from_seam(t, u, v, false)? > 0.0
                    {
                        u = low.x();
                    }
                    if is_vp && (v - low.y()).abs() < self.surface.v_resolution(precision::p_confusion())? {
                        if self.way_from_seam(t, u, v, true)? < 0.0 {
                            v = upp.y();
                        }
                    } else if is_vp
                        && (v - upp.y()).abs() <= self.surface.v_resolution(precision::p_confusion())?
                        && self.way_from_seam(t, u, v, true)? > 0.0
                    {
                        v = low.y();
                    }

                    if self.reach.max_dist > 0.0 {
                        let p_on_s = self.surface.d0(u, v)?;
                        if c_point.distance(&p_on_s) > self.reach.max_dist {
                            self.sequence.clear();
                            self.nb_curves = 0;
                            return Ok(());
                        }
                    }
                    triple = Pnt::new(t, u, v);
                    if t != first_u {
                        let mut tol = cmin(self.tol_u, self.tol_v);
                        let ad1 = eval_d1(triple.x(), triple.y(), triple.z(), &self.curve, &self.surface)?;
                        tol /= cmax(ad1.x().abs(), ad1.y().abs());
                        if !exact_bound(&mut triple, t - step, tol, self.tol_u, self.tol_v, &self.curve, &self.surface)? {
                            dich_exact_bound(&mut triple, t - step, tol, self.tol_u, self.tol_v, &self.curve, &self.surface)?;
                        }
                    }
                    new_part = true;
                } else {
                    if t == last_u {
                        break;
                    }
                    t = further(t, step);
                    if t > last_u {
                        step = step + last_u - t;
                        t = last_u;
                    }
                }
            }
            if !new_part {
                break;
            }

            if triple.x() > furthest_start {
                furthest_start = triple.x();
            } else {
                repeats += 1;
                if repeats > MAX_REPEATS {
                    return Err(Error::Failure("ProjLib_CompProjectedCurve: the parts of the projection repeat"));
                }
            }
            self.sequence.push(vec![triple]);
            off_seam = left(off_seam, &triple);
            self.nb_curves += 1;
            prev_triple = triple;
            if triple.x() == last_u {
                break;
            }

            let (d1, d2) = eval_d2_curv_on_surf(triple.x(), triple.y(), triple.z(), &self.curve, &self.surface)?;
            let magn_d1 = d1.magnitude();
            let magn_d2 = d2.magnitude();
            let walk_step = if magn_d2 < precision::confusion() {
                max_step
            } else {
                cmin(max_step, cmax(min_step, 0.1 * magn_d1 / magn_d2))
            };
            step = walk_step;
            t = further(triple.x(), step);
            if t > last_u {
                t = last_u;
            }
            let mut prev_step = step;

            while t <= last_u && new_part {
                occt_parallel::tick();
                let mut u0 = triple.y() + (step / prev_step) * (triple.y() - prev_triple.y());
                let mut v0 = triple.z() + (step / prev_step) * (triple.z() - prev_triple.z());
                u0 = cmin(cmax(u0, low.x()), upp.x());
                v0 = cmin(cmax(v0, low.y()), upp.y());

                match project(&mut prj, &self.surface, t, Pnt2d::new(u0, v0), a_tol, self.reach, true)? {
                    None => {
                        if step <= global_min_step {
                            if t < triple.x() {
                                // The walk went back to a crossing behind the last point and finds nothing there. OCCT tries
                                // it again and again.
                                split_index += 1;
                            }
                            let mut tol = cmin(self.tol_u, self.tol_v);
                            let d = eval_d1(triple.x(), triple.y(), triple.z(), &self.curve, &self.surface)?;
                            tol /= cmax(d.x().abs(), d.y().abs());
                            if !exact_bound(&mut triple, t, tol, self.tol_u, self.tol_v, &self.curve, &self.surface)? {
                                dich_exact_bound(&mut triple, t, tol, self.tol_u, self.tol_v, &self.curve, &self.surface)?;
                            }
                            let cur_seq = &mut self.sequence[(self.nb_curves - 1) as usize];
                            if (triple.x() - cur_seq[cur_seq.len() - 1].x()) > 1.0e-10 {
                                cur_seq.push(triple);
                            }
                            if (last_u - triple.x()) < tol {
                                t = last_u + 1.0;
                                break;
                            }
                            step = search_step;
                            t = further(triple.x(), step);
                            if t > (last_u - min_step / 2.0) {
                                step = step + last_u - t;
                                t = last_u;
                            }
                            new_part = false;
                        } else {
                            let save_step = step;
                            step /= 2.0;
                            t = further(triple.x(), step);
                            if t > (last_u - min_step / 4.0) {
                                step = step + last_u - t;
                                if (step - save_step).abs() <= same_step {
                                    step = global_min_step;
                                }
                                t = last_u;
                            }
                        }
                    }
                    Some(p_sol) => {
                        prev_triple = triple;
                        prev_step = step;
                        triple = Pnt::new(t, p_sol.x(), p_sol.y());
                        self.update_triple_by_trap_criteria(&mut triple)?;

                        // Once a point lies off a seam, the curve is known not to run along it. OCCT then searches the other
                        // seam too, along which it can run.
                        let searched_before = seams_searched != [false; 2];
                        off_seam = left(off_seam, &triple);
                        for in_v in [false, true] {
                            let k = usize::from(in_v);
                            if seams_searched[k] || !off_seam[k] {
                                continue;
                            }
                            seams_searched[k] = true;
                            if !has_seam(&self.surface, in_v)? {
                                continue;
                            }
                            let mut found = build_curve_splits(&self.curve, &self.surface, self.tol_u, self.tol_v, self.reach, in_v)?;
                            if searched_before {
                                found.retain(|param| *param > triple.x() - precision::p_confusion());
                            }
                            splits.extend(found);
                            splits[split_index..].sort_by(f64::total_cmp);
                        }

                        let cur_seq = &mut self.sequence[(self.nb_curves - 1) as usize];
                        if (triple.x() - cur_seq[cur_seq.len() - 1].x()) > 1.0e-10 {
                            cur_seq.push(triple);
                        }
                        if t == last_u {
                            t = last_u + 1.0;
                            break;
                        }
                        let (d1, d2) = eval_d2_curv_on_surf(triple.x(), triple.y(), triple.z(), &self.curve, &self.surface)?;
                        let magn_d1 = d1.magnitude();
                        let magn_d2 = d2.magnitude();
                        let walk_step = if magn_d2 < precision::confusion() {
                            max_step
                        } else {
                            cmin(max_step, cmax(min_step, 0.1 * magn_d1 / magn_d2))
                        };
                        step = walk_step;
                        t = further(t, step);
                        if t > (last_u - min_step / 2.0) {
                            step = step + last_u - t;
                            t = last_u;
                        }
                        // A part ends where the curve crosses a seam.
                        for &param in splits.iter().skip(split_index) {
                            if (param - triple.x()).abs() < precision::p_confusion() {
                                new_part = false;
                                split_index += 1;
                                break;
                            } else if param < t + precision::p_confusion() {
                                t = param;
                                step = t - prev_triple.x();
                            }
                        }
                    }
                }
            }
        }

        // 1. Remove poor parts (< 2 points).
        self.sequence.retain(|s| s.len() >= 2);
        self.nb_curves = self.sequence.len() as i32;
        if self.nb_curves == 0 {
            return Ok(());
        }

        // 2. Remove common bounds.
        for i in 0..(self.nb_curves as usize - 1) {
            let last_x = self.sequence[i][self.sequence[i].len() - 1].x();
            if last_x >= self.sequence[i + 1][0].x() {
                self.sequence[i + 1][0].set_x(last_x + 1.0e-12);
            }
        }

        // 3. Max distance per part.
        self.max_distance = vec![0.0; self.nb_curves as usize];
        for i in 0..self.nb_curves as usize {
            for triple in &self.sequence[i] {
                let p_on_c = self.curve.d0(triple.x())?;
                let p_on_s = self.surface.d0(triple.y(), triple.z())?;
                let d = p_on_c.distance(&p_on_s);
                if self.max_distance[i] < d {
                    self.max_distance[i] = d;
                }
            }
        }

        // 4. Single-point check.
        self.sngl_pnts = vec![true; self.nb_curves as usize];
        let max_tol = if self.tol_u < self.tol_v { self.tol_v } else { self.tol_u };
        for i in 0..self.nb_curves as usize {
            let n = self.sequence[i].len() as f64;
            let (mut ave_u, mut ave_v) = (0.0, 0.0);
            for p in &self.sequence[i] {
                ave_u += p.y();
                ave_v += p.z();
            }
            ave_u /= n;
            ave_v /= n;
            let pmoy = Pnt2d::new(ave_u, ave_v);
            for p in &self.sequence[i] {
                if Pnt2d::new(p.y(), p.z()).distance(&pmoy) > max_tol {
                    self.sngl_pnts[i] = false;
                    break;
                }
            }
        }

        // 5. Isoparametric check.
        self.u_iso = vec![true; self.nb_curves as usize];
        self.v_iso = vec![true; self.nb_curves as usize];
        for i in 0..self.nb_curves as usize {
            if self.sngl_pnts[i] || self.sequence[i].len() <= 2 {
                self.u_iso[i] = false;
                self.v_iso[i] = false;
                continue;
            }
            let n = self.sequence[i].len() as f64;
            let (mut ave_u, mut ave_v) = (0.0, 0.0);
            for p in &self.sequence[i] {
                ave_u += p.y();
                ave_v += p.z();
            }
            ave_u /= n;
            ave_v /= n;
            for p in &self.sequence[i] {
                if (p.y() - ave_u).abs() > self.tol_u {
                    self.u_iso[i] = false;
                    break;
                }
            }
            for p in &self.sequence[i] {
                if (p.z() - ave_v).abs() > self.tol_v {
                    self.v_iso[i] = false;
                    break;
                }
            }
        }

        Ok(())
    }

    pub fn d0(&self, u: f64) -> Result<Pnt2d> {
        let mut found = None;
        for i in 1..=self.nb_curves {
            let (udeb, ufin) = self.bounds(i)?;
            if u >= udeb && u <= ufin {
                found = Some((i - 1) as usize);
                break;
            }
        }
        let i = found.ok_or(Error::Domain("ProjLib_CompProjectedCurve::D0"))?;
        let seq = &self.sequence[i];
        let mut j = 0usize;
        for k in 0..(seq.len() - 1) {
            if u >= seq[k].x() && u <= seq[k + 1].x() {
                j = k;
                break;
            }
        }

        let (mut u0, mut v0) = if seq.len() < 4 || (u - seq[j].x()).abs() <= precision::p_confusion() {
            (seq[j].y(), seq[j].z())
        } else if (u - seq[j + 1].x()).abs() <= precision::p_confusion() {
            (seq[j + 1].y(), seq[j + 1].z())
        } else {
            if j == 0 {
                j = 1;
            }
            if j > seq.len() - 3 {
                j = seq.len() - 3;
            }
            let (x1, x2, x3, x4) = (seq[j - 1].x(), seq[j].x(), seq[j + 1].x(), seq[j + 2].x());
            let y1 = Vec2d::new(seq[j - 1].y(), seq[j - 1].z());
            let y2 = Vec2d::new(seq[j].y(), seq[j].z());
            let y3 = Vec2d::new(seq[j + 1].y(), seq[j + 1].z());
            let y4 = Vec2d::new(seq[j + 2].y(), seq[j + 2].z());
            let vdiv = |v: Vec2d, s: f64| Vec2d::new(v.x() / s, v.y() / s);
            let i1 = vdiv(y1 - y2, x1 - x2);
            let i2 = vdiv(y2 - y3, x2 - x3);
            let i3 = vdiv(y3 - y4, x3 - x4);
            let i21 = vdiv(i1 - i2, x1 - x3);
            let i22 = vdiv(i2 - i3, x2 - x4);
            let i31 = vdiv(i21 - i22, x1 - x4);
            let res = y1 + (i1 + (i21 + i31 * (u - x3)) * (u - x2)) * (u - x1);
            let u0 = cmin(cmax(res.x(), self.surface.first_u_parameter()), self.surface.last_u_parameter());
            let v0 = cmin(cmax(res.y(), self.surface.first_v_parameter()), self.surface.last_v_parameter());
            (u0, v0)
        };

        let mut prj = PrjResolve::new(&self.curve, &self.surface, 1)?;
        if let Some(p) = project(&mut prj, &self.surface, u, Pnt2d::new(u0, v0), Pnt2d::new(self.tol_u, self.tol_v), self.reach, false)? {
            return Ok(p);
        }
        let pt = self.curve.value(u)?;
        let ext = ExtPS::new(&pt, &self.surface, self.tol_u, self.tol_v, ExtFlag::Min, ExtAlgo::Grad)?;
        if ext.is_done() && ext.nb_ext()? > 0 {
            let mut imin = 1i32;
            let mut d2m = ext.square_distance(1)?;
            for k in 2..=ext.nb_ext()? {
                let d2 = ext.square_distance(k)?;
                if d2 < d2m {
                    d2m = d2;
                    imin = k;
                }
            }
            (u0, v0) = ext.point(imin)?.parameter();
        }
        Ok(Pnt2d::new(u0, v0))
    }

    pub fn d1(&self, t: f64) -> Result<(Pnt2d, Vec2d)> {
        let p = self.d0(t)?;
        let v = eval_d1(t, p.x(), p.y(), &self.curve, &self.surface)?;
        Ok((p, v))
    }

    pub fn d2(&self, t: f64) -> Result<(Pnt2d, Vec2d, Vec2d)> {
        let p = self.d0(t)?;
        let (v1, v2) = eval_d2(t, p.x(), p.y(), &self.curve, &self.surface)?;
        Ok((p, v1, v2))
    }

    pub fn build_intervals(&self, s: Shape) -> Result<Vec<f64>> {
        let s_for_s = match s {
            Shape::C0 => Shape::C1,
            Shape::C1 => Shape::C2,
            Shape::C2 => Shape::C3,
            Shape::C3 | Shape::CN => Shape::CN,
            _ => return Err(Error::OutOfRange("ProjLib_CompProjectedCurve::BuildIntervals")),
        };
        let cut_t = self.curve.intervals(s)?;
        let cut_u = self.surface.u_intervals(s_for_s)?;
        let cut_v = self.surface.v_intervals(s_for_s)?;
        let mut b_arr = Vec::with_capacity(2 * self.nb_curves as usize);
        for i in 1..=self.nb_curves {
            let (a, b) = self.bounds(i)?;
            b_arr.push(a);
            b_arr.push(b);
        }
        let c_arr = if cut_t.len() > 2 { Some(&cut_t[1..cut_t.len() - 1]) } else { None };
        let sorted_unique = |mut xs: Vec<f64>| -> Option<Vec<f64>> {
            if xs.is_empty() {
                return None;
            }
            xs.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
            let mut out = vec![xs[0]];
            for &x in &xs[1..] {
                if x - *out.last().unwrap() >= precision::p_confusion() {
                    out.push(x);
                }
            }
            Some(out)
        };

        let mut crossings = Vec::new();
        for &cu in &cut_u[1..cut_u.len() - 1] {
            for seq in &self.sequence {
                for j in 0..(seq.len() - 1) {
                    let ul = seq[j].y();
                    let ur = seq[j + 1].y();
                    if (ul - cu).abs() <= self.tol_u {
                        crossings.push(seq[j].x());
                    } else if (ur - cu).abs() <= self.tol_u {
                        crossings.push(seq[j + 1].x());
                    } else if (ul < cu && cu < ur) || (ur < cu && cu < ul) {
                        let v = (seq[j].z() + seq[j + 1].z()) / 2.0;
                        let mut solver = PrjResolve::new(&self.curve, &self.surface, 2)?;
                        let d = eval_d1(seq[j].x(), seq[j].y(), seq[j].z(), &self.curve, &self.surface)?;
                        let tol = if d.x().abs() < precision::confusion() {
                            self.tol_u
                        } else {
                            cmin(self.tol_u, self.tol_u / d.x().abs())
                        };
                        let (tl, tr) = (seq[j].x(), seq[j + 1].x());
                        solver.perform(
                            (tl + tr) / 2.0,
                            cu,
                            v,
                            Pnt2d::new(tol, self.tol_v),
                            Pnt2d::new(tl, self.surface.first_v_parameter()),
                            Pnt2d::new(tr, self.surface.last_v_parameter()),
                            FUNC_TOL,
                            false,
                        )?;
                        if solver.is_done() {
                            crossings.push(solver.solution()?.x());
                        }
                    }
                }
            }
        }
        let u_arr = sorted_unique(crossings);

        let mut crossings = Vec::new();
        for &cv in &cut_v[1..cut_v.len() - 1] {
            for seq in &self.sequence {
                for j in 0..(seq.len() - 1) {
                    let vl = seq[j].z();
                    let vr = seq[j + 1].z();
                    if (vl - cv).abs() <= self.tol_v {
                        crossings.push(seq[j].x());
                    } else if (vr - cv).abs() <= self.tol_v {
                        crossings.push(seq[j + 1].x());
                    } else if (vl < cv && cv < vr) || (vr < cv && cv < vl) {
                        let u = (seq[j].y() + seq[j + 1].y()) / 2.0;
                        let mut solver = PrjResolve::new(&self.curve, &self.surface, 3)?;
                        let d = eval_d1(seq[j].x(), seq[j].y(), seq[j].z(), &self.curve, &self.surface)?;
                        let tol = if d.y().abs() < precision::confusion() {
                            self.tol_v
                        } else {
                            cmin(self.tol_v, self.tol_v / d.y().abs())
                        };
                        let (tl, tr) = (seq[j].x(), seq[j + 1].x());
                        solver.perform(
                            (tl + tr) / 2.0,
                            u,
                            cv,
                            Pnt2d::new(tol, self.tol_v),
                            Pnt2d::new(tl, self.surface.first_u_parameter()),
                            Pnt2d::new(tr, self.surface.last_u_parameter()),
                            FUNC_TOL,
                            false,
                        )?;
                        if solver.is_done() {
                            crossings.push(solver.solution()?.x());
                        }
                    }
                }
            }
        }
        let v_arr = sorted_unique(crossings);

        if let Some(ca) = c_arr {
            b_arr = fuse_intervals(&b_arr, ca, precision::p_confusion(), false);
        }
        if let Some(ua) = u_arr {
            b_arr = fuse_intervals(&b_arr, &ua, precision::p_confusion(), false);
        }
        if let Some(va) = v_arr {
            b_arr = fuse_intervals(&b_arr, &va, precision::p_confusion(), false);
        }
        Ok(b_arr)
    }

    /// Perform: the projections as curves in the plane of the parameters and in space. OCCT carries `approx2d`, the
    /// widened surface and the last curve on from one part to the next.
    pub fn perform(&mut self) -> Result<()> {
        if self.nb_curves == 0 {
            return Ok(());
        }
        let n = self.nb_curves as usize;
        let mut approx2d = self.proj2d;
        let approx3d = self.proj3d;
        let mut hs = self.surface.clone();
        let mut pcur2d: Option<HCurve2d> = None;
        let mut pcur3d: Option<HCurve> = None;
        if self.proj2d {
            self.result_2d_point = vec![Pnt2d::default(); n];
            self.result_2d_curve = vec![None; n];
        }
        if self.proj3d {
            self.result_3d_point = vec![Pnt::default(); n];
            self.result_3d_curve = vec![None; n];
        }
        self.result_is_point = vec![false; n];
        self.result_3d_err = vec![0.0; n];
        self.result_2d_u_err = vec![0.0; n];
        self.result_2d_v_err = vec![0.0; n];

        for k in 1..=self.nb_curves {
            let ki = (k - 1) as usize;
            let (is_sp, p2d) = self.is_single_pnt(k)?;
            if is_sp {
                if self.proj2d {
                    self.result_2d_point[ki] = p2d;
                }
                if self.proj3d {
                    self.result_3d_point[ki] = self.surface.d0(p2d.x(), p2d.y())?;
                }
                self.result_is_point[ki] = true;
                continue;
            }
            let (mut udeb, mut ufin) = self.bounds(k)?;
            let (is_u, u_iso) = self.is_u_iso(k)?;
            let (is_v, v_iso) = self.is_v_iso(k)?;
            let hp_cur: Curve2dAdaptor = if is_u || is_v {
                approx2d = false;
                let (pdeb, pfin) = (self.d0(udeb)?, self.d0(ufin)?);
                (udeb, ufin) = if is_u { (pdeb.y(), pfin.y()) } else { (pdeb.x(), pfin.x()) };
                let mut sense = 1.;
                if udeb > ufin {
                    sense = -1.;
                    udeb = -udeb;
                    ufin = -ufin;
                }
                let (origin, dir) = if is_u {
                    (Pnt2d::new(u_iso, 0.), Dir2d::new(0., sense)?)
                } else {
                    (Pnt2d::new(0., v_iso), Dir2d::new(sense, 0.)?)
                };
                let line: HCurve2d = Arc::new(Curve2d::Line(Line2d::new(Ax2d::new(origin, dir))));
                let trimmed: HCurve2d = Arc::new(Curve2d::Trimmed(TrimmedCurve2d::new(line, udeb, ufin, true, true)?));
                pcur2d = Some(trimmed.clone());
                Geom2dAdaptorCurve::new(&trimmed)?.into()
            } else {
                if !self.surface.is_u_periodic()? {
                    let du = 10.0 * self.tol_u;
                    hs = hs.u_trim(self.surface.first_u_parameter() - du, self.surface.last_u_parameter() + du, 0.0)?;
                }
                if !self.surface.is_v_periodic()? {
                    let dv = 10.0 * self.tol_v;
                    hs = hs.v_trim(self.surface.first_v_parameter() - dv, self.surface.last_v_parameter() + dv, 0.0)?;
                }
                let mut hp = self.clone();
                hp.surface = hs.clone();
                Curve2dAdaptor::Other(Box::new(hp))
            };

            if approx2d || approx3d {
                let both = approx2d && approx3d;
                let (only2d, only3d) = (approx2d && !both, approx3d && !both);
                let mut appr = ApproxCurveOnSurface::init(hp_cur, hs.clone(), udeb, ufin, self.tol3d);
                appr.perform(self.max_seg, self.max_degree, self.continuity, only3d, only2d)?;
                if approx2d {
                    pcur2d = appr.curve2d().map(|b| Arc::new(Curve2d::BSpline(b.clone())) as HCurve2d);
                    self.result_2d_u_err[ki] = appr.max_error_2d_u();
                    self.result_2d_v_err[ki] = appr.max_error_2d_v();
                }
                if approx3d {
                    pcur3d = appr.curve3d().map(|b| Arc::new(Curve::BSpline(b.clone())) as HCurve);
                    self.result_3d_err[ki] = appr.max_error_3d();
                }
            }
            if self.proj2d {
                self.result_2d_curve[ki] = pcur2d.clone();
            }
            if self.proj3d {
                self.result_3d_curve[ki] = pcur3d.clone();
            }
        }
        Ok(())
    }
}

/// ProjLib_HCompProjectedCurve as an Adaptor2d_Curve2d.
impl OtherCurve2d for CompProjectedCurve {
    fn clone_box(&self) -> Box<dyn OtherCurve2d> {
        Box::new(self.clone())
    }
    fn first_parameter(&self) -> f64 {
        self.curve.first_parameter()
    }
    fn last_parameter(&self) -> f64 {
        self.curve.last_parameter()
    }
    fn continuity(&self) -> AdaptorResult<Shape> {
        let mut cont = self.curve.continuity()?;
        for c in [self.surface.u_continuity()?, self.surface.v_continuity()?] {
            if c < cont {
                cont = c;
            }
        }
        Ok(cont)
    }
    fn intervals(&self, s: Shape) -> AdaptorResult<Vec<f64>> {
        self.build_intervals(s).map_err(adaptor_error)
    }
    /// Trims the 3D curve; the projection stays as it is.
    fn trim(&self, first: f64, last: f64, tol: f64) -> AdaptorResult<Box<dyn OtherCurve2d>> {
        let mut c = self.clone();
        c.curve = self.curve.trim(first, last, tol)?;
        Ok(Box::new(c))
    }
    fn d0(&self, u: f64) -> AdaptorResult<Pnt2d> {
        CompProjectedCurve::d0(self, u).map_err(adaptor_error)
    }
    fn d1(&self, u: f64) -> AdaptorResult<Curve2dD1> {
        let (p, d1) = CompProjectedCurve::d1(self, u).map_err(adaptor_error)?;
        Ok(Curve2dD1 { p, d1 })
    }
    fn d2(&self, u: f64) -> AdaptorResult<Curve2dD2> {
        let (p, d1, d2) = CompProjectedCurve::d2(self, u).map_err(adaptor_error)?;
        Ok(Curve2dD2 { p, d1, d2 })
    }
    fn dn(&self, u: f64, n: i32) -> AdaptorResult<Vec2d> {
        match n {
            1 => Ok(OtherCurve2d::d1(self, u)?.d1),
            2 => Ok(OtherCurve2d::d2(self, u)?.d2),
            n if n < 1 => Err(AdaptorError::OutOfRange("ProjLib_CompProjectedCurve : N must be greater than 0")),
            _ => Err(AdaptorError::NotImplemented("ProjLib_CompProjectedCurve::DN")),
        }
    }
}

fn adaptor_error(e: Error) -> AdaptorError {
    match e {
        Error::Adaptor(e) => e,
        Error::Geom(e) => AdaptorError::Geom(e),
        Error::Gp(e) => AdaptorError::Gp(e),
        Error::Domain(m) => AdaptorError::Domain(m),
        Error::NotImplemented(m) => AdaptorError::NotImplemented(m),
        _ => AdaptorError::Failure("ProjLib_CompProjectedCurve"),
    }
}

/// Approx_CurveOnSurface(HProjector, S, First, Last, Tol) and Perform(MaxSegments, MaxDegree, Continuity, Only3d, Only2d).
#[allow(clippy::too_many_arguments)]
pub fn approx_curve_on_surface(
    h: &CompProjectedCurve,
    s: &SurfaceAdaptor,
    range: (f64, f64),
    tol: f64,
    max_segments: i32,
    max_degree: i32,
    continuity: Shape,
    only3d: bool,
    only2d: bool,
) -> Result<ApproxCurveOnSurface> {
    let mut appr = ApproxCurveOnSurface::init(Curve2dAdaptor::Other(Box::new(h.clone())), s.clone(), range.0, range.1, tol);
    appr.perform(max_segments, max_degree, continuity, only3d, only2d)?;
    Ok(appr)
}

/// The branch of GeomProjLib::Project for a surface that is not a plane.
pub(crate) fn project_3d(c: &CurveAdaptor, s: &SurfaceAdaptor) -> Result<Option<HCurve>> {
    let tol: f64 = 0.0001;
    let tol_uv = tol.powf(2. / 3.);
    let mut proj = CompProjectedCurve::new(s, c, tol_uv, tol_uv, -1.)?;
    let range = proj.bounds(1)?;
    proj.curve = proj.curve.trim(range.0, range.1, tol_uv)?;
    let appr = approx_curve_on_surface(&proj, s, range, tol, 16, 14, Shape::C2, true, false)?;
    let curve = if appr.is_done() && appr.has_result() { appr.curve3d() } else { None };
    Ok(curve.map(|b| Arc::new(Curve::BSpline(b.clone()))))
}
