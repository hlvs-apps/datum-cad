// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepLib_1.cxx`: the part of a curve or an edge that lies outside its vertices.

use occt_brepadaptor::{BRepAdaptorCurve, CurveAdaptor};
use occt_geom::{CurveType, GeomAdaptorCurve};
use occt_gp::{precision, Pnt};
use occt_topo::brep::tool as bt;
use occt_topo::{top_exp, Edge};

/// Port of `findNearestValidPoint` from `BRepLib_1.cxx`.
#[allow(clippy::too_many_arguments)]
fn find_nearest_valid_point(
    curve: &CurveAdaptor,
    the_first: f64,
    the_last: f64,
    is_first: bool,
    vert_pnt: &Pnt,
    the_tol: f64,
    the_eps: f64,
) -> Option<f64> {
    let (a_start_u, an_end_u) = if is_first {
        (the_first, the_last)
    } else {
        (the_last, the_first)
    };
    let mut a_p = curve.value(a_start_u).ok()?;
    let a_sq_tol = the_tol * the_tol;
    if a_p.square_distance(vert_pnt) > a_sq_tol {
        return None;
    }

    let mut a_step = curve.resolution(the_tol).ok()? * 1.01;
    if a_step < the_eps {
        a_step = the_eps;
    }
    let mut a_d1_mag = 0.0;
    let mut a_type = curve.get_type();
    if a_type == CurveType::OffsetCurve {
        if let CurveAdaptor::Geom(g) = curve {
            if let Ok(off) = g.offset_curve() {
                let base = off.basis_curve().clone();
                if let Ok(gac) = GeomAdaptorCurve::new(&base) {
                    a_type = gac.get_type();
                }
            }
        } else if let CurveAdaptor::BRep(b) = curve {
            if let Ok(off) = b.offset_curve() {
                let base = off.basis_curve().clone();
                if let Ok(gac) = GeomAdaptorCurve::new(&base) {
                    a_type = gac.get_type();
                }
            }
        }
    }
    if a_type == CurveType::BezierCurve || a_type == CurveType::BSplineCurve {
        let r1 = curve.resolution(1.0).ok()?;
        a_d1_mag = 1.0 / r1 * 0.01;
        a_d1_mag *= a_d1_mag;
    }
    if !is_first {
        a_step = -a_step;
    }
    let mut turns = 0;
    let mut is_out = false;
    let mut an_u_in = a_start_u;
    let mut an_u_out = an_u_in;
    while !is_out {
        occt_parallel::tick();
        turns += 1;
        // The step of a hyperbola or a parabola does not know how slowly a point moves near its apex: with a radius of
        // 1e-6 there would be 1e8 steps. Not in OCCT.
        if turns > 1000 {
            a_step *= 2.0;
        }
        an_u_in = an_u_out;
        an_u_out += a_step;
        if (is_first && an_u_out > an_end_u) || (!is_first && an_u_out < an_end_u) {
            a_p = curve.value(an_end_u).ok()?;
            is_out = a_p.square_distance(vert_pnt) > a_sq_tol;
            if !is_out {
                return None;
            }
            an_u_out = an_end_u;
            break;
        }
        if a_d1_mag > 0.0 {
            let mut a_step_local = a_step;
            loop {
                occt_parallel::tick();
                let d1r = curve.d1(an_u_out).ok()?;
                a_p = d1r.p;
                is_out = a_p.square_distance(vert_pnt) > a_sq_tol;
                if !is_out && d1r.d1.square_magnitude() < a_d1_mag {
                    a_step_local *= 2.0;
                    an_u_out += a_step_local;
                    if (is_first && an_u_out < an_end_u) || (!is_first && an_u_out > an_end_u) {
                        continue;
                    }
                    an_u_out = an_end_u;
                    a_p = curve.value(an_u_out).ok()?;
                    is_out = a_p.square_distance(vert_pnt) > a_sq_tol;
                    if !is_out {
                        return None;
                    }
                }
                break;
            }
        } else {
            a_p = curve.value(an_u_out).ok()?;
        }
        if !is_out {
            is_out = a_p.square_distance(vert_pnt) > a_sq_tol;
        }
    }

    let mut a_delta = (an_u_out - an_u_in).abs();
    while a_delta > the_eps {
        occt_parallel::tick();
        let a_mid_u = (an_u_in + an_u_out) * 0.5;
        a_p = curve.value(a_mid_u).ok()?;
        is_out = a_p.square_distance(vert_pnt) > a_sq_tol;
        if is_out {
            an_u_out = a_mid_u;
        } else {
            an_u_in = a_mid_u;
        }
        a_delta = (an_u_out - an_u_in).abs();
    }
    Some((an_u_in + an_u_out) * 0.5)
}

/// Port of `BRepLib::FindValidRange` from `BRepLib_1.cxx`.
#[allow(clippy::too_many_arguments)]
pub fn find_valid_range(
    curve: &CurveAdaptor,
    tol_e: f64,
    par_v1: f64,
    pnt_v1: &Pnt,
    tol_v1: f64,
    par_v2: f64,
    pnt_v2: &Pnt,
    tol_v2: f64,
) -> Option<(f64, f64)> {
    if par_v2 - par_v1 < precision::p_confusion() {
        return None;
    }
    let is_inf_v1 = precision::is_infinite(par_v1);
    let is_inf_v2 = precision::is_infinite(par_v2);
    let mut max_par = 0.0;
    if !is_inf_v1 {
        max_par = par_v1.abs();
    }
    if !is_inf_v2 {
        max_par = f64::max(max_par, par_v2.abs());
    }
    let res = curve.resolution(tol_e).unwrap_or(0.0);
    let an_eps = f64::max(f64::max(res * 0.1, occt_bspl::epsilon(max_par)), precision::p_confusion());

    let the_first = if is_inf_v1 {
        par_v1
    } else {
        let f = find_nearest_valid_point(curve, par_v1, par_v2, true, pnt_v1, tol_v1, an_eps)?;
        if par_v2 - f < an_eps {
            return None;
        }
        f
    };

    let the_last = if is_inf_v2 {
        par_v2
    } else {
        let l = find_nearest_valid_point(curve, par_v1, par_v2, false, pnt_v2, tol_v2, an_eps)?;
        if l - par_v1 < an_eps {
            return None;
        }
        l
    };

    if the_first > the_last {
        return None;
    }
    Some((the_first, the_last))
}

/// Port of `BRepLib::FindValidRange` for an edge.
pub fn find_valid_range_of_edge(e: &Edge) -> Option<(f64, f64)> {
    bt::curve(e).0?;
    let ac = CurveAdaptor::from(BRepAdaptorCurve::new(e).ok()?);
    let par_v = [ac.first_parameter(), ac.last_parameter()];
    if par_v[1] - par_v[0] < precision::p_confusion() {
        return None;
    }
    let (v1, v2) = top_exp::vertices(e, false);
    let (mut tol_v, mut pnt_v) = ([precision::confusion(); 2], [Pnt::default(); 2]);
    for (i, v) in [v1, v2].iter().enumerate() {
        if !v.is_null() {
            tol_v[i] += bt::tolerance_vertex(v);
            pnt_v[i] = bt::pnt(v);
        } else if !precision::is_infinite(par_v[i]) {
            tol_v[i] += bt::tolerance_edge(e);
            pnt_v[i] = ac.value(par_v[i]).ok()?;
        }
    }
    find_valid_range(&ac, bt::tolerance_edge(e), par_v[0], &pnt_v[0], tol_v[0], par_v[1], &pnt_v[1], tol_v[1])
}
