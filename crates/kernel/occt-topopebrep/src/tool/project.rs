// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepTool_PROJECT.{hxx,cxx}`.

use occt_brepadaptor::{BRepAdaptorCurve, CurveAdaptor, SurfaceAdaptor};
use occt_extrema::ExtPC;
use occt_extrema2::brep_extrema::ExtPF;
use occt_extrema2::curve::AdCurve;
use occt_extrema2::ext_ps::ExtPS;
use occt_extrema2::gen_ext_ps::{ExtAlgo, ExtFlag};
use occt_geom::{GeomAdaptorSurface, GeomSurface, HSurface};
use occt_gp::{precision, Pnt, Pnt2d};
use occt_topo::brep::tool as bt;
use occt_topo::{Edge, Face};

use crate::error::{Error, Result};

/// `FUN_tool_getindex(ponc)`: which of the distances is the smallest, from 1; `None` where the C++ gives 0.
pub fn fun_tool_getindex(square_distances: &[f64]) -> Option<usize> {
    let mut best: Option<(usize, f64)> = None;
    for (i, &d) in square_distances.iter().enumerate() {
        if best.is_none_or(|(_, b)| d < b) {
            best = Some((i + 1, d));
        }
    }
    best.map(|(i, _)| i)
}

/// `FUN_tool_bounds`: the range of the edge.
pub fn fun_tool_bounds(e: &Edge, f: &mut f64, l: &mut f64) -> Result<()> {
    let bac = BRepAdaptorCurve::new(e)?;
    *f = bac.first_parameter();
    *l = bac.last_parameter();
    Ok(())
}

/// `Extrema_ExtPC(P, BAC, pmin, pmax)`: the parameter and the square distance of each extremum, or `None` when it is
/// not done or finds none.
pub(crate) fn ext_pc(p: &Pnt, bac: &BRepAdaptorCurve, pmin: f64, pmax: f64) -> Result<Option<Vec<(f64, f64)>>> {
    let c = AdCurve::new(CurveAdaptor::from(bac.clone()))?;
    let ponc = ExtPC::with_range(p, &c, pmin, pmax, 1.0e-10)?;
    if !ponc.is_done() {
        return Ok(None);
    }
    let n = ponc.nb_ext()?;
    if n <= 0 {
        return Ok(None);
    }
    let mut ext = Vec::new();
    for i in 1..=n {
        ext.push((ponc.point(i)?.parameter(), ponc.square_distance(i)?));
    }
    Ok(Some(ext))
}

/// The extremum that `FUN_tool_getindex` chooses: parameter and square distance.
pub(crate) fn nearest_of(ext: &[(f64, f64)]) -> Option<(f64, f64)> {
    let square_distances: Vec<f64> = ext.iter().map(|e| e.1).collect();
    fun_tool_getindex(&square_distances).and_then(|i| ext.get(i - 1)).copied()
}

/// `FUN_tool_projPonC(P, tole, BAC, pmin, pmax, param, dist)`: the parameter of the point on the curve nearest to
/// `P`. Without an extremum, an end of the range that is nearer than `tole`.
pub fn fun_tool_proj_pon_c_in_range(
    p: &Pnt,
    tole: f64,
    bac: &BRepAdaptorCurve,
    pmin: f64,
    pmax: f64,
    param: &mut f64,
    dist: &mut f64,
) -> Result<bool> {
    let ext = ext_pc(p, bac, pmin, pmax)?;
    if let Some((par, d2)) = ext.as_deref().and_then(nearest_of) {
        *param = par;
        *dist = d2.sqrt();
        return Ok(true);
    }
    for par in [pmin, pmax] {
        let d2 = bac.d0(par)?.square_distance(p);
        if d2 < tole * tole {
            *param = par;
            *dist = d2.sqrt();
            return Ok(true);
        }
    }
    Ok(false)
}

/// `FUN_tool_projPonC(P, BAC, param, dist)`: on the whole curve, with its tolerance.
pub fn fun_tool_proj_pon_c(p: &Pnt, bac: &BRepAdaptorCurve, param: &mut f64, dist: &mut f64) -> Result<bool> {
    let (pmin, pmax) = (bac.first_parameter(), bac.last_parameter());
    fun_tool_proj_pon_c_in_range(p, bac.tolerance(), bac, pmin, pmax, param, dist)
}

/// `FUN_tool_projPonS`: the parameters of the point on the surface nearest to `P`. C++ defaults: `an_ext_flag` =
/// `Extrema_ExtFlag_MINMAX`, `an_ext_algo` = `Extrema_ExtAlgo_Grad`.
pub fn fun_tool_proj_pon_s(
    p: &Pnt,
    s: &HSurface,
    uv: &mut Pnt2d,
    dist: &mut f64,
    an_ext_flag: ExtFlag,
    an_ext_algo: ExtAlgo,
) -> Result<bool> {
    let (umin, umax, vmin, vmax) = s.bounds();
    let a = SurfaceAdaptor::Geom(GeomAdaptorSurface::with_bounds(s, umin, umax, vmin, vmax, 0.0, 0.0)?);
    let tol = precision::p_confusion();
    let mut ext = ExtPS::empty(&a);
    ext.set_algo(an_ext_algo);
    ext.initialize(&a, umin, umax, vmin, vmax, tol, tol)?;
    ext.set_flag(an_ext_flag);
    ext.perform(p)?;
    if !ext.is_done() {
        return Ok(false);
    }
    let mut square_distances = Vec::new();
    for i in 1..=ext.nb_ext()? {
        square_distances.push(ext.square_distance(i)?);
    }
    let Some(i) = fun_tool_getindex(&square_distances) else {
        return Ok(false);
    };
    *dist = square_distances[i - 1].sqrt();
    let (u, v) = ext.point(i as i32)?.parameter();
    *uv = Pnt2d::new(u, v);
    Ok(true)
}

/// `FUN_tool_projPonE(P, tole, E, param, dist)`: as on a curve; a parameter near an end of the edge becomes that end.
pub fn fun_tool_proj_pon_e_with_tol(p: &Pnt, tole: f64, e: &Edge, param: &mut f64, dist: &mut f64) -> Result<bool> {
    *dist = 1.0;
    let bac = BRepAdaptorCurve::new(e)?;
    let (f, l) = (bac.first_parameter(), bac.last_parameter());
    if !fun_tool_proj_pon_c_in_range(p, tole, &bac, f, l, param, dist)? {
        return Ok(false);
    }
    let tolp = precision::parametric(precision::confusion());
    if (f - *param).abs() < tolp {
        *param = f;
    }
    if (l - *param).abs() < tolp {
        *param = l;
    }
    Ok(true)
}

/// `FUN_tool_projPonE(P, E, param, dist)`: with the tolerance of the edge.
pub fn fun_tool_proj_pon_e(p: &Pnt, e: &Edge, param: &mut f64, dist: &mut f64) -> Result<bool> {
    fun_tool_proj_pon_e_with_tol(p, bt::tolerance_edge(e), e, param, dist)
}

/// `FUN_tool_projPonboundedF`: the parameters of the point in the face nearest to `P`, its edges taken into account.
pub fn fun_tool_proj_pon_bounded_f(p: &Pnt, f: &Face, uv: &mut Pnt2d, dist: &mut f64) -> Result<bool> {
    *dist = 1.0;
    let pon_f = ExtPF::with_point(p, f, ExtFlag::MinMax, ExtAlgo::Grad)?;
    if !pon_f.is_done() {
        return Ok(false);
    }
    let mut dmin2 = 1.0e14;
    let mut imin = 0;
    for i in 1..=pon_f.nb_ext() {
        let d2 = pon_f.square_distance(i)?;
        if d2 < dmin2 {
            imin = i;
            dmin2 = d2;
        }
    }
    if imin == 0 {
        return Ok(false);
    }
    let (u, v) = pon_f.parameter(imin)?;
    *dist = dmin2.sqrt();
    *uv = Pnt2d::new(u, v);
    Ok(true)
}

/// `FUN_tool_projPonF`: on the surface of the face, without its edges. C++ defaults: `an_ext_flag` =
/// `Extrema_ExtFlag_MINMAX`, `an_ext_algo` = `Extrema_ExtAlgo_Grad`.
pub fn fun_tool_proj_pon_f(
    p: &Pnt,
    f: &Face,
    uv: &mut Pnt2d,
    dist: &mut f64,
    an_ext_flag: ExtFlag,
    an_ext_algo: ExtAlgo,
) -> Result<bool> {
    *dist = 1.0;
    let s = bt::surface_transformed(f)?.ok_or(Error::NullObject("FUN_tool_projPonF"))?;
    fun_tool_proj_pon_s(p, &s, uv, dist, an_ext_flag, an_ext_algo)
}
