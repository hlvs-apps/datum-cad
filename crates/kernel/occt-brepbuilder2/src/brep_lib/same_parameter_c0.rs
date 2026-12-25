// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The part of BRepLib::SameParameter(E, ..) for a B-spline pcurve with corners in its parameter: it gets a parameter
//! that makes it C1, and one by its length when the knots of that are too uneven.

use std::sync::Arc;

use occt_approx2::extrema_pc::LocateExtPC;
use occt_brepadaptor::{Curve2dAdaptor, CurveAdaptor, SurfaceAdaptor};
use occt_bspl::bsplclib;
use occt_convert::geom2d_concat::c0_bspline_to_c1_bspline_curve;
use occt_geom::geom2d::{BSplineCurve2d, Curve2d, GeomCurve2d, HCurve2d};
use occt_geom::{Geom2dAdaptorCurve, GeomAdaptorCurve, GeomAdaptorSurface, GeomSurface, HSurface, Shape as Cont};
use occt_gp::{precision as prec, Pnt2d};

use super::same_parameter::{compute_tol, NCONTROL};
use crate::curvlin::CurvilinearParameter;
use crate::error::{Error, Result};
use crate::gcpnts::tangential::cmax;

/// The 3D curve and the surface of the edge, and the tolerance asked for.
pub(super) struct Place<'a> {
    pub gac: &'a GeomAdaptorCurve,
    pub gas: &'a GeomAdaptorSurface,
    pub surface: &'a HSurface,
    pub tolerance: f64,
    pub tol_same_range: f64,
}

/// The pcurve to go on with.
pub(super) struct Pcurve {
    pub curve: HCurve2d,
    pub gac2d: Geom2dAdaptorCurve,
    pub error: f64,
    /// Whether it is another curve than before.
    pub changed: bool,
    /// Whether the new parameter was worse and the old curve is back.
    pub is_ana: bool,
}

/// EvalTol: the largest distance from 5 points of the pcurve on the surface to the 3D curve (Extrema_LocateExtPC
/// from the same parameter); None when no more than 2 projections succeeded.
fn eval_tol(pc: &HCurve2d, s: &HSurface, gac: &GeomAdaptorCurve, tol: f64) -> Result<Option<f64>> {
    let mut ok = 0;
    let f = gac.first_parameter();
    let l = gac.last_parameter();
    let ca = CurveAdaptor::Geom(gac.clone());
    let mut projector = LocateExtPC::new(&ca, f, l, tol)?;
    let mut tolbail = tol;
    for i in 1..=5 {
        let mut t = f64::from(i) / 6.;
        t = (1. - t) * f + t * l;
        let uv = pc.value(t)?;
        let p = s.value(uv.x(), uv.y())?;
        projector.perform(&p, t)?;
        if projector.is_done() {
            let dist2 = projector.square_distance()?;
            if dist2 > tolbail * tolbail {
                tolbail = dist2.sqrt();
            }
            ok += 1;
        }
    }
    Ok((ok > 2).then_some(tolbail))
}

/// A closed curve starts at `origin` again, where one of its knots is there.
fn restore_origin(bs: &mut BSplineCurve2d, origin: &Pnt2d) -> Result<()> {
    let away = |p: &Pnt2d| {
        (origin.x() - p.x()).abs() > prec::p_confusion() || (origin.y() - p.y()).abs() > prec::p_confusion()
    };
    if bs.is_periodic() && away(&bs.d0(bs.first_parameter())?) {
        for index in 1..=bs.nb_knots() {
            if !away(&bs.d0(bs.knot(index)?)?) {
                bs.set_origin(index)?;
                break;
            }
        }
    }
    Ok(())
}

/// A tenth of the smallest distance between two poles that follow each other.
fn pole_step(bs: &BSplineCurve2d) -> f64 {
    let d = bs.poles().windows(2).fold(prec::infinite(), |d, p| d.min(p[0].square_distance(&p[1])));
    d.sqrt() * 0.1
}

/// Whether the distances of the knots jump by more than 10 times. Knots closer than the resolution are left as they are:
/// Approx_CurvilinearParameter would fail there.
fn has_bad_knots(bs: &BSplineCurve2d, tolerance: f64) -> bool {
    let steps: Vec<f64> = bs.knots().windows(2).map(|k| k[1] - k[0]).collect();
    let ratio = |a: f64, b: f64| if b > a { b / a } else { a / b };
    if !steps.windows(2).any(|s| ratio(s[0], s[1]) > 10.0) {
        return false;
    }
    let dtmin = steps[1..].iter().fold(steps[0], |a, &b| a.min(b));
    dtmin >= bs.resolution(tolerance)
}

/// The spline over the range of the old one.
fn over_range(bs: &mut BSplineCurve2d, first: f64, last: f64) -> Result<()> {
    let mut knots = bs.knots().to_vec();
    bsplclib::reparametrize(first, last, &mut knots);
    Ok(bs.set_knots(&knots)?)
}

/// None: no C1 parameter was found and the pcurve lies nowhere near the 3D curve.
pub(super) fn smooth(cur_pc: &HCurve2d, gac2d: Geom2dAdaptorCurve, error: f64, at: &Place) -> Result<Option<Pcurve>> {
    let (gac, gas, tolerance) = (at.gac, at.gas, at.tolerance);
    let (f3d, l3d) = (gac.first_parameter(), gac.last_parameter());
    let min_resolution = |tol: f64| gas.u_resolution(tol).min(gas.v_resolution(tol));
    let load = |bs: &BSplineCurve2d| -> Result<(HCurve2d, Geom2dAdaptorCurve)> {
        let c: HCurve2d = Arc::new(Curve2d::BSpline(bs.clone()));
        let a = Geom2dAdaptorCurve::with_bounds(&c, f3d, l3d)?;
        Ok((c, a))
    };
    let tol_conf2d = min_resolution(tolerance).max(prec::p_confusion());
    let saved = gac2d.bspline().cloned().ok_or(Error::NoSuchObject("Geom2dAdaptor_Curve::BSpline"))?;
    let (fc0, lc0) = (saved.first_parameter(), saved.last_parameter());
    let origin = saved.d0(fc0)?;
    let mut bs2d = c0_bspline_to_c1_bspline_curve(&saved, tol_conf2d)?;
    restore_origin(&mut bs2d, &origin)?;
    let mut repar = true;
    if bs2d.continuity() == Cont::C0 {
        // Once more with the distance to the 3D curve.
        let Some(tolbail) = eval_tol(cur_pc, at.surface, gac, tolerance)? else {
            return Ok(None);
        };
        let tol2dbail = min_resolution(tolbail).min(pole_step(&saved)).max(tol_conf2d);
        bs2d = c0_bspline_to_c1_bspline_curve(&saved, tol2dbail)?;
        restore_origin(&mut bs2d, &origin)?;
        if bs2d.continuity() == Cont::C0 {
            bs2d = saved.clone();
            repar = false;
        }
    }

    let mut r = Pcurve { curve: cur_pc.clone(), gac2d, error, changed: false, is_ana: false };
    if repar {
        over_range(&mut bs2d, fc0, lc0)?;
        (r.curve, r.gac2d) = load(&bs2d)?;
        r.changed = true;
        let error1 = compute_tol(gac, &r.gac2d, gas, NCONTROL)?;
        if error1 > error {
            bs2d = saved;
            (r.curve, r.gac2d) = load(&bs2d)?;
            r.changed = false;
            r.is_ana = true;
        } else {
            r.error = error1;
        }
    }

    let coarse = cmax(1.0e-3, tolerance);
    if bs2d.continuity() > Cont::C0 && r.error > coarse && has_bad_knots(&bs2d, coarse) {
        // By the length of the curve instead.
        let cont = bs2d.continuity().min(Cont::C2);
        let max_degree = if bs2d.degree() == 1 { 14 } else { bs2d.degree() };
        let app = CurvilinearParameter::from_curve_on_surface(
            &Curve2dAdaptor::Geom(r.gac2d.clone()),
            &SurfaceAdaptor::Geom(gas.clone()),
            coarse,
            cont,
            max_degree,
            10,
        )?;
        if app.is_done() || app.has_result() {
            bs2d = app.curve2d1().cloned().ok_or(Error::NullObject("Approx_CurvilinearParameter::Curve2d1"))?;
            if (bs2d.first_parameter() - fc0).abs() > at.tol_same_range
                || (bs2d.last_parameter() - lc0).abs() > at.tol_same_range
            {
                over_range(&mut bs2d, fc0, lc0)?;
            }
            (r.curve, r.gac2d) = load(&bs2d)?;
        }
    }
    Ok(Some(r))
}
