// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomLib::IsClosed` and its helpers for B-spline and Bezier surfaces: whether a surface meets itself, measured within a
//! tolerance and in the bounds of the surface, not asked from its kind.

use crate::error::Result;
use occt_geom::{Curve, GeomAdaptorSurface, GeomSurface, HSurface, SurfaceType};
use occt_gp::{precision, Pnt};

/// `GeomLib::IsClosed(S, Tol, isUClosed, isVClosed)`: closed in U, closed in V.
pub fn is_closed(s: &HSurface, tol: f64) -> Result<(bool, bool)> {
    let gas = GeomAdaptorSurface::new(s)?;
    let kind = gas.get_type();
    let (mut u1, mut u2) = (gas.first_u_parameter(), gas.last_u_parameter());
    let (mut v1, mut v2) = (gas.first_v_parameter(), gas.last_v_parameter());
    let tol2 = tol * tol;
    let meets_at = |v: f64| -> Result<bool> { Ok(gas.value(u1, v)?.square_distance(&gas.value(u2, v)?) <= tol2) };
    match kind {
        SurfaceType::Plane => Ok((false, false)),
        SurfaceType::SurfaceOfExtrusion if precision::is_infinite(u1) || precision::is_infinite(u2) => Ok((false, false)),
        SurfaceType::SurfaceOfExtrusion | SurfaceType::Cylinder => {
            Ok((meets_at(if precision::is_infinite(v1) { 0.0 } else { v1 })?, false))
        }
        SurfaceType::Cone => {
            // Where the cone is wider.
            if precision::is_infinite(v1) || precision::is_infinite(v2) {
                v1 = 0.0;
            } else {
                let apex = gas.cone()?.apex();
                if gas.value(u1, v2)?.square_distance(&apex) > gas.value(u1, v1)?.square_distance(&apex) {
                    v1 = v2;
                }
            }
            Ok((meets_at(v1)?, false))
        }
        SurfaceType::Sphere => {
            if v1 * v2 <= 0.0 {
                v1 = 0.0;
            } else if v1 < 0.0 {
                v1 = v2;
            }
            Ok((meets_at(v1)?, false))
        }
        SurfaceType::Torus => {
            let (ures, vres) = (gas.u_resolution(tol), gas.v_resolution(tol));
            Ok(((u2 - u1) >= gas.u_period()? - ures, (v2 - v1) >= gas.v_period()? - vres))
        }
        SurfaceType::BSplineSurface | SurfaceType::BezierSurface => {
            // The surface itself, without the bounds a trimmed one has.
            let base = match s.as_ref() {
                occt_geom::Surface::RectangularTrimmed(t) => t.basis_surface().clone(),
                _ => s.clone(),
            };
            Ok((
                same_poles(&base.u_iso(u1)?, &base.u_iso(u2)?, 2.0 * tol),
                same_poles(&base.v_iso(v1)?, &base.v_iso(v2)?, 2.0 * tol),
            ))
        }
        SurfaceType::SurfaceOfRevolution | SurfaceType::OffsetSurface | SurfaceType::OtherSurface => {
            let bound = |t: &mut f64| {
                if precision::is_infinite(*t) {
                    *t = 1.0_f64.copysign(*t);
                }
            };
            bound(&mut v1);
            bound(&mut v2);
            if kind != SurfaceType::SurfaceOfRevolution {
                bound(&mut u1);
                bound(&mut u2);
            }
            let u_closed = meets_along(v1, v2, gas.u_resolution(tol), tol2, |t| {
                Ok((gas.value(u1, t)?, gas.value(u2, t)?))
            })?;
            let v_closed = meets_along(u1, u2, gas.v_resolution(tol), tol2, |t| {
                Ok((gas.value(t, v1)?, gas.value(t, v2)?))
            })?;
            Ok((u_closed, v_closed))
        }
    }
}

/// Whether the two points that `ends` gives are the same all along [a, b]: at 23 places, fewer on a short range.
fn meets_along(a: f64, b: f64, res: f64, tol2: f64, ends: impl Fn(f64) -> Result<(Pnt, Pnt)>) -> Result<bool> {
    let mut nbp = 23;
    let mut dt = (b - a) / (nbp - 1) as f64;
    let res = res.max(precision::p_confusion());
    if dt <= res {
        nbp = (((b - a) / (2.0 * res)) as i32 + 1).max(2);
        dt = (b - a) / (nbp - 1) as f64;
    }
    for i in 0..nbp {
        let t = if i == nbp - 1 { b } else { a + i as f64 * dt };
        let (p1, p2) = ends(t)?;
        if p1.square_distance(&p2) > tol2 {
            return Ok(false);
        }
    }
    Ok(true)
}

/// `CompareWeightPoles`. The weights of Bezier curves do not count, as in `GeomLib::IsBzUClosed`.
fn same_poles(c1: &Curve, c2: &Curve, tol: f64) -> bool {
    let data = |c: &Curve| match c {
        Curve::BSpline(b) => (b.poles().to_vec(), b.weights_opt().map(<[f64]>::to_vec)),
        Curve::Bezier(b) => (b.poles().to_vec(), None),
        _ => (Vec::new(), None),
    };
    let ((p1, w1), (p2, w2)) = (data(c1), data(c2));
    let weight = |w: &Option<Vec<f64>>, i: usize| w.as_ref().map_or(1.0, |w| w[i]);
    p1.len() == p2.len()
        && (0..p1.len()).all(|i| {
            let (a, b) = (p1[i].xyz() * weight(&w1, i), p2[i].xyz() * weight(&w2, i));
            a.is_equal(&b, tol)
        })
}
