// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of IntPolyh_Tools (sampling, deflection, points with normals) and of the part of
//! IntCurveSurface_ThePolyhedronOfHInter (with IntCurveSurface_PolyhedronUtils.pxx) that
//! IntPolyh_Tools::ComputeDeflection uses: the grid, ComputeMaxDeflection and DeflectionOverEstimation.

use occt_extrema2::int_cs::polyhedron::Polyhedron;
use super::types::{ArrayOfPointNormal, PointNormal};
use crate::adaptor::Surface;
use crate::Result;
use occt_geom::SurfaceType;
use occt_gp::{gp, precision};

/// IntPolyh_Tools::IsEnlargePossible: (U, V) enlargeable for B-spline and Bezier surfaces that are neither
/// closed nor periodic and have finite bounds.
pub fn is_enlarge_possible(s: &Surface) -> Result<(bool, bool)> {
    let mut ue = false;
    let mut ve = false;
    let ty = s.get_type()?;
    if ty == SurfaceType::BSplineSurface || ty == SurfaceType::BezierSurface {
        if !s.is_u_closed()? && !s.is_u_periodic()? {
            if !precision::is_infinite(s.first_u_parameter()) && !precision::is_infinite(s.last_u_parameter()) {
                ue = true;
            }
        }
        if !s.is_v_closed()? && !s.is_v_periodic()? {
            if !precision::is_infinite(s.first_v_parameter()) && !precision::is_infinite(s.last_v_parameter()) {
                ve = true;
            }
        }
    }
    Ok((ue, ve))
}

/// IntPolyh_Tools::MakeSampling: `nbsu` x `nbsv` uniform parameters over the surface's bounds (enlarged by 1%
/// on each side when `enlarge_zone` and the surface allows it), the last one set to the bound exactly.
pub fn make_sampling(s: &Surface, nbsu: i32, nbsv: i32, enlarge_zone: bool) -> Result<(Vec<f64>, Vec<f64>)> {
    let mut u0 = s.first_u_parameter();
    let mut u1 = s.last_u_parameter();
    let mut v0 = s.first_v_parameter();
    let mut v1 = s.last_v_parameter();
    if enlarge_zone {
        let (eu, ev) = is_enlarge_possible(s)?;
        if eu {
            let du = 0.01 * (u1 - u0).abs();
            u0 -= du;
            u1 += du;
        }
        if ev {
            let dv = 0.01 * (v1 - v0).abs();
            v0 -= dv;
            v1 += dv;
        }
    }
    let nu1 = nbsu - 1;
    let nv1 = nbsv - 1;
    let du = (u1 - u0) / nu1 as f64;
    let dv = (v1 - v0) / nv1 as f64;
    let mut up = Vec::with_capacity(nbsu.max(0) as usize);
    for i in 0..nbsu {
        let mut u = u0 + i as f64 * du;
        if i == nu1 {
            u = u1;
        }
        up.push(u);
    }
    let mut vp = Vec::with_capacity(nbsv.max(0) as usize);
    for i in 0..nbsv {
        let mut v = v0 + i as f64 * dv;
        if i == nv1 {
            v = v1;
        }
        vp.push(v);
    }
    Ok((up, vp))
}

/// IntPolyh_Tools::ComputeDeflection.
pub fn compute_deflection(s: &Surface, upars: &[f64], vpars: &[f64]) -> Result<f64> {
    // OCCT's check for fewer than two values is compiled out of its release build, which then sees no triangle.
    if upars.len() < 2 || vpars.len() < 2 {
        return Ok(1e-4);
    }
    Ok(Polyhedron::with_params(s, upars, vpars)?.deflection_over_estimation())
}

/// IntPolyh_Tools::FillArrayOfPointNormal: the surface points of the grid with their unit normals (zero where
/// the normal vanishes), U-major.
pub fn fill_array_of_point_normal(s: &Surface, upars: &[f64], vpars: &[f64], out: &mut ArrayOfPointNormal) -> Result<()> {
    let nu = upars.len() as i32;
    let nv = vpars.len() as i32;
    let mut cnt = 0;
    out.init(nu * nv);
    for &u in upars {
        for &v in vpars {
            let d = s.d1(u, v)?;
            let mut n = d.d1u.crossed(&d.d1v);
            let len = n.magnitude();
            if len > gp::resolution() {
                n.divide(len);
            } else {
                n.set_coord(0.0, 0.0, 0.0);
            }
            out[cnt] = PointNormal { point: d.p, normal: n };
            cnt += 1;
        }
    }
    out.set_nb_items(cnt);
    Ok(())
}
