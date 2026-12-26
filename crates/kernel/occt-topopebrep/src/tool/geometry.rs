// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepTool_GEOMETRY.{hxx,cxx}`: the functions of the file that `HBuilder` reaches.

use std::sync::Arc;

use occt_geom::geom2d::{Curve2d, HCurve2d};
use occt_geom::{GeomAdaptorSurface, GeomSurface, HSurface, SurfaceType};
use occt_gp::{precision, Dir, Pnt2d, Vec3};

use crate::error::Result;

/// `BASISCURVE2D(C)`: the curve without offsets and trims.
pub fn basis_curve2d(c: &HCurve2d) -> HCurve2d {
    let mut c = Arc::clone(c);
    loop {
        occt_parallel::tick();
        let next = match &*c {
            Curve2d::Offset(o) => Arc::clone(o.basis_curve()),
            Curve2d::Trimmed(t) => Arc::clone(t.basis_curve()),
            _ => return c,
        };
        c = next;
    }
}

/// `FUN_tool_ngS`: the normal of the surface, taken beside the apex of a cone and from the centre at the pole of a
/// sphere. Z where another surface has none.
pub fn fun_tool_ng_s(p2d: &Pnt2d, s: &HSurface) -> Result<Dir> {
    let r = s.d1(p2d.x(), p2d.y())?;
    let (d1u, d1v) = (r.d1u, r.d1v);
    let tol = precision::confusion();
    let du = d1u.magnitude();
    let dv = d1v.magnitude();
    if du < tol || dv < tol {
        let gs = GeomAdaptorSurface::new(s)?;
        let st = gs.get_type();
        let toluv = 1.0e-8;
        if st == SurfaceType::Cone {
            let apex = p2d.x().abs() < toluv && p2d.y().abs() < toluv;
            if apex {
                let mut ng = Vec3::from_dir(gs.cone()?.axis().direction());
                ng.reverse();
                return Ok(Dir::from_vec(ng)?);
            } else if du < tol {
                let onvf = (p2d.y() - gs.first_v_parameter()).abs() < toluv;
                let y = if onvf { p2d.y() + 1.0 } else { p2d.y() - 1.0 };
                let r = s.d1(p2d.x(), y)?;
                return Ok(Dir::from_vec(r.d1u.crossed(&r.d1v))?);
            }
        }
        if st == SurfaceType::Sphere {
            let pisur2 = std::f64::consts::PI * 0.5;
            let (u, v) = (p2d.x(), p2d.y());
            if (v - pisur2).abs() < toluv || (v + pisur2).abs() < toluv {
                let center = *gs.sphere()?.location();
                return Ok(Dir::from_vec(Vec3::from_points(&center, &gs.value(u, v)?))?);
            }
        }
        return Ok(Dir::DZ);
    }
    Ok(Dir::from_vec(d1u)?.crossed(&Dir::from_vec(d1v)?)?)
}

/// `FUN_tool_closed`: is the surface closed and periodic in u or v, and with which periods?
pub fn fun_tool_closed(
    s: &HSurface,
    uclosed: &mut bool,
    uperiod: &mut f64,
    vclosed: &mut bool,
    vperiod: &mut f64,
) -> Result<bool> {
    *uperiod = 0.0;
    *vperiod = 0.0;
    *uclosed = s.is_u_closed() && s.is_u_periodic();
    if *uclosed {
        *uperiod = s.u_period()?;
    }
    *vclosed = s.is_v_closed() && s.is_v_periodic();
    if *vclosed {
        *vperiod = s.v_period()?;
    }
    Ok(*uclosed || *vclosed)
}
