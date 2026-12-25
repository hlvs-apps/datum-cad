// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1994-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! Port of OCCT 8.0.2 `ModelingAlgorithms/TKFillet/ChFiKPart/ChFiKPart_ComputeData_Sphere.{hxx,cxx}`.

use std::f64::consts::FRAC_PI_2;

use occt_brepadaptor::SurfaceAdaptor;
use occt_geom::geom2d::{Curve2d, GeomCurve2d, Line2d};
use occt_geom::{Circle, Curve, GeomAdaptorCurve, SphericalSurface, Surface};
use occt_gp::{elslib, precision, Ax2, Ax3, Circ, Dir, Dir2d, Lin2d, Pnt, Pnt2d, Vec2d, Vec3};
use occt_topo::Orientation;

use crate::chfids::ChFiDSSurfData;
use crate::chfikpart::fcts::{index_curve_in_ds, index_surface_in_ds, pcurve, proj_pc, translate_curve2d};
use occt_topopebrep::ds::DataStructure;
use crate::error::{Error, Result};
use crate::linear::dir_unchecked;
use occt_gce::gce::MakeCirc;

/// Port of `ChFiKPart_Sphere`.
#[allow(clippy::too_many_arguments)]
pub fn make_sphere(
    dstr: &DataStructure,
    data: &mut ChFiDSSurfData,
    s1: &SurfaceAdaptor,
    s2: &SurfaceAdaptor,
    or_face1: Orientation,
    _or_face2: Orientation,
    or1: Orientation,
    _or2: Orientation,
    rad: f64,
    ps1: Pnt2d,
    p1s2: Pnt2d,
    p2s2: Pnt2d,
) -> Result<bool> {
    let ptol = precision::confusion();
    let occt_geom::SurfD1 {
        p: p1,
        d1u: v1,
        d1v: v2,
    } = s1.d1(ps1.x(), ps1.y())?;
    let dnat1 = dir_unchecked(v1.crossed(&v2));
    let mut ds1 = dnat1;
    let mut df1 = dnat1;
    if or1 == Orientation::Reversed {
        ds1.reverse();
    }
    if or_face1 == Orientation::Reversed {
        df1.reverse();
    }
    let p2 = s2.value(p1s2.x(), p1s2.y())?;
    let p3 = s2.value(p2s2.x(), p2s2.y())?;
    let ci = MakeCirc::pnt_pnt_pnt(&p1, &p2, &p3).map_err(|_| Error::NotDone("gce_MakeCirc"))?;
    let di = *ci.axis().direction();
    let pp = *ci.location();
    let rr = ci.radius();
    let delta = (rad * rad - rr * rr).sqrt();
    let mut cen = Pnt::new(
        pp.x() + delta * di.x(),
        pp.y() + delta * di.y(),
        pp.z() + delta * di.z(),
    );
    let mut dz = Dir::from_vec(Vec3::from_points(&p1, &cen))?;
    if (ds1.dot(&dz) - 1.0).abs() > ptol {
        cen = Pnt::new(
            pp.x() - delta * di.x(),
            pp.y() - delta * di.y(),
            pp.z() - delta * di.z(),
        );
        dz = Dir::from_vec(Vec3::from_points(&p1, &cen))?;
        if (ds1.dot(&dz) - 1.0).abs() > ptol {
            return Ok(false);
        }
    }
    let ddx = Dir::from_vec(Vec3::from_points(&cen, &p2))?;
    let mut dddx = ddx;
    let ddy = Dir::from_vec(Vec3::from_points(&cen, &p3))?;
    let dx = dz.crossed(&ddx.crossed(&dz)?)?;
    let mut ddz = dz.reversed();
    let mut fil_ax3 = Ax3::new(cen, dz, dx)?;
    if fil_ax3.y_direction().dot(&ddy) <= 0.0 {
        fil_ax3.y_reverse();
        ddz.reverse();
        dddx.reverse();
    }
    let gsph = Surface::Sphere(SphericalSurface::new(fil_ax3, rad)?);
    data.change_surf(index_surface_in_ds(gsph.clone(), dstr));

    *data.change_orientation() = if ddz.dot(&df1) <= 0.0 {
        Orientation::Reversed
    } else {
        Orientation::Forward
    };

    let (_uu1_raw, vv1) = elslib::sphere_parameters(&fil_ax3, rad, &p2);
    let uu1 = 0.0;
    let (uu2, _vv2) = elslib::sphere_parameters(&fil_ax3, rad, &p3);

    // Pointed side (S1).
    let c2d_fil1 = Curve2d::Line(Line2d::from_lin2d(&Lin2d::new(Pnt2d::new(0.0, -FRAC_PI_2), Dir2d::DX)));
    let trans1 = if ddz.dot(&dnat1) <= 0.0 {
        Orientation::Forward
    } else {
        Orientation::Reversed
    };
    let c_idx1 = index_curve_in_ds(None, dstr);
    data.change_interference_on_s1()
        .set_interference(c_idx1, trans1, None, Some(c2d_fil1.into()));

    // Other side (S2).
    let ang = ddx.angle(&ddy);
    let dci = ddx.crossed(&ddy)?;
    let axci = Ax2::new(cen, dci, ddx)?;
    let ci2 = Circ::new(axci, rad)?;
    let c_circ = Curve::Circle(Circle::from_circ(&ci2));
    let ac = GeomAdaptorCurve::with_bounds(&std::sync::Arc::new(c_circ.clone()), 0.0, ang)?;
    let mut c2d_fil2 = proj_pc(&ac, &gsph)?;
    let p2dbid = c2d_fil2.d0(0.0)?;
    let pp2dbid = Pnt2d::new(uu1, vv1);
    if !pp2dbid.is_equal(&p2dbid, ptol) {
        let v2dbid = Vec2d::from_points(&p2dbid, &pp2dbid);
        translate_curve2d(&mut c2d_fil2, v2dbid);
    }
    let v2d = Vec2d::from_points(&p1s2, &p2s2);
    let c2d_s2 = if (v2d.magnitude() - ang).abs() <= ptol {
        let d2d = Dir2d::from_vec(&v2d)?;
        Curve2d::Line(Line2d::from_lin2d(&Lin2d::new(p1s2, d2d)))
    } else {
        pcurve(p1s2, p2s2, 0.0, ang)?
    };
    let occt_geom::SurfD1 {
        p: _pp1,
        d1u: v1,
        d1v: v2,
    } = s2.d1(p1s2.x(), p1s2.y())?;
    let ds2 = dir_unchecked(v1.crossed(&v2));
    let trans2 = if ds2.dot(&dddx) <= 0.0 {
        Orientation::Reversed
    } else {
        Orientation::Forward
    };
    let c_idx2 = index_curve_in_ds(Some(c_circ), dstr);
    data.change_interference_on_s2()
        .set_interference(c_idx2, trans2, Some(c2d_s2.into()), Some(c2d_fil2.into()));

    data.change_vertex(true, 1).set_point(p1);
    data.change_vertex(false, 1).set_point(p1);
    data.change_vertex(true, 2).set_point(p2);
    data.change_vertex(false, 2).set_point(p3);
    data.change_interference_on_s1().set_first_parameter(0.0);
    data.change_interference_on_s1().set_last_parameter(uu2);
    data.change_interference_on_s2().set_first_parameter(0.0);
    data.change_interference_on_s2().set_last_parameter(ang);
    Ok(true)
}
