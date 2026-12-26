// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! Port of OCCT 8.0.2 `ModelingAlgorithms/TKFillet/BlendFunc/`:
//! `BlendFunc_SectionShape.hxx`, `BlendFunc.{hxx,cxx}`, and all evaluator classes.

use std::f64::consts::PI;

use occt_brepadaptor::SurfaceAdaptor;
use occt_convert::geom_convert::curve_to_bspline_curve;
use occt_convert::ParameterisationType;
use occt_geom::cslib::{dnnormal, dnnuv, normal_singular, NormalStatus, VecArray2};
use occt_geom::{Circle, Curve, Shape as GeomAbsShape, TrimmedCurve};
use occt_gp::{Ax2, Circ, Dir, Pnt, Pnt2d, Vec3};

use crate::error::Result;

pub mod ch_asym;
pub mod ch_asym_inv;
pub mod chamf_inv;
pub mod chamfer;
pub mod const_rad;
pub mod const_rad_inv;
pub mod const_throat;
pub mod const_throat_inv;
pub mod const_throat_pen;
pub mod const_throat_pen_inv;
pub mod corde;
pub mod cs_circular;
pub mod cs_const_rad;
pub mod evol_rad;
pub mod evol_rad_inv;
pub mod gen_chamf_inv;
pub mod gen_chamfer;
pub mod ruled;
pub mod ruled_inv;
pub mod tensor;

pub use ch_asym::BlendFuncChAsym;
pub use ch_asym_inv::BlendFuncChAsymInv;
pub use chamf_inv::BlendFuncChamfInv;
pub use chamfer::BlendFuncChamfer;
pub use const_rad::BlendFuncConstRad;
pub use const_rad_inv::BlendFuncConstRadInv;
pub use const_throat::BlendFuncConstThroat;
pub use const_throat_inv::BlendFuncConstThroatInv;
pub use const_throat_pen::BlendFuncConstThroatWithPenetration;
pub use const_throat_pen_inv::BlendFuncConstThroatWithPenetrationInv;
pub use corde::BlendFuncCorde;
pub use cs_circular::BlendFuncCSCircular;
pub use cs_const_rad::BlendFuncCSConstRad;
pub use evol_rad::BlendFuncEvolRad;
pub use evol_rad_inv::BlendFuncEvolRadInv;
pub use gen_chamf_inv::BlendFuncGenChamfInv;
pub use gen_chamfer::BlendFuncGenChamfer;
pub use ruled::BlendFuncRuled;
pub use ruled_inv::BlendFuncRuledInv;
pub use tensor::BlendFuncTensor;

/// Port of `BlendFunc_SectionShape`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum SectionShape {
    Rational = 0,
    QuasiAngular = 1,
    Polynomial = 2,
    Linear = 3,
}

/// `BlendFunc::GetShape`.
/// Returns `(nb_poles, nb_knots, degree, t_conv)`.
pub fn get_shape(
    s_shape: SectionShape,
    max_ang: f64,
    default_tconv: ParameterisationType,
) -> (i32, i32, i32, ParameterisationType) {
    match s_shape {
        SectionShape::Rational => {
            let nb_span = ((3.0 * max_ang.abs() / 2.0 / PI).ceil()) as i32;
            // Before any section `max_ang` is `RealFirst()`. The C++ cast of such a number wraps around here; only one span counts.
            let nb_poles = nb_span.wrapping_mul(2).wrapping_add(1);
            let nb_knots = nb_span.wrapping_add(1);
            let degree = 2;
            if nb_span == 1 {
                (nb_poles, nb_knots, degree, ParameterisationType::TgtThetaOver2_1)
            } else {
                (7, 2, 6, ParameterisationType::QuasiAngular)
            }
        }
        SectionShape::QuasiAngular => (7, 2, 6, ParameterisationType::QuasiAngular),
        SectionShape::Polynomial => (8, 2, 7, ParameterisationType::Polynomial),
        SectionShape::Linear => (2, 2, 1, default_tconv),
    }
}

/// `BlendFunc::GetMinimalWeights`.
pub fn get_minimal_weights(
    s_shape: SectionShape,
    t_conv: ParameterisationType,
    min_ang: f64,
    max_ang: f64,
    weights: &mut [f64],
) -> Result<()> {
    match s_shape {
        SectionShape::Polynomial | SectionShape::Linear => {
            weights.fill(1.0);
        }
        SectionShape::Rational | SectionShape::QuasiAngular => {
            let pop_ax2 = Ax2::from_pnt_dir(Pnt::new(0.0, 0.0, 0.0), occt_gp::gp::DZ);
            let c = Circ::new(pop_ax2, 1.0)?;
            let circ = std::sync::Arc::new(Curve::Circle(Circle::from_circ(&c)));
            let sect1 = Curve::Trimmed(TrimmedCurve::new(circ.clone(), 0.0, max_ang, true, true)?);
            let c_to_bspl = curve_to_bspline_curve(&sect1, t_conv)?;
            let w1 = c_to_bspl.weights();
            for (dst, &src) in weights.iter_mut().zip(w1.iter()) {
                *dst = src;
            }
            let angle_min = occt_gp::precision::p_confusion().max(min_ang);
            let sect2 = Curve::Trimmed(TrimmedCurve::new(circ, 0.0, angle_min, true, true)?);
            let c_to_bspl2 = curve_to_bspline_curve(&sect2, t_conv)?;
            let poids = c_to_bspl2.weights();
            for (dst, &src) in weights.iter_mut().zip(poids.iter()) {
                if src < *dst {
                    *dst = src;
                }
            }
        }
    }
    Ok(())
}

/// `BlendFunc::NextShape`.
pub fn next_shape(s: GeomAbsShape) -> GeomAbsShape {
    match s {
        GeomAbsShape::C0 => GeomAbsShape::C1,
        GeomAbsShape::C1 => GeomAbsShape::C2,
        GeomAbsShape::C2 => GeomAbsShape::C3,
        _ => GeomAbsShape::CN,
    }
}

/// The normal of the surface where its first derivatives are parallel, from derivatives up to order 4.
fn singular_normal(surf: &SurfaceAdaptor, p2d: Pnt2d) -> Result<(NormalStatus, Option<Dir>, i32, i32, VecArray2)> {
    const MAX_ORDER: usize = 3;
    let (u, v) = (p2d.x(), p2d.y());
    let mut der_surf = VecArray2::new(MAX_ORDER + 2, MAX_ORDER + 2);
    for i in 1..=MAX_ORDER + 1 {
        der_surf.set(i, 0, surf.dn(u, v, i as i32, 0)?);
    }
    for i in 0..=MAX_ORDER + 1 {
        for j in 1..=MAX_ORDER + 1 {
            der_surf.set(i, j, surf.dn(u, v, i as i32, j as i32)?);
        }
    }
    let mut der_nuv = VecArray2::new(MAX_ORDER + 1, MAX_ORDER + 1);
    for i in 0..=MAX_ORDER {
        for j in 0..=MAX_ORDER {
            der_nuv.set(i, j, dnnuv(i, j, &der_surf, &der_surf));
        }
    }
    let (stat, normal, order_u, order_v) = normal_singular(
        MAX_ORDER as i32,
        &der_nuv,
        1.0e-9,
        u,
        v,
        surf.first_u_parameter(),
        surf.last_u_parameter(),
        surf.first_v_parameter(),
        surf.last_v_parameter(),
    );
    Ok((stat, normal, order_u, order_v, der_nuv))
}

/// Port of `BlendFunc::ComputeNormal`: `false` leaves `normal` as it was.
pub fn compute_normal(surf: &SurfaceAdaptor, p2d: Pnt2d, normal: &mut Vec3) -> Result<bool> {
    if let (NormalStatus::Defined, Some(n), ..) = singular_normal(surf, p2d)? {
        normal.set_xyz(n.xyz());
        return Ok(true);
    }
    Ok(false)
}

/// Port of `BlendFunc::ComputeDNormal`: `false` leaves the vectors as they were.
pub fn compute_d_normal(
    surf: &SurfaceAdaptor,
    p2d: Pnt2d,
    normal: &mut Vec3,
    dnu: &mut Vec3,
    dnv: &mut Vec3,
) -> Result<bool> {
    if let (NormalStatus::Defined, Some(n), order_u, order_v, der_nuv) = singular_normal(surf, p2d)? {
        normal.set_xyz(n.xyz());
        *dnu = dnnormal(1, 0, &der_nuv, order_u as usize, order_v as usize);
        *dnv = dnnormal(0, 1, &der_nuv, order_u as usize, order_v as usize);
        return Ok(true);
    }
    Ok(false)
}

/// Merges two sorted lists of parameters. Values that are equal within the tolerance appear once, as their mean.
/// `FusionneIntervalles` of `BlendFunc_EvolRad.cxx`, `BRepBlend_RstRstEvolRad.cxx` and `BRepBlend_SurfRstEvolRad.cxx`.
pub fn merge_intervals(i1: &[f64], i2: &[f64], seq: &mut Vec<f64>) {
    // The parameters are placed within PConfusion() / 2.
    let epspar = occt_gp::precision::p_confusion() * 0.99;
    let (mut ind1, mut ind2) = (0, 0);
    while ind1 < i1.len() && ind2 < i2.len() {
        occt_parallel::tick();
        let v1 = i1[ind1];
        let v2 = i2[ind2];
        if (v1 - v2).abs() <= epspar {
            seq.push((v1 + v2) / 2.0);
            ind1 += 1;
            ind2 += 1;
        } else if v1 < v2 {
            seq.push(v1);
            ind1 += 1;
        } else {
            seq.push(v2);
            ind2 += 1;
        }
    }
    seq.extend_from_slice(&i2[ind2..]);
    seq.extend_from_slice(&i1[ind1..]);
}

/// The coordinates `(a, b)` of the projection of `v` on the plane of `d1u` and `d1v`: `t3dto2d` of the `BRepBlend`
/// functions on restrictions.
pub fn t3d_to_2d(v: Vec3, d1u: Vec3, d1v: Vec3) -> Result<(f64, f64)> {
    let ab = v.dot(&d1u);
    let ac = v.dot(&d1v);
    let bc = d1u.dot(&d1v);
    let bb = d1u.dot(&d1u);
    let cc = d1v.dot(&d1v);
    let deno = bb * cc - bc * bc;
    Ok(((ab * cc - ac * bc) / deno, (ac * bb - ab * bc) / deno))
}
