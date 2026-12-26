// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `ChFi3d.{hxx,cxx}`.

use std::f64::consts::PI;

use occt_blend::chfids::TypeOfConcavity;
use occt_brepadaptor::{BRepAdaptorCurve, BRepAdaptorCurve2d, BRepAdaptorSurface};
use occt_brepbuilder2::local_analysis::{Limits, StatusErrorType, SurfaceContinuity};
use occt_classify::curves_face::topol_nb_samples;
use occt_geom::geom2d::GeomCurve2d;
use occt_geom::{GeomSurface, Shape as GeomAbsShape, SurfaceType};
use occt_gp::{gp, precision, Dir, Pnt2d, Vec3};
use occt_inttools::tools::Tools as IntToolsTools;
use occt_topo::brep::{tool as brep_tool, Continuity};
use occt_topo::{topods, Edge, Explorer, Face, Orientation, ShapeEnum};
use occt_topopebrep::tool::tool_functions;

use super::builder_0::coefficient;
use super::unchecked::normalize;
use crate::error::{Error, Result};

/// `BRepTools::OriEdgeInFace`: the orientation that an edge has in the face oriented forward.
fn ori_edge_in_face(e: &Edge, f: &Face) -> Result<Orientation> {
    let mut exp = Explorer::find(&f.oriented(Orientation::Forward), ShapeEnum::Edge);
    while exp.more() {
        occt_parallel::tick();
        if exp.current().is_same(e) {
            return Ok(exp.current().orientation());
        }
        exp.next();
    }
    Err(Error::Construction("BRepTools::OriEdgeInFace"))
}

/// `ChFi3d::DefineConnectType`, ChFi3d.cxx line 40.
pub fn define_connect_type(
    e: &Edge,
    f1: &Face,
    f2: &Face,
    sin_tol: f64,
    correct_point: bool,
) -> Result<TypeOfConcavity> {
    const NO_SURFACE: Error = Error::NoSuchObject("ChFi3d::DefineConnectType: a face without a surface");
    let s1 = brep_tool::surface_transformed(f1)?;
    let s2 = brep_tool::surface_transformed(f2)?;

    let (c1, _, _, _) = brep_tool::curve_on_surface(e, f1);
    // For the case of seam edge
    let mut ee = e.clone();
    if f1.is_same(f2) {
        ee.reverse();
    }
    let (c2, _, _, _) = brep_tool::curve_on_surface(&ee, f2);
    let (Some(c1), Some(c2)) = (c1, c2) else {
        return Ok(TypeOfConcavity::Other);
    };

    let c = BRepAdaptorCurve::new(e)?;
    let f = c.first_parameter();
    let l = c.last_parameter();

    let mut par_on_c = 0.5 * (f + l);
    let mut t1 = c.dn(par_on_c, 1)?;
    if t1.square_magnitude() <= gp::resolution() {
        par_on_c = IntToolsTools::intermediate_point(f, l);
        t1 = c.dn(par_on_c, 1)?;
    }
    if t1.square_magnitude() > gp::resolution() {
        normalize(&mut t1);
    }

    if ori_edge_in_face(e, f1)? == Orientation::Reversed {
        t1.reverse();
    }
    if f1.orientation() == Orientation::Reversed {
        t1.reverse();
    }

    let mut p = c1.value(par_on_c)?;
    if correct_point {
        correct2d_point(f1, &mut p)?;
    }
    let d = s1.ok_or(NO_SURFACE)?.d1(p.x(), p.y())?;
    let mut dn1 = d.d1u.crossed(&d.d1v);
    if f1.orientation() == Orientation::Reversed {
        dn1.reverse();
    }

    let mut p = c2.value(par_on_c)?;
    if correct_point {
        correct2d_point(f2, &mut p)?;
    }
    let d = s2.ok_or(NO_SURFACE)?.d1(p.x(), p.y())?;
    let mut dn2 = d.d1u.crossed(&d.d1v);
    if f2.orientation() == Orientation::Reversed {
        dn2.reverse();
    }

    normalize(&mut dn1);
    normalize(&mut dn2);

    let mut pro_vec = dn1.crossed(&dn2);
    let norm_pro_vec = pro_vec.magnitude();
    if norm_pro_vec < sin_tol {
        // plane
        if dn1.dot(&dn2) > 0.0 {
            // Tangent
            Ok(TypeOfConcavity::Tangential)
        } else {
            // The faces fold back on each other.
            Ok(TypeOfConcavity::Convex)
        }
    } else {
        if norm_pro_vec > gp::resolution() {
            pro_vec.divide(norm_pro_vec);
        }
        let prod = t1.dot(&pro_vec);
        if prod > 0.0 {
            Ok(TypeOfConcavity::Convex)
        } else {
            // reenters
            Ok(TypeOfConcavity::Concave)
        }
    }
}

/// `ChFi3d::IsTangentFaces`, ChFi3d.cxx line 160.
/// C++ defaults: `the_order = GeomAbs_G1`.
pub fn is_tangent_faces(the_edge: &Edge, the_face1: &Face, the_face2: &Face, the_order: GeomAbsShape) -> Result<bool> {
    if the_face1.is_null() || the_face2.is_null() {
        return Err(Error::NoSuchObject("ChFi3d::IsTangentFaces: no face"));
    }
    if the_order == GeomAbsShape::G1 && brep_tool::continuity_faces(the_edge, the_face1, the_face2) != Continuity::C0 {
        return Ok(true);
    }

    let tol_c0 = f64::max(0.001, 1.5 * brep_tool::tolerance_edge(the_edge));

    let (c2d1, c2d2, a_first, a_last);
    if !the_face1.is_same(the_face2)
        && brep_tool::is_closed_on_face(the_edge, the_face1)
        && brep_tool::is_closed_on_face(the_edge, the_face2)
    {
        // Find the edge in the face 1: this edge will have correct orientation
        let a_face1 = the_face1.oriented(Orientation::Forward);
        let mut an_edge_in_face1 = Edge::default();
        let mut an_explo = Explorer::find(&a_face1, ShapeEnum::Edge);
        while an_explo.more() {
            occt_parallel::tick();
            if an_explo.current().is_same(the_edge) {
                an_edge_in_face1 = topods::edge(an_explo.current())?;
                break;
            }
            an_explo.next();
        }
        if an_edge_in_face1.is_null() {
            return Ok(false);
        }

        (c2d1, _, _, _) = brep_tool::curve_on_surface(&an_edge_in_face1, &a_face1);
        let a_face2 = the_face2.oriented(Orientation::Forward);
        an_edge_in_face1.reverse();
        (c2d2, a_first, a_last, _) = brep_tool::curve_on_surface(&an_edge_in_face1, &a_face2);
    } else {
        // Obtaining of pcurves of edge on two faces.
        (c2d1, _, _, _) = brep_tool::curve_on_surface(the_edge, the_face1);
        // For the case of seam edge
        let mut ee = the_edge.clone();
        if the_face1.is_same(the_face2) {
            ee.reverse();
        }
        (c2d2, a_first, a_last, _) = brep_tool::curve_on_surface(&ee, the_face2);
    }

    let (Some(a_c2d1), Some(a_c2d2)) = (c2d1, c2d2) else {
        return Ok(false);
    };

    // Obtaining of two surfaces from adjacent faces.
    let (Some(a_surf1), Some(a_surf2)) =
        (brep_tool::surface_transformed(the_face1)?, brep_tool::surface_transformed(the_face2)?)
    else {
        return Ok(false);
    };

    // Computation of the number of samples on the edge.
    let nb_samples = |f: &Face| -> Result<i32> {
        let (nb_u, nb_v) = topol_nb_samples(&BRepAdaptorSurface::new(f, true)?.to_surface())?;
        Ok(nb_u * nb_v)
    };
    let a_nb_samples1 = nb_samples(the_face1)?;
    let a_nb_samples2 = nb_samples(the_face2)?;
    let a_nb_samples = a_nb_samples1.max(a_nb_samples2);

    // Computation of the continuity.
    let a_delta = (a_last - a_first) / f64::from(a_nb_samples - 1);
    let mut nb_not_done = 0;
    let limits = Limits { eps_nul: 0.001, eps_c0: tol_c0, eps_c1: 0.1, eps_c2: 0.1, eps_g1: 0.1, ..Limits::default() };

    let mut a_par = a_first;
    for i in 1..=a_nb_samples {
        if i == a_nb_samples {
            a_par = a_last;
        }

        let a_cont = SurfaceContinuity::on_curves(&a_c2d1, &a_c2d2, a_par, &a_surf1, &a_surf2, the_order, limits)?;
        a_par += a_delta;
        if !a_cont.is_done() {
            if the_order == GeomAbsShape::C2 && a_cont.status_error() == Some(StatusErrorType::NullSecondDerivative) {
                continue;
            }

            nb_not_done += 1;
            continue;
        }

        if the_order == GeomAbsShape::G1 {
            if !a_cont.is_g1()? {
                return Ok(false);
            }
        } else if !a_cont.is_g2()? {
            return Ok(false);
        }
    }

    if nb_not_done == a_nb_samples {
        return Ok(false);
    }

    // Compare normals of tangent faces in the middle point
    let mid_par = (a_first + a_last) / 2.0;
    let uv1 = a_c2d1.value(mid_par)?;
    let uv2 = a_c2d2.value(mid_par)?;
    // Where there is no normal the direction stays that of gp_Dir().
    let (mut normal1, mut normal2) = (Dir::default(), Dir::default());
    tool_functions::nt(&uv1, the_face1, &mut normal1)?;
    tool_functions::nt(&uv2, the_face2, &mut normal2)?;
    let dot = normal1.dot(&normal2);
    Ok(dot >= 0.0)
}

/// Is the edge in the face, and is it reversed there?
fn reversed_in(e: &Edge, f: &Face) -> Option<bool> {
    let mut exp = Explorer::find(f, ShapeEnum::Edge);
    while exp.more() {
        occt_parallel::tick();
        if e.is_same(exp.current()) {
            return Some(exp.current().orientation() == Orientation::Reversed);
        }
        exp.next();
    }
    None
}

/// `ChFi3d::ConcaveSide`, ChFi3d.cxx line 302: how the faces lie to each other at a point of their edge. `or1` and
/// `or2` say whether the side of the fillet is that of the normal of each face; the number is the "choix" of the blend
/// functions, 0 when the edge is not in a face, 10 when one face goes on in the other one.
pub fn concave_side(
    s1: &BRepAdaptorSurface,
    s2: &BRepAdaptorSurface,
    e: &Edge,
    or1: &mut Orientation,
    or2: &mut Orientation,
) -> Result<i32> {
    *or1 = Orientation::Forward;
    *or2 = Orientation::Forward;
    let ce = BRepAdaptorCurve::new(e)?;
    let first = ce.first_parameter();
    let last = ce.last_parameter();
    let par = 0.691254 * first + 0.308746 * last;

    let f1 = s1.face();
    let f2 = s2.face();

    let mut tg_e = ce.d1(par)?.d1;
    normalize(&mut tg_e);
    let mut tg_e1 = tg_e;
    let mut tg_e2 = tg_e;
    if e.orientation() == Orientation::Reversed {
        tg_e.reverse();
    }

    let e1 = e.oriented(Orientation::Forward);
    let mut e2 = e.oriented(Orientation::Forward);

    if f1.is_same(f2) && brep_tool::is_closed_on_face(e, f1) {
        e2.set_orientation(Orientation::Reversed);
        tg_e2.reverse();
    } else {
        match reversed_in(e, f1) {
            None => return Ok(0),
            Some(true) => tg_e1.reverse(),
            Some(false) => {}
        }
        match reversed_in(e, f2) {
            None => return Ok(0),
            Some(true) => tg_e2.reverse(),
            Some(false) => {}
        }
    }
    let pc1 = BRepAdaptorCurve2d::new(&e1, f1)?;
    let pc2 = BRepAdaptorCurve2d::new(&e2, f2)?;
    let mut p2d1 = pc1.value(par)?;
    let mut p2d2 = pc2.value(par)?;
    let d = s1.d1(p2d1.x(), p2d1.y())?;
    let (mut du1, mut dv1) = (d.d1u, d.d1v);
    let mut ns1 = du1.crossed(&dv1);
    normalize(&mut ns1);
    if f1.orientation() == Orientation::Reversed {
        ns1.reverse();
    }
    let d = s2.d1(p2d2.x(), p2d2.y())?;
    let (mut du2, mut dv2) = (d.d1u, d.d1v);
    let mut ns2 = du2.crossed(&dv2);
    normalize(&mut ns2);
    if f2.orientation() == Orientation::Reversed {
        ns2.reverse();
    }

    let mut dint1 = ns1.crossed(&tg_e1);
    let mut dint2 = ns2.crossed(&tg_e2);
    let mut ang = ns1.cross_magnitude(&ns2);
    if ang > 0.0001 * PI {
        let mut scal = ns2.dot(&dint1);
        if scal <= 0.0 {
            ns2.reverse();
            *or2 = Orientation::Reversed;
        }
        scal = ns1.dot(&dint2);
        if scal <= 0.0 {
            ns1.reverse();
            *or1 = Orientation::Reversed;
        }
    } else {
        // the faces are locally tangent - this is fake!
        if dint1.dot(&dint2) < 0.0 {
            // This is a forgotten regularity
            let toward = |d1: Vec3, d2: Vec3, dint: &Vec3| -> Vec3 {
                d1.added(&if d1.dot(dint) < 0.0 { d2.reversed() } else { d2 })
            };
            let d = s1.d2(p2d1.x(), p2d1.y())?;
            du1 = toward(d.d1u, d.d2u, &dint1);
            dv1 = toward(d.d1v, d.d2v, &dint1);
            ns1 = du1.crossed(&dv1);
            normalize(&mut ns1);
            if f1.orientation() == Orientation::Reversed {
                ns1.reverse();
            }
            let d = s2.d2(p2d2.x(), p2d2.y())?;
            du2 = toward(d.d1u, d.d2u, &dint2);
            dv2 = toward(d.d1v, d.d2v, &dint2);
            ns2 = du2.crossed(&dv2);
            normalize(&mut ns2);
            if f2.orientation() == Orientation::Reversed {
                ns2.reverse();
            }

            dint1 = ns1.crossed(&tg_e1);
            dint2 = ns2.crossed(&tg_e2);
            ang = ns1.cross_magnitude(&ns2);
            if ang > 0.0001 * PI {
                let mut scal = ns2.dot(&dint1);
                if scal <= 0.0 {
                    ns2.reverse();
                    *or2 = Orientation::Reversed;
                }
                scal = ns1.dot(&dint2);
                if scal <= 0.0 {
                    ns1.reverse();
                    *or1 = Orientation::Reversed;
                }
            } else {
                // This 10 shows that the face at end is in the extension of one of two base faces
                return Ok(10);
            }
        } else {
            // here it turns back, the points are taken in faces
            // neither too close nor too far as much as possible.
            let (mut u, mut v) = (0.0, 0.0);
            coefficient(&dint1, &du1, &dv1, &mut u, &mut v)?;
            p2d1.set_x(p2d1.x() + u);
            p2d1.set_y(p2d1.y() + v);
            coefficient(&dint1, &du2, &dv2, &mut u, &mut v)?;
            p2d2.set_x(p2d2.x() + u);
            p2d2.set_y(p2d2.y() + v);
            let d1 = s1.d1(p2d1.x(), p2d1.y())?;
            ns1 = d1.d1u.crossed(&d1.d1v);
            if f1.orientation() == Orientation::Reversed {
                ns1.reverse();
            }
            let d2 = s2.d1(p2d2.x(), p2d2.y())?;
            ns2 = d2.d1u.crossed(&d2.d1v);
            if f2.orientation() == Orientation::Reversed {
                ns2.reverse();
            }
            let vref = Vec3::from_points(&d1.p, &d2.p);
            if ns1.dot(&vref) < 0.0 {
                *or1 = Orientation::Reversed;
            }
            if ns2.dot(&vref) > 0.0 {
                *or2 = Orientation::Reversed;
            }
        }
    }

    let mut choix_conge = if *or1 == Orientation::Forward {
        if *or2 == Orientation::Forward {
            1
        } else {
            7
        }
    } else {
        if *or2 == Orientation::Forward {
            3
        } else {
            5
        }
    };
    if ns1.crossed(&ns2).dot(&tg_e) >= 0.0 {
        choix_conge += 1;
    }
    Ok(choix_conge)
}

/// `ChFi3d::NextSide`, ChFi3d.cxx line 537.
pub fn next_side(
    or1: &mut Orientation,
    or2: &mut Orientation,
    or_save1: Orientation,
    or_save2: Orientation,
    choix_save: i32,
) -> Result<i32> {
    if *or1 == Orientation::Forward {
        *or1 = or_save1;
    } else {
        *or1 = or_save1.reverse();
    }
    if *or2 == Orientation::Forward {
        *or2 = or_save2;
    } else {
        *or2 = or_save2.reverse();
    }

    let mut choix_conge = if *or1 == Orientation::Forward {
        if *or2 == Orientation::Forward {
            1
        } else if choix_save < 0 {
            3
        } else {
            7
        }
    } else {
        if *or2 == Orientation::Forward {
            if choix_save < 0 {
                7
            } else {
                3
            }
        } else {
            5
        }
    };
    if choix_save.abs() % 2 == 0 {
        choix_conge += 1;
    }
    Ok(choix_conge)
}

/// `ChFi3d::NextSide`, ChFi3d.cxx line 606.
pub fn next_side_of_face(or: &mut Orientation, or_save: Orientation, or_face: Orientation) -> Result<()> {
    if *or == or_face {
        *or = or_save;
    } else {
        *or = or_save.reverse();
    }
    Ok(())
}

/// `ChFi3d::SameSide`, ChFi3d.cxx line 622.
pub fn same_side(
    or: Orientation,
    or_save1: Orientation,
    or_save2: Orientation,
    or_face1: Orientation,
    or_face2: Orientation,
) -> Result<bool> {
    let o1 = if or == or_face1 { or_save1 } else { or_save1.reverse() };
    let o2 = if or == or_face2 { or_save2 } else { or_save2.reverse() };
    Ok(o1 == o2)
}

/// `Correct2dPoint`, ChFi3d.cxx line 650: moves a point on the border of a face with a free form surface a little inside.
pub fn correct2d_point(the_f: &Face, the_p2d: &mut Pnt2d) -> Result<()> {
    let mut a_bas = BRepAdaptorSurface::new(the_f, false)?;
    if a_bas.get_type().as_i32() < SurfaceType::BezierSurface.as_i32() {
        return Ok(());
    }

    const COEFF: f64 = 0.01;
    a_bas.initialize(the_f, true)?;
    let u1 = a_bas.first_u_parameter();
    let u2 = a_bas.last_u_parameter();
    let v1 = a_bas.first_v_parameter();
    let v2 = a_bas.last_v_parameter();
    if !(precision::is_infinite(u1) || precision::is_infinite(u2)) {
        let eps = f64::max(COEFF * (u2 - u1), precision::p_confusion());
        if (the_p2d.x() - u1).abs() < eps {
            the_p2d.set_x(u1 + eps);
        }
        if (the_p2d.x() - u2).abs() < eps {
            the_p2d.set_x(u2 - eps);
        }
    }
    if !(precision::is_infinite(v1) || precision::is_infinite(v2)) {
        let eps = f64::max(COEFF * (v2 - v1), precision::p_confusion());
        if (the_p2d.y() - v1).abs() < eps {
            the_p2d.set_y(v1 + eps);
        }
        if (the_p2d.y() - v2).abs() < eps {
            the_p2d.set_y(v2 - eps);
        }
    }
    Ok(())
}
