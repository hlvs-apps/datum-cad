// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `ChFi3d::DefineConnectType` and `ChFi3d::IsTangentFaces` (`TKFillet/ChFi3d/ChFi3d.cxx`), which the analysis needs,
//! and the function of `TopOpeBRepTool_TOOL.cxx` (`TKBool`) they call. They belong to the crates that port ChFi3d and
//! TopOpeBRepTool.

use occt_brepadaptor::{BRepAdaptorCurve, BRepAdaptorSurface};
use occt_brepbuilder2::local_analysis::{Limits, StatusErrorType, SurfaceContinuity};
use occt_bopds::AlgoTools2D;
use occt_extrema2::int_cs::curves_face::topol_nb_samples;
use occt_geom::geom2d::{GeomCurve2d, HCurve2d};
use occt_geom::{GeomSurface, HSurface, Shape as Cont, SurfaceType};
use occt_gp::{precision, Dir, Pnt2d, Vec3};
use occt_topo::brep::{tool as bt, Continuity};
use occt_topo::{topods, Edge, Explorer, Face, Orientation, ShapeEnum};

use crate::enums::TypeOfConcavity;
use crate::error::{Error, Result};

/// `BRepTools::OriEdgeInFace`
pub fn ori_edge_in_face(edge: &Edge, face: &Face) -> Result<Orientation> {
    Explorer::find(&face.oriented(Orientation::Forward), ShapeEnum::Edge)
        .find(|e| e.is_same(edge))
        .map(|e| e.orientation())
        .ok_or(Error::Construction("BRepTools::OriEdgeInFace"))
}

/// `Correct2dPoint`: moves a point on the border of a face with a free form surface a little inside.
fn correct_2d_point(the_f: &Face, the_p2d: &mut Pnt2d) -> Result<()> {
    if matches!(
        BRepAdaptorSurface::new(the_f, false)?.get_type(),
        SurfaceType::Plane | SurfaceType::Cylinder | SurfaceType::Cone | SurfaceType::Sphere | SurfaceType::Torus
    ) {
        return Ok(());
    }
    const COEFF: f64 = 0.01;
    let a_bas = BRepAdaptorSurface::new(the_f, true)?;
    let inside = |x: &mut f64, x1: f64, x2: f64| {
        if precision::is_infinite(x1) || precision::is_infinite(x2) {
            return;
        }
        let eps = (COEFF * (x2 - x1)).max(precision::p_confusion());
        if (*x - x1).abs() < eps {
            *x = x1 + eps;
        }
        if (*x - x2).abs() < eps {
            *x = x2 - eps;
        }
    };
    let (mut x, mut y) = (the_p2d.x(), the_p2d.y());
    inside(&mut x, a_bas.first_u_parameter(), a_bas.last_u_parameter());
    inside(&mut y, a_bas.first_v_parameter(), a_bas.last_v_parameter());
    *the_p2d = Pnt2d::new(x, y);
    Ok(())
}

/// `ChFi3d::DefineConnectType`: how the faces meet in the middle of the edge. `sin_tol`: up to which sine of the angle
/// between the normals they are tangent. C++ default: `correct_point` = true.
pub fn define_connect_type(
    e: &Edge,
    f1: &Face,
    f2: &Face,
    sin_tol: f64,
    correct_point: bool,
) -> Result<TypeOfConcavity> {
    const NULL: Error = Error::NullObject("ChFi3d::DefineConnectType");
    let s1 = bt::surface_transformed(f1)?.ok_or(NULL)?;
    let s2 = bt::surface_transformed(f2)?.ok_or(NULL)?;
    let c1 = bt::curve_on_surface(e, f1).0;
    // A seam: the other pcurve.
    let ee = if f1.is_same(f2) { e.reversed() } else { e.clone() };
    let c2 = bt::curve_on_surface(&ee, f2).0;
    let (Some(c1), Some(c2)) = (c1, c2) else {
        return Ok(TypeOfConcavity::Other);
    };

    let c = BRepAdaptorCurve::new(e)?;
    let (f, l) = (c.first_parameter(), c.last_parameter());
    let mut par_on_c = 0.5 * (f + l);
    let mut t1 = c.dn(par_on_c, 1)?;
    let resolution = occt_gp::gp::resolution();
    if t1.square_magnitude() <= resolution {
        par_on_c = AlgoTools2D::intermediate_point(f, l);
        t1 = c.dn(par_on_c, 1)?;
    }
    if t1.square_magnitude() > resolution {
        t1.normalize()?;
    }
    if ori_edge_in_face(e, f1)? == Orientation::Reversed {
        t1.reverse();
    }
    if f1.orientation() == Orientation::Reversed {
        t1.reverse();
    }

    // The normal, not a number where there is none: gp_Vec::Normalize does not test in the release build.
    let normal = |f: &Face, s: &HSurface, c: &HCurve2d| -> Result<Vec3> {
        let mut p = c.value(par_on_c)?;
        if correct_point {
            correct_2d_point(f, &mut p)?;
        }
        let d = s.d1(p.x(), p.y())?;
        let mut dn = d.d1u.crossed(&d.d1v);
        if f.orientation() == Orientation::Reversed {
            dn.reverse();
        }
        dn.divide(dn.magnitude());
        Ok(dn)
    };
    let dn1 = normal(f1, &s1, &c1)?;
    let dn2 = normal(f2, &s2, &c2)?;
    let mut pro_vec = dn1.crossed(&dn2);
    let norm_pro_vec = pro_vec.magnitude();
    if norm_pro_vec < sin_tol {
        return Ok(if dn1.dot(&dn2) > 0.0 { TypeOfConcavity::Tangential } else { TypeOfConcavity::Convex });
    }
    if norm_pro_vec > resolution {
        pro_vec.divide(norm_pro_vec);
    }
    Ok(if t1.dot(&pro_vec) > 0.0 { TypeOfConcavity::Convex } else { TypeOfConcavity::Concave })
}

/// The two pcurves of the edge between two faces, their range, and the two surfaces. Nothing when one is missing.
pub struct EdgeOnFaces {
    pub c2d1: HCurve2d,
    pub c2d2: HCurve2d,
    pub first: f64,
    pub last: f64,
    pub surf1: HSurface,
    pub surf2: HSurface,
}

impl EdgeOnFaces {
    /// `IsTangentFaces` and `CheckMixedContinuity` begin with this.
    pub fn new(the_edge: &Edge, the_face1: &Face, the_face2: &Face) -> Result<Option<Self>> {
        let one;
        let two;
        if !the_face1.is_same(the_face2)
            && bt::is_closed_on_face(the_edge, the_face1)
            && bt::is_closed_on_face(the_edge, the_face2)
        {
            // A seam of both faces: the edge as it stands in the first face, and turned round in the second.
            let a_face1 = the_face1.oriented(Orientation::Forward);
            let Some(an_edge) = Explorer::find(&a_face1, ShapeEnum::Edge).find(|e| e.is_same(the_edge)) else {
                return Ok(None);
            };
            let an_edge = topods::edge(&an_edge)?;
            one = bt::curve_on_surface(&an_edge, &a_face1);
            two = bt::curve_on_surface(&an_edge.reversed(), &the_face2.oriented(Orientation::Forward));
        } else {
            one = bt::curve_on_surface(the_edge, the_face1);
            // A seam between a face and itself: the other pcurve.
            let ee = if the_face1.is_same(the_face2) { the_edge.reversed() } else { the_edge.clone() };
            two = bt::curve_on_surface(&ee, the_face2);
        }
        let (Some(c2d1), Some(c2d2)) = (one.0, two.0) else {
            return Ok(None);
        };
        let (Some(surf1), Some(surf2)) = (bt::surface_transformed(the_face1)?, bt::surface_transformed(the_face2)?)
        else {
            return Ok(None);
        };
        Ok(Some(Self { c2d1, c2d2, first: two.1, last: two.2, surf1, surf2 }))
    }

    /// The continuity of the surfaces at a parameter of the edge.
    pub fn continuity(&self, par: f64, order: Cont, tol_c0: f64, ang_tol: f64) -> Result<SurfaceContinuity> {
        let limits = Limits {
            eps_nul: 0.001,
            eps_c0: tol_c0,
            eps_c1: ang_tol,
            eps_c2: ang_tol,
            eps_g1: ang_tol,
            ..Limits::default()
        };
        Ok(SurfaceContinuity::on_curves(&self.c2d1, &self.c2d2, par, &self.surf1, &self.surf2, order, limits)?)
    }
}

/// `ChFi3d::IsTangentFaces`: whether the faces go on into each other along the whole edge. C++ default: `the_order` = G1.
pub fn is_tangent_faces(the_edge: &Edge, the_face1: &Face, the_face2: &Face, the_order: Cont) -> Result<bool> {
    if the_order == Cont::G1 && bt::continuity_faces(the_edge, the_face1, the_face2) != Continuity::C0 {
        return Ok(true);
    }
    let tol_c0 = f64::max(0.001, 1.5 * bt::tolerance_edge(the_edge));
    let Some(on) = EdgeOnFaces::new(the_edge, the_face1, the_face2)? else {
        return Ok(false);
    };
    let nb_samples = |f: &Face| -> Result<i32> {
        let (nb_u, nb_v) = topol_nb_samples(&BRepAdaptorSurface::new(f, true)?.to_surface())?;
        Ok(nb_u * nb_v)
    };
    let a_nb_samples = nb_samples(the_face1)?.max(nb_samples(the_face2)?);
    let a_delta = (on.last - on.first) / f64::from(a_nb_samples - 1);
    let mut nb_not_done = 0;
    let mut a_par = on.first;
    for i in 1..=a_nb_samples {
        if i == a_nb_samples {
            a_par = on.last;
        }
        let a_cont = on.continuity(a_par, the_order, tol_c0, 0.1)?;
        a_par += a_delta;
        if !a_cont.is_done() {
            if !(the_order == Cont::C2 && a_cont.status_error() == Some(StatusErrorType::NullSecondDerivative)) {
                nb_not_done += 1;
            }
            continue;
        }
        if !(if the_order == Cont::G1 { a_cont.is_g1()? } else { a_cont.is_g2()? }) {
            return Ok(false);
        }
    }
    if nb_not_done == a_nb_samples {
        return Ok(false);
    }

    // The faces must not fold back at the edge.
    let mid_par = (on.first + on.last) / 2.0;
    let normal1 = nt(&on.c2d1.value(mid_par)?, the_face1)?;
    let normal2 = nt(&on.c2d2.value(mid_par)?, the_face2)?;
    Ok(normal1.dot(&normal2) >= 0.0)
}

/// `TopOpeBRepTool_TOOL::Nt`: the normal of the face at `uv`. Where C++ answers false, its callers above go on with the
/// direction they had, X.
fn nt(uv: &Pnt2d, f: &Face) -> Result<Dir> {
    let Some(ng) = nggeom_f(uv, f)? else {
        return Ok(Dir::default());
    };
    let n = Dir::from_vec(ng)?;
    Ok(if f.orientation() == Orientation::Reversed { n.reversed() } else { n })
}

/// `TopOpeBRepTool_TOOL::NggeomF`: the normal of the surface of the face at `uv`.
fn nggeom_f(uv: &Pnt2d, f: &Face) -> Result<Option<Vec3>> {
    let bs = BRepAdaptorSurface::new(f, true)?;
    let tol3d = bs.tolerance();
    let tolu = bs.u_resolution(tol3d);
    let tolv = bs.v_resolution(tol3d);
    let d = bs.d1(uv.x(), uv.y())?;
    let (du, dv) = (d.d1u.magnitude(), d.d1v.magnitude());
    if !(du < tolu || dv < tolv) {
        let udir = Dir::from_vec(d.d1u)?;
        let vdir = Dir::from_vec(d.d1v)?;
        return Ok(Some(Vec3::from_dir(&udir.crossed(&vdir)?)));
    }
    match bs.get_type() {
        SurfaceType::Cone => {
            if uv.x().abs() < tolu && uv.y().abs() < tolv {
                return Ok(Some(Vec3::from_dir(bs.cone()?.axis().direction()).reversed()));
            }
            if du < tolu {
                // minDUV
                let delta = (bs.last_v_parameter() - bs.first_v_parameter())
                    .min(bs.last_u_parameter() - bs.first_u_parameter())
                    * 1.0e-1;
                let mut vf = bs.first_v_parameter();
                if (vf - uv.y()).abs() < tolu {
                    vf += delta;
                } else {
                    vf -= delta;
                }
                let d = bs.d1(uv.x(), vf)?;
                return Ok(Some(d.d1u.crossed(&d.d1v)));
            }
        }
        SurfaceType::Sphere => {
            let pisur2 = std::f64::consts::PI * 0.5;
            if (uv.y() - pisur2).abs() < tolv || (uv.y() + pisur2).abs() < tolv {
                let center = *bs.sphere()?.location();
                return Ok(Some(Vec3::from_points(&center, &bs.d0(uv.x(), uv.y())?)));
            }
        }
        _ => {}
    }
    Ok(None)
}
