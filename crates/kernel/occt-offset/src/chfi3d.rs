// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `ChFi3d::DefineConnectType` and `ChFi3d::IsTangentFaces` (`TKFillet/ChFi3d/ChFi3d.cxx`), which the analysis needs.
//!
//! They are not faithful yet: `is_tangent_faces` samples the normals itself instead of using
//! `LocalAnalysis_SurfaceContinuity`, and both answer with a default where C++ throws. They belong to the crate that
//! ports
//! ChFi3d.

use occt_geom::geom2d::GeomCurve2d;
use occt_geom::{GeomAdaptorCurve, GeomAdaptorSurface};
use occt_topo::brep::{tool as bt, Continuity};
use occt_topo::{Edge, Explorer, Face, Orientation, ShapeEnum};

use crate::enums::TypeOfConcavity;

/// `BRepTools::OriEdgeInFace`
pub(crate) fn ori_edge_in_face(edge: &Edge, face: &Face) -> Orientation {
    let fwd = face.oriented(Orientation::Forward);
    let mut exp = Explorer::find(&fwd, ShapeEnum::Edge);
    while exp.more() {
        if exp.current().is_same(edge.as_shape()) {
            return exp.current().orientation();
        }
        exp.next();
    }
    edge.orientation()
}

/// Port of `ChFi3d::DefineConnectType`.
pub fn define_connect_type(edge: &Edge, f1: &Face, f2: &Face, sin_tol: f64) -> TypeOfConcavity {
    let (Some(c1), f1_u, l1_u, _) = bt::curve_on_surface(edge, f1) else {
        return TypeOfConcavity::Other;
    };
    let (Some(c2), _, _, _) = bt::curve_on_surface(edge, f2) else {
        return TypeOfConcavity::Other;
    };
    let (Some(surf1), _) = bt::surface(f1) else {
        return TypeOfConcavity::Other;
    };
    let (Some(surf2), _) = bt::surface(f2) else {
        return TypeOfConcavity::Other;
    };
    let Ok(s1) = GeomAdaptorSurface::new(&surf1) else {
        return TypeOfConcavity::Other;
    };
    let Ok(s2) = GeomAdaptorSurface::new(&surf2) else {
        return TypeOfConcavity::Other;
    };

    let (c3d_opt, _, cf, cl) = bt::curve(edge);
    let (f, l) = if c3d_opt.is_some() { (cf, cl) } else { (f1_u, l1_u) };
    let mut par_on_c = 0.5 * (f + l);
    let gp_res = occt_gp::gp::resolution();

    let mut t1 = if let Some(ref c3d) = c3d_opt {
        let Ok(ca) = GeomAdaptorCurve::with_bounds(c3d, f, l) else {
            return TypeOfConcavity::Other;
        };
        let mut d = ca.dn(par_on_c, 1).unwrap_or_default();
        if d.square_magnitude() <= gp_res {
            par_on_c = f + 0.3090169943749474 * (l - f); // golden ratio intermediate point
            d = ca.dn(par_on_c, 1).unwrap_or_default();
        }
        d
    } else {
        // Fallback: compute edge tangent from pcurve on surface 1.
        let Ok(p1) = c1.d1(par_on_c) else {
            return TypeOfConcavity::Other;
        };
        let Ok(s1d) = s1.d1(p1.p.x(), p1.p.y()) else {
            return TypeOfConcavity::Other;
        };
        s1d.d1u.multiplied(p1.d1.x()).added(&s1d.d1v.multiplied(p1.d1.y()))
    };

    if t1.square_magnitude() > gp_res {
        let _ = t1.normalize();
    }
    if ori_edge_in_face(edge, f1) == Orientation::Reversed {
        t1.reverse();
    }
    if f1.orientation() == Orientation::Reversed {
        t1.reverse();
    }

    let Ok(p1) = c1.value(par_on_c) else {
        return TypeOfConcavity::Other;
    };
    let Ok(d1) = s1.d1(p1.x(), p1.y()) else {
        return TypeOfConcavity::Other;
    };
    let mut dn1 = d1.d1u.crossed(&d1.d1v);
    if f1.orientation() == Orientation::Reversed {
        dn1.reverse();
    }

    let Ok(p2) = c2.value(par_on_c) else {
        return TypeOfConcavity::Other;
    };
    let Ok(d2) = s2.d1(p2.x(), p2.y()) else {
        return TypeOfConcavity::Other;
    };
    let mut dn2 = d2.d1u.crossed(&d2.d1v);
    if f2.orientation() == Orientation::Reversed {
        dn2.reverse();
    }

    if dn1.square_magnitude() <= gp_res || dn2.square_magnitude() <= gp_res {
        return TypeOfConcavity::Other;
    }
    let _ = dn1.normalize();
    let _ = dn2.normalize();

    let mut pro_vec = dn1.crossed(&dn2);
    let norm_pro = pro_vec.magnitude();
    if norm_pro < sin_tol {
        if dn1.dot(&dn2) > 0.0 {
            TypeOfConcavity::Tangential
        } else {
            TypeOfConcavity::Convex
        }
    } else {
        if norm_pro > gp_res {
            pro_vec.divide(norm_pro);
        }
        if t1.dot(&pro_vec) > 0.0 {
            TypeOfConcavity::Convex
        } else {
            TypeOfConcavity::Concave
        }
    }
}

/// Port of `ChFi3d::IsTangentFaces` (G1 order check).
pub fn is_tangent_faces(edge: &Edge, f1: &Face, f2: &Face) -> bool {
    if !matches!(bt::continuity_faces(edge, f1, f2), Continuity::C0) {
        return true;
    }
    let (Some(c1), first, last, _) = bt::curve_on_surface(edge, f1) else {
        return false;
    };
    let e2 = if f1.is_same(f2.as_shape()) {
        edge.reversed()
    } else {
        edge.clone()
    };
    let (Some(c2), _, _, _) = bt::curve_on_surface(&e2, f2) else {
        return false;
    };
    let (Some(surf1), _) = bt::surface(f1) else {
        return false;
    };
    let (Some(surf2), _) = bt::surface(f2) else {
        return false;
    };
    let (Ok(s1), Ok(s2)) = (GeomAdaptorSurface::new(&surf1), GeomAdaptorSurface::new(&surf2))
    else {
        return false;
    };

    let tol_c0 = (0.001f64).max(1.5 * bt::tolerance_edge(edge));
    let ang_tol = 0.01f64;
    let nb_samples = 23;
    let delta = (last - first) / ((nb_samples - 1) as f64);
    let mut nb_valid = 0usize;
    let gp_res = occt_gp::gp::resolution();

    for i in 0..nb_samples {
        let u = if i + 1 == nb_samples {
            last
        } else {
            first + (i as f64) * delta
        };
        let (Ok(p1), Ok(p2)) = (c1.value(u), c2.value(u)) else {
            continue;
        };
        let (Ok(d1), Ok(d2)) = (s1.d1(p1.x(), p1.y()), s2.d1(p2.x(), p2.y())) else {
            continue;
        };
        if d1.p.distance(&d2.p) > tol_c0 {
            return false;
        }
        let mut n1 = d1.d1u.crossed(&d1.d1v);
        let mut n2 = d2.d1u.crossed(&d2.d1v);
        if n1.square_magnitude() <= gp_res || n2.square_magnitude() <= gp_res {
            continue;
        }
        let _ = n1.normalize();
        let _ = n2.normalize();
        nb_valid += 1;
        let sin_ang = n1.crossed(&n2).magnitude();
        if sin_ang > ang_tol.sin() || n1.dot(&n2) < 0.0 {
            return false;
        }
    }

    nb_valid >= nb_samples / 2
}
