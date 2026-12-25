// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Ports of `GeomLib::Inertia`, `GeomLib::AxeOfInertia` and `GeomLib_IsPlanarSurface`.

use std::f64::consts::PI;
use std::sync::Arc;

use occt_geom::{Curve, CurveType, GeomAdaptorCurve, GeomAdaptorSurface, GeomCurve, GeomSurface, HSurface, Shape, SurfaceType};
use occt_gp::precision::{confusion, REAL_SMALL};
use occt_gp::{Ax2, Ax3, Dir, Pln, Pnt, XYZ};
use occt_math::linalg::Jacobi;
use occt_math::Matrix;

use crate::Result;

/// `GeomLib::Inertia`: the barycentre, two main directions and the three extents, the largest first.
pub fn inertia(points: &[Pnt]) -> Result<(Pnt, Dir, Dir, f64, f64, f64)> {
    let nb = points.len();
    let mut gb = XYZ::new(0.0, 0.0, 0.0);
    for p in points {
        gb += p.xyz();
    }
    gb.divide(nb as f64);

    let mut m = Matrix::new(1, 3, 1, 3);
    m.init(0.0);
    for p in points {
        let mut diff = XYZ::default();
        diff.set_linear_form_a1_xyz2(-1.0, p.xyz(), gb);
        *m.value_mut(1, 1) += diff.x() * diff.x();
        *m.value_mut(2, 2) += diff.y() * diff.y();
        *m.value_mut(3, 3) += diff.z() * diff.z();
        *m.value_mut(1, 2) += diff.x() * diff.y();
        *m.value_mut(1, 3) += diff.x() * diff.z();
        *m.value_mut(2, 3) += diff.y() * diff.z();
    }
    *m.value_mut(2, 1) = m.value(1, 2);
    *m.value_mut(3, 1) = m.value(1, 3);
    *m.value_mut(3, 2) = m.value(2, 3);
    m.divide(nb as f64)?;

    let j = Jacobi::new(&m)?;
    let vals = j.values()?;
    let n1 = vals.value(1);
    let n2 = vals.value(2);
    let n3 = vals.value(3);

    let r1 = n1.min(n2).min(n3);
    let (m1, m2, m3) = if r1 == n1 {
        let r2 = n2.min(n3);
        if r2 == n2 { (1, 2, 3) } else { (1, 3, 2) }
    } else if r1 == n2 {
        let r2 = n1.min(n3);
        if r2 == n1 { (2, 1, 3) } else { (2, 3, 1) }
    } else {
        let r2 = n1.min(n2);
        if r2 == n1 { (3, 1, 2) } else { (3, 2, 1) }
    };

    let v2 = j.vector(m2)?;
    let v3 = j.vector(m3)?;
    let bary = Pnt::from_xyz(gb);
    let xdir = Dir::new(v3.value(1), v3.value(2), v3.value(3))?;
    let ydir = Dir::new(v2.value(1), v2.value(2), v2.value(3))?;
    let zgap = vals.value(m1).abs().sqrt();
    let ygap = vals.value(m2).abs().sqrt();
    let xgap = vals.value(m3).abs().sqrt();
    Ok((bary, xdir, ydir, xgap, ygap, zgap))
}

/// `GeomLib::AxeOfInertia`: the frame of the points, and whether they lie on one line.
pub fn axe_of_inertia(points: &[Pnt], tol: f64) -> Result<(Ax2, bool)> {
    let (bary, ox, mut oy, _gx, gy, _gz) = inertia(points)?;
    let is_singular = if gy * points.len() as f64 <= tol {
        let axe = Ax2::from_pnt_dir(bary, ox);
        oy = *axe.x_direction();
        true
    } else {
        false
    };
    let oz = ox.crossed(&oy)?;
    let axe = Ax2::new(bary, oz, ox)?;
    Ok((axe, is_singular))
}

/// The plane of points that lie in one within `tol`, turned as the surface runs.
fn plane_of_points(poles: &[Pnt], tol: f64, s: &HSurface) -> Result<Option<Pln>> {
    let (bary, mut dx, mut dy, _gx, gy, gz) = inertia(poles)?;
    if !(gz < tol && gy > confusion()) {
        return Ok(None);
    }
    let (umin, umax, vmin, vmax) = s.bounds();
    let d = s.d1((umin + umax) / 2.0, (vmin + vmax) / 2.0)?;
    if !(d.d1u.square_magnitude() > REAL_SMALL && d.d1v.square_magnitude() > REAL_SMALL) {
        return Ok(None);
    }
    // DX as close as possible to DU.
    let du = Dir::from_vec(d.d1u)?;
    let mut angle1 = du.angle(&dx);
    let mut angle2 = du.angle(&dy);
    if angle1 > PI / 2.0 {
        angle1 = PI - angle1;
    }
    if angle2 > PI / 2.0 {
        angle2 = PI - angle2;
    }
    if angle2 < angle1 {
        std::mem::swap(&mut dx, &mut dy);
    }
    if dx.angle(&du) > PI / 2.0 {
        dx = dx.reversed();
    }
    if dy.angle(&Dir::from_vec(d.d1v)?) > PI / 2.0 {
        dy = dy.reversed();
    }
    let mut plan = Pln::new(Ax3::new(bary, dx.crossed(&dy)?, dx)?);
    plan.set_location(bary);
    Ok(Some(plan))
}

/// Do points along the curve lie in the plane?
fn curve_in_plane(c: Curve, plan: &Pln, tol: f64) -> Result<bool> {
    let h = Arc::new(c);
    let ac = GeomAdaptorCurve::new(&h)?;
    let nb = match ac.get_type() {
        CurveType::Line => 2,
        CurveType::Circle => 3,
        CurveType::Ellipse | CurveType::Hyperbola | CurveType::Parabola => 5,
        CurveType::BezierCurve | CurveType::BSplineCurve => ac.nb_poles()?,
        _ => 8 + 3 * ac.nb_intervals(Shape::CN)?,
    };
    let f = ac.first_parameter();
    let du = (ac.last_parameter() - f) / f64::from(nb - 1);
    for ii in 1..=nb {
        if !(plan.distance(&h.value(f64::from(ii - 1) * du + f)?) < tol) {
            return Ok(false);
        }
    }
    Ok(true)
}

/// `GeomLib_IsPlanarSurface`: the plane of a surface that is one within `tol`.
pub fn planar_surface(s: &HSurface, tol: f64) -> Result<Option<Pln>> {
    let a = GeomAdaptorSurface::new(s)?;
    let (umin, umax, vmin, vmax) = s.bounds();
    let middle = || -> Result<_> {
        let mut d = s.d1((umin + umax) / 2.0, (vmin + vmax) / 2.0)?;
        if d.d1u.magnitude() <= REAL_SMALL || d.d1v.magnitude() <= REAL_SMALL {
            let new_u = (umin + umax) / 2.0 + (umax - umin) * 0.1;
            let new_v = (vmin + vmax) / 2.0 + (vmax - vmin) * 0.1;
            d = s.d1(new_u, new_v)?;
        }
        Ok(d)
    };
    match a.get_type() {
        SurfaceType::Plane => Ok(Some(a.plane()?)),
        SurfaceType::Cylinder | SurfaceType::Cone | SurfaceType::Sphere | SurfaceType::Torus => Ok(None),
        SurfaceType::SurfaceOfRevolution => {
            let mut dir = *a.axe_of_revolution()?.direction();
            let d = middle()?;
            let dn = d.d1u.crossed(&d.d1v);
            if dn.magnitude() > 1.0e-7 {
                let mut angle = dir.angle(&Dir::from_vec(dn)?);
                if angle > PI / 2.0 {
                    angle = PI - angle;
                    dir = dir.reversed();
                }
                if !(angle < 0.1) {
                    return Ok(None);
                }
            }
            let mut axe = Ax3::from_pnt_dir(d.p, dir);
            axe.set_x_direction(&Dir::from_vec(d.d1u)?)?;
            let mut plan = Pln::new(axe);
            plan.set_location(d.p);
            Ok(curve_in_plane(s.u_iso(umin)?, &plan, tol)?.then_some(plan))
        }
        SurfaceType::SurfaceOfExtrusion => {
            let d = middle()?;
            let mut dn = d.d1u.crossed(&d.d1v);
            let norm = dn.magnitude();
            if !(norm > 1.0e-15) {
                return Ok(None);
            }
            dn.divide(norm);
            let dn = Dir::from_vec(dn)?;
            if !dn.is_normal(&a.direction()?, tol / (vmax - vmin)) {
                return Ok(None);
            }
            let mut plan = Pln::new(Ax3::new(d.p, dn, Dir::from_vec(d.d1u)?)?);
            plan.set_location(d.p);
            Ok(curve_in_plane(s.v_iso((vmin + vmax) / 2.0)?, &plan, tol)?.then_some(plan))
        }
        _ => {
            let nb_u = 8 + 3 * a.nb_u_intervals(Shape::CN)?;
            let nb_v = 8 + 3 * a.nb_v_intervals(Shape::CN)?;
            let du = (umax - umin) / f64::from(nb_u - 1);
            let dv = (vmax - vmin) / f64::from(nb_v - 1);
            let mut pnts = Vec::with_capacity((nb_u * nb_v) as usize);
            for ii in 0..nb_u {
                let u = umin + du * f64::from(ii);
                for jj in 0..nb_v {
                    pnts.push(s.d0(u, vmin + dv * f64::from(jj))?);
                }
            }
            plane_of_points(&pnts, tol, s)
        }
    }
}
