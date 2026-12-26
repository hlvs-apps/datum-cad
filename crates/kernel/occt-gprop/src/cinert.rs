// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepGProp_Cinert and BRepGProp_EdgeTool (ModelingAlgorithms/TKTopAlgo/BRepGProp/BRepGProp_Cinert.cxx,
//! BRepGProp_EdgeTool.cxx): the linear properties of an edge by Gauss integration over each CN interval of its
//! curve.

use occt_brepadaptor::BRepAdaptorCurve;
use occt_geom::{CurveType, Shape};
use occt_gp::{gp, Mat, Pnt, XYZ};
use occt_math::integration::{gauss_points, gauss_points_max, gauss_weights};
use occt_math::vector::Vector;

use crate::gprops::GProps;
use crate::Result;

/// BRepGProp_EdgeTool::IntegrationOrder
pub fn integration_order(c: &BRepAdaptorCurve) -> Result<i32> {
    Ok(match c.get_type() {
        CurveType::Line => 2,
        CurveType::Parabola => 5,
        CurveType::BezierCurve | CurveType::BSplineCurve => 2 * c.nb_poles()? - 1,
        _ => 10,
    })
}

/// BRepGProp_Cinert(C, CLocation)
pub fn cinert(c: &BRepAdaptorCurve, loc: Pnt) -> Result<GProps> {
    let (mut dim, mut ix, mut iy, mut iz, mut ixx, mut iyy, mut izz, mut ixy, mut ixz, mut iyz) = (
        0.0f64, 0.0f64, 0.0f64, 0.0f64, 0.0f64, 0.0f64, 0.0f64, 0.0f64, 0.0f64, 0.0f64,
    );
    let mut lower = c.first_parameter();
    let mut upper = c.last_parameter();
    let order = integration_order(c)?.min(gauss_points_max());
    let mut p = Pnt::new(0., 0., 0.);
    let mut gp_ = Vector::new(1, order);
    let mut gw = Vector::new(1, order);
    gauss_points(order, &mut gp_);
    gauss_weights(order, &mut gw);
    // (OCCT asks for the intervals. Those of a spline of a high degree may hold many polynomials.)
    let ti = c.spans(Shape::CN)?;
    let mut nb_intervals = ti.len() as i32 - 1;
    let has_intervals = nb_intervals > 1;
    if !has_intervals {
        nb_intervals = 1;
    }
    let uu1 = if upper < lower { upper } else { lower };
    let uu2 = if lower < upper { upper } else { lower };
    let (xloc, yloc, zloc) = (loc.x(), loc.y(), loc.z());
    for n in 1..=nb_intervals as usize {
        if has_intervals {
            lower = if ti[n - 1] < uu1 { uu1 } else { ti[n - 1] };
            upper = if uu2 < ti[n] { uu2 } else { ti[n] };
        } else {
            lower = uu1;
            upper = uu2;
        }
        let (
            mut dl,
            mut ixl,
            mut iyl,
            mut izl,
            mut ixxl,
            mut iyyl,
            mut izzl,
            mut ixyl,
            mut ixzl,
            mut iyzl,
        ) = (
            0.0f64, 0.0f64, 0.0f64, 0.0f64, 0.0f64, 0.0f64, 0.0f64, 0.0f64, 0.0f64, 0.0f64,
        );
        let um = 0.5 * (upper + lower);
        let ur = 0.5 * (upper - lower);
        for i in 1..=order {
            let u = um + ur * gp_[i];
            let d = c.d1(u)?;
            let v1 = d.d1;
            p = d.p;
            let mut ds = v1.magnitude();
            let (mut x, mut y, mut z) = (p.x(), p.y(), p.z());
            x -= xloc;
            y -= yloc;
            z -= zloc;
            ds *= gw[i];
            dl += ds;
            ixl += x * ds;
            iyl += y * ds;
            izl += z * ds;
            ixyl += x * y * ds;
            iyzl += y * z * ds;
            ixzl += x * z * ds;
            x *= x;
            y *= y;
            z *= z;
            ixxl += (y + z) * ds;
            iyyl += (x + z) * ds;
            izzl += (x + y) * ds;
        }
        dl *= ur;
        ixl *= ur;
        iyl *= ur;
        izl *= ur;
        ixxl *= ur;
        iyyl *= ur;
        izzl *= ur;
        ixyl *= ur;
        ixzl *= ur;
        iyzl *= ur;
        dim += dl;
        ix += ixl;
        iy += iyl;
        iz += izl;
        ixx += ixxl;
        iyy += iyyl;
        izz += izzl;
        ixy += ixyl;
        ixz += ixzl;
        iyz += iyzl;
    }
    let inertia = Mat::from_cols(
        XYZ::new(ixx, -ixy, -ixz),
        XYZ::new(-ixy, iyy, -iyz),
        XYZ::new(-ixz, -iyz, izz),
    );
    // OCCT keeps the last evaluated point (absolute) as the centre of a zero-length edge.
    let g = if dim.abs() < gp::resolution() {
        p
    } else {
        Pnt::new(ix / dim, iy / dim, iz / dim)
    };
    Ok(GProps::from_parts(g, loc, dim, inertia))
}
