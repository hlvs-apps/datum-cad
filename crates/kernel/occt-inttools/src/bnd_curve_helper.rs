// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BndLib_Add3dCurve::Add` (`GeomBndLib_Curve`) for every kind of curve adaptor: `occt-bnd` has it for curves that
//! are no edge.

use occt_bnd::geom_bnd_lib;
use occt_bnd::BndBox;
use occt_brepadaptor::CurveAdaptor;
use occt_geom::{Curve, CurveType, GeomAdaptorCurve};
use occt_gp::{precision, Pnt};
use std::sync::Arc;

use crate::error::{Error, Result};

/// Port of `BndLib_Add3dCurve::Add(C, UMin, UMax, Tol, B)`.
pub fn add_curve_adaptor_range(c: &CurveAdaptor, u_min: f64, u_max: f64, tol: f64, b: &mut BndBox) -> Result<()> {
    if let CurveAdaptor::Geom(gac) = c {
        return Ok(geom_bnd_lib::add_curve_range(gac, u_min, u_max, tol, b)?);
    }
    let bx = match c.get_type() {
        CurveType::Line => geom_bnd_lib::line_box(&c.line()?, u_min, u_max, tol)?,
        CurveType::Circle => geom_bnd_lib::circle_arc_box(&c.circle()?, u_min, u_max, tol),
        CurveType::Ellipse => geom_bnd_lib::ellipse_arc_box(&c.ellipse()?, u_min, u_max, tol),
        CurveType::Hyperbola => geom_bnd_lib::hyperbola_box(&c.hyperbola()?, u_min, u_max, tol)?,
        CurveType::Parabola => geom_bnd_lib::parabola_box(&c.parabola()?, u_min, u_max, tol)?,
        CurveType::BezierCurve | CurveType::BSplineCurve => {
            let curve = if c.get_type() == CurveType::BezierCurve {
                Curve::Bezier(c.bezier()?)
            } else {
                Curve::BSpline(c.bspline()?)
            };
            let gac = GeomAdaptorCurve::new(&Arc::new(curve))?;
            return Ok(geom_bnd_lib::add_curve_range(&gac, u_min, u_max, tol, b)?);
        }
        _ => other_curve_box(c, u_min, u_max, tol)?,
    };
    b.add(&bx);
    Ok(())
}

/// `GeomBndLib_OtherCurve::Box`: 33 steps, widened by how far the curve leaves their chords.
fn other_curve_box(c: &CurveAdaptor, first: f64, last: f64, tol: f64) -> Result<BndBox> {
    const N: usize = 33;
    const WEAKNESS: f64 = 1.5;
    let (mut b, mut leaves) = (BndBox::new(), 0.0);
    let mut p1 = c.d0(first)?;
    b.add_pnt(&p1);
    let mut dp = last - first;
    if dp.abs() > precision::p_confusion() {
        dp /= (2 * N) as f64;
        let mut p = first;
        for _ in 0..N {
            p += dp;
            let p2 = c.d0(p)?;
            b.add_pnt(&p2);
            p += dp;
            let p3 = c.d0(p)?;
            b.add_pnt(&p3);
            leaves = f64::max(leaves, Pnt::from_xyz((p1.xyz() + p3.xyz()).divided(2.0)).distance(&p2));
            p1 = p3;
        }
    } else {
        b.add_pnt(&c.d0(last)?);
    }
    b.enlarge(WEAKNESS * leaves);
    let (x, y, z, xx, yy, zz) = b.get().map_err(|_| Error::NoSuchObject("Bnd_Box is void"))?;
    let mut out = BndBox::new();
    out.update(x, y, z, xx, yy, zz);
    out.enlarge(tol);
    Ok(out)
}
