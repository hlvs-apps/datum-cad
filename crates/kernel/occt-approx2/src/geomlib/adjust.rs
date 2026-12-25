// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! GeomLib::AdjustExtremity (TKGeomBase/GeomLib/GeomLib.cxx).

use std::sync::Arc;

use occt_bspl::plib;
use occt_convert::geom_convert::curve_to_bspline_curve;
use occt_convert::ParameterisationType;
use occt_geom::{BSplineCurve, Curve, GeomCurve, HCurve};
use occt_gp::{precision, Pnt, Vec3, XYZ};

use crate::error::{Error, Result};
use crate::plib_hermit_jacobi::hermite_coefficients;

/// GeomLib::AdjustExtremity: `curve` becomes a B-spline that starts in `p1` and ends in `p2`, with tangents along `t1`
/// and `t2`. The middle moves as little as a cubic between the two changes does.
pub fn adjust_extremity(curve: &mut HCurve, p1: &Pnt, p2: &Pnt, t1: &Vec3, t2: &Vec3) -> Result<()> {
    let mut a_in = curve_to_bspline_curve(curve, ParameterisationType::QuasiAngular)?;
    let (first, last) = (a_in.first_parameter(), a_in.last_parameter());

    // The place and the part of the derivative across the wanted tangent, at one end.
    let constraint = |t: f64, p: &Pnt, tangent: &Vec3| -> Result<[XYZ; 2]> {
        let d = a_in.d1(t)?;
        let mut vtan = *tangent;
        // gp_Vec::Normalize does not test in the release build.
        vtan.divide(vtan.magnitude());
        let dv = vtan.multiplied(vtan.dot(&d.d1)).subtracted(&d.d1);
        Ok([p.xyz().subtracted(d.p.xyz()), dv.xyz().multiplied(last - first)])
    };
    let [c1, c2] = constraint(first, p1, t1)?;
    let [c3, c4] = constraint(last, p2, t2)?;
    let constraints = [c1, c2, c3, c4];

    let mat = hermite_coefficients(0., 1., 1, 1)?.ok_or(Error::Construction("GeomLib::AdjustExtremity"))?;
    let mut coeffs = [0.0; 12];
    for jj in 0..4 {
        let mut aux = XYZ::default();
        for (ii, c) in constraints.iter().enumerate() {
            aux.set_linear_form_a1_xyz2(mat[(ii as i32 + 1, jj as i32 + 1)], *c, aux);
        }
        coeffs[3 * jj..3 * jj + 3].copy_from_slice(&[aux.x(), aux.y(), aux.z()]);
    }
    let mut poles = [0.0; 12];
    plib::coefficients_poles(3, &coeffs, None, &mut poles, None);

    // The deformation as a B-spline with the knots of the curve.
    let poles = poles.chunks_exact(3).map(|p| Pnt::new(p[0], p[1], p[2])).collect();
    let mut a_def = BSplineCurve::new(poles, vec![first, last], vec![4, 4], 3, false)?;
    if a_in.degree() < 3 {
        a_in.increase_degree(3)?;
    } else {
        a_def.increase_degree(a_in.degree())?;
    }
    for ii in 2..a_in.nb_knots() {
        a_def.insert_knot(a_in.knot(ii)?, a_in.multiplicity(ii)?, 0.0, true)?;
    }
    if a_def.nb_poles() != a_in.nb_poles() {
        return Err(Error::Construction("Inconsistent poles's number"));
    }
    for ii in 1..=a_def.nb_poles() {
        let mut p = a_in.pole(ii)?;
        p.set_xyz(p.xyz().added(a_def.pole(ii)?.xyz()));
        a_in.set_pole(ii, p)?;
    }
    *curve = Arc::new(Curve::BSpline(a_in));
    Ok(())
}
