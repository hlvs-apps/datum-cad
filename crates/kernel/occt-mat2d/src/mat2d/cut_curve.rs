// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! MAT2d_CutCurve: a curve is cut at the extrema of its curvature and at its points of inflexion.

use occt_geom::geom2d::{GeomCurve2d, HCurve2d, TrimmedCurve2d};
use occt_gp::precision;

use crate::cur_and_inf2d::CurAndInf2d;
use crate::Result;

/// MAT2d_CutCurve::Perform: the parts of the curve; none when it stays whole (UnModified).
pub fn cut_curve(c: &HCurve2d) -> Result<Vec<TrimmedCurve2d>> {
    const P_TOL: f64 = precision::p_confusion() * 10.;
    const TOL: f64 = precision::confusion() * 10.;
    let mut curves = Vec::new();
    let sommets = CurAndInf2d::perform(c)?;
    if !sommets.is_done() || sommets.is_empty() {
        return Ok(curves);
    }
    let mut uf = c.first_parameter();
    let ul = c.last_parameter();
    let mut pf = c.d0(uf)?;
    let pl = c.d0(ul)?;
    for &(uc, _) in sommets.points() {
        let pc = c.d0(uc)?;
        if uc - uf > P_TOL && pc.distance(&pf) > TOL {
            if ul - uc < P_TOL || pl.distance(&pc) < TOL {
                break;
            }
            curves.push(TrimmedCurve2d::with_defaults(c.clone(), uf, uc)?);
            uf = uc;
            pf = pc;
        }
    }
    if !curves.is_empty() {
        curves.push(TrimmedCurve2d::with_defaults(c.clone(), uf, ul)?);
    }
    Ok(curves)
}
