// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The adaptors as curves of GCPnts.

use crate::{Curve2dAdaptor, CurveAdaptor};

fn bezier(c: &Curve2dAdaptor) -> occt_extrema::Result<&occt_geom::geom2d::BezierCurve2d> {
    Ok(c.bezier()?)
}
fn bspline(c: &Curve2dAdaptor) -> occt_extrema::Result<&occt_geom::geom2d::BSplineCurve2d> {
    Ok(c.bspline()?)
}

occt_extrema::gc_curve_3d!(CurveAdaptor, |c, r| Ok(CurveAdaptor::resolution(c, r)?));
occt_extrema::gc_curve_2d!(Curve2dAdaptor, bezier, bspline);
