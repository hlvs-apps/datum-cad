// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Adaptor2d_OffsetCurve: the parallel of a 2D curve. The parallels of lines and circles are lines and circles; the
//! others are shown by a Geom2dAdaptor_Curve on a Geom2d_OffsetCurve, which has the same formulas.

use std::sync::Arc;

use occt_geom::geom2d::{Circle2d, Curve2d, HCurve2d, Line2d, OffsetCurve2d};
use occt_geom::{CurveType, Geom2dAdaptorCurve};
use occt_gp::{Circ2d, Dir2d, Lin2d};

use crate::{Error, Result};

/// Adaptor2d_OffsetCurve::Line
pub fn offset_line(line: &Lin2d, offset: f64) -> Result<Lin2d> {
    let basis: HCurve2d = Arc::new(Line2d::from_lin2d(line).into());
    let parallel = OffsetCurve2d::new(basis, offset, true)?;
    let d = Geom2dAdaptorCurve::new(&Arc::new(parallel.into()))?.d1(0.)?;
    Ok(Lin2d::new(d.p, Dir2d::from_vec(&d.d1)?))
}

/// Adaptor2d_OffsetCurve::Circle
pub fn offset_circle(c1: &Circ2d, offset: f64) -> Result<Circ2d> {
    if offset == 0. {
        return Ok(*c1);
    }
    let mut axes = *c1.axis();
    let (xd, yd) = (*axes.x_direction(), *axes.y_direction());
    let crossed = xd.x() * yd.y() - xd.y() * yd.x();
    let signe = if crossed > 0. { 1. } else { -1. };
    let radius = c1.radius() + signe * offset;
    if radius > 0. {
        Ok(Circ2d::from_ax22d(&axes, radius)?)
    } else if radius < 0. {
        axes.set_x_direction(&xd.reversed());
        Ok(Circ2d::from_ax22d(&axes, -radius)?)
    } else {
        Err(Error::NoSuchObject("Adaptor2d_OffsetCurve::Circle"))
    }
}

/// Adaptor2d_OffsetCurve(Geom2dAdaptor_Curve(curve), offset, first, last)
pub fn offset_adaptor(curve: &HCurve2d, offset: f64, first: f64, last: f64) -> Result<Geom2dAdaptorCurve> {
    let basis = Geom2dAdaptorCurve::new(curve)?;
    let c: Curve2d = match basis.get_type() {
        CurveType::Line => Line2d::from_lin2d(&offset_line(&basis.line()?, offset)?).into(),
        CurveType::Circle => Circle2d::from_circ2d(&offset_circle(&basis.circle()?, offset)?).into(),
        _ => OffsetCurve2d::new(curve.clone(), offset, true)?.into(),
    };
    Ok(Geom2dAdaptorCurve::with_bounds(&Arc::new(c), first, last)?)
}
