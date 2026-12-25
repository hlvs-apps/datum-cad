// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! What the offset algorithms need of the packages gce and GC of TKGeomBase.

use std::sync::Arc;

use occt_geom::geom2d::{Curve2d, HCurve2d, Line2d};
use occt_gp::{gp, Ax2, Ax3, Cone, Dir, Dir2d, Lin2d, Pnt, Pnt2d};

use crate::error::{Error, Result};

/// `GC_MakeLine2d`: the line from `p1` through `p2`. `NullObject` when the points coincide: C++ hands out a null handle,
/// which its callers use.
pub fn make_line2d(p1: Pnt2d, p2: Pnt2d) -> Result<HCurve2d> {
    if p1.distance(&p2) >= gp::resolution() {
        let l = Lin2d::new(p1, Dir2d::from_xy(p2.xy() - p1.xy())?);
        Ok(Arc::new(Curve2d::Line(Line2d::from_lin2d(&l))))
    } else {
        Err(Error::NullObject("GC_MakeLine2d"))
    }
}

/// `gce_MakeCone`: the cone round the line `p1`-`p2` with these radii at both points.
pub fn make_cone(p1: &Pnt, p2: &Pnt, r1: f64, r2: f64) -> Result<Cone> {
    use std::f64::consts::PI;
    let not_done = Error::NotDone("gce_MakeCone::Value() - no result");
    let dist = p1.distance(p2);
    if dist < gp::resolution() || r1 < 0.0 || r2 < 0.0 {
        return Err(not_done);
    }
    let mut angle = ((r1 - r2) / dist).atan().abs();
    if (PI / 2.0 - angle).abs() < gp::resolution() || angle.abs() < gp::resolution() {
        return Err(not_done);
    }
    let d1 = Dir::from_xyz(p2.xyz() - p1.xyz())?;
    let (x, y, z) = d1.coord();
    let d2 = if x.abs() > gp::resolution() {
        Dir::new(-y, x, 0.0)?
    } else if y.abs() > gp::resolution() {
        Dir::new(0.0, -z, y)?
    } else {
        Dir::new(z, 0.0, -x)?
    };
    if r1 > r2 {
        angle *= -1.0;
    }
    Ok(Cone::new(Ax3::from_ax2(&Ax2::new(*p1, d1, d2)?), angle, r1)?)
}
