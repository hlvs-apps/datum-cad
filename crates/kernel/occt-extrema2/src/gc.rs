// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! gce_MakeCirc through three points (TKGeomBase/gce/gce_MakeCirc.cxx) and GC_MakeArcOfCircle
//! (TKGeomBase/GC/GC_MakeArcOfCircle.cxx).

use crate::ext_elc::ExtElC;
use crate::{Error, Result};
use occt_geom::{Circle, HCurve, TrimmedCurve};
use occt_gp::precision::REAL_LAST;
use occt_gp::{elclib, gp, Ax1, Ax2, Circ, Dir, Lin, Pnt, Vec3, XYZ};

/// gce_ErrorType: why there is no circle.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GceError {
    ConfusedPoints,
    ColinearPoints,
    IntersectionError,
}

fn dir(v: XYZ) -> Dir {
    Dir::from_xyz_no_check(v)
}

fn middle(a: &Pnt, b: &Pnt) -> Pnt {
    Pnt((a.xyz() + b.xyz()).divided(2.))
}

/// The point between the nearest points of two lines, none when they are parallel.
fn meeting_point(l1: &Lin, l2: &Lin) -> Option<Pnt> {
    let ext = ExtElC::lin_lin(l1, l2);
    if !ext.done || ext.parallel {
        return None;
    }
    let mut least = REAL_LAST;
    let mut at = None;
    for ((a, b), d) in ext.pts.iter().zip(&ext.sq) {
        if *d < least {
            least = *d;
            at = Some(middle(&a.value(), &b.value()));
        }
    }
    at
}

fn circ(center: Pnt, axis: Dir, x: Dir, radius: f64) -> Result<Circ> {
    Ok(Circ::new(Ax2::new(center, axis, x)?, radius)?)
}

/// gce_MakeCirc(P1, P2, P3)
pub fn make_circ(p1: &Pnt, p2: &Pnt, p3: &Pnt) -> Result<std::result::Result<Circ, GceError>> {
    let least = gp::resolution();
    let (d1, d2, d3) = (p1.distance(p2), p1.distance(p3), p2.distance(p3));
    if d1 < least && d2 < least && d3 < least {
        return Ok(Ok(circ(*p1, Dir::DX, Dir::DZ, 0.)?));
    }
    if d1 < least || d2 < least {
        return Ok(Err(GceError::ConfusedPoints));
    }
    let dir1 = dir(p2.xyz() - p1.xyz());
    let v2 = Vec3(p3.xyz() - p2.xyz());
    if Lin::new(Ax1::new(*p1, dir1)).distance(p3) < least {
        return Ok(Err(GceError::ColinearPoints));
    }
    let v3 = Vec3(dir1.xyz()).crossed(&v2);
    if v3.square_magnitude() < least {
        return Ok(Err(GceError::ColinearPoints));
    }
    let dir3 = dir(v3.xyz());
    let l1 = Lin::new(Ax1::new(middle(p1, p2), dir(dir1.xyz().crossed(dir3.xyz()))));
    let l2 = Lin::new(Ax1::new(middle(p3, p2), dir(v2.crossed(&Vec3(dir3.xyz())).xyz())));
    let Some(center) = meeting_point(&l1, &l2) else {
        return Ok(Err(GceError::IntersectionError));
    };
    let (d1, d2, d3) = (p1.distance(&center), p2.distance(&center), p3.distance(&center));
    if d1 < least {
        return Ok(Ok(circ(center, Dir::DX, Dir::DZ, 0.)?));
    }
    Ok(Ok(circ(center, dir3, dir(p1.xyz() - center.xyz()), (d1 + d2 + d3) / 3.)?))
}

/// GC_MakeArcOfCircle
pub struct MakeArcOfCircle(std::result::Result<HCurve, GceError>);

impl MakeArcOfCircle {
    fn trimmed(c: Circ, first: f64, last: f64, sense: bool) -> Result<Self> {
        let circle: HCurve = HCurve::new(Circle::from_circ(&c).into());
        Ok(MakeArcOfCircle(Ok(HCurve::new(TrimmedCurve::new(circle, first, last, sense, true)?.into()))))
    }

    /// GC_MakeArcOfCircle(P1, P2, P3): from P1 through P2 to P3.
    pub fn through(p1: &Pnt, p2: &Pnt, p3: &Pnt) -> Result<Self> {
        match make_circ(p1, p2, p3)? {
            Err(e) => Ok(MakeArcOfCircle(Err(e))),
            Ok(c) => {
                let last = elclib::circle_parameter(c.position(), p3);
                Self::trimmed(c, 0., last, true)
            }
        }
    }

    /// GC_MakeArcOfCircle(P1, V, P2): from P1, where the tangent is V, to P2.
    pub fn tangent(p1: &Pnt, v: &Vec3, p2: &Pnt) -> Result<Self> {
        // gce_MakeLin
        if p1.distance(p2) < gp::resolution() {
            return Ok(MakeArcOfCircle(Err(GceError::ConfusedPoints)));
        }
        let chord = dir(p2.xyz() - p1.xyz());
        let start = dir(v.xyz());
        let axis = dir(start.xyz().crossed(chord.xyz()));
        let dir1 = dir(axis.xyz().crossed(chord.xyz()));
        let half = Pnt::new((p1.x() + p2.x()) / 2., (p1.y() + p2.y()) / 2., (p1.z() + p2.z()) / 2.);
        let d = dir(start.xyz().crossed(axis.xyz()));
        let Some(center) = meeting_point(&Lin::new(Ax1::new(half, dir1)), &Lin::new(Ax1::new(*p1, d))) else {
            return Ok(MakeArcOfCircle(Err(GceError::IntersectionError)));
        };
        let c = circ(center, axis, d, (center.distance(p1) + center.distance(p2)) / 2.)?;
        let first = elclib::circle_parameter(c.position(), p1);
        let last = elclib::circle_parameter(c.position(), p2);
        Self::trimmed(c, first, last, true)
    }

    /// GC_MakeArcOfCircle(Circ, P1, P2, Sense)
    pub fn between(c: Circ, p1: &Pnt, p2: &Pnt, sense: bool) -> Result<Self> {
        let first = elclib::circle_parameter(c.position(), p1);
        let last = elclib::circle_parameter(c.position(), p2);
        Self::trimmed(c, first, last, sense)
    }

    /// GC_MakeArcOfCircle(Circ, P, Alpha, Sense)
    pub fn from_point(c: Circ, p: &Pnt, alpha: f64, sense: bool) -> Result<Self> {
        let first = elclib::circle_parameter(c.position(), p);
        Self::trimmed(c, first, alpha, sense)
    }

    /// GC_MakeArcOfCircle(Circ, Alpha1, Alpha2, Sense)
    pub fn angles(c: Circ, alpha1: f64, alpha2: f64, sense: bool) -> Result<Self> {
        Self::trimmed(c, alpha1, alpha2, sense)
    }

    /// Status: none when it is done.
    pub fn status(&self) -> Option<GceError> {
        self.0.as_ref().err().copied()
    }

    /// Value
    pub fn value(&self) -> Result<&HCurve> {
        self.0.as_ref().map_err(|_| Error::NotDone("GC_MakeArcOfCircle::Value() - no result"))
    }
}
