// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The part of GeomLProp_SLProps and LocalAnalysis_SurfaceContinuity that GeomPlate_BuildPlateSurface uses: how far two
//! surfaces are from a common curvature (GeomAbs_G2) at a point.

use crate::error::{Error, Result};
use occt_brepbuilder2::brep_lib::regularity::{compute_curvatures, cslib_normal, Curvatures};
use occt_geom::SurfD2;
use occt_gp::Dir;

/// GeomLProp_SLProps with the second derivatives.
pub(crate) struct LocalProps {
    d2: SurfD2,
    normal: Option<Dir>,
    curvatures: Option<Curvatures>,
}

impl LocalProps {
    pub fn new(d2: SurfD2, lin_tol: f64) -> LocalProps {
        // IsTangentUDefined and IsTangentVDefined: the first or the second derivative is not null.
        let tol2 = lin_tol * lin_tol;
        let tangent = |d1: f64, d2: f64| d1 > tol2 || d2 > tol2;
        let has_tangents = tangent(d2.d1u.square_magnitude(), d2.d2u.square_magnitude())
            && tangent(d2.d1v.square_magnitude(), d2.d2v.square_magnitude());
        let normal = cslib_normal(&d2.d1u, &d2.d1v, lin_tol).ok().flatten();
        let curvatures = normal
            .filter(|_| has_tangents)
            .and_then(|n| compute_curvatures(&d2.d1u, &d2.d1v, &d2.d2u, &d2.d2v, &d2.d2uv, &n).ok().flatten());
        LocalProps { d2, normal, curvatures }
    }
}

/// C0Value, G1Angle and G2CurvatureGap of LocalAnalysis_SurfaceContinuity.
pub(crate) struct Gaps {
    pub distance: f64,
    pub angle: f64,
    pub curvature: f64,
}

/// LocalAnalysis_SurfaceContinuity::ComputeAnalysis(Surf1, Surf2, GeomAbs_G2). StdFail_NotDone when a normal or a
/// curvature is not defined.
pub(crate) fn g2_gaps(s1: &LocalProps, s2: &LocalProps) -> Result<Gaps> {
    const NOT_DONE: Error = Error::Failure("LocalAnalysis_SurfaceContinuity: StdFail_NotDone");
    let distance = s1.d2.p.distance(&s2.d2.p);
    let (n1, n2) = (s1.normal.ok_or(NOT_DONE)?, s2.normal.ok_or(NOT_DONE)?);
    let mut angle = n1.angle(&n2);
    if angle > std::f64::consts::FRAC_PI_2 {
        angle = std::f64::consts::PI - angle;
    }
    let (c1, c2) = (s1.curvatures.as_ref().ok_or(NOT_DONE)?, s2.curvatures.as_ref().ok_or(NOT_DONE)?);
    // OCCT takes the largest curvature's direction for the smallest one's and the other way round.
    let mean = |c: &Curvatures| {
        let (a, b) = (c.dir_max, c.dir_min);
        Dir::new((a.x().abs() + b.x().abs()) / 2., (a.y().abs() + b.y().abs()) / 2., (a.z().abs() + b.z().abs()) / 2.)
    };
    let alpha = mean(c1)?.angle(&mean(c2)?);
    let eta1 = (c1.min + c1.max) / 2.;
    let eta2 = (c2.min + c2.max) / 2.;
    let zeta1 = (c1.max - c1.min) / 2.;
    let zeta2 = (c2.max - c2.min) / 2.;
    let zeta = (zeta1 + zeta2) / 2.;
    let deta = (eta1 - eta2) / 2.;
    let dzeta = (zeta1 - zeta2) / 2.;
    let (sin, cos) = occt_gp::sin_cos(alpha);
    let curvature = deta.abs() + f64::sqrt(dzeta * dzeta * cos * cos + zeta * zeta * sin * sin);
    Ok(Gaps { distance, angle, curvature })
}
