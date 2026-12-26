// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeConstruct: curves and surfaces built for the healing of shapes.

use std::sync::Arc;

use occt_convert::geom_convert::{self, CompCurveToBSplineCurve};
use occt_convert::{geom2d_convert, ParameterisationType};
use occt_geom::geom2d::{BSplineCurve2d, TrimmedCurve2d};
use occt_approx2::approx_surface::ApproxSurface;
use occt_geom::{BSplineCurve, BSplineSurface, RectangularTrimmedSurface, Shape as Continuity, SurfaceOfRevolution, TrimmedCurve};
use occt_geomfill::geom_convert_approx::GeomConvertApproxCurve;
use occt_gp::Trsf;
use occt_projapprox::geom2d_convert_approx::ApproxCurve2dConvert;

use crate::prelude::*;
use crate::shape_analysis::ShapeAnalysisEdge;
use crate::{Error, Result};

pub mod curve;
pub mod geom_api;
pub mod make_triangulation;
pub mod project_curve_on_surface;

pub use project_curve_on_surface::ProjectCurveOnSurface;

/// GeomConvert::CurveToBSplineCurve for every curve. `occt-convert` lies below the approximation of an offset curve.
pub fn curve_to_bspline(c: &HCurve, p: ParameterisationType) -> Result<BSplineCurve> {
    let basis = if let Curve::Trimmed(t) = &**c { t.basis_curve() } else { c };
    if !matches!(&**basis, Curve::Offset(_)) {
        return Ok(geom_convert::curve_to_bspline_curve(c, p)?);
    }
    let approx = GeomConvertApproxCurve::from_curve(c, 1e-4, Continuity::C2, 16, 14)?;
    approx.into_curve().ok_or(Error::Construction("GeomConvert::CurveToBSplineCurve: an offset curve without approximation"))
}

/// Geom2dConvert::CurveToBSplineCurve for every curve.
pub fn curve_to_bspline_2d(c: &HCurve2d, p: ParameterisationType) -> Result<BSplineCurve2d> {
    let basis = if let Curve2d::Trimmed(t) = &**c { t.basis_curve() } else { c };
    if !matches!(&**basis, Curve2d::Offset(_)) {
        return Ok(geom2d_convert::curve_to_bspline_curve(c, p)?);
    }
    let approx = ApproxCurve2dConvert::from_geom(c, 1e-4, Continuity::C2, 16, 14)?;
    approx.curve().cloned().ok_or(Error::Construction("Geom2dConvert::CurveToBSplineCurve: an offset curve without approximation"))
}

/// ConvertCurveToBSpline.
pub fn convert_curve_to_bspline(c3d: &HCurve, first: f64, last: f64, tol3d: f64, continuity: Continuity, max_segments: i32, max_degree: i32) -> Result<BSplineCurve> {
    let mut max_deg = max_degree;
    match &**c3d {
        Curve::BSpline(b) => return Ok(b.clone()),
        Curve::Circle(_) | Curve::Ellipse(_) | Curve::Hyperbola(_) | Curve::Parabola(_) if max_deg > 6 => max_deg = 6,
        _ => {}
    }
    let tcurve = Arc::new(Curve::Trimmed(TrimmedCurve::new(c3d.clone(), first, last, true, true)?));
    if let Ok(approx) = GeomConvertApproxCurve::from_curve(&tcurve, tol3d, continuity, max_segments, max_deg) {
        if approx.has_result() {
            if let Some(b) = approx.into_curve() {
                return Ok(b);
            }
        }
    }
    curve_to_bspline(c3d, ParameterisationType::QuasiAngular)
}

/// ConvertCurveToBSpline of a 2D curve.
pub fn convert_curve_to_bspline_2d(c2d: &HCurve2d, first: f64, last: f64, tol2d: f64, continuity: Continuity, max_segments: i32, max_degree: i32) -> Result<BSplineCurve2d> {
    match &**c2d {
        Curve2d::BSpline(b) => Ok(b.clone()),
        Curve2d::Circle(_) | Curve2d::Ellipse(_) | Curve2d::Hyperbola(_) | Curve2d::Parabola(_) => {
            let tcurve = Arc::new(Curve2d::Trimmed(TrimmedCurve2d::new(c2d.clone(), first, last, true, true)?));
            let approx = ApproxCurve2dConvert::from_geom(&tcurve, tol2d, continuity, max_segments, max_degree)?;
            match approx.curve() {
                Some(b) if approx.has_result() => Ok(b.clone()),
                _ => curve_to_bspline_2d(&tcurve, ParameterisationType::QuasiAngular),
            }
        }
        _ => curve_to_bspline_2d(c2d, ParameterisationType::QuasiAngular),
    }
}

/// ConvertSurfaceToBSpline. When no approximation reaches the tolerance, the last one that gave a surface is taken; None
/// when there is none.
#[allow(clippy::too_many_arguments)]
pub fn convert_surface_to_bspline(surf: &HSurface, uf: f64, ul: f64, vf: f64, vl: f64, tol3d: f64, continuity: Continuity, max_segments: i32, max_degree: i32) -> Result<Option<BSplineSurface>> {
    let mut s = match &**surf {
        Surface::RectangularTrimmed(t) => t.basis_surface().clone(),
        _ => surf.clone(),
    };
    match &*s {
        Surface::Plane(_) | Surface::Cylinder(_) | Surface::Cone(_) | Surface::Sphere(_) | Surface::Torus(_) => {
            let t = RectangularTrimmedSurface::new(s.clone(), uf, ul, vf, vl, true, true)?;
            return Ok(Some(geom_convert::surface_to_bspline_surface(&Surface::RectangularTrimmed(t))?));
        }
        Surface::LinearExtrusion(extr) => {
            let cnt = if (continuity as i32) > Continuity::C2 as i32 { Continuity::C2 } else { continuity };
            let bspl = convert_curve_to_bspline(extr.basis_curve(), uf, ul, tol3d, cnt, max_segments, max_degree)?;
            let origin = s.value(uf, 0.)?;
            let shift = |v: f64| -> Result<Trsf> {
                let mut t = Trsf::new();
                t.set_translation_2p(&origin, &s.value(uf, v)?);
                Ok(t)
            };
            let (shift_f, shift_l) = (shift(vf)?, shift(vl)?);
            let nb = bspl.nb_poles();
            let mut poles = Vec::with_capacity(2 * nb as usize);
            let mut weights = Vec::with_capacity(2 * nb as usize);
            for j in 1..=nb {
                let p = bspl.pole(j)?;
                poles.extend([p.transformed(&shift_f), p.transformed(&shift_l)]);
                weights.extend([bspl.weight(j)?; 2]);
            }
            return Ok(Some(BSplineSurface::new_rational(&poles, &weights, 2, bspl.knots(), &[vf, vl], bspl.multiplicities(), &[2, 2], bspl.degree(), 1, bspl.is_periodic(), false)?));
        }
        Surface::Revolution(r) if matches!(&**r.basis_curve(), Curve::Offset(_)) => {
            let cnt = r.basis_curve().continuity().min(Continuity::C2);
            let b = convert_curve_to_bspline(r.basis_curve(), vf, vl, tol3d, cnt, max_segments, max_degree)?;
            s = Arc::new(Surface::Revolution(SurfaceOfRevolution::new(Curve::BSpline(b), &r.axis())));
        }
        _ => {}
    }
    let part: HSurface = Arc::new(Surface::RectangularTrimmed(RectangularTrimmedSurface::with_bounds(s, uf, ul, vf, vl)?));
    // An exception asks for less continuity. OCCT tries C0 again and again.
    for cnt in [Continuity::C3, Continuity::C2, Continuity::G2, Continuity::C1, Continuity::G1, Continuity::C0] {
        if cnt > continuity {
            continue;
        }
        if let Ok(approx) = ApproxSurface::new(&part, tol3d / 2., [cnt; 2], [max_degree.max(0) as usize; 2], max_segments.max(0) as usize, 0) {
            return Ok(approx.surface().cloned());
        }
    }
    Ok(None)
}

/// GetReversedParameters: which of two curves has to be turned so that the end of the first meets the start of the
/// second.
fn reversed_parameters(d11: f64, d21: f64, d12: f64, d22: f64) -> (bool, bool) {
    let dmin1 = if d21 < d11 { d21 } else { d11 };
    let dmin2 = if d22 < d12 { d22 } else { d12 };
    if (dmin1 - dmin2).abs() <= CONFUSION || dmin2 > dmin1 {
        (d11 < d21, false)
    } else if dmin2 < dmin1 {
        (d12 < d22, true)
    } else {
        (false, false)
    }
}

/// The range that Segment is called with, None when the curve is not longer than the range.
fn segment_range(f: f64, l: f64, periodic: bool, first: f64, last: f64) -> Option<(f64, f64)> {
    if !(f < first - P_CONFUSION || l > last + P_CONFUSION) {
        return None;
    }
    Some(if periodic { (first, last) } else { (if f < first { first } else { f }, if last < l { last } else { l }) })
}

/// What JoinCurves made: the curve, and which of the two was turned.
pub struct Joined<C> {
    pub curve: C,
    pub is_rev1: bool,
    pub is_rev2: bool,
}

/// JoinCurves: two curves with a common end as one B-spline. The ranges are turned with the curves.
pub fn join_curves(ac1: &HCurve, ac2: &HCurve, orient1: Orientation, orient2: Orientation, range1: &mut (f64, f64), range2: &mut (f64, f64)) -> Result<Option<Joined<HCurve>>> {
    let copy = |c: &HCurve, r: &mut (f64, f64), o: Orientation| {
        if o == Orientation::Reversed {
            *r = (c.reversed_parameter(r.1), c.reversed_parameter(r.0));
            return Arc::new(c.reversed());
        }
        c.clone()
    };
    let c1 = copy(ac1, range1, orient1);
    let c2 = copy(ac2, range2, orient2);
    let b1 = curve::convert_to_bspline(&c1, range1.0, range1.1, CONFUSION);
    let b2 = curve::convert_to_bspline(&c2, range2.0, range2.1, CONFUSION);
    let (Some(mut b1), Some(mut b2)) = (b1, b2) else { return Ok(None) };
    for (b, r) in [(&mut b1, *range1), (&mut b2, *range2)] {
        if let Some((f, l)) = segment_range(b.first_parameter(), b.last_parameter(), b.is_periodic(), r.0, r.1) {
            b.segment(f, l, P_CONFUSION)?;
        }
    }
    let (p11, p12) = (b1.pole(1)?, b1.pole(b1.nb_poles())?);
    let (p21, p22) = (b2.pole(1)?, b2.pole(b2.nb_poles())?);
    let (is_rev1, is_rev2) = reversed_parameters(p11.distance(&p21), p12.distance(&p21), p11.distance(&p22), p22.distance(&p12));
    if is_rev1 {
        b1.reverse();
    }
    if is_rev2 {
        b2.reverse();
    }
    let pmid = Pnt::from_xyz(b1.pole(b1.nb_poles())?.xyz().added(b2.pole(1)?.xyz()).multiplied(0.5));
    b1.set_pole(b1.nb_poles(), pmid)?;
    b2.set_pole(1, pmid)?;
    let mut connect = CompCurveToBSplineCurve::with_curve(&Curve::BSpline(b1), ParameterisationType::TgtThetaOver2)?;
    if !connect.add(&Curve::BSpline(b2), CONFUSION, true, false, 0)? {
        return Ok(None);
    }
    Ok(connect.bspline_curve().map(|c| Joined { curve: Arc::new(Curve::BSpline(c.clone())), is_rev1, is_rev2 }))
}

/// A 2D B-spline in the plane z = 0.
fn to_3d(b: &BSplineCurve2d) -> Result<BSplineCurve> {
    let n = b.nb_poles();
    let poles = (1..=n).map(|i| b.pole(i).map(|p| Pnt::new(p.x(), p.y(), 0.))).collect::<std::result::Result<Vec<_>, _>>()?;
    let (knots, mults) = (b.knots().to_vec(), b.multiplicities().to_vec());
    Ok(if b.is_rational() {
        let w = (1..=n).map(|i| b.weight(i)).collect::<std::result::Result<Vec<_>, _>>()?;
        BSplineCurve::new_rational(poles, w, knots, mults, b.degree(), b.is_periodic(), true)?
    } else {
        BSplineCurve::new(poles, knots, mults, b.degree(), b.is_periodic())?
    })
}

fn to_2d(b: &BSplineCurve) -> Result<BSplineCurve2d> {
    let n = b.nb_poles();
    let poles = (1..=n).map(|i| b.pole(i).map(|p| Pnt2d::new(p.x(), p.y()))).collect::<std::result::Result<Vec<_>, _>>()?;
    let (knots, mults) = (b.knots().to_vec(), b.multiplicities().to_vec());
    Ok(if b.is_rational() {
        let w = (1..=n).map(|i| b.weight(i)).collect::<std::result::Result<Vec<_>, _>>()?;
        BSplineCurve2d::new_rational(poles, w, knots, mults, b.degree(), b.is_periodic())?
    } else {
        BSplineCurve2d::new(poles, knots, mults, b.degree(), b.is_periodic())?
    })
}

/// JoinCurves of 2D curves. With `is_error` two curves that fold back onto each other are refused.
pub fn join_curves_2d(ac1: &HCurve2d, ac2: &HCurve2d, orient1: Orientation, orient2: Orientation, range1: &mut (f64, f64), range2: &mut (f64, f64), is_error: bool) -> Result<Option<Joined<HCurve2d>>> {
    let copy = |c: &HCurve2d, r: &mut (f64, f64), o: Orientation| {
        if o == Orientation::Reversed {
            *r = (c.reversed_parameter(r.1), c.reversed_parameter(r.0));
            return Arc::new(c.reversed());
        }
        c.clone()
    };
    let c1 = copy(ac1, range1, orient1);
    let c2 = copy(ac2, range2, orient2);
    let b1 = curve::convert_to_bspline_2d(&c1, range1.0, range1.1, CONFUSION);
    let b2 = curve::convert_to_bspline_2d(&c2, range2.0, range2.1, CONFUSION);
    let (Some(mut b1), Some(mut b2)) = (b1, b2) else { return Ok(None) };
    for (b, r) in [(&mut b1, *range1), (&mut b2, *range2)] {
        if let Some((f, l)) = segment_range(b.first_parameter(), b.last_parameter(), b.is_periodic(), r.0, r.1) {
            b.segment(f, l, P_CONFUSION)?;
        }
    }
    let (p11, p12) = (b1.pole(1)?, b1.pole(b1.nb_poles())?);
    let (p21, p22) = (b2.pole(1)?, b2.pole(b2.nb_poles())?);
    let (is_rev1, is_rev2) = reversed_parameters(p11.distance(&p21), p12.distance(&p21), p11.distance(&p22), p22.distance(&p12));
    if is_rev1 {
        b1.reverse();
    }
    if is_rev2 {
        b2.reverse();
    }
    if is_error {
        let (f, l) = (b1.first_parameter(), b1.last_parameter());
        let (pp1, pp2, pp3) = (b1.value(f)?, b1.value(l)?, b1.value((f + l) * 0.5)?);
        let leng = pp1.distance(&pp2);
        let is_circle = leng < pp1.distance(&pp3) + P_CONFUSION;
        if pp1.distance(&b2.pole(1)?) < leng && !is_circle {
            return Ok(None);
        }
    }
    let (e, s) = (b1.pole(b1.nb_poles())?, b2.pole(1)?);
    let pmid = Pnt2d::new(0.5 * (e.x() + s.x()), 0.5 * (e.y() + s.y()));
    b1.set_pole(b1.nb_poles(), pmid)?;
    b2.set_pole(1, pmid)?;
    let mut connect = CompCurveToBSplineCurve::with_curve(&Curve::BSpline(to_3d(&b1)?), ParameterisationType::TgtThetaOver2)?;
    if !connect.add(&Curve::BSpline(to_3d(&b2)?), P_CONFUSION, true, false, 0)? {
        return Ok(None);
    }
    let Some(c) = connect.bspline_curve() else { return Ok(None) };
    Ok(Some(Joined { curve: Arc::new(Curve2d::BSpline(to_2d(c)?)), is_rev1, is_rev2 }))
}

/// JoinPCurves: gives `edge` one pcurve on the face, joined from those of a chain of edges. The answer is that of OCCT:
/// `false` when all edges were joined, `true` on a plane or when an edge of the chain could not be used.
pub fn join_pcurves(edges: &[Shape], face: &Face, edge: &Edge) -> bool {
    join_pcurves_checked(edges, face, edge).unwrap_or(false)
}

fn join_pcurves_checked(edges: &[Shape], face: &Face, edge: &Edge) -> Result<bool> {
    let sae = ShapeAnalysisEdge::new();
    let mut surf = surface_of(face).ok_or(Error::NullObject("ShapeConstruct::JoinPCurves: a face without a surface"))?;
    while let Surface::RectangularTrimmed(t) = &*surf {
        occt_parallel::tick();
        let basis = t.basis_surface().clone();
        surf = basis;
    }
    if matches!(&*surf, Surface::Plane(_)) {
        return Ok(true);
    }
    let mut seam = false;
    let (mut res1, mut res2): (Option<HCurve2d>, Option<HCurve2d>) = (None, None);
    let mut range = (0., 0.);
    let mut stopped = false;
    for (i, e) in edges.iter().enumerate() {
        let e = as_e(e);
        if i == 0 {
            seam = sae.is_seam_face(&e, face);
        } else if seam != sae.is_seam_face(&e, face) {
            stopped = true;
            break;
        }
        let (Some(c2d), first, last) = sae.pcurve_face(&e, face, false) else {
            stopped = true;
            break;
        };
        let (mut c2d2, mut range2) = (None, (0., 0.));
        if seam {
            let (c, f, l) = sae.pcurve_face(&as_e(&e.reversed()), face, false);
            (c2d2, range2) = (c, (f, l));
        }
        if i == 0 {
            res1 = Some(c2d);
            res2 = c2d2;
            range = (first, last);
            continue;
        }
        let Some(c1) = &res1 else { break };
        let mut second = (first, last);
        let mut new_range = range;
        // The orientation of the joined curve is forward for every edge after the first.
        let Some(joined) = join_curves_2d(c1, &c2d, Orientation::Forward, e.orientation(), &mut new_range, &mut second, false)? else {
            stopped = true;
            break;
        };
        if seam {
            let (Some(c1), Some(c2)) = (&res2, &c2d2) else {
                return Err(Error::NullObject("ShapeConstruct::JoinPCurves: a seam without a second pcurve"));
            };
            let mut r1 = new_range;
            let Some(j) = join_curves_2d(c1, c2, Orientation::Forward, e.orientation(), &mut r1, &mut range2, false)? else {
                stopped = true;
                break;
            };
            res2 = Some(j.curve);
        }
        range = new_range;
        range.1 += second.1 - second.0;
        range = (range.0.max(joined.curve.first_parameter()), range.1.min(joined.curve.last_parameter()));
        res1 = Some(joined.curve);
    }
    let b = Builder;
    if seam {
        b.update_edge_pcurves_face(edge, res1, res2, face, 0.)?;
    } else {
        b.update_edge_pcurve_face(edge, res1, face, 0.)?;
    }
    b.range_face(edge, face, range.0, range.1)?;
    b.same_range(edge, false)?;
    b.same_parameter(edge, false)?;
    Ok(stopped)
}
