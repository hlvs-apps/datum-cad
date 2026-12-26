// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of IntPatch_SpecialPoints.hxx/.cxx and IntPatch_SpecPntType.hxx: the points where a walking line crosses
//! the seam of a quadric or passes through the pole of a sphere or the apex of a cone, and the continuation of the
//! line after them.
//!
//! The Extrema_GenLocateExtPS this file calls (normal-projection criterion, default tolerances) is a private copy
//! of occt-extrema2's, which occt-intss does not depend on.

use crate::adaptor::Surface;
use crate::intpatch::point::Point;
use crate::intsurf::util::set_period;
use crate::intsurf::PntOn2S;
use crate::{Error, Result};
use occt_extrema2::ext_ps::ExtPS;
use occt_extrema2::gen_ext_ps::{ExtAlgo, ExtFlag};
use occt_extrema2::gen_locate_ext_ps::GenLocateExtPS;
use occt_geom::SurfaceType;
use occt_gp::elclib::in_period;
use occt_gp::gp2d::Vec2d;
use occt_gp::precision::{self, REAL_LAST};
use occt_gp::{Cone, Pnt, Trsf, Vec3, XYZ};
use occt_math::poly::epsilon;
use occt_math::{FunctionSet, FunctionSetRoot, FunctionSetWithDerivatives, Matrix, Vector};
use std::f64::consts::{FRAC_PI_2, PI};

/// IntPatch_SpecPntType
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SpecPntType {
    None,
    SeamU,
    SeamV,
    SeamUV,
    PoleSeamU,
    Pole,
}

// ------------------------------------------------------------------------------------------------------------
// FuncPreciseSeam: the intersection point lying on the seam (U = iso or V = iso) of the quadric.

struct FuncPreciseSeam<'a> {
    q: &'a Surface,
    p: &'a Surface,
    seam_coord_ind: usize,
    iso: f64,
}

impl FuncPreciseSeam<'_> {
    fn quad_uv(&self, x3: f64) -> (f64, f64) {
        let mut uv = [self.iso, self.iso];
        uv[self.seam_coord_ind] = x3;
        (uv[0], uv[1])
    }
}

impl FunctionSet for FuncPreciseSeam<'_> {
    fn nb_variables(&self) -> i32 {
        3
    }
    fn nb_equations(&self) -> i32 {
        3
    }
    // OCCT catches Standard_Failure here and returns false.
    fn value(&mut self, x: &Vector, f: &mut Vector) -> bool {
        let (ix, iff) = (x.lower(), f.lower());
        let (qu, qv) = self.quad_uv(x[ix + 2]);
        let (Ok(p1), Ok(p2)) = (self.p.value(x[ix], x[ix + 1]), self.q.value(qu, qv)) else {
            return false;
        };
        let d = p1.xyz() - p2.xyz();
        f[iff] = d.x();
        f[iff + 1] = d.y();
        f[iff + 2] = d.z();
        true
    }
}

impl FunctionSetWithDerivatives for FuncPreciseSeam<'_> {
    fn derivatives(&mut self, x: &Vector, d: &mut Matrix) -> bool {
        let ix = x.lower();
        let (r, c) = (d.lower_row(), d.lower_col());
        let (qu, qv) = self.quad_uv(x[ix + 2]);
        let Ok(d1) = self.p.d1(x[ix], x[ix + 1]) else { return false };
        let Ok(d2) = self.q.d1(qu, qv) else { return false };
        let a = [d1.d1u, d1.d1v];
        let b = [d2.d1u, d2.d1v];
        let s = b[self.seam_coord_ind].reversed();
        for (k, v) in [(0, a[0]), (1, a[1]), (2, s)] {
            d[(r, c + k)] = v.x();
            d[(r + 1, c + k)] = v.y();
            d[(r + 2, c + k)] = v.z();
        }
        true
    }
    fn values(&mut self, x: &Vector, f: &mut Vector, d: &mut Matrix) -> bool {
        if !self.value(x, f) {
            return false;
        }
        self.derivatives(x, d)
    }
}

// ------------------------------------------------------------------------------------------------------------

/// GetTangent: the tangent with the given (half-angle tangent) parameter.
fn get_tangent(semi_angle: f64, t: f64) -> XYZ {
    let w2 = t * t;
    let cos_un = (1.0 - w2) / (1.0 + w2);
    let sin_un = 2.0 * t / (1.0 + w2);
    let tan_a = semi_angle.tan();
    XYZ::new(tan_a * cos_un, tan_a * sin_un, 1.0)
}

/// IsPointOnSurface: the foot of the projection of `pt` on `surf` and its parameters when within `tol`. (u, v) is where
/// the search starts on a surface that has no formula.
fn is_point_on_surface(surf: &Surface, pt: &Pnt, tol: f64, u: f64, v: f64) -> Result<Option<(Pnt, f64, f64)>> {
    use SurfaceType::*;
    let (sq_dist, nearest) = match surf.get_type()? {
        Plane | Cylinder | Cone | Sphere | Torus | SurfaceOfExtrusion | SurfaceOfRevolution => {
            let ext = ExtPS::new(pt, surf, surf.u_resolution(tol)?, surf.v_resolution(tol)?, ExtFlag::Min, ExtAlgo::Grad)?;
            if !ext.is_done() || ext.nb_ext()? < 1 {
                return Ok(None);
            }
            let mut nearest = 1;
            let mut sq_min = ext.square_distance(nearest)?;
            for i in nearest + 1..=ext.nb_ext()? {
                let d = ext.square_distance(i)?;
                if d < sq_min {
                    (sq_min, nearest) = (d, i);
                }
            }
            (sq_min, ext.point(nearest)?)
        }
        _ => return near_start(surf, pt, tol, u, v),
    };
    Ok((sq_dist <= tol * tol).then_some((nearest.value(), nearest.u, nearest.v)))
}

/// Extrema_GenLocateExtPS: the foot of the projection of `pt` near (u, v) and its parameters when within `tol`.
fn near_start(surf: &Surface, pt: &Pnt, tol: f64, u: f64, v: f64) -> Result<Option<(Pnt, f64, f64)>> {
    let mut ext = GenLocateExtPS::new(surf, precision::p_confusion(), precision::p_confusion());
    ext.perform(pt, u, v, false)?;
    if !ext.is_done() || ext.square_distance()? > tol * tol {
        return Ok(None);
    }
    let nearest = ext.point()?;
    Ok(Some((nearest.value(), nearest.u, nearest.v)))
}

fn mid(a: &Pnt, b: &Pnt) -> Pnt {
    Pnt::from_xyz((a.xyz() + b.xyz()) * 0.5)
}

fn set_ordered(pt: &mut PntOn2S, p: &Pnt, uq: f64, vq: f64, u0: f64, v0: f64, reversed: bool) {
    if reversed {
        pt.set_value(p, u0, v0, uq, vq);
    } else {
        pt.set_value(p, uq, vq, u0, v0);
    }
}

/// AddCrossUVIsoPoint: the point (U = 0, V = 0) of the quadric `q_surf` projected on `p_surf` near `ref_pt`;
/// None when the projection fails or is farther than `tol`.
pub fn add_cross_uv_iso_point(
    q_surf: &Surface,
    p_surf: &Surface,
    ref_pt: &PntOn2S,
    tol: f64,
    reversed: bool,
) -> Result<Option<PntOn2S>> {
    let periods = if reversed { set_period(p_surf, q_surf)? } else { set_period(q_surf, p_surf)? };
    let (u0, v0) = if reversed { ref_pt.parameters_on_s1() } else { ref_pt.parameters_on_s2() };
    let (uquad, vquad) = (0.0, 0.0);
    let pquad = q_surf.d0(uquad, vquad)?;
    let Some((p0, u0, v0)) = near_start(p_surf, &pquad, tol, u0, v0)? else { return Ok(None) };
    let mut added = PntOn2S::new();
    set_ordered(&mut added, &mid(&p0, &pquad), uquad, vquad, u0, v0, reversed);
    adjust_point_and_vertex(ref_pt, &periods, &mut added, None);
    Ok(Some(added))
}

/// AddPointOnUorVIso: the intersection point lying on the isoline U = `iso` (`is_u`) or V = `iso` of `q_surf`,
/// solved with math_FunctionSetRoot from `init` (u, v on `p_surf`, then the free parameter on the quadric).
#[allow(clippy::too_many_arguments)]
pub fn add_point_on_u_or_v_iso(
    q_surf: &Surface,
    p_surf: &Surface,
    ref_pt: &PntOn2S,
    is_u: bool,
    iso: f64,
    toler: &Vector,
    init: &Vector,
    inf: &Vector,
    sup: &Vector,
    reversed: bool,
) -> Result<Option<PntOn2S>> {
    let periods = if reversed { set_period(p_surf, q_surf)? } else { set_period(q_surf, p_surf)? };
    let mut f = FuncPreciseSeam { q: q_surf, p: p_surf, seam_coord_ind: if is_u { 1 } else { 0 }, iso };
    let mut srf = FunctionSetRoot::with_tolerance(&f, toler, 100);
    srf.perform_bounded(&mut f, init, inf, sup, false);
    if !srf.is_done() {
        return Ok(None);
    }
    let roots = srf.root()?;
    let (u0, v0) = (roots[1], roots[2]);
    let uquad = if is_u { 0.0 } else { roots[3] };
    let vquad = if is_u { roots[3] } else { 0.0 };
    let pquad = q_surf.value(uquad, vquad)?;
    let p0 = p_surf.value(u0, v0)?;
    let mut added = PntOn2S::new();
    set_ordered(&mut added, &mid(&p0, &pquad), uquad, vquad, u0, v0, reversed);
    adjust_point_and_vertex(ref_pt, &periods, &mut added, None);
    Ok(Some(added))
}

/// ProcessSphere: U on the sphere at its pole; returns (U, iso chosen). Never fails in OCCT.
pub fn process_sphere(pt_iso: &PntOn2S, du: &Vec3, dv: &Vec3, reversed: bool, vquad: f64) -> (f64, bool) {
    let mut v1 = Vec2d::new(0.0, 0.0);
    if du.z().abs() < precision::p_confusion() && dv.z().abs() < precision::p_confusion() {
        let (uiso, _) = if reversed { pt_iso.parameters_on_s2() } else { pt_iso.parameters_on_s1() };
        return (uiso, true);
    }
    if du.z().abs() > dv.z().abs() {
        let dus_dvs = dv.z() / du.z();
        v1.set_coord(du.x() * dus_dvs - dv.x(), du.y() * dus_dvs - dv.y());
    } else {
        let dvs_dus = du.z() / dv.z();
        v1.set_coord(dv.x() * dvs_dus - du.x(), dv.y() * dvs_dus - du.y());
    }
    // Release OCCT does not check the null vector (No_Exception): Normalize divides by 0.
    let m = v1.magnitude();
    v1 = Vec2d::new(v1.x() / m, v1.y() / m);
    let u = if v1.x().abs() > v1.y().abs() { v1.y().asin().copysign(vquad) } else { v1.x().acos().copysign(vquad) };
    (u, false)
}

/// ProcessCone: U on the cone at its apex from the tangents to the intersection line; `uquad` is kept when no
/// tangent is found and the iso point's U is not used. Returns (U, iso chosen).
pub fn process_cone(pt_iso: &PntOn2S, du: &Vec3, dv: &Vec3, cone: &Cone, reversed: bool, uquad: f64) -> (f64, bool) {
    let mut uquad = uquad;
    let mut iso = false;
    let tg_plane_z = du.crossed(dv).xyz();
    let sq_mod_tg = tg_plane_z.square_modulus();
    if sq_mod_tg < precision::square_confusion() {
        iso = true;
    }
    let mut tg = [XYZ::default(); 2];
    let nb = if !iso { get_tangent_to_int_line_for_cone(cone.semi_angle(), &tg_plane_z.divided(sq_mod_tg.sqrt()), &mut tg) } else { 0 };
    if nb == 0 {
        iso = true;
    } else {
        let period = PI + PI;
        let (uiso, _) = if reversed { pt_iso.parameters_on_s2() } else { pt_iso.parameters_on_s1() };
        let uiso = in_period(uiso, 0.0, period);
        let mut min_delta = REAL_LAST;
        for t in tg.iter().take(nb as usize) {
            let mut vcs = Vec2d::new(t.x(), t.y());
            let sq = vcs.square_magnitude();
            if sq < precision::square_confusion() {
                iso = true;
                break;
            }
            vcs.divide(sq.sqrt());
            let mut uq = if vcs.x().abs() < vcs.y().abs() { vcs.x().abs().acos() } else { vcs.y().abs().asin() };
            if vcs.y() < 0.0 {
                if vcs.x() > 0.0 {
                    uq = -uq;
                } else {
                    uq += PI;
                }
            } else if vcs.x() < 0.0 {
                uq = PI - uq;
            }
            uq = in_period(uq, 0.0, period);
            let mut delta = (uq - uiso).abs();
            if delta > PI {
                delta = period - delta;
            }
            if delta < min_delta {
                min_delta = delta;
                uquad = uq;
            }
        }
    }
    if iso {
        let (uiso, _) = if reversed { pt_iso.parameters_on_s2() } else { pt_iso.parameters_on_s1() };
        return (uiso, true);
    }
    (uquad, false)
}

/// GetTangentToIntLineForCone: the (up to 2) tangents at the apex of the intersection of the cone with the plane
/// of normal `pln_normal` through it; returns their number.
pub fn get_tangent_to_int_line_for_cone(semi_angle: f64, pln_normal: &XYZ, result: &mut [XYZ; 2]) -> i32 {
    let null_tol = epsilon(1.0);
    let tan_a = semi_angle.tan();
    let a = pln_normal.z() / tan_a - pln_normal.x();
    let b = pln_normal.y();
    let c = pln_normal.z() / tan_a + pln_normal.x();
    if a.abs() < null_tol {
        if b.abs() > null_tol {
            result[0] = get_tangent(semi_angle, -c / (b + b));
            return 1;
        }
        return 0;
    }
    let mut discr = pln_normal.z() / semi_angle.sin();
    discr = 1.0 - discr * discr;
    if discr.abs() < null_tol {
        result[0] = get_tangent(semi_angle, -b / a);
        1
    } else if discr > 0.0 {
        let rd = discr.sqrt();
        result[0] = get_tangent(semi_angle, (-b + rd) / a);
        result[1] = get_tangent(semi_angle, (-b - rd) / a);
        2
    } else {
        0
    }
}

/// AddSingularPole: the pole of the sphere or the apex of the cone `q_surf` as an intersection point; `vertex`
/// may be updated. Err(TypeMismatch) for other quadrics (OCCT throws Standard_TypeMismatch).
pub fn add_singular_pole(
    q_surf: &Surface,
    p_surf: &Surface,
    pt_iso: &PntOn2S,
    vertex: &mut Point,
    reversed: bool,
    req_ref_check: bool,
) -> Result<Option<PntOn2S>> {
    let (a, b, c, d) = vertex.parameters();
    let (u0, v0, mut vquad) = if reversed { (a, b, d) } else { (c, d, b) };
    let mut uquad = 0.0;
    let qtype = q_surf.get_type()?;
    if qtype == SurfaceType::Sphere {
        vquad = FRAC_PI_2.copysign(vquad);
    } else if qtype == SurfaceType::Cone {
        let co = q_surf.cone()?;
        vquad = -co.ref_radius() / co.semi_angle().sin();
    } else {
        return Err(Error::TypeMismatch("IntPatch_SpecialPoints::AddSingularPole(), Unsupported quadric with Pole"));
    }
    let pquad = q_surf.d0(uquad, vquad)?;
    let tol = vertex.tolerance();
    if req_ref_check && pquad.square_distance(vertex.value()) >= tol * tol {
        return Ok(None);
    }
    let Some((p0, pu, pv)) = is_point_on_surface(p_surf, &pquad, tol, u0, v0)? else {
        return Ok(None);
    };
    let (u0, v0) = (pu, pv);
    let mut added = PntOn2S::new();
    let pm = mid(&p0, &pquad);
    set_ordered(&mut added, &pm, uquad, vquad, u0, v0, reversed);
    let is_same = added.is_same(vertex.pnt_on_2s(), precision::confusion(), -1.0);
    let d1 = p_surf.d1(u0, v0)?;
    let (mut vdu, mut vdv) = (d1.d1u, d1.d1v);
    let mut tr = Trsf::new();
    let pos = if qtype == SurfaceType::Sphere { *q_surf.sphere()?.position() } else { *q_surf.cone()?.position() };
    tr.set_transformation_to(&pos);
    vdu.transform(&tr);
    vdv.transform(&tr);
    let iso;
    if qtype == SurfaceType::Sphere {
        (uquad, iso) = process_sphere(pt_iso, &vdu, &vdv, reversed, vquad);
    } else {
        (uquad, iso) = process_cone(pt_iso, &vdu, &vdv, &q_surf.cone()?, reversed, uquad);
    }
    set_ordered(&mut added, &pm, uquad, vquad, u0, v0, reversed);
    if is_same {
        vertex.set_pnt_on_2s(&added);
        return Ok(Some(added));
    }
    if !iso {
        let periods = if reversed { set_period(p_surf, q_surf)? } else { set_period(q_surf, p_surf)? };
        let refp = *vertex.pnt_on_2s();
        adjust_point_and_vertex(&refp, &periods, &mut added, None);
    } else {
        vertex.set_pnt_on_2s(&added);
    }
    Ok(Some(added))
}

/// ContinueAfterSpecialPoint: corrects `new_point` (in/out) to continue the line after the special point already
/// added; false when nothing is to be done.
pub fn continue_after_special_point(
    q_surf: &Surface,
    p_surf: &Surface,
    ref_pt: &PntOn2S,
    sp_type: SpecPntType,
    tol2d: f64,
    new_point: &mut PntOn2S,
    reversed: bool,
) -> Result<bool> {
    if sp_type == SpecPntType::None {
        return Ok(false);
    }
    if new_point.is_same(ref_pt, precision::confusion(), tol2d) {
        return Ok(false);
    }
    if sp_type == SpecPntType::Pole && q_surf.get_type()? == SurfaceType::Cone {
        let (a, b, c, d) = new_point.parameters();
        let (u0, v0, uquad, vquad) = if reversed { (a, b, c, d) } else { (c, d, a, b) };
        let d1 = p_surf.d1(u0, v0)?;
        let (mut vdu, mut vdv) = (d1.d1u, d1.d1v);
        let cone = q_surf.cone()?;
        let mut tr = Trsf::new();
        tr.set_transformation_to(cone.position());
        vdu.transform(&tr);
        vdv.transform(&tr);
        let (uq, _) = process_cone(ref_pt, &vdu, &vdv, &cone, reversed, uquad);
        new_point.set_value_uv(!reversed, uq, vquad);
    }
    let period = if sp_type == SpecPntType::Pole { FRAC_PI_2 } else { 2.0 * PI };
    let up = if p_surf.is_u_periodic()? { p_surf.u_period()? } else { 0.0 };
    let uq = if q_surf.is_u_periodic()? { period } else { 0.0 };
    let vp = if p_surf.is_v_periodic()? { p_surf.v_period()? } else { 0.0 };
    let vq = if q_surf.is_v_periodic()? { period } else { 0.0 };
    let periods =
        [if reversed { up } else { uq }, if reversed { vp } else { vq }, if reversed { uq } else { up }, if reversed { vq } else { vp }];
    adjust_point_and_vertex(ref_pt, &periods, new_point, None);
    Ok(true)
}

/// AdjustPointAndVertex: moves the parameters of `new_point` by whole periods to within half a period of
/// `ref_point`'s, and copies them to `vertex`.
pub fn adjust_point_and_vertex(ref_point: &PntOn2S, periods: &[f64; 4], new_point: &mut PntOn2S, vertex: Option<&mut Point>) {
    let (a, b, c, d) = new_point.parameters();
    let mut par = [a, b, c, d];
    for i in 0..4 {
        if periods[i] == 0.0 {
            continue;
        }
        let period = periods[i];
        let half = 0.5 * periods[i];
        let (r0, r1) = if i < 2 { ref_point.parameters_on_s1() } else { ref_point.parameters_on_s2() };
        let rp = if i % 2 == 0 { r0 } else { r1 };
        let mut delta = rp - par[i];
        let incr = period.copysign(delta);
        while delta > half || delta < -half {
            occt_parallel::tick();
            par[i] += incr;
            delta = rp - par[i];
        }
    }
    if let Some(v) = vertex {
        v.set_parameters(par[0], par[1], par[2], par[3]);
    }
    new_point.set_params(par[0], par[1], par[2], par[3]);
}
