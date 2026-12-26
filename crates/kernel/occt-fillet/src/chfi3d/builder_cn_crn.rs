// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `ChFi3d_Builder_CnCrn.cxx`: the corner at a vertex with more than three edges, or where three fillets do not fit
//! together: a plate between the ends of the fillets and curves on the faces.
//!
//! `PerformMoreThreeCorner` of the C++ is one function. Here it goes through the parts of it one after the other, which
//! are functions of [`Top`] and [`Plating`].

use std::f64::consts::PI;
use std::sync::Arc;

use occt_bnd::brep_bnd_lib::uv_bounds;
use occt_bnd::geom_bnd_lib2d::add_curve2d;
use occt_bnd::BndBox2d;
use occt_approx::interpolate::Geom2dApiInterpolate;
use occt_approx2::geomlib::tools::build_curve3d;
use occt_approx2::plib_hermit_jacobi::hermite_coefficients;
use occt_blend::chfids::{ChFiDSCommonPoint, ChFiDSMap, ChFiDSRegul, ChFiDSStripeMap, HStripe, HSurfData, State as ChFiDSState};
use occt_brepadaptor::{BRepAdaptorCurve, CurveOnSurface};
use occt_brepalgo::NormalProjection;
use occt_brepbuilder::{MakeEdge, MakeFace};
use occt_bspl::plib::coefficients_poles;
use occt_classify::lprop::CLProps2d;
use occt_extrema::geom_api::ProjectPointOnCurve;
use occt_extrema::ExtPC;
use occt_extrema2::curve::AdCurve;
use occt_extrema2::ext_cc::ExtCC;
use occt_faircurve::{AnalysisCode, Batten};
use occt_geom::geom2d::{GeomCurve2d, HCurve2d, Line2d};
use occt_geom::{
    BezierCurve, CurveType, Geom2dAdaptorCurve, GeomAdaptorCurve, GeomAdaptorSurface, GeomCurve, GeomSurface, HCurve, HSurface,
    Shape as GeomAbsShape, SurfaceType,
};
use occt_geomplate::{BuildPlateSurface, CurveConstraint, MakeApprox, PlateG0Criterion, Settings};
use occt_gp::{precision, Pnt, Pnt2d, Vec2d, Vec3, XYZ};
use occt_topo::brep::tool as brep_tool;
use occt_topo::brep::Continuity;
use occt_topo::{top_exp, topods, Edge, Explorer, Face, IndexedMapOfShape, Orientation, Shape, ShapeEnum, Vertex};
use occt_topopebrep::ds::{
    Curve as DSCurve, DataStructure, Kind, Point as DSPoint, SolidSurfaceInterference, Surface as DSSurface, Transition,
};

use super::builder::{surf_data_at, surface_in_ds};
use super::builder_0::{
    angle_edge, bound_surf, cherche_bords_libres, cherche_edge, cherche_element, cherche_face1, cherche_vertex,
    coefficient, compute_arete, compute_curves, couture_on_vertex, edge_common_faces, fil_curve_in_ds, fil_point_in_ds,
    fil_vertex_in_ds, index_of_surf_data, index_point_in_ds, nb_not_degenerated_edges, parameters, search_fd, there,
    vertex_parameter, vertex_pnt,
};
use super::builder_c1::{
    add_ends, add_to_shape, add_to_surface, cherche_edge1, curve_in_ds, face_in_ds, on_both, pcurve,
    remove_surf_data as remove_from_stripe, trimmed, trimmed2d, CurveEnd,
};
use super::ch_fi3d::is_tangent_faces;
use super::{unchecked, Builder};
use crate::error::{Error, Result};

/// `ChFi3d_SurfType`: which index of a surface `SurfIndex` gives.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SurfType {
    Surface,
    Face1,
    Face2,
}

/// `Indices`, ChFi3d_Builder_CnCrn.cxx line 128: the places after and before `ic` in a ring of `n`.
fn indices(n: usize, ic: usize) -> (usize, usize) {
    let icplus = if ic + 1 == n { 0 } else { ic + 1 };
    let icmoins = if ic == 0 { n - 1 } else { ic - 1 };
    (icplus, icmoins)
}

/// The next place in a ring of `n`.
fn after(n: usize, ii: usize) -> usize {
    indices(n, ii).0
}

/// `RemoveSD`, ChFi3d_Builder_CnCrn.cxx line 222.
fn remove_sd(stripe: &HStripe, num1: i32, num2: i32) -> Result<()> {
    if stripe.get().set_of_surf_data().is_empty() {
        return Ok(());
    }
    remove_from_stripe(stripe, num1, num2)
}

/// The curve of a surface of a fillet on its side `on_s`.
fn line_in_ds(dstr: &DataStructure, stripe: &HStripe, nb: i32, on_s: i32) -> Result<HCurve> {
    let sd = surf_data_at(stripe.get().set_of_surf_data(), nb)?.get();
    curve_in_ds(dstr, sd.interference(on_s).line_index())
}

/// The curve of an edge in space, which must be there, and its range.
fn edge_curve(e: &Edge) -> Result<(HCurve, f64, f64)> {
    let (c, u1, u2) = brep_tool::curve_transformed(e)?;
    Ok((c.ok_or(Error::Construction("Failed to get 3D curve of edge"))?, u1, u2))
}

/// The curve of an edge on a face, which must be there, and its range.
fn edge_curve2d(e: &Edge, f: &Face) -> Result<(HCurve2d, f64, f64)> {
    let (c, u1, u2) = occt_projapprox::brep_tool::curve_on_surface(e, f)?;
    Ok((c.ok_or(Error::Construction("Failed to get p-curve of edge"))?, u1, u2))
}

/// `BRep_Tool::Surface(F)`, which must be there.
fn surface_of(f: &Face) -> Result<HSurface> {
    if f.is_null() {
        return Err(Error::NoSuchObject("ChFi3d_Builder::PerformMoreThreeCorner: no face"));
    }
    there(brep_tool::surface_transformed(f)?, "BRep_Tool::Surface")
}

/// `new GeomAdaptor_Surface(BRep_Tool::Surface(F))`.
fn adaptor_of(f: &Face) -> Result<GeomAdaptorSurface> {
    Ok(GeomAdaptorSurface::new(&surface_of(f)?)?)
}

/// `Adaptor3d_CurveOnSurface`.
fn on_surface(c: &HCurve2d, s: &GeomAdaptorSurface) -> Result<CurveOnSurface> {
    Ok(CurveOnSurface::new(Geom2dAdaptorCurve::new(c)?.into(), s.clone().into())?)
}

/// An end of a curve of `CurveHermite`: the curve there, its parameter, and whether that curve starts at the vertex.
struct HermiteEnd {
    curve: HCurve,
    par: f64,
    starts: bool,
}

/// What `CurveHermite` gives for each face: the projection of its curve, on the face and in space. A face can have none.
#[derive(Default)]
struct Projections {
    proj2d: Vec<Option<HCurve2d>>,
    cproj: Vec<Option<HCurve>>,
}

impl Projections {
    fn at(&self, i: usize) -> (Option<HCurve2d>, Option<HCurve>) {
        (self.proj2d.get(i).cloned().flatten(), self.cproj.get(i).cloned().flatten())
    }
}

/// `CurveHermite`, ChFi3d_Builder_CnCrn.cxx line 283: a cubic between two curves that is tangent to both, and its
/// projections onto the faces that lie between them. `param` gets the parameters where it goes over the edges `ecom` from
/// one face to the next. The projections are edges in `eproj`. `error` is their smallest tolerance or 1.e-30, which it
/// always is. `repaired`: where the curve touches a face in one point only, it does not run over it. OCCT asks for a curve
/// there and gives up. `hollow`: the curve may run beside its faces where the vertex is the corner of a hollow.
fn curve_hermite(
    start: &HermiteEnd,
    end: &HermiteEnd,
    nbface: usize,
    ecom: &[Shape],
    face: &[Shape],
    eproj: &mut Vec<Shape>,
    param: &mut [f64],
    error: &mut f64,
    repaired: bool,
    hollow: bool,
) -> Result<Projections> {
    let at1 = start.curve.d1(start.par)?;
    let at2 = end.curve.d1(end.par)?;
    let (mut p01, d11, p02, d12) = (at1.p, at1.d1, at2.p, at2.d1);
    const SIZE: i32 = 4;
    let mat_coefs = there(hermite_coefficients(0.0, 1.0, 1, 1)?, "PLib::HermiteCoefficients")?;
    let l1 = p01.distance(&p02);
    let lambda = 1.0 / f64::max(d11.magnitude() / l1, 1.0e-6);
    let c2 = d11.xyz() * if start.starts { -lambda } else { lambda };
    let lambda = 1.0 / f64::max(d12.magnitude() / l1, 1.0e-6);
    let c4 = d12.xyz() * if end.starts { lambda } else { -lambda };
    let cont = [p01.xyz(), c2, p02.xyz(), c4];
    let mut extra_coeffs = [XYZ::new(0.0, 0.0, 0.0); SIZE as usize];
    for (ii, cont) in (1..=SIZE).zip(cont) {
        for (jj, coeff) in (1..=SIZE).zip(&mut extra_coeffs) {
            *coeff += cont * mat_coefs[(ii, jj)];
        }
    }
    let extra_coeffs: Vec<f64> = extra_coeffs.iter().flat_map(|c| c.to_array()).collect();
    let mut extrap_poles = vec![0.0; extra_coeffs.len()];
    coefficients_poles(3, &extra_coeffs, None, &mut extrap_poles, None);
    let extrap_poles = extrap_poles.chunks_exact(3).map(|p| Pnt::new(p[0], p[1], p[2])).collect();
    let bezier: HCurve = Arc::new(BezierCurve::new(extrap_poles)?.into());
    let edg = MakeEdge::curve(&bezier)?.edge()?.clone();
    *error = 1.0e-30;

    let mut out = Projections::default();
    for f in face.iter().take(nbface) {
        let mut f = topods::face(f)?;
        let mut e1 = Edge::default();
        let mut ort_proj = NormalProjection::new();
        ort_proj.init(&f);
        ort_proj.add(&edg)?;
        ort_proj.set_params(1.0e-4, 1.0e-4, Continuity::C1, 14, 16);
        ort_proj.build()?;
        if !ort_proj.is_done() {
            continue;
        }
        let edges = |p: &NormalProjection| {
            let mut map = IndexedMapOfShape::new();
            top_exp::map_shapes(p.projection(), ShapeEnum::Edge, &mut map);
            map
        };
        let mut map_e1 = edges(&ort_proj);
        if map_e1.extent() > 1 {
            // The whole surface gives the projection in one piece.
            f = MakeFace::surface(&surface_of(&f)?, precision::confusion())?.face_result()?.clone();
            ort_proj.init(&f);
            ort_proj.build()?;
            map_e1 = if ort_proj.is_done() { edges(&ort_proj) } else { IndexedMapOfShape::new() };
        }
        for e in map_e1.iter() {
            e1 = topods::edge(e)?;
            if !brep_tool::degenerated(&e1) {
                break;
            }
        }
        if e1.is_null() || repaired && brep_tool::degenerated(&e1) {
            eproj.push(Shape::default());
            out.proj2d.push(None);
            out.cproj.push(None);
            continue;
        }
        eproj.push(e1.as_shape().clone());
        let (proj1, up1, up2) = edge_curve2d(&e1, &f)?;
        out.proj2d.push(Some(trimmed2d(&proj1, up1, up2)?));
        let (proj1c, up1, up2) = edge_curve(&e1)?;
        out.cproj.push(Some(trimmed(&proj1c, up1, up2)?));
        if *error > brep_tool::tolerance_edge(&e1) {
            *error = brep_tool::tolerance_edge(&e1);
        }
    }

    if hollow && leaves_the_faces(&bezier, &out, nbface)? {
        if let Some((over, at)) = over_a_hollow(&bezier, ecom, face)? {
            for (par, at) in param.iter_mut().zip(at) {
                *par = at;
            }
            return Ok(over);
        }
    }

    // Where the projections on two faces meet.
    let border = |nb: usize| -> Result<Option<Pnt>> {
        if let Some(c) = out.at(nb).1 {
            return Ok(Some(c.d0(c.last_parameter())?));
        }
        out.at(nb + 1).1.map(|c| Ok(c.d0(c.first_parameter())?)).transpose()
    };
    let l = AdCurve::new(GeomAdaptorCurve::new(&bezier)?.into())?;
    for nb in 0..nbface.saturating_sub(1) {
        let e = topods::edge(there(ecom.get(nb), "CurveHermite: no edge between two faces")?)?;
        let c = BRepAdaptorCurve::new(&e)?;
        let par = there(param.get_mut(nb), "CurveHermite: no parameter on an edge")?;
        let p02 = c.d0(*par)?;
        let c = AdCurve::new(c.into())?;
        let ext = ExtCC::new(&c, &l, 1.0e-10, 1.0e-10)?;
        if ext.is_done() && !ext.is_parallel()? && ext.nb_ext()? != 0 {
            let (pon_c, pon_l) = ext.points(1)?;
            if pon_c.value().distance(&pon_l.value()) < precision::confusion() {
                *par = pon_c.parameter();
            } else if let Some(p) = border(nb)? {
                p01 = p;
            }
        }
        if !ext.is_done() || ext.nb_ext()? == 0 {
            if let Some(p) = border(nb)? {
                p01 = p;
            }
            if p01.distance(&p02) > 1.0e-4 {
                let ext1 = ExtPC::new(&p01, &c, 1.0e-10)?;
                if ext1.is_done() && ext1.nb_ext()? != 0 {
                    *par = ext1.point(1)?.parameter();
                }
            }
        }
    }
    Ok(out)
}

/// Does a curve that starts on its first face and ends on the last one run beside its faces in between?
fn leaves_the_faces(curve: &HCurve, on_faces: &Projections, nbface: usize) -> Result<bool> {
    const JOIN: f64 = 1.0e-3;
    let pieces: Option<Vec<HCurve>> = (0..nbface).map(|i| on_faces.at(i).1).collect();
    let Some(pieces) = pieces else { return Ok(false) };
    let ends = |c: &HCurve| -> Result<[Pnt; 2]> { Ok([c.value(c.first_parameter())?, c.value(c.last_parameter())?]) };
    let whole = ends(curve)?;
    let pieces = pieces.iter().map(ends).collect::<Result<Vec<_>>>()?;
    let (Some(first), Some(last)) = (pieces.first(), pieces.last()) else { return Ok(false) };
    Ok(first[0].distance(&whole[0]) < JOIN
        && last[1].distance(&whole[1]) < JOIN
        && pieces.windows(2).any(|two| two[0][1].distance(&two[1][0]) > JOIN))
}

/// A curve of the parameters of a surface under a piece of a curve that lies near it, in the period where the face lies.
fn beside_on_surface(c: &HCurve, (from, to): (f64, f64), f: &Face, s: &HSurface) -> Result<HCurve2d> {
    const HALF: usize = 10;
    let mut at = vec![];
    for i in 0..=2 * HALF {
        let t = from + (to - from) * i as f64 / (2 * HALF) as f64;
        let (mut u, mut v) = (0.0, 0.0);
        parameters(s, &c.value(t)?, &mut u, &mut v)?;
        at.push((t, [u, v]));
    }
    let (umin, umax, vmin, vmax) = uv_bounds(f)?;
    let periods = [s.is_u_periodic().then(|| s.u_period()), s.is_v_periodic().then(|| s.v_period())];
    for (k, middle) in [0.5 * (umin + umax), 0.5 * (vmin + vmax)].into_iter().enumerate() {
        let Some(period) = periods[k].clone().transpose()? else { continue };
        // The middle comes near to that of the face, and from there each point near to the one beside it.
        let mut bring = |i: usize, near: f64| -> f64 {
            let x = &mut at[i].1[k];
            *x += ((near - *x) / period).round() * period;
            *x
        };
        let middle = bring(HALF, middle);
        let (mut before, mut behind) = (middle, middle);
        for i in 1..=HALF {
            before = bring(HALF - i, before);
            behind = bring(HALF + i, behind);
        }
    }
    let direction = |(t, [u, v]): (f64, [f64; 2])| -> Result<Vec2d> {
        let on = s.d1(u, v)?;
        let (mut du, mut dv) = (0.0, 0.0);
        coefficient(&c.d1(t)?.d1, &on.d1u, &on.d1v, &mut du, &mut dv)?;
        Ok(Vec2d::new(du, dv))
    };
    let (params, points): (Vec<f64>, Vec<Pnt2d>) = at.iter().map(|&(t, [u, v])| (t, Pnt2d::new(u, v))).unzip();
    let mut line = Geom2dApiInterpolate::with_parameters(&points, &params, false, precision::p_confusion())?;
    line.load_ends(&direction(at[0])?, &direction(at[2 * HALF])?, false)?;
    line.perform()?;
    Ok(Arc::new(line.curve()?.into()))
}

/// The projections of a curve that runs over a hollow between its faces: three fillets fill the corner of a hollow, and the
/// smooth edge `ecom` between two faces that begins at that corner gets longer. The curve is cut where it goes over the
/// line of that edge, and each piece is projected on the surface of its face, not only on the face. The second value has the
/// parameters on the lines of the edges. `None` when the curve does not go over them, or when an edge is a curve that has no
/// place beyond its ends.
fn over_a_hollow(bezier: &HCurve, ecom: &[Shape], face: &[Shape]) -> Result<Option<(Projections, Vec<f64>)>> {
    const TOL: f64 = 1.0e-4;
    let (mut out, mut param) = (Projections::default(), vec![]);
    let mut from = 0.0;
    for (nb, f) in face.iter().enumerate() {
        let f = topods::face(f)?;
        let s = surface_of(&f)?;
        let mut to = 1.0;
        if nb + 1 < face.len() {
            let e = topods::edge(there(ecom.get(nb), "CurveHermite: no edge between two faces")?)?;
            let line = edge_curve(&e)?.0;
            if !matches!(GeomAdaptorCurve::new(&line)?.get_type(), CurveType::Line | CurveType::Circle | CurveType::Ellipse) {
                return Ok(None);
            }
            // On which side of the line the curve lies, and the nearest parameter there.
            let side = |t: f64| -> Result<(f64, f64)> {
                let (mut u, mut v) = (0.0, 0.0);
                parameters(&s, &bezier.value(t)?, &mut u, &mut v)?;
                let on = s.d1(u, v)?;
                let w = ProjectPointOnCurve::new(&on.p, &line)?.lower_distance_parameter()?;
                let along = line.d1(w)?;
                Ok((Vec3::from_points(&along.p, &on.p).dot(&on.d1u.crossed(&on.d1v).crossed(&along.d1)), w))
            };
            let (mut lo, mut hi) = (from, 1.0);
            let first = side(lo)?.0;
            if (first < 0.0) == (side(hi)?.0 < 0.0) {
                return Ok(None);
            }
            let mut at = 0.0;
            for _ in 0..60 {
                to = 0.5 * (lo + hi);
                let off;
                (off, at) = side(to)?;
                if (off < 0.0) == (first < 0.0) {
                    lo = to;
                } else {
                    hi = to;
                }
            }
            param.push(at);
        }
        let pc = beside_on_surface(bezier, (from, to), &f, &s)?;
        let adaptor = GeomAdaptorSurface::new(&s)?;
        let built = build_curve3d(TOL, &on_surface(&pc, &adaptor)?, from, to, GeomAbsShape::C1, 14, 30)?;
        out.cproj.push(Some(trimmed(there(built.curve.as_ref(), "GeomLib::BuildCurve3d")?, from, to)?));
        out.proj2d.push(Some(trimmed2d(&pc, from, to)?));
        from = to;
    }
    Ok(Some((out, param)))
}

/// `CalculDroite`, ChFi3d_Builder_CnCrn.cxx line 534: the straight line from a point along (`xdir`, `ydir`), as long as
/// that is.
fn calcul_droite(p2d1: &Pnt2d, xdir: f64, ydir: f64) -> Result<HCurve2d> {
    let dir1 = unchecked::dir2d(&Vec2d::new(xdir, ydir));
    let l0 = (xdir * xdir + ydir * ydir).sqrt();
    trimmed2d(&Arc::new(Line2d::from_pnt_dir(*p2d1, dir1).into()), 0.0, l0)
}

/// A curve on a face that `CalculBatten` leads to: its parameter there, whether it runs away from the vertex, and whether
/// the batten has to be tangent to it.
struct BattenEnd<'a> {
    curve: &'a HCurve2d,
    par: f64,
    inverse: bool,
    contraint: bool,
}

/// `CalculBatten`, ChFi3d_Builder_CnCrn.cxx line 550: a batten between two points on two curves of a face, or a straight
/// line when the batten would turn too much, does not come out or leaves the face.
fn calcul_batten(
    a_surf: &GeomAdaptorSurface,
    face: &Face,
    xdir: f64,
    ydir: f64,
    p2d1: &Pnt2d,
    p2d2: &Pnt2d,
    start: &BattenEnd<'_>,
    end: &BattenEnd<'_>,
) -> Result<HCurve2d> {
    let mut isplane = a_surf.get_type() == SurfaceType::Plane;
    let dir1 = unchecked::dir2d(&Vec2d::new(xdir, ydir));
    let tangent = |e: &BattenEnd<'_>| {
        let mut dir = CLProps2d::new(e.curve, e.par, 1, 1.0e-4)?.tangent()?;
        if e.inverse {
            dir.reverse();
        }
        Ok::<_, Error>(dir)
    };
    let (dir3, dir4) = (tangent(start)?, tangent(end)?);
    let h = p2d2.distance(p2d1) / 20.0;
    let mut bat = Batten::new(p2d1, p2d2, h, 0.0)?;
    bat.set_free_sliding(true);
    let ang1 = dir1.angle(&dir3);
    let ang2 = if dir1.angle(&dir4) > 0.0 { PI - dir1.angle(&dir4) } else { -PI - dir1.angle(&dir4) };
    let anglebig = (start.contraint && ang1.abs() > 1.2) || (end.contraint && ang2.abs() > 1.2);
    if isplane && (ang1.abs() > PI / 2.0 || ang2.abs() > PI / 2.0) {
        isplane = false;
    }
    if anglebig && !isplane {
        return calcul_droite(p2d1, xdir, ydir);
    }
    if start.contraint {
        bat.set_angle1(ang1);
    } else {
        bat.set_constraint_order1(0);
    }
    if end.contraint {
        bat.set_angle2(ang2);
    } else {
        bat.set_constraint_order2(0);
    }
    let ok = bat.compute(&mut AnalysisCode::Ok, 25, 1.0e-2)?;
    if ok {
        let pcurve: HCurve2d = Arc::new(bat.curve().clone().into());
        let (umin, umax, vmin, vmax) = uv_bounds(face)?;
        let mut bc = BndBox2d::default();
        add_curve2d(&Geom2dAdaptorCurve::new(&pcurve)?, 0.0, &mut bc)?;
        let (uminc, vminc, umaxc, vmaxc) = bc.get()?;
        let outside = uminc < umin - 1.0e-7 || umaxc > umax + 1.0e-7 || vminc < vmin - 1.0e-7 || vmaxc > vmax + 1.0e-7;
        if !outside {
            return Ok(pcurve);
        }
    }
    calcul_droite(p2d1, xdir, ydir)
}

/// `OrientationIcNonVive` and `OrientationIcplusNonVive`, ChFi3d_Builder_CnCrn.cxx lines 685 and 723: the orientation on
/// the face of the curve from an edge to the next one, when the first or the second of them has a fillet. `orinterf` is that
/// of the line of the fillet on that face. `follows` says that the curve runs on where the line comes from: the first
/// fillet does not start at the vertex, or the second one does.
fn orientation_beside_fillet(orinterf: Orientation, follows: bool) -> Orientation {
    if (orinterf == Orientation::Forward) == follows {
        Orientation::Forward
    } else {
        Orientation::Reversed
    }
}

/// The orientation of a vertex or an edge in a shape that is taken forward.
fn orientation_in(e: &Shape, of: &Shape, kind: ShapeEnum) -> Option<Orientation> {
    let forward = of.oriented(Orientation::Forward);
    Explorer::new(&forward, kind, ShapeEnum::Shape).find(|ex| e.is_same(ex)).map(|ex| ex.orientation())
}

/// `OrientationAreteViveConsecutive`, ChFi3d_Builder_CnCrn.cxx line 762: the same between two edges without a fillet.
fn orientation_arete_vive_consecutive(fviveicicplus: &Face, eviveic: &Edge, v1: &Vertex) -> Orientation {
    let orinterf = orientation_in(eviveic, fviveicicplus, ShapeEnum::Edge).unwrap_or(Orientation::Forward);
    // if V1 is vertex REVERSED of edge ic the curve has the same orientation as ic
    orientation_beside_fillet(orinterf, top_exp::last_vertex(eviveic, false).is_same(v1))
}

/// `PerformTwoCornerSameExt`, ChFi3d_Builder_CnCrn.cxx line 813: two fillets that end in the same two points, by the
/// intersection of their surfaces. `false` when that does not run between the points.
fn perform_two_corner_same_ext(
    dstr: &DataStructure,
    (stripe1, index1, sens1): (&HStripe, i32, i32),
    (stripe2, index2, sens2): (&HStripe, i32, i32),
) -> Result<bool> {
    let hfd1 = surf_data_at(stripe1.get().set_of_surf_data(), index1)?;
    let hfd2 = surf_data_at(stripe2.get().set_of_surf_data(), index2)?;
    let (fd1, fd2) = (hfd1.get(), hfd2.get());
    let (first1, first2) = (sens1 == 1, sens2 == 1);
    let (com11, com12, com21) = (fd1.vertex(first1, 1), fd1.vertex(first1, 2), fd2.vertex(first2, 1));
    let (indic1, indic2) = (fd1.surf(), fd2.surf());
    let (fi11, fi12, fi21, fi22) =
        (fd1.interference_on_s1(), fd1.interference_on_s2(), fd2.interference_on_s1(), fd2.interference_on_s2());

    let pfi11 = super::builder::end_on_surf(fi11, first1)?;
    let pfi12 = super::builder::end_on_surf(fi12, first1)?;
    // The first points of both fillets are the same one.
    let same_way = com11.point().distance(com21.point()) < 1.0e-4;
    let (pfi21, pfi22) = if same_way { (fi21, fi22) } else { (fi22, fi21) };
    let pfi21 = super::builder::end_on_surf(pfi21, first2)?;
    let pfi22 = super::builder::end_on_surf(pfi22, first2)?;
    let (pardeb, parfin) = (on_both(&pfi11, &pfi21), on_both(&pfi12, &pfi22));

    let hs1 = bound_surf(dstr, &hfd1, 1, 2)?;
    let hs2 = bound_surf(dstr, &hfd2, 1, 2)?;
    let (mut cint, mut c2dint1, mut c2dint2, mut tol) = (None, None, None, 0.0);
    if !compute_curves(
        &hs1.into(),
        &hs2.into(),
        &pardeb,
        &parfin,
        &mut cint,
        &mut c2dint1,
        &mut c2dint2,
        1.0e-4,
        1.0e-5,
        &mut tol,
        true,
    )? {
        return Ok(false);
    }
    let cint = there(cint, "ChFi3d_ComputeCurves")?;
    let p1 = cint.d0(cint.first_parameter())?;
    let p2 = cint.d0(cint.last_parameter())?;
    let at_end = |com: &ChFiDSCommonPoint| com.point().distance(&p1) < 1.0e-4 || com.point().distance(&p2) < 1.0e-4;
    if !(at_end(com11) && at_end(com12)) {
        return Ok(false);
    }

    let mut indpoint1 = index_point_in_ds(com11, dstr)?;
    let mut indpoint2 = index_point_in_ds(com12, dstr)?;
    stripe1.change(|s| {
        s.in_ds(first1, 1);
        s.set_index_point(indpoint1, first1, 1);
        s.set_index_point(indpoint2, first1, 2);
    });
    stripe2.change(|s| {
        s.in_ds(first2, 1);
        let (i1, i2) = if same_way { (indpoint1, indpoint2) } else { (indpoint2, indpoint1) };
        s.set_index_point(i1, first2, 1);
        s.set_index_point(i2, first2, 2);
    });

    let face1 = dstr.shape(fd1.index_of_s1(), true);
    let trafil1 = face1.orientation().compose(fd1.orientation());
    let trafil1 = fi11.transition().reverse().compose(trafil1);
    let indcurve = dstr.add_curve(&mut DSCurve::new(Some(cint.clone()), tol, false));
    let stemp = surface_of(&topods::face(&face1)?)?;
    let on_face = |par: f64| -> Result<Pnt> {
        let p2d = there(fi11.p_curve_on_face(), "ChFiDS_FaceInterference::PCurveOnFace")?.d0(par)?;
        Ok(stemp.d0(p2d.x(), p2d.y())?)
    };
    let p4 = on_face(fi11.last_parameter())?;
    let p3 = on_face(fi11.first_parameter())?;
    let mut orpcurve =
        if p1.distance(&p4) < 1.0e-4 || p2.distance(&p3) < 1.0e-4 { trafil1 } else { trafil1.reverse() };
    if com11.point().distance(&p1) > 1.0e-4 {
        std::mem::swap(&mut indpoint1, &mut indpoint2);
    }
    add_ends(
        dstr,
        indcurve,
        CurveEnd::point(indpoint1, cint.first_parameter()),
        CurveEnd::point(indpoint2, cint.last_parameter()),
    )?;
    add_to_surface(dstr, indic1, fil_curve_in_ds(indcurve, indic1, c2dint1.as_ref(), orpcurve)?);
    if fd1.orientation() == fd2.orientation() {
        orpcurve = orpcurve.reverse();
    }
    add_to_surface(dstr, indic2, fil_curve_in_ds(indcurve, indic2, c2dint2.as_ref(), orpcurve)?);
    Ok(true)
}

/// `CpOnEdge`, ChFi3d_Builder_CnCrn.cxx line 958: does a surface of a fillet end on one of two edges?
fn cp_on_edge(stripe: &HStripe, num: i32, isfirst: bool, eadj1: &Edge, eadj2: &Edge) -> Result<bool> {
    let sd = surf_data_at(stripe.get().set_of_surf_data(), num)?.get();
    for on_s in [1, 2] {
        let cp = sd.vertex(isfirst, on_s);
        if cp.is_on_arc() && (cp.arc()?.is_same(eadj1) || cp.arc()?.is_same(eadj2)) {
            return Ok(true);
        }
    }
    Ok(false)
}

/// `RemoveSurfData`, ChFi3d_Builder_CnCrn.cxx line 991: takes the surfaces out of each stripe that lie beyond the last one
/// that ends on an edge beside it.
fn remove_surf_data(
    my_v_data_map: &ChFiDSStripeMap,
    my_ef_map: &ChFiDSMap,
    edgecouture: &Edge,
    facecouture: &Face,
    v1: &Vertex,
) -> Result<()> {
    for stripe in my_v_data_map.find_from_key(v1)? {
        let nbsurf = stripe.get().set_of_surf_data().len() as i32;
        if nbsurf == 1 {
            continue;
        }
        let mut sense = 0;
        let num = index_of_surf_data(v1, stripe, &mut sense)?;
        let isfirst = sense == 1;
        let ecur = stripe_edge(stripe, isfirst)?;
        let (mut f1, mut f2) = (Face::default(), Face::default());
        edge_common_faces(my_ef_map.find_from_key(&ecur)?, &mut f1, &mut f2)?;
        // The edge at the vertex beside the fillet on one of its faces.
        let beside = |f: &Face| -> Result<Edge> {
            let mut e = Edge::default();
            if f.is_same(facecouture) {
                e = edgecouture.clone();
            } else {
                cherche_element(v1, &ecur, f, &mut e, &mut Vertex::default())?;
            }
            // The C++ looks up the faces of this edge and does nothing with them.
            edge_common_faces(my_ef_map.find_from_key(&e)?, &mut Face::default(), &mut Face::default())?;
            Ok(e)
        };
        let (eadj1, eadj2) = (beside(&f1)?, beside(&f2)?);
        if isfirst {
            // among surfdatas find the greatest indice ind so that surfdata could have one of commonpoint on Eadj1 and
            // Eadj2, remove surfdata from 1 to ind-1
            let mut ind = 0;
            for i in 1..=nbsurf {
                if cp_on_edge(stripe, i, isfirst, &eadj1, &eadj2)? {
                    ind = i;
                }
            }
            if ind >= 2 {
                remove_sd(stripe, 1, ind - 1)?;
            }
        } else {
            // among surfdatas find the smallest indice ind so that surfdata could have one of commonpoint on Eadj1 and
            // Eadj2, remove surfdata from ind+1 to num
            let mut ind = num;
            for i in (1..=num).rev() {
                if cp_on_edge(stripe, i, isfirst, &eadj1, &eadj2)? {
                    ind = i;
                }
            }
            if ind < num {
                remove_sd(stripe, ind + 1, num)?;
            }
        }
    }
    Ok(())
}

/// The first or the last edge of a stripe.
fn stripe_edge(stripe: &HStripe, first: bool) -> Result<Edge> {
    let spine = super::builder::spine_of(stripe)?.get();
    Ok(spine.edges(if first { 1 } else { spine.nb_edges() })?.clone())
}

/// `ParametrePlate`, ChFi3d_Builder_CnCrn.cxx line 1084: the parameters on the plate of a point that is an end of one of
/// the first `n3d` borders, those of the last end looked at when there is none.
fn parametre_plate(
    n3d: usize,
    curves2d: &[Option<HCurve2d>],
    surf: &HSurface,
    point: &Pnt,
    apperror: f64,
) -> Result<Pnt2d> {
    let mut uv = Pnt2d::default();
    for c in curves2d.iter().take(n3d) {
        let c = there(c.as_ref(), "GeomPlate_BuildPlateSurface::Curves2d")?;
        for par in [c.first_parameter(), c.last_parameter()] {
            uv = c.d0(par)?;
            if surf.d0(uv.x(), uv.y())?.is_equal(point, apperror) {
                return Ok(uv);
            }
        }
    }
    Ok(uv)
}

/// `SummarizeNormal`, ChFi3d_Builder_CnCrn.cxx line 1113: adds the normal of a face at an end of an edge to a sum, which
/// keeps the length 1.
fn summarize_normal(v1: &Vertex, fcur: &Face, ecur: &Edge, sum_face_normal_at_v1: &mut Vec3) -> Result<()> {
    let (mut uv1, uv2) = brep_tool::uv_points_face(ecur, fcur);
    if !v1.is_same(&top_exp::first_vertex(ecur, false)) {
        uv1 = uv2;
    }
    let d = surface_of(fcur)?.d1(uv1.x(), uv1.y())?;
    let mut n = d.d1u.crossed(&d.d1v);
    if fcur.orientation() == Orientation::Reversed {
        n.reverse();
    }
    if n.square_magnitude() <= precision::p_confusion() {
        return Ok(());
    }
    unchecked::normalize(&mut n);
    *sum_face_normal_at_v1 = sum_face_normal_at_v1.added(&n);
    unchecked::normalize(sum_face_normal_at_v1);
    Ok(())
}

/// `PlateOrientation`, ChFi3d_Builder_CnCrn.cxx line 1180: the orientation of the plate against `the_ref_dir`. It can have
/// a sharp angle with a fillet beside it, and can even be twisted, so the whole border tells.
fn plate_orientation(
    the_plate_surf: &HSurface,
    the_pc_arr: &[Option<HCurve2d>],
    the_ref_dir: &Vec3,
) -> Result<Orientation> {
    const NO_CURVE: &str = "GeomPlate_BuildPlateSurface::Curves2d";
    let middle = |c: &HCurve2d| -> Result<Pnt> {
        let uv = c.d0((c.first_parameter() + c.last_parameter()) / 2.0)?;
        Ok(the_plate_surf.d0(uv.x(), uv.y())?)
    };
    let (mut sum_scal1, mut sum_scal2) = (0.0, 0.0);
    let mut pp1 = middle(there(the_pc_arr.last().and_then(|c| c.as_ref()), NO_CURVE)?)?;
    for a_pc in the_pc_arr {
        let a_pc = there(a_pc.as_ref(), NO_CURVE)?;
        let uv = a_pc.d0(a_pc.first_parameter())?;
        let d = the_plate_surf.d1(uv.x(), uv.y())?;
        let pp2 = d.p;
        let mut n1 = d.d1u.crossed(&d.d1v);
        unchecked::normalize(&mut n1);

        let pp3 = middle(a_pc)?;
        let (vv1, vv2) = (Vec3::from_points(&pp2, &pp1), Vec3::from_points(&pp2, &pp3));
        let mut n2 = vv2.crossed(&vv1);
        unchecked::normalize(&mut n2);

        sum_scal1 += n1.dot(&n2);
        sum_scal2 += n2.dot(the_ref_dir);
        pp1 = pp3;
    }
    Ok(if sum_scal2 * sum_scal1 > 0.0 { Orientation::Forward } else { Orientation::Reversed })
}

/// Does the border of a plate go round it against the clock in its parameters, each curve from its start to its end?
fn turns_left(border: &[Option<HCurve2d>]) -> Result<bool> {
    const PARTS: i32 = 8;
    let mut points = vec![];
    for c in border {
        let c = there(c.as_ref(), "GeomPlate_BuildPlateSurface::Curves2d")?;
        for i in 0..PARTS {
            let t = f64::from(i) / f64::from(PARTS);
            points.push(c.d0((1.0 - t) * c.first_parameter() + t * c.last_parameter())?);
        }
    }
    let Some(o) = points.first() else { return Ok(true) };
    let twice = |a: &Pnt2d, b: &Pnt2d| Vec2d::from_points(o, a).crossed(&Vec2d::from_points(o, b));
    Ok(points.windows(2).map(|q| twice(&q[0], &q[1])).sum::<f64>() > 0.0)
}

/// A table with a value for each pair of places round the vertex.
struct Grid<T>(Vec<Vec<T>>);

impl<T: Clone + Default> Grid<T> {
    fn new(size: usize) -> Self {
        Grid(vec![vec![T::default(); size]; size])
    }

    fn at(&self, a: usize, b: usize) -> &T {
        &self.0[a][b]
    }

    fn set(&mut self, a: usize, b: usize, value: T) {
        self.0[a][b] = value;
    }

    /// The same value from `a` to `b` and from `b` to `a`.
    fn set_both(&mut self, a: usize, b: usize, value: T) {
        self.0[a][b] = value.clone();
        self.0[b][a] = value;
    }
}

/// The edges round the vertex and what is known of each, in the names of the C++. The place `ic` goes from 0 to
/// `nedge - 1`; the lists have places beyond that, which the C++ looks at too.
struct Top<'a> {
    dstr: &'a DataStructure,
    v1: Vertex,
    nedge: usize,
    nconges: i32,
    /// `edgelibre1` and `edgelibre2`: the two edges of an open shell.
    edgelibre: [Edge; 2],
    /// The two free edges go on in one line.
    droit: bool,
    couture: bool,
    edgecouture: Edge,
    facecouture: Face,
    /// The stripe of an edge that has a fillet.
    cd: Vec<Option<HStripe>>,
    /// The side of the fillet that lies on the face behind it.
    jf: Vec<i32>,
    /// The index of the surface of the stripe at the vertex.
    index: Vec<i32>,
    /// 1 when the edge or the stripe starts at the vertex, otherwise -1.
    sens: Vec<i32>,
    evive: Vec<Shape>,
    /// The face between two edges, and its index.
    fvive: Grid<Face>,
    numfa: Grid<i32>,
    /// `i(a, b)` and `p(a, b)`: the index of the surface and the parameter where fillet or edge `a` ends on the side of
    /// `b`.
    i: Grid<i32>,
    p: Grid<f64>,
    /// The two fillets cross on the face between them.
    oksea: Vec<bool>,
    /// The edge has no fillet.
    sharp: Vec<bool>,
    /// The two faces of the edge go on smoothly.
    regul: Vec<bool>,
    ponctuel: Vec<bool>,
    samedge: Vec<bool>,
    /// The curve to the next edge runs over more than one face.
    moresurf: Vec<bool>,
    /// The first of the two free edges: there is no face behind it.
    libre: Vec<bool>,
    tangentregul: Vec<bool>,
    is_g1: Vec<bool>,
    /// `Fproj`: the faces that a curve runs over.
    fproj: Vec<Shape>,
    sum_face_normal_at_v1: Vec3,
    repaired: bool,
}

impl<'a> Top<'a> {
    fn new(dstr: &'a DataStructure, v1: Vertex, nedge: usize, nconges: i32) -> Self {
        let size = 2 * nedge + 1;
        let no = vec![false; size];
        Self {
            dstr,
            v1,
            nedge,
            nconges,
            edgelibre: Default::default(),
            droit: false,
            couture: false,
            edgecouture: Edge::default(),
            facecouture: Face::default(),
            cd: vec![None; size],
            jf: vec![0; size],
            index: vec![0; size],
            sens: vec![0; size],
            evive: vec![Shape::default(); size],
            fvive: Grid::new(size),
            numfa: Grid::new(size),
            i: Grid::new(size),
            p: Grid::new(size),
            oksea: no.clone(),
            sharp: no.clone(),
            regul: no.clone(),
            ponctuel: no.clone(),
            samedge: no.clone(),
            moresurf: no.clone(),
            libre: no.clone(),
            tangentregul: no.clone(),
            is_g1: no,
            fproj: Vec::new(),
            sum_face_normal_at_v1: Vec3::default(),
            repaired: false,
        }
    }

    /// `(icplus, icmoins)`.
    fn beside(&self, ic: usize) -> (usize, usize) {
        indices(self.nedge, ic)
    }

    fn stripe(&self, ic: usize) -> Result<&HStripe> {
        there(self.cd[ic].as_ref(), "PerformMoreThreeCorner: an edge without a stripe")
    }

    /// `TopoDS::Edge(Evive.Value(ic))`.
    fn edge(&self, ic: usize) -> Result<Edge> {
        Ok(topods::edge(&self.evive[ic])?)
    }

    fn isfirst(&self, ic: usize) -> bool {
        self.sens[ic] == 1
    }

    fn is_free(&self, e: &Shape) -> bool {
        self.edgelibre.iter().any(|l| e.is_same(l))
    }

    fn surf_data(&self, ic: usize, nb: i32) -> Result<HSurfData> {
        surf_data_at(self.stripe(ic)?.get().set_of_surf_data(), nb)
    }

    /// `SurfIndex`, ChFi3d_Builder_CnCrn.cxx line 1152.
    fn surf_index(&self, ic: usize, nb: i32, surf_type: SurfType) -> Result<i32> {
        let sd = self.surf_data(ic, nb)?.get();
        Ok(match surf_type {
            SurfType::Surface => sd.surf(),
            SurfType::Face1 => sd.index_of_s1(),
            SurfType::Face2 => sd.index_of_s2(),
        })
    }

    /// The index of the face on the side `on_s` of a surface of a fillet.
    fn face_index(&self, ic: usize, nb: i32, on_s: i32) -> Result<i32> {
        self.surf_index(ic, nb, if on_s == 1 { SurfType::Face1 } else { SurfType::Face2 })
    }

    /// `CD.Value(ic)->SetOfSurfData()->Value(nb)->ChangeVertex(isfirst, OnS)`.
    fn common_point(&self, ic: usize, nb: i32, on_s: i32) -> Result<ChFiDSCommonPoint> {
        Ok(self.surf_data(ic, nb)?.get().vertex(self.isfirst(ic), on_s).clone())
    }

    /// `Calcul_Param`, ChFi3d_Builder_CnCrn.cxx line 150: the parameter of the end of a surface of a fillet at the vertex.
    fn calcul_param(&self, ic: usize, jfposit: i32, indice: i32) -> Result<f64> {
        let sd = self.surf_data(ic, indice)?.get();
        let fi = if jfposit == 2 { sd.interference_on_s2() } else { sd.interference_on_s1() };
        Ok(fi.parameter(self.isfirst(ic)))
    }

    /// `Calcul_P2dOnSurf`, ChFi3d_Builder_CnCrn.cxx line 168: a point of a line of a fillet, on the fillet.
    fn calcul_p2d_on_surf(&self, ic: usize, jfposit: i32, indice: i32, param: f64) -> Result<Pnt2d> {
        let sd = self.surf_data(ic, indice)?.get();
        let fi = if jfposit == 1 { sd.interference_on_s1() } else { sd.interference_on_s2() };
        Ok(there(fi.p_curve_on_surf(), "ChFiDS_FaceInterference::PCurveOnSurf")?.d0(param)?)
    }

    /// The same point in space.
    fn point_of_line(&self, ic: usize, jfposit: i32, indice: i32, param: f64) -> Result<Pnt> {
        let p2 = self.calcul_p2d_on_surf(ic, jfposit, indice, param)?;
        let surf = surface_in_ds(self.dstr, self.surf_index(ic, indice, SurfType::Surface)?)?;
        Ok(surf.d0(p2.x(), p2.y())?)
    }

    /// The two ends of the fillet `ic`: on the side of the edge before and on that of the edge behind it.
    fn ends_of_fillet(&self, ic: usize) -> Result<[Pnt; 2]> {
        let (icplus, icmoins) = self.beside(ic);
        let (i, p) = (&self.i, &self.p);
        Ok([
            self.point_of_line(ic, 3 - self.jf[ic], *i.at(ic, icmoins), *p.at(ic, icmoins))?,
            self.point_of_line(ic, self.jf[ic], *i.at(ic, icplus), *p.at(ic, icplus))?,
        ])
    }

    /// The vertex and the first or last edge that lies there: 1 when it starts at the vertex.
    fn sense_of(&self, e: &Edge) -> i32 {
        if top_exp::first_vertex(e, false).is_same(&self.v1) {
            1
        } else {
            -1
        }
    }

    /// An edge without a fillet at the place `ii`.
    fn put_sharp(&mut self, ii: usize, e: &Edge) {
        self.cd[ii] = None;
        self.index[ii] = 0;
        self.sens[ii] = self.sense_of(e);
        self.sharp[ii] = true;
        self.evive[ii] = e.as_shape().clone();
        self.jf[ii] = 0;
    }

    /// The face behind the edge at the place `ii`.
    fn put_face(&mut self, ii: usize, f: &Face) {
        let icplus = self.beside(ii).0;
        self.fvive.set_both(ii, icplus, f.clone());
        let n = self.dstr.add_shape(f);
        self.numfa.set_both(ii, icplus, n);
    }

    /// Goes round the vertex from edge to edge over the faces between them, and finds the stripes on the edges.
    fn parse(&mut self, stripes: &[HStripe], ef_map: &ChFiDSMap) -> Result<()> {
        let dstr = self.dstr;
        let v1 = self.v1.clone();
        let mut ecur = Edge::default();
        let mut enext = Edge::default();
        let mut vv = Vertex::default();
        let mut fcur = Face::default();
        for cnext in stripes {
            self.cd[0] = Some(cnext.clone());
            let mut sense = 0;
            self.index[0] = index_of_surf_data(&v1, cnext, &mut sense)?;
            self.sens[0] = sense;
            let n = self.surf_index(0, self.index[0], SurfType::Face2)?;
            self.numfa.set_both(0, 1, n);
            fcur = face_in_ds(dstr, n)?;
            self.fvive.set_both(0, 1, fcur.clone());
            self.jf[0] = 2;
            ecur = stripe_edge(cnext, self.isfirst(0))?;
            self.evive[0] = ecur.as_shape().clone();
            cherche_edge(&v1, &self.evive, &fcur, &mut enext, &mut vv)?;
            if !enext.is_null() {
                break;
            }
        }
        // find sum of all face normals at V1
        summarize_normal(&v1, &fcur, &ecur, &mut self.sum_face_normal_at_v1)?;

        let mut nbcouture = 0;
        let mut ii = 1;
        while ii < self.nedge {
            occt_parallel::tick();
            if fcur.is_same(&self.facecouture) && nbcouture == 0 {
                enext = self.edgecouture.clone();
                nbcouture += 1;
            } else {
                cherche_edge(&v1, &self.evive, &fcur, &mut enext, &mut vv)?;
            }
            if enext.is_null() {
                return Err(Error::Construction("PerformMoreThreeCorner: pb in the parsing of edges and faces"));
            }
            if self.is_free(&enext) {
                self.put_sharp(ii, &enext);
                self.put_face(ii, &fcur);
                ii += 1;
                ecur = self.edgelibre[usize::from(enext.is_same(&self.edgelibre[0]))].clone();
                edge_common_faces(ef_map.find_from_key(&ecur)?, &mut Face::default(), &mut fcur)?;
                self.put_face(ii, &fcur);
                self.put_sharp(ii, &ecur);
            } else {
                // it is found if Enext is in the map of stripes
                let mut found = None;
                for stripe in stripes {
                    let mut sense = 0;
                    let index = index_of_surf_data(&v1, stripe, &mut sense)?;
                    if enext.is_same(stripe_edge(stripe, sense == 1)?.as_shape()) {
                        found = Some((stripe, index, sense));
                        break;
                    }
                }
                if let Some((stripe, index, sense)) = found {
                    self.cd[ii] = Some(stripe.clone());
                    self.index[ii] = index;
                    self.sens[ii] = sense;
                    self.sharp[ii] = false;
                    self.evive[ii] = enext.as_shape().clone();
                } else {
                    // edge ii is alive
                    self.put_sharp(ii, &enext);
                }
                // Face Fnext!=Fcur containing Enext
                let mut fnext = fcur.clone();
                cherche_face1(ef_map.find_from_key(&enext)?, &fcur, &mut fnext)?;
                self.put_face(ii, &fnext);
                if found.is_some() {
                    self.find_side(ii)?;
                }
                ecur = enext.clone();
                fcur = fnext;
                // find sum of all face normales at V1
                summarize_normal(&v1, &fcur, &ecur, &mut self.sum_face_normal_at_v1)?;
            }
            ii += 1;
        }
        Ok(())
    }

    /// It is checked if numfa corresponds to IndexOfS1 or IndexOfS2, and jf is updated. If it is not the case, the face
    /// before the fillet tells its side, and numfa and Fvive get the other one.
    fn find_side(&mut self, ii: usize) -> Result<()> {
        let (icplus, icmoins) = self.beside(ii);
        let index = self.index[ii];
        let numface2 = self.surf_index(ii, index, SurfType::Face2)?;
        if numface2 == *self.numfa.at(ii, icplus) {
            self.jf[ii] = 2;
            return Ok(());
        }
        let numface1 = self.surf_index(ii, index, SurfType::Face1)?;
        if numface1 == *self.numfa.at(ii, icplus) {
            self.jf[ii] = 1;
            return Ok(());
        }
        for (here, there, jf) in [(numface1, numface2, 2), (numface2, numface1, 1)] {
            if here == *self.numfa.at(icmoins, ii) {
                self.jf[ii] = jf;
                let f = face_in_ds(self.dstr, there)?;
                self.put_face(ii, &f);
            }
        }
        Ok(())
    }

    /// Finds the edges over which the faces go on smoothly. One that runs on in another edge is not regular.
    fn find_regular(&mut self, ef_map: &ChFiDSMap) -> Result<()> {
        for ic in 0..self.nedge {
            if self.sharp[ic] {
                let ecur = self.edge(ic)?;
                if !ecur.is_same(&self.edgecouture) {
                    let (mut f1, mut f2) = (Face::default(), Face::default());
                    edge_common_faces(ef_map.find_from_key(&ecur)?, &mut f1, &mut f2)?;
                    self.regul[ic] = is_tangent_faces(&ecur, &f1, &f2, GeomAbsShape::G1)?;
                }
            }
        }
        for ic in 0..self.nedge {
            if !self.regul[ic] {
                continue;
            }
            let ereg = self.edge(ic)?;
            for ind in 0..self.nedge {
                if ind != ic {
                    let ang = angle_edge(&self.v1, &self.edge(ind)?, &ereg)?.abs();
                    if ang < 0.01 || (ang - PI).abs() < 0.01 {
                        self.regul[ic] = false;
                        self.tangentregul[ic] = true;
                        break;
                    }
                }
            }
        }
        Ok(())
    }

    /// `deuxconges`: there are two fillets on two tangent edges that are not free borders, and the connecting curves start
    /// from the fillet and end on top. With 4 edges also when the two other edges are tangent.
    fn two_tangent_fillets(&self) -> Result<bool> {
        if self.nconges != 2 {
            return Ok(false);
        }
        for ic in 0..self.nedge {
            let icplus = self.beside(ic).0;
            if !self.sharp[ic]
                && !self.sharp[icplus]
                && angle_edge(&self.v1, &self.edge(ic)?, &self.edge(icplus)?)?.abs() < 0.01
            {
                return Ok(true);
            }
        }
        if self.nedge == 4 {
            for ic in 0..self.nedge {
                let icplus = self.beside(ic).0;
                let (e1, e2) = (self.edge(ic)?, self.edge(icplus)?);
                if self.sharp[ic] && self.sharp[icplus] && !self.is_free(&e1) && !self.is_free(&e2) {
                    let ang = angle_edge(&self.v1, &e1, &e2)?.abs();
                    if ang < 0.01 || (ang - PI).abs() < 0.01 {
                        return Ok(true);
                    }
                }
            }
        }
        Ok(false)
    }

    /// One fillet at the vertex ends `OnSame`, and one `OnDiff`.
    fn is_on_same_diff(&self) -> Result<bool> {
        let (mut is_on_same, mut is_on_diff) = (false, false);
        for ic in (0..self.nedge).filter(|&ic| !self.sharp[ic]) {
            match super::builder::spine_of(self.stripe(ic)?)?.get().status(self.isfirst(ic)) {
                ChFiDSState::OnSame => is_on_same = true,
                ChFiDSState::OnDiff => is_on_diff = true,
                _ => {}
            }
        }
        Ok(is_on_same && is_on_diff)
    }

    /// If the commonpoint of the fillet `beside` is on another edge that goes on where the edge `arc` ends, that one takes
    /// the place `ic`. The face between it and the fillet is found anew if it does not belong to it.
    fn edge_of_common_point(
        &mut self,
        (ic, arc): (usize, &Edge),
        beside: usize,
        on_s: i32,
        other: usize,
        ef_map: &ChFiDSMap,
    ) -> Result<()> {
        let cp = self.common_point(beside, self.index[beside], on_s)?;
        if !cp.is_on_arc() {
            return Ok(());
        }
        let mut angedg = PI;
        let (mut vcom, mut trouve) = (Vertex::default(), false);
        cherche_vertex(arc, cp.arc()?, &mut vcom, &mut trouve)?;
        if trouve {
            angedg = angle_edge(&vcom, arc, cp.arc()?)?.abs();
        }
        if cp.arc()?.is_same(arc) || !((angedg - PI).abs() < 0.01) {
            return Ok(());
        }
        self.evive[ic] = cp.arc()?.as_shape().clone();
        let (mut f1, mut f2) = (Face::default(), Face::default());
        edge_common_faces(ef_map.find_from_key(cp.arc()?)?, &mut f1, &mut f2)?;
        let f = self.fvive.at(ic, beside);
        if !f.is_same(&f1) && !f.is_same(&f2) {
            let f = if self.fvive.at(ic, other).is_same(&f2) { f1 } else { f2 };
            self.fvive.set_both(ic, beside, f.clone());
            let n = self.dstr.add_shape(&f);
            self.numfa.set_both(ic, beside, n);
        }
        self.samedge[ic] = true;
        let par = cp.parameter_on_arc()?;
        self.p.set(ic, beside, par);
        self.p.set(ic, other, par);
        self.i.set(ic, beside, 1);
        Ok(())
    }

    /// The same for all edges, with the fillets behind and before them.
    fn edges_of_common_points(&mut self, ef_map: &ChFiDSMap) -> Result<()> {
        for ic in 0..self.nedge {
            if !self.sharp[ic] {
                continue;
            }
            let (icplus, icmoins) = self.beside(ic);
            // The place may get another edge between the two.
            let arc = self.edge(ic)?;
            if !self.sharp[icplus] {
                self.edge_of_common_point((ic, &arc), icplus, 3 - self.jf[icplus], icmoins, ef_map)?;
            }
            if !self.sharp[icmoins] {
                self.edge_of_common_point((ic, &arc), icmoins, self.jf[icmoins], icplus, ef_map)?;
            }
        }
        Ok(())
    }

    /// The minimum recoil distance that can't be exceeded.
    fn shortest_edge(&self) -> Result<f64> {
        let mut distmin = 1.0e30;
        for ic in 0..self.nedge {
            let edgemin =
                if self.sharp[ic] { self.edge(ic)? } else { stripe_edge(self.stripe(ic)?, self.isfirst(ic))? };
            let v = vertex_pnt(&top_exp::first_vertex(&edgemin, false))?;
            let dst = v.distance(&vertex_pnt(&top_exp::last_vertex(&edgemin, false))?) / 1.5;
            if dst < distmin {
                distmin = dst;
            }
        }
        Ok(distmin)
    }

    /// Cuts the stripe `ic` back to its surface `at`, and notes the faces on the side `on_s` of the surfaces that go, in
    /// the order from its end to that surface, or the other way round with `from_cut`. The new index of `at` comes back.
    fn cut_stripe(&mut self, ic: usize, at: i32, on_s: i32, from_cut: bool) -> Result<i32> {
        let index = self.index[ic];
        let (ideb, ifin) = if self.isfirst(ic) { (index, at - 1) } else { (at + 1, index) };
        let mut nbs: Vec<i32> = if at < index { (at..=index).rev().collect() } else { (index..=at).collect() };
        if from_cut {
            nbs.reverse();
        }
        for nb in nbs {
            let f = face_in_ds(self.dstr, self.face_index(ic, nb, on_s)?)?;
            self.fproj.push(f.into_shape());
        }
        let stripe = self.stripe(ic)?.clone();
        remove_sd(&stripe, ideb, ifin)?;
        self.index[ic] = index_of_surf_data(&self.v1, &stripe, &mut 0)?;
        Ok(self.index[ic])
    }

    /// Calculate intersections between stripes and determine the parameters on each pcurve. The first answer is whether
    /// all fillets cross their neighbours, the second one whether a crossing lies farther from the vertex than `distmin`.
    fn cross_fillets(&mut self, distmin: f64) -> Result<(bool, bool)> {
        let som = vertex_pnt(&self.v1)?;
        let (mut inters, mut distmini) = (true, false);
        for ic in 0..self.nedge {
            let icplus = self.beside(ic).0;
            self.oksea[ic] = false;
            if !self.sharp[ic] && !self.sharp[icplus] {
                let (mut jf1, mut jfp, mut i1, mut i2, mut pa1, mut pa2) = (0, 0, 0, 0, 0.0, 0.0);
                // if two edges are tangent the intersection is not attempted (cts60046)
                let angedg = angle_edge(&self.v1, &self.edge(ic)?, &self.edge(icplus)?)?.abs();
                let ok = (angedg - PI).abs() > 0.01
                    && search_fd(
                        self.dstr,
                        self.stripe(ic)?,
                        self.stripe(icplus)?,
                        self.sens[ic],
                        self.sens[icplus],
                        &mut i1,
                        &mut i2,
                        &mut pa1,
                        &mut pa2,
                        self.index[ic],
                        self.index[icplus],
                        &mut Face::default(),
                        &mut false,
                        &mut jf1,
                        &mut jfp,
                    )?;
                // if there is an intersection it is checked if surfdata with the intersection corresponds to the first or
                // the last. If this is not the case, the surfdata are removed from SD
                if ok {
                    if i1 != self.index[ic] {
                        i1 = self.cut_stripe(ic, i1, 3 - jf1, false)?;
                    }
                    if i2 != self.index[icplus] {
                        i2 = self.cut_stripe(icplus, i2, 3 - jfp, true)?;
                    }
                    let pic = self.point_of_line(ic, jf1, i1, pa1)?;
                    if pic.distance(&som) > distmin {
                        distmini = true;
                    }
                    self.jf[ic] = jf1;
                    self.i.set(ic, icplus, i1);
                    self.i.set(icplus, ic, i2);
                    self.p.set(ic, icplus, pa1);
                    self.p.set(icplus, ic, pa2);
                }
                self.oksea[ic] = ok;
            }
            if !self.oksea[ic] {
                inters = false;
            }
        }
        Ok((inters, distmini))
    }

    /// The parameters where fillets and edges end that do not cross: on Pcurves the extremities of the stripe.
    fn ends_without_crossing(&mut self) -> Result<()> {
        for ic in 0..self.nedge {
            let (icplus, icmoins) = self.beside(ic);
            let icplus2 = self.beside(icplus).0;
            if self.oksea[ic] {
                continue;
            }
            // From `a` to `b`: the fillet `a` ends where it crosses the one on its other side, `other`, if it does.
            for (a, b, crossed, other, on_s) in [
                (ic, icplus, self.oksea[icmoins], icmoins, self.jf[ic]),
                (icplus, ic, self.oksea[icplus], icplus2, 3 - self.jf[icplus]),
            ] {
                if self.sharp[a] {
                    if !self.samedge[a] {
                        self.p.set(a, b, vertex_parameter(&self.v1, &self.edge(a)?)?);
                        self.i.set(a, b, 1);
                    }
                } else {
                    let nb = index_of_surf_data(&self.v1, self.stripe(a)?, &mut 0)?;
                    self.i.set(a, b, nb);
                    let para = if crossed { *self.p.at(a, other) } else { self.calcul_param(a, on_s, nb)? };
                    self.p.set(a, b, para);
                }
            }
        }
        Ok(())
    }

    /// Offset of parameters and removal of intersection points too close to the top.
    fn step_back(&mut self, distmini: bool) -> Result<()> {
        // calculate max distance to the top at each point
        let sommet = vertex_pnt(&self.v1)?;
        let mut distance = 0.0;
        let mut dists = vec![[0.0; 2]; self.nedge];
        for ic in (0..self.nedge).filter(|&ic| !self.sharp[ic]) {
            for (dist, pic) in dists[ic].iter_mut().zip(self.ends_of_fillet(ic)?) {
                *dist = sommet.distance(&pic);
                if *dist > distance {
                    distance = *dist;
                }
            }
        }
        for ic in 0..self.nedge {
            let (icplus, icmoins) = self.beside(ic);
            if self.sharp[ic] {
                let e = self.edge(ic)?;
                let c = BRepAdaptorCurve::new(&e)?;
                // to pass from 3D distance to a parametric distance
                let ec = if self.tangentregul[ic] { 0.0 } else { distance * 100.0 * c.resolution(0.01)? };
                let p = *self.p.at(ic, icmoins);
                let para = if self.sense_of(&e) == 1 { p + ec } else { p - ec };
                self.p.set(ic, icmoins, para);
                // it is necessary to be on to remain on the edge
                self.p.set(ic, icplus, para);
            } else if !distmini {
                let [dist1, dist2] = dists[ic];
                let starts = self.isfirst(ic);
                if !self.oksea[icmoins] || distance > 1.3 * dist1 {
                    let ec = distance - dist1;
                    self.oksea[icmoins] = false;
                    let p = *self.p.at(ic, icmoins);
                    self.p.set(ic, icmoins, if starts { p + ec } else { p - ec });
                }
                if !self.oksea[ic] || distance > 1.3 * dist2 {
                    self.oksea[ic] = false;
                    if self.nconges != 1 {
                        let parold = *self.p.at(ic, icplus);
                        let parnew = *self.p.at(ic, icmoins);
                        if (starts && parnew > parold) || (!starts && parnew < parold) {
                            self.p.set(ic, icplus, parnew);
                        }
                    }
                }
            }
        }
        Ok(())
    }

    /// It is attempted to limit the edge by a commonpoint. The largest tolerance of those that did comes back.
    fn limit_by_common_points(&mut self) -> Result<f64> {
        const TOLAPP: f64 = 1.0e-4;
        let sommet = vertex_pnt(&self.v1)?;
        let mut tolcp = 0.0;
        for ic in 0..self.nedge {
            if !self.sharp[ic] {
                continue;
            }
            let (icplus, icmoins) = self.beside(ic);
            let pe = BRepAdaptorCurve::new(&self.edge(ic)?)?.d0(*self.p.at(ic, icplus))?;
            let d_s = pe.distance(&sommet);
            // The end of the fillet behind the edge and that of the one before it.
            let mut cps = [ChFiDSCommonPoint::default(), ChFiDSCommonPoint::default()];
            let mut d = [0.0; 2];
            let sides = [(icplus, 3 - self.jf[icplus]), (icmoins, self.jf[icmoins])];
            for (k, &(b, on_s)) in sides.iter().enumerate() {
                if !self.sharp[b] {
                    cps[k] = self.common_point(b, *self.i.at(b, ic), on_s)?;
                    d[k] = cps[k].point().distance(&sommet);
                }
            }
            let samecompoint =
                !self.sharp[icmoins] && !self.sharp[icplus] && cps[0].point().distance(cps[1].point()) < TOLAPP;
            let mut limit = |top: &mut Self, k: usize| -> Result<()> {
                let par = cps[k].parameter_on_arc()?;
                top.p.set(ic, icmoins, par);
                top.p.set(ic, icplus, par);
                let (b, on_s) = sides[k];
                let para = top.calcul_param(b, on_s, *top.i.at(b, ic))?;
                top.p.set(b, ic, para);
                if cps[k].tolerance() > tolcp && cps[k].tolerance() < 1.0 {
                    tolcp = cps[k].tolerance();
                }
                Ok(())
            };
            if (d_s < d[0] || d_s < d[1]) && !samecompoint {
                // step back till Common Points without leaving the Edge ??
                if d[1] < d[0] && cps[0].is_on_arc() {
                    limit(self, 0)?;
                } else if cps[1].is_on_arc() {
                    limit(self, 1)?;
                }
            } else {
                // step back till Common Point only if it is very close
                for (k, ponctuel) in [(0, ic), (1, icmoins)] {
                    let cp = &cps[k];
                    if !self.sharp[sides[k].0]
                        && (cp.point().distance(&pe) < cp.tolerance() || samecompoint || self.nconges == 1)
                        && cp.is_on_arc()
                    {
                        self.ponctuel[ponctuel] = true;
                        limit(self, k)?;
                    }
                }
            }
        }
        Ok(tolcp)
    }

    /// In case of a free border the parameter corresponding to the common point on the free edge is chosen.
    fn limit_free_edges(&mut self) -> Result<()> {
        for ic in 0..self.nedge {
            let e = self.edge(ic)?;
            if !self.is_free(&e) {
                continue;
            }
            let (icplus, icmoins) = self.beside(ic);
            let indic = if self.libre[ic] { icmoins } else { icplus };
            if self.sharp[indic] {
                continue;
            }
            for on_s in [1, 2] {
                let cp1 = self.common_point(indic, self.index[indic], on_s)?;
                if cp1.is_on_arc() && cp1.arc()?.is_same(&e) {
                    let par = cp1.parameter_on_arc()?;
                    self.p.set(ic, icmoins, par);
                    self.p.set(ic, icplus, par);
                    break;
                }
            }
        }
        Ok(())
    }

    /// An end of `CurveHermite` at the edge or fillet `a`, on the side of `b`: on its curve on the side `on_s`.
    fn hermite_end(&self, a: usize, b: usize, on_s: i32) -> Result<HermiteEnd> {
        let curve = if self.sharp[a] {
            edge_curve(&self.edge(a)?)?.0
        } else {
            line_in_ds(self.dstr, self.stripe(a)?, *self.i.at(a, b), on_s)?
        };
        Ok(HermiteEnd { curve, par: *self.p.at(a, b), starts: self.isfirst(a) })
    }

    /// The face of the fillet `a` on the side of `b`, `on_s` of the fillet, or the one that the edge has there.
    fn face_beside(&self, a: usize, b: usize, on_s: i32) -> Result<Face> {
        if self.sharp[a] {
            return Ok(self.fvive.at(a, b).clone());
        }
        face_in_ds(self.dstr, self.face_index(a, *self.i.at(a, b), on_s)?)
    }

    /// If ic is a regular edge, one finds edge indfin which is not a regular edge, and constructs a curve 3d between edges
    /// (or stripes) icmoins and indfin. Then this curve is projected on all faces (nbface) that separate icmoins and
    /// indfin.
    fn project_over_regular_edges(&mut self, proj: &mut RegularProjections, nbface: &mut usize, error: &mut f64) -> Result<()> {
        let n = self.nedge;
        let mut ic = 0;
        while ic < n {
            occt_parallel::tick();
            if !self.regul[ic] {
                ic += 1;
                continue;
            }
            let (icplus, icmoins) = self.beside(ic);
            let mut indfin = icplus;
            let mut looked_at = 0;
            while self.regul[indfin] {
                occt_parallel::tick();
                indfin = after(n, indfin);
                looked_at += 1;
                if looked_at > n {
                    // The C++ never ends here.
                    return Err(Error::Domain("PerformMoreThreeCorner: only regular edges"));
                }
            }
            let indfinmoins = self.beside(indfin).1;
            *nbface = if indfin > icmoins { indfin - icmoins } else { n - (icmoins - indfin) };
            let mut lface = vec![self.face_beside(icmoins, ic, self.jf[icmoins])?.into_shape()];
            let (mut ledge, mut seqpr) = (Vec::new(), Vec::new());
            let mut ii = ic;
            for nf in 1..*nbface {
                let iiplus = after(n, ii);
                ledge.push(self.evive[ii].clone());
                seqpr.push(*self.p.at(ii, iiplus));
                if nf != *nbface - 1 {
                    lface.push(self.fvive.at(ii, iiplus).as_shape().clone());
                }
                ii = iiplus;
            }
            let jfp = 3 - self.jf[indfin];
            lface.push(self.face_beside(indfin, indfinmoins, jfp)?.into_shape());
            let jf = if self.jf[icmoins] == 1 { 1 } else { 2 };
            let jfp = if jfp == 1 { 1 } else { 2 };
            let on_faces = curve_hermite(
                &self.hermite_end(icmoins, ic, jf)?,
                &self.hermite_end(indfin, indfinmoins, jfp)?,
                *nbface,
                &ledge,
                &lface,
                &mut Vec::new(),
                &mut seqpr,
                error,
                self.repaired,
                self.repaired,
            )?;
            let mut ii = ic;
            for (ind, &par) in seqpr.iter().enumerate() {
                let (iiplus, iimoins) = self.beside(ii);
                self.p.set(ii, iiplus, par);
                self.p.set(ii, iimoins, par);
                proj.before[ii] = on_faces.at(ind);
                proj.behind[ii] = on_faces.at(ind + 1);
                ii = iiplus;
            }
            if !self.sharp[icmoins] && !self.sharp[indfin] {
                let mut ii = icmoins;
                while ii != indfin {
                    occt_parallel::tick();
                    self.is_g1[ii] = true;
                    ii = after(n, ii);
                }
            }
            ic += *nbface;
        }
        Ok(())
    }

    /// Case when the connecting curve between ic and icplus crosses many faces.
    fn project_over_many_faces(&mut self, over: &mut OverFaces, nbface: &mut usize, error: &mut f64) -> Result<()> {
        for ic in 0..self.nedge {
            let icplus = self.beside(ic).0;
            if self.oksea[ic] {
                continue;
            }
            let mut iface1 = *self.numfa.at(ic, icplus);
            let mut iface2 = *self.numfa.at(icplus, ic);
            if !self.sharp[ic] {
                iface1 = self.face_index(ic, *self.i.at(ic, icplus), self.jf[ic])?;
            }
            if !self.sharp[icplus] {
                let on_s = if self.jf[icplus] == 1 { 2 } else { 1 };
                iface2 = self.face_index(icplus, *self.i.at(icplus, ic), on_s)?;
            }
            let face1 = face_in_ds(self.dstr, iface1)?;
            let face2 = face_in_ds(self.dstr, iface2)?;
            if face1.is_same(&face2) {
                continue;
            }
            if self.fproj.is_empty() {
                self.fproj.push(face1.as_shape().clone());
                self.fproj.push(face2.as_shape().clone());
            }
            self.moresurf[ic] = true;
            *nbface = self.fproj.len();
            for (at, f) in [(*nbface - 1, &face2), (0, &face1)] {
                if !self.fproj[at].is_same(f) {
                    self.fproj[at] = f.as_shape().clone();
                }
            }
            let mut edge = Edge::default();
            for w in self.fproj.windows(2) {
                cherche_edge1(&topods::face(&w[0])?, &topods::face(&w[1])?, &mut edge)?;
                over.ecom.push(edge.as_shape().clone());
                over.parcom.push(vertex_parameter(&top_exp::first_vertex(&edge, false), &edge)?);
            }
            let jf = if self.jf[ic] == 1 { 1 } else { 2 };
            let jfp = if 3 - self.jf[icplus] == 1 { 1 } else { 2 };
            curve_hermite(
                &self.hermite_end(ic, icplus, jf)?,
                &self.hermite_end(icplus, ic, jfp)?,
                *nbface,
                &over.ecom,
                &self.fproj,
                &mut over.eproj,
                &mut over.parcom,
                error,
                self.repaired,
                false,
            )?;
            const ONE_FACE: &str = "PerformMoreThreeCorner: a curve over one face";
            let last = there(nbface.checked_sub(2), ONE_FACE)?;
            over.ecom.push(there(over.ecom.get(last).cloned(), ONE_FACE)?);
            over.parcom.push(there(over.parcom.get(last).copied(), ONE_FACE)?);
        }
        Ok(())
    }

    /// Case when two fillets have the same commonpoints: one continues then by intersection. `true` when that made the
    /// corner.
    fn intersect_two_fillets(&self) -> Result<bool> {
        let fillets: Vec<usize> = (0..self.nedge).filter(|&ic| !self.sharp[ic]).collect();
        // The C++ takes the first and the last of them, and the first edge for one that is not there.
        let ic1 = fillets.first().copied().unwrap_or(0);
        let ic2 = if fillets.len() > 1 { fillets[fillets.len() - 1] } else { 0 };
        let [p1, p2] = self.ends_of_fillet(ic1)?;
        let ends = self.ends_of_fillet(ic2)?;
        let is_end = |p: &Pnt| ends.iter().any(|q| p.distance(q) <= 1.0e-7);
        if !(is_end(&p1) && is_end(&p2)) {
            return Ok(false);
        }
        perform_two_corner_same_ext(
            self.dstr,
            (self.stripe(ic1)?, self.index[ic1], self.sens[ic1]),
            (self.stripe(ic2)?, self.index[ic2], self.sens[ic2]),
        )
    }

    /// The end of an edge without a fillet, in the data structure.
    fn limit_edge(&self, ic: usize, point: i32, par: f64) -> Result<()> {
        let e = self.edge(ic)?;
        let sommet1 = vertex_pnt(&self.v1)?;
        let pf = vertex_pnt(&top_exp::first_vertex(&e, false))?;
        let pl = vertex_pnt(&top_exp::last_vertex(&e, false))?;
        let ori = if pf.distance(&sommet1) < pl.distance(&sommet1) { Orientation::Forward } else { Orientation::Reversed };
        let iarc1 = self.dstr.add_shape(&e);
        add_to_shape(self.dstr, iarc1, fil_point_in_ds(ori, iarc1, point, par, false)?)
    }
}

/// `proj2d1`, `cproj1`, `proj2d2` and `cproj2`: the curve over regular edges on the face before and on the one behind each
/// of them.
struct RegularProjections {
    before: Vec<(Option<HCurve2d>, Option<HCurve>)>,
    behind: Vec<(Option<HCurve2d>, Option<HCurve>)>,
}

/// `Ecom`, `parcom` and `Eproj`: the edges that curves over many faces cross with the parameters there, and the pieces of
/// these curves.
#[derive(Default)]
struct OverFaces {
    ecom: Vec<Shape>,
    parcom: Vec<f64>,
    eproj: Vec<Shape>,
}

/// The borders of the plate, `n3d` of them, with their curves in the data structure.
struct Plating {
    p_surf: BuildPlateSurface,
    tolapp3d: f64,
    angular: f64,
    /// `indcurve3d`, `Order` and `Indice` from 1: the index of each curve, its order, and the index of the point where it
    /// goes over to the next face.
    indcurve3d: Vec<i32>,
    order: Vec<i32>,
    indice: Vec<i32>,
    n3d: usize,
    /// `indpoint`: the indices of the points where each edge ends, before and behind it.
    indpoint: Vec<[i32; 2]>,
    /// `errapp`: how far the end of each fillet is from its curve in space.
    errapp: Vec<f64>,
}

/// Writes at a place of a list that grows as far as needed.
fn put(list: &mut Vec<i32>, at: usize, value: i32) {
    if list.len() <= at {
        list.resize(at + 1, 0);
    }
    list[at] = value;
}

/// Adds to the tolerance of a point of the data structure.
fn add_to_point_tolerance(dstr: &DataStructure, i: i32, tol: f64) -> Result<f64> {
    Ok(dstr.change_point(i, |p| {
        p.set_tolerance(p.tolerance() + tol);
        p.tolerance()
    })?)
}

impl Plating {
    /// `new GeomPlate_CurveConstraint(..)` and `PSurf.Add(Cont)`.
    fn add_border(&mut self, curv_on_s: &CurveOnSurface, order: i32) -> Result<()> {
        let cont = CurveConstraint::new(curv_on_s.clone().into(), order, 10, self.tolapp3d, self.angular, 0.1)?;
        self.p_surf.add_curve(cont);
        Ok(())
    }

    fn curve3d_at(&self, n3d: usize) -> i32 {
        self.indcurve3d.get(n3d).copied().unwrap_or(0)
    }

    /// Calculation of curves on surface for each stripe.
    fn ends_of_fillets(&mut self, top: &Top<'_>, curv3d: &mut Option<HCurve>, maxapp: &mut f64) -> Result<()> {
        let dstr = top.dstr;
        for ic in 0..top.nedge {
            if top.sharp[ic] {
                continue;
            }
            self.n3d += 1;
            let (icplus, icmoins) = top.beside(ic);
            let jf = top.jf[ic];
            let (before, behind) = (*top.i.at(ic, icmoins), *top.i.at(ic, icplus));
            let (par_before, par_behind) = (*top.p.at(ic, icmoins), *top.p.at(ic, icplus));
            let p2d1 = top.calcul_p2d_on_surf(ic, 3 - jf, before, par_before)?;
            let p2d2 = top.calcul_p2d_on_surf(ic, jf, behind, par_behind)?;
            let indice = top.surf_index(ic, behind, SurfType::Surface)?;
            let asurf = GeomAdaptorSurface::new(&surface_in_ds(dstr, indice)?)?;
            // calculation of curve 2d
            let pcurve = calcul_droite(&p2d1, p2d2.x() - p2d1.x(), p2d2.y() - p2d1.y())?;
            let curv_on_s = on_surface(&pcurve, &asurf)?;
            let (first, last) = (curv_on_s.first_parameter(), curv_on_s.last_parameter());
            const CONSTR: i32 = 1; // G1
            put(&mut self.order, ic, CONSTR);
            self.add_border(&curv_on_s, CONSTR)?;

            // calculate indexes of points and of the curve for the DS
            let isfirst = top.isfirst(ic);
            let built = build_curve3d(1.0e-4, &curv_on_s, first, last, GeomAbsShape::C1, 14, 30)?;
            *maxapp = built.max_deviation;
            if built.curve.is_some() {
                *curv3d = built.curve;
            }
            let icurv = dstr.add_curve(&mut DSCurve::new(curv3d.clone(), *maxapp, false));
            put(&mut self.indcurve3d, self.n3d, icurv);
            let points = [curv_on_s.value(first)?, curv_on_s.value(last)?];
            self.errapp[ic] = *maxapp;
            for (k, point) in points.iter().enumerate() {
                // probably the points are already on the fillet (previous intersection...)
                let mut index = 0;
                for ii in (0..ic).filter(|&ii| !top.sharp[ii]) {
                    let there = self.indpoint[ii][1 - k];
                    if point.distance(dstr.point(there)?.point()) < 1.0e-4 {
                        index = there;
                        break;
                    }
                }
                self.indpoint[ic][k] =
                    if index != 0 { index } else { dstr.add_point(&DSPoint::new(*point, *maxapp)) };
            }

            // update of the stripe
            let (isurf1, isurf2) = (3 - jf, jf);
            let [ind1, ind2] = self.indpoint[ic];
            top.stripe(ic)?.change(|s| {
                if isurf1 == 2 {
                    s.set_orientation_curve(Orientation::Reversed, isfirst);
                }
                s.set_curve(icurv, isfirst);
                s.set_index_point(ind1, isfirst, isurf1);
                s.set_index_point(ind2, isfirst, isurf2);
                s.set_parameters(isfirst, pcurve.first_parameter(), pcurve.last_parameter());
                *s.change_p_curve(isfirst) = Some(pcurve.clone());
            });
            top.surf_data(ic, before)?.change(|d| {
                for (on_s, point, par) in [(isurf1, points[0], par_before), (isurf2, points[1], par_behind)] {
                    let mut cp = ChFiDSCommonPoint::new();
                    cp.set_point(point);
                    *d.change_vertex(isfirst, on_s) = cp;
                    d.change_interference(on_s).set_parameter(par, isfirst);
                }
            });
        }
        Ok(())
    }

    /// Calculate the indices of points for living edges. The index of the vertex comes back when all of them end there.
    fn ends_of_edges(&mut self, top: &Top<'_>, deuxconges: bool, tolcp: f64) -> Result<i32> {
        let dstr = top.dstr;
        let mut i_vtx = 0;
        for ic in 0..top.nedge {
            if !top.sharp[ic] {
                continue;
            }
            let (icplus, icmoins) = top.beside(ic);
            let e = top.edge(ic)?;
            let pe = BRepAdaptorCurve::new(&e)?.d0(*top.p.at(ic, icplus))?;
            let tpe = DSPoint::new(pe, brep_tool::tolerance_edge(&e));
            if deuxconges {
                i_vtx = dstr.add_shape(&top.v1);
                self.indpoint[ic] = [i_vtx; 2];
            }
            let near = |b: usize, on_s: i32| -> Result<bool> {
                let cp = top.common_point(b, *top.i.at(b, ic), on_s)?;
                Ok(cp.point().distance(&pe) <= f64::max(1.0e-4, tolcp))
            };
            if !top.sharp[icplus] && near(icplus, 3 - top.jf[icplus])? {
                // edge was limited by the 1st CommonPoint of CD[icplus]
                self.indpoint[ic] = [self.indpoint[icplus][0]; 2];
            }
            if !top.sharp[icmoins] && near(icmoins, top.jf[icmoins])? {
                // edge was limited by the 2nd CommonPoint of CD[icmoins]
                if self.indpoint[ic][0] == 0 {
                    self.indpoint[ic] = [self.indpoint[icmoins][1]; 2];
                }
            }
            if self.indpoint[ic][0] == 0 {
                self.indpoint[ic] = [dstr.add_point(&tpe); 2];
            }
        }
        Ok(i_vtx)
    }

    /// Calculation of intermediary curves connecting two stripes in case if there is no intersection. The curve is a
    /// straight line, projection or batten.
    fn connect(
        &mut self,
        top: &mut Top<'_>,
        proj: &RegularProjections,
        deuxconges: bool,
        curv3d: &mut Option<HCurve>,
        maxapp: f64,
    ) -> Result<()> {
        let dstr = top.dstr;
        // The C++ keeps it from one connection to the next.
        let mut maxapp1 = 0.0;
        for ic in 0..top.nedge {
            if top.oksea[ic] || top.moresurf[ic] || top.libre[ic] {
                continue;
            }
            let (icplus, icmoins) = top.beside(ic);
            let mut raccordbatten = !top.regul[ic] && !top.regul[icplus];
            let face = top.fvive.at(ic, icplus).clone();

            // the curves 2d on both sides and the connection points on them
            let on_face = |a: usize, b: usize, on_s: i32| -> Result<(HCurve2d, Pnt2d)> {
                let c = if top.sharp[a] {
                    pcurve(&top.edge(a)?, &face)?
                } else {
                    // `Calcul_C2dOnFace`, ChFi3d_Builder_CnCrn.cxx line 187
                    let sd = top.surf_data(a, *top.i.at(a, b))?.get();
                    let fi = if on_s == 1 { sd.interference_on_s1() } else { sd.interference_on_s2() };
                    fi.p_curve_on_face().cloned().ok_or(Error::Construction("Failed to get p-curve of edge"))?
                };
                let p = c.value(*top.p.at(a, b))?;
                Ok((c, p))
            };
            let (curv2d1, mut p2d1) = on_face(ic, icplus, top.jf[ic])?;
            let (curv2d2, mut p2d2) = on_face(icplus, ic, 3 - top.jf[icplus])?;

            let asurf = adaptor_of(&face)?;
            let (tolu, tolv) = (asurf.u_resolution(1.0e-3), asurf.v_resolution(1.0e-3));
            let ratio = if tolu > tolv { tolu / tolv } else { tolv / tolu };

            // in case of a sewing edge the parameters are reframed
            if top.couture {
                let low = |p: &Pnt2d| 0.0 <= p.x() && p.x() <= PI;
                let (pi1, pi2) = (low(&p2d1), low(&p2d2));
                if top.evive[ic].is_same(&top.edgecouture) {
                    if pi2 && !pi1 {
                        p2d1.set_x(p2d1.x() - 2.0 * PI);
                    }
                    if !pi2 && pi1 {
                        p2d1.set_x(p2d1.x() + 2.0 * PI);
                    }
                }
                if top.evive[icplus].is_same(&top.edgecouture) {
                    if pi2 && !pi1 {
                        p2d2.set_x(p2d2.x() + 2.0 * PI);
                    }
                    if !pi2 && pi1 {
                        p2d2.set_x(p2d2.x() - 2.0 * PI);
                    }
                }
            }
            let (xdir, ydir) = (p2d2.x() - p2d1.x(), p2d2.y() - p2d1.y());
            let l0 = (xdir * xdir + ydir * ydir).sqrt();
            if l0 < 1.0e-7 || top.ponctuel[ic] {
                // unused connection
                top.ponctuel[ic] = true;
                if !deuxconges {
                    if top.sharp[icplus] && self.indpoint[icplus][0] == 0 {
                        self.indpoint[icplus] = [self.indpoint[ic][1]; 2];
                    }
                    if top.sharp[ic] && self.indpoint[ic][0] == 0 {
                        self.indpoint[ic] = [self.indpoint[icmoins][1]; 2];
                    }
                }
                continue;
            }

            // the connection is a straight line, projection or batten
            self.n3d += 1;
            let mut on_plate: Option<HCurve2d> = None;
            let mut curveint: Option<HCurve> = None;
            if ratio > 10.0 && top.nconges == 1 {
                raccordbatten = true;
            }
            if ratio > 10.0 && raccordbatten {
                on_plate = Some(calcul_droite(&p2d1, xdir, ydir)?);
                raccordbatten = false;
            } else if !raccordbatten {
                // the projected curves are returned
                let (c2d, c3d) = if top.regul[ic] { &proj.behind[ic] } else { &proj.before[ic + 1] };
                if c3d.is_none() {
                    raccordbatten = true;
                } else {
                    on_plate = c2d.clone();
                    curveint = c3d.clone();
                    maxapp1 = 1.0e-6;
                }
            }
            let (mut contraint1, mut contraint2) = (true, true);
            if raccordbatten {
                let inverse = |a: usize| -> Result<bool> {
                    Ok(if top.sharp[a] { top.sense_of(&top.edge(a)?) == 1 } else { top.isfirst(a) })
                };
                contraint1 = !top.is_free(&top.evive[ic]);
                contraint2 = !top.is_free(&top.evive[icplus]);
                let start = BattenEnd {
                    curve: &curv2d1,
                    par: *top.p.at(ic, icplus),
                    inverse: inverse(ic)?,
                    contraint: contraint1,
                };
                let end = BattenEnd {
                    curve: &curv2d2,
                    par: *top.p.at(icplus, ic),
                    inverse: inverse(icplus)?,
                    contraint: contraint2,
                };
                on_plate = Some(calcul_batten(&asurf, &face, xdir, ydir, &p2d1, &p2d2, &start, &end)?);
            }
            let on_plate = there(on_plate, "PerformMoreThreeCorner: no curve between two edges")?;

            // construction of borders for Plate
            let curv_on_s = on_surface(&on_plate, &asurf)?;

            // constraints G1 are set if edges ic and icplus are not both alive
            let g1 = (!top.sharp[ic] && !top.sharp[icplus])
                || (!contraint1 && !top.sharp[icplus])
                || (!contraint2 && !top.sharp[ic])
                || top.tangentregul[ic]
                || top.tangentregul[icplus]
                || top.is_g1[ic];
            let order = i32::from(g1);
            put(&mut self.order, self.n3d, order);
            self.add_border(&curv_on_s, order)?;

            // calculation of curve 3d if it is not a projection
            let curveint = match curveint {
                Some(c) => c,
                None => {
                    let (first, last) = (curv_on_s.first_parameter(), curv_on_s.last_parameter());
                    let built = build_curve3d(1.0e-4, &curv_on_s, first, last, GeomAbsShape::C1, 14, 30)?;
                    maxapp1 = built.max_deviation;
                    if built.curve.is_some() {
                        *curv3d = built.curve;
                    }
                    trimmed(there(curv3d.as_ref(), "GeomLib::BuildCurve3d")?, first, last)?
                }
            };

            // storage in the DS
            let icurv = dstr.add_curve(&mut DSCurve::new(Some(curveint.clone()), maxapp1, false));
            put(&mut self.indcurve3d, self.n3d, icurv);
            let (pardeb, parfin) = (curveint.first_parameter(), curveint.last_parameter());
            if top.sharp[icplus] && self.indpoint[icplus][0] == 0 {
                // it is necessary to initialize indpoint[icplus][0] and indpoint[icplus][1]
                let point2 = curveint.value(parfin)?;
                self.indpoint[icplus] = [dstr.add_point(&DSPoint::new(point2, maxapp)); 2];
            }
            let is_vt1 = deuxconges && top.sharp[ic];
            let is_vt2 = deuxconges && top.sharp[icplus];
            let (from, to) = (self.indpoint[ic][1], self.indpoint[icplus][0]);
            add_ends(
                dstr,
                icurv,
                CurveEnd { index: from, par: pardeb, is_vertex: is_vt1 },
                CurveEnd { index: to, par: parfin, is_vertex: is_vt2 },
            )?;
            if !is_vt1 {
                add_to_point_tolerance(dstr, from, maxapp1)?;
            }
            if !is_vt2 {
                add_to_point_tolerance(dstr, to, maxapp1)?;
            }

            // calculate orientation of the curve
            // `Calcul_Orientation`, ChFi3d_Builder_CnCrn.cxx line 205
            let transition = |a: usize, b: usize, on_s: i32| -> Result<Orientation> {
                let sd = top.surf_data(a, *top.i.at(a, b))?.get();
                let fi = if on_s == 1 { sd.interference_on_s1() } else { sd.interference_on_s2() };
                Ok(fi.transition())
            };
            let orinterf = if !top.sharp[ic] {
                orientation_beside_fillet(transition(ic, icplus, top.jf[ic])?, top.sens[ic] != 1)
            } else if !top.sharp[icplus] {
                orientation_beside_fillet(transition(icplus, ic, 3 - top.jf[icplus])?, top.sens[icplus] == 1)
            } else {
                orientation_arete_vive_consecutive(&face, &top.edge(ic)?, &top.v1)
            };
            let num = *top.numfa.at(ic, icplus);
            add_to_shape(dstr, num, fil_curve_in_ds(icurv, num, Some(&on_plate), orinterf)?)?;
        }
        Ok(())
    }

    /// Storage in the DS of curves projected on several faces.
    fn store_over_faces(&mut self, top: &Top<'_>, over: &OverFaces, nbface: usize, error: f64) -> Result<()> {
        const NO_EDGE: &str = "PerformMoreThreeCorner: no projection on a face";
        let dstr = top.dstr;
        let sommet = vertex_pnt(&top.v1)?;
        for ic in (0..top.nedge).filter(|&ic| top.moresurf[ic]) {
            let mut ind = 0; // must be initialized because of possible use
            let mut oredge = Orientation::Forward;
            let icplus = top.beside(ic).0;
            let (from, to) = (self.indpoint[ic][1], self.indpoint[icplus][0]);
            let tol1 = add_to_point_tolerance(dstr, from, error)?;
            dstr.change_point(to, |p| p.set_tolerance(tol1 + error))?;
            for nb in 0..nbface {
                let ecom = topods::edge(there(over.ecom.get(nb), NO_EDGE)?)?;
                let para = there(over.parcom.get(nb).copied(), NO_EDGE)?;
                let eproj = there(over.eproj.get(nb), NO_EDGE)?;
                let pf = vertex_pnt(&top_exp::first_vertex(&ecom, false))?;
                let pl = vertex_pnt(&top_exp::last_vertex(&ecom, false))?;
                let pcom = edge_curve(&ecom)?.0.value(para)?;
                let orvt =
                    if pf.distance(&sommet) < pl.distance(&sommet) { Orientation::Forward } else { Orientation::Reversed };
                if !eproj.is_null() {
                    self.n3d += 1;
                    let eproj = topods::edge(eproj)?;
                    let fproj = topods::face(there(top.fproj.get(nb), NO_EDGE)?)?;
                    let (proj, up1, up2) = edge_curve2d(&eproj, &fproj)?;
                    let proj2d = trimmed2d(&proj, up1, up2)?;
                    let (projc, up1, up2) = edge_curve(&eproj)?;
                    let cproj = trimmed(&projc, up1, up2)?;
                    let (pardeb, parfin) = (cproj.first_parameter(), cproj.last_parameter());
                    let (p1, p2) = (cproj.value(pardeb)?, cproj.value(parfin)?);
                    let indpoint1 = if p1.distance(dstr.point(from)?.point()) < 1.0e-3 { from } else { ind };
                    let indpoint2 = if p2.distance(dstr.point(to)?.point()) < 1.0e-3 {
                        to
                    } else {
                        ind = dstr.add_point(&DSPoint::new(p2, error));
                        ind
                    };
                    let curv_on_s = on_surface(&proj2d, &adaptor_of(&fproj)?)?;
                    put(&mut self.order, self.n3d, 1);
                    self.add_border(&curv_on_s, 1)?;
                    let icurv = dstr.add_curve(&mut DSCurve::new(Some(cproj), error, false));
                    put(&mut self.indcurve3d, self.n3d, icurv);
                    add_ends(dstr, icurv, CurveEnd::point(indpoint1, pardeb), CurveEnd::point(indpoint2, parfin))?;
                    let num = dstr.add_shape(&fproj);
                    oredge = orientation_in(&ecom, &fproj, ShapeEnum::Edge).unwrap_or(oredge);

                    // calculation of the orientation
                    let along = (p1.distance(&pcom) > 1.0e-4) == (orvt == Orientation::Forward);
                    let orinterf = if along { oredge } else { oredge.reverse() };
                    add_to_shape(dstr, num, fil_curve_in_ds(icurv, num, Some(&proj2d), orinterf)?)?;
                }
                if nb + 1 != nbface {
                    let mut indice = ind;
                    if eproj_is_null(over, nb) {
                        indice = from;
                    }
                    if eproj_is_null(over, nb + 1) {
                        indice = to;
                    }
                    put(&mut self.indice, self.n3d, indice);
                    let iarc1 = dstr.add_shape(&ecom);
                    add_to_shape(dstr, iarc1, fil_point_in_ds(orvt, iarc1, indice, para, false)?)?;
                }
            }
        }
        Ok(())
    }

    /// Case when two free borders are tangent: the edges between the fillet and the vertex are borders of the plate.
    fn free_borders(&mut self, top: &Top<'_>) -> Result<()> {
        let dstr = top.dstr;
        for ic in 0..top.nedge {
            let (icplus, icmoins) = top.beside(ic);
            let ecur = top.edge(ic)?;
            if !top.is_free(&ecur) {
                continue;
            }
            self.n3d += 1;
            let face = top.fvive.at(ic, icplus);
            let (curve2d, ..) = edge_curve2d(&ecur, face)?;
            let (curve, ufirst, ulast) = edge_curve(&ecur)?;
            let par = *top.p.at(ic, icmoins);
            let starts = top_exp::first_vertex(&ecur, false).is_same(&top.v1);
            let (from, to) = if starts { (ufirst, par) } else { (par, ulast) };
            let mut ctrim = trimmed(&curve, from, to)?;
            let mut ctrim2d = trimmed2d(&curve2d, from, to)?;
            let vertex = dstr.add_shape(&top.v1);
            let point = self.indpoint[ic][1];
            // The curve runs to the vertex on the first free edge, and away from it on the other one.
            let mut at_start = starts;
            if top.libre[ic] {
                if starts {
                    ctrim = Arc::new(ctrim.reversed());
                    ctrim2d = Arc::new(ctrim2d.reversed());
                    at_start = false;
                }
            } else if top_exp::last_vertex(&ecur, false).is_same(&top.v1) {
                ctrim = Arc::new(ctrim.reversed());
                ctrim2d = Arc::new(ctrim2d.reversed());
                at_start = true;
            }
            let (ufirst, ulast) = (ctrim.first_parameter(), ctrim.last_parameter());
            let curv_on_s = on_surface(&ctrim2d, &adaptor_of(face)?)?;
            put(&mut self.order, self.n3d, 0);
            self.add_border(&curv_on_s, 0)?;
            let icurv = dstr.add_curve(&mut DSCurve::new(Some(ctrim), 1.0e-4, false));
            put(&mut self.indcurve3d, self.n3d, icurv);
            let end = |is_vertex: bool, par: f64| CurveEnd { index: if is_vertex { vertex } else { point }, par, is_vertex };
            add_ends(dstr, icurv, end(at_start, ufirst), end(!at_start, ulast))?;
        }
        Ok(())
    }
}

fn eproj_is_null(over: &OverFaces, nb: usize) -> bool {
    over.eproj.get(nb).is_none_or(|e| e.is_null())
}

/// The plate in the data structure.
struct Plate {
    surf: HSurface,
    /// `Isurf`: its index.
    isurf: i32,
    /// Its curves, `PSurf.Curves2d()`.
    curves2d: Vec<Option<HCurve2d>>,
    /// The orientation of these curves.
    orien: Orientation,
    /// How far the surface may be from its borders.
    apperror: f64,
}

impl Plate {
    fn curve2d(&self, n3d: usize) -> Result<&HCurve2d> {
        let c = n3d.checked_sub(1).and_then(|i| self.curves2d.get(i)).and_then(|c| c.as_ref());
        there(c, "GeomPlate_BuildPlateSurface::Curves2d")
    }

    /// Puts the border `n3d` with the curve `icurv` on the plate.
    fn add_curve(&self, dstr: &DataStructure, icurv: i32, n3d: usize) -> Result<()> {
        let interfc = fil_curve_in_ds(icurv, self.isurf, Some(self.curve2d(n3d)?), self.orien)?;
        add_to_surface(dstr, self.isurf, interfc);
        Ok(())
    }

    /// The same for a border that is a curve in space with a tolerance already.
    fn add_known_curve(&self, dstr: &DataStructure, icurv: i32, n3d: usize) -> Result<()> {
        dstr.change_curve(icurv, |c| c.set_tolerance(c.tolerance() + self.apperror));
        self.add_curve(dstr, icurv, n3d)
    }
}

impl Builder {
    /// `ChFi3d_Builder::PerformMoreThreeCorner`, ChFi3d_Builder_CnCrn.cxx line 1237: the corner at a top with n edges, of
    /// which `nconges` have fillets.
    pub fn perform_more_three_corner(&mut self, jndex: i32, nconges: i32) -> Result<()> {
        let hds = self.hds();
        let dstr = hds.ds();
        let v1 = self.my_v_data_map.find_key(jndex)?;
        let stripes = self.my_v_data_map.find_from_index(jndex)?.to_vec();
        let mut nedge = nb_not_degenerated_edges(&v1, &self.my_ve_map)?;
        let mut bordlibre = false;
        let (mut edgelibre1, mut edgelibre2) = (Edge::default(), Edge::default());
        cherche_bords_libres(&self.my_ve_map, &v1, &mut bordlibre, &mut edgelibre1, &mut edgelibre2)?;
        let mut droit = false;
        if bordlibre {
            nedge = (nedge - 2) / 2 + 2;
            let angedg = angle_edge(&v1, &edgelibre1, &edgelibre2)?.abs();
            droit = (angedg - PI).abs() < 0.01;
        } else {
            nedge /= 2;
        }
        let nedge = usize::try_from(nedge).ok().filter(|&n| n > 0);
        let nedge = there(nedge, "PerformMoreThreeCorner: a vertex without edges")?;
        let mut top = Top::new(dstr, v1.clone(), nedge, nconges);
        top.edgelibre = [edgelibre1, edgelibre2];
        top.droit = droit;
        top.repaired = self.repaired;

        // it is determined if there is a sewing edge
        for fcur in self.my_vf_map.find_from_key(&v1)? {
            let fcur = topods::face(fcur)?;
            couture_on_vertex(&fcur, &v1, &mut top.couture, &mut top.edgecouture)?;
            if top.couture {
                top.facecouture = fcur;
                break;
            }
        }

        // unused surfdata are removed
        remove_surf_data(&self.my_v_data_map, &self.my_ef_map, &top.edgecouture, &top.facecouture, &v1)?;

        top.parse(&stripes, &self.my_ef_map)?;
        top.find_regular(&self.my_ef_map)?;
        let deuxconges = top.two_tangent_fillets()?;
        let deuxcgnontg = nconges == 2 && nedge == 3 && !deuxconges; // pro12305
        if deuxconges {
            top.regul[..nedge].fill(false);
        }

        // Detect case of 3 edges & 2 conges: OnSame + OnDiff (eap, Arp 9 2002, occ266)
        let is_on_same_diff = deuxcgnontg && top.is_on_same_diff()?;
        if is_on_same_diff {
            self.perform_one_corner(jndex, true)?;
        }
        if !deuxconges && !is_on_same_diff {
            top.edges_of_common_points(&self.my_ef_map)?;
        }

        // the first free edge is restored if it exists
        if let Some(ic) = (0..nedge).find(|&ic| top.is_free(&top.evive[ic])) {
            top.libre[ic] = true;
        }

        let distmin = top.shortest_edge()?;
        let (inters, distmini) = top.cross_fillets(distmin)?;
        if !inters {
            top.ends_without_crossing()?;
            if !deuxconges && !deuxcgnontg {
                top.step_back(distmini)?;
            }
        }
        let tolcp = if deuxconges { 0.0 } else { top.limit_by_common_points()? };
        top.limit_free_edges()?;

        let mut nbface = 0;
        let mut error = 0.0;
        let none = || vec![(None, None); 2 * nedge + 1];
        let mut proj = RegularProjections { before: none(), behind: none() };
        let mut over = OverFaces::default();
        if !deuxconges {
            top.project_over_regular_edges(&mut proj, &mut nbface, &mut error)?;
            top.project_over_many_faces(&mut over, &mut nbface, &mut error)?;
            if nconges == 2 && top.intersect_two_fillets()? {
                return Ok(());
            }
        }

        // declaration for plate
        //
        // Sense of Plate parameters and their preferable values:
        // degree is total order of ordinary or mixed derivatives: dS/dU, dS/dV have degree 1, d2S/dU2, d2S/dV2,
        // d2S/(dUdV) have degree 2
        // nb_iter - number of iterations, when surface from previous iteration uses as initial surface for next one.
        // Practically this process does not converge, using "bad" initial surface leads to much more "bad" solution.
        let settings = Settings {
            degree: 3,
            nb_pts_on_cur: 10,
            nb_iter: 1,
            tol2d: self.tol2d,
            tol3d: self.tolapp3d,
            tol_ang: self.angular,
        };
        let mut plating = Plating {
            p_surf: BuildPlateSurface::new(settings)?,
            tolapp3d: self.tolapp3d,
            angular: self.angular,
            indcurve3d: Vec::new(),
            order: Vec::new(),
            indice: Vec::new(),
            n3d: 0,
            indpoint: vec![[0; 2]; 2 * nedge + 1],
            errapp: vec![0.0; 2 * nedge + 1],
        };
        let mut curv3d = None;
        let mut maxapp = 0.0;
        plating.ends_of_fillets(&top, &mut curv3d, &mut maxapp)?;
        let i_vtx = plating.ends_of_edges(&top, deuxconges, tolcp)?;
        if !inters {
            plating.connect(&mut top, &proj, deuxconges, &mut curv3d, maxapp)?;
        }
        plating.store_over_faces(&top, &over, nbface, error)?;
        if droit {
            plating.free_borders(&top)?;
        }

        plating.p_surf.perform()?;
        if !plating.p_surf.is_done() {
            // there is only one partial result
            self.done = false;
            self.hasresult = true;
            for ic in 0..nedge {
                if !top.oksea[ic] && top.sharp[ic] && !deuxconges {
                    let icplus = top.beside(ic).0;
                    top.limit_edge(ic, plating.indpoint[ic][1], *top.p.at(ic, icplus))?;
                }
            }
            return Ok(());
        }
        let plate = self.store_plate(&top, &mut plating, deuxconges, i_vtx)?;
        self.store_borders(&top, &plating, &plate, &over, nbface, deuxconges)
    }

    /// The part of `PerformMoreThreeCorner` that approximates the plate, stores it, and finds its orientation.
    fn store_plate(&mut self, top: &Top<'_>, plating: &mut Plating, deuxconges: bool, i_vtx: i32) -> Result<Plate> {
        let dstr = top.dstr;
        if self.repaired {
            // The equations of the plate can have no good solution. Its surface may lie kilometres away then, and OCCT works on
            // it for minutes.
            let vertex = vertex_pnt(&top.v1)?;
            let ends = plating.indpoint.iter().flatten().filter_map(|&i| dstr.point(i).ok());
            let size = ends.map(|p| p.point().distance(&vertex)).fold(0.0, f64::max);
            let off = plating.p_surf.g0_error();
            if size > 0.0 && (off.is_nan() || off > 10.0 * size) {
                return Err(Error::Construction("PerformMoreThreeCorner: the plate does not keep to its borders"));
            }
        }
        const TOLAPP: f64 = 1.0e-4;
        let (nbcarreau, degmax) = (9, 8);
        let s2d = plating.p_surf.disc_2d_contour()?;
        let s3d = plating.p_surf.disc_3d_contour(0)?;
        let seuil = f64::max(TOLAPP, 10.0 * plating.p_surf.g0_error());
        let critere = PlateG0Criterion::new(s2d, s3d, seuil);
        let gp_plate = there(plating.p_surf.surface(), "GeomPlate_BuildPlateSurface::Surface")?;
        let mapp = MakeApprox::with_criterion(gp_plate, &critere, TOLAPP, nbcarreau, degmax, GeomAbsShape::C1, 1.1)?;
        let surf: HSurface = Arc::new(mapp.surface().clone().into());
        let coef = 1.1;
        let apperror = mapp.criterion_error() * coef;

        // Storage of the surface plate and corresponding curves in the DS
        let isurf = dstr.add_surface(&DSSurface::new(Some(surf.clone()), mapp.approx_error()));
        match self.my_evi_map.change_seek(&top.v1) {
            Some(l) => l.push(isurf),
            None => {
                self.my_evi_map.add(&top.v1, vec![isurf]);
            }
        }
        let cd0 = top.stripe(0)?.get();
        let sol_ind = cd0.solid_index();

        // in case when one rereads at top, it is necessary that alive edges that arrive at the top should be removed from
        // the DS. For this they are stored in the DS with their inverted orientation
        if deuxconges {
            for ic in (0..top.nedge).filter(|&ic| !top.sharp[ic]) {
                let arcspine = stripe_edge(top.stripe(ic)?, top.isfirst(ic))?;
                let i_arcspine = dstr.add_shape(&arcspine);
                let o_vtx = orientation_in(&top.v1, &arcspine, ShapeEnum::Vertex).unwrap_or(Orientation::Forward).reverse();
                let par_vtx = vertex_parameter(&top.v1, &arcspine)?;
                add_to_shape(dstr, i_arcspine, fil_vertex_in_ds(o_vtx, i_arcspine, i_vtx, par_vtx)?)?;
            }
        }

        // calculate orientation of Plate orplate corresponding to surfdata
        // calculation corresponding to the first stripe
        let icmoins = top.beside(0).1;
        let isfirst = top.isfirst(0);
        let fd = top.surf_data(0, *top.i.at(0, icmoins))?.get();
        let curves2d = plating.p_surf.curves2d()?;

        // calculate orientation orien of pcurves of Plate: the curves from ic to icplus the pcurves of Plate all have the
        // same orientation
        let (ishape1, ishape2) = (fd.index_of_s1(), fd.index_of_s2());
        let of_face = |ishape: i32, transition: Orientation| {
            let mut trafil = Orientation::Forward;
            if ishape > 0 {
                trafil = dstr.shape(ishape, true).orientation();
            }
            transition.reverse().compose(trafil.compose(fd.orientation()))
        };
        let trafil1 = if ishape1 != 0 {
            of_face(ishape1, fd.interference_on_s1().transition())
        } else {
            of_face(ishape2, fd.interference_on_s2().transition()).reverse()
        };
        let mut orpcurve = if isfirst { trafil1.reverse() } else { trafil1 };
        orpcurve = orpcurve.compose(cd0.orientation_curve(isfirst));
        let orplate = if self.repaired {
            // The border goes round the plate against the clock, seen from outside, and the other way on the fillet.
            let round = if turns_left(&curves2d)? { Orientation::Forward } else { Orientation::Reversed };
            if orpcurve == round { fd.orientation().reverse() } else { fd.orientation() }
        } else {
            plate_orientation(&surf, &curves2d, &top.sum_face_normal_at_v1)?
        };
        let orien = if fd.orientation() == orplate { orpcurve.reverse() } else { orpcurve };

        // creation of solidinterderence for Plate
        let ssi =
            SolidSurfaceInterference::new(Transition::from_orientation(orplate), Kind::Solid, sol_ind, Kind::Surface, isurf);
        add_to_shape(dstr, sol_ind, ssi)?;
        Ok(Plate { surf, isurf, curves2d, orien, apperror })
    }

    /// Notes that two surfaces, or a surface and a face, meet smoothly.
    fn add_regul(&mut self, icurv: i32, isurf: i32, beside: i32, is_face: bool) {
        let mut regular = ChFiDSRegul::new();
        regular.set_curve(icurv);
        regular.set_s1(isurf, false);
        regular.set_s2(beside, is_face);
        self.my_regul.push(regular);
    }

    /// The part of `PerformMoreThreeCorner` that puts the borders of the plate on it.
    fn store_borders(
        &mut self,
        top: &Top<'_>,
        plating: &Plating,
        plate: &Plate,
        over: &OverFaces,
        nbface: usize,
        deuxconges: bool,
    ) -> Result<()> {
        let dstr = top.dstr;
        let apperror = plate.apperror;
        let indpoint = &plating.indpoint;
        if !top.droit {
            for ic in (0..=top.nedge).filter(|&ic| top.libre[ic]) {
                self.free_side(top, plating, plate, ic)?;
            }
        }

        // storage of the curves of the stripes
        let mut n3d = 0;
        for ic in (0..top.nedge).filter(|&ic| !top.sharp[ic]) {
            n3d += 1;
            let icmoins = top.beside(ic).1;
            // calculate curves interference relative to stripes
            let stripe = top.stripe(ic)?.get();
            let pc = there(stripe.p_curve(top.isfirst(ic)), "ChFiDS_Stripe::PCurve")?;
            let icurv = plating.curve3d_at(n3d);
            let [ind1, ind2] = indpoint[ic];
            add_ends(
                dstr,
                icurv,
                CurveEnd::point(ind1, pc.first_parameter()),
                CurveEnd::point(ind2, pc.last_parameter()),
            )?;
            dstr.change_curve(icurv, |c| c.set_tolerance(plating.errapp[ic] + apperror));
            add_to_point_tolerance(dstr, ind1, apperror)?;
            add_to_point_tolerance(dstr, ind2, apperror)?;

            // calculate surfaceinterference
            plate.add_curve(dstr, icurv, n3d)?;
            let indice = top.surf_index(ic, *top.i.at(ic, icmoins), SurfType::Surface)?;
            self.add_regul(icurv, plate.isurf, indice, false);
        }

        // storage of connection curves
        for ic in (0..top.nedge).filter(|&ic| !top.oksea[ic]) {
            let icplus = top.beside(ic).0;
            if top.sharp[ic] && !deuxconges {
                // limitation of the alive edge
                top.limit_edge(ic, indpoint[ic][1], *top.p.at(ic, icplus))?;
            }
            if !top.ponctuel[ic] && !top.libre[ic] && !top.moresurf[ic] {
                // actual connection
                n3d += 1;
                let icurv = plating.curve3d_at(n3d);
                if !deuxconges {
                    add_to_point_tolerance(dstr, indpoint[ic][1], apperror)?;
                    add_to_point_tolerance(dstr, indpoint[icplus][0], apperror)?;
                }
                plate.add_known_curve(dstr, icurv, n3d)?;
                if plating.order.get(n3d) == Some(&1) {
                    self.add_regul(icurv, plate.isurf, *top.numfa.at(ic, icplus), true);
                }
            }
        }

        // storage of curves projected on several faces
        for _ in (0..top.nedge).filter(|&ic| top.moresurf[ic]) {
            for nb in (0..nbface).filter(|&nb| !eproj_is_null(over, nb)) {
                n3d += 1;
                let icurv = plating.curve3d_at(n3d);
                let indice = plating.indice.get(n3d).copied().unwrap_or(0);
                if indice != 0 {
                    add_to_point_tolerance(dstr, indice, apperror)?;
                }
                plate.add_known_curve(dstr, icurv, n3d)?;
                if plating.order.get(n3d) == Some(&1) {
                    let f = there(top.fproj.get(nb), "PerformMoreThreeCorner: no projection on a face")?;
                    self.add_regul(icurv, plate.isurf, dstr.add_shape(f), true);
                }
            }
        }

        // storage of curves in case of tangent free borders
        if top.droit {
            for _ in (0..top.nedge).filter(|&ic| top.is_free(&top.evive[ic])) {
                n3d += 1;
                plate.add_known_curve(dstr, plating.curve3d_at(n3d), n3d)?;
            }
        }
        Ok(())
    }

    /// The side of the plate between the two free edges, where no face is.
    fn free_side(&self, top: &Top<'_>, plating: &Plating, plate: &Plate, ic: usize) -> Result<()> {
        let dstr = top.dstr;
        let icplus = top.beside(ic).0;
        let mut ends = Vec::with_capacity(2);
        for (a, b) in [(ic, icplus), (icplus, ic)] {
            let e = top.edge(a)?;
            let par = *top.p.at(a, b);
            let p = BRepAdaptorCurve::new(&e)?.d0(par)?;
            let uv = parametre_plate(plating.n3d, &plate.curves2d, &plate.surf, &p, plate.apperror)?;
            let mut cp = ChFiDSCommonPoint::new();
            cp.set_arc(1.0e-3, e, par, Orientation::Forward);
            cp.set_point(p);
            ends.push((cp, uv));
        }
        let (mut c3d, mut c2d) = (None, None);
        let (mut param1, mut param2, mut tolreached) = (0.0, 0.0, 0.0);
        let [(cp1, uv1), (cp2, uv2)] = &ends[..] else { return Ok(()) };
        compute_arete(
            cp1,
            uv1,
            cp2,
            uv2,
            &plate.surf,
            &mut c3d,
            &mut c2d,
            &mut param1,
            &mut param2,
            1.0e-3,
            1.0e-6,
            &mut tolreached,
            0,
        )?;
        let (ind1, ind2) = (plating.indpoint[ic][0], plating.indpoint[icplus][0]);
        let indcurv = dstr.add_curve(&mut DSCurve::new(c3d, tolreached, false));
        add_ends(dstr, indcurv, CurveEnd::point(ind1, param1), CurveEnd::point(ind2, param2))?;
        add_to_surface(dstr, plate.isurf, fil_curve_in_ds(indcurv, plate.isurf, c2d.as_ref(), plate.orien)?);
        Ok(())
    }
}
