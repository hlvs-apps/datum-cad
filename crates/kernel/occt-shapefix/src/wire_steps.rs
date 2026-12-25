// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeFix_Wire, the steps that work on single edges: shifts by a period, singular points, crossings, lacking
//! pieces, notches and tails.

use std::sync::Arc;

use occt_brepadaptor::{Curve2dAdaptor, CurveOnSurface, SurfaceAdaptor};
use occt_brepbuilder::MakeEdge;
use occt_convert::geom_convert::CompCurveToBSplineCurve;
use occt_convert::ParameterisationType;
use occt_geom::geom2d::{BSplineCurve2d, Line2d, TrimmedCurve2d};
use occt_geom::{BSplineCurve, Geom2dAdaptorCurve, GeomAdaptorCurve, GeomAdaptorSurface, TrimmedCurve};
use occt_gp::{Dir2d, Lin, Trsf2d};
use occt_int2d::intres2d::IntersectionPoint;
use occt_shapeanalysis::prelude::*;
use occt_shapeanalysis::shape_analysis::{adjust_by_period, adjust_to_period, ShapeAnalysisEdge, ShapeAnalysisSurface, TransferParametersProj};
use occt_shapeanalysis::shape_construct::{curve_to_bspline_2d, geom_api};
use occt_topo::brep::CurveRepresentation;

use crate::edge::ShapeFixEdge;
use crate::split_tool::ShapeFixSplitTool;
use crate::wire::ShapeFixWire;
use crate::Result;

const OK: i32 = 0;

fn enc(s: Status) -> i32 {
    encode_status(s)
}
fn max(a: f64, b: f64) -> f64 {
    if a < b {
        b
    } else {
        a
    }
}
fn min(a: f64, b: f64) -> f64 {
    if b < a {
        b
    } else {
        a
    }
}

/// The basis of offset and trimmed curves.
fn base_curve(c: &Curve) -> &Curve {
    match c {
        Curve::Offset(o) => base_curve(o.basis_curve()),
        Curve::Trimmed(t) => base_curve(t.basis_curve()),
        _ => c,
    }
}

fn shifted(c: &HCurve2d, du: f64, dv: f64) -> Result<HCurve2d> {
    let mut t = Trsf2d::default();
    t.set_translation(&Vec2d::new(du, dv));
    let mut n = (**c).clone();
    n.transform(&t)?;
    Ok(Arc::new(n))
}

/// UpdateEdgeUVPoints: sets the range again, which makes the end points of the pcurve new.
fn update_edge_uv_points(e: &Edge, f: &Face) -> Result<()> {
    let (first, last) = bt::range_on_face(e, f);
    Builder.range_face(e, f, first, last)?;
    Ok(())
}

/// TryNewPCurve: the pcurve on an edge of its own, with the tolerance that the edge then needs.
fn try_new_pcurve(e: &Edge, face: &Face, c2d: &mut Option<HCurve2d>, first: &mut f64, last: &mut f64, tol: &mut f64) -> Result<bool> {
    let (Some(crv), f, l) = curve3d(e) else { return Ok(false) };
    let Ok(edge) = MakeEdge::curve_params(&crv, f, l).and_then(|m| m.edge().cloned()) else { return Ok(false) };
    ShapeBuildEdge.set_range_3d(&edge, f, l);
    let b = Builder;
    b.update_edge_pcurve_face(&edge, c2d.clone(), face, 0.)?;
    b.range_face(&edge, face, *first, *last)?;
    b.same_range(&edge, false)?;
    ShapeFixEdge::new().fix_same_parameter_face(&edge, face, 0.)?;
    (*c2d, *first, *last) = pcurve(&edge, face);
    *tol = bt::tolerance_edge(&edge);
    Ok(true)
}

/// howMuchPCurves.
fn how_much_pcurves(e: &Edge) -> usize {
    e.tshape().and_then(|t| t.edge_data().map(|d| d.curves.iter().filter(|c| c.is_curve_on_surface()).count())).unwrap_or(0)
}

/// A curve without the piece between `t1` and `t2`, which a line replaces.
fn without_loop(c: &HCurve, a: f64, t1: f64, t2: f64, b: f64) -> Result<Option<BSplineCurve>> {
    let trim1 = TrimmedCurve::new(c.clone(), a, t1, true, true)?;
    let mut connect = CompCurveToBSplineCurve::with_curve(&Curve::Trimmed(trim1.clone()), ParameterisationType::TgtThetaOver2)?;
    let trim2 = TrimmedCurve::new(c.clone(), t2, b, true, true)?;
    let patch = BSplineCurve::new(vec![trim1.value(t1)?, trim2.value(t2)?], vec![t1, t2], vec![2, 2], 1, false)?;
    if !connect.add(&Curve::BSpline(patch), P_CONFUSION, true, false, 0)? || !connect.add(&Curve::Trimmed(trim2), P_CONFUSION, true, false, 0)? {
        return Ok(None);
    }
    Ok(connect.bspline_curve().cloned())
}

/// The point between the two ends of a loop on the surface, and what TransferParametersProj makes of its parameters.
fn loop_on_curve(e: &Edge, face: &Face, c2d: &HCurve2d, crv: &HCurve, t1: f64, t2: f64) -> Result<Option<([f64; 3], [f64; 3])>> {
    let (Some(s), _) = bt::surface(face) else { return Ok(None) };
    let acs = CurveOnSurface::new(Curve2dAdaptor::Geom(Geom2dAdaptorCurve::new(c2d)?), SurfaceAdaptor::Geom(GeomAdaptorSurface::new(&s)?))?;
    let (p1, p2) = (acs.d0(t1)?, acs.d0(t2)?);
    let mid = Pnt::new((p1.x() + p2.x()) / 2., (p1.y() + p2.y()) / 2., (p1.z() + p2.z()) / 2.);
    let seq = TransferParametersProj::from_edge_face(e, face)?.perform_seq(&[t1, t2, (t1 + t2) / 2.], false)?;
    let [s1, s2, s3] = seq[..] else { return Ok(None) };
    let d = |t: f64| -> Result<f64> { Ok(mid.distance(&crv.value(t)?)) };
    Ok(Some(([s1, s2, s3], [d(s1)?, d(s2)?, d(s3)?])))
}

fn ordered(ip: &IntersectionPoint) -> (f64, f64) {
    let (t1, t2) = (ip.param_on_first(), ip.param_on_second());
    if t1 > t2 {
        (t2, t1)
    } else {
        (t1, t2)
    }
}

/// RemoveLoop: takes the loop out of the pcurve, and with `remove_loop3d` out of the 3D curve.
fn remove_loop(e: &Edge, face: &Face, ip: &IntersectionPoint, tolfact: f64, prec: f64, remove_loop3d: bool) -> Result<bool> {
    if bt::is_closed_on_face(e, face) {
        return Ok(false);
    }
    let (Some(crv), f, l) = curve3d(e) else { return Ok(false) };
    let (mut t1, mut t2) = ordered(ip);
    let sae = ShapeAnalysisEdge::new();
    let (Some(c2d), mut a, mut b) = sae.pcurve_face(e, face, false) else { return Ok(false) };
    let dt = tolfact * GeomAdaptorCurve::with_bounds(&crv, f, l)?.resolution(prec);
    t1 -= dt;
    t2 += dt;
    if t1 <= a || t2 >= b {
        return Ok(false);
    }
    // On a plane the 3D curve is cut and laid on the plane, elsewhere the pcurve as a curve in z = 0.
    let surf = surface_of(face);
    let plane = match surf.as_deref() {
        Some(Surface::Plane(p)) => Some(p.pln()),
        _ => None,
    };
    let pln = plane.unwrap_or_default();
    let pcurve3d = if plane.is_some() { crv.clone() } else { Arc::new(geom_api::to_3d(&c2d, &pln)?) };
    let Some(new3d) = without_loop(&pcurve3d, a, t1, t2, b)? else { return Ok(false) };
    let new3d = Arc::new(Curve::BSpline(new3d));
    let mut bs = geom_api::to_2d(&new3d, &pln)?;
    if bs.is_none() {
        return Ok(false);
    }
    let b_ = Builder;
    if !remove_loop3d {
        let mut newtol = 0.;
        if how_much_pcurves(e) <= 1 && plane.is_some() {
            b_.update_edge_pcurve_face(e, bs.clone(), face, 0.)?;
        } else if !try_new_pcurve(e, face, &mut bs, &mut a, &mut b, &mut newtol)? {
            return Ok(false);
        }
        let tol = bt::tolerance_edge(e);
        if newtol > max(prec, tol) || (a - f).abs() > P_CONFUSION || (b - l).abs() > P_CONFUSION {
            return Ok(false);
        }
        if plane.is_some() {
            b_.update_edge_curve(e, Some(new3d), &Location::default(), max(newtol, tol))?;
            if !try_new_pcurve(e, face, &mut bs, &mut a, &mut b, &mut newtol)? {
                return Ok(false);
            }
        }
        b_.update_edge_pcurve_face(e, bs, face, newtol)?;
        b_.update_vertex_tol(&sae.first_vertex(e), newtol)?;
        b_.update_vertex_tol(&sae.last_vertex(e), newtol)?;
        return Ok(true);
    }
    let (_, loc) = bt::surface(face);
    let Some((seq3d, dist)) = loop_on_curve(e, face, &c2d, &crv, t1, t2)? else { return Ok(false) };
    if dist[2] > max(dist[0], dist[1]) {
        let (ftrim, ltrim) = (seq3d[0] - dt, seq3d[1] + dt);
        let Some(bs1) = without_loop(&crv, f, ftrim, ltrim, l)? else { return Ok(false) };
        b_.update_edge_curve(e, Some(Arc::new(Curve::BSpline(bs1))), &loc, 0.)?;
    }
    b_.update_edge_pcurve_face(e, bs, face, 0.)?;
    b_.range_face(e, face, f, l)?;
    b_.same_range(e, false)?;
    ShapeFixEdge::new().fix_same_parameter(e, 0.)?;
    Ok(true)
}

/// RemoveLoop: splits the edge at the crossing; the part before it is missing when it has no length.
fn split_at_loop(e: &Edge, face: &Face, ip: &IntersectionPoint) -> Result<Option<(Option<Edge>, Edge)>> {
    if bt::is_closed_on_face(e, face) {
        return Ok(None);
    }
    let (Some(crv), f, l) = curve3d(e) else { return Ok(None) };
    let (t1, t2) = ordered(ip);
    let sae = ShapeAnalysisEdge::new();
    let (vfirst, vlast) = (sae.first_vertex(e), sae.last_vertex(e));
    let (Some(c2d), a, b) = sae.pcurve_face(e, face, false) else { return Ok(None) };
    let trim2d = |a: f64, b: f64| -> Result<HCurve2d> { Ok(Arc::new(Curve2d::Trimmed(TrimmedCurve2d::new(c2d.clone(), a, b, true, true)?))) };
    let trim3d = |a: f64, b: f64| -> Result<HCurve> { Ok(Arc::new(Curve::Trimmed(TrimmedCurve::new(crv.clone(), a, b, true, true)?))) };
    let trim1 = if t1 - a > P_CONFUSION { Some(trim2d(a, t1)?) } else { None };
    let trim2 = trim2d(t2, b)?;
    let Some((seq3d, dist)) = loop_on_curve(e, face, &c2d, &crv, t1, t2)? else { return Ok(None) };
    let (ftrim, ltrim) = if dist[2] > max(dist[0], dist[1]) { (seq3d[0], seq3d[1]) } else { (seq3d[2], seq3d[2]) };
    let trim3 = if trim1.is_some() { Some(trim3d(f, ftrim)?) } else { None };
    let trim4 = trim3d(ltrim, l)?;
    let (p1, p2) = (crv.value(ftrim)?, crv.value(ltrim)?);
    let b_ = Builder;
    let at = if trim1.is_none() { p2 } else { Pnt::new((p1.x() + p2.x()) / 2., (p1.y() + p2.y()) / 2., (p1.z() + p2.z()) / 2.) };
    let vmid = b_.make_vertex(&at, 0.);
    let sbe = ShapeBuildEdge;
    let part = |first: bool| {
        let n = as_e(&e.empty_copied());
        if (e.orientation() == Orientation::Forward) == first {
            sbe.copy_replace_vertices(&n, &vfirst, &vmid)
        } else {
            sbe.copy_replace_vertices(&n, &vmid, &vlast)
        }
    };
    let finish = |n: Edge, c2: HCurve2d, c3: HCurve, first: f64, last: f64| -> Result<Edge> {
        b_.update_edge_pcurve_face(&n, Some(c2), face, 0.)?;
        b_.update_edge_curve(&n, Some(c3), &Location::default(), 0.)?;
        b_.range(&n, first, last, false)?;
        b_.same_range(&n, false)?;
        let mut sfe = ShapeFixEdge::new();
        sfe.fix_same_parameter(&n, 0.)?;
        sfe.fix_vertex_tolerance(&n)?;
        Ok(n)
    };
    let e1 = match (trim1, trim3) {
        (Some(c2), Some(c3)) => Some(finish(part(true), c2, c3, f, ftrim)?),
        _ => None,
    };
    let e2 = finish(part(false), trim2, trim4, ltrim, l)?;
    Ok(Some((e1, e2)))
}

/// ComputeLocalDeviation: how far the edge lies from the line between two points.
fn compute_local_deviation(edge: &Edge, pint: &Pnt, pnt: &Pnt, mut f: f64, mut l: f64, face: &Face) -> Result<f64> {
    let sae = ShapeAnalysisEdge::new();
    let (Some(c3d), a, b) = sae.curve3d(edge, false) else { return Ok(precision::REAL_LAST) };
    let line = Lin::from_pnt_dir(*pint, occt_gp::Dir::from_vec(Vec3::from_points(pint, pnt))?);
    if let (Some(c), fp, lp) = sae.pcurve_face(edge, face, false) {
        if matches!(&*c, Curve2d::Trimmed(t) if matches!(&**t.basis_curve(), Curve2d::Line(_))) {
            f = a + (f - fp) * (b - a) / (lp - fp);
            l = a + (l - fp) * (b - a) / (lp - fp);
        }
    }
    const NSEG: i32 = 10;
    let step = (l - f) / f64::from(NSEG);
    let mut dev = 0.;
    for i in 1..NSEG {
        dev = max(dev, line.distance(&c3d.value(f + f64::from(i) * step)?));
    }
    Ok(dev)
}

/// A pcurve whose end was moved, and the tolerance that its edge then needs.
struct Bent {
    curve: Option<HCurve2d>,
    first: f64,
    last: f64,
    tol: f64,
}

/// TryBendingPCurve: moves the end of the pcurve to a point.
fn try_bending_pcurve(e: &Edge, face: &Face, p2d: &Pnt2d, end: bool, bent: &mut Bent) -> bool {
    let (c, first, last) = ShapeAnalysisEdge::new().pcurve_face(e, face, false);
    (bent.first, bent.last) = (first, last);
    bent.curve = c;
    let Some(c2d) = bent.curve.clone() else { return false };
    let bend = || -> Result<Option<BSplineCurve2d>> {
        let mut bs = match &*c2d {
            Curve2d::BSpline(b) => b.clone(),
            _ => {
                let trim = TrimmedCurve2d::new(c2d.clone(), first, last, true, true)?;
                curve_to_bspline_2d(&Arc::new(Curve2d::Trimmed(trim)), ParameterisationType::TgtThetaOver2)?
            }
        };
        let par = if end { last } else { first };
        for segmented in [false, true] {
            if segmented {
                bs.segment(first, last, P_CONFUSION)?;
            }
            if (bs.first_parameter() - par).abs() < P_CONFUSION && bs.multiplicity(1)? > bs.degree() {
                bs.set_pole(1, *p2d)?;
                return Ok(Some(bs));
            }
            if (bs.last_parameter() - par).abs() < P_CONFUSION && bs.multiplicity(bs.nb_knots())? > bs.degree() {
                bs.set_pole(bs.nb_poles(), *p2d)?;
                return Ok(Some(bs));
            }
        }
        Ok(None)
    };
    let Ok(Some(bs)) = bend() else { return false };
    bent.curve = Some(Arc::new(Curve2d::BSpline(bs)));
    try_new_pcurve(e, face, &mut bent.curve, &mut bent.first, &mut bent.last, &mut bent.tol).unwrap_or(false)
}

/// CopyReversePcurves: the pcurves that the second edge has and the first has not.
fn copy_reverse_pcurves(toedge: &Edge, fromedge: &Edge, reverse: bool) {
    let from: Vec<CurveRepresentation> = match fromedge.tshape().and_then(|t| t.edge_data()) {
        Some(d) => d.curves.iter().filter(|c| c.is_curve_on_surface()).cloned().collect(),
        None => return,
    };
    let Some(mut to) = toedge.tshape().and_then(|t| t.edge_data_mut()) else { return };
    for gc in from {
        if to.curves.iter().any(|c| c.is_curve_on_surface() && c.is_curve_on_surface_sl(gc.surface(), gc.location())) {
            continue;
        }
        let mut new = gc.copy();
        let (mut fp, mut lp) = gc.range();
        if let CurveRepresentation::CurveOnSurface { pcurve, .. } | CurveRepresentation::CurveOnClosedSurface { pcurve, .. } = &mut new {
            if reverse {
                (fp, lp) = (pcurve.reversed_parameter(lp), pcurve.reversed_parameter(fp));
                *pcurve = Arc::new(pcurve.reversed());
            }
        }
        new.set_range(fp, lp);
        new.set_location(fromedge.location().multiplied(gc.location()).predivided(toedge.location()));
        to.curves.push(new);
    }
}

/// How a surface goes round its poles, where one side of it is a single point: the pole of a ball, the tip of a cone.
#[derive(Clone, Copy)]
pub(crate) struct Turning {
    /// Whether it is `u` that goes round, not `v`.
    by_u: bool,
    /// By how much.
    turn: f64,
}

impl Turning {
    /// `None`: the surface has no pole.
    pub fn of(surf: &mut ShapeAnalysisSurface, prec: f64) -> Result<Option<Self>> {
        const TURN: f64 = 2. * std::f64::consts::PI;
        let s = surf.surface().clone();
        Ok(match &*s {
            Surface::Sphere(_) | Surface::Cone(_) | Surface::Torus(_) | Surface::Revolution(_) => Some(Self { by_u: true, turn: TURN }),
            Surface::BSpline(_) | Surface::Bezier(_) => {
                let (u1, u2, v1, v2) = s.bounds();
                for i in 1..=surf.nb_singularities(prec)? {
                    let Some(singularity) = surf.singularity(i)? else { break };
                    let is_side_of_u = singularity.6;
                    if !is_side_of_u && surf.is_u_closed(prec)? {
                        return Ok(Some(Self { by_u: true, turn: u2 - u1 }));
                    }
                    if is_side_of_u && surf.is_v_closed(prec)? {
                        return Ok(Some(Self { by_u: false, turn: v2 - v1 }));
                    }
                }
                None
            }
            _ => None,
        })
    }

    /// How far round a point is, and how far up between the poles. Seen from outside, up is to the left of round.
    fn at(self, p: &Pnt2d) -> (f64, f64) {
        if self.by_u { (p.x(), p.y()) } else { (p.y(), -p.x()) }
    }

    /// The way round, in `u` and `v`.
    fn round(self, by: f64) -> (f64, f64) {
        if self.by_u { (by, 0.) } else { (0., by) }
    }
}

/// Two edges leave a pole in the same direction if there is less than this part of a turn between them.
const SAME_DIRECTION: f64 = 0.0016;

/// On which border of its face a pole is between two edges: 1 the upper, -1 the lower, 0 if they come from both sides of it.
fn border_at_pole(before: &Edge, after: &Edge, face: &Face, turning: Turning) -> Result<f64> {
    let sae = ShapeAnalysisEdge::new();
    let ((Some(c), a, b), (Some(d), f, l)) = (sae.pcurve_face(before, face, true), sae.pcurve_face(after, face, true)) else {
        return Ok(0.);
    };
    let up = |p: Pnt2d| turning.at(&p).1;
    let from = up(c.value(b)?) - up(c.value(0.5 * (a + b))?);
    let to = up(d.value(f)?) - up(d.value(0.5 * (f + l))?);
    Ok(if from * to > 0. { from.signum() } else { 0. })
}

/// Whether a face has a single wire and its surface a single pole. Such a wire never goes round the pole with the face on its
/// left: that face would have no end. A wire that does so runs the wrong way, and `ShapeFix_Face` turns it.
fn only_wire_at_only_pole(face: &Face, surf: &mut ShapeAnalysisSurface, prec: f64) -> Result<bool> {
    Ok(surf.nb_singularities(prec)? < 2 && Explorer::find(face, ShapeEnum::Wire).count() < 2)
}

/// The way round from the end of one edge to the beginning of the next.
#[derive(Clone, Copy, Default)]
struct Jump {
    /// The number of the edge after it.
    edge: usize,
    is: f64,
    must: f64,
    /// At which pole it is, as `border_at_pole` says it. 0: at none.
    pole: f64,
    /// Both edges leave the pole in the same direction.
    touching: bool,
    /// There is an edge without length already.
    settled: bool,
    /// They do so, and both had their curve on the surface before the healing: nothing or a whole turn, it stays as it is.
    given: bool,
}

/// How a wire has to pass the poles of a turned surface so that its face lies to its left, and how often it then goes round.
/// `None` where it cannot be told.
///
/// Where a wire passes a pole, its next edge leaves the pole at another `u`, or at the same one. The face lies to the left of
/// the wire, so at a pole on the upper border of the face the wire goes on at a smaller `u`, and on the lower border at a
/// larger one. An edge that goes to a pole and back has the face on both sides: there `u` changes by a whole turn. A wire that
/// passes a pole several times does so with all these ways together, since the face fills less than one turn about the pole.
///
/// `is_given`: the edge had its curve on the surface before the healing.
fn jumps_at_poles(edges: &[Edge], face: &Face, surf: &mut ShapeAnalysisSurface, turning: Turning, prec: f64, is_given: impl Fn(&Edge) -> bool) -> Result<Option<(Vec<Jump>, f64)>> {
    let sae = ShapeAnalysisEdge::new();
    let turn = turning.turn;
    let nearest = |x: f64| x - turn * (x / turn).round();
    // The first and the last u of each edge.
    let mut ends = Vec::with_capacity(edges.len());
    for e in edges {
        let (Some(c), a, b) = sae.pcurve_face(e, face, true) else { return Ok(None) };
        ends.push((turning.at(&c.value(a)?).0, turning.at(&c.value(b)?).0));
    }
    let real: Vec<usize> = (0..edges.len()).filter(|&i| !bt::degenerated(&edges[i])).collect();
    let mut jumps: Vec<Jump> = Vec::with_capacity(real.len());
    for (k, &i) in real.iter().enumerate() {
        let last = real[if k == 0 { real.len() - 1 } else { k - 1 }];
        let (before, e) = (&edges[last], &edges[i]);
        let v = sae.first_vertex(e);
        if v.is_null() {
            return Ok(None);
        }
        let mut j = Jump { edge: i, is: ends[i].0 - ends[last].1, ..Jump::default() };
        j.must = nearest(j.is);
        // The edges without length between the two.
        let (mut at, mut without_length) = (last, 0.);
        while real.len() < edges.len() {
            occt_parallel::tick();
            at = if at + 1 == edges.len() { 0 } else { at + 1 };
            if at == i {
                break;
            }
            j.settled = true;
            without_length += ends[at].1 - ends[at].0;
        }
        if surf.degenerated_values(point_of(&v)?, max(prec, tol_of(&v)?))?.is_some() {
            j.pole = border_at_pole(before, e, face, turning)?;
            // Where the edge before does not come to the vertex, the wire has a gap, and nothing is known about it.
            if j.pole == 0. || !sae.last_vertex(before).is_same(&v) {
                return Ok(None);
            }
            if j.settled {
                j.must = without_length + nearest(j.is - without_length);
            } else if j.must.abs() > SAME_DIRECTION * turn {
                j.must = -j.pole * (-j.pole * j.is).rem_euclid(turn);
            } else if is_given(e) && is_given(before) {
                j.given = true;
                j.must = j.is;
            } else if e.is_partner(before) {
                j.must -= j.pole * turn;
            } else {
                j.touching = true;
            }
        }
        jumps.push(j);
    }
    // Between two edges that touch each other at a pole is nothing, or everything. If they touch at both poles it is a narrow
    // strip, or all of the surface, cut open.
    if jumps.iter().all(|j| j.touching) {
        for j in &mut jumps {
            let width = (-j.pole * j.is).rem_euclid(turn);
            j.must = -j.pole * if width < P_CONFUSION { turn } else { width };
            j.touching = false;
        }
    }
    for pole in [1., -1.] {
        let mut here: Vec<&mut Jump> = jumps.iter_mut().filter(|j| j.pole == pole && !j.touching).collect();
        if here.len() < 2 {
            continue;
        }
        let mut right = -pole * (-pole * here.iter().map(|j| j.must).sum::<f64>()).rem_euclid(turn);
        if right.abs() < P_CONFUSION {
            right = -pole * turn;
        }
        // As it is, the wire may already go the right way in all. If not, those jumps change that would be wrong alone.
        let mut turns = ((right - here.iter().map(|j| if j.settled { j.must } else { j.is }).sum::<f64>()) / turn).round();
        for j in here.iter_mut().filter(|j| !j.settled && !j.given) {
            let alone = ((j.must - j.is) / turn).round();
            let by = if alone * turns > 0. { alone.signum() * min(alone.abs(), turns.abs()) } else { 0. };
            j.must = j.is + by * turn;
            turns -= by;
        }
        if let Some(j) = here.iter_mut().find(|j| !j.settled && !j.given) {
            j.must += turns * turn;
        }
    }
    // A wire comes back to where it began, or goes once round the pole at which it is not, and that one is inside the face.
    let mut lap = (real.iter().map(|&i| ends[i].1 - ends[i].0).chain(jumps.iter().map(|j| j.must)).sum::<f64>() / turn).round();
    for i in 0..jumps.len() {
        let j = jumps[i];
        if j.touching && j.pole * lap > 0. && jumps.iter().filter(|k| k.pole == j.pole).count() == 1 {
            jumps[i].must -= j.pole * turn;
            lap -= j.pole;
        }
    }
    Ok(Some((jumps, lap)))
}

/// Turns the wire of a face on a turned surface round at the poles to the side on which its face is. `true`: it went the
/// other way.
///
/// OCCT does not look at the side. It takes the wire as it finds it, and the face becomes what is on the other side, or lies
/// over itself.
fn turn_at_poles(edges: &[Edge], face: &Face, surf: &mut ShapeAnalysisSurface, turning: Turning, prec: f64, is_given: impl Fn(&Edge) -> bool) -> Result<bool> {
    let turn = turning.turn;
    let Some((jumps, lap)) = jumps_at_poles(edges, face, surf, turning, prec, is_given)? else { return Ok(false) };
    if jumps.iter().any(|j| j.settled) || jumps.len() < edges.len() {
        return Ok(false);
    }
    let wrong = |j: &Jump| j.pole != 0. && (j.must - j.is).abs() > 0.1 * turn;
    // More than once round no wire goes, nor once if there is no other pole and no other wire: this one has its face on the
    // right, against what the file says.
    if !jumps.iter().any(wrong) || lap.abs() > 1. || lap != 0. && only_wire_at_only_pole(face, surf, prec)? {
        return Ok(false);
    }
    // A wire that goes round does not end where it began: one jump then stays as it is, and `fix_degenerated_edge` makes its
    // edge the right way round.
    let sae = ShapeAnalysisEdge::new();
    let nb = edges.len();
    let ordinary = |j: &Jump| j.pole != 0. && !j.touching && !edges[j.edge].is_partner(&edges[if j.edge == 0 { nb - 1 } else { j.edge - 1 }]);
    let first = jumps.iter().position(ordinary).or_else(|| jumps.iter().position(wrong)).unwrap_or(0);
    let sbe = ShapeBuildEdge;
    let (mut by, mut any) = (0., false);
    for i in (first + 1..nb).chain(0..first) {
        by += jumps[i].must - jumps[i].is;
        let turns = (by / turn).round() * turn;
        if turns != 0. {
            if let (Some(c), _, _) = sae.pcurve_face(&edges[i], face, true) {
                let (du, dv) = turning.round(turns);
                sbe.replace_pcurve(&edges[i], shifted(&c, du, dv)?, face);
                update_edge_uv_points(&edges[i], face)?;
                any = true;
            }
        }
    }
    Ok(any)
}

impl ShapeFixWire {
    /// FixShifted: pcurves that lie whole periods away from their neighbours are brought beside them.
    pub fn fix_shifted(&mut self) -> Result<bool> {
        self.statuses.last_fix = OK;
        let (true, Some(handle)) = (self.is_ready(), self.surface()) else { return Ok(false) };
        let face = self.face();
        let mut surf = handle.borrow_mut();
        let gs = surf.surface().clone();
        let prec = self.root.precision();
        let max_tol = self.root.max_tolerance();
        let uclosed = surf.is_u_closed(prec)?;
        let mut vclosed = surf.is_v_closed(prec)? || matches!(*gs, Surface::Sphere(_));
        let mut v_crv_period = None;
        let is_revolution = matches!(*gs, Surface::Revolution(_));
        if let Surface::Revolution(r) = &*gs {
            let base = base_curve(r.basis_curve());
            if base.is_periodic() {
                vclosed = true;
                v_crv_period = Some(base.period()?);
            }
        }
        if !uclosed && !vclosed {
            return Ok(false);
        }
        let (suf, sul, svf, svl) = gs.bounds();
        let su_mid = 0.5 * (suf + sul);
        let sv_mid = 0.5 * (svf + svl);
        let u_range = if uclosed { (sul - suf).abs() } else { precision::REAL_LAST };
        let v_range = v_crv_period.unwrap_or(if vclosed { (svl - svf).abs() } else { precision::REAL_LAST });
        let (u_tol, v_tol) = (0.2 * u_range, 0.2 * v_range);
        let sae = ShapeAnalysisEdge::new();
        let sbe = ShapeBuildEdge;
        let all: Vec<Edge> = (1..=self.nb_edges()).map(|i| self.analyzer.edge(i)).collect();
        // Without the degenerated edges that have no pcurve. Indices from 1.
        let edges: Vec<Edge> = all.iter().filter(|e| !(bt::degenerated(e) && !sae.has_pcurve_face(e, &face))).cloned().collect();
        let nb = edges.len();
        let edge = |i: usize| &edges[i - 1];
        let shift = |e: &Edge, du: f64, dv: f64| -> Result<bool> {
            let (Some(c), _, _) = sae.pcurve_face(e, &face, true) else { return Ok(false) };
            sbe.replace_pcurve(e, shifted(&c, du, dv)?, &face);
            update_edge_uv_points(e, &face)?;
            Ok(true)
        };
        let mut end = nb == 0;
        let mut degstop = false;
        let mut stop = nb;
        let mut degn2 = 0;
        let mut pdeg = Pnt::new(0., 0., 0.);
        let mut bx = occt_bnd::BndBox2d::new();
        let mut next = 1;
        let mut n1 = nb;
        // Goes round once more from a singular point, twice at most.
        for _ in 0..4 * nb + 4 {
            if end {
                break;
            }
            let mut n2 = next;
            if n2 > nb {
                n2 = 1;
            }
            if n2 == stop {
                end = true;
            }
            let (before, e2) = (n1, edge(n2));
            n1 = n2;
            next = n2 + 1;
            let e1 = edge(before);
            if bt::degenerated(e1) || bt::degenerated(e2) {
                if !degstop {
                    stop = n2;
                    degstop = true;
                }
                continue;
            }
            let v = sae.first_vertex(e2);
            if v.is_null() {
                continue;
            }
            let p = point_of(&v)?;
            // 1: singular along u, 2: along v.
            let mut is_deg = 0;
            if let Some((d1, d2, _, _)) = surf.degenerated_values(p, max(prec, tol_of(&v)?))? {
                is_deg = if (d1.x() - d2.x()).abs() > (d1.y() - d2.y()).abs() { 1 } else { 2 };
            }
            let c1 = sae.pcurve_face(e1, &face, true);
            let c2 = sae.pcurve_face(e2, &face, true);
            if is_revolution {
                let mut missing = false;
                for (deg, closed) in [(1, vclosed), (2, uclosed)] {
                    if is_deg != 0 || closed {
                        continue;
                    }
                    let (Some(c), a1, b1) = &c1 else {
                        missing = true;
                        break;
                    };
                    let (pa, pb) = (c.value(*a1)?, c.value(*b1)?);
                    let (p1, p2) = if deg == 1 { (Pnt2d::new(suf, pb.y()), Pnt2d::new(sul, pb.y())) } else { (Pnt2d::new(pb.x(), svf), Pnt2d::new(pb.x(), svl)) };
                    if surf.is_degenerated_segment(p1, p2, max_tol, 10.)? && !surf.is_degenerated_segment(pa, pb, max_tol, 10.)? {
                        is_deg = deg;
                    }
                }
                if missing {
                    continue;
                }
            }
            if is_deg != 0 {
                if !degstop {
                    stop = n2;
                    degstop = true;
                }
                if degn2 == 0 {
                    degn2 = n2;
                    pdeg = p;
                } else if pdeg.square_distance(&p) < prec * prec {
                    degn2 = n2;
                } else {
                    // Between two poles: the half that lies on the wrong side goes to the other.
                    let cx1 = sae.pcurve_face(edge(if degn2 > 1 { degn2 - 1 } else { nb }), &face, true);
                    let cx2 = sae.pcurve_face(edge(degn2), &face, true);
                    let ((Some(c2d1), a1, b1), (Some(c2d2), a2, b2), (Some(cx1), ax1, bx1), (Some(cx2), ax2, bx2)) = (&c1, &c2, &cx1, &cx2) else {
                        self.statuses.last_fix |= enc(Status::Fail1);
                        continue;
                    };
                    let (a1, b1, a2, b2, ax1, bx1, ax2, bx2) = (*a1, *b1, *a2, *b2, *ax1, *bx1, *ax2, *bx2);
                    let (pd1, pd2) = (cx1.value(bx1)?, cx2.value(ax2)?);
                    let (pn1, pn2) = (c2d1.value(b1)?, c2d2.value(a2)?);
                    let (x, period) = if uclosed { ((1., 0.), u_range) } else { ((0., 1.), v_range) };
                    let cross = |p: &Pnt2d, q: &Pnt2d| (p.x() - q.x()) * x.1 - (p.y() - q.y()) * x.0;
                    let dot = |p: &Pnt2d| p.x() * x.0 + p.y() * x.1;
                    let dot2 = |p: &Pnt2d, q: &Pnt2d| (p.x() - q.x()) * x.0 + (p.y() - q.y()) * x.1;
                    let rot1 = cross(&pn1, &pd2);
                    let rot2 = cross(&pd1, &pn2);
                    let scld = dot2(&pd2, &pd1);
                    let scln = dot2(&pn2, &pn1);
                    if rot1 * rot2 < -P_CONFUSION
                        && scld * scln < -P_CONFUSION
                        && scln.abs() > 0.1 * period
                        && scld.abs() > 0.1 * period
                        && rot1 * scld > P_CONFUSION
                        && rot2 * scln > P_CONFUSION
                    {
                        let sign = if rot2 > 0. { 1. } else { -1. };
                        let mut deep1 = precision::REAL_LAST;
                        for q in [pn2, pd1, c2d2.value(b2)?, cx1.value(ax1)?, c2d2.value(0.5 * (a2 + b2))?, cx1.value(0.5 * (ax1 + bx1))?] {
                            deep1 = min(deep1, sign * dot(&q));
                        }
                        let mut deep2 = -precision::REAL_LAST;
                        for q in [pn1, pd2, c2d1.value(a1)?, cx2.value(bx2)?, c2d1.value(0.5 * (a1 + b1))?, cx2.value(0.5 * (ax2 + bx2))?] {
                            deep2 = max(deep2, sign * dot(&q));
                        }
                        let deep = deep2 - deep1;
                        let dx = adjust_to_period(deep, P_CONFUSION, period + P_CONFUSION);
                        let by = if scld > 0. { -dx } else { dx };
                        let mut k = degn2;
                        loop {
                            occt_parallel::tick();
                            if k > nb {
                                k = 1;
                            }
                            if k == n2 {
                                break;
                            }
                            shift(edge(k), x.0 * by, x.1 * by)?;
                            k += 1;
                        }
                        self.statuses.last_fix |= enc(Status::Done1);
                        continue;
                    }
                }
            }
            let ((Some(c2d1), _, b1), (Some(c2d2), a2, _)) = (&c1, &c2) else {
                self.statuses.last_fix |= enc(Status::Fail1);
                continue;
            };
            let p2d1 = c2d1.value(*b1)?;
            let p2d2 = c2d2.value(*a2)?;
            bx.add_pnt(&p2d1);
            let (mut du, mut dv) = (0., 0.);
            if uclosed && is_deg != 1 {
                let dx = (p2d2.x() - p2d1.x()).abs();
                if dx > u_range - u_tol {
                    du = adjust_by_period(p2d2.x(), p2d1.x(), u_range);
                } else if dx > u_tol && stop == nb {
                    stop = n2;
                }
            }
            if vclosed && is_deg != 2 {
                let dy = (p2d2.y() - p2d1.y()).abs();
                if dy > v_range - v_tol {
                    dv = adjust_by_period(p2d2.y(), p2d1.y(), v_range);
                } else if dy > v_tol && stop == nb {
                    stop = n2;
                }
            }
            if du == 0. && dv == 0. {
                continue;
            }
            self.statuses.last_fix |= enc(Status::Done1);
            sbe.replace_pcurve(e2, shifted(c2d2, du, dv)?, &face);
            update_edge_uv_points(e2, &face)?;
        }
        drop(surf);
        self.turn_at_poles(&edges)?;
        let Ok((umin, vmin, umax, vmax)) = bx.get() else { return Ok(false) };
        if (umin + umax - suf - sul).abs() < u_range && (vmin + vmax - svf - svl).abs() < v_range && !self.last_fix_status(Status::Done) {
            return Ok(false);
        }
        // The whole wire into the middle of the surface.
        let mut bx = occt_bnd::BndBox2d::new();
        for e in &edges {
            if let (Some(c), a, b) = sae.pcurve_face(e, &face, true) {
                bx.add_pnt(&c.value(a)?);
                bx.add_pnt(&c.value(0.5 * (a + b))?);
            }
        }
        let Ok((umin, vmin, umax, vmax)) = bx.get() else { return Ok(false) };
        let du = if uclosed { adjust_by_period(0.5 * (umin + umax), su_mid, u_range) } else { 0. };
        let dv = if vclosed { adjust_by_period(0.5 * (vmin + vmax), sv_mid, v_range) } else { 0. };
        if du == 0. && dv == 0. {
            return Ok(true);
        }
        self.statuses.last_fix |= enc(Status::Done2);
        for e in &all {
            shift(e, du, dv)?;
        }
        Ok(true)
    }

    /// Turns the wire at the poles to the side of its face, where that is known.
    pub(crate) fn turn_at_poles(&mut self, edges: &[Edge]) -> Result<()> {
        if let (true, Some(surf)) = (self.side_is_known, self.surface()) {
            let (mut surf, prec, face) = (surf.borrow_mut(), self.root.precision(), self.face());
            if let Some(turning) = Turning::of(&mut surf, prec)? {
                if turn_at_poles(edges, &face, &mut surf, turning, prec, |e| self.has_own_pcurve(e, &face))? {
                    self.statuses.last_fix |= enc(Status::Done1);
                }
            }
        }
        Ok(())
    }

    /// FixDegenerated(num): adds the edge without length at a singular point, or turns the edge into one.
    pub fn fix_degenerated_edge(&mut self, num: i32) -> Result<bool> {
        self.statuses.last_fix = OK;
        if !self.is_ready() {
            return Ok(false);
        }
        let (_, p2d1, mut p2d2) = self.analyzer.check_degenerated_p2d(num)?;
        if self.analyzer.last_check_status(Status::Fail1) {
            self.statuses.last_fix |= enc(Status::Fail1);
        }
        if self.analyzer.last_check_status(Status::Fail2) {
            self.wire_data().remove(num);
            self.statuses.last_fix |= enc(Status::Done3);
            return Ok(true);
        }
        if !self.analyzer.last_check_status(Status::Done) {
            return Ok(false);
        }
        let face = self.face();
        let nb = self.nb_edges();
        let n2 = if num > 0 { num } else { nb };
        let n1 = if n2 > 1 { n2 - 1 } else { nb };
        let lack = self.analyzer.last_check_status(Status::Done1);
        // The face is on the side of `turn_at_poles`.
        if let (true, true, Some(surf)) = (lack, self.side_is_known, self.surface()) {
            let (mut surf, prec) = (surf.borrow_mut(), self.root.precision());
            if let (Some(turning), false) = (Turning::of(&mut surf, prec)?, only_wire_at_only_pole(&face, &mut surf, prec)?) {
                let edges: Vec<Edge> = (1..=nb).map(|i| self.analyzer.edge(i)).collect();
                let jumps = jumps_at_poles(&edges, &face, &mut surf, turning, prec, |e| self.has_own_pcurve(e, &face))?.map_or(vec![], |x| x.0);
                let here = jumps.iter().find(|j| j.edge as i32 + 1 == n2 && j.pole != 0. && !j.touching && !j.settled);
                let is = turning.at(&p2d2).0 - turning.at(&p2d1).0;
                if let Some(j) = here.filter(|j| (j.must - is).abs() > 0.1 * turning.turn) {
                    let (du, dv) = turning.round(j.must - is);
                    p2d2 = Pnt2d::new(p2d2.x() + du, p2d2.y() + dv);
                }
            }
        }
        let vect = Vec2d::from_points(&p2d1, &p2d2);
        let line = Arc::new(Curve2d::Line(Line2d::from_pnt_dir(p2d1, Dir2d::from_vec(&vect)?)));
        let b = Builder;
        let deg = b.make_edge_empty();
        b.degenerated(&deg, true)?;
        b.update_edge_pcurve_face(&deg, Some(line), &face, CONFUSION)?;
        b.range_face(&deg, &face, 0., vect.magnitude())?;
        let n3 = if lack {
            n2
        } else if n2 < nb {
            n2 + 1
        } else {
            1
        };
        let sae = ShapeAnalysisEdge::new();
        b.add(&deg, &sae.last_vertex(&self.analyzer.edge(n1)).oriented(Orientation::Forward))?;
        b.add(&deg, &sae.first_vertex(&self.analyzer.edge(n3)).oriented(Orientation::Reversed))?;
        let deg = deg.oriented(Orientation::Forward);
        if lack {
            self.wire_data().add_edge(&deg, n2);
            self.statuses.last_fix |= enc(Status::Done1);
        } else {
            self.wire_data().set(&deg, n2);
            self.statuses.last_fix |= enc(Status::Done2);
        }
        Ok(true)
    }

    /// FixSelfIntersectingEdge: the loop is cut off, or the edge is split where it crosses itself.
    pub fn fix_self_intersecting_edge(&mut self, num: i32) -> Result<bool> {
        self.statuses.last_fix = OK;
        if !self.is_ready() {
            return Ok(false);
        }
        let (_, mut points2d, mut points3d) = self.analyzer.check_self_intersecting_edge_pts(num)?;
        if self.analyzer.last_check_status(Status::Fail) {
            self.statuses.last_fix |= enc(Status::Fail1);
        }
        if !self.analyzer.last_check_status(Status::Done) {
            return Ok(false);
        }
        let at = if num > 0 { num } else { self.nb_edges() };
        let e = self.analyzer.edge(at);
        let given = e.clone();
        let face = self.face();
        let sae = ShapeAnalysisEdge::new();
        let b = Builder;
        let max_tol = self.root.max_tolerance();
        let mode = self.modes.modify_remove_loop;
        if mode < 1 {
            let (v1, v2) = (sae.first_vertex(&e), sae.last_vertex(&e));
            let (mut tol1, mut tol2) = (tol_of(&v1)?, tol_of(&v2)?);
            let (pnt1, pnt2) = (point_of(&v1)?, point_of(&v2)?);
            let (c2d, f2d, l2d) = sae.pcurve_face(&e, &face, false);
            for _ in 0..30 {
                let mut loop_removed = false;
                let (mut prev_first, mut prev_last) = (0., 0.);
                for (ip, pint) in points2d.iter().zip(&points3d) {
                    let dist21 = pnt1.square_distance(pint);
                    let dist22 = pnt2.square_distance(pint);
                    if dist21 < tol1 * tol1 || dist22 < tol2 * tol2 {
                        continue;
                    }
                    let newtol = 1.001 * min(dist21, dist22).sqrt();
                    if self.modes.modify_geometry {
                        let (firstpar, lastpar) = (ip.param_on_first(), ip.param_on_second());
                        if firstpar > prev_first && lastpar < prev_last {
                            continue;
                        }
                        if remove_loop(&e, &face, ip, 0.1, min(max_tol, max(newtol, self.root.precision())), mode == 0)? {
                            self.statuses.last_fix |= enc(Status::Done4);
                            loop_removed = true;
                            (prev_first, prev_last) = (firstpar, lastpar);
                            continue;
                        }
                    }
                    if newtol < max_tol {
                        self.statuses.last_fix |= enc(Status::Done1);
                        if dist21 < dist22 {
                            tol1 = newtol;
                            b.update_vertex_tol(&v1, tol1)?;
                        } else {
                            tol2 = newtol;
                            b.update_vertex_tol(&v2, tol2)?;
                        }
                    } else {
                        self.statuses.last_fix |= enc(Status::Fail2);
                    }
                }
                if !loop_removed {
                    break;
                }
                // Is it gone? If not, the old pcurve comes back and the next point is tried.
                let (_, p2, p3) = self.analyzer.check_self_intersecting_edge_pts(num)?;
                if !self.analyzer.last_check_status(Status::Done) {
                    break;
                }
                (points2d, points3d) = (p2, p3);
                b.update_edge_pcurve_face(&e, c2d.clone(), &face, 0.)?;
                b.range_face(&e, &face, f2d, l2d)?;
            }
        }
        if mode == 1 {
            let mut parts: Vec<Edge> = Vec::new();
            let mut newtol = 0.;
            if let (true, Some(ip)) = (self.modes.modify_geometry, points2d.first()) {
                if let Some((e1, e2)) = split_at_loop(&e, &face, ip)? {
                    self.statuses.last_fix |= enc(Status::Done4);
                    newtol = bt::tolerance_edge(&e2);
                    if let Some(e1) = e1 {
                        newtol = max(bt::tolerance_edge(&e1), newtol);
                        parts.push(e1);
                    }
                    parts.push(e2);
                }
            }
            if newtol > max_tol {
                self.statuses.last_fix |= enc(Status::Fail2);
            }
            let split = !parts.is_empty();
            // Without a split OCCT puts a wire without edges into the place of the edge.
            let mut sewd = WireData::new();
            for p in &parts {
                sewd.add_edge(p, 0);
            }
            if let Some(c) = self.context() {
                c.replace(&e, &sewd.wire());
                self.update_wire();
            } else {
                self.wire_data().remove(at);
                let at = if num > 0 { num } else { self.nb_edges() };
                self.wire_data().add_wire(&sewd.wire(), at);
            }
            if split {
                self.statuses.last_fix |= enc(Status::Done8);
            }
        }
        if self.last_fix_status(Status::Done) && self.shape.is_some() {
            self.root.warn(&given, "FixAdvWire.FixIntersection.MSG5");
        }
        Ok(self.last_fix_status(Status::Done))
    }

    /// FixIntersectingEdges(num): two neighbours that cross beside their common vertex end where they cross.
    pub fn fix_intersecting_edges_adj(&mut self, num: i32) -> Result<bool> {
        self.statuses.last_fix = OK;
        if !self.is_ready() || self.nb_edges() < 2 {
            return Ok(false);
        }
        let (_, points2d, points3d, errors) = self.analyzer.check_intersecting_adj_pts(num)?;
        if self.analyzer.last_check_status(Status::Fail) {
            self.statuses.last_fix |= enc(Status::Fail1);
        }
        if !self.analyzer.last_check_status(Status::Done) {
            return Ok(false);
        }
        let nb = self.nb_edges();
        let n2 = if num > 0 { num } else { nb };
        let n1 = if n2 > 1 { n2 - 1 } else { nb };
        let (mut e1, mut e2) = (self.analyzer.edge(n1), self.analyzer.edge(n2));
        let ctx = self.context();
        if let Some(c) = &ctx {
            (e1, e2) = (as_e(&c.apply(&e1)), as_e(&c.apply(&e2)));
        }
        let face = self.face();
        let max_tol = self.root.max_tolerance();
        let is_forward1 = e1.orientation() == Orientation::Forward;
        let is_forward2 = e2.orientation() == Orientation::Forward;
        let (a1, b1) = bt::range_on_face(&e1, &face);
        let (a2, b2) = bt::range_on_face(&e2, &face);
        let sae = ShapeAnalysisEdge::new();
        let sbe = ShapeBuildEdge;
        let b = Builder;
        let (mut vp, mut v1) = (sae.first_vertex(&e1), sae.last_vertex(&e1));
        let (mut v2, mut vn) = (sae.first_vertex(&e2), sae.last_vertex(&e2));
        let mut tol = tol_of(&v1)?;
        let mut pnt = point_of(&v1)?;
        let (mut prev_range1, mut prev_range2) = (precision::REAL_LAST, precision::REAL_LAST);
        let (mut cut_edge1, mut cut_edge2, mut is_cut_line, mut is_changed_edge) = (false, false, false, false);
        for ((ip, pint), &rad) in points2d.iter().zip(&points3d).zip(&errors) {
            let (param1, param2) = if num == 1 { (ip.param_on_second(), ip.param_on_first()) } else { (ip.param_on_first(), ip.param_on_second()) };
            let new_range1 = ((if is_forward1 { a1 } else { b1 }) - param1).abs();
            let new_range2 = ((if is_forward2 { b2 } else { a2 }) - param2).abs();
            if new_range1 > prev_range1 && new_range2 > prev_range2 {
                continue;
            }
            let mut newtol = 1.0001 * (pnt.distance(pint) + rad);
            let mut loc_may_edit = self.modes.modify_topology;
            if newtol > tol {
                // A wider edge may do instead of a wider vertex.
                let te1 = rad + compute_local_deviation(&e1, pint, &pnt, param1, if is_forward1 { b1 } else { a1 }, &face)?;
                let te2 = rad + compute_local_deviation(&e2, pint, &pnt, if is_forward2 { a2 } else { b2 }, param2, &face)?;
                let maxte = max(te1, te2);
                if maxte < max_tol && maxte < newtol {
                    if bt::tolerance_edge(&e1) < te1 || bt::tolerance_edge(&e2) < te2 {
                        if let Some(c) = &ctx {
                            is_changed_edge = true;
                            let vv1 = c.copy_vertex(&v1, -1.)?;
                            let same = vp.is_same(&vn);
                            let vvp = c.copy_vertex(&vp, -1.)?;
                            let vvn = if same { vvp.clone() } else { c.copy_vertex(&vn, -1.)? };
                            let ee1 = sbe.copy_replace_vertices(&e1, &vvp, &vv1);
                            let ee2 = sbe.copy_replace_vertices(&e2, &vv1, &vvn);
                            c.replace(&e1, &ee1);
                            c.replace(&e2, &ee2);
                            self.update_wire();
                            (e1, e2) = (self.analyzer.edge(n1), self.analyzer.edge(n2));
                            (vp, v1) = (sae.first_vertex(&e1), sae.last_vertex(&e1));
                            (v2, vn) = (sae.first_vertex(&e2), sae.last_vertex(&e2));
                        }
                        for (e, te) in [(&e1, te1), (&e2, te2)] {
                            b.update_edge_tol(e, 1.000001 * te)?;
                            b.update_vertex_tol(&sae.first_vertex(e), 1.000001 * te)?;
                            b.update_vertex_tol(&sae.last_vertex(e), 1.000001 * te)?;
                        }
                        self.statuses.last_fix |= enc(Status::Done6);
                        loc_may_edit = false;
                    }
                    newtol = 1.000001 * maxte;
                }
            }
            if !(loc_may_edit || newtol <= max_tol) {
                self.statuses.last_fix |= enc(Status::Fail2);
                continue;
            }
            prev_range1 = new_range1;
            prev_range2 = new_range2;
            if loc_may_edit {
                newtol = 1.0001 * (pnt.distance(pint) + rad);
                let tool = ShapeFixSplitTool::new();
                let mut cut = |e: &Edge, pend: f64, param: f64| -> Result<bool> {
                    let (done, line) = tool.cut_edge(e, pend, param, &face)?;
                    is_cut_line = line;
                    Ok(done)
                };
                if cut(&e1, if is_forward1 { a1 } else { b1 }, param1)? {
                    cut_edge1 = true;
                } else if v1.is_same(&vp) {
                    self.statuses.last_fix |= enc(Status::Done3);
                } else {
                    loc_may_edit = false;
                }
                if cut(&e2, if is_forward2 { b2 } else { a2 }, param2)? {
                    cut_edge2 = true;
                } else if v2.is_same(&vn) {
                    self.statuses.last_fix |= enc(Status::Done4);
                } else {
                    loc_may_edit = false;
                }
            }
            if loc_may_edit && new_range1 <= prev_range1 && new_range2 <= prev_range2 && bt::same_parameter(&e1) && bt::same_parameter(&e2) || is_cut_line {
                self.statuses.last_fix |= enc(Status::Done2);
                pnt = *pint;
                if tol <= rad {
                    self.statuses.last_fix |= enc(Status::Done1);
                    tol = 1.001 * rad;
                }
            } else if tol < newtol {
                self.statuses.last_fix |= enc(Status::Done1);
                tol = newtol;
            }
        }
        if !self.last_fix_status(Status::Done) {
            return Ok(false);
        }
        match &ctx {
            Some(c) if !is_changed_edge => {
                c.copy_vertex_at(&v1, &pnt, tol)?;
                if !v1.is_same(&v2) {
                    c.copy_vertex_at(&v2, &pnt, tol)?;
                }
            }
            _ => {
                b.update_vertex(&v1, &pnt, tol)?;
                b.update_vertex(&v2, &pnt, tol)?;
            }
        }
        for (cut, mut e) in [(cut_edge1, e1), (cut_edge2 && !is_cut_line, e2)] {
            if cut {
                if let Some(c) = &ctx {
                    e = as_e(&c.apply(&e));
                }
                self.fix_edge.fix_same_parameter(&e, 0.)?;
            }
        }
        if cut_edge1 || cut_edge2 {
            self.statuses.last_fix |= enc(Status::Done7);
        }
        self.warn_crossing();
        Ok(true)
    }

    fn warn_crossing(&self) {
        if let Some(w) = &self.shape {
            self.root.warn(w, "FixAdvWire.FixIntersection.MSG10");
        }
    }

    /// FixIntersectingEdges(num1, num2): tolerances that cover the crossing of two edges that are no neighbours.
    pub fn fix_intersecting_edges_pair(&mut self, num1: i32, num2: i32) -> Result<bool> {
        self.statuses.last_fix = OK;
        if !self.is_ready() {
            return Ok(false);
        }
        let (_, points2d, points3d, errors) = self.analyzer.check_intersecting_pair_pts(num1, num2)?;
        if self.analyzer.last_check_status(Status::Fail) {
            self.statuses.last_fix |= enc(Status::Fail1);
        }
        if !self.analyzer.last_check_status(Status::Done) {
            return Ok(false);
        }
        let nb = self.nb_edges();
        let n2 = if num1 > 0 { num1 } else { nb };
        let n1 = if num2 > 1 { num2 } else { nb };
        if n1 == n2 {
            return Ok(false);
        }
        let (edge1, edge2) = (self.analyzer.edge(n1), self.analyzer.edge(n2));
        let sae = ShapeAnalysisEdge::new();
        let vertices = [sae.first_vertex(&edge1), sae.last_vertex(&edge1), sae.first_vertex(&edge2), sae.last_vertex(&edge2)];
        let vertex_points = vertices.each_ref().map(bt::pnt);
        let vertex_tolers = vertices.each_ref().map(bt::tolerance_vertex);
        let mut new_tolers = [0.; 4];
        let (mut new_tol_edge1, mut new_tol_edge2) = (0.0, 0.0);
        for ((ip, pint), &rad) in points2d.iter().zip(&points3d).zip(&errors) {
            let (mut vtx1_param, mut vtx2_param) = (0., 0.);
            let mut min_dist = precision::REAL_LAST;
            let mut nearest = Pnt::new(0., 0., 0.);
            let mut necessary = 0.0;
            for c1 in 0..2 {
                for c2 in 2..4 {
                    let ip_dist = pint.distance(&vertex_points[c1]);
                    let vtx_dist = vertex_points[c1].distance(&vertex_points[c2]);
                    if min_dist > ip_dist && ip_dist > vtx_dist {
                        necessary = vtx_dist;
                        nearest = vertex_points[c1];
                        min_dist = ip_dist;
                        vtx1_param = bt::parameter(&vertices[c1], &edge1)?;
                        vtx2_param = bt::parameter(&vertices[c2], &edge2)?;
                    }
                }
            }
            if min_dist < gp::resolution() {
                continue;
            }
            let (curve1, _, _) = curve3d(&edge1);
            let (curve2, _, _) = curve3d(&edge2);
            let (mut max_edge_tol1, mut max_edge_tol2) = (0.0, 0.0);
            if let (true, Some(c1), Some(c2)) = (min_dist < precision::REAL_LAST, curve1, curve2) {
                let lig = Lin::from_pnt_dir(nearest, occt_gp::Dir::from_vec(Vec3::from_points(&nearest, pint))?);
                let du1 = 0.05 * (ip.param_on_first() - vtx1_param);
                let du2 = 0.05 * (ip.param_on_second() - vtx2_param);
                let (tole1, tole2) = (bt::tolerance_edge(&edge1), bt::tolerance_edge(&edge2));
                for i in 2..19 {
                    let d1 = lig.distance(&c1.value(vtx1_param + f64::from(i) * du1)?) * 2.0000001;
                    if d1 > tole1 && d1 > max_edge_tol1 {
                        max_edge_tol1 = d1;
                    }
                    let d2 = lig.distance(&c2.value(vtx2_param + f64::from(i) * du2)?) * 2.0000001;
                    if d2 > tole2 && d2 > max_edge_tol2 {
                        max_edge_tol2 = d2;
                    }
                }
                if max_edge_tol1 == 0.0 && max_edge_tol2 == 0.0 {
                    continue;
                }
                if necessary > max(max_edge_tol1, tole1) || necessary > max(max_edge_tol2, tole2) {
                    max_edge_tol1 = 0.0;
                    max_edge_tol2 = 0.0;
                }
            }
            let mut fin_tol = precision::REAL_LAST;
            let mut rank = 0;
            for (j, p) in vertex_points.iter().enumerate() {
                let newtol = 1.0001 * (pint.distance(p) + rad);
                if newtol < fin_tol {
                    rank = j;
                    fin_tol = newtol;
                }
            }
            if fin_tol <= self.root.max_tolerance() {
                self.statuses.last_fix |= enc(Status::Done1);
                if new_tolers[rank] < fin_tol {
                    if max(max_edge_tol1, max_edge_tol2) < fin_tol && (max_edge_tol1 > 0. || max_edge_tol2 > 0.) {
                        new_tol_edge1 = max(new_tol_edge1, max_edge_tol1);
                        new_tol_edge2 = max(new_tol_edge2, max_edge_tol2);
                    } else {
                        new_tolers[rank] = fin_tol;
                    }
                }
            } else {
                self.statuses.last_fix |= enc(Status::Fail2);
            }
        }
        let b = Builder;
        for (edge, tol, from) in [(&edge1, new_tol_edge1, 0), (&edge2, new_tol_edge2, 2)] {
            if tol > 0. {
                for i in from..from + 2 {
                    if tol > max(vertex_tolers[i], new_tolers[i]) {
                        new_tolers[i] = tol;
                    }
                }
                b.update_edge_tol(edge, tol)?;
            }
        }
        for (v, &t) in vertices.iter().zip(&new_tolers) {
            if t > 0. {
                b.update_vertex_tol(v, t)?;
            }
        }
        self.warn_crossing();
        Ok(true)
    }

    /// FixLacking(num): a gap between two pcurves is closed by bending them, by a new edge, or by the tolerance.
    pub fn fix_lacking_edge(&mut self, num: i32, force: bool) -> Result<bool> {
        self.statuses.last_fix = OK;
        let (true, Some(surf)) = (self.is_ready(), self.surface()) else { return Ok(false) };
        let prec = self.root.precision();
        let max_tol = self.root.max_tolerance();
        let (_, p2d1, p2d2) = self.analyzer.check_lacking_edge(num, if force { prec } else { 0. })?;
        if self.analyzer.last_check_status(Status::Fail) {
            self.statuses.last_fix |= enc(Status::Fail1);
        }
        if !self.analyzer.last_check_status(Status::Done) {
            return Ok(false);
        }
        let nb = self.nb_edges();
        let n2 = if num > 0 { num } else { nb };
        let n1 = if n2 > 1 { n2 - 1 } else { nb };
        let (e1, e2) = (self.analyzer.edge(n1), self.analyzer.edge(n2));
        let sae = ShapeAnalysisEdge::new();
        let (v1, v2) = (sae.last_vertex(&e1), sae.first_vertex(&e2));
        let tol = max(tol_of(&v1)?, tol_of(&v2)?);
        let dist2d = self.analyzer.max_distance_2d();
        let mut inctol = self.analyzer.max_distance_3d();
        let face = self.face();
        let new_bent = || Bent { curve: None, first: 0., last: 0., tol: 0. };
        let (mut bend1, mut bend2) = (new_bent(), new_bent());
        if self.modes.modify_geometry && !bt::is_closed_on_face(&e1, &face) && !bt::is_closed_on_face(&e2, &face) {
            let mid = Pnt2d::new(0.5 * (p2d1.x() + p2d2.x()), 0.5 * (p2d1.y() + p2d2.y()));
            let fwd1 = e1.orientation() == Orientation::Forward;
            let mut ok1 = try_bending_pcurve(&e1, &face, &mid, fwd1, &mut bend1);
            let mut ok2 = try_bending_pcurve(&e2, &face, &mid, e2.orientation() == Orientation::Reversed, &mut bend2);
            if ok1 && !ok2 {
                bend2.tol = bt::tolerance_edge(&e2);
                ok1 = try_bending_pcurve(&e1, &face, &p2d2, fwd1, &mut bend1);
            } else if !ok1 && ok2 {
                bend1.tol = bt::tolerance_edge(&e1);
                ok2 = try_bending_pcurve(&e2, &face, &p2d1, e2.orientation() == Orientation::Forward, &mut bend2);
            }
            if !ok1 && !ok2 {
                bend1.curve = None;
            }
        }
        let can_bend = bend1.curve.is_some() && bend2.curve.is_some();
        let (tole1, tole2) = (bt::tolerance_edge(&e1), bt::tolerance_edge(&e2));
        let (mut do_increase, mut do_add_long, mut do_add_closed, mut do_add_degen, mut do_bend) = (false, false, false, false, false);
        let (mut p3d1, mut p3d2) = (Pnt::new(0., 0., 0.), Pnt::new(0., 0., 0.));
        let (mut tol1, mut tol2) = (CONFUSION, CONFUSION);
        let topo = self.modes.modify_topology;
        if can_bend && ((bend1.tol < tole1 && bend2.tol < tole2) || (inctol < prec && bend1.tol < inctol && bend2.tol < inctol)) {
            do_bend = true;
        } else if inctol < prec {
            do_increase = true;
        } else if !bt::degenerated(&e2) && !bt::degenerated(&e1) {
            if topo {
                let ((Some(c1), _, b1), (Some(c2), a2, _)) = (sae.curve3d(&e1, true), sae.curve3d(&e2, true)) else {
                    self.statuses.last_fix |= enc(Status::Fail1);
                    return Ok(false);
                };
                p3d1 = c1.value(b1)?;
                p3d2 = c2.value(a2)?;
                let s = surf.borrow();
                tol1 = max(tole1, p3d1.distance(&s.value_pnt2d(p2d1)?));
                tol2 = max(tole2, p3d2.distance(&s.value_pnt2d(p2d2)?));
                let tol0 = tol1 + tol2;
                let dist3d2 = p3d1.square_distance(&p3d2);
                do_add_long = !self.analyzer.last_check_status(Status::Done2) && dist3d2 > 1.25 * tol0 * tol0 && (force || dist3d2 > prec * prec || inctol > max_tol);
            }
            if !do_add_long && inctol < max_tol && !surf.borrow().is_degenerated_segment(p2d1, p2d2, 2. * tol, 10.)? {
                if can_bend && bend1.tol < inctol && bend2.tol < inctol {
                    do_bend = true;
                } else {
                    do_increase = true;
                }
            } else if !do_add_long {
                let (a, b) = (point_of(&v1)?, point_of(&v2)?);
                let pv = Pnt::from_xyz(a.xyz().added(b.xyz()).multiplied(0.5));
                let pm = surf.borrow().value(0.5 * (p2d1.x() + p2d2.x()), 0.5 * (p2d1.y() + p2d2.y()))?;
                let dist = pv.distance(&pm);
                if dist <= tol {
                    do_add_degen = true;
                } else if topo {
                    do_add_closed = true;
                } else if dist <= max_tol {
                    do_add_degen = true;
                    do_increase = true;
                    inctol = dist;
                }
            }
        }
        let b = Builder;
        if do_add_long || do_add_degen || do_add_closed {
            let (new_v1, new_v2) = if do_add_long {
                let n1 = b.make_vertex(&p3d1, CONFUSION).oriented(Orientation::Reversed);
                let n2 = b.make_vertex(&p3d2, CONFUSION);
                b.update_vertex_tol(&n1, 1.001 * tol1)?;
                b.update_vertex_tol(&n2, 1.001 * tol2)?;
                (n1, n2)
            } else {
                (v1.clone(), v2.clone())
            };
            let edge = b.make_edge_empty();
            if do_add_degen {
                b.degenerated(&edge, true)?;
            }
            let line = Line2d::from_pnt_dir(p2d1, Dir2d::from_vec(&Vec2d::from_points(&p2d1, &p2d2))?);
            b.update_edge_pcurve_face(&edge, Some(Arc::new(Curve2d::Line(line))), &face, CONFUSION)?;
            b.range_face(&edge, &face, 0., dist2d)?;
            b.add(&edge, &new_v1.oriented(Orientation::Forward))?;
            b.add(&edge, &new_v2.oriented(Orientation::Reversed))?;
            let sbe = ShapeBuildEdge;
            if !do_add_degen && !sbe.build_curve3d(&edge) {
                self.statuses.last_fix |= enc(Status::Fail3);
                return Ok(false);
            }
            if do_add_long {
                let ctx = self.context();
                let null = Shape::default();
                let edge1 = sbe.copy_replace_vertices(&e1, if n1 == n2 { new_v2.as_shape() } else { &null }, &new_v1);
                self.wire_data().set(&edge1, n1);
                if let Some(c) = &ctx {
                    c.replace(&e1, &edge1);
                    c.replace(&v1, &new_v1.oriented(v1.orientation()));
                    if !v1.is_same(&v2) {
                        c.replace(&v2, &new_v2.oriented(v2.orientation()));
                    }
                }
                if n1 != n2 {
                    let edge2 = sbe.copy_replace_vertices(&e2, &new_v2, &null);
                    self.wire_data().set(&edge2, n2);
                    if let Some(c) = &ctx {
                        c.replace(&e2, &edge2);
                    }
                }
                if ctx.is_some() {
                    self.update_wire();
                }
            }
            if do_add_degen {
                self.statuses.last_fix |= enc(Status::Done3);
            } else if !do_add_long {
                self.statuses.last_fix |= enc(Status::Done4);
            }
            self.wire_data().add_edge(&edge, n2);
            self.statuses.last_fix |= enc(Status::Done2);
        } else if inctol > tol && inctol < max_tol {
            if can_bend && bend1.tol < inctol && bend2.tol < inctol {
                do_bend = true;
            } else {
                do_increase = true;
            }
        }
        if do_bend {
            for (e, bent) in [(&e1, &bend1), (&e2, &bend2)] {
                b.update_edge_pcurve_face(e, bent.curve.clone(), &face, bent.tol)?;
                b.range_face(e, &face, bent.first, bent.last)?;
            }
            for (e, bent) in [(&e1, &bend1), (&e2, &bend2)] {
                b.update_vertex_tol(&sae.first_vertex(e), bent.tol)?;
                b.update_vertex_tol(&sae.last_vertex(e), bent.tol)?;
            }
            self.fix_self_intersecting_edge(n1)?;
            self.fix_self_intersecting_edge(n2)?;
            self.fix_intersecting_edges_adj(n2)?;
            self.statuses.last_fix |= enc(Status::Done5);
        }
        if do_increase {
            b.update_vertex_tol(&v1, 1.001 * inctol)?;
            b.update_vertex_tol(&v2, 1.001 * inctol)?;
            self.statuses.last_fix |= enc(Status::Done1);
        }
        if self.last_fix_status(Status::Done) {
            return Ok(true);
        }
        self.statuses.last_fix |= enc(Status::Fail2);
        Ok(false)
    }

    /// FixNotchedEdges: an edge that runs back beside the one before it is taken out with that part of the other.
    pub fn fix_notched_edges(&mut self) -> Result<bool> {
        self.statuses.last_fix = OK;
        if !self.is_ready() {
            return Ok(false);
        }
        let face = self.face();
        if self.root.context().is_some() {
            self.update_wire();
        }
        let mut last = OK;
        let mut i = 1;
        while i <= self.nb_edges() && self.nb_edges() > 2 {
            occt_parallel::tick();
            let Some((to_remove, param)) = self.analyzer.check_notched_edges(i, self.root.min_tolerance())? else {
                i += 1;
                continue;
            };
            let nb = self.nb_edges();
            let n2 = if i > 0 { i } else { nb };
            let n1 = if n2 > 1 { n2 - 1 } else { nb };
            let is_remove_first = n1 == to_remove;
            let to_split = if n2 == to_remove { n1 } else { n2 };
            let split_e = self.analyzer.edge(to_split);
            let sae = ShapeAnalysisEdge::new();
            let (c2d, a, b) = sae.pcurve_face(&split_e, &face, true);
            let (near, far) = if is_remove_first { (b, a) } else { (a, b) };
            if (param - near).abs() <= P_CONFUSION || (sae.is_closed3d(&split_e) && (param - far).abs() <= P_CONFUSION) {
                self.fix_dummy_seam(n1)?;
                i -= 1;
            } else {
                if (far - param).abs() < P_CONFUSION {
                    i += 1;
                    continue;
                }
                let (Some(c2d), Some(surf)) = (c2d, self.surface()) else {
                    i += 1;
                    continue;
                };
                let b_ = Builder;
                let mut transfer = TransferParametersProj::new();
                transfer.set_max_tolerance(self.root.max_tolerance());
                transfer.init(&split_e, &face)?;
                let (first, last_par) = if a < b { (a, b) } else { (b, a) };
                let vnew = b_.make_vertex(&surf.borrow().value_pnt2d(c2d.value(param)?)?, CONFUSION);
                let we = split_e.oriented(Orientation::Forward);
                let sbe = ShapeBuildEdge;
                let part = |n: Edge, from: f64, to: f64| -> Result<Edge> {
                    sbe.copy_pcurves(&n, &we);
                    transfer.transfer_range(&n, from, to, true)?;
                    b_.same_range(&n, false)?;
                    b_.same_parameter(&n, false)?;
                    Ok(n)
                };
                let new_e1 = part(sbe.copy_replace_vertices(&we, &sae.first_vertex(&we), &vnew.oriented(Orientation::Reversed)), first, param)?;
                let new_e2 = part(sbe.copy_replace_vertices(&we, &vnew.oriented(Orientation::Forward), &sae.last_vertex(&we)), param, last_par)?;
                if let Some(c) = self.context() {
                    let wire = b_.make_wire();
                    b_.add(&wire, &new_e1)?;
                    b_.add(&wire, &new_e2)?;
                    c.replace(&we, &wire);
                }
                let orient = split_e.orientation();
                let (mut new_e1, mut new_e2) = (new_e1.oriented(orient), new_e2.oriented(orient));
                if orient == Orientation::Reversed {
                    std::mem::swap(&mut new_e1, &mut new_e2);
                }
                let is_remove_last = n1 == nb && n2 == 1;
                self.wire_data().set(&new_e1, to_split);
                self.wire_data().add_edge(&new_e2, if to_split == nb { 0 } else { to_split + 1 });
                self.fix_dummy_seam(if is_remove_last { self.nb_edges() } else { to_remove })?;
                last |= enc(Status::Done2);
            }
            i -= 1;
            if self.root.context().is_some() {
                self.update_wire();
            }
            last |= enc(Status::Done1);
            // OCCT counts on after the two steps back, and looks at the last edge again where that is before the first.
            i += 1;
        }
        self.statuses.last_fix = last;
        self.statuses.notches = last;
        Ok(self.last_fix_status(Status::Done))
    }

    /// FixDummySeam: edge `num` and the next, which runs back over it, become one edge that leaves the wire.
    fn fix_dummy_seam(&mut self, num: i32) -> Result<()> {
        let sae = ShapeAnalysisEdge::new();
        let sbe = ShapeBuildEdge;
        let nb = self.nb_edges();
        let num1 = if num == nb { 1 } else { num + 1 };
        let (e1, e2) = (self.analyzer.edge(num), self.analyzer.edge(num1));
        let (v1, v2) = (sae.first_vertex(&e1), sae.last_vertex(&e2));
        let vm = ShapeBuildVertex.combine_vertex(&v1, &v2, 1.0001)?;
        let mut vs = sae.first_vertex(&e2);
        if vs.is_same(&v1) || vs.is_same(&v2) {
            vs = vm.clone();
        }
        let new_edge = sbe.copy_replace_vertices(&e2, &vs, &vm);
        copy_reverse_pcurves(&new_edge, &e1, e1.orientation() == e2.orientation());
        Builder.same_range(&new_edge, false)?;
        Builder.same_parameter(&new_edge, false)?;
        let ctx = self.context();
        if let Some(c) = &ctx {
            c.replace(&e2, &new_edge);
            c.replace(&e1, &new_edge.reversed());
            c.replace(&v1, &vm.oriented(v1.orientation()));
            c.replace(&v2, &vm.oriented(v2.orientation()));
        }
        let next = if num1 == nb { 1 } else { num1 + 1 };
        let prev = if num > 1 { num - 1 } else { nb };
        let (prev_e, next_e) = (self.analyzer.edge(prev), self.analyzer.edge(next));
        let null = Shape::default();
        for (old, at, new) in [(&prev_e, prev, sbe.copy_replace_vertices(&prev_e, &null, &vm)), (&next_e, next, sbe.copy_replace_vertices(&next_e, &vm, &null))] {
            self.wire_data().set(&new, at);
            if let Some(c) = &ctx {
                c.replace(old, &new);
            }
        }
        let (n1, n2) = if num < num1 { (num, num1) } else { (num1, num) };
        self.wire_data().remove(n2);
        self.wire_data().remove(n1);
        Ok(())
    }

    /// UpdateWire: each edge is replaced by what the context makes of it.
    pub fn update_wire(&mut self) {
        let Some(c) = self.context() else { return };
        let sbwd = self.wire_data();
        let mut i = 1;
        while i <= sbwd.nb_edges() {
            occt_parallel::tick();
            let e = sbwd.edge(i);
            let s = c.apply(&e);
            if !s.is_equal(&e) {
                for x in Explorer::find(&s, ShapeEnum::Edge) {
                    sbwd.add_edge(&as_e(&x), i);
                    i += 1;
                }
                sbwd.remove(i);
                i -= 1;
            }
            i += 1;
        }
    }

    /// FixTails: narrow tails, where two neighbours run beside each other, are cut off.
    pub fn fix_tails(&mut self) -> Result<bool> {
        if self.max_tail_width < 0. || !self.is_ready() {
            return Ok(false);
        }
        self.statuses.last_fix = OK;
        let ctx = self.context();
        if ctx.is_some() {
            self.update_wire();
        }
        let b = Builder;
        let mut count = self.nb_edges();
        let mut ens = [count, 1];
        let mut check_angle = true;
        while count >= 2 && ens[1] <= count {
            occt_parallel::tick();
            // The last edge may be gone: then the one before it is the last. An edge that stands twice was taken out twice.
            let nb = self.nb_edges();
            if ens[1] > nb {
                break;
            }
            (count, ens[0]) = (count.min(nb), ens[0].min(nb));
            let es = [self.analyzer.edge(ens[0]), self.analyzer.edge(ens[1])];
            let sine = if check_angle { self.max_tail_angle_sine } else { -1. };
            let step = |ens: &mut [i32; 2], check_angle: &mut bool| {
                ens[0] = ens[1];
                ens[1] += 1;
                *check_angle = true;
            };
            let Some((e11, e12, e21, e22)) = self.analyzer.check_tail(&es[0], &es[1], sine, self.max_tail_width, self.root.max_tolerance())? else {
                step(&mut ens, &mut check_angle);
                continue;
            };
            let parts = [[e11, e12], [e21, e22]];
            let split_counts = [i32::from(!parts[0][1].is_null()), i32::from(!parts[1][1].is_null())];
            let remove_count = i32::from(!parts[0][0].is_null()) + i32::from(!parts[1][0].is_null());
            if count + split_counts[0] + split_counts[1] < 1 + remove_count {
                step(&mut ens, &mut check_angle);
                continue;
            }
            for i in 0..2 {
                if split_counts[i] == 0 {
                    continue;
                }
                if let Some(c) = &ctx {
                    let w = b.make_wire();
                    b.add(&w, &parts[i][0])?;
                    b.add(&w, &parts[i][1])?;
                    c.replace(&es[i].oriented(Orientation::Forward), &w);
                }
                let orient = es[i].orientation();
                let first = usize::from(orient == Orientation::Reversed);
                let add = if i == 0 || ens[1] < ens[0] { 0 } else { split_counts[0] };
                self.wire_data().set(&parts[i][first].oriented(orient), ens[i] + add);
                self.wire_data().add_edge(&parts[i][1 - first].oriented(orient), ens[i] + 1 + add);
            }
            let back = |ens: &mut [i32; 2], count: i32| {
                if ens[1] >= 3 {
                    ens[0] -= 1;
                    ens[1] -= 1;
                } else {
                    *ens = [count, 1];
                }
            };
            if remove_count == 2 {
                check_angle = true;
                self.fix_dummy_seam(ens[0] + split_counts[0] + if ens[0] < ens[1] { 0 } else { split_counts[1] })?;
                if ctx.is_some() {
                    self.update_wire();
                }
                self.statuses.last_fix |= enc(Status::Done);
                if split_counts[0] + split_counts[1] == 2 {
                    ens[0] = ens[1];
                    ens[1] += 1;
                    continue;
                }
                if split_counts[0] == split_counts[1] {
                    count -= 2;
                    back(&mut ens, count);
                    check_angle = false;
                } else {
                    count -= 1;
                    if split_counts[0] != 0 {
                        ens[0] = if ens[0] <= count { ens[0] } else { count };
                    } else {
                        back(&mut ens, count);
                    }
                }
            } else {
                check_angle = false;
                count -= 1;
                let ri = usize::from(parts[0][0].is_null());
                if split_counts[ri] != 0 {
                    if ri == 0 {
                        back(&mut ens, count);
                    } else {
                        ens[0] = if ens[1] > 1 { ens[0] } else { count };
                    }
                }
                self.wire_data().remove(ens[ri] + if ri != 0 || split_counts[0] == 0 { 0 } else { 1 });
                if let Some(c) = &ctx {
                    c.remove(&es[ri].oriented(Orientation::Forward));
                    self.update_wire();
                }
                self.statuses.last_fix |= enc(Status::Done);
            }
        }
        self.statuses.notches = self.statuses.last_fix;
        Ok(self.last_fix_status(Status::Done))
    }
}
