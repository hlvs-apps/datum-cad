// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeUpgrade_UnifySameDomain: joins edges that go on from each other.

use std::f64::consts::PI;
use std::sync::Arc;

use occt_brepadaptor::{BRepAdaptorCurve, BRepAdaptorSurface};
use occt_brepbuilder::MakeEdge;
use occt_brepbuilder2::brep_lib;
use occt_bspl::bsplclib;
use occt_convert::concat::{c0_bspline_to_c1, concat_c1};
use occt_convert::geom2d_convert::CompCurveToBSplineCurve2d;
use occt_convert::geom_convert::CompCurveToBSplineCurve;
use occt_convert::ParameterisationType::TgtThetaOver2;
use occt_geom::geom2d::{Circle2d, Line2d, TrimmedCurve2d};
use occt_geom::{Circle, CurveType, Geom2dAdaptorCurve, Line, SurfaceType, TrimmedCurve};
use occt_gce::gce::MakeCirc;
use occt_gp::{elclib, Ax2, Dir, Dir2d};
use occt_shapeanalysis::prelude::*;
use occt_shapeanalysis::shape_analysis::ShapeAnalysisEdge;
use occt_shapeanalysis::shape_construct::{curve_to_bspline, curve_to_bspline_2d, ProjectCurveOnSurface};

use super::tools::*;
use super::UnifySameDomain;
use crate::{Error, Result};

/// SubSequenceOfEdges: edges that can become one, and that one.
#[derive(Default)]
struct SubSequence {
    edges: Vec<Shape>,
    union: Option<Edge>,
}

/// The ends of two edges on a face that both lie on.
struct ClosestPoints {
    face: Face,
    sq_dist: f64,
    or1: Orientation,
    ind1: usize,
    ind2: usize,
    points1: [Pnt2d; 2],
    points2: [Pnt2d; 2],
}

/// FindCommonFace and FindClosestPoints
fn find_closest_points(e1: &Edge, e2: &Edge, vf_map: &Lists) -> Result<Option<ClosestPoints>> {
    let v = top_exp::common_vertex(e1, e2).ok_or(Error::InvalidInput("ShapeUpgrade_UnifySameDomain: edges without a common vertex"))?;
    for f in find(vf_map, &v)? {
        let face = as_f(&f.oriented(Orientation::Forward));
        let (mut or1, mut or2) = (None, None);
        for e in Explorer::find(&face, ShapeEnum::Edge) {
            if e.is_same(e1) {
                or1 = Some(e.orientation());
            }
            if e.is_same(e2) {
                or2 = Some(e.orientation());
            }
            if or2.is_none() {
                continue;
            }
            let Some(or1) = or1 else { continue };
            let ((Some(c1), a1, b1), (Some(c2), a2, b2)) = (pcurve(e1, &face), pcurve(e2, &face)) else { return Ok(None) };
            let points1 = [c1.value(a1)?, c1.value(b1)?];
            let points2 = [c2.value(a2)?, c2.value(b2)?];
            let (mut sq_dist, mut ind1, mut ind2) = (precision::REAL_LAST, 0, 0);
            for (i, p) in points1.iter().enumerate() {
                for (j, q) in points2.iter().enumerate() {
                    let d = p.square_distance(q);
                    if d < sq_dist {
                        (sq_dist, ind1, ind2) = (d, i, j);
                    }
                }
            }
            return Ok(Some(ClosestPoints { face, sq_dist, or1, ind1, ind2, points1, points2 }));
        }
    }
    Ok(None)
}

/// GetLineEdgePoints: where a straight edge begins, and its direction.
fn line_edge_points(e: &Edge) -> Result<Option<(Pnt, Vec3)>> {
    let (Some(c), a, b) = curve3d(e) else { return Ok(None) };
    let c = match &*c {
        Curve::Trimmed(t) => t.basis_curve().clone(),
        _ => c,
    };
    if !matches!(&*c, Curve::Line(_)) {
        return Ok(None);
    }
    let (a, b) = if e.orientation() == Orientation::Reversed { (b, a) } else { (a, b) };
    let first = c.value(a)?;
    let dir = unit_or_nan(&Vec3::from_points(&first, &c.value(b)?));
    Ok(Some((first, dir)))
}

/// IsMergingPossible: does the second edge go on where the first one ends, in the same direction?
fn is_merging_possible(
    edge1: &Edge,
    edge2: &Edge,
    ang_tol: f64,
    lin_tol: f64,
    avoid: &MapOfShape,
    line: Option<&(Pnt, Vec3)>,
    vf_map: &Lists,
) -> Result<bool> {
    match (bt::degenerated(edge1), bt::degenerated(edge2)) {
        (true, true) => return Ok(find_closest_points(edge1, edge2, vf_map)?.is_some_and(|c| c.sq_dist <= precision::square_confusion())),
        (false, false) => {}
        _ => return Ok(false),
    }
    let cv = top_exp::last_vertex(edge1, true);
    if cv.is_null() || avoid.contains(&cv) {
        return Ok(false);
    }
    let (ade1, ade2) = (BRepAdaptorCurve::new(edge1)?, BRepAdaptorCurve::new(edge2)?);
    let (t1, t2) = (ade1.get_type(), ade2.get_type());
    if t1 == CurveType::Circle && t2 == CurveType::Circle && ade1.circle()?.location().distance(ade2.circle()?.location()) > CONFUSION {
        return Ok(false);
    }
    let is_spline = |t| matches!(t, CurveType::BezierCurve | CurveType::BSplineCurve);
    if !(is_linear(&ade1)?.is_some() && is_linear(&ade2)?.is_some()) && !(is_spline(t1) && is_spline(t2)) && t1 != t2 {
        return Ok(false);
    }
    let diff1 = if is_forward(edge1) { ade1.d1(ade1.last_parameter())?.d1 } else { ade1.d1(ade1.first_parameter())?.d1.reversed() };
    let diff2 = if is_forward(edge2) { ade2.d1(ade2.first_parameter())?.d1 } else { ade2.d1(ade2.last_parameter())?.d1.reversed() };
    if turns_more(&diff1, &diff2, ang_tol) {
        return Ok(false);
    }
    if let (Some((first, dir)), CurveType::Line) = (line, t2) {
        // Small angles must not add up along a chain.
        let last = if is_forward(edge2) { ade2.last_parameter() } else { ade2.first_parameter() };
        let cur = Vec3::from_points(first, &ade2.d0(last)?);
        if dir.cross_square_magnitude(&cur) > lin_tol * lin_tol || turns_more(&dir, &cur, ang_tol) || turns_more(&diff2, &cur, ang_tol) {
            return Ok(false);
        }
    }
    Ok(true)
}

/// generateSubSeq: cuts a chain where edges cannot be joined.
fn generate_sub_seq(chain: &[Shape], is_closed: bool, ang_tol: f64, lin_tol: f64, avoid: &MapOfShape, vf_map: &Lists) -> Result<Vec<SubSequence>> {
    let mut seqs = vec![SubSequence { edges: vec![chain[0].clone()], union: None }];
    let mut line = line_edge_points(&as_e(&chain[0]))?;
    for w in chain.windows(2) {
        let (e1, e2) = (as_e(&w[0]), as_e(&w[1]));
        if is_merging_possible(&e1, &e2, ang_tol, lin_tol, avoid, line.as_ref(), vf_map)? {
            if let Some(s) = seqs.last_mut() {
                s.edges.push(w[1].clone());
            }
        } else {
            seqs.push(SubSequence { edges: vec![w[1].clone()], union: None });
            line = line_edge_points(&e2)?;
        }
    }
    if is_closed && seqs.len() > 1 {
        let (e1, e2) = (as_e(&chain[chain.len() - 1]), as_e(&chain[0]));
        if is_merging_possible(&e1, &e2, ang_tol, lin_tol, avoid, None, vf_map)? {
            let first = seqs.remove(0);
            if let Some(s) = seqs.last_mut() {
                s.edges.extend(first.edges);
            }
        }
    }
    Ok(seqs)
}

/// GlueEdgesWith3DCurves: one edge on the joined splines of a chain.
fn glue_edges_with_3d_curves(chain: &[Shape], first: &Vertex, last: &Vertex) -> Result<Edge> {
    let mut prev_edge = as_e(&chain[0]);
    let mut prev_vertex = first.clone();
    let mut max_tol = 0.;
    let mut splines = Vec::with_capacity(chain.len());
    let mut tolerances = vec![0.; chain.len()];
    for (i, x) in chain.iter().enumerate() {
        let e = as_e(x);
        let (v1, v2) = top_exp::vertices(&e, false);
        let to_reverse = !v1.is_same(&prev_vertex);
        max_tol = max(max(max_tol, tol_of(&v1)?), tol_of(&v2)?);
        if i > 0 {
            let v = top_exp::common_vertex(&prev_edge, &e).ok_or(Error::InvalidInput("ShapeUpgrade_UnifySameDomain: edges without a common vertex"))?;
            tolerances[i - 1] = tol_of(&v)?;
        }
        let (Some(c), a, b) = curve3d(&e) else { return Err(Error::InvalidInput("ShapeUpgrade_UnifySameDomain: an edge has no curve")) };
        let c = Curve::Trimmed(TrimmedCurve::new(c, a, b, true, true)?);
        let mut c = c0_bspline_to_c1(&curve_to_bspline(&Arc::new(c), TgtThetaOver2)?, CONFUSION)?;
        if to_reverse {
            c.reverse();
        }
        splines.push(c);
        prev_vertex = if to_reverse { v1 } else { v2 };
        prev_edge = e;
    }
    let mut closed = false;
    let (mut joined, _) = concat_c1(&splines, &tolerances, &mut closed, CONFUSION, precision::angular())?;
    if joined.len() > 1 {
        let mut c = CompCurveToBSplineCurve::with_curve(&Curve::BSpline(joined[0].clone()), TgtThetaOver2)?;
        for x in &joined[1..] {
            c.add(&Curve::BSpline(x.clone()), max_tol, true, true, 0)?;
        }
        joined[0] = c.bspline_curve().cloned().ok_or(Error::Construction("GeomConvert_CompCurveToBSplineCurve"))?;
    }
    let c: HCurve = Arc::new(Curve::BSpline(joined.swap_remove(0)));
    let e = MakeEdge::curve_vertices_params(&c, first, last, c.first_parameter(), c.last_parameter())?.edge()?.clone();
    Builder.same_range(&e, false)?;
    Builder.same_parameter(&e, false)?;
    brep_lib::same_parameter_edge(&e, max_tol)?;
    Ok(e)
}

/// A piece of a joined pcurve.
struct Piece {
    curve: HCurve2d,
    first: f64,
    last: f64,
    forward: bool,
}

fn without_trim(c: &HCurve2d) -> HCurve2d {
    match &**c {
        Curve2d::Trimmed(t) => t.basis_curve().clone(),
        _ => c.clone(),
    }
}

/// A pcurve as a spline over another range.
fn over_range(c: &HCurve2d, a: f64, b: f64, first: f64, last: f64) -> Result<HCurve2d> {
    let c = Curve2d::Trimmed(TrimmedCurve2d::new(c.clone(), a, b, true, true)?);
    let mut s = curve_to_bspline_2d(&Arc::new(c), TgtThetaOver2)?;
    let mut knots = s.knots().to_vec();
    bsplclib::reparametrize(first, last, &mut knots);
    s.set_knots(&knots)?;
    Ok(Arc::new(Curve2d::BSpline(s)))
}

impl UnifySameDomain {
    /// The faces at an edge of a chain that need a pcurve of the new edge, one for each surface.
    fn faces_for_pcurves(&self, edge: &Shape) -> Result<Vec<Face>> {
        let mut seq: Vec<Face> = Vec::new();
        for f in find(&self.ef_map, edge)? {
            if self.face_plane_map.contains(f) {
                continue;
            }
            let f = self.face_new_face.seek(f).unwrap_or(f);
            let f = as_f(&f.oriented(Orientation::Forward));
            if BRepAdaptorSurface::new(&f, false)?.get_type() == SurfaceType::Plane {
                continue;
            }
            let (s, l) = bt::surface(&f);
            let same = |g: &Face| {
                let (t, m) = bt::surface(g);
                l == m && matches!((&s, &t), (Some(a), Some(b)) if Arc::ptr_eq(a, b))
            };
            if !seq.iter().any(same) {
                seq.push(f);
            }
        }
        Ok(seq)
    }

    /// UnionPCurves: gives the new edge the joined pcurves of the chain.
    fn union_pcurves(&self, chain: &[Shape], edge: &Edge) -> Result<()> {
        let (c3d, first3d, last3d) = curve3d(edge);
        let tol_edge = bt::tolerance_edge(edge);
        let mut max_tol = tol_edge;
        let mut faces = self.faces_for_pcurves(&chain[0])?;
        let mut results: Vec<(HCurve2d, f64, f64)> = Vec::new();
        // The tolerances at the junctions of all faces so far, as in the C++.
        let mut tol_vertices: Vec<f64> = Vec::new();
        let mut prev_edge: Option<Edge> = None;
        let mut is_seam = false;
        let mut j = 0;
        while j < faces.len() {
            occt_parallel::tick();
            let face = faces[j].clone();
            let mut pieces: Vec<Piece> = Vec::new();
            let mut current_type = CurveType::OtherCurve;
            for x in chain {
                let mut e = as_e(x);
                let forward = e.orientation() != Orientation::Reversed;
                if is_seam && j == 1 {
                    e.reverse();
                }
                let (Some(mut c), mut a, mut b) = pcurve(&e, &face) else { continue };
                if faces.len() == 1 {
                    let (c2, a2, b2) = pcurve(&as_e(&e.reversed()), &face);
                    (a, b) = (a2, b2);
                    if !c2.is_some_and(|c2| Arc::ptr_eq(&c, &c2)) {
                        // The edges lie on a seam, so there are two pcurves.
                        is_seam = true;
                        faces.push(face.clone());
                    }
                }
                let mut adaptor = Geom2dAdaptorCurve::new(&c)?;
                let mut ty = adaptor.get_type();
                if matches!(ty, CurveType::BSplineCurve | CurveType::BezierCurve) {
                    if let Some(l) = try_make_line(&c, a, b)? {
                        c = Arc::new(Curve2d::Line(l));
                        adaptor = Geom2dAdaptorCurve::new(&c)?;
                        ty = CurveType::Line;
                    }
                }
                // Does it go on along the curve before?
                let mut same: Option<(f64, f64)> = None;
                if let (Some(p), true) = (pieces.last(), ty == current_type) {
                    let prev = Geom2dAdaptorCurve::new(&p.curve)?;
                    match ty {
                        CurveType::Line => {
                            let lin = prev.line()?;
                            let (p1, p2) = (c.value(a)?, c.value(b)?);
                            if lin.contains(&p1, CONFUSION) && lin.contains(&p2, CONFUSION) {
                                same = Some((elclib::parameter_lin2d(&lin, &p1), elclib::parameter_lin2d(&lin, &p2)));
                            }
                        }
                        CurveType::Circle => {
                            let (circ, prev) = (adaptor.circle()?, prev.circle()?);
                            if circ.location().distance(prev.location()) <= CONFUSION && (circ.radius() - prev.radius()).abs() <= CONFUSION {
                                let (p1, p2) = (adaptor.value(a)?, adaptor.value(b)?);
                                same = Some((elclib::parameter_circ2d(&prev, &p1), elclib::parameter_circ2d(&prev, &p2)));
                            }
                        }
                        _ => {}
                    }
                }
                match (same, pieces.last_mut()) {
                    (Some((f, l)), Some(p)) => {
                        let (f, l) = if f > l { (l, f) } else { (f, l) };
                        if p.forward {
                            p.last = l;
                        } else {
                            p.first = f;
                        }
                    }
                    (_, before) => {
                        if before.is_some() {
                            let v = prev_edge.as_ref().and_then(|p| top_exp::common_vertex(p, &e));
                            let v = v.ok_or(Error::InvalidInput("ShapeUpgrade_UnifySameDomain: edges without a common vertex"))?;
                            tol_vertices.push(tol_of(&v)?);
                        }
                        pieces.push(Piece { curve: without_trim(&c), first: a, last: b, forward });
                        current_type = ty;
                    }
                }
                prev_edge = Some(e);
            }
            results.push(join_pieces(&pieces, &tol_vertices, &mut max_tol)?);
            j += 1;
        }

        // Pcurves of another length than the curve are made anew.
        let range3d = last3d - first3d;
        if results.iter().any(|r| (range3d - (r.2 - r.1)).abs() > max_tol) {
            for (r, face) in results.iter_mut().zip(&faces) {
                let surf = surface_of(face).ok_or(Error::InvalidInput("ShapeUpgrade_UnifySameDomain: a face without surface"))?;
                let c3d = c3d.as_ref().ok_or(Error::InvalidInput("ShapeUpgrade_UnifySameDomain: an edge has no curve"))?;
                let mut proj = ProjectCurveOnSurface::new();
                proj.init(&surf, CONFUSION)?;
                let c = match proj.perform(c3d, first3d, last3d, -1., -1.)? {
                    Some(c) => c,
                    None => over_range(&r.0, r.1, r.2, first3d, last3d)?,
                };
                *r = (c, first3d, last3d);
            }
        }
        for r in &mut results {
            if !((first3d - r.1).abs() > max_tol || (last3d - r.2).abs() > max_tol) {
                continue;
            }
            let adaptor = Geom2dAdaptorCurve::new(&r.0)?;
            let c: HCurve2d = match adaptor.get_type() {
                CurveType::Line => {
                    let dir: Dir2d = *adaptor.line()?.direction();
                    let mut p = adaptor.value(r.1)?;
                    let mut offset = Vec2d::from_dir(&dir.reversed());
                    offset.multiply(first3d);
                    p.translate(&offset);
                    Arc::new(Curve2d::Line(Line2d::from_pnt_dir(p, dir)))
                }
                CurveType::Circle => {
                    let circ = adaptor.circle()?;
                    let mut pos = *circ.position();
                    pos.rotate(circ.location(), r.1 - first3d);
                    Arc::new(Curve2d::Circle(Circle2d::from_ax22d(pos, circ.radius())?))
                }
                _ => over_range(&r.0, r.1, r.2, first3d, last3d)?,
            };
            *r = (c, first3d, last3d);
        }

        if let (true, [r1, r2]) = (is_seam, &results[..]) {
            Builder.update_edge_pcurves_face(edge, Some(r1.0.clone()), Some(r2.0.clone()), &faces[0], tol_edge)?;
        } else {
            for (r, f) in results.iter().zip(&faces) {
                Builder.update_edge_pcurve_face(edge, Some(r.0.clone()), f, tol_edge)?;
            }
        }
        Ok(())
    }

    /// In safe mode the vertices of the new edge are copies.
    fn vertices_of_union(&self, v: [Vertex; 2]) -> [Vertex; 2] {
        if !self.safe_input_mode {
            return v;
        }
        v.map(|v| {
            if self.context.is_recorded(&v) {
                as_v(&self.context.apply(&v))
            } else {
                let c = as_v(&v.empty_copied());
                self.context.replace(&v, &c);
                c
            }
        })
    }

    /// The edge of a chain of degenerated edges: a line from the begin of the first to the end of the last.
    fn merge_degenerated(chain: &[Shape], vf_map: &Lists) -> Result<Option<Edge>> {
        let (first, last) = (as_e(&chain[0]), as_e(&chain[chain.len() - 1]));
        let Some(c) = find_closest_points(&first, &last, vf_map)? else { return Ok(None) };
        let ind1 = 1 - c.ind1;
        let (mut start, mut end) = (c.points1[ind1], c.points2[1 - c.ind2]);
        if (c.or1 == Orientation::Forward && ind1 == 1) || (c.or1 == Orientation::Reversed && ind1 == 0) {
            std::mem::swap(&mut start, &mut end);
        }
        // Without a way between the ends the edges stay as they are; OCCT makes one without a pcurve.
        let Ok(dir) = Dir2d::from_vec(&Vec2d::from_points(&start, &end)) else { return Ok(None) };
        let line = Line2d::from_pnt_dir(start, dir);
        let v = top_exp::first_vertex(&first, false);
        let e = Builder.make_edge_empty();
        Builder.update_edge_pcurve_face(&e, Some(Arc::new(Curve2d::Line(line))), &c.face, CONFUSION)?;
        Builder.range(&e, 0., start.distance(&end), false)?;
        Builder.add(&e, &v.oriented(Orientation::Forward))?;
        Builder.add(&e, &v.oriented(Orientation::Reversed))?;
        Builder.degenerated(&e, true)?;
        Ok(Some(e))
    }

    /// The edge of a chain of arcs of one circle.
    fn merge_circles(&self, chain: &[Shape], circle: &Circle) -> Result<Option<Edge>> {
        let b = Builder;
        let sae = ShapeAnalysisEdge::new();
        let fe = as_e(&chain[0]);
        let mut v = [sae.first_vertex(&fe), sae.last_vertex(&as_e(&chain[chain.len() - 1]))];
        let mut is_closed = v[0].is_same(&v[1]);
        if !is_closed {
            let tol = max(tol_of(&v[0])?, tol_of(&v[1])?);
            if point_of(&v[0])?.square_distance(&point_of(&v[1])?) < tol * tol {
                is_closed = true;
                v[1] = as_v(&v[0].reversed());
            }
        }
        let e;
        if is_closed {
            let adef = BRepAdaptorCurve::new(&fe)?;
            let (fp, lp) = if is_forward(&fe) { (adef.first_parameter(), adef.last_parameter()) } else { (adef.last_parameter(), adef.first_parameter()) };
            let mut new_edge;
            if fp.abs() < P_CONFUSION {
                new_edge = b.make_edge(Some(Arc::new(Curve::Circle(circle.clone()))), CONFUSION);
                b.add(&new_edge, &v[0])?;
                b.add(&new_edge, &v[1])?;
                new_edge.set_orientation(fe.orientation());
            } else {
                // A circle that begins where the chain does.
                let (p1, p2, p3) = (adef.d0(fp)?, adef.d0((fp + lp) * 0.5)?, adef.d0(lp)?);
                let Ok(circ) = MakeCirc::pnt_pnt_pnt(&p1, &p2, &p3) else { return Ok(None) };
                new_edge = b.make_edge(Some(Arc::new(Curve::Circle(Circle::from_circ(&circ)))), CONFUSION);
                b.add(&new_edge, &v[0])?;
                b.add(&new_edge, &v[1])?;
            }
            e = new_edge;
        } else {
            let param_first = bt::parameter(&v[0], &fe)?;
            let mut param_last = bt::parameter(&sae.last_vertex(&fe), &fe)?;
            let v = self.vertices_of_union(v);
            let point_first = point_of(&v[0])?;
            // Two directions in the plane that are far enough from a half circle.
            while (param_last - param_first).abs() > 7. * PI / 8. {
                occt_parallel::tick();
                param_last = (param_first + param_last) / 2.;
            }
            let point_last = BRepAdaptorCurve::new(&fe)?.d0(param_last)?;
            let origin = *circle.circ().location();
            let towards = |p: &Pnt| Dir::from_vec(Vec3::from_points(&origin, p));
            let dir1 = towards(&point_first)?;
            let vdir = dir1.crossed(&towards(&point_last)?)?;
            let new_circle: HCurve = Arc::new(Curve::Circle(Circle::new(Ax2::new(origin, vdir, dir1)?, circle.circ().radius())?));
            let mut lpar = dir1.angle_with_ref(&towards(&point_of(&v[1])?)?, &vdir);
            if lpar < 0. {
                lpar += 2. * PI;
            }
            let tc = Curve::Trimmed(TrimmedCurve::new(new_circle, 0., lpar, true, true)?);
            e = b.make_edge(Some(Arc::new(tc)), CONFUSION);
            b.add(&e, &v[0])?;
            b.add(&e, &v[1])?;
            b.update_vertex_on_edge(&v[0], 0., &e, 0.)?;
            b.update_vertex_on_edge(&v[1], lpar, &e, 0.)?;
        }
        self.union_pcurves(chain, &e)?;
        Ok(Some(e))
    }

    /// The edge of a chain of straight edges.
    fn merge_lines(&self, chain: &[Shape]) -> Result<Edge> {
        let b = Builder;
        let sae = ShapeAnalysisEdge::new();
        let v = [sae.first_vertex(&as_e(&chain[0])), sae.last_vertex(&as_e(&chain[chain.len() - 1]))];
        let (p1, p2) = (point_of(&v[0])?, point_of(&v[1])?);
        let v = self.vertices_of_union(v);
        let line = Line::from_pnt_dir(p1, Dir::from_vec(Vec3::from_points(&p1, &p2))?);
        let dist = p1.distance(&p2);
        let tc = Curve::Trimmed(TrimmedCurve::new(Arc::new(Curve::Line(line)), 0., dist, true, true)?);
        let e = b.make_edge(Some(Arc::new(tc)), CONFUSION);
        b.add(&e, &v[0])?;
        b.add(&e, &v[1])?;
        b.update_vertex_on_edge(&v[0], 0., &e, 0.)?;
        b.update_vertex_on_edge(&v[1], dist, &e, 0.)?;
        self.union_pcurves(chain, &e)?;
        Ok(e)
    }

    /// MergeSubSeq: one edge for a chain, when its curves allow it.
    fn merge_sub_seq(&self, chain: &[Shape], vf_map: &Lists) -> Result<Option<Edge>> {
        let basis = |c: HCurve| match &*c {
            Curve::Trimmed(t) => t.basis_curve().clone(),
            _ => c,
        };
        let (mut lines, mut circles) = (true, true);
        for w in chain.windows(2) {
            let (e1, e2) = (as_e(&w[0]), as_e(&w[1]));
            if bt::degenerated(&e1) && bt::degenerated(&e2) {
                return Self::merge_degenerated(chain, vf_map);
            }
            let ((Some(c1), _, _), (Some(c2), _, _)) = (curve3d(&e1), curve3d(&e2)) else { return Ok(None) };
            let (c1, c2) = (basis(c1), basis(c2));
            match (is_linear(&BRepAdaptorCurve::new(&e1)?)?, is_linear(&BRepAdaptorCurve::new(&e2)?)?) {
                (Some(d1), Some(d2)) => lines &= d1.is_parallel(&d2, self.ang_tol),
                _ => lines = false,
            }
            match (&*c1, &*c2) {
                (Curve::Circle(a), Curve::Circle(b)) => circles &= !(a.circ().location().distance(b.circ().location()) > CONFUSION),
                _ => circles = false,
            }
        }
        if lines && circles {
            return Ok(None);
        }
        if lines {
            return self.merge_lines(chain).map(Some);
        }
        if circles {
            let c = curve3d(&as_e(&chain[0])).0.map(basis);
            if let Some(Curve::Circle(c)) = c.as_deref() {
                return self.merge_circles(chain, c);
            }
            return Ok(None);
        }
        if chain.len() > 1 && self.concat_bsplines {
            let sae = ShapeAnalysisEdge::new();
            let is_spline = |x: &Shape| {
                let c = bt::curve(&as_e(x)).0.map(basis);
                c.is_none_or(|c| matches!(&*c, Curve::BSpline(_) | Curve::Bezier(_)))
            };
            if chain.iter().all(is_spline) {
                let (v1, v2) = (sae.first_vertex(&as_e(&chain[0])), sae.last_vertex(&as_e(&chain[chain.len() - 1])));
                return glue_edges_with_3d_curves(chain, &v1, &v2).map(Some);
            }
        }
        Ok(None)
    }

    /// MergeEdges: finds the chains, and joins what can be joined in them.
    fn merge_edges(&self, seq_edges: &[Shape], vf_map: &Lists, avoid: &MapOfShape) -> Result<Vec<SubSequence>> {
        let mut map_ve = Lists::new();
        for e in seq_edges {
            for v in TIter::new(&e.oriented(Orientation::Forward), true, true) {
                if matches!(v.orientation(), Orientation::Forward | Orientation::Reversed) {
                    bound_list(&mut map_ve, &v).push(e.clone());
                }
            }
        }
        let mut out = Vec::new();
        let mut used = MapOfShape::new();
        for e in seq_edges {
            if !used.add(e) {
                continue;
            }
            let mut chain = std::collections::VecDeque::from([e.clone()]);
            let (v0, v1) = top_exp::vertices(&as_e(e), true);
            let mut v = [v0, v1];
            // To the front from the begin, then to the back from the end.
            for j in 0..2 {
                'grow: while !v[j].is_null() {
                    occt_parallel::tick();
                    for next in find(&map_ve, &v[j])? {
                        if used.contains(next) {
                            continue;
                        }
                        let (a, b) = top_exp::vertices(&as_e(next), true);
                        let ends = [a, b];
                        if ends[1 - j].is_equal(&v[j].reversed()) {
                            if j == 0 {
                                chain.push_front(next.clone());
                            } else {
                                chain.push_back(next.clone());
                            }
                            used.add(next);
                            v[j] = ends[j].clone();
                            continue 'grow;
                        }
                    }
                    break;
                }
            }
            if chain.len() < 2 {
                continue;
            }
            let is_closed = v[0].is_same(&v[1]);
            out.append(&mut generate_sub_seq(chain.make_contiguous(), is_closed, self.ang_tol, self.lin_tol, avoid, vf_map)?);
        }
        for s in out.iter_mut().filter(|s| s.edges.len() >= 2) {
            s.union = self.merge_sub_seq(&s.edges, vf_map)?;
        }
        Ok(out)
    }

    /// MergeSeq: puts the joined edges into the context.
    pub(super) fn merge_seq(&self, seq_edges: &[Shape], vf_map: &Lists, avoid: &MapOfShape) -> Result<()> {
        for s in self.merge_edges(seq_edges, vf_map, avoid)? {
            if let Some(e) = &s.union {
                self.context.merge(&s.edges, e);
            }
        }
        Ok(())
    }
}

/// One pcurve of the pieces, with its range.
fn join_pieces(pieces: &[Piece], tol_vertices: &[f64], max_tol: &mut f64) -> Result<(HCurve2d, f64, f64)> {
    if let [p] = pieces {
        if p.forward {
            return Ok((p.curve.clone(), p.first, p.last));
        }
        let (first, last) = (p.curve.reversed_parameter(p.last), p.curve.reversed_parameter(p.first));
        return Ok((Arc::new(p.curve.reversed()), first, last));
    }
    let mut splines = Vec::with_capacity(pieces.len());
    for p in pieces {
        let mut c = Curve2d::Trimmed(TrimmedCurve2d::new(p.curve.clone(), p.first, p.last, true, true)?);
        if !p.forward {
            c.reverse();
        }
        splines.push(c0_bspline_to_c1(&curve_to_bspline_2d(&Arc::new(c), TgtThetaOver2)?, CONFUSION)?);
    }
    for t in tol_vertices {
        *max_tol = max(*max_tol, *t);
    }
    let mut closed = false;
    let (mut joined, _) = concat_c1(&splines, tol_vertices, &mut closed, CONFUSION, precision::angular())?;
    if joined.len() > 1 {
        let mut c = CompCurveToBSplineCurve2d::with_curve(&Curve2d::BSpline(joined[0].clone()), TgtThetaOver2)?;
        for x in &joined[1..] {
            c.add(&Curve2d::BSpline(x.clone()), *max_tol, true)?;
        }
        joined[0] = c.bspline_curve().cloned().ok_or(Error::Construction("Geom2dConvert_CompCurveToBSplineCurve"))?;
    }
    let c = joined.swap_remove(0);
    let (first, last) = (c.first_parameter(), c.last_parameter());
    Ok((Arc::new(Curve2d::BSpline(c)), first, last))
}
