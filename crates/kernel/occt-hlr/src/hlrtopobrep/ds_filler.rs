// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of `HLRTopoBRep_DSFiller`: the outlines of every face as edges, and the edges they end on split there.

use super::{face_iso_liner, is_at, Data};
use crate::brep_top_adaptor::{MapOfShapeTool, TopolTool};
use crate::contap::{ContapLine, ContapPoint, Contour, IType, SurfFunction, View};
use crate::{Error, Result};
use occt_geom::geom2d::{BSplineCurve2d, Curve2d, GeomCurve2d, HCurve2d};
use occt_geom::{BSplineCurve, Circle, Curve, GeomCurve, HCurve, HSurface, Line};
use occt_geomint::wl_approx::WLApprox;
use occt_gp::{precision, Pnt, Pnt2d, Vec2d, Vec3};
use occt_intss::adaptor::Surface;
use occt_intss::intpatch::line::LineTrans;
use occt_intss::intpatch::wline::WLine;
use occt_intss::intsurf::{LineOn2S, PntOn2S};
use occt_math::function::FunctionSetWithDerivatives;
use occt_math::{Matrix, Vector};
use occt_projapprox::geom_proj_lib;
use occt_topo::brep::tool as brep_tool;
use occt_topo::top_abs::{Orientation, ShapeEnum};
use occt_topo::{top_exp, Builder, Edge, Explorer, Face, MapOfShape, Shape, Vertex};
use std::f64::consts::PI;
use std::sync::Arc;

/// Insert(S, FO, DS, MST, nbIso). With `as_occt` a bad approximation of an outline stays.
pub fn insert(s: &Shape, fo: &mut Contour, ds: &mut Data, mst: &mut MapOfShapeTool, nb_iso: i32, as_occt: bool) -> Result<()> {
    ds.clear();
    let mut shape_map = MapOfShape::new();
    for f in Explorer::find(s, ShapeEnum::Face) {
        if !shape_map.add(&f) {
            continue;
        }
        let s1 = Face::from_shape_unchecked(f.oriented(Orientation::Forward));
        let tool = mst.of_face(&s1)?;
        let tool = &mut *tool.borrow_mut();
        fo.perform(&tool.surface, &mut tool.topol_tool)?;
        if fo.is_done() && !fo.is_empty() {
            let seen = (!as_occt).then_some((&tool.surface, fo.view()));
            insert_face(&s1, fo, &tool.topol_tool, seen, ds)?;
        }
        if nb_iso != 0 {
            face_iso_liner::perform(&s1, ds, nb_iso)?;
        }
    }
    process_edges(ds)
}

/// InsertFace(FI, F, FO, DS, withPCurve): the outlines of one face. The curve on the surface is always made.
fn insert_face(f: &Face, fo: &Contour, domain: &TopolTool, seen: Option<Seen>, ds: &mut Data) -> Result<()> {
    let tol = brep_tool::tolerance_face(f);
    ds.face_data(f);
    let mut int_l: Vec<Edge> = Vec::new();
    for line in fo.lines() {
        if line.type_contour() == IType::Restriction {
            let e = domain.edge_of(line.arc()?).ok_or(Error::NoSuchObject("HLRTopoBRep_DSFiller: the edge of an arc"))?;
            ds.face_data(f).out_l.push(e.clone());
            let (vf, vl) = top_exp::vertices(e, false);
            for p in &line.svtx {
                if p.is_internal() && is_at(&p.value(), &vf)? && is_at(&p.value(), &vl)? {
                    let v = if p.is_vertex() {
                        p.vertex()?.clone()
                    } else {
                        ds.vertex_on_edge(e, &p.value(), p.parameter_on_line(), tol, Orientation::Forward)?
                    };
                    ds.add_int_v(&v);
                }
            }
            continue;
        }
        let nb_points = line.nb_vertex();
        if nb_points == 0 && seen.is_some() && line.type_contour() == IType::Circle {
            // The outline of a ball that crosses no edge. It has no ends, and OCCT leaves it out.
            if let Some(curves) = outline_curves(line, f, seen, 0.0, 2.0 * PI)? {
                let v = Builder.make_vertex(&curves.0.d0(0.0)?, tol);
                ds.add_out_v(&v);
                int_l.push(outline_edge(curves, &v, &v, f, tol)?);
            }
            continue;
        }
        let mut vl = Vertex::default();
        for cur in 1..=nb_points {
            let pf = line.vertex(cur);
            let vf = if pf.is_internal() && cur != 1 { vl.clone() } else { make_vertex(pf, tol, domain, ds)? };
            let par_f = pf.parameter_on_line();
            if cur == nb_points {
                continue;
            }
            let pl = line.vertex(cur + 1);
            vl = make_vertex(pl, tol, domain, ds)?;
            let par_l = pl.parameter_on_line();
            if par_l - par_f <= precision::p_confusion() {
                continue;
            }
            let Some(curves) = outline_curves(line, f, seen, par_f, par_l)? else { continue };
            vl = vl.oriented(Orientation::Reversed);
            int_l.push(outline_edge(curves, &vf, &vl, f, tol)?);
        }
    }
    unite_ends(&int_l, tol)?;
    ds.face_data(f).int_l.extend(int_l);
    Ok(())
}

/// The edge of an outline on the face.
fn outline_edge((c, c2d, first, last): Curves, vf: &Vertex, vl: &Vertex, f: &Face, tol: f64) -> Result<Edge> {
    let e = Builder.make_edge(Some(c), tol);
    Builder.add(&e, &vf.oriented(Orientation::Forward))?;
    Builder.add(&e, &vl.oriented(Orientation::Reversed))?;
    Builder.range(&e, first, last, false)?;
    if c2d.is_some() {
        Builder.update_edge_pcurve_face(&e, c2d, f, tol)?;
    }
    Ok(e)
}

type Curves = (HCurve, Option<HCurve2d>, f64, f64);
/// The surface of the face and from where it is seen.
type Seen<'a> = (&'a Surface, &'a View);

/// The curve of an outline between two of its vertices, the curve on the surface, and the range. None for a walked
/// line with too few points.
fn outline_curves(line: &ContapLine, f: &Face, seen: Option<Seen>, par_f: f64, par_l: f64) -> Result<Option<Curves>> {
    let on_surface = |c: &HCurve| -> Result<Option<HCurve2d>> {
        let s: Option<HSurface> = brep_tool::surface_transformed(f)?;
        let s = s.ok_or(Error::NoSuchObject("BRep_Tool::Surface"))?;
        Ok(geom_proj_lib::curve2d_range(c, par_f, par_l, &s, 1e-7)?.0)
    };
    match line.type_contour() {
        IType::Lin => {
            let c: HCurve = Arc::new(Curve::Line(Line::from_lin(&line.line()?)));
            Ok(Some((c.clone(), on_surface(&c)?, par_f, par_l)))
        }
        IType::Circle => {
            let c: HCurve = Arc::new(Curve::Circle(Circle::from_circ(&line.circle()?)));
            Ok(Some((c.clone(), on_surface(&c)?, par_f, par_l)))
        }
        IType::Walking => {
            let (ipf, ipl) = (par_f as usize, par_l as usize);
            if ipl < ipf + 1 {
                return Ok(None);
            }
            let points: Vec<PntOn2S> = (ipf..=ipl).map(|i| line.point(i).copied()).collect::<Result<_>>()?;
            walked_curves(&points, seen).map(Some)
        }
        IType::Restriction => Err(Error::ConstructionError("HLRTopoBRep_DSFiller::InsertFace : Restriction")),
    }
}

/// The curves through the points of a walked line: the polyline for a few points, else an approximation. That may have
/// loops many times larger than the face where the outline turns sharply; OCCT keeps them. Where the surface is given,
/// such an approximation gives way to the smooth curves.
fn walked_curves(points: &[PntOn2S], seen: Option<Seen>) -> Result<Curves> {
    let nbp = points.len();
    let knots: Vec<f64> = (1..=nbp).map(|i| i as f64).collect();
    let mut mults = vec![1; nbp];
    mults[0] = 2;
    mults[nbp - 1] = 2;
    let p3: Vec<Pnt> = points.iter().map(|p| *p.value()).collect();
    let p2: Vec<Pnt2d> = points.iter().map(|p| p.value_on_surface(false)).collect();
    let polyline = || -> Result<Curves> {
        let c = BSplineCurve::new(p3.clone(), knots.clone(), mults.clone(), 1, false)?;
        let c2d = BSplineCurve2d::new(p2.clone(), knots.clone(), mults.clone(), 1, false)?;
        Ok((Arc::new(Curve::BSpline(c)), Some(Arc::new(Curve2d::BSpline(c2d))), 1.0, nbp as f64))
    };
    if nbp < 6 {
        return polyline();
    }
    let extent = |x: &dyn Fn(usize) -> f64| {
        let (mut min, mut max) = (f64::MAX, -f64::MAX);
        for i in 0..nbp {
            let x = x(i);
            if x < min {
                min = x;
            }
            if x > max {
                max = x;
            }
        }
        max - min
    };
    let mut maxx = extent(&|i| p3[i].x());
    let maxy = extent(&|i| p3[i].y());
    let maxz = extent(&|i| p3[i].z());
    let mut maxu = extent(&|i| p2[i].x());
    let maxv = extent(&|i| p2[i].y());
    if maxy > maxx {
        maxx = maxy;
    }
    // OCCT takes the extent along Y here too.
    if maxz > maxx {
        maxx = maxy;
    }
    if maxv > maxu {
        maxu = maxv;
    }
    const TOL: f64 = 0.0001;
    /// An approximation is bad when it is off by so many times the tolerance that was asked for.
    const STRAY: f64 = 3.0;
    let clamp = |t: f64| {
        if t < 1e-12 {
            1e-12
        } else if t > 0.1 {
            0.1
        } else {
            t
        }
    };
    // BRepApprox_ApproxLine: the points with the parameters as those on the first surface.
    let mut app_line = LineOn2S::new();
    for (p, uv) in p3.iter().zip(&p2) {
        let mut q = PntOn2S::new();
        q.set_value(p, uv.x(), uv.y(), 0.0, 0.0);
        app_line.add(&q);
    }
    let app_line = WLine::new(app_line, false, LineTrans::Undecided);
    let mut approx = WLApprox::new();
    let chord_length = occt_approx::bspl_compute_line::ParametrizationType::ChordLength;
    approx.set_parameters(clamp(TOL * maxx), clamp(TOL * maxu), 4, 8, 0, 30, false, chord_length);
    approx.perform_line(&app_line, true, true, false, 1, nbp as i32)?;
    if !approx.is_done() {
        return polyline();
    }
    let v = approx.value(1);
    let poles = v.curve.curve3(1).into_iter().map(|p| Pnt::new(p[0], p[1], p[2])).collect();
    let poles2 = v.curve.curve2(2).into_iter().map(|p| Pnt2d::new(p[0], p[1])).collect();
    let (knots, mults, degree) = (v.knots().to_vec(), v.multiplicities().to_vec(), v.degree());
    let c = BSplineCurve::new(poles, knots.clone(), mults.clone(), degree, false)?;
    let c2d = Curve2d::BSpline(BSplineCurve2d::new(poles2, knots, mults, degree, false)?);
    let (first, last) = (c2d.first_parameter(), c2d.last_parameter());
    if let Some(seen) = seen {
        let off = STRAY * clamp(TOL * extent(&|i| p3[i].x()).max(maxy).max(maxz));
        if strays(&p3, |u| Ok(c.d0(u)?), first, last, off)? || strays(&p2, |u| Ok(c2d.value(u)?), first, last, STRAY * clamp(TOL * maxu))? {
            return smooth_curves(&p3, &p2, seen)?.map_or_else(polyline, Ok);
        }
    }
    Ok((Arc::new(Curve::BSpline(c)), Some(Arc::new(c2d)), first, last))
}

/// Does the curve leave the row of points it was made from by more than `tol`?
fn strays<P: Coords>(points: &[P], at: impl Fn(f64) -> Result<P>, first: f64, last: f64, tol: f64) -> Result<bool> {
    const PER_POINT: usize = 4;
    let near = |i: usize, q: &[f64; 3]| {
        let (a, b) = (points[i].coords(), points[i + 1].coords());
        let (mut vv, mut vr) = (0.0, 0.0);
        for k in 0..3 {
            vv += (b[k] - a[k]) * (b[k] - a[k]);
            vr += (b[k] - a[k]) * (q[k] - a[k]);
        }
        let t = if vv > 0.0 { (vr / vv).clamp(0.0, 1.0) } else { 0.0 };
        (0..3).map(|k| q[k] - a[k] - t * (b[k] - a[k])).map(|d| d * d).sum::<f64>() <= tol * tol
    };
    let n = PER_POINT * points.len();
    let mut i = 0;
    for k in 0..=n {
        let q = at(first + (last - first) * k as f64 / n as f64)?.coords();
        // The points come in the order of the curve.
        while !near(i, &q) {
            occt_parallel::tick();
            i += 1;
            if i + 1 >= points.len() {
                return Ok(true);
            }
        }
    }
    Ok(false)
}

trait Coords {
    fn coords(&self) -> [f64; 3];
}
impl Coords for Pnt {
    fn coords(&self) -> [f64; 3] {
        [self.x(), self.y(), self.z()]
    }
}
impl Coords for Pnt2d {
    fn coords(&self) -> [f64; 3] {
        [self.x(), self.y(), 0.0]
    }
}

/// The curves through the points of an outline that have the tangents of the outline there, cubic between two points.
/// None for points that all lie on each other.
fn smooth_curves(p3: &[Pnt], p2: &[Pnt2d], (surf, view): Seen) -> Result<Option<Curves>> {
    let length: f64 = p3.windows(2).map(|w| w[0].distance(&w[1])).sum();
    // The parameter is the length of the polyline. Points on one place count once.
    let mut knots = vec![0.0];
    let mut points = vec![(p3[0], p2[0])];
    for (p, q) in p3.iter().zip(p2).skip(1) {
        let (last, _) = points[points.len() - 1];
        let step = last.distance(p);
        if step > 1e-9 * length {
            knots.push(knots[knots.len() - 1] + step);
            points.push((*p, *q));
        }
    }
    let n = points.len();
    if n < 2 {
        return Ok(None);
    }
    let mut sfunc = SurfFunction::new(surf, *view)?;
    let mut tangents = Vec::with_capacity(n);
    for (i, (_, q)) in points.iter().enumerate() {
        // From the point before to the point behind, in space and on the surface.
        let along = |a: usize, b: usize| {
            let k = 1.0 / (knots[b] - knots[a]);
            (Vec3::from_points(&points[a].0, &points[b].0).multiplied(k), Vec2d::from_points(&points[a].1, &points[b].1).multiplied(k))
        };
        let (a, b) = (i.max(1) - 1, (i + 1).min(n - 1));
        let (before, after) = (along(a, a + 1), along(b - 1, b));
        let (x, mut f, mut d) = (Vector::from_xy([q.x(), q.y()]), Vector::new(1, 1), Matrix::new(1, 1, 1, 2));
        sfunc.values(&x, &mut f, &mut d);
        sfunc.check()?;
        let mut tangent = along(a, b);
        if !sfunc.is_tangent()? {
            let (t3, t2) = (sfunc.direction_3d()?, sfunc.direction_2d()?);
            // The two belong together after a common factor.
            let sd = surf.d1(q.x(), q.y())?;
            let k = 1.0 / sd.d1u.multiplied(t2.x()).added(&sd.d1v.multiplied(t2.y())).magnitude();
            let t3 = t3.multiplied(1.0 / t3.magnitude());
            let k = if t3.dot(&tangent.0) < 0.0 { -k } else { k };
            let (t3, t2) = (t3.multiplied(k.signum()), Vec2d::new(t2.x() * k, t2.y() * k));
            // Not where the outline turns between the points, or the surface runs together in a point.
            let longest = 3.0 * before.1.magnitude().max(after.1.magnitude());
            if t3.dot(&before.0) > 0.0 && t3.dot(&after.0) > 0.0 && t2.magnitude() <= longest {
                tangent = (t3, t2);
            }
        }
        tangents.push(tangent);
    }
    let (mut poles, mut poles2) = (vec![points[0].0], vec![points[0].1]);
    for i in 1..n {
        let third = (knots[i] - knots[i - 1]) / 3.0;
        for (at, by) in [(i - 1, third), (i, -third)] {
            poles.push(points[at].0.translated(&tangents[at].0.multiplied(by)));
            poles2.push(points[at].1.translated(&tangents[at].1.multiplied(by)));
        }
    }
    poles.push(points[n - 1].0);
    poles2.push(points[n - 1].1);
    let mut mults = vec![2; n];
    mults[0] = 4;
    mults[n - 1] = 4;
    let last = knots[n - 1];
    let c = BSplineCurve::new(poles, knots.clone(), mults.clone(), 3, false)?;
    let c2d = BSplineCurve2d::new(poles2, knots, mults, 3, false)?;
    Ok(Some((Arc::new(Curve::BSpline(c)), Some(Arc::new(Curve2d::BSpline(c2d))), 0.0, last)))
}

/// Ends of two inner outlines that lie on each other become one vertex.
fn unite_ends(int_l: &[Edge], tol: f64) -> Result<()> {
    let sq_tol = tol * tol;
    for (i1, e1) in int_l.iter().enumerate() {
        let e1 = e1.oriented(Orientation::Forward);
        let ends = |e: &Edge| {
            let (a, b) = top_exp::vertices(e, false);
            [a, b]
        };
        let ver = ends(&e1);
        for e2 in &int_l[i1..] {
            let e2 = e2.oriented(Orientation::Forward);
            if e2.is_same(&e1) {
                continue;
            }
            let ver2 = ends(&e2);
            for (i, v) in ver.iter().enumerate() {
                if i == 1 && ver[0].is_same(&ver[1]) {
                    continue;
                }
                let pnt1 = brep_tool::pnt(v);
                for (v2, or) in ver2.iter().zip([Orientation::Forward, Orientation::Reversed]) {
                    if v.is_same(v2) {
                        continue;
                    }
                    if pnt1.square_distance(&brep_tool::pnt(v2)) <= sq_tol {
                        Builder.remove(&e2, v2)?;
                        Builder.add(&e2, &v.oriented(or))?;
                    }
                }
            }
        }
    }
    Ok(())
}

/// MakeVertex(P, tol, DS)
fn make_vertex(p: &ContapPoint, tol: f64, domain: &TopolTool, ds: &mut Data) -> Result<Vertex> {
    if p.is_vertex() {
        let v = p.vertex()?.clone();
        ds.add_out_v(&v);
        return Ok(v);
    }
    if p.is_on_arc() {
        let e = domain.edge_of(p.arc()?).ok_or(Error::NoSuchObject("HLRTopoBRep_DSFiller: the edge of an arc"))?;
        let v = ds.vertex_on_edge(e, &p.value(), p.parameter_on_arc()?, tol, Orientation::Forward)?;
        ds.add_out_v(&v);
        return Ok(v);
    }
    let v = Builder.make_vertex(&p.value(), tol);
    if p.is_internal() {
        ds.add_int_v(&v);
    } else {
        ds.add_out_v(&v);
    }
    Ok(v)
}

/// ProcessEdges(DS): splits the edges that got vertices.
fn process_edges(ds: &mut Data) -> Result<()> {
    for (e, vertices) in ds.edges_with_vertices() {
        let mut parts = Vec::new();
        let (first, last) = brep_tool::range(&e);
        let mut vf = top_exp::first_vertex(&e, false).oriented(Orientation::Forward);
        let mut pf = first;
        let vl = top_exp::last_vertex(&e, false);
        for (p, v) in vertices.into_iter().chain([(last, vl)]) {
            let v = v.oriented(Orientation::Reversed);
            let new = e.empty_copied().oriented(Orientation::Forward);
            for (v, p) in [(&vf, pf), (&v, p)] {
                Builder.add(&new, v)?;
                Builder.update_vertex_on_edge(v, p, &new, brep_tool::tolerance_vertex(v))?;
            }
            parts.push(new.oriented(e.orientation()));
            vf = v.oriented(Orientation::Forward);
            pf = p;
        }
        ds.set_spl_e(&e, parts);
    }
    Ok(())
}
