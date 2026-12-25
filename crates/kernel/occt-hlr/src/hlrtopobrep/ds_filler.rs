// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of `HLRTopoBRep_DSFiller`: the outlines of every face as edges, and the edges they end on split there.

use super::{face_iso_liner, is_at, Data};
use crate::brep_top_adaptor::{MapOfShapeTool, TopolTool};
use crate::contap::{ContapLine, ContapPoint, Contour, IType};
use crate::{Error, Result};
use occt_geom::geom2d::{BSplineCurve2d, Curve2d, GeomCurve2d, HCurve2d};
use occt_extrema::geom_api::ProjectPointOnCurve;
use occt_geom::{BSplineCurve, Circle, Curve, HCurve, HSurface, Line};
use occt_geomint::wl_approx::WLApprox;
use occt_gp::{precision, Pnt, Pnt2d};
use occt_intss::intpatch::line::LineTrans;
use occt_intss::intpatch::wline::WLine;
use occt_intss::intsurf::{LineOn2S, PntOn2S};
use occt_projapprox::geom_proj_lib;
use occt_topo::brep::tool as brep_tool;
use occt_topo::top_abs::{Orientation, ShapeEnum};
use occt_topo::{top_exp, Builder, Edge, Explorer, Face, MapOfShape, Shape, Vertex};
use std::sync::Arc;

/// Insert(S, FO, DS, MST, nbIso)
pub fn insert(s: &Shape, fo: &mut Contour, ds: &mut Data, mst: &mut MapOfShapeTool, nb_iso: i32) -> Result<()> {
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
            insert_face(&s1, fo, &tool.topol_tool, ds)?;
        }
        if nb_iso != 0 {
            face_iso_liner::perform(&s1, ds, nb_iso)?;
        }
    }
    process_edges(ds)
}

/// InsertFace(FI, F, FO, DS, withPCurve): the outlines of one face. The curve on the surface is always made.
fn insert_face(f: &Face, fo: &Contour, domain: &TopolTool, ds: &mut Data) -> Result<()> {
    let tol = brep_tool::tolerance_face(f);
    ds.face_data(f);
    let mut int_l: Vec<Edge> = Vec::new();
    let restrictions = fo.lines().iter().filter(|l| l.type_contour() == IType::Restriction);
    let along: Vec<Edge> = restrictions.filter_map(|l| domain.edge_of(l.arc().ok()?).cloned()).collect();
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
        let mut vl = Vertex::default();
        for cur in 1..=nb_points {
            let pf = line.vertex(cur);
            let vf = if pf.is_internal() && cur != 1 { vl.clone() } else { make_vertex(pf, tol, domain, &along, ds)? };
            let par_f = pf.parameter_on_line();
            if cur == nb_points {
                continue;
            }
            let pl = line.vertex(cur + 1);
            vl = make_vertex(pl, tol, domain, &along, ds)?;
            let par_l = pl.parameter_on_line();
            if par_l - par_f <= precision::p_confusion() {
                continue;
            }
            let Some((c, c2d, first, last)) = outline_curves(line, f, par_f, par_l)? else { continue };
            let e = Builder.make_edge(Some(c), tol);
            Builder.add(&e, &vf.oriented(Orientation::Forward))?;
            vl = vl.oriented(Orientation::Reversed);
            Builder.add(&e, &vl)?;
            Builder.range(&e, first, last, false)?;
            if c2d.is_some() {
                Builder.update_edge_pcurve_face(&e, c2d, f, tol)?;
            }
            int_l.push(e);
        }
    }
    unite_ends(&int_l, tol)?;
    ds.face_data(f).int_l.extend(int_l);
    Ok(())
}

type Curves = (HCurve, Option<HCurve2d>, f64, f64);

/// The curve of an outline between two of its vertices, the curve on the surface, and the range. None for a walked
/// line with too few points.
fn outline_curves(line: &ContapLine, f: &Face, par_f: f64, par_l: f64) -> Result<Option<Curves>> {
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
            walked_curves(&points).map(Some)
        }
        IType::Restriction => Err(Error::ConstructionError("HLRTopoBRep_DSFiller::InsertFace : Restriction")),
    }
}

/// The curves through the points of a walked line: the polyline for a few points, else an approximation.
fn walked_curves(points: &[PntOn2S]) -> Result<Curves> {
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
    Ok((Arc::new(Curve::BSpline(c)), Some(Arc::new(c2d)), first, last))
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

/// A vertex at `p` on one of the borders of the face that are outlines themselves, if it lies on one. The contour does
/// not say so: a line that ends on such a border ends nowhere for it, and OCCT leaves that border in one piece. Of a
/// ring seen from the side half of the seam is the border of the drawing, and the other half is hidden.
fn vertex_along(p: &Pnt, tol: f64, along: &[Edge], ds: &mut Data) -> Result<Option<Vertex>> {
    for e in along {
        let (Some(c), first, last) = brep_tool::curve_transformed(e)? else { continue };
        let on = ProjectPointOnCurve::with_range(p, &c, first, last)?;
        if on.nb_points() == 0 || on.lower_distance()? > tol {
            continue;
        }
        let (vf, vl) = top_exp::vertices(e, false);
        for v in [vf, vl] {
            if is_at(p, &v)? {
                return Ok(Some(v));
            }
        }
        return ds.vertex_on_edge(e, p, on.lower_distance_parameter()?, tol, Orientation::Forward).map(Some);
    }
    Ok(None)
}

/// MakeVertex(P, tol, DS)
fn make_vertex(p: &ContapPoint, tol: f64, domain: &TopolTool, along: &[Edge], ds: &mut Data) -> Result<Vertex> {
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
    if p.is_internal() {
        let v = Builder.make_vertex(&p.value(), tol);
        ds.add_int_v(&v);
        return Ok(v);
    }
    let v = match vertex_along(&p.value(), tol, along, ds)? {
        Some(v) => v,
        None => Builder.make_vertex(&p.value(), tol),
    };
    ds.add_out_v(&v);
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
