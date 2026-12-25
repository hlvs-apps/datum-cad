// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of `BOPTools_AlgoTools_1.cxx`: raises the tolerances of a result until its vertices, edges and curves on faces
//! fit together. Shapes in `avoid` are left as they are.

use std::collections::HashMap;
use std::sync::Arc;

use occt_brepadaptor::{Curve2dAdaptor, CurveAdaptor, CurveOnSurface, SurfaceAdaptor};
use occt_brepbuilder2::gcpnts::AbscissaPoint;
use occt_check::validate_edge::ValidateEdge;
use occt_geom::geom2d::{GeomCurve2d, HCurve2d};
use occt_geom::{
    Curve, Geom2dAdaptorCurve, GeomAdaptorCurve, GeomAdaptorSurface, GeomCurve, GeomSurface, HCurve, HSurface, Surface,
    TrimmedCurve,
};
use occt_gp::{Pnt, Trsf};
use occt_int2d::{Domain, GInter};
use occt_projapprox::geom_proj_lib::project_on_plane;
use occt_projapprox::projected_curve::ProjectedCurve;
use occt_topo::brep::{tool as bt, CurveRepresentation};
use occt_topo::{
    top_exp, Builder, Edge, Explorer, Face, IndexedDataMapOfShapeListOfShape, Orientation, Shape, ShapeEnum, Vertex,
};

use crate::shape_ext::{IndexedSet, ShapeExt, ShapeKey};
use occt_bopds::{Error, Result};

/// Shapes whose tolerances stay.
pub type Avoid = IndexedSet<ShapeKey>;

/// `BOPTools_AlgoTools::CorrectTolerances`.
pub fn correct_tolerances(s: &Shape, avoid: &Avoid, max_tol: f64) -> Result<()> {
    correct_point_on_curve(s, avoid, max_tol)?;
    correct_curve_on_surface(s, avoid, max_tol)
}

/// `BOPTools_AlgoTools::CorrectPointOnCurve`.
pub fn correct_point_on_curve(s: &Shape, avoid: &Avoid, max_tol: f64) -> Result<()> {
    each(s, ShapeEnum::Edge, |e| check_edge(&Edge::from_shape_unchecked(e.clone()), max_tol, avoid))
}

/// `BOPTools_AlgoTools::CorrectCurveOnSurface`.
pub fn correct_curve_on_surface(s: &Shape, avoid: &Avoid, max_tol: f64) -> Result<()> {
    each(s, ShapeEnum::Face, |f| correct_wires(&Face::from_shape_unchecked(f.clone()), avoid))?;
    each(s, ShapeEnum::Face, |f| {
        let f = Face::from_shape_unchecked(f.clone());
        each(f.as_shape(), ShapeEnum::Edge, |e| {
            correct_edge_tolerance(&Edge::from_shape_unchecked(e.clone()), &f, max_tol, avoid)
        })
    })
}

/// `BOPTools_AlgoTools::CorrectShapeTolerances`: no vertex thinner than its edges, no edge thinner than its faces.
pub fn correct_shape_tolerances(s: &Shape, avoid: &Avoid) -> Result<()> {
    each(s, ShapeEnum::Edge, |e| correct_vertex_tolerance(&Edge::from_shape_unchecked(e.clone()), avoid))?;
    each(s, ShapeEnum::Face, |f| {
        // UpdateEdges
        let tol_f = bt::tolerance_face(&Face::from_shape_unchecked(f.clone()));
        let mut tol_e = tol_f;
        for part in f.children(true, true) {
            if part.shape_type() == ShapeEnum::Wire {
                for e in part.children(true, true).iter().filter_map(|e| e.as_edge()) {
                    tol_e = bt::tolerance_edge(&e);
                    if tol_e < tol_f {
                        update_shape(e.as_shape(), tol_f, avoid)?;
                        tol_e = tol_f;
                    }
                }
            } else if let Some(v) = part.as_vertex() {
                if bt::tolerance_vertex(&v) < tol_e {
                    update_shape(v.as_shape(), tol_f, avoid)?;
                }
            }
        }
        Ok(())
    })
}

fn each(s: &Shape, kind: ShapeEnum, mut f: impl FnMut(&Shape) -> Result<()>) -> Result<()> {
    let mut exp = Explorer::find(s, kind);
    while exp.more() {
        occt_parallel::tick();
        f(exp.current())?;
        exp.next();
    }
    Ok(())
}

/// `UpdateShape`.
fn update_shape(s: &Shape, tol: f64, avoid: &Avoid) -> Result<()> {
    if avoid.contains(&ShapeKey(s.clone())) {
        return Ok(());
    }
    if let Some(e) = s.as_edge() {
        Builder.update_edge_tol(&e, tol)?;
    } else if let Some(v) = s.as_vertex() {
        Builder.update_vertex_tol(&v, tol)?;
    }
    Ok(())
}

/// The curve representations of an edge, with its flags `Degenerated`, `SameParameter` and `SameRange`.
fn curves_of(e: &Edge) -> Result<(Vec<CurveRepresentation>, [bool; 3])> {
    let shared = e.as_shape().tshape().ok_or(Error::NoSuchObject("edge without a TShape"))?;
    let te = shared.edge_data().ok_or(Error::NoSuchObject("BRep_TEdge"))?;
    Ok((te.curves.clone(), [te.degenerated(), te.same_parameter(), te.same_range()]))
}

/// `CheckEdge`: a vertex reaches the ends of the edge's curve.
fn check_edge(e: &Edge, max_tol: f64, avoid: &Avoid) -> Result<()> {
    let e = e.oriented(Orientation::Forward);
    let tol_e = bt::tolerance_edge(&e);
    let (curves, _) = curves_of(&e)?;
    for v in e.as_shape().children(true, true).iter().filter_map(|v| v.as_vertex()) {
        // The point as the vertex holds it, without its place.
        let (pv, points) = {
            let shared = v.as_shape().tshape().ok_or(Error::NoSuchObject("vertex without a TShape"))?;
            let tv = shared.vertex_data().ok_or(Error::NoSuchObject("BRep_TVertex"))?;
            (tv.pnt, tv.points.clone())
        };
        let tol = bt::tolerance_vertex(&v).max(tol_e);
        let (dd, tol2) = (0.1 * tol, tol * tol);
        let look = |c: &HCurve, t: f64, place: &Trsf| -> Result<()> {
            let d2 = pv.square_distance(&c.value(t)?.transformed(place));
            if d2 > tol2 {
                let new_tol = d2.sqrt() + dd;
                if new_tol < max_tol {
                    update_shape(v.as_shape(), new_tol, avoid)?;
                }
            }
            Ok(())
        };
        for cr in curves.iter().filter(|cr| cr.is_curve3d()) {
            let Some(c) = cr.curve3d() else {
                continue;
            };
            let l = e.location().multiplied(cr.location()).predivided(v.location());
            for pr in points.iter().filter(|pr| pr.is_point_on_curve(Some(c), &l)) {
                look(c, pr.parameter(), l.transformation())?;
            }
            let (first, last) = cr.range();
            match v.orientation() {
                Orientation::Forward => look(c, first, l.transformation())?,
                Orientation::Reversed => look(c, last, l.transformation())?,
                _ => {}
            }
        }
    }
    Ok(())
}

/// `EdgeData`: one edge of a face at a vertex.
struct EdgeData {
    edge: Edge,
    v_parameter: f64,
    is_closed: bool,
    curve: Geom2dAdaptorCurve,
    first: f64,
    last: f64,
}

/// Lengths of edges, by the edge (`MapEdgeLength`).
#[derive(Default)]
struct Lengths(HashMap<ShapeKey, f64>);

impl Lengths {
    fn of(&mut self, e: &Edge) -> Result<f64> {
        let key = ShapeKey(e.as_shape().clone());
        if let Some(len) = self.0.get(&key) {
            return Ok(*len);
        }
        let len = if bt::degenerated(e) {
            0.0
        } else {
            AbscissaPoint::length_all(&CurveAdaptor::from(occt_brepadaptor::BRepAdaptorCurve::new(e)?), None)?
        };
        self.0.insert(key, len);
        Ok(len)
    }
}

/// `CorrectWires`: a vertex holds the ends of the curves on the face, and the points near it where they cross.
fn correct_wires(fx: &Face, avoid: &Avoid) -> Result<()> {
    let f = fx.oriented(Orientation::Forward);
    let Some(s) = bt::surface_transformed(fx)? else {
        return Ok(());
    };
    let mut mve = IndexedDataMapOfShapeListOfShape::new();
    top_exp::map_shapes_and_unique_ancestors(f.as_shape(), ShapeEnum::Vertex, ShapeEnum::Edge, &mut mve, true);
    let mut lengths = Lengths::default();
    for i in 1..=mve.extent() {
        let Some(v) = mve.find_key(i).as_vertex() else {
            continue;
        };
        let pv = bt::pnt(&v);
        let tol = bt::tolerance_vertex(&v);
        let mut d2max = -1.0;
        let mut edges: Vec<EdgeData> = Vec::new();
        for e in mve.find_from_index(i).iter().filter_map(|e| e.as_edge()) {
            let (Some(c2d), first, last, _) = bt::curve_on_surface(&e, &f) else {
                continue;
            };
            let t = bt::parameter(&v, &e)?;
            let (v1, v2) = top_exp::vertices(&e, false);
            let p2d = c2d.d0(t)?;
            let d2 = pv.square_distance(&s.d0(p2d.x(), p2d.y())?);
            if d2 > d2max {
                d2max = d2;
            }
            let curve = Geom2dAdaptorCurve::new(&c2d)?;
            edges.push(EdgeData { edge: e, v_parameter: t, is_closed: v1.is_same(&v2), curve, first, last });
        }
        for (k, e1) in edges.iter().enumerate() {
            for e2 in &edges[k + 1..] {
                if !e1.edge.as_shape().is_same(e2.edge.as_shape()) {
                    let d2 = intersect_curves_2d(&pv, &s, e1, e2, &mut lengths)?;
                    if d2 > d2max {
                        d2max = d2;
                    }
                }
            }
        }
        if d2max > tol * tol {
            update_shape(v.as_shape(), 1.01 * d2max.sqrt(), avoid)?;
        }
    }
    Ok(())
}

/// `IntersectCurves2d`: the largest squared distance from the vertex to a crossing of two edges near it.
fn intersect_curves_2d(pv: &Pnt, s: &HSurface, e1: &EdgeData, e2: &EdgeData, lengths: &mut Lengths) -> Result<f64> {
    const TOL_2D: f64 = 1.0e-10;
    let domain = |e: &EdgeData| -> Result<Domain> {
        Ok(Domain::new(&e.curve.value(e.first)?, e.first, TOL_2D, &e.curve.value(e.last)?, e.last, TOL_2D))
    };
    let mut inter = GInter::new();
    inter.perform_domains(&e1.curve, &domain(e1)?, &e2.curve, &domain(e2)?, TOL_2D, TOL_2D)?;
    if !inter.is_done() || (inter.segments().is_empty() && inter.points().is_empty()) {
        return Ok(0.0);
    }
    let mut points = Vec::new();
    for seg in inter.segments() {
        points.push(*seg.first_point()?);
        points.push(*seg.last_point()?);
    }
    points.extend(inter.points().iter().copied());
    // A crossing farther away than a part of the shorter edge has nothing to do with the vertex.
    const MAX_EDGE_PART_COVERED_BY_VERTEX: f64 = 0.3;
    let (len1, len2) = (lengths.of(&e1.edge)?, lengths.of(&e2.edge)?);
    let max_thres_dist = len1.min(len2) * MAX_EDGE_PART_COVERED_BY_VERTEX;
    let max_thres_dist = max_thres_dist * max_thres_dist;
    let (half_r1, half_r2) = ((e1.last - e1.first) / 2.0, (e2.last - e2.first) / 2.0);
    let mut max_dist = 0.0;
    for p in points {
        let (t1, t2) = (p.param_on_first(), p.param_on_second());
        if t1 < e1.first || t1 > e1.last || t2 < e2.first || t2 > e2.last {
            continue;
        }
        if (!e1.is_closed && (t1 - e1.v_parameter).abs() > half_r1)
            || (!e2.is_closed && (t2 - e2.v_parameter).abs() > half_r2)
        {
            continue;
        }
        let dist = pv.square_distance(&s.d0(p.value().x(), p.value().y())?);
        if dist > max_dist && dist < max_thres_dist {
            max_dist = dist;
        }
    }
    Ok(max_dist)
}

fn on_surface(pc: &HCurve2d, first: f64, last: f64, s: &HSurface) -> Result<CurveOnSurface> {
    let c = Geom2dAdaptorCurve::with_bounds(pc, first, last)?;
    Ok(CurveOnSurface::new(Curve2dAdaptor::Geom(c), SurfaceAdaptor::Geom(GeomAdaptorSurface::new(s)?))?)
}

/// `CorrectEdgeTolerance`: the edge holds the distance between its curve and its curves on the face.
fn correct_edge_tolerance(e: &Edge, f: &Face, max_tol: f64, avoid: &Avoid) -> Result<()> {
    let (curves, [degenerated, same_parameter, same_range]) = curves_of(e)?;
    if !same_range && same_parameter {
        return Ok(());
    }
    if curves.iter().filter(|cr| cr.is_curve3d()).count() != 1 {
        return Ok(());
    }
    // The curve that the others are held against.
    let with_curve = curves.iter().position(|cr| cr.is_curve3d() && cr.curve3d().is_some());
    let reference = match with_curve {
        None if !degenerated => curves.iter().position(|cr| cr.is_curve_on_surface()),
        Some(_) if degenerated => return Ok(()),
        r => r,
    };
    let Some(ci) = reference else {
        return Ok(());
    };
    let cref = &curves[ci];
    let (first, last) = cref.range();
    if last <= first {
        return Ok(());
    }
    let hcurve = match cref.curve3d() {
        Some(c) => {
            let c: HCurve = Arc::new(c.transformed(cref.location().transformation())?);
            CurveAdaptor::Geom(GeomAdaptorCurve::with_bounds(&c, first, last)?)
        }
        None => {
            let (Some(s), Some(pc)) = (cref.surface(), cref.pcurve()) else {
                return Ok(());
            };
            let s: HSurface = Arc::new(s.transformed(cref.location().transformation())?);
            CurveAdaptor::OnSurface(Box::new(on_surface(pc, first, last, &s)?))
        }
    };

    let tol = bt::tolerance_edge(e);
    let mut new_tol = tol;
    let mut validate = |acs: &CurveOnSurface, same_parameter: bool| -> Result<()> {
        let failed = |e: occt_check::Error| Error::Failure(e.to_string());
        let mut ve = ValidateEdge::new(&hcurve, acs, same_parameter);
        ve.process().map_err(failed)?;
        ve.update_tolerance(&mut new_tol);
        if ve.is_done() && !ve.check_tolerance(tol).map_err(failed)? && new_tol < max_tol {
            update_shape(e.as_shape(), new_tol, avoid)?;
            correct_vertex_tolerance(e, avoid)?;
        }
        Ok(())
    };
    let (Some(su), tfloc) = ({
        let shared = f.as_shape().tshape().ok_or(Error::NoSuchObject("face without a TShape"))?;
        let tf = shared.face_data().ok_or(Error::NoSuchObject("BRep_TFace"))?;
        (tf.surface.clone(), tf.location.clone())
    }) else {
        return Ok(());
    };
    let l = f.location().multiplied(&tfloc).predivided(e.location());
    let mut pcurve_found = false;
    for (i, cr) in curves.iter().enumerate() {
        if i == ci || !cr.is_curve_on_surface_sl(Some(&su), &l) {
            continue;
        }
        pcurve_found = true;
        let (fp, lp) = cr.range();
        if same_range && (fp != hcurve.first_parameter() || lp != hcurve.last_parameter()) {
            return Ok(());
        }
        let sb: HSurface = Arc::new(su.transformed(l.transformation())?);
        for pc in [cr.pcurve(), cr.pcurve2().filter(|_| cr.is_curve_on_closed_surface())].into_iter().flatten() {
            validate(&on_surface(pc, fp, lp, &sb)?, same_parameter)?;
        }
    }
    if pcurve_found {
        return Ok(());
    }
    let plane = match su.as_ref() {
        Surface::Plane(p) => *p,
        Surface::RectangularTrimmed(t) => match t.basis_surface().as_ref() {
            Surface::Plane(p) => *p,
            _ => return Ok(()),
        },
        _ => return Ok(()),
    };
    // On a plane the curve is projected, as BRep_Tool does.
    let CurveAdaptor::Geom(gac) = &hcurve else {
        return Ok(());
    };
    let plane = Surface::Plane(plane).transformed(l.transformation())?;
    let Surface::Plane(p) = &plane else {
        return Ok(());
    };
    let pos = *p.pln().position();
    let plane: HSurface = Arc::new(plane);
    let c3d = gac.curve().ok_or(Error::NoSuchObject("GeomAdaptor_Curve::Curve"))?.clone();
    let (first, last) = (hcurve.first_parameter(), hcurve.last_parameter());
    let trimmed: HCurve = Arc::new(Curve::Trimmed(TrimmedCurve::new(c3d, first, last, true, true)?));
    let proj = project_on_plane(&trimmed, &pos, pos.direction(), true)?
        .ok_or(Error::NoSuchObject("GeomProjLib::ProjectOnPlane"))?;
    let on_plane = ProjectedCurve::with_default_tolerance(
        &SurfaceAdaptor::Geom(GeomAdaptorSurface::new(&plane)?),
        &CurveAdaptor::Geom(GeomAdaptorCurve::new(&proj)?),
    )?;
    validate(&on_surface(&on_plane.make_curve()?, first, last, &plane)?, true)
}

/// `CorrectVertexTolerance`.
fn correct_vertex_tolerance(e: &Edge, avoid: &Avoid) -> Result<()> {
    let tol_e = bt::tolerance_edge(e);
    let vertices: Vec<Vertex> = e.as_shape().children(true, true).iter().filter_map(|v| v.as_vertex()).collect();
    for v in vertices {
        if bt::tolerance_vertex(&v) < tol_e {
            update_shape(v.as_shape(), tol_e, avoid)?;
        }
    }
    Ok(())
}
