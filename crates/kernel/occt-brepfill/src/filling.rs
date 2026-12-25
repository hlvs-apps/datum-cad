// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepFill_Filling (TKBool/BRepFill), with BRepFill_CurveConstraint, BRepFill_EdgeFaceAndOrder and
//! BRepFill_FaceAndOrder: a face through given edges, curves and points, with given tangent planes along the edges.
//!
//! SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

use std::f64::consts::PI;
use std::sync::Arc;

use occt_brepadaptor::{BRepAdaptorCurve, BRepAdaptorCurve2d, BRepAdaptorSurface, Curve2dAdaptor, CurveOnSurface, SurfaceAdaptor, WireExplorer};
use occt_brepbuilder::make_edge::{MakeEdge, MakeVertex};
use occt_brepbuilder::{MakeFace, MakeWire};
use occt_brepbuilder2::brep_lib::same_parameter_shape;
use occt_extrema2::gen_ext_ps::ExtAlgo;
use occt_extrema2::ext_ps::ProjectPointOnSurf;
use occt_geom::geom2d::{BezierCurve2d, Curve2d, TrimmedCurve2d};
use occt_geom::{Geom2dAdaptorCurve, GeomAdaptorSurface, HSurface, Shape as GeomShape, Surface};
use occt_geomplate::{BuildPlateSurface, CurveConstraint, MakeApprox, PlateG0Criterion, PointConstraint, Settings};
use occt_gp::{precision, Pnt, Pnt2d, Vec3};
use occt_topo::brep::tool;
use occt_topo::top_exp;
use occt_topo::{Builder, Edge, Face, IndexedDataMapOfShape, Location, Orientation, Shape, Vertex, Wire};

use crate::{Error, Result};

/// The numbers of a BRepFill_Filling; [`FillingSettings::default`] holds OCCT's defaults.
#[derive(Clone, Copy, Debug)]
pub struct FillingSettings {
    /// The power of the Laplacian of the plate, at least 2.
    pub degree: i32,
    /// The mean number of points on a curve.
    pub nb_pts_on_cur: i32,
    /// The largest number of rounds of the plate.
    pub nb_iter: i32,
    pub tol2d: f64,
    pub tol3d: f64,
    pub tol_ang: f64,
    pub tol_curv: f64,
    /// The largest degree of the B-spline surface.
    pub max_deg: usize,
    /// The largest number of its patches.
    pub max_segments: usize,
}

impl Default for FillingSettings {
    fn default() -> Self {
        FillingSettings {
            degree: 3,
            nb_pts_on_cur: 15,
            nb_iter: 2,
            tol2d: 0.00001,
            tol3d: 0.0001,
            tol_ang: 0.01,
            tol_curv: 0.1,
            max_deg: 8,
            max_segments: 9,
        }
    }
}

/// BRepFill_EdgeFaceAndOrder.
#[derive(Clone, Debug)]
struct EdgeFaceAndOrder {
    edge: Edge,
    face: Option<Face>,
    order: GeomShape,
}

/// BRepFill_FaceAndOrder.
#[derive(Clone, Debug)]
struct FaceAndOrder {
    face: Face,
    order: GeomShape,
}

type ShapeMap = IndexedDataMapOfShape<Shape>;

/// Bind of a map of shapes: a key already there gets the new value.
fn bind(m: &mut ShapeMap, k: &Shape, v: Shape) {
    match m.change_seek(k) {
        Some(x) => *x = v,
        None => {
            m.add(k, v);
        }
    }
}

/// BRep_Tool::Pnt, which throws for a null vertex.
fn point(v: &Vertex) -> Result<Pnt> {
    if v.is_null() {
        return Err(Error::NullObject("BRep_Tool:: TopoDS_Vertex hasn't gp_Pnt"));
    }
    Ok(tool::pnt(v))
}

/// gp_Vec::Angle without the check for a null vector, as in OCCT's libraries: such an angle is no number.
fn angle(a: &Vec3, b: &Vec3) -> f64 {
    a.angle(b).unwrap_or(f64::NAN)
}

/// MakeFinVec: from the other end of the edge of `wire` that ends at `vertex` to `vertex`.
fn make_fin_vec(wire: &Wire, vertex: &Vertex) -> Result<Vec3> {
    let mut origin = Vertex::default();
    let mut explo = WireExplorer::new(wire)?;
    while explo.more() {
        let (first, last) = top_exp::vertices(explo.current(), false);
        if first.is_same(vertex) {
            origin = last;
            break;
        }
        if last.is_same(vertex) {
            origin = first;
            break;
        }
        explo.next()?;
    }
    Ok(Vec3::from_points(&point(&origin)?, &point(vertex)?))
}

/// WireFromList: the edges joined into a wire that is marked closed, and how many of them found no neighbour. OCCT warns
/// about those and leaves them out.
fn wire_from_list(mut edges: Vec<Edge>) -> Result<(Wire, usize)> {
    let bb = Builder;
    let wire = bb.make_wire();
    if edges.is_empty() {
        return Err(Error::NoSuchObject("NCollection_List::First"));
    }
    let edge = edges.remove(0);
    bb.add(wire.as_shape(), edge.as_shape())?;
    let (mut v1, mut v2) = top_exp::vertices(&edge, true);
    while !edges.is_empty() {
        let mut next = None;
        for (at, e) in edges.iter().enumerate() {
            let (v3, v4) = top_exp::vertices(e, true);
            if !(v1.is_same(&v3) || v1.is_same(&v4) || v2.is_same(&v3) || v2.is_same(&v4)) {
                continue;
            }
            let mut e = e.clone();
            if v1.is_same(&v3) {
                e.reverse();
                v1 = v4;
            } else if v1.is_same(&v4) {
                v1 = v3;
            } else if v2.is_same(&v3) {
                v2 = v4;
            } else {
                e.reverse();
                v2 = v3;
            }
            next = Some((at, e));
            break;
        }
        let Some((at, e)) = next else { break };
        bb.add(wire.as_shape(), e.as_shape())?;
        edges.remove(at);
    }
    wire.set_closed(true);
    Ok((wire, edges.len()))
}

/// BRepFill_Filling.
#[derive(Clone, Default)]
pub struct Filling {
    settings: FillingSettings,
    builder: Option<BuildPlateSurface>,
    boundary: Vec<EdgeFaceAndOrder>,
    constraints: Vec<EdgeFaceAndOrder>,
    free_constraints: Vec<FaceAndOrder>,
    points: Vec<PointConstraint>,
    old_new_map: ShapeMap,
    face: Face,
    init_face: Option<Face>,
    lost_edges: usize,
    is_done: bool,
}

impl Filling {
    /// BRepFill_Filling(Degree, NbPtsOnCur, NbIter, Anisotropie, Tol2d, Tol3d, TolAng, TolCurv, MaxDeg, MaxSegments).
    /// Anisotropie has no effect in OCCT and is left out.
    pub fn new(settings: FillingSettings) -> Self {
        Filling { settings, ..Default::default() }
    }

    /// SetConstrParam. The points added before keep the tolerances they were added with.
    pub fn set_constr_param(&mut self, tol2d: f64, tol3d: f64, tol_ang: f64, tol_curv: f64) {
        self.settings = FillingSettings { tol2d, tol3d, tol_ang, tol_curv, ..self.settings };
    }
    /// SetResolParam.
    pub fn set_resol_param(&mut self, degree: i32, nb_pts_on_cur: i32, nb_iter: i32) {
        self.settings = FillingSettings { degree, nb_pts_on_cur, nb_iter, ..self.settings };
    }
    /// SetApproxParam.
    pub fn set_approx_param(&mut self, max_deg: usize, max_segments: usize) {
        self.settings = FillingSettings { max_deg, max_segments, ..self.settings };
    }

    /// LoadInitSurface: the plate is a deformation of the surface of this face.
    pub fn load_init_surface(&mut self, face: &Face) {
        self.init_face = Some(face.clone());
    }

    fn add(&mut self, constraint: EdgeFaceAndOrder, is_bound: bool) -> usize {
        if is_bound {
            self.boundary.push(constraint);
            self.boundary.len()
        } else {
            self.constraints.push(constraint);
            self.boundary.len() + self.free_constraints.len() + self.constraints.len()
        }
    }
    /// Add(anEdge, Order, IsBound): an edge without a face. With another order than C0 the edge has to lie on some
    /// surface, and the whole of its curve there counts. The order goes on to GeomPlate as a number: C0, G1 and C1 are 0,
    /// 1 and 2 there, 2 being continuity of curvature; with any other one [`Filling::build`] fails.
    pub fn add_edge(&mut self, edge: &Edge, order: GeomShape, is_bound: bool) -> usize {
        self.add(EdgeFaceAndOrder { edge: edge.clone(), face: None, order }, is_bound)
    }
    /// Add(anEdge, Support, Order, IsBound): an edge with the face it lies on.
    pub fn add_edge_on_face(&mut self, edge: &Edge, support: &Face, order: GeomShape, is_bound: bool) -> usize {
        self.add(EdgeFaceAndOrder { edge: edge.clone(), face: Some(support.clone()), order }, is_bound)
    }
    /// Add(Support, Order): a face that the filling has to meet between two ends of the boundary.
    pub fn add_face(&mut self, support: &Face, order: GeomShape) -> usize {
        self.free_constraints.push(FaceAndOrder { face: support.clone(), order });
        self.boundary.len() + self.free_constraints.len()
    }
    /// Add(Point).
    pub fn add_point(&mut self, point: Pnt) -> Result<usize> {
        self.points.push(PointConstraint::new(point, GeomShape::C0.as_i32(), self.settings.tol3d)?);
        Ok(self.nb_constraints())
    }
    /// Add(U, V, Support, Order): the point (U, V) of a face.
    pub fn add_point_on_face(&mut self, u: f64, v: f64, support: &Face, order: GeomShape) -> Result<usize> {
        let s = self.settings;
        let surf = surface_of(support)?;
        self.points.push(PointConstraint::on_surface(u, v, surf, order.as_i32(), s.tol3d, s.tol_ang, s.tol_curv)?);
        Ok(self.nb_constraints())
    }
    fn nb_constraints(&self) -> usize {
        self.boundary.len() + self.free_constraints.len() + self.constraints.len() + self.points.len()
    }

    /// AddConstraints, for one constraint. The first two cases and the last one are BRepFill_CurveConstraint, which takes
    /// any surface adaptor; the other is GeomPlate_CurveConstraint.
    fn curve_constraint(&self, c: &EdgeFaceAndOrder) -> Result<CurveConstraint> {
        let s = self.settings;
        let order = c.order.as_i32();
        let mut constr = match &c.face {
            None if c.order == GeomShape::C0 => {
                let curve = BRepAdaptorCurve::new(&c.edge)?;
                CurveConstraint::new(curve.into(), order, s.nb_pts_on_cur, s.tol3d, 0., 0.)?
            }
            None => {
                let (c2d, surface, loc, _, _) = tool::curve_on_surface_first(&c.edge);
                let (Some(c2d), Some(surface)) = (c2d, surface) else {
                    return Err(Error::Failure("BRepFill_Filling: an edge without a surface can only be passed with C0"));
                };
                let surface: HSurface = Arc::new(surface.transformed(loc.transformation())?);
                let curve = Curve2dAdaptor::Geom(Geom2dAdaptorCurve::new(&c2d)?);
                let curve = CurveOnSurface::new(curve, SurfaceAdaptor::Geom(GeomAdaptorSurface::new(&surface)?))?;
                CurveConstraint::new(curve.into(), order, s.nb_pts_on_cur, s.tol3d, s.tol_ang, s.tol_curv)?
            }
            Some(face) => {
                let surface = surface_of(face)?;
                if tool::curve_on_surface(&c.edge, face).0.is_none() {
                    return Err(Error::NullObject("BRepFill_Filling: the edge has no curve on its face"));
                }
                let surf = BRepAdaptorSurface::new(face, true)?;
                let curve = BRepAdaptorCurve2d::new(&c.edge, face)?;
                let curve = CurveOnSurface::new(curve.to_curve2d(), surf.to_surface())?;
                CurveConstraint::on_surface(curve, surface, order, s.nb_pts_on_cur, s.tol3d, s.tol_ang, s.tol_curv)?
            }
        };
        if let Some(init_face) = &self.init_face {
            if let (Some(c2d), first, last, _) = tool::curve_on_surface(&c.edge, init_face) {
                // Geom2d_TrimmedCurve holds a copy, so the new edge does not share its curve with the old one.
                let copy = Arc::new(c2d.as_ref().clone());
                constr.set_curve2d_on_surf(Some(Arc::new(Curve2d::Trimmed(TrimmedCurve2d::new(copy, first, last, true, true)?))));
            }
        }
        Ok(constr)
    }

    /// BuildWires: the edges joined into wires, by common vertices and else by vertices closer than their tolerances.
    fn build_wires(&mut self, mut edges: Vec<Edge>) -> Result<Vec<Wire>> {
        let mut wires = vec![];
        while !edges.is_empty() {
            let mut mw = MakeWire::new();
            mw.add_edge(&edges.remove(0))?;
            loop {
                let ends = top_exp::wire_vertices(mw.wire()?);
                let ends = [ends.0, ends.1];
                let shared = edges.iter().position(|e| {
                    let (a, b) = top_exp::vertices(e, false);
                    ends.iter().any(|v| v.is_same(&a) || v.is_same(&b))
                });
                if let Some(at) = shared {
                    mw.add_edge(&edges.remove(at))?;
                    continue;
                }
                let places = [point(&ends[0])?, point(&ends[1])?];
                let mut close = None;
                'edges: for (at, e) in edges.iter().enumerate() {
                    let (a, b) = top_exp::vertices(e, false);
                    for (end, place) in ends.iter().zip(&places) {
                        for v in [&a, &b] {
                            let dist = place.distance(&point(v)?);
                            if dist < tool::tolerance_vertex(end) && dist < tool::tolerance_vertex(v) {
                                close = Some(at);
                                break 'edges;
                            }
                        }
                    }
                }
                let Some(at) = close else { break };
                let edge = edges.remove(at);
                mw.add_edge(&edge)?;
                let new_edge = mw.edge().oriented(Orientation::Forward).into_shape();
                bind(&mut self.old_new_map, &edge, new_edge);
            }
            wires.push(mw.wire()?.clone());
        }
        Ok(wires)
    }

    /// Build(). What OCCT throws is an error here.
    pub fn build(&mut self) -> Result<()> {
        let s = self.settings;
        self.lost_edges = 0;
        self.is_done = false;
        let mut builder = BuildPlateSurface::new(Settings {
            degree: s.degree,
            nb_pts_on_cur: s.nb_pts_on_cur,
            nb_iter: s.nb_iter,
            tol2d: s.tol2d,
            tol3d: s.tol3d,
            tol_ang: s.tol_ang,
        })?;
        if self.boundary.is_empty() {
            self.builder = Some(builder);
            return Ok(());
        }

        if self.boundary.iter().chain(&self.constraints).any(|c| c.edge.is_null()) {
            return Err(Error::NullObject("BRepFill_Filling: null edge"));
        }
        let edges = self.boundary.iter().map(|b| b.edge.clone()).collect();
        let wires = self.build_wires(edges)?;
        let holes = find_extremities_of_holes(wires)?;
        self.close_holes(holes)?;

        if let Some(face) = &self.init_face {
            builder.load_init_surface(surface_of(face)?);
        }
        for b in &self.boundary {
            builder.add_curve(self.curve_constraint(b)?);
        }
        builder.set_nb_bounds(self.boundary.len());
        for c in &self.constraints {
            builder.add_curve(self.curve_constraint(c)?);
        }
        for p in &self.points {
            builder.add_point(p.clone());
        }
        let performed = builder.perform();
        // OCCT shares the points with the plate, which notes their places on its initial surface in them.
        for (i, p) in self.points.iter_mut().enumerate() {
            if let Some(q) = builder.point_constraint(i + 1) {
                *p = q.clone();
            }
        }
        performed?;
        let result = if builder.is_done() { self.make_face(&mut builder) } else { Ok(()) };
        self.is_done = builder.is_done() && result.is_ok();
        self.builder = Some(builder);
        result
    }

    /// The part of Build() that looks for a face behind each hole of the boundary; the hole then gets an edge there.
    fn close_holes(&mut self, mut holes: Vec<Vertex>) -> Result<()> {
        for k in 0..self.free_constraints.len() {
            let FaceAndOrder { face, order } = self.free_constraints[k].clone();
            let surface = surface_of(&face)?;
            let mut found = None;
            for (i, ends) in holes.chunks_exact(2).enumerate() {
                let mut places = [Pnt2d::default(); 2];
                let mut on_surface = true;
                for (v, place) in ends.iter().zip(&mut places) {
                    let projector = ProjectPointOnSurf::new(&point(v)?, &surface, ExtAlgo::Grad)?;
                    if projector.lower_distance()? > precision::confusion() {
                        on_surface = false;
                        break;
                    }
                    let (u, v) = projector.lower_distance_parameters()?;
                    *place = Pnt2d::new(u, v);
                }
                if on_surface {
                    found = Some((i, places));
                    break;
                }
            }
            let Some((i, places)) = found else { continue };
            let line = Arc::new(Curve2d::Bezier(BezierCurve2d::new(places.to_vec())?));
            let edge = MakeEdge::pcurve_vertices(&line, &surface, &holes[2 * i], &holes[2 * i + 1])?.edge()?.clone();
            self.add_edge_on_face(&edge, &face, order, true);
            holes.drain(2 * i..2 * i + 2);
        }
        Ok(())
    }

    /// The part of Build() after the plate: its approximation, and the face bounded by new edges.
    fn make_face(&mut self, builder: &mut BuildPlateSurface) -> Result<()> {
        let s = self.settings;
        let g0_error = builder.g0_error();
        let dmax = 1.1 * g0_error;
        let no_plate = Error::NullObject("BRepFill_Filling: GeomPlate_BuildPlateSurface has no surface");
        let plate = builder.surface().ok_or(no_plate)?.clone();
        let approx = if self.init_face.is_none() {
            let s2d = builder.disc_2d_contour()?;
            let s3d = builder.disc_3d_contour(0)?;
            let seuil = if s.tol3d < 10. * g0_error { 10. * g0_error } else { s.tol3d };
            let criterion = PlateG0Criterion::new(s2d, s3d, seuil);
            MakeApprox::with_criterion(&plate, &criterion, s.tol3d, s.max_segments, s.max_deg, GeomShape::C1, 1.1)?
        } else {
            MakeApprox::new(&plate, s.tol3d, s.max_segments, s.max_deg, dmax, 0, GeomShape::C1, 1.1)?
        };
        let surface: HSurface = Arc::new(Surface::BSpline(approx.surface().clone()));

        let bb = Builder;
        let mut final_edges = vec![];
        let curves_on_plate = builder.curves2d()?;
        for (b, curve_on_plate) in self.boundary.iter().zip(curves_on_plate) {
            let mut edge = b.edge.clone();
            edge.set_orientation(Orientation::Forward);
            if let Some(e) = self.old_new_map.seek(&edge) {
                edge = Edge::from_shape_unchecked(e.clone());
            }
            let new_edge = edge.empty_copied();
            let (v1, v2) = top_exp::vertices(&edge, false);
            for (v, orientation) in [(v1, Orientation::Forward), (v2, Orientation::Reversed)] {
                let new_v = match self.old_new_map.seek(&v) {
                    Some(n) => n.clone(),
                    None => {
                        let n = MakeVertex::new(&point(&v)?);
                        bb.update_vertex_tol(&n, dmax)?;
                        bind(&mut self.old_new_map, &v, n.as_shape().clone());
                        n.into_shape()
                    }
                };
                bb.add(new_edge.as_shape(), &new_v.oriented(orientation))?;
            }
            bb.update_edge_pcurve(&new_edge, curve_on_plate, Some(&surface), &Location::default(), dmax)?;
            same_parameter_shape(new_edge.as_shape(), dmax, true)?;
            final_edges.push(new_edge.clone());
            bind(&mut self.old_new_map, &b.edge, new_edge.oriented(Orientation::Forward).into_shape());
        }
        let (wire, lost) = wire_from_list(final_edges)?;
        self.lost_edges = lost;
        self.face = MakeFace::surface_wire(&surface, &wire, true)?.face_result()?.clone();
        Ok(())
    }

    pub fn is_done(&self) -> bool {
        self.is_done
    }
    /// How many edges of the boundary are not in the wire of the face, because they hang together with no other one. OCCT
    /// only prints a warning then.
    pub fn lost_edges(&self) -> usize {
        self.lost_edges
    }
    /// Face(): null as long as nothing is built.
    pub fn face(&self) -> &Face {
        &self.face
    }
    /// Generated(S): the new edge or vertex made from an old one.
    pub fn generated(&self, s: &Shape) -> Option<&Shape> {
        self.old_new_map.seek(s)
    }

    fn built(&self) -> Result<&BuildPlateSurface> {
        self.builder.as_ref().ok_or(Error::NullObject("BRepFill_Filling: nothing is built"))
    }
    /// G0Error(): the largest distance from the boundary to the surface.
    pub fn g0_error(&self) -> Result<f64> {
        Ok(self.built()?.g0_error())
    }
    /// G1Error(): the largest angle between the surface and the faces of the boundary.
    pub fn g1_error(&self) -> Result<f64> {
        Ok(self.built()?.g1_error())
    }
    /// G2Error(): the largest difference of curvature.
    pub fn g2_error(&self) -> Result<f64> {
        Ok(self.built()?.g2_error())
    }
    /// G0Error(Index), G1Error(Index) and G2Error(Index) for one edge of the boundary, counted from 1.
    pub fn errors_of(&mut self, index: usize) -> Result<[f64; 3]> {
        let builder = self.builder.as_mut().ok_or(Error::NullObject("BRepFill_Filling: nothing is built"))?;
        Ok(builder.errors_of(index)?)
    }
}

/// BRep_Tool::Surface(F).
fn surface_of(face: &Face) -> Result<HSurface> {
    if face.is_null() {
        return Err(Error::NullObject("BRepFill_Filling: null face"));
    }
    tool::surface_transformed(face)?.ok_or(Error::NullObject("BRepFill_Filling: face without a surface"))
}

/// FindExtremitiesOfHoles: the vertices at both sides of each hole of the boundary, two by two. From the end of a wire the
/// boundary goes on at the end of another wire that turns least.
fn find_extremities_of_holes(mut wires: Vec<Wire>) -> Result<Vec<Vertex>> {
    if wires.is_empty() {
        return Err(Error::OutOfRange("NCollection_Sequence::Value"));
    }
    let the_wire = wires.remove(0);
    if tool::is_closed(the_wire.as_shape()) {
        return Ok(vec![]);
    }
    let (first, last) = top_exp::wire_vertices(&the_wire);
    if first.is_same(&last) {
        return Ok(vec![]);
    }
    let mut fin_vec = make_fin_vec(&the_wire, &last)?;
    let mut vertex = last.clone();
    let mut holes = vec![last];
    while !wires.is_empty() {
        let (mut min_vtx, mut min_ind, mut is_last, mut min_angle) = (Vertex::default(), 0, false, PI);
        for (i, wire) in wires.iter().enumerate() {
            let (first, last) = top_exp::wire_vertices(wire);
            for (v, other_is_last) in [(first, true), (last, false)] {
                let a = angle(&fin_vec, &Vec3::from_points(&point(&vertex)?, &point(&v)?));
                if a < min_angle {
                    (min_vtx, min_ind, is_last, min_angle) = (v, i, other_is_last, a);
                }
            }
        }
        holes.push(min_vtx);
        let min_wire = wires.remove(min_ind);
        let (first, last) = top_exp::wire_vertices(&min_wire);
        vertex = if is_last { last } else { first };
        fin_vec = make_fin_vec(&min_wire, &vertex)?;
        holes.push(vertex.clone());
    }
    holes.push(first);
    Ok(holes)
}
