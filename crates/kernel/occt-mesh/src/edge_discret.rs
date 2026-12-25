// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepMesh_CurveTessellator, BRepMesh_EdgeTessellationExtractor, BRepMesh_EdgeParameterProvider, BRepMesh_EdgeDiscret
//! (ModelingAlgorithms/TKMesh/BRepMesh): the points on the edges.

use crate::data::{EdgeData, ModelData, PCurveData, Parameters, STATUS_FAILURE, STATUS_OUTDATED, STATUS_REUSED};
use crate::error::{Error, Result};
use crate::shape_tool::{check_and_update_flags, compute_edge_deflection, is_consistent, use_location};
use occt_brepadaptor::{BRepAdaptorCurve, CurveAdaptor};
use occt_brepbuilder2::gcpnts::{AbscissaPoint, TangentialDeflection};
use occt_extrema2::curve::AdCurve;
use occt_extrema2::locate_ext_pc::LocateExtPC;
use occt_geom::geom2d::{GeomCurve2d, HCurve2d};
use occt_geom::{CurveType, GeomSurface, HSurface, Surface, SurfaceType};
use occt_gp::{precision, Pnt, Pnt2d};
use occt_topo::brep::tool as bt;
use occt_topo::poly::{HTriangulation, PolygonOnTriangulation};
use occt_topo::top_abs::{Orientation, ShapeEnum};
use occt_topo::top_exp::{self, Explorer};
use occt_topo::topods::{Edge, Face, Vertex};
use occt_topo::Location;
use std::sync::Arc;

/// IMeshTools_CurveTessellator: points on an edge, counted from 1.
pub trait Tessellator {
    fn points_nb(&self) -> usize;
    /// Value: the point, its parameter, and whether it is to be used.
    fn value(&mut self, index: usize) -> Result<(Pnt, f64, bool)>;
}

/// The curve of a BRepAdaptor_Curve, for the algorithms that take any curve.
fn adaptor(c: BRepAdaptorCurve) -> CurveAdaptor {
    CurveAdaptor::BRep(Box::new(c))
}

/// BRepMesh_CurveTessellator: points on the curve of an edge.
pub struct CurveTessellator {
    discret: TangentialDeflection,
    curve: BRepAdaptorCurve,
    sq_edge_def: f64,
    sq_min_size: f64,
    edge_sq_tol: f64,
    face_range_u: [f64; 2],
    face_range_v: [f64; 2],
}

impl CurveTessellator {
    /// BRepMesh_CurveTessellator(Edge, Parameters, MinPointsNb), or with a side of the edge on a face the one that takes
    /// the edge from there.
    pub fn new(
        edge_data: &EdgeData,
        side: Option<&PCurveData>,
        faces: &[Face],
        params: &Parameters,
        min_points_nb: usize,
    ) -> Result<Self> {
        let (edge, curve) = match side {
            Some(side) => {
                let edge = edge_data.edge.oriented(side.orientation);
                let curve = BRepAdaptorCurve::on_face(&edge, &faces[side.face_idx])?;
                (edge, curve)
            }
            None => (edge_data.edge.clone(), BRepAdaptorCurve::new(&edge_data.edge)?),
        };
        // init
        if params.min_size <= 0.0 {
            return Err(Error::Failure("The structure \"myParameters\" is not initialized"));
        }
        let mut lin_def = 0.5 * edge_data.deflection;
        if edge.orientation() == Orientation::Internal {
            lin_def *= 0.5;
        }
        let lin_def = lin_def.max(precision::confusion());
        let ang_def = (0.5 * edge_data.ang_deflection).max(precision::angular());
        let (first, last) = (curve.first_parameter(), curve.last_parameter());
        let any_curve = adaptor(curve.clone());
        let mut min_size = params.min_size;
        if params.adjust_min_size {
            let length = AbscissaPoint::length(&any_curve, first, last, Some(lin_def))?;
            min_size = min_size.min(Parameters::rel_min_size() * length);
        }
        let sq_edge_def = lin_def * lin_def;
        let tolerance = bt::tolerance_edge(&edge);
        let min_pnt_threshold = match curve.get_type() {
            CurveType::Circle | CurveType::Ellipse | CurveType::Parabola | CurveType::Hyperbola => 4,
            _ => 2,
        };
        let discret = TangentialDeflection::new(
            &any_curve,
            first,
            last,
            ang_def,
            lin_def,
            min_points_nb.max(min_pnt_threshold) as i32,
            precision::p_confusion(),
            min_size,
        )?;
        let (mut face_range_u, mut face_range_v) = ([0.0; 2], [0.0; 2]);
        if let Some(surface) = curve.curve_on_surface().and_then(|c| c.get_surface()) {
            let tol = precision::confusion();
            let (du, dv) = (surface.u_resolution(tol)?, surface.v_resolution(tol)?);
            face_range_u = [surface.first_u_parameter() - du, surface.last_u_parameter() + du];
            face_range_v = [surface.first_v_parameter() - dv, surface.last_v_parameter() + dv];
        }
        let mut t = CurveTessellator {
            discret,
            curve,
            sq_edge_def,
            sq_min_size: sq_edge_def.max(min_size * min_size),
            edge_sq_tol: tolerance * tolerance,
            face_range_u,
            face_range_v,
        };
        t.add_internal_vertices(&edge)?;
        t.split_by_deflection2d(&edge, edge_data, faces)?;
        Ok(t)
    }
    /// BRepMesh_EdgeDiscret::CreateEdgeTessellator(Edge, Orientation, Face, ...): the edge itself where its curves have the
    /// same parameters.
    fn on_side(edge_data: &EdgeData, faces: &[Face], params: &Parameters, min_points_nb: usize) -> Result<Self> {
        let side = edge_data.pcurves.first().filter(|_| !edge_data.same_param);
        Self::new(edge_data, side, faces, params, min_points_nb)
    }
    /// addInternalVertices: those that lie on the edge without splitting it.
    fn add_internal_vertices(&mut self, edge: &Edge) -> Result<()> {
        for v in Explorer::new(edge, ShapeEnum::Vertex, ShapeEnum::Shape) {
            let v = Vertex::from_shape_unchecked(v);
            if v.orientation() == Orientation::Internal {
                self.discret.add_point(&bt::pnt(&v), bt::parameter(&v, edge)?, true);
            }
        }
        Ok(())
    }
    /// splitByDeflection2d: more points where the straight line in the parameters of a face leaves the edge.
    fn split_by_deflection2d(&mut self, edge: &Edge, edge_data: &EdgeData, faces: &[Face]) -> Result<()> {
        let nodes_nb = self.discret.nb_points();
        if edge_data.is_free() || !edge_data.same_param || !edge_data.same_range || nodes_nb < 2 {
            return Ok(());
        }
        for pcurve in &edge_data.pcurves {
            let face = &faces[pcurve.face_idx];
            let (Some(surface), _) = bt::surface(face) else { continue };
            if matches!(*surface, Surface::Plane(_)) {
                continue;
            }
            let (Some(curve2d), ..) = bt::curve_on_surface(&edge.oriented(pcurve.orientation), face) else { continue };
            // (Only the first ones, as many as there were at the start.)
            let params: Vec<f64> = (1..=nodes_nb).map(|i| self.discret.parameter(i)).collect();
            for w in params.windows(2) {
                self.split_segment(&surface, &curve2d, w[0], w[1], 1)?;
            }
        }
        Ok(())
    }
    /// splitSegment
    fn split_segment(&mut self, surface: &HSurface, curve2d: &HCurve2d, first: f64, last: f64, nb_iter: i32) -> Result<()> {
        if nb_iter > 10 || (last - first).abs() < 2.0 * precision::p_confusion() {
            return Ok(());
        }
        if curve2d.first_parameter() - first > precision::p_confusion()
            || last - curve2d.last_parameter() > precision::p_confusion()
        {
            return Ok(());
        }
        let (uv_f, uv_l) = (curve2d.d0(first)?, curve2d.d0(last)?);
        let (p_f, p_l) = (surface.d0(uv_f.x(), uv_f.y())?, surface.d0(uv_l.x(), uv_l.y())?);
        if p_f.square_distance(&p_l) < self.sq_min_size {
            return Ok(());
        }
        let uv_m = uv_f.xy().added(uv_l.xy()).multiplied(0.5);
        let mid = surface.d0(uv_m.x(), uv_m.y())?;
        let vec1 = mid.xyz().subtracted(p_f.xyz());
        if vec1.square_modulus() < self.sq_min_size {
            return Ok(());
        }
        let mut chord = p_l.xyz().subtracted(p_f.xyz());
        chord.normalize()?;
        let dist = vec1.subtracted(chord.multiplied(vec1.dot(chord)));
        if dist.square_modulus() < self.sq_edge_def {
            return Ok(());
        }
        let mid_param = (first + last) * 0.5;
        self.discret.add_point(&self.curve.d0(mid_param)?, mid_param, false);
        self.split_segment(surface, curve2d, first, mid_param, nb_iter + 1)?;
        self.split_segment(surface, curve2d, mid_param, last, nb_iter + 1)
    }
}

impl Tessellator for CurveTessellator {
    fn points_nb(&self) -> usize {
        self.discret.nb_points() as usize
    }
    fn value(&mut self, index: usize) -> Result<(Pnt, f64, bool)> {
        let (p, t) = (self.discret.value(index as i32), self.discret.parameter(index as i32));
        let Some(curve) = self.curve.curve_on_surface() else { return Ok((p, t, true)) };
        let (Some(surface), Some(curve2d)) = (curve.get_surface(), curve.get_curve()) else { return Ok((p, t, true)) };
        // A point outside of the surface's range has to lie on the surface nevertheless.
        if !matches!(surface.get_type()?, SurfaceType::BSplineSurface | SurfaceType::BezierSurface | SurfaceType::OtherSurface)
            || surface.is_u_periodic()?
            || surface.is_v_periodic()?
        {
            return Ok((p, t, true));
        }
        let uv = curve2d.d0(t)?;
        let ([u0, u1], [v0, v1]) = (self.face_range_u, self.face_range_v);
        if uv.x() > u0 && uv.x() < u1 && uv.y() > v0 && uv.y() < v1 {
            return Ok((p, t, true));
        }
        let on_surface = surface.d0(uv.x(), uv.y())?;
        Ok((p, t, p.square_distance(&on_surface) < self.edge_sq_tol))
    }
}

/// BRepMesh_EdgeParameterProvider: the parameters of the points of an edge on its curve on a face.
struct EdgeParameterProvider {
    parameters: Vec<f64>,
    is_same_param: bool,
    first_param: f64,
    old_first_param: f64,
    scale: f64,
    cur_param: f64,
    found_param: f64,
    curve: AdCurve,
}

impl EdgeParameterProvider {
    fn new(edge_data: &EdgeData, orientation: Orientation, face: &Face, parameters: Vec<f64>) -> Result<Self> {
        let curve = BRepAdaptorCurve::on_face(&edge_data.edge.oriented(orientation), face)?;
        let (first, last) = (curve.first_parameter(), curve.last_parameter());
        let (old_first, old_last) = match (parameters.first(), parameters.last()) {
            (Some(&a), Some(&b)) => (a, b),
            _ => (first, last),
        };
        // Between the range of the curve and the one of the parameters.
        let scale = if (old_first != first || old_last != last) && old_first != old_last {
            (last - first) / (old_last - old_first)
        } else {
            1.0
        };
        Ok(EdgeParameterProvider {
            parameters,
            is_same_param: edge_data.same_param,
            first_param: first,
            old_first_param: old_first,
            scale,
            cur_param: first,
            found_param: first,
            curve: AdCurve::new(adaptor(curve))?,
        })
    }
    /// Parameter: the one with that place, or where the curves have different ones, the one near to it whose point is
    /// nearest to `p`. To be asked for in the order of the points.
    fn parameter(&mut self, index: usize, p: &Pnt) -> Result<f64> {
        let param = self.parameters[index];
        if self.is_same_param {
            return Ok(param);
        }
        let prev_param = self.cur_param;
        self.cur_param = self.first_param + self.scale * (param - self.old_first_param);
        let prev_found = self.found_param;
        self.found_param += self.cur_param - prev_param;
        let c = self.curve.adaptor();
        let (first, last) = (c.first_parameter(), c.last_parameter());
        let mut projector = LocateExtPC::initialize(&self.curve, first, last, precision::p_confusion())?;
        projector.perform(p, self.found_param)?;
        if projector.is_done() {
            let found = projector.point()?.parameter();
            // Not where that would go back behind the last one, as a period may do.
            if (prev_found < self.found_param && prev_found < found) || (prev_found > self.found_param && prev_found > found) {
                self.found_param = found;
            }
        }
        Ok(self.found_param)
    }
    /// GetPCurve()->D0
    fn point_2d(&self, t: f64) -> Result<Pnt2d> {
        let curve = match self.curve.adaptor() {
            CurveAdaptor::BRep(c) => c.curve_on_surface().and_then(|c| c.get_curve()),
            _ => None,
        };
        Ok(curve.ok_or(Error::Failure("BRepMesh_EdgeParameterProvider: no curve on the face"))?.d0(t)?)
    }
}

/// BRepMesh_EdgeTessellationExtractor: the points that the edge has on a triangulation of a face.
pub struct EdgeTessellationExtractor {
    triangulation: HTriangulation,
    polygon: Arc<PolygonOnTriangulation>,
    location: Location,
    provider: EdgeParameterProvider,
}

impl EdgeTessellationExtractor {
    pub fn new(edge_data: &EdgeData, face: &Face) -> Result<Self> {
        let (triangulation, location) = bt::triangulation(face);
        let polygon = bt::polygon_on_triangulation(&edge_data.edge, triangulation.as_ref(), &location);
        let (Some(triangulation), Some(polygon)) = (triangulation, polygon) else {
            return Err(Error::Failure("BRepMesh_EdgeTessellationExtractor: no polygon"));
        };
        let provider = EdgeParameterProvider::new(edge_data, Orientation::Forward, face, polygon.parameters.clone())?;
        Ok(EdgeTessellationExtractor { triangulation, polygon, location, provider })
    }
}

impl Tessellator for EdgeTessellationExtractor {
    fn points_nb(&self) -> usize {
        self.polygon.nodes.len()
    }
    fn value(&mut self, index: usize) -> Result<(Pnt, f64, bool)> {
        let node = self.triangulation.read().node(self.polygon.nodes[index - 1]);
        let node = node.ok_or(Error::OutOfRange("BRepMesh_EdgeTessellationExtractor::Value"))?;
        let p = use_location(&node, &self.location);
        Ok((p, self.provider.parameter(index - 1, &p)?, true))
    }
}

/// BRepMesh_EdgeDiscret::Tessellate3d: the points of the tessellator into the edge's curve. Without `update_ends` between
/// the two that are there.
pub fn tessellate_3d(edge_data: &mut EdgeData, tessellator: &mut dyn Tessellator, update_ends: bool) -> Result<()> {
    let (first, last) = top_exp::vertices(&edge_data.edge, false);
    if first.is_null() || last.is_null() {
        return Ok(());
    }
    if update_ends {
        let (_, t, _) = tessellator.value(1)?;
        edge_data.curve.add_point(bt::pnt(&first), t);
    }
    if !edge_data.degenerated {
        for i in 2..tessellator.points_nb() {
            let (p, t, is_ok) = tessellator.value(i)?;
            if !is_ok {
                continue;
            }
            if update_ends {
                edge_data.curve.add_point(p, t);
            } else {
                edge_data.curve.insert_point(edge_data.curve.len().saturating_sub(1), p, t);
            }
        }
    }
    if update_ends {
        let (_, t, _) = tessellator.value(tessellator.points_nb())?;
        edge_data.curve.add_point(bt::pnt(&last), t);
    }
    Ok(())
}

/// BRepMesh_EdgeDiscret::Tessellate2d: the points of the edge's curve into its pcurves.
pub fn tessellate_2d(edge_data: &mut EdgeData, faces: &[Face], update_ends: bool) -> Result<()> {
    let nb = edge_data.curve.len();
    for i in 0..edge_data.pcurves.len() {
        let side = &edge_data.pcurves[i];
        let mut provider =
            EdgeParameterProvider::new(edge_data, side.orientation, &faces[side.face_idx], edge_data.curve.parameters.clone())?;
        for k in if update_ends { 0..nb } else { 1..nb.saturating_sub(1) } {
            let t = provider.parameter(k, &edge_data.curve.points[k])?;
            let p = provider.point_2d(t)?;
            let side = &mut edge_data.pcurves[i];
            if update_ends {
                side.add_point(p, t);
            } else {
                side.insert_point(side.len().saturating_sub(1), p, t);
            }
        }
    }
    Ok(())
}

/// checkExistingPolygonAndUpdateStatus: the deflection of the polygon that the edge has on the face, if that will do.
fn check_existing_polygon(edge_data: &mut EdgeData, face: &Face, params: &Parameters) -> Option<f64> {
    let (triangulation, location) = bt::triangulation(face);
    let polygon = bt::polygon_on_triangulation(&edge_data.edge, Some(&triangulation?), &location)?;
    if polygon.has_parameters() && is_consistent(polygon.deflection, edge_data.deflection, params.allow_quality_decrease) {
        return Some(polygon.deflection);
    }
    edge_data.set_status(STATUS_OUTDATED);
    None
}

/// BRepMesh_EdgeDiscret::process without its try
fn try_discretize_edge(edge_data: &mut EdgeData, faces: &[Face], max_size: f64, params: &Parameters) -> Result<()> {
    compute_edge_deflection(edge_data, max_size, params)?;
    if edge_data.is_free() {
        if let (Some(polygon), _) = bt::polygon3d(&edge_data.edge) {
            if polygon.has_parameters() && is_consistent(polygon.deflection, edge_data.deflection, params.allow_quality_decrease) {
                edge_data.set_status(STATUS_REUSED);
                return Ok(());
            }
            edge_data.set_status(STATUS_OUTDATED);
        }
        let mut tessellator = CurveTessellator::new(edge_data, None, faces, params, 2)?;
        return tessellate_3d(edge_data, &mut tessellator, true);
    }
    // The finest of the polygons that the edge has on its faces.
    let (mut min_deflection, mut min_face) = (f64::MAX, None);
    for i in 0..edge_data.pcurves.len() {
        let face_idx = edge_data.pcurves[i].face_idx;
        if let Some(d) = check_existing_polygon(edge_data, &faces[face_idx], params) {
            if d < min_deflection {
                min_deflection = d;
                min_face = Some(face_idx);
            }
        }
        check_and_update_flags(edge_data, &faces[face_idx])?;
    }
    let mut tessellator: Box<dyn Tessellator> = match min_face {
        Some(face_idx) => {
            edge_data.deflection = min_deflection;
            Box::new(EdgeTessellationExtractor::new(edge_data, &faces[face_idx])?)
        }
        None => Box::new(CurveTessellator::on_side(edge_data, faces, params, 2)?),
    };
    tessellate_3d(edge_data, &mut *tessellator, true)?;
    tessellate_2d(edge_data, faces, true)
}

/// BRepMesh_EdgeDiscret::performInternal. An edge reads the faces and writes only to itself, so the edges can be done at
/// the same time.
pub fn discretize_edges(model: &mut ModelData, params: &Parameters) -> bool {
    let faces = model.topo_faces();
    let ModelData { edges, max_size, .. } = model;
    let (faces, max_size): (&[Face], f64) = (&faces, *max_size);
    occt_parallel::map_mut(params.in_parallel, false, edges, &mut (), || (), |_, _, edge| {
        if try_discretize_edge(edge, faces, max_size, params).is_err() {
            edge.set_status(STATUS_FAILURE);
        }
    });
    true
}

/// The EdgeAmplifier of BRepMesh_ModelHealer: a third of the deflection, and new points between the ends of the edge.
/// `has_short_wire`: it is on a face whose outer wire has no more than two edges.
pub(crate) fn amplify_edge(edge_data: &mut EdgeData, has_short_wire: bool, faces: &[Face], params: &Parameters) -> Result<()> {
    let points_nb = edge_data.curve.len() + has_short_wire as usize;
    edge_data.clear(true);
    edge_data.deflection = (edge_data.deflection / 3.0).max(precision::confusion());
    let mut tessellator = CurveTessellator::on_side(edge_data, faces, params, points_nb)?;
    tessellate_3d(edge_data, &mut tessellator, false)?;
    tessellate_2d(edge_data, faces, false)
}

/// More points on an edge: each by the number of the point before it, and the part of the way to the next one. Points that
/// would fall together are one. `false`: the edge is a straight line on its surfaces too, or there is no room.
pub(crate) fn insert_points(edge_data: &mut EdgeData, places: &[(usize, f64)], faces: &[Face]) -> Result<bool> {
    let curve = BRepAdaptorCurve::new(&edge_data.edge)?;
    let is_line = |s: &PCurveData| {
        let on_face = bt::curve_on_surface(&edge_data.edge.oriented(s.orientation), &faces[s.face_idx]).0;
        on_face.is_some_and(|c| matches!(*c, occt_geom::geom2d::Curve2d::Line(_)))
    };
    if curve.get_type() == CurveType::Line && edge_data.pcurves.iter().all(is_line) {
        return Ok(false);
    }
    let (points, given) = (edge_data.curve.points.clone(), edge_data.curve.parameters.clone());
    let mut places = places.to_vec();
    places.sort_by(|a, b| a.0.cmp(&b.0).then(a.1.total_cmp(&b.1)));
    let mut new: Vec<(usize, f64, Pnt)> = Vec::new();
    for (at, part) in places {
        let t = given[at] + part * (given[at + 1] - given[at]);
        let last = new.last().filter(|n| n.0 == at).map_or(given[at], |n| n.1);
        if (t - last).abs() < 0.1 * (given[at + 1] - given[at]).abs() {
            continue;
        }
        let p = curve.d0(t)?;
        if p.distance(&points[at]).min(p.distance(&points[at + 1])) > 10.0 * precision::confusion() {
            new.push((at, t, p));
        }
    }
    for (k, &(at, t, p)) in new.iter().enumerate() {
        edge_data.curve.insert_point(at + 1 + k, p, t);
    }
    // (The provider wants the points in their order.)
    for i in 0..edge_data.pcurves.len() {
        let side = &edge_data.pcurves[i];
        let mut provider =
            EdgeParameterProvider::new(edge_data, side.orientation, &faces[side.face_idx], edge_data.curve.parameters.clone())?;
        let mut added = new.iter().enumerate().map(|(k, n)| n.0 + 1 + k).peekable();
        for k in 0..edge_data.curve.len() {
            let t = provider.parameter(k, &edge_data.curve.points[k])?;
            if added.next_if_eq(&k).is_some() {
                let p = provider.point_2d(t)?;
                edge_data.pcurves[i].insert_point(k, p, t);
            }
        }
    }
    Ok(!new.is_empty())
}
