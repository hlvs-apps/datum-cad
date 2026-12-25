// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepOffset_SimpleOffset.{hxx,cxx}`: moves each face along its normal and keeps the topology. Nothing is intersected.

use std::collections::HashMap;
use std::sync::Arc;

use occt_bop::OrientedShapeKey;
use occt_brepadaptor::{CurveAdaptor, CurveOnSurface};
use occt_brepbuilder::MakeEdge;
use occt_brepbuilder2::brep_lib::build_curves3d;
use occt_brepbuilder2::modifier::{Modification, NewSurface};
use occt_check::validate_edge::ValidateEdge;
use occt_geom::geom2d::HCurve2d;
use occt_geom::{Geom2dAdaptorCurve, GeomAdaptorCurve, GeomAdaptorSurface, GeomCurve, HCurve, HSurface};
use occt_gp::{Pnt, XYZ};
use occt_topo::brep::{tool as bt, Continuity};
use occt_topo::{
    top_exp, topods, Edge, Explorer, Face, IndexedDataMapOfShapeListOfShape, Location, Orientation, Shape, ShapeEnum,
    Vertex,
};

use crate::brep_offset;
use crate::error::{Error, Result};

#[derive(Clone)]
struct NewFaceData {
    offset_s: HSurface,
    l: Location,
    tol: f64,
    rev_wires: bool,
    rev_face: bool,
}

#[derive(Clone)]
struct NewEdgeData {
    offset_c: Option<HCurve>,
    l: Location,
    tol: f64,
}

#[derive(Clone, Copy)]
struct NewVertexData {
    p: Pnt,
    tol: f64,
}

/// `BRepOffset_SimpleOffset`. The maps tell orientations apart, as those of C++ do: an edge is found the way round in
/// which the shape has it first.
pub struct SimpleOffset {
    face_info: HashMap<OrientedShapeKey, NewFaceData>,
    edge_info: HashMap<OrientedShapeKey, NewEdgeData>,
    vertex_info: HashMap<OrientedShapeKey, NewVertexData>,
    offset_value: f64,
    tolerance: f64,
}

fn key(s: &Shape) -> OrientedShapeKey {
    OrientedShapeKey(s.clone())
}

impl SimpleOffset {
    /// `the_tolerance`: how close the poles of one side of a B-spline surface have to be to count as one point.
    pub fn new(the_input_shape: &Shape, the_offset_value: f64, the_tolerance: f64) -> Result<Self> {
        let mut s = Self {
            face_info: HashMap::new(),
            edge_info: HashMap::new(),
            vertex_info: HashMap::new(),
            offset_value: the_offset_value,
            tolerance: the_tolerance,
        };
        s.fill_offset_data(the_input_shape)?;
        Ok(s)
    }

    /// `BRepOffset_SimpleOffset::FillOffsetData`
    fn fill_offset_data(&mut self, the_shape: &Shape) -> Result<()> {
        for f in Explorer::find(the_shape, ShapeEnum::Face) {
            self.fill_face_data(&topods::face(&f)?)?;
        }
        let mut edge_face_map = IndexedDataMapOfShapeListOfShape::new();
        top_exp::map_shapes_and_ancestors(the_shape, ShapeEnum::Edge, ShapeEnum::Face, &mut edge_face_map);
        for (e, faces) in edge_face_map.iter() {
            self.fill_edge_data(&topods::edge(e)?, faces)?;
        }
        let mut vertex_edge_map = IndexedDataMapOfShapeListOfShape::new();
        top_exp::map_shapes_and_ancestors(the_shape, ShapeEnum::Vertex, ShapeEnum::Edge, &mut vertex_edge_map);
        for (v, edges) in vertex_edge_map.iter() {
            self.fill_vertex_data(&topods::vertex(v)?, edges)?;
        }
        Ok(())
    }

    /// `BRepOffset_SimpleOffset::FillFaceData`
    fn fill_face_data(&mut self, the_face: &Face) -> Result<()> {
        // The surface takes the location of the face, the new face has none.
        let s = bt::surface_transformed(the_face)?.ok_or(Error::NullObject("BRepOffset_SimpleOffset::FillFaceData"))?;
        let s = brep_offset::collapse_singularities(&s, the_face, self.tolerance);
        let mult = if the_face.orientation() == Orientation::Reversed { -1.0 } else { 1.0 };
        let (offset_s, _status) = brep_offset::surface(&s, mult * self.offset_value, true)?;
        let nfd = NewFaceData {
            offset_s,
            l: Location::default(),
            tol: bt::tolerance_face(the_face),
            rev_wires: false,
            rev_face: false,
        };
        self.face_info.insert(key(the_face), nfd);
        Ok(())
    }

    /// `BRepOffset_SimpleOffset::FillEdgeData`
    fn fill_edge_data(&mut self, the_edge: &Edge, faces_list: &[Shape]) -> Result<()> {
        let null = || Error::NullObject("BRepOffset_SimpleOffset::FillEdgeData");
        let Some(first) = faces_list.first() else {
            return Ok(());
        };
        let Some(nfd) = self.face_info.get(&key(first)) else {
            return Ok(());
        };
        // The curve in space is made from the pcurve on the first face.
        let (c2d, f, l, _) = bt::curve_on_surface(the_edge, &topods::face(first)?);
        let edge_maker = MakeEdge::pcurve_params(&c2d.ok_or_else(null)?, &nfd.offset_s, f, l)?;
        let new_edge = edge_maker.edge()?;
        let tol = bt::max_tolerance(the_edge, ShapeEnum::Vertex);
        build_curves3d(new_edge, tol, Continuity::C1, 14, 0)?;
        let (offset_c, loc, _, _) = bt::curve(new_edge);

        // How far it is from the curves on the other faces.
        let mut edge_tol = 0.0;
        if let Some(offset_c) = &offset_c {
            for x in faces_list {
                let Some(nfd) = self.face_info.get(&key(x)) else {
                    continue;
                };
                let (c2d_new, f, l, _) = bt::curve_on_surface(the_edge, &topods::face(x)?);
                let h_curve2d = Geom2dAdaptorCurve::with_bounds(&c2d_new.ok_or_else(null)?, f, l)?;
                let h_surface = GeomAdaptorSurface::new(&nfd.offset_s)?;
                let curve_on_surf = CurveOnSurface::new(h_curve2d.into(), h_surface.into())?;
                let curve3d = CurveAdaptor::Geom(GeomAdaptorCurve::with_bounds(offset_c, f, l)?);
                let mut validate_edge = ValidateEdge::new(&curve3d, &curve_on_surf, true);
                validate_edge.process()?;
                if validate_edge.is_done() {
                    edge_tol = f64::max(edge_tol, validate_edge.get_max_distance());
                }
            }
        }
        let ned = NewEdgeData { offset_c, l: loc, tol: f64::max(bt::tolerance_edge(new_edge), edge_tol) };
        self.edge_info.insert(key(the_edge), ned);
        Ok(())
    }

    /// `BRepOffset_SimpleOffset::FillVertexData`: the vertex goes to the middle of the ends of its edges.
    fn fill_vertex_data(&mut self, the_vertex: &Vertex, edges_list: &[Shape]) -> Result<()> {
        if edges_list.is_empty() {
            return Ok(());
        }
        let curr_pnt = bt::try_pnt(the_vertex)?;
        let mut offset_points: Vec<Pnt> = Vec::new();
        let mut max_edge_tol = 0.0;
        for x in edges_list {
            let Some(ned) = self.edge_info.get(&key(x)) else {
                continue;
            };
            let edge = topods::edge(x)?;
            let (Some(c3d), f, l) = bt::curve_transformed(&edge)? else {
                continue;
            };
            let sq_dist_f = c3d.value(f)?.square_distance(&curr_pnt);
            let sq_dist_l = c3d.value(l)?.square_distance(&curr_pnt);
            let (min_param, max_param) = if sq_dist_l < sq_dist_f { (l, f) } else { (f, l) };
            let offset_c = ned.offset_c.as_ref();
            let offset_c = offset_c.ok_or(Error::NullObject("BRepOffset_SimpleOffset::FillVertexData"))?;
            offset_points.push(offset_c.value(min_param)?);
            let (v1, v2) = top_exp::vertices(&edge, false);
            if v1.is_same(&v2) {
                offset_points.push(offset_c.value(max_param)?);
            }
            max_edge_tol = f64::max(max_edge_tol, ned.tol);
        }
        let mut center = XYZ::default();
        for p in &offset_points {
            center += p.xyz();
        }
        let center = Pnt::from_xyz(center.divided(offset_points.len() as f64));
        let mut sq_max_dist = 0.0;
        for p in &offset_points {
            let sq_dist = center.square_distance(p);
            if sq_dist > sq_max_dist {
                sq_max_dist = sq_dist;
            }
        }
        let res_tol = f64::max(max_edge_tol, sq_max_dist.sqrt());
        let mult_coeff = 1.001;
        self.vertex_info.insert(key(the_vertex), NewVertexData { p: center, tol: res_tol * mult_coeff });
        Ok(())
    }
}

impl Modification for SimpleOffset {
    fn new_surface(&self, f: &Face) -> occt_brepbuilder2::Result<Option<NewSurface>> {
        Ok(self.face_info.get(&key(f)).map(|nfd| NewSurface {
            surface: Some(nfd.offset_s.clone()),
            loc: nfd.l.clone(),
            tol: nfd.tol,
            rev_wires: nfd.rev_wires,
            rev_face: nfd.rev_face,
        }))
    }

    fn new_curve(&self, e: &Edge) -> occt_brepbuilder2::Result<Option<(Option<HCurve>, Location, f64)>> {
        Ok(self.edge_info.get(&key(e)).map(|ned| (ned.offset_c.clone(), ned.l.clone(), ned.tol)))
    }

    fn new_point(&self, v: &Vertex) -> occt_brepbuilder2::Result<Option<(Pnt, f64)>> {
        Ok(self.vertex_info.get(&key(v)).map(|nvd| (nvd.p, nvd.tol)))
    }

    /// The pcurve stays.
    fn new_curve2d(
        &self,
        e: &Edge,
        f: &Face,
        _new_e: &Edge,
        _new_f: Option<&Face>,
    ) -> occt_brepbuilder2::Result<Option<(Option<HCurve2d>, f64)>> {
        let tol = self.edge_info.get(&key(e)).map_or_else(|| bt::tolerance_edge(e), |ned| ned.tol);
        let (c2d, _, _, stored) = bt::curve_on_surface(e, f);
        // On a plane without a stored pcurve C++ computes a new curve each time, here two faces could share one.
        let c2d = if stored { c2d } else { c2d.map(|c| Arc::new(c.as_ref().clone())) };
        Ok(Some((c2d, tol)))
    }

    /// The parameter stays.
    fn new_parameter(&self, v: &Vertex, e: &Edge) -> occt_brepbuilder2::Result<Option<(f64, f64)>> {
        let p = bt::parameter(v, e)?;
        let tol = self.vertex_info.get(&key(v)).map_or_else(|| bt::try_tolerance_vertex(v), |nvd| Ok(nvd.tol))?;
        Ok(Some((p, tol)))
    }

    fn continuity(
        &self,
        e: &Edge,
        f1: &Face,
        f2: &Face,
        _new_e: &Edge,
        _new_f1: &Face,
        _new_f2: &Face,
    ) -> occt_brepbuilder2::Result<Continuity> {
        Ok(bt::continuity_faces(e, f1, f2))
    }
}
