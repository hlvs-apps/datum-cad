// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `ChFi3d_Builder_1.cxx`.

use std::f64::consts::PI;
use std::rc::Rc;
use std::sync::Arc;

use occt_blend::chfids::{ChFiDSMap, ChFiDSStripeMap, ErrorStatus, HSpine, HStripe, State as ChFiDSState};
use occt_brepadaptor::{BRepAdaptorCurve, BRepAdaptorSurface};
use occt_brepbuilder::MakeEdge;
use occt_convert::geom_convert::CompCurveToBSplineCurve;
use occt_convert::ParameterisationType;
use occt_extrema::ExtPC;
use occt_geom::geom2d::GeomCurve2d;
use occt_geom::{
    Curve, GeomAdaptorCurve, GeomCurve, HCurve, HSurface, OffsetSurface, RectangularTrimmedSurface,
    Shape as GeomAbsShape, Surface,
};
use occt_geomint::IntSS;
use occt_gp::{precision, Dir, Pnt, Vec3};
use occt_topo::brep::tool as brep_tool;
use occt_topo::{
    top_exp, topods, Edge, Face, IndexedDataMapOfShape, IndexedDataMapOfShapeListOfShape, MapOfShape, Orientation,
    Shape, ShapeEnum, Vertex,
};
use occt_topopebrep::ds::{BuildTool, HDataStructure};
use occt_topopebrep::maps::IndexedMapOfOrientedShape;
use occt_topopebrep::tool::{GeomTool, OutCurveType};
use occt_topopebrep::{HBuilder, Handle};

use super::builder::bind;
use super::builder_0::{conexfaces, edge_state};
use super::ch_fi3d::{define_connect_type, is_tangent_faces};
use super::unchecked::angle;
use super::{Builder, BuilderKind};
use crate::error::{Error, Result};

/// `mkbuildtool`: only the 3D curves are made, as polygons; nothing is overwritten or moved.
fn mkbuildtool() -> BuildTool {
    let mut bt = BuildTool::new(&GeomTool::new(OutCurveType::BSpline1, true, false, false));
    bt.set_over_write(false);
    bt.set_translate(false);
    bt
}

impl Builder {
    /// `ChFi3d_Builder(S, Ta)`.
    pub(crate) fn new(s: &Shape, ta: f64, kind: BuilderKind) -> Self {
        let map = |t1, t2| {
            let mut m = ChFiDSMap::new();
            m.fill(s, t1, t2);
            m
        };
        let mut b = Self {
            kind,
            tolappangle: 0.0,
            tolesp: 0.0,
            tol2d: 0.0,
            tolapp3d: 0.0,
            tolapp2d: 0.0,
            fleche: 0.0,
            my_conti: GeomAbsShape::C1,
            my_ef_map: map(ShapeEnum::Edge, ShapeEnum::Face),
            my_eso_map: map(ShapeEnum::Edge, ShapeEnum::Solid),
            my_esh_map: map(ShapeEnum::Edge, ShapeEnum::Shell),
            my_vf_map: map(ShapeEnum::Vertex, ShapeEnum::Face),
            my_ve_map: map(ShapeEnum::Vertex, ShapeEnum::Edge),
            my_ds: HDataStructure::new(),
            my_coup: HBuilder::new(&mkbuildtool()),
            my_list_stripe: Vec::new(),
            my_v_data_map: ChFiDSStripeMap::new(),
            my_regul: Vec::new(),
            badstripes: Vec::new(),
            badvertices: Vec::new(),
            my_evi_map: IndexedDataMapOfShape::new(),
            my_edge_first_face: IndexedDataMapOfShape::new(),
            done: false,
            hasresult: false,
            my_shape: s.clone(),
            angular: 0.0,
            my_generated: Vec::new(),
            my_shape_result: Shape::default(),
            bad_shape: Shape::default(),
            repaired: false,
        };
        b.set_params(ta, 1.0e-4, 1.0e-5, 1.0e-4, 1.0e-5, 1.0e-3);
        b.set_continuity(GeomAbsShape::C1, ta);
        b
    }

    /// `SetParams(Tang, Tesp, T2d, TApp3d, TolApp2d, Fleche)`.
    pub fn set_params(&mut self, tang: f64, tesp: f64, t2d: f64, tapp3d: f64, tolapp2d: f64, fleche: f64) {
        self.angular = tang;
        self.tolesp = tesp;
        self.tol2d = t2d;
        self.tolapp3d = tapp3d;
        self.tolapp2d = tolapp2d;
        self.fleche = fleche;
    }

    /// `SetContinuity(InternalContinuity, AngularTolerance)`.
    pub fn set_continuity(&mut self, internal_continuity: GeomAbsShape, angular_tolerance: f64) {
        self.my_conti = internal_continuity;
        self.tolappangle = angular_tolerance;
    }

    /// `myDS`.
    pub(crate) fn hds(&self) -> Rc<HDataStructure> {
        Rc::clone(&self.my_ds)
    }

    /// `IsDone()`.
    pub fn is_done(&self) -> bool {
        self.done
    }

    /// `Shape()`.
    pub fn shape(&self) -> Result<&Shape> {
        if !self.done {
            return Err(Error::NoSuchObject("ChFi3d_Builder::Shape() - no result"));
        }
        Ok(&self.my_shape_result)
    }

    /// `NbFaultyContours()`.
    pub fn nb_faulty_contours(&self) -> i32 {
        self.badstripes.len() as i32
    }

    /// `FaultyContour(I)`: the index of the I-th contour that failed, 0 when there is none.
    pub fn faulty_contour(&self, i: i32) -> i32 {
        let st = at(&self.badstripes, i);
        let k = st.and_then(|st| self.my_list_stripe.iter().position(|x| Handle::is_same(x, st)));
        k.map_or(0, |k| k as i32 + 1)
    }

    /// `NbComputedSurfaces(IC)`.
    pub fn nb_computed_surfaces(&self, ic: i32) -> i32 {
        match at(&self.my_list_stripe, ic).map(|st| st.get()) {
            Some(st) if st.spine().is_some() => st.set_of_surf_data().len() as i32,
            _ => 0,
        }
    }

    /// `ComputedSurface(IC, IS)`.
    pub fn computed_surface(&self, ic: i32, is: i32) -> Result<Option<HSurface>> {
        let st = at(&self.my_list_stripe, ic).ok_or(NO_CONTOUR)?.get();
        let sd = at(st.set_of_surf_data(), is).ok_or(Error::OutOfRange("ChFi3d_Builder::ComputedSurface"))?;
        Ok(self.my_ds.surface(sd.get().surf()).surface().cloned())
    }

    /// `NbFaultyVertices()`.
    pub fn nb_faulty_vertices(&self) -> i32 {
        self.badvertices.len() as i32
    }

    /// `FaultyVertex(IV)`: a null vertex when there is none.
    pub fn faulty_vertex(&self, iv: i32) -> Result<Vertex> {
        Ok(at(&self.badvertices, iv).map(topods::vertex).transpose()?.unwrap_or_default())
    }

    /// `HasResult()`.
    pub fn has_result(&self) -> bool {
        self.hasresult
    }

    /// `BadShape()`.
    pub fn bad_shape(&self) -> Result<&Shape> {
        if !self.hasresult {
            return Err(Error::NoSuchObject("ChFi3d_Builder::BadShape() - no result"));
        }
        Ok(&self.bad_shape)
    }

    /// `StripeStatus(IC)`.
    pub fn stripe_status(&self, ic: i32) -> Result<ErrorStatus> {
        Ok(self.spine_at(ic).ok_or(NO_CONTOUR)?.get().error_status())
    }

    /// `Builder()`: the builder of the topology.
    pub fn builder(&self) -> &HBuilder {
        &self.my_coup
    }

    /// The guideline of the contour with an index from 1.
    fn spine_at(&self, ic: i32) -> Option<HSpine> {
        at(&self.my_list_stripe, ic).and_then(|st| st.get().spine().cloned())
    }

    /// `Remove(E)`: forgets the contour that holds the edge.
    pub fn remove(&mut self, e: &Edge) {
        let holds = |st: &HStripe| st.get().spine().is_some_and(|sp| sp.get().index_of_edge(e) != 0);
        if let Some(i) = self.my_list_stripe.iter().position(holds) {
            self.my_list_stripe.remove(i);
        }
    }

    /// `Value(I)`: the guideline of a contour.
    pub fn value(&self, i: i32) -> Result<HSpine> {
        self.spine_at(i).ok_or(NO_CONTOUR)
    }

    /// `NbElements()`: the number of contours.
    pub fn nb_elements(&self) -> i32 {
        self.my_list_stripe.iter().take_while(|st| st.get().spine().is_some()).count() as i32
    }

    /// `Contains(E)`: the index of the contour that holds the edge, 0 when there is none.
    pub fn contains(&self, e: &Edge) -> i32 {
        self.contains_in_spine(e).0
    }

    /// `Contains(E, IndexInSpine)`: the index of the contour and that of the edge in it.
    pub fn contains_in_spine(&self, e: &Edge) -> (i32, i32) {
        for (st, i) in self.my_list_stripe.iter().zip(1..) {
            let Some(j) = st.get().spine().map(|sp| sp.get().index_of_edge(e)) else { break };
            if j != 0 {
                return (i, j);
            }
        }
        (0, 0)
    }

    /// `Length(IC)`: -1 when there is no such contour.
    pub fn length(&self, ic: i32) -> Result<f64> {
        if ic > self.nb_elements() {
            return Ok(-1.0);
        }
        let sp = self.value(ic)?.get();
        Ok(sp.last_parameter_of(sp.nb_edges())?)
    }

    /// `FirstVertex(IC)`: null when there is no such contour.
    pub fn first_vertex(&self, ic: i32) -> Result<Vertex> {
        if ic > self.nb_elements() {
            return Ok(Vertex::default());
        }
        Ok(self.value(ic)?.get().first_vertex()?)
    }

    /// `LastVertex(IC)`: null when there is no such contour.
    pub fn last_vertex(&self, ic: i32) -> Result<Vertex> {
        if ic > self.nb_elements() {
            return Ok(Vertex::default());
        }
        Ok(self.value(ic)?.get().last_vertex()?)
    }

    /// `Abscissa(IC, V)`: -1 when there is no such contour.
    pub fn abscissa(&self, ic: i32, v: &Vertex) -> Result<f64> {
        if ic > self.nb_elements() {
            return Ok(-1.0);
        }
        Ok(self.value(ic)?.get().absc_vertex(v)?)
    }

    /// `RelativeAbscissa(IC, V)`: -1 when there is no such contour.
    pub fn relative_abscissa(&self, ic: i32, v: &Vertex) -> Result<f64> {
        if ic > self.nb_elements() {
            return Ok(-1.0);
        }
        Ok(self.abscissa(ic, v)? / self.length(ic)?)
    }

    /// `Closed(IC)`.
    pub fn closed(&self, ic: i32) -> Result<bool> {
        Ok(ic <= self.nb_elements() && self.value(ic)?.get().is_closed()?)
    }

    /// `ClosedAndTangent(IC)`.
    pub fn closed_and_tangent(&self, ic: i32) -> Result<bool> {
        Ok(ic <= self.nb_elements() && self.value(ic)?.get().is_periodic())
    }
}

const NO_CONTOUR: Error = Error::NoSuchObject("ChFi3d_Builder: no contour with this index");

/// The element with an index from 1.
fn at<T>(l: &[T], i: i32) -> Option<&T> {
    usize::try_from(i).ok().and_then(|i| i.checked_sub(1)).and_then(|i| l.get(i))
}

/// `ReorderFaces`, ChFi3d_Builder_1.cxx line 65: puts the two faces of an edge in the order that goes on from the first
/// face of the edge before it, over the faces around their common vertex.
pub(crate) fn reorder_faces(
    the_f1: &mut Face,
    the_f2: &mut Face,
    the_first_face: &Face,
    the_prev_edge: &Edge,
    the_common_vertex: &Vertex,
    the_e_fmap: &ChFiDSMap,
) -> Result<()> {
    if the_f1.is_same(the_first_face) {
        return Ok(());
    } else if the_f2.is_same(the_first_face) {
        std::mem::swap(the_f1, the_f2);
        return Ok(());
    }

    // Loop until find <theF1> or <theF2>. Each step depends on the edge and face of the last one: with more steps than
    // edges with one of their two faces, it goes in a circle.
    let mut prev_edge = the_prev_edge.clone();
    let mut cur_edge = Edge::default();
    let mut prev_face = the_first_face.clone();
    let mut cur_face = Face::default();
    for _ in 0..=2 * the_e_fmap.extent() {
        let mut vertex_edge_map = IndexedDataMapOfShapeListOfShape::new();
        top_exp::map_shapes_and_ancestors(&prev_face, ShapeEnum::Vertex, ShapeEnum::Edge, &mut vertex_edge_map);
        let edges = vertex_edge_map
            .seek(the_common_vertex)
            .ok_or(Error::NoSuchObject("ReorderFaces: the vertex is not on the face"))?;
        for an_edge in edges {
            if an_edge.is_same(&prev_edge) {
                continue;
            }

            cur_edge = topods::edge(an_edge)?;
            let (Some(first), Some(last)) = ends(the_e_fmap.find_from_key(&cur_edge)?) else {
                return Err(Error::NoSuchObject("ReorderFaces: an edge without a face"));
            };
            cur_face = topods::face(if prev_face.is_same(first) { last } else { first })?;
            if cur_face.is_same(the_f1) {
                return Ok(());
            } else if cur_face.is_same(the_f2) {
                std::mem::swap(the_f1, the_f2);
                return Ok(());
            }
        }

        prev_edge = cur_edge.clone();
        prev_face = cur_face.clone();
    }
    Err(Error::Construction("ReorderFaces: the faces are not around the vertex"))
}

/// The first and the last element.
fn ends<T>(l: &[T]) -> (Option<&T>, Option<&T>) {
    (l.first(), l.last())
}

/// `ConcatCurves`, ChFi3d_Builder_1.cxx line 121: joins the curves that touch each other to B-splines.
pub(crate) fn concat_curves(the_curves: &mut Vec<HCurve>, the_new_curves: &mut Vec<HCurve>) -> Result<()> {
    while !the_curves.is_empty() {
        occt_parallel::tick();
        let mut concat = CompCurveToBSplineCurve::new(ParameterisationType::TgtThetaOver2);
        let mut i = 0;
        while i < the_curves.len() {
            occt_parallel::tick();
            let curve = &the_curves[i];
            if !matches!(**curve, Curve::Trimmed(_) | Curve::BSpline(_) | Curve::Bezier(_)) {
                // The C++ goes on with a null handle.
                return Err(Error::Construction("ConcatCurves: a curve without bounds"));
            }
            if concat.add(curve, 1.0e-5, true, true, 0)? || concat.add(curve, 1.0e-5, false, true, 0)? {
                the_curves.remove(i);
            } else {
                i += 1;
            }
        }
        let new_curve = concat.bspline_curve().ok_or(Error::NotDone("GeomConvert_CompCurveToBSplineCurve"))?;
        the_new_curves.push(Arc::new(Curve::BSpline(new_curve.clone())));
    }
    Ok(())
}

/// The surface of the face, cut at the bounds of the adaptor.
fn trimmed_surface(s: &BRepAdaptorSurface) -> Result<HSurface> {
    let gs = brep_tool::surface_transformed(s.face())?.ok_or(Error::NoSuchObject("MakeOffsetEdge: no surface"))?;
    let (u1, u2) = (s.first_u_parameter(), s.last_u_parameter());
    let (v1, v2) = (s.first_v_parameter(), s.last_v_parameter());
    Ok(Arc::new(Surface::RectangularTrimmed(RectangularTrimmedSurface::new(gs, u1, u2, v1, v2, true, true)?)))
}

/// `MakeOffsetEdge`, ChFi3d_Builder_1.cxx line 148: the edge where the first surface, moved inwards by the distance, cuts
/// the second one. A null edge when they do not meet.
pub(crate) fn make_offset_edge(
    the_edge: &Edge,
    distance: f64,
    s1: &BRepAdaptorSurface,
    s2: &BRepAdaptorSurface,
) -> Result<Edge> {
    let tr_gs1 = trimmed_surface(s1)?;
    let offset = if s1.face().orientation() == Orientation::Reversed { distance } else { -distance };
    let offset_surf = OffsetSurface::new(tr_gs1, offset, false)?;
    let offset_tr_gs1 = Arc::new(match offset_surf.surface()? {
        Some(s) => s,
        None => Surface::Offset(offset_surf),
    });
    let tr_gs2 = trimmed_surface(s2)?;
    let mut intersector = IntSS::new();
    intersector.perform(&offset_tr_gs1, &tr_gs2, precision::confusion(), true, false, false)?;
    if !intersector.is_done() || intersector.nb_lines() == 0 {
        return Ok(Edge::default());
    }

    let mut int_curve = intersector.line(1)?.clone();
    let ba_curve = BRepAdaptorCurve::new(the_edge)?;
    let ends = [ba_curve.d0(ba_curve.first_parameter())?, ba_curve.d0(ba_curve.last_parameter())?];

    if intersector.nb_lines() > 1 {
        let mut curves = Vec::new();
        for i in 1..=intersector.nb_lines() {
            curves.push(intersector.line(i)?.clone());
        }
        let mut new_curves = Vec::new();
        concat_curves(&mut curves, &mut new_curves)?;

        let mut min_dist = f64::MAX;
        let mut imin = 0;
        for (i, c) in new_curves.iter().enumerate() {
            let ga_curve = GeomAdaptorCurve::new(c)?;
            let projector = ExtPC::new(&ends[0], &ga_curve, 1.0e-10)?;
            if !projector.is_done() {
                continue;
            }
            for iext in 1..=projector.nb_ext()? {
                let dist = projector.square_distance(iext)?;
                if dist < min_dist {
                    min_dist = dist;
                    imin = i;
                }
            }
        }
        int_curve = new_curves.swap_remove(imin);
    }

    // Projection of extremities onto <IntCurve>
    let ga_curve = GeomAdaptorCurve::new(&int_curve)?;
    let is_closed = ba_curve.is_closed()?;
    let mut params = [0.0; 2];
    for (param_of_end, end) in params.iter_mut().zip(&ends).take(if is_closed { 1 } else { 2 }) {
        let projector = ExtPC::new(end, &ga_curve, 1.0e-10)?;
        let (dist1, dist2, _, _) = projector.trimmed_square_distances();
        let mut param = [ga_curve.first_parameter(), ga_curve.last_parameter(), 0.0];
        let mut dist = [dist1, dist2, f64::MAX];
        if projector.is_done() && projector.nb_ext()? > 0 {
            let mut imin = 1;
            for i in 2..=projector.nb_ext()? {
                if projector.square_distance(i)? < projector.square_distance(imin)? {
                    imin = i;
                }
            }
            param[2] = projector.point(imin)?.parameter();
            dist[2] = projector.square_distance(imin)?;
        }
        let mut imin = 0;
        for i in 1..3 {
            if dist[i] < dist[imin] {
                imin = i;
            }
        }
        *param_of_end = param[imin];
    }
    if is_closed {
        params[1] = ga_curve.last_parameter(); // temporary
    }
    if params[0] > params[1] {
        let fpnt = int_curve.value(int_curve.first_parameter())?;
        let lpnt = int_curve.value(int_curve.last_parameter())?;
        if fpnt.square_distance(&lpnt) <= precision::square_confusion() {
            params[1] = int_curve.last_parameter();
        } else {
            params = params.map(|p| int_curve.reversed_parameter(p));
            int_curve = Arc::new(int_curve.reversed());
        }
    }
    if is_closed {
        // check the direction of closed curve
        let tangent = ba_curve.d1(ba_curve.first_parameter())?.d1;
        let offset_tangent = int_curve.d1(params[0])?.d1;
        if tangent.dot(&offset_tangent) < 0.0 {
            int_curve = Arc::new(int_curve.reversed());
        }
    }

    Ok(MakeEdge::curve_params(&int_curve, params[0], params[1])?.edge()?.clone())
}

/// `BRepLProp_SLProps`, `IsNormalDefined` and `Normal`: the point of a surface and its normal, `None` where the
/// derivatives are null or parallel.
pub(crate) fn surface_normal(s: &BRepAdaptorSurface, u: f64, v: f64, resolution: f64) -> Result<Option<(Pnt, Dir)>> {
    let d = s.d1(u, v)?;
    Ok(occt_geom::cslib::normal(&d.d1u, &d.d1v, resolution).1.map(|n| (d.p, n)))
}

/// The normal of a face, on the side of its orientation, at the end `v` of its edge.
fn normal_at_end(v: &Vertex, e: &Edge, hs: &BRepAdaptorSurface) -> Result<Option<Vec3>> {
    let f = hs.face().oriented(Orientation::Forward);
    let p = brep_tool::parameter_on_face(v, e, &f)?;
    let pc = brep_tool::curve_on_surface(e, &f).0.ok_or(Error::NoSuchObject("BRep_Tool::CurveOnSurface"))?;
    let uv = pc.value(p)?;
    let Some((_, n)) = surface_normal(hs, uv.x(), uv.y(), 1.0e-9)? else {
        return Ok(None); // It is not known...
    };
    let mut n = Vec3::from_dir(&n);
    if hs.face().orientation() == Orientation::Reversed {
        n.reverse();
    }
    Ok(Some(n))
}

/// `TangentExtremity`, ChFi3d_Builder_1.cxx line 628: are the two faces tangent at the end of an edge?
pub(crate) fn tangent_extremity(
    v: &Vertex,
    e: &Edge,
    hs1: &BRepAdaptorSurface,
    hs2: &BRepAdaptorSurface,
    tang: f64,
) -> Result<bool> {
    let e1 = e.oriented(Orientation::Forward);
    let mut e2 = e1.clone();
    if hs1.face().is_same(hs2.face()) && brep_tool::is_closed_on_face(&e1, &hs1.face().oriented(Orientation::Forward)) {
        e2.set_orientation(Orientation::Reversed);
    }
    let Some(n1) = normal_at_end(v, &e1, hs1)? else {
        return Ok(false);
    };
    let Some(n2) = normal_at_end(v, &e2, hs2)? else {
        return Ok(false);
    };
    Ok(angle(&n1, &n2) < tang)
}

/// `TangentOnVertex`, ChFi3d_Builder_1.cxx line 691: are the faces of an edge tangent at its end?
pub(crate) fn tangent_on_vertex(v: &Vertex, e: &Edge, ef_map: &ChFiDSMap, tang: f64) -> Result<bool> {
    let (mut ff1, mut ff2) = (Face::default(), Face::default());
    conexfaces(e, &mut ff1, &mut ff2, ef_map)?;
    if ff1.is_null() || ff2.is_null() {
        return Ok(false);
    }
    let s1 = BRepAdaptorSurface::new(&ff1, true)?;
    let s2 = BRepAdaptorSurface::new(&ff2, true)?;
    tangent_extremity(v, e, &s1, &s2, tang)
}

/// The two faces of an edge, `None` when it has one or none.
fn two_faces(ef_map: &ChFiDSMap, e: &Shape) -> Result<Option<(Face, Face)>> {
    match ef_map.find_from_key(e)? {
        [f1, f2] => Ok(Some((topods::face(f1)?, topods::face(f2)?))),
        [_, _, _, ..] => Err(Error::Construction("ChFi3d_Builder:only 2 faces")),
        _ => Ok(None),
    }
}

/// How many different shapes there are in a list.
fn nb_different(l: &[Shape]) -> i32 {
    let first_of_its_kind = |(i, s): &(usize, &Shape)| !l[..*i].iter().any(|t| s.is_same(t));
    l.iter().enumerate().filter(first_of_its_kind).count() as i32
}

/// How `PerformElement` goes along the edges.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Progression {
    Downstream,
    Upstream,
}

impl Builder {
    /// `ChFi3d_Builder::FaceTangency`, ChFi3d_Builder_1.cxx line 564: determines if the faces opposing to edges are
    /// tangent, to go from opposing faces on `e0` to opposing faces on `e1`. All faces around the common vertex count.
    pub fn face_tangency(&self, e0: &Edge, e1: &Edge, v: &Vertex) -> Result<bool> {
        // It is checked if the connection is not on a regular edge.
        let Some((f0, f1)) = two_faces(&self.my_ef_map, e1)? else {
            return Ok(false);
        };
        if is_tangent_faces(e1, &f0, &f1, GeomAbsShape::G1)? {
            return Ok(false);
        }

        for ec in self.my_ve_map.find_from_key(v)? {
            let ec = topods::edge(ec)?;
            if !ec.is_same(e0)
                && !ec.is_same(e1)
                && ec.orientation() != Orientation::Internal
                && ec.orientation() != Orientation::External
                && !brep_tool::degenerated(&ec)
            {
                let Some((f0, f1)) = two_faces(&self.my_ef_map, &ec)? else {
                    return Ok(false);
                };
                if !is_tangent_faces(&ec, &f0, &f1, GeomAbsShape::G1)? {
                    return Ok(false);
                }
            }
        }
        Ok(true)
    }

    /// `ChFi3d_Builder::PerformExtremity`, ChFi3d_Builder_1.cxx line 714: where `PerformElement` left a break point at an
    /// end, the concavities of the faces around the vertex may tell more.
    pub fn perform_extremity(&mut self, spine: &HSpine) -> Result<()> {
        let mut nb_g1_connections = 0;

        for isfirst in [true, false] {
            let sp = spine.get();
            let mut sst = sp.status(isfirst);
            let iedge = if isfirst { 1 } else { sp.nb_edges() };
            let v = if isfirst { sp.first_vertex()? } else { sp.last_vertex()? };
            // Before all it is checked if the tangency is not dead.
            let mut e = [sp.edges(iedge)?.clone(), Edge::default(), Edge::default()];
            let (mut hs1, mut hs2) = (BRepAdaptorSurface::default(), BRepAdaptorSurface::default());
            self.conex_faces(spine, iedge, &mut hs1, &mut hs2)?;
            if tangent_extremity(&v, &e[0], &hs1, &hs2, self.angular)? {
                spine.change(|s| s.set_tangency_extremity(true, isfirst));
            }

            if sst == ChFiDSState::BreakPoint {
                let mut loc_nb_g1_connections = 0;
                let mut edges_of_v = IndexedMapOfOrientedShape::new();
                let mut edges = MapOfShape::new();
                edges.add(&e[0]);
                edges_of_v.add(&e[0]);
                let mut ind_of_e = 0;
                let mut take = |an_edge: &Edge| {
                    if ind_of_e < 2 {
                        ind_of_e += 1;
                        e[ind_of_e] = an_edge.clone();
                    }
                };
                for it in self.my_ve_map.find_from_key(&v)? {
                    let mut an_edge = topods::edge(it)?;
                    if brep_tool::degenerated(&an_edge) {
                        continue;
                    }
                    let (mut f1, mut f2) = (Face::default(), Face::default());
                    conexfaces(&an_edge, &mut f1, &mut f2, &self.my_ef_map)?;
                    // smooth edge
                    if !f2.is_null() && is_tangent_faces(&an_edge, &f1, &f2, GeomAbsShape::G2)? {
                        if !f1.is_same(&f2) {
                            nb_g1_connections += 1;
                            loc_nb_g1_connections += 1;
                        }
                        continue;
                    }

                    if edges.add(&an_edge) {
                        edges_of_v.add(&an_edge);
                        take(&an_edge);
                    } else {
                        let (v1, v2) = top_exp::vertices(&an_edge, false);
                        if v1.is_same(&v2) {
                            // edge is closed - two ends of the edge in the vertex
                            let mut an_ind = edges_of_v.find_index(&an_edge);
                            if an_ind == 0 {
                                an_ind = edges_of_v.find_index(&an_edge.reversed());
                            }
                            an_edge = topods::edge(edges_of_v.find_key(an_ind).ok_or(NO_EDGE_OF_V)?)?;
                            an_edge.reverse();
                            // Add gives the index of the edge, which is never 0.
                            edges_of_v.add(&an_edge);
                            take(&an_edge);
                        }
                    }
                }

                if edges_of_v.extent() == 3 && loc_nb_g1_connections < 4 {
                    sst = edge_state(&e, &self.my_ef_map)?;
                }
                spine.change(|s| s.set_status(sst, isfirst));
            }
        }

        if !spine.get().is_periodic() {
            for isfirst in [true, false] {
                let sp = spine.get();
                let v = if isfirst { sp.first_vertex()? } else { sp.last_vertex()? };
                let nbf = nb_different(self.my_vf_map.find_from_key(&v)?) - nb_g1_connections;
                if nbf > 3 {
                    spine.change(|s| s.set_status(ChFiDSState::BreakPoint, isfirst));
                }
            }
        }
        Ok(())
    }

    /// `ChFi3d_Builder::PerformElement`, ChFi3d_Builder_1.cxx line 887: finds all mutually tangent edges. Each edge has 2
    /// opposing faces, and for 2 adjacent tangent edges it is required that the opposing faces are tangent.
    pub fn perform_element(&mut self, spine: &HSpine, offset: f64, the_first_face: &Face) -> Result<bool> {
        let ta = self.angular;
        let ec = spine.get().edges(1)?.clone();
        if brep_tool::degenerated(&ec) {
            return Ok(false);
        }
        // it is checked if the edge is a cut edge
        let (mut ff1, mut ff2) = (Face::default(), Face::default());
        conexfaces(&ec, &mut ff1, &mut ff2, &self.my_ef_map)?;
        if ff1.is_null() || ff2.is_null() {
            return Ok(false);
        }
        if is_tangent_faces(&ec, &ff1, &ff2, GeomAbsShape::G1)? {
            return Ok(false);
        }

        if !the_first_face.is_null() && ff2.is_same(the_first_face) {
            std::mem::swap(&mut ff1, &mut ff2);
        }
        bind(&mut self.my_edge_first_face, &ec, ff1.clone().into_shape());

        // Define concavity
        let type_of_concavity = define_connect_type(&ec, &ff1, &ff2, 1.0e-5, true)?;
        spine.change(|s| s.set_type_of_concavity(type_of_concavity));

        let to_restrict = offset > 0.0;
        let sb1 = BRepAdaptorSurface::new(&ff1, to_restrict)?;
        let sb2 = BRepAdaptorSurface::new(&ff2, to_restrict)?;
        if offset > 0.0 {
            let mut offset_edge = make_offset_edge(&ec, offset, &sb1, &sb2)?;
            offset_edge.set_orientation(ec.orientation());
            spine.change(|s| s.set_offset_edges(&offset_edge));
        }

        let (v_start, lv_ec) = top_exp::vertices(&ec, false);
        if v_start.is_same(&lv_ec) {
            // case if only one edge is closed. The C++ looks at the tangents of its ends too, with the same result.
            let tangent = self.face_tangency(&ec, &ec, &v_start)?;
            let cur_st = if tangent { ChFiDSState::Closed } else { ChFiDSState::BreakPoint };
            spine.change(|s| {
                s.set_last_status(cur_st);
                s.set_first_status(cur_st);
            });
        } else {
            let cur_st = self.progress(spine, offset, ta, Progression::Downstream, &v_start, &lv_ec)?;
            spine.change(|s| s.set_last_status(cur_st));
            if cur_st == ChFiDSState::Closed {
                spine.change(|s| s.set_first_status(cur_st));
            } else {
                let cur_st = self.progress(spine, offset, ta, Progression::Upstream, &v_start, &v_start)?;
                spine.change(|s| s.set_first_status(cur_st));
            }
        }
        Ok(true)
    }

    /// The two loops of `PerformElement`: takes edges into the contour from the first one on, beyond its last vertex
    /// (downstream) or before its first one (upstream). `v_end` is that vertex of the first edge. Gives the state at the
    /// end that is reached.
    fn progress(
        &mut self,
        spine: &HSpine,
        offset: f64,
        ta: f64,
        way: Progression,
        v_start: &Vertex,
        v_end: &Vertex,
    ) -> Result<ChFiDSState> {
        let downstream = way == Progression::Downstream;
        let mut ec = spine.get().edges(1)?.clone();
        let first_face = self.my_edge_first_face.seek(&ec).ok_or(NO_FIRST_FACE)?;
        let mut first_face = topods::face(first_face)?;
        let mut curor = ec.orientation();
        // The vertex at the free end of the current edge.
        let mut v_ec = v_end.clone();
        let mut cur_st = ChFiDSState::Closed;
        let mut fini = false;
        // A contour that runs into a circle of edges beside its start would go round in it without end.
        let most_edges = 2 * self.my_ef_map.extent() as i32;
        while !fini {
            occt_parallel::tick();
            cur_st = ChFiDSState::FreeBoundary;
            let wl = brep_tool::parameter(&v_ec, &ec)?;
            let degene_on_ec = tangent_on_vertex(&v_ec, &ec, &self.my_ef_map, ta)?;
            let v1 = BRepAdaptorCurve::new(&ec)?.d1(wl)?.d1;
            let nb = spine.get().nb_edges();
            if nb > most_edges {
                return Err(Error::Construction("ChFi3d_Builder::PerformElement: the contour does not end"));
            }

            for it in self.my_ve_map.find_from_key(&v_ec)?.to_vec() {
                let ev = topods::edge(&it)?;
                if ev.is_same(&ec) || brep_tool::degenerated(&ev) {
                    continue;
                }
                // `near` is the vertex of the next edge at which it is reached, `far` the other one.
                let (fv_ev, lv_ev) = top_exp::vertices(&ev, false);
                let turned = v_ec.is_same(if downstream { &lv_ev } else { &fv_ev });
                let or1 = if turned { Orientation::Reversed } else { Orientation::Forward };
                let (near, far) = if turned == downstream { (lv_ev, fv_ev) } else { (fv_ev, lv_ev) };

                let wf = brep_tool::parameter(&near, &ev)?;
                let v2 = BRepAdaptorCurve::new(&ev)?.d1(wf)?.d1;
                let av1v2 = angle(&v1, &v2);
                let rev = or1 != curor;
                let goes_on = |tol: f64| (!rev && av1v2 < tol) || (rev && (PI - av1v2) < tol);
                let mut on_ajoute = false;
                if self.face_tangency(&ec, &ev, &near)? {
                    // there is no need of tolerance to make a decision (PRO9486) the regularity is enough.
                    // However, the absence of turn-back is checked (PRO9810)
                    on_ajoute = (!rev && av1v2 < PI / 2.0) || (rev && av1v2 > PI / 2.0);
                    // mate attention to the single case (cf CTS21610_1)
                    if on_ajoute && (degene_on_ec || tangent_on_vertex(&v_ec, &ev, &self.my_ef_map, ta)?) {
                        on_ajoute = goes_on(ta);
                    }
                }
                if on_ajoute {
                    if downstream {
                        fini = false; // If this can be useful (Cf PRO14713)
                    }
                    let common_vertex = top_exp::common_vertex(&ec, &ev).unwrap_or_default();
                    let prev_edge = std::mem::replace(&mut ec, ev.oriented(or1));
                    v_ec = far.clone();
                    spine.change(|s| if downstream { s.set_edges(&ec) } else { s.put_in_first(&ec) });
                    let (mut cur_f1, mut cur_f2) = (Face::default(), Face::default());
                    conexfaces(&ec, &mut cur_f1, &mut cur_f2, &self.my_ef_map)?;
                    reorder_faces(&mut cur_f1, &mut cur_f2, &first_face, &prev_edge, &common_vertex, &self.my_ef_map)?;
                    bind(&mut self.my_edge_first_face, &ec, cur_f1.clone().into_shape());
                    if offset > 0.0 {
                        let cur_sb1 = BRepAdaptorSurface::new(&cur_f1, true)?;
                        let cur_sb2 = BRepAdaptorSurface::new(&cur_f2, true)?;
                        let mut an_offset_edge = make_offset_edge(&ec, offset, &cur_sb1, &cur_sb2)?;
                        an_offset_edge.set_orientation(or1);
                        spine.change(|s| {
                            if downstream {
                                s.set_offset_edges(&an_offset_edge)
                            } else {
                                s.put_in_first_offset(&an_offset_edge)
                            }
                        });
                    }
                    first_face = cur_f1;
                    curor = or1;
                    if downstream && v_start.is_same(&far) {
                        let first_edge = spine.get().edges(1)?.clone();
                        cur_st = if self.face_tangency(&ev, &first_edge, &far)? {
                            ChFiDSState::Closed
                        } else {
                            ChFiDSState::BreakPoint
                        };
                        fini = true;
                    }
                    break;
                }
                if self.my_ef_map.find_from_key(&ev)?.len() > 1 {
                    cur_st = ChFiDSState::BreakPoint;
                }
                fini = goes_on(ta);
            }
            fini = fini || nb == spine.get().nb_edges();
        }
        Ok(cur_st)
    }
}

const NO_EDGE_OF_V: Error = Error::OutOfRange("ChFi3d_Builder::PerformExtremity: a closed edge");
const NO_FIRST_FACE: Error = Error::NoSuchObject("ChFi3d_Builder: no first face for this edge");
