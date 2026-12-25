// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepOffset_Offset.{hxx,lxx,cxx}`: the face parallel to a face, the pipe round an edge, the sphere round a vertex.

use std::f64::consts::PI;
use std::sync::Arc;

use occt_approx2::approx_surface::ApproxSurface;
use occt_approx2::geomlib::{extend_surf_by_length, u_iso, v_iso};
use occt_bnd::brep_bnd_lib::uv_bounds;
use occt_brepadaptor::{CurveAdaptor, CurveOnSurface, SurfaceAdaptor};
use occt_brepbuilder::tools;
use occt_brepbuilder2::brep_lib;
use occt_brepbuilder2::make_wire::MakeWire;
use occt_extrema::ProjectPointOnCurve;
use occt_extrema2::ext_cc::ExtremaCurveCurve;
use occt_geom::geom2d::{Curve2d, GeomCurve2d, HCurve2d, Line2d, TrimmedCurve2d};
use occt_geom::{
    Circle, Curve, CurveType, Geom2dAdaptorCurve, GeomAdaptorCurve, GeomAdaptorSurface, GeomCurve, GeomSurface, HCurve,
    HSurface, Line, RectangularTrimmedSurface, SphericalSurface, Surface, SurfaceType, TrimmedCurve,
};
use occt_geomfill::pipe::Pipe;
use occt_gp::{elslib, gp, precision, Ax1, Ax2d, Ax3, Circ, Dir, Dir2d, Lin, Pln, Pnt, Pnt2d, Vec2d, Vec3};
use occt_gprop::brep_gprop::linear_properties;
use occt_projapprox::{geom_api, geom_proj_lib};
use occt_shapefix::ShapeFixShape;
use occt_topo::brep::{tool as bt, Continuity};
use occt_topo::{
    top_exp, Builder, Edge, Explorer, Face, IndexedMapOfShape, Location, MapOfShape, Orientation, Shape, ShapeEnum,
    Vertex, Wire,
};

use crate::brep_offset;
use crate::enums::{JoinType, OffsetStatus};
use crate::error::{
    Error::{Construction, NoSuchObject, NotDone, NullObject},
    Result,
};
use crate::shape_maps::DataMapOfShapeShape;
use crate::tool::{
    as_edge, as_face, as_vertex, gabarit, pcurve_of, surface_and_location, untrimmed, untrimmed_curve, untrimmed_curve2d,
};

/// `BRepOffset_Offset`. The constructors of C++ are `new()` and one of the `init_*`.
#[derive(Clone, Default)]
pub struct Offset {
    shape: Shape,
    status: OffsetStatus,
    face: Face,
}

/// The offset surface of a face whose degenerated edges became edges with a length: the points they shrink to.
#[derive(Clone, Copy, Default)]
struct Singularity {
    min_apex: Pnt,
    max_apex: Pnt,
    found: bool,
}

/// What `init_edge_between` keeps of one of the two edges along the pipe.
struct LongEdge {
    edge: Edge,
    adaptor: CurveAdaptor,
    has_curve: bool,
    degenerated: bool,
}

const DX2D: Dir2d = Dir2d::DX;
const DY2D: Dir2d = Dir2d::DY;

/// The rectangle of parameters `u1, u2, v1, v2`.
type Bounds = (f64, f64, f64, f64);

impl Offset {
    pub fn new() -> Self {
        Self::default()
    }

    /// An offset that was made before, from what C++ keeps of it.
    pub fn from_parts(shape: &Shape, status: OffsetStatus, face: &Face) -> Self {
        Self { shape: shape.clone(), status, face: face.clone() }
    }

    /// The face, edge or vertex the offset was made from.
    pub fn initial_shape(&self) -> &Shape {
        &self.shape
    }

    /// The offset face.
    pub fn face(&self) -> &Face {
        &self.face
    }

    pub fn status(&self) -> OffsetStatus {
        self.status
    }

    /// `BRepOffset_Offset::Init`: C++ defaults: `offset_outside` = true, `join_type` = Arc.
    pub fn init_face(&mut self, face: &Face, offset: f64, offset_outside: bool, join_type: JoinType) -> Result<()> {
        self.init_face_with_created(face, offset, &DataMapOfShapeShape::new(), offset_outside, join_type)
    }

    /// `BRepOffset_Offset::Init`: `created`: edges and vertices already made, and their images.
    pub fn init_face_with_created(
        &mut self,
        face: &Face,
        offset: f64,
        created: &DataMapOfShapeShape,
        offset_outside: bool,
        join_type: JoinType,
    ) -> Result<()> {
        self.shape = face.as_shape().clone();
        let mut my_offset = offset;
        if face.orientation() == Orientation::Reversed {
            my_offset *= -1.;
        }

        let (s, l) = surface_and_location(face)?;
        let mut s = untrimmed(&s);
        let mut is_transformed = false;
        if matches!(
            s.as_ref(),
            Surface::BSpline(_) | Surface::LinearExtrusion(_) | Surface::Revolution(_) | Surface::Offset(_)
        ) && !l.is_identity()
        {
            s = Arc::new(s.transformed(&l.transformation())?);
            is_transformed = true;
        }
        if let Surface::Cone(co) = s.as_ref() {
            let (_, vc) = elslib::cone_parameters(co.position(), co.ref_radius(), co.semi_angle(), &co.apex());
            let (_, _, vv1, vv2) = uv_bounds(face)?;
            if (vv2 < vc && co.semi_angle() > 0.) || (vv1 > vc && co.semi_angle() < 0.) {
                my_offset *= -1.;
            }
            if !co.position().direct() {
                my_offset *= -1.;
            }
        }

        let (mut the_surf, status) = brep_offset::surface(&s, my_offset, false)?;
        self.status = status;

        let bounds = uv_bounds(face)?;
        let mut singularity = Singularity::default();
        if (!offset_outside || join_type != JoinType::Arc)
            && matches!(the_surf.as_ref(), Surface::Cone(_) | Surface::Offset(_))
        {
            singularity = close_singularities(face, &s, &mut the_surf, bounds, offset_outside)?;
        }

        let loc = if is_transformed { Location::default() } else { l };
        self.face = Builder.make_face_empty();
        Builder.update_face(&self.face, Some(the_surf.clone()), &loc, bt::tolerance_face(face))?;
        self.offset_wires(face, &the_surf, &loc, created, &singularity, bounds.2)?;
        self.face.set_orientation(face.orientation());
        tools::update(&self.face);
        Ok(())
    }

    /// The wires of the offset face: the edges of `face` with their pcurves, on new or already created edges.
    fn offset_wires(
        &self,
        face: &Face,
        the_surf: &HSurface,
        l: &Location,
        created: &DataMapOfShapeShape,
        singularity: &Singularity,
        vf1: f64,
    ) -> Result<()> {
        let my_face = &self.face;
        let mut map_ss = DataMapOfShapeShape::new();
        let bind_new = |map_ss: &mut DataMapOfShapeShape, v: &Vertex, image: &Shape| {
            if !map_ss.is_bound(v) {
                map_ss.bind(v, image.clone());
            }
        };

        let cur_face = as_face(&face.oriented(Orientation::Forward));
        let mut von_degen = MapOfShape::new();
        let (_, _, v1_surf, v2_surf) = the_surf.bounds();

        for e in Explorer::find(&cur_face, ShapeEnum::Edge) {
            let e = as_edge(&e);
            let (v1, v2) = top_exp::vertices(&e, false);
            if singularity.found && bt::degenerated(&e) {
                von_degen.add(v1.as_shape());
            }
            if let Some(oe) = created.seek(&e) {
                let (ov1, ov2) = top_exp::vertices(&as_edge(oe), false);
                bind_new(&mut map_ss, &v1, &ov1);
                bind_new(&mut map_ss, &v2, &ov2);
            }
            for v in [&v1, &v2] {
                if let Some(image) = created.seek(v) {
                    bind_new(&mut map_ss, v, image);
                }
            }
        }

        for w in Explorer::find(&cur_face, ShapeEnum::Wire) {
            let ow = Builder.make_wire();
            for e in Explorer::find(&w.oriented(Orientation::Forward), ShapeEnum::Edge) {
                let e = as_edge(&e);
                let tol = bt::tolerance_edge(&e);
                let (v1, v2) = top_exp::vertices(&e, false);
                let degen = [von_degen.contains(&v1), von_degen.contains(&v2)];
                let (mut c2d, mut f, mut last) = pcurve_of(&e, &cur_face)?;
                let is_seam = map_ss.is_bound(&e);
                let oe;
                if let (Some(seam), [false, false]) = (map_ss.seek(&e), degen) {
                    oe = as_edge(seam);
                    let (c2d_1, f, last) = pcurve_of(&as_edge(&e.reversed()), &cur_face)?;
                    update_edge_seam(&oe, &e, &c2d, &c2d_1, my_face)?;
                    Builder.range(&oe, f, last, false)?;
                } else {
                    let e_forward = as_edge(&e.oriented(Orientation::Forward));
                    // The point of the pcurve at a vertex, the point of the surface there and its second parameter.
                    let end = |v: &Vertex, is_degen: bool| -> Result<(Pnt2d, Pnt, f64)> {
                        let p2d = c2d.value(bt::parameter_on_face(v, &e_forward, &cur_face)?)?;
                        if is_degen {
                            return Ok(if (p2d.y() - vf1).abs() <= precision::confusion() {
                                (p2d, singularity.min_apex, v1_surf)
                            } else {
                                (p2d, singularity.max_apex, v2_surf)
                            });
                        }
                        let mut p = the_surf.d0(p2d.x(), p2d.y())?;
                        if !l.is_identity() {
                            p.transform(&l.transformation());
                        }
                        Ok((p2d, p, p2d.y()))
                    };
                    let (mut p2d1, p1, vstart) = end(&v1, degen[0])?;
                    let (mut p2d2, p2, vend) = end(&v2, degen[1])?;
                    if let Some(image) = created.seek(&e).or_else(|| map_ss.seek(&e)) {
                        oe = as_edge(image);
                    } else {
                        oe = Builder.make_edge_empty();
                        let mut images = Vec::with_capacity(2);
                        for (v, p) in [(&v1, &p1), (&v2, &p2)] {
                            let ov = match map_ss.seek(v) {
                                Some(ov) => as_vertex(ov),
                                None => {
                                    let ov = Builder.make_vertex_empty();
                                    Builder.update_vertex(&ov, p, bt::try_tolerance_vertex(v)?)?;
                                    map_ss.bind(v, ov.as_shape().clone());
                                    ov
                                }
                            };
                            images.push(ov.oriented(v.orientation()));
                        }
                        for ov in &images {
                            Builder.add(&oe, ov)?;
                        }
                        if bt::degenerated(&e) {
                            Builder.degenerated(&oe, true)?;
                        }
                    }
                    if degen[0] || degen[1] {
                        let to_apex = |p2d1: &mut Pnt2d, p2d2: &mut Pnt2d| -> Result<HCurve2d> {
                            if degen[0] {
                                p2d1.set_y(vstart);
                            }
                            if degen[1] {
                                p2d2.set_y(vend);
                            }
                            Ok(line2d(*p2d1, Dir2d::from_vec(&Vec2d::from_points(p2d1, p2d2))?))
                        };
                        c2d = to_apex(&mut p2d1, &mut p2d2)?;
                        f = 0.;
                        last = p2d1.distance(&p2d2);
                        if is_seam {
                            let c2d_1;
                            (c2d_1, f, last) = pcurve_of(&oe, my_face)?;
                            update_edge_seam(&oe, &e, &c2d, &c2d_1, my_face)?;
                        } else {
                            update_edge_pcurve(&oe, &c2d, my_face, tol)?;
                        }
                        Builder.range_face(&oe, my_face, f, last)?;
                        if !bt::degenerated(&e) && the_surf.is_u_closed() {
                            let (c2d_1, ..) = pcurve_of(&as_edge(&e.reversed()), &cur_face)?;
                            p2d1 = c2d_1.value(bt::parameter_on_face(&v1, &e, &cur_face)?)?;
                            p2d2 = c2d_1.value(bt::parameter_on_face(&v2, &e, &cur_face)?)?;
                            let c2d_1 = to_apex(&mut p2d1, &mut p2d2)?;
                            update_edge_seam(&oe, &e, &c2d, &c2d_1, my_face)?;
                        }
                    } else {
                        update_edge_pcurve(&oe, &c2d, my_face, tol)?;
                        Builder.range(&oe, f, last, false)?;
                    }
                    if !bt::degenerated(&oe) {
                        compute_curve3d(&oe, &c2d, the_surf, l, tol)?;
                    }
                    map_ss.bind(&e, oe.as_shape().clone());
                }
                Builder.add(&ow, &oe.oriented(e.orientation()))?;
            }
            Builder.add(my_face, &ow.oriented(w.orientation()))?;
        }
        Ok(())
    }

    /// `BRepOffset_Offset::Init`: the pipe round `path` between `edge1` and `edge2`. C++ defaults: `polynomial` =
    /// false, `tol` = 1.0e-4, `conti` = C1.
    #[allow(clippy::too_many_arguments)]
    pub fn init_edge(
        &mut self,
        path: &Edge,
        edge1: &Edge,
        edge2: &Edge,
        offset: f64,
        polynomial: bool,
        tol: f64,
        conti: Continuity,
    ) -> Result<()> {
        let none = Edge::default();
        self.init_edge_between(path, edge1, edge2, offset, &none, &none, polynomial, tol, conti)
    }

    /// `BRepOffset_Offset::Init`: as `init_edge`, with the edges at both ends given (or null).
    #[allow(clippy::too_many_arguments)]
    pub fn init_edge_between(
        &mut self,
        path: &Edge,
        edge1: &Edge,
        edge2: &Edge,
        offset: f64,
        first_edge: &Edge,
        last_edge: &Edge,
        polynomial: bool,
        tol: f64,
        conti: Continuity,
    ) -> Result<()> {
        self.status = OffsetStatus::Good;
        self.shape = path.as_shape().clone();

        let hcp = GeomAdaptorCurve::new(&trimmed_curve_of(path)?.ok_or(NullObject("BRep_Tool::Curve"))?)?.into();
        let mut along = [LongEdge::new(edge1)?, LongEdge::new(edge2)?];

        let mut pipe = Pipe::between(&hcp, &along[0].adaptor, &along[1].adaptor, offset.abs());
        pipe.perform(tol, polynomial, conti, 11, 30)?;
        if !pipe.is_done() {
            return Err(Construction("GeomFill_Pipe : Cannot make a surface"));
        }
        let error_pipe = pipe.error_on_surf();
        let s = pipe.surface().ok_or(NullObject("GeomFill_Pipe::Surface"))?.clone();
        let exch_uv = pipe.exchange_uv();
        let (f1, l1, f2, l2) = s.bounds();

        let path_tol = bt::tolerance_edge(path);
        let id = Location::default();
        self.face = Builder.make_face_empty();
        Builder.update_face(&self.face, Some(s.clone()), &id, path_tol)?;
        let my_face = &self.face;

        // The edges along the path: they have a 3D curve already, or get an iso curve of the pipe.
        for (i, side) in along.iter_mut().enumerate() {
            let at = match (exch_uv, i) {
                (true, 0) => f2,
                (true, _) => l2,
                (false, 0) => f1,
                (false, _) => l1,
            };
            let (pc, u1, u2) = if exch_uv {
                (line2d(Pnt2d::new(0., at), DX2D), f1, l1)
            } else {
                (line2d(Pnt2d::new(at, 0.), DY2D), f2, l2)
            };
            let edge = &side.edge;
            if !side.has_curve {
                let c = if exch_uv { v_iso(&s, at)? } else { u_iso(&s, at)? };
                update_edge_curve(edge, Some(&Arc::new(c)), &id, bt::tolerance_edge(edge))?;
            } else if side.degenerated {
                update_edge_curve(edge, None, &id, bt::tolerance_edge(edge))?;
                Builder.degenerated(edge, true)?;
            }
            let mut the_tol = path_tol.max(bt::tolerance_edge(edge) + error_pipe);
            update_edge_pcurve(edge, &pc, my_face, the_tol)?;

            let range_of_curve = !side.has_curve && !side.degenerated;
            if i == 1 || range_of_curve {
                Builder.same_range(edge, false)?;
            }
            if range_of_curve {
                Builder.range(edge, u1, u2, true)?;
            }
            Builder.range_face(edge, my_face, u1, u2)?;
            brep_lib::same_range(edge, 1.0e-5)?;
            if error_pipe == 0. {
                the_tol = the_tol.max(tol);
                Builder.same_parameter(edge, false)?;
                brep_lib::same_parameter_edge(edge, the_tol)?;
            }
        }

        // The edges across the path.
        let (vf, vl) = top_exp::vertices(path, false);
        let is_closed = vf.is_same(&vl);
        let (v1f, v1l) = top_exp::vertices(edge1, false);
        let (v2f, v2l) = top_exp::vertices(edge2, false);
        let start_degenerated = v1f.is_same(&v2f);
        let end_degenerated = v1l.is_same(&v2l);

        let (edge3, e3rev) = end_edge(first_edge, &v1f, &v2f)?;
        let across = |at_end: bool| {
            if exch_uv {
                Line2d::from_pnt_dir(Pnt2d::new(if at_end { l1 } else { f1 }, 0.), DY2D)
            } else {
                Line2d::from_pnt_dir(Pnt2d::new(0., if at_end { l2 } else { f2 }), DX2D)
            }
        };
        let (u1, u2) = if exch_uv { (f2, l2) } else { (f1, l1) };
        let range = |reversed: bool| if reversed { (-u2, -u1) } else { (u1, u2) };
        let handle = |mut line: Line2d, reversed: bool| {
            if reversed {
                line.reverse();
            }
            Arc::new(Curve2d::Line(line))
        };
        let edge4;
        if is_closed {
            edge4 = edge3.clone();
            // With exchanged parameters the wire is reversed: the edge that lies forward in the face is the last.
            let line1 = handle(across(exch_uv), e3rev);
            let line2 = handle(across(!exch_uv), e3rev);
            update_edge_pcurves(&edge3, &line1, &line2, my_face, path_tol)?;
            self.finish_end(&edge3, &line1, &s, range(e3rev), start_degenerated, first_edge.is_null())?;
        } else {
            let e4rev;
            (edge4, e4rev) = end_edge(last_edge, &v1l, &v2l)?;
            for (edge, at_end, reversed, degenerated, is_new) in [
                (&edge3, false, e3rev, start_degenerated, first_edge.is_null()),
                (&edge4, true, e4rev, end_degenerated, last_edge.is_null()),
            ] {
                let line = handle(across(at_end), reversed);
                update_edge_pcurve(edge, &line, my_face, path_tol)?;
                self.finish_end(edge, &line, &s, range(reversed), degenerated, is_new)?;
            }
        }

        for (given, edge, degenerated) in
            [(first_edge, &edge3, start_degenerated), (last_edge, &edge4, end_degenerated)]
        {
            if !given.is_null() && !degenerated {
                brep_lib::build_curve3d(edge, path_tol, Continuity::C1, 14, 0)?;
                Builder.same_range(edge, false)?;
                Builder.same_parameter(edge, false)?;
                brep_lib::same_parameter_edge(edge, tol)?;
            }
        }

        let mut w = Builder.make_wire();
        Builder.add(&w, &edge1.oriented(Orientation::Reversed))?;
        Builder.add(&w, &edge2.oriented(Orientation::Forward))?;
        Builder.add(&w, &edge4.reversed())?;
        Builder.add(&w, &edge3)?;
        if exch_uv {
            w.reverse();
        }
        Builder.add(&self.face, &w)?;
        if exch_uv {
            self.face.reverse();
        }
        tools::update(&self.face);
        if edge1.orientation() == Orientation::Reversed {
            self.face.reverse();
        }
        Ok(())
    }

    /// The range of an edge across the pipe on the new face, and its 3D curve when the edge is new.
    fn finish_end(
        &self,
        edge: &Edge,
        line: &HCurve2d,
        s: &HSurface,
        (u1, u2): (f64, f64),
        degenerated: bool,
        is_new: bool,
    ) -> Result<()> {
        Builder.range_face(edge, &self.face, u1, u2)?;
        if degenerated {
            Builder.degenerated(edge, true)?;
        } else if is_new {
            compute_curve3d(edge, line, s, &Location::default(), precision::approximation())?;
        }
        Ok(())
    }

    /// `BRepOffset_Offset::Init`: the part of the sphere round `vertex` that the edges `l_edge` bound. C++ defaults:
    /// `polynomial` = false, `tol_app` = 1.0e-4, `conti` = C1.
    pub fn init_vertex(
        &mut self,
        vertex: &Vertex,
        l_edge: &[Shape],
        offset: f64,
        polynomial: bool,
        tol_app: f64,
        conti: Continuity,
    ) -> Result<()> {
        self.status = OffsetStatus::Good;
        self.shape = vertex.as_shape().clone();

        // The axis of the sphere is chosen so that no pole and no seam lies in the new face.
        let origin = bt::try_pnt(vertex)?;
        let edges: Vec<Edge> = l_edge.iter().map(as_edge).collect();
        let mut mw = MakeWire::new();
        mw.add_list(&edges)?;
        let mut fixer = ShapeFixShape::from_shape(mw.wire()?);
        fixer.perform()?;
        let the_wire = Wire::try_from(fixer.shape().clone())?;

        let bary_center = linear_properties(&the_wire, false)?.centre_of_mass();
        let xdir = Vec3::from_points(&bary_center, &origin);
        let farest_corner = get_farest_corner(&the_wire);
        let the_plane = plane_through(&origin, &bary_center, &farest_corner)?;
        let vdir = *the_plane.axis().direction();
        let axis = Ax3::new(origin, vdir, Dir::from_vec(xdir)?)?;
        let s: HSurface = Arc::new(Surface::Sphere(SphericalSurface::new(axis, offset.abs())?));

        let tol = bt::try_tolerance_vertex(vertex)?;
        let mut ss = s.clone();
        // The approximation keeps the parameters: projections on the sphere stay right.
        if polynomial {
            let approx = ApproxSurface::new(&s, tol_app, [conti, conti], [10, 10], 10, 1)?;
            if approx.is_done() {
                let bs = approx.surface().ok_or(NullObject("GeomConvert_ApproxSurface::Surface"))?;
                ss = Arc::new(Surface::BSpline(bs.clone()));
            }
        }
        self.face = Builder.make_face_empty();
        Builder.update_face(&self.face, Some(ss), &Location::default(), tol)?;

        let w = Builder.make_wire();
        for e in &edges {
            if bt::curve(e).0.is_none() {
                brep_lib::build_curve3d(e, bt::tolerance_edge(e), Continuity::C1, 14, 0)?;
            }
            let (_, _, f, l) = bt::curve(e);
            let c = trimmed_curve_of(e)?.ok_or(NullObject("BRep_Tool::Curve"))?;
            let mut pcurve = geom_proj_lib::curve2d(&c, &s)?.ok_or(NullObject("GeomProjLib::Curve2d"))?;
            // A curve that leaves the sphere over a pole comes back on the other side of it.
            let p2d = pcurve.value(f)?;
            let pole = if p2d.y() < -PI / 2. {
                Some(-PI / 2.)
            } else if p2d.y() > PI / 2. {
                Some(PI / 2.)
            } else {
                None
            };
            if let Some(pole) = pole {
                let moved = Arc::make_mut(&mut pcurve);
                moved.mirror_ax2d(&Ax2d::new(Pnt2d::new(0., pole), DX2D))?;
                let mut tr = Vec2d::new(PI, 0.);
                if p2d.x() > PI {
                    tr.reverse();
                }
                moved.translate(&tr)?;
            }
            update_edge_pcurve(e, &pcurve, &self.face, tol)?;
            Builder.range_face(e, &self.face, f, l)?;
            Builder.add(&w, e)?;
        }
        if offset < 0. {
            Builder.add(&self.face, &w.oriented(Orientation::Reversed))?;
            self.face.reverse();
        } else {
            Builder.add(&self.face, &w)?;
        }
        tools::update(&self.face);
        Ok(())
    }

    /// `BRepOffset_Offset::Init`: the pipe round a free edge.
    pub fn init_free_edge(&mut self, edge: &Edge, offset: f64) -> Result<()> {
        self.shape = edge.as_shape().clone();
        let cp = trimmed_curve_of(edge)?.ok_or(NullObject("BRep_Tool::Curve"))?;
        let mut pipe = Pipe::round(&cp, offset.abs())?;
        pipe.perform(1.0e-4, false, Continuity::C1, 11, 30)?;
        if !pipe.is_done() {
            return Err(Construction("GeomFill_Pipe : Cannot make a surface"));
        }
        let s = pipe.surface().ok_or(NullObject("GeomFill_Pipe::Surface"))?;
        self.face = brep_lib::make_face(s, precision::confusion())?.face_result()?.clone();
        if offset < 0. {
            self.face.reverse();
        }
        Ok(())
    }

    /// `BRepOffset_Offset::Generated`: the image of a subshape of the initial shape; null when there is none.
    pub fn generated(&self, shape: &Shape) -> Result<Shape> {
        let face = self.face.oriented(Orientation::Forward);
        match self.shape.shape_type() {
            ShapeEnum::Face => {
                let edges = Explorer::find(&self.shape.oriented(Orientation::Forward), ShapeEnum::Edge);
                let images = Explorer::find(&face, ShapeEnum::Edge);
                for (e, image) in edges.zip(images) {
                    if shape.is_same(&e) {
                        let reversed = self.shape.orientation() == Orientation::Reversed;
                        return Ok(if reversed { image.reversed() } else { image });
                    }
                }
                Ok(Shape::default())
            }
            // A pipe: the edges across it are the third and the fourth.
            ShapeEnum::Edge => {
                let (_, v2) = top_exp::vertices(&as_edge(&self.shape), false);
                let none = NoSuchObject("TopExp_Explorer::Current");
                let w = Explorer::find(&face, ShapeEnum::Wire).nth(0).ok_or(none.clone())?;
                let nth = if v2.is_same(shape) { 2 } else { 3 };
                let mut edges = Explorer::find(&w.oriented(Orientation::Forward), ShapeEnum::Edge);
                let mut a_shape = edges.nth(nth).ok_or(none)?;
                if w.orientation() == Orientation::Reversed {
                    a_shape.reverse();
                }
                if self.face.orientation() == Orientation::Reversed {
                    a_shape.reverse();
                }
                Ok(a_shape)
            }
            _ => Ok(Shape::default()),
        }
    }
}

impl LongEdge {
    /// The edge as an `Adaptor3d_Curve`: its 3D curve, or its first pcurve on the surface.
    fn new(edge: &Edge) -> Result<Self> {
        if let Some(c) = trimmed_curve_of(edge)? {
            let ac = GeomAdaptorCurve::new(&c)?;
            let degenerated = ac.get_type() == CurveType::Circle && ac.circle()?.radius() < precision::confusion();
            return Ok(Self { edge: edge.clone(), adaptor: ac.into(), has_curve: true, degenerated });
        }
        let (c, s, loc, f, l) = bt::curve_on_surface_first(edge);
        let (Some(c), Some(s)) = (c, s) else {
            return Err(NullObject("BRep_Tool::CurveOnSurface"));
        };
        let s = Arc::new(s.transformed(&loc.transformation())?);
        let c = Arc::new(Curve2d::Trimmed(TrimmedCurve2d::new(c, f, l, true, true)?));
        let hs = SurfaceAdaptor::from(GeomAdaptorSurface::new(&s)?);
        let hc = Geom2dAdaptorCurve::new(&c)?;
        let cons = CurveOnSurface::new(hc.into(), hs)?;
        Ok(Self { edge: edge.clone(), adaptor: cons.into(), has_curve: false, degenerated: false })
    }
}

/// The 3D curve of an edge, trimmed to its range and moved to its place; `None` when the edge has none.
fn trimmed_curve_of(e: &Edge) -> Result<Option<HCurve>> {
    let (Some(c), loc, f, l) = bt::curve(e) else { return Ok(None) };
    let mut c = Curve::Trimmed(TrimmedCurve::new(c, f, l, true, true)?);
    c.transform(&loc.transformation())?;
    Ok(Some(Arc::new(c)))
}

fn line2d(p: Pnt2d, d: Dir2d) -> HCurve2d {
    Arc::new(Curve2d::Line(Line2d::from_pnt_dir(p, d)))
}

/// The edge across one end of the pipe, from the first long edge to the second: the given one, or a new one when none
/// is given or the given one does not start at one of the vertices. Tells whether the given one runs the other way.
fn end_edge(given: &Edge, v1: &Vertex, v2: &Vertex) -> Result<(Edge, bool)> {
    if !given.is_null() {
        let mut edge = as_edge(&given.oriented(Orientation::Forward));
        let (vf, _) = top_exp::vertices(&edge, false);
        if vf.is_same(v1) {
            return Ok((edge, false));
        }
        if vf.is_same(v2) {
            edge.reverse();
            return Ok((edge, true));
        }
    }
    let edge = Builder.make_edge_empty();
    Builder.add(&edge, &v1.oriented(Orientation::Forward))?;
    Builder.add(&edge, &v2.oriented(Orientation::Reversed))?;
    Ok((edge, false))
}

/// The part of `BRepOffset_Offset::Init` that handles degenerated edges: the offset of a singular side of a surface is
/// a curve. The surface is made larger or smaller until this side is a point again.
fn close_singularities(
    face: &Face,
    s: &HSurface,
    the_surf: &mut HSurface,
    bounds: Bounds,
    offset_outside: bool,
) -> Result<Singularity> {
    let mut found = Singularity::default();
    let mut deg_edges = Vec::new();
    for e in Explorer::find(face, ShapeEnum::Edge) {
        let e = as_edge(&e);
        if !bt::degenerated(&e) {
            continue;
        }
        let (c2d, a_f, a_l) = pcurve_of(&e, face)?;
        let (f2d, l2d) = (c2d.value(a_f)?, c2d.value(a_l)?);
        let (fp, lp) = (s.value(f2d.x(), f2d.y())?, s.value(l2d.x(), l2d.y())?);
        // An edge that is degenerated although its ends lie apart is not a singularity.
        if fp.square_distance(&lp) < precision::square_confusion() {
            deg_edges.push((f2d, l2d));
        }
    }
    let Some((fp2d, lp2d)) = deg_edges.first() else { return Ok(found) };
    let (uf1, uf2, vf1, vf2) = bounds;
    let uiso_degen = (fp2d.x() - lp2d.x()).abs() <= precision::p_confusion();
    let at_min = if uiso_degen {
        (fp2d.x() - uf1).abs() <= precision::confusion()
    } else {
        (fp2d.y() - vf1).abs() <= precision::confusion()
    };
    let both = deg_edges.len() == 2;
    let (min_degen, max_degen) = (both || at_min, both || !at_min);

    if let Surface::Cone(cone) = the_surf.as_ref() {
        let apex = cone.apex();
        let (_, vapex) = elslib::cone_parameters(cone.position(), cone.ref_radius(), cone.semi_angle(), &apex);
        if !uiso_degen {
            if min_degen {
                *the_surf = rectangle(the_surf, (uf1, uf2, vapex, vf2))?;
                found.min_apex = apex;
            } else {
                *the_surf = rectangle(the_surf, (uf1, uf2, vf1, vapex))?;
                found.max_apex = apex;
            }
            found.found = true;
        }
        return Ok(found);
    }
    for (degen, after) in [(min_degen, false), (max_degen, true)] {
        if !degen {
            continue;
        }
        if let Some(apex) = close_side(the_surf, bounds, uiso_degen, after, offset_outside)? {
            if after {
                found.max_apex = apex;
            } else {
                found.min_apex = apex;
            }
            found.found = true;
        }
    }
    Ok(found)
}

/// One singular side of an offset surface: `in_u`: the side is an iso curve in U, `after`: at the last parameter. The
/// new end lies where the generatrix meets the axis through the singular point. The result is the point there, or
/// `None` when the side is a point already.
fn close_side(
    the_surf: &mut HSurface,
    bounds: Bounds,
    in_u: bool,
    after: bool,
    offset_outside: bool,
) -> Result<Option<Pnt>> {
    const TOL_APEX: f64 = 1.0e-5;
    let (uf1, uf2, vf1, vf2) = bounds;
    // `at` is the parameter of the side, `(first, last)` the range along it.
    let (at, first, last) = match (in_u, after) {
        (true, false) => (uf1, vf1, vf2),
        (true, true) => (uf2, vf1, vf2),
        (false, false) => (vf1, uf1, uf2),
        (false, true) => (vf2, uf1, uf2),
    };
    let side = if in_u { u_iso(the_surf, at)? } else { v_iso(the_surf, at)? };
    if gabarit(&Arc::new(side))? <= TOL_APEX {
        return Ok(None);
    }
    let uv = |along: f64| if in_u { (at, along) } else { (along, at) };
    let Surface::Offset(offset) = the_surf.as_ref() else {
        return Err(NullObject("Geom_OffsetSurface::BasisSurface"));
    };
    let basis = offset.basis_surface().clone();
    let (u0, v0) = uv(first);
    let papex = basis.value(u0, v0)?;
    let on_side = |along: f64| {
        let (u, v) = uv(along);
        the_surf.value(u, v)
    };
    let pfirst = on_side(first)?;
    let pquart = on_side(0.75 * first + 0.25 * last)?;
    let pmid = on_side(0.5 * (first + last))?;
    let dir_apex = Vec3::from_points(&pfirst, &pquart).crossed(&Vec3::from_points(&pfirst, &pmid));
    let (nu, nv) = if in_u { (1, 0) } else { (0, 1) };
    let dir_generatrix = basis.dn(u0, v0, nu, nv)?;
    let line = |p: Pnt, v: &Vec3| -> Result<HCurve> { Ok(Arc::new(Curve::Line(Line::from_pnt_dir(p, Dir::from_vec(*v)?)))) };
    let line_apex = line(papex, &dir_apex)?;
    let line_generatrix = line(pfirst, &dir_generatrix)?;
    let (pint1, _) = ExtremaCurveCurve::new(&line_generatrix, &line_apex)?.nearest_points()?;
    if offset_outside {
        let length = pfirst.distance(&pint1);
        *the_surf = rectangle(the_surf, bounds)?;
        extend_surf_by_length(the_surf, length, 1, in_u, after)?;
        let (u1, u2, v1, v2) = the_surf.bounds();
        let (u, v) = match (in_u, after) {
            (true, false) => (u1, vf1),
            (true, true) => (u2, vf1),
            (false, false) => (uf1, v1),
            (false, true) => (uf1, v2),
        };
        return Ok(Some(the_surf.value(u, v)?));
    }
    let generatrix = Arc::new(if in_u { v_iso(the_surf, vf1)? } else { u_iso(the_surf, uf1)? });
    let new_end = ProjectPointOnCurve::new(&pint1, &generatrix)?.lower_distance_parameter()?;
    let (smaller, (u, v)) = match (in_u, after) {
        (true, false) => ((new_end, uf2, vf1, vf2), (new_end, vf1)),
        (true, true) => ((uf1, new_end, vf1, vf2), (new_end, vf1)),
        (false, false) => ((uf1, uf2, new_end, vf2), (uf1, new_end)),
        (false, true) => ((uf1, uf2, vf1, new_end), (uf1, new_end)),
    };
    *the_surf = rectangle(the_surf, smaller)?;
    Ok(Some(the_surf.value(u, v)?))
}

fn rectangle(s: &HSurface, (u1, u2, v1, v2): Bounds) -> Result<HSurface> {
    Ok(Arc::new(Surface::RectangularTrimmed(RectangularTrimmedSurface::with_bounds(s.clone(), u1, u2, v1, v2)?)))
}

/// `gce_MakePln` through three points.
fn plane_through(p1: &Pnt, p2: &Pnt, p3: &Pnt) -> Result<Pln> {
    let v1 = p2.xyz() - p1.xyz();
    let v2 = p3.xyz() - p1.xyz();
    let norm = v1.crossed(v2);
    if norm.modulus() < gp::resolution() {
        return Err(NotDone("gce_MakePln"));
    }
    Ok(Pln::new(Ax3::new(*p1, Dir::from_xyz(norm)?, Dir::from_xyz(v1)?)?))
}

/// `GetFarestCorner`: a vertex of the wire that is farthest from another one.
pub fn get_farest_corner(a_wire: &Wire) -> Pnt {
    let mut vertices = IndexedMapOfShape::new();
    top_exp::map_shapes(a_wire, ShapeEnum::Vertex, &mut vertices);
    let points: Vec<Pnt> = vertices.iter().map(|v| bt::pnt(&as_vertex(v))).collect();
    let mut max_dist = 0.;
    let mut the_point = Pnt::default();
    for p1 in &points {
        for p2 in &points {
            let a_dist = p1.square_distance(p2);
            if a_dist > max_dist {
                max_dist = a_dist;
                the_point = *p1;
            }
        }
    }
    the_point
}

/// `UpdateEdge`: the 3D curve. As in the other two, a trimmed curve gives its basis, so that extensions copy less.
fn update_edge_curve(e: &Edge, c: Option<&HCurve>, l: &Location, tol: f64) -> Result<()> {
    Ok(Builder.update_edge_curve(e, c.cloned().map(untrimmed_curve), l, tol)?)
}

/// `UpdateEdge`: one pcurve.
fn update_edge_pcurve(e: &Edge, c: &HCurve2d, f: &Face, tol: f64) -> Result<()> {
    Ok(Builder.update_edge_pcurve_face(e, Some(untrimmed_curve2d(c.clone())), f, tol)?)
}

/// `UpdateEdge`: the two pcurves of a seam.
fn update_edge_pcurves(e: &Edge, c1: &HCurve2d, c2: &HCurve2d, f: &Face, tol: f64) -> Result<()> {
    let [c1, c2] = [c1, c2].map(|c| Some(untrimmed_curve2d(c.clone())));
    Ok(Builder.update_edge_pcurves_face(e, c1, c2, f, tol)?)
}

/// The two pcurves of the image `oe` of the seam `e`: `c` as `e` lies in its face, `c_reversed` for the other way.
fn update_edge_seam(oe: &Edge, e: &Edge, c: &HCurve2d, c_reversed: &HCurve2d, f: &Face) -> Result<()> {
    let tol = bt::tolerance_edge(e);
    if e.orientation() == Orientation::Forward {
        update_edge_pcurves(oe, c, c_reversed, f, tol)
    } else {
        update_edge_pcurves(oe, c_reversed, c, f, tol)
    }
}

/// `ComputeCurve3d`: the 3D curve of an edge on a plane or on an iso curve of an elementary surface. Other edges get
/// none here: `MakeShells` builds the curves of the edges of the result that have none.
fn compute_curve3d(edge: &Edge, curve: &HCurve2d, surf: &HSurface, loc: &Location, tol: f64) -> Result<()> {
    let c = Geom2dAdaptorCurve::new(curve)?;
    let s = GeomAdaptorSurface::new(surf)?;
    let sty = s.get_type();
    if sty == SurfaceType::Plane {
        let c3d = geom_api::to3d(curve, &s.plane()?)?;
        return update_edge_curve(edge, Some(&c3d), loc, tol);
    }
    if c.get_type() != CurveType::Line {
        return Ok(());
    }
    let line = c.line()?;
    let (d, p) = (*line.direction(), *line.location());
    let ang = precision::angular();
    // C++ turns about X ^ Y, which is the main direction reversed in a left-handed frame.
    let turned = |mut ci: Circ, axis: &Ax3| -> Result<Circ> {
        ci.rotate(&Ax1::new(*axis.location(), axis.x_direction().crossed(axis.y_direction())?), p.x());
        Ok(ci)
    };
    let circle = |ci: Circ, reversed: bool| {
        let mut circle = Circle::from_circ(&ci);
        if reversed {
            circle.reverse();
        }
        update_edge_curve(edge, Some(&Arc::new(Curve::Circle(circle))), loc, tol)
    };
    let straight = |mut l: Lin, reversed: bool| {
        let mut tr = Vec3::from_dir(l.direction());
        tr.multiply(p.y());
        l.translate(&tr);
        let mut line = Line::from_lin(&l);
        if reversed {
            line.reverse();
        }
        update_edge_curve(edge, Some(&Arc::new(Curve::Line(line))), loc, tol)
    };
    if d.is_parallel(&DX2D, ang) {
        let reversed = d.is_opposite(&DX2D, ang);
        let (axis, ci) = match sty {
            SurfaceType::Sphere => {
                if (p.y().abs() - PI / 2.).abs() < precision::p_confusion() {
                    return Ok(Builder.degenerated(edge, true)?);
                }
                let sph = s.sphere()?;
                (*sph.position(), elslib::sphere_v_iso(sph.position(), sph.radius(), p.y()))
            }
            SurfaceType::Cylinder => {
                let cyl = s.cylinder()?;
                (*cyl.position(), elslib::cylinder_v_iso(cyl.position(), cyl.radius(), p.y()))
            }
            SurfaceType::Cone => {
                let cone = s.cone()?;
                let ci = elslib::cone_v_iso(cone.position(), cone.ref_radius(), cone.semi_angle(), p.y());
                (*cone.position(), ci)
            }
            SurfaceType::Torus => {
                let tore = s.torus()?;
                let ci = elslib::torus_v_iso(tore.position(), tore.major_radius(), tore.minor_radius(), p.y());
                (*tore.position(), ci)
            }
            _ => return Ok(()),
        };
        return circle(turned(ci, &axis)?, reversed);
    }
    if d.is_parallel(&DY2D, ang) {
        let reversed = d.is_opposite(&DY2D, ang);
        return match sty {
            SurfaceType::Sphere => {
                let sph = s.sphere()?;
                let axis = sph.position();
                let mut ci = elslib::sphere_u_iso(axis, sph.radius(), 0.);
                // The parameter of the circle is V when it starts at P.Y().
                let d_rev = axis.x_direction().crossed(axis.direction())?;
                ci.rotate(&Ax1::new(*axis.location(), d_rev), p.y());
                circle(turned(ci, axis)?, reversed)
            }
            SurfaceType::Cylinder => {
                let cyl = s.cylinder()?;
                straight(elslib::cylinder_u_iso(cyl.position(), cyl.radius(), p.x()), reversed)
            }
            SurfaceType::Cone => {
                let cone = s.cone()?;
                straight(elslib::cone_u_iso(cone.position(), cone.ref_radius(), cone.semi_angle(), p.x()), reversed)
            }
            SurfaceType::Torus => {
                let tore = s.torus()?;
                let mut ci = elslib::torus_u_iso(tore.position(), tore.major_radius(), tore.minor_radius(), p.x());
                let around = *ci.axis();
                ci.rotate(&around, p.y());
                circle(ci, reversed)
            }
            _ => Ok(()),
        };
    }
    Ok(())
}
