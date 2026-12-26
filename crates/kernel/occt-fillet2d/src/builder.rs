// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ChFi2d_Builder (ChFi2d_Builder.hxx/.lxx/.cxx, ChFi2d_Builder_0.cxx): fillets and chamfers on the outline of a plane
//! face, between edges that are lines or circular arcs on it.

use crate::chfi2d::{common_vertex, find_connected_edges, ConstructionError};
use crate::error::{Error, Result};
use occt_brepadaptor::{BRepAdaptorCurve, BRepAdaptorSurface};
use occt_brepbuilder::make_edge::{EdgeError, MakeEdge};
use occt_brepbuilder::make_face::{plane, MakeFace};
use occt_brepbuilder2::brep_lib::build_curves3d;
use occt_brepbuilder2::gcpnts::AbscissaPoint;
use occt_brepbuilder2::make_edge::MakeEdgeP;
use occt_gcc::geom2d::{Circ2d2TanRad, QualifiedCurve};
use occt_gcc::Position;
use occt_geom::geom2d::{Circle2d, Curve2d, HCurve2d};
use occt_geom::{Curve, CurveType, Geom2dAdaptorCurve, HSurface, Line, Plane, Surface};
use occt_gp::{elclib, precision, Ax1, Dir, Pnt, Pnt2d, Vec2d, Vec3};
use occt_int2d::GInter;
use occt_topo::brep::{tool, Continuity};
use occt_topo::top_exp::{self, Explorer};
use occt_topo::top_tools::IndexedMapOfShape;
use occt_topo::topods::{self, Builder as BRepBuilder, Edge, Face, Vertex};
use occt_topo::{Orientation, Shape, ShapeEnum};
use std::f64::consts::PI;
use std::sync::Arc;
use ConstructionError as Status;

/// ChFi2d_Builder.
///
/// After each call [`Builder::status`] says whether it worked; an edge that is returned with another status than
/// `IsDone` is null.
#[derive(Clone, Debug)]
pub struct Builder {
    status: Status,
    ref_face: Face,
    new_face: Face,
    fillets: Vec<Edge>,
    chamfers: Vec<Edge>,
    /// The edges of the first face with what is left of them. OCCT keeps them in a hash map.
    history: Vec<(Edge, Edge)>,
}

impl Default for Builder {
    fn default() -> Self {
        Builder {
            status: Status::NotPlanar,
            ref_face: Face::default(),
            new_face: Face::default(),
            fillets: Vec::new(),
            chamfers: Vec::new(),
            history: Vec::new(),
        }
    }
}

/// What an edge added by the builder is.
#[derive(Clone, Copy, PartialEq)]
enum Kind {
    Fillet,
    Chamfer,
}

impl Builder {
    /// ChFi2d_Builder(F): the outline may be closed or open.
    pub fn new(f: &Face) -> Result<Builder> {
        let mut b = Builder::default();
        b.init(f)?;
        if b.status == Status::Ready {
            build_curves3d(b.new_face.as_shape(), 1.0e-5, Continuity::C1, 14, 0)?;
        }
        Ok(b)
    }

    /// Init(F)
    pub fn init(&mut self, f: &Face) -> Result<()> {
        if f.is_null() {
            self.status = Status::NoFace;
            return Ok(());
        }
        self.fillets.clear();
        self.chamfers.clear();
        self.history.clear();
        if !is_plane(f) {
            self.status = Status::NotPlanar;
            return Ok(());
        }
        self.ref_face = f.clone();
        self.new_face = f.oriented(Orientation::Forward);
        self.status = Status::Ready;
        Ok(())
    }

    /// Init(RefFace, ModFace): goes on with a face that already has fillets and chamfers.
    pub fn init_modified(&mut self, ref_face: &Face, mod_face: &Face) -> Result<()> {
        if ref_face.is_null() || mod_face.is_null() {
            self.status = Status::NoFace;
            return Ok(());
        }
        self.init(ref_face)?;
        if self.status != Status::Ready {
            return Ok(());
        }
        self.new_face = mod_face.oriented(Orientation::Forward);

        // The edges that the first face does not have are what is left of its edges, or fillets and chamfers.
        let mut ref_edges = IndexedMapOfShape::new();
        top_exp::map_shapes(self.ref_face.as_shape(), ShapeEnum::Edge, &mut ref_edges);
        for current in edges_of(&self.new_face) {
            if ref_edges.contains(current.as_shape()) {
                continue;
            }
            if let Some(basis) = issued_from(&current, &ref_edges) {
                self.bind(&basis, &current);
                continue;
            }
            match tool::curve(&current).0.as_deref() {
                Some(Curve::Circle(_)) => self.fillets.push(current),
                Some(Curve::Line(_)) => self.chamfers.push(current),
                _ => {
                    self.status = Status::InitialisationError;
                    return Ok(());
                }
            }
        }
        Ok(())
    }

    /// AddFillet: rounds the corner at the vertex. Returns the fillet.
    pub fn add_fillet(&mut self, v: &Vertex, radius: f64) -> Result<Edge> {
        let Some((adj1, adj2)) = self.connected(v) else {
            return Ok(Edge::default());
        };
        if !self.is_authorized(&adj1, &adj2)? {
            return Ok(Edge::default());
        }
        let (fillet, extr1, extr2) = self.build_fillet_edge(v, &adj1, &adj2, radius)?;
        self.trim_and_add(Kind::Fillet, v, &adj1, &adj2, fillet, &extr1, &extr2)
    }

    /// ModifyFillet: gives the fillet another radius.
    pub fn modify_fillet(&mut self, fillet: &Edge, radius: f64) -> Result<Edge> {
        let v = self.remove_fillet(fillet)?;
        self.add_fillet(&v, radius)
    }

    /// RemoveFillet: brings the corner back and returns its vertex.
    pub fn remove_fillet(&mut self, fillet: &Edge) -> Result<Vertex> {
        self.remove(Kind::Fillet, fillet)
    }

    /// AddChamfer(E1, E2, D1, D2): cuts the corner between two edges at these distances from it.
    pub fn add_chamfer(&mut self, e1: &Edge, e2: &Edge, d1: f64, d2: f64) -> Result<Edge> {
        if e1.is_null() || e2.is_null() {
            return Err(Error::NullObject("ChFi2d_Builder::AddChamfer: an edge"));
        }
        let Some(v) = common_vertex(e1, e2) else {
            return Ok(Edge::default());
        };
        if !self.is_authorized(e1, e2)? {
            return Ok(Edge::default());
        }
        // The edges as the face has them, the first one first. As in OCCT it does not matter whether more than two meet
        // at the vertex: the corner between the first two is cut.
        let (mut ee1, mut ee2);
        (self.status, ee1, ee2) = find_connected_edges(&self.new_face, &v);
        if ee1.is_same(e2) {
            let orient = ee1.orientation();
            ee1 = ee2;
            ee2 = e2.oriented(orient);
        }
        let (chamfer, extr1, extr2) = self.build_chamfer_edge(&v, &ee1, &ee2, d1, d2)?;
        self.trim_and_add(Kind::Chamfer, &v, &ee1, &ee2, chamfer, &extr1, &extr2)
    }

    /// AddChamfer(E, V, D, Ang): cuts the corner at the vertex from the distance `d` on the edge `e`, at an angle in
    /// radians to that edge.
    pub fn add_chamfer_angle(&mut self, e: &Edge, v: &Vertex, d: f64, ang: f64) -> Result<Edge> {
        let Some((mut adj1, mut adj2)) = self.connected(v) else {
            return Ok(Edge::default());
        };
        if adj2.is_same(e) {
            let orient = adj2.orientation();
            adj2 = adj1;
            adj1 = e.oriented(orient);
        }
        if !self.is_authorized(&adj1, &adj2)? {
            return Ok(Edge::default());
        }
        let (chamfer, extr1, extr2) = self.build_chamfer_edge_angle(v, &adj1, d, ang, &adj2)?;
        self.trim_and_add(Kind::Chamfer, v, &adj1, &adj2, chamfer, &extr1, &extr2)
    }

    /// ModifyChamfer(Chamfer, E1, E2, D1, D2): gives the chamfer other distances.
    pub fn modify_chamfer(&mut self, chamfer: &Edge, _e1: &Edge, e2: &Edge, d1: f64, d2: f64) -> Result<Edge> {
        let v = self.remove_chamfer(chamfer)?;
        let Some((mut adj1, mut adj2)) = self.connected(&v) else {
            return Ok(Edge::default());
        };
        if adj1.is_same(e2) {
            let orient = adj1.orientation();
            adj1 = adj2;
            adj2 = e2.oriented(orient);
        }
        self.add_chamfer(&adj1, &adj2, d1, d2)
    }

    /// ModifyChamfer(Chamfer, E, D, Ang): gives the chamfer another distance and angle.
    pub fn modify_chamfer_angle(&mut self, chamfer: &Edge, e: &Edge, d: f64, ang: f64) -> Result<Edge> {
        let v = self.remove_chamfer(chamfer)?;
        let Some((adj1, adj2)) = self.connected(&v) else {
            return Ok(Edge::default());
        };
        let adj = if adj1.is_same(e) { adj1 } else { adj2 };
        self.add_chamfer_angle(&adj, &v, d, ang)
    }

    /// RemoveChamfer: brings the corner back and returns its vertex.
    pub fn remove_chamfer(&mut self, chamfer: &Edge) -> Result<Vertex> {
        self.remove(Kind::Chamfer, chamfer)
    }

    /// Result(): the face with its fillets and chamfers.
    pub fn result(&self) -> Face {
        self.new_face.oriented(self.ref_face.orientation())
    }
    /// IsModified() and HasDescendant()
    pub fn is_modified(&self, e: &Edge) -> bool {
        self.history.iter().any(|(k, _)| k.is_same(e))
    }
    /// FilletEdges()
    pub fn fillet_edges(&self) -> &[Edge] {
        &self.fillets
    }
    /// ChamferEdges()
    pub fn chamfer_edges(&self) -> &[Edge] {
        &self.chamfers
    }
    /// DescendantEdge(): what is left of an edge of the first face.
    pub fn descendant_edge(&self, e: &Edge) -> Result<&Edge> {
        self.history
            .iter()
            .find(|(k, _)| k.is_same(e))
            .map(|(_, d)| d)
            .ok_or(Error::NoSuchObject("NCollection_DataMap::Find"))
    }
    /// BasisEdge(): the edge of the first face that `e` is left of, or `e` itself.
    pub fn basis_edge(&self, e: &Edge) -> Edge {
        self.history
            .iter()
            .find(|(_, d)| d.is_same(e))
            .map_or(e, |(k, _)| k)
            .clone()
    }
    /// Status()
    pub fn status(&self) -> ConstructionError {
        self.status
    }

    /// Sets the status by ChFi2d::FindConnectedEdges on the new face and returns the edges.
    fn connected(&mut self, v: &Vertex) -> Option<(Edge, Edge)> {
        let (e1, e2);
        (self.status, e1, e2) = find_connected_edges(&self.new_face, v);
        (self.status == Status::IsDone).then_some((e1, e2))
    }

    /// Whether the corner between the edges may get a fillet or a chamfer; NotAuthorized if not.
    fn is_authorized(&mut self, e1: &Edge, e2: &Edge) -> Result<bool> {
        let used = |e: &Edge| self.fillets.iter().chain(&self.chamfers).any(|f| f.is_same(e));
        let ok =
            !used(e1) && !used(e2) && is_line_or_circle(e1, &self.new_face)? && is_line_or_circle(e2, &self.new_face)?;
        if !ok {
            self.status = Status::NotAuthorized;
        }
        Ok(ok)
    }

    /// The end of AddFillet and AddChamfer: ComputeFillet or ComputeChamfer after the new edge was built, the new
    /// outline and the history.
    #[allow(clippy::too_many_arguments)]
    fn trim_and_add(
        &mut self,
        kind: Kind,
        v: &Vertex,
        e1: &Edge,
        e2: &Edge,
        new_edge: Edge,
        extr1: &Vertex,
        extr2: &Vertex,
    ) -> Result<Edge> {
        if self.status != Status::IsDone {
            return Ok(new_edge);
        }
        let (trim1, degen1) = build_new_edge(e1, v, extr1)?;
        let (trim2, degen2) = build_new_edge(e2, v, extr2)?;
        self.status = match (degen1, degen2) {
            (true, true) => Status::BothEdgesDegenerated,
            (true, false) => Status::FirstEdgeDegenerated,
            (false, true) => Status::LastEdgeDegenerated,
            (false, false) => Status::IsDone,
        };
        self.build_new_wire(e1, e2, &trim1, &new_edge, &trim2, degen1, degen2)?;
        let basis1 = self.basis_edge(e1);
        let basis2 = self.basis_edge(e2);
        match kind {
            Kind::Fillet => self.fillets.push(new_edge.clone()),
            Kind::Chamfer => self.chamfers.push(new_edge.clone()),
        }
        self.unbind(&basis1);
        if !degen1 && !basis1.is_same(&trim1) {
            self.bind(&basis1, &trim1);
        }
        self.unbind(&basis2);
        if !degen2 && !basis2.is_same(&trim2) {
            self.bind(&basis2, &trim2);
        }
        self.status = Status::IsDone;
        Ok(new_edge)
    }

    fn unbind(&mut self, e: &Edge) {
        self.history.retain(|(k, _)| !k.is_same(e));
    }
    fn bind(&mut self, e: &Edge, descendant: &Edge) {
        match self.history.iter_mut().find(|(k, _)| k.is_same(e)) {
            Some((_, d)) => *d = descendant.clone(),
            None => self.history.push((e.clone(), descendant.clone())),
        }
    }

    /// RemoveFillet and RemoveChamfer. They differ in where a rebuilt edge takes its orientation and location from:
    /// a fillet from the trimmed edge, a chamfer from the edge of the first face.
    fn remove(&mut self, kind: Kind, removed: &Edge) -> Result<Vertex> {
        let list = if kind == Kind::Fillet {
            &mut self.fillets
        } else {
            &mut self.chamfers
        };
        let Some(i) = list.iter().position(|e| e.is_same(removed)) else {
            return Ok(Vertex::default());
        };
        list.remove(i);

        // The edges on both sides and the edges of the first face they come from.
        let (first, last) = top_exp::vertices(removed, false);
        let Some((adj1, adj2)) = self.connected(&first) else {
            return Ok(Vertex::default());
        };
        let e1 = if adj1.is_same(removed) { adj2 } else { adj1 };
        let basis1 = self.basis_edge(&e1);
        let Some((adj1, adj2)) = self.connected(&last) else {
            return Ok(Vertex::default());
        };
        let e2 = if adj1.is_same(removed) { adj2 } else { adj1 };
        let basis2 = self.basis_edge(&e2);
        let Some(common) = common_vertex(&basis1, &basis2) else {
            self.status = Status::ConnexionError;
            return Ok(Vertex::default());
        };
        let (Some(connection1), Some(connection2)) = (common_vertex(&e1, removed), common_vertex(&e2, removed)) else {
            self.status = Status::ConnexionError;
            return Ok(common);
        };

        let mut made = None;
        let new1 = rebuilt_edge(kind, &e1, &basis1, &common, &connection1, &mut made)?;
        let new2 = rebuilt_edge(kind, &e2, &basis2, &common, &connection2, &mut made)?;

        let ends = [&e1, &e2, removed];
        let replace = |e: &Edge| {
            if *e == e1 {
                vec![new1.clone()]
            } else if *e == e2 {
                vec![new2.clone()]
            } else {
                Vec::new()
            }
        };
        self.new_face = self.with_edges_replaced(&ends, replace, None)?;

        self.unbind(&basis1);
        if !basis1.is_same(&new1) {
            self.bind(&basis1, &new1);
        }
        self.unbind(&basis2);
        if !basis2.is_same(&new2) {
            self.bind(&basis2, &new2);
        }
        Ok(common)
    }

    /// The new face with other edges in the place of those that are the same as one of `old`. `closed` is the mark of
    /// the wire that changes; without it that wire has none.
    ///
    /// Every other wire stays as it is. (Two wires that both hold old edges become one: they touch at the corner, and
    /// the new edge joins them.) OCCT puts all edges of the face into one wire, so a plate with holes became an invalid
    /// face.
    fn with_edges_replaced(
        &self,
        old: &[&Edge],
        mut replace: impl FnMut(&Edge) -> Vec<Edge>,
        closed: Option<bool>,
    ) -> Result<Face> {
        let b = BRepBuilder;
        let is_old = |e: &Edge| old.iter().any(|o| e.is_same(o));
        let new_wire = b.make_wire();
        let mut wires = Vec::new();
        let mut changed = false;
        for w in topods::Iterator::of(&self.new_face).filter(|s| s.shape_type() == ShapeEnum::Wire) {
            let edges = edges_of(&w);
            if !edges.iter().any(is_old) {
                wires.push(topods::wire(&w)?);
                continue;
            }
            for e in edges {
                if is_old(&e) {
                    for e in replace(&e) {
                        b.add(&new_wire, &e)?;
                    }
                } else {
                    b.add(&new_wire, &e)?;
                }
            }
            if !changed {
                wires.push(new_wire.clone());
                changed = true;
            }
        }
        if let Some(closed) = closed {
            new_wire.set_closed(closed);
        }
        // BRepLib_MakeFace on the plane of the first face.
        let p = plane(&BRepAdaptorSurface::new(&self.ref_face, true)?.plane()?);
        let [first, others @ ..] = &wires[..] else {
            return Err(Error::NullObject("ChFi2d_Builder: a face without a wire"));
        };
        let mut face = MakeFace::surface_wire(&p, first, false)?;
        for other in others {
            face.add(other)?;
        }
        // An open outline has no inside.
        if wires.iter().all(|w| tool::is_closed(w)) {
            face.check_inside()?;
        }
        Ok(face.face_result()?.clone())
    }

    /// BuildNewWire: the outline with the new edge between what is left of its two edges.
    #[allow(clippy::too_many_arguments)]
    fn build_new_wire(
        &mut self,
        old1: &Edge,
        old2: &Edge,
        e1: &Edge,
        new_edge: &Edge,
        e2: &Edge,
        degen1: bool,
        degen2: bool,
    ) -> Result<()> {
        let mut closed = true;
        let ex = Explorer::find(self.ref_face.as_shape(), ShapeEnum::Wire);
        if ex.more() {
            closed = ex.current().closed();
        }
        let mut is_added = false;
        let replace = |e: &Edge| {
            let (trimmed, degenerated) = if *e == *old1 { (e1, degen1) } else { (e2, degen2) };
            let mut edges = Vec::new();
            if !degenerated {
                edges.push(trimmed.clone());
            }
            if !is_added {
                edges.push(new_edge.clone());
                is_added = true;
            }
            edges
        };
        self.new_face = self.with_edges_replaced(&[old1, old2], replace, Some(closed))?;
        Ok(())
    }

    /// BuildFilletEdge: the fillet and the vertices where it meets the two edges.
    fn build_fillet_edge(
        &mut self,
        v: &Vertex,
        adj1: &Edge,
        adj2: &Edge,
        radius: f64,
    ) -> Result<(Edge, Vertex, Vertex)> {
        let none = || (Edge::default(), Vertex::default(), Vertex::default());
        let oe1 = adj1.orientation();
        let e1 = adj1.oriented(Orientation::Forward);
        let e2 = adj2.oriented(Orientation::Forward);
        let (v1, v2) = (top_exp::first_vertex(adj1, false), top_exp::last_vertex(adj1, false));
        let (v3, v4) = (top_exp::first_vertex(adj2, false), top_exp::last_vertex(adj2, false));

        // The parameters of the corner and of the other end on both edges.
        let (param1, param2, o1) = if v1.is_same(v) {
            (tool::parameter(&v1, &e1)?, tool::parameter(&v2, &e1)?, v2.orientation())
        } else {
            (tool::parameter(&v2, &e1)?, tool::parameter(&v1, &e1)?, v1.orientation())
        };
        let (param3, param4) = if v3.is_same(v) {
            (tool::parameter(&v3, &e2)?, tool::parameter(&v4, &e2)?)
        } else {
            (tool::parameter(&v4, &e2)?, tool::parameter(&v3, &e2)?)
        };

        let (c1, ufirst1, ulast1) = pcurve(&e1, &self.new_face)?;
        let (c2, ufirst2, ulast2) = pcurve(&e2, &self.new_face)?;
        let (basis1, basis2) = (basis_curve(&c1), basis_curve(&c2));
        let (_, ve1, sens1) = corner_tangent(&basis1, param1)?;
        // The second curve's point is the one that the distances below are taken from.
        let (p, ve2, sens2) = corner_tangent(&basis2, param3)?;

        let mut cross = ve1.crossed(&ve2);
        if ve1.is_parallel(&ve2, precision::angular())? {
            // The edges are parallel at the corner: they go on without one, or turn back on themselves.
            cross = 0.0;
            let ve3 = if param1 < param2 { -ve1 } else { ve1 };
            let ve4 = if param3 > param4 { -ve2 } else { ve2 };
            if !ve4.is_opposite(&ve3, precision::angular())? {
                self.status = Status::TangencyError;
                return Ok(none());
            }
        }

        // The side of each curve on which the fillet lies.
        let side = |inside: bool, sens: bool| {
            if inside == sens {
                Position::Enclosed
            } else {
                Position::Outside
            }
        };
        let (qual1, qual2) = if cross < 0.0 {
            (side(param3 > param4, sens1), side(param1 <= param2, sens2))
        } else {
            (side(param3 <= param4, sens1), side(param1 > param2, sens2))
        };

        let tol = precision::confusion();
        let (a1, a2) = (Geom2dAdaptorCurve::new(&basis1)?, Geom2dAdaptorCurve::new(&basis2)?);
        let fillet = Circ2d2TanRad::curve_curve(
            &QualifiedCurve::new(&a1, qual1),
            &QualifiedCurve::new(&a2, qual2),
            radius,
            tol,
        )?;
        if !fillet.is_done() || fillet.nb_solutions()? == 0 {
            self.status = Status::ComputationError;
            return Ok(none());
        }
        self.status = Status::IsDone;

        // The solution that touches the edge nearest to the corner.
        let is_line1 = matches!(&*basis1, Curve2d::Line(_));
        let is_circle1 = matches!(&*basis1, Curve2d::Circle(_));
        let is_circle2 = matches!(&*basis2, Curve2d::Circle(_));
        let mut numsol = 1;
        let mut dist1 = 1.0e40;
        for nsol in 1..=fillet.nb_solutions()? {
            let (_, pu2, ptg1) = fillet.tangency1(nsol)?;
            let (inside, dist);
            if is_line1 {
                dist = ptg1.distance(&p);
                inside = (pu2 < param1 && pu2 > param2) || (pu2 < param2 && pu2 > param1);
            } else {
                let (_, ppu2, ptg2) = fillet.tangency2(nsol)?;
                dist = ptg2.distance(&p);
                inside = if is_circle2 && holds_origin(param3, param4) {
                    inside_over_origin(ppu2, param3, param4)
                } else {
                    (ppu2 < param3 && ppu2 > param4) || (ppu2 < param4 && ppu2 > param3)
                };
            }
            if inside && dist < dist1 {
                numsol = nsol;
                dist1 = dist;
            }
        }
        let cir = fillet.this_solution(numsol)?;
        let circle: HCurve2d = Arc::new(Curve2d::Circle(Circle2d::from_circ2d(&cir)));
        let surface = BRepAdaptorSurface::new(&self.ref_face, true)?;
        let ref_surf: HSurface = Arc::new(Surface::Plane(Plane::from_pln(&surface.plane()?)));
        let (mut u1, u2, ptg1) = fillet.tangency1(numsol)?;
        let (mut vv1, vv2, ptg2) = fillet.tangency2(numsol)?;

        // The fillet has to touch the edges, not only their curves.
        let on_edge = |u: f64, corner: f64, end: f64, circle: bool| {
            if circle && holds_origin(corner, end) {
                inside_over_origin(u, corner, end)
            } else {
                (u < corner && u >= end) || (u <= end && u > corner)
            }
        };
        if !on_edge(u2, param1, param2, is_circle1) || !on_edge(vv2, param3, param4, is_circle2) {
            self.status = Status::ComputationError;
            return Ok(none());
        }

        let b = BRepBuilder;
        let vertex_at = |ptg: &Pnt2d, u: f64, (first, vf): (f64, &Vertex), (last, vl): (f64, &Vertex)| {
            let pnt = surface.d0(ptg.x(), ptg.y())?;
            Ok::<_, Error>(if (u - last).abs() <= precision::p_confusion() {
                vl.clone()
            } else if (u - first).abs() <= precision::p_confusion() {
                vf.clone()
            } else {
                b.make_vertex(&pnt, tol)
            })
        };
        let extr1 = vertex_at(&ptg1, u2, (ufirst1, &v1), (ulast1, &v2))?;
        let extr2 = vertex_at(&ptg2, vv2, (ufirst2, &v3), (ulast2, &v4))?;

        // The direction of the first edge and of the fillet where they meet.
        let vec_xy = |v: &Vertex| {
            let p = tool::pnt(v);
            Pnt2d::new(p.x(), p.y())
        };
        let sommet = vec_xy(v);
        let (ptg1, vec) = elclib::d1_circ2d(u1, &cir);
        let mut vec1 = match &*basis1 {
            Curve2d::Circle(c) => {
                let c = c.circ2d();
                elclib::d1_circ2d(elclib::parameter_circ2d(&c, &ptg1), &c).1
            }
            Curve2d::Line(l) => {
                let l = l.lin2d();
                elclib::d1_lin2d(elclib::parameter_lin2d(&l, &sommet), &l).1
            }
            _ => Vec2d::default(),
        };
        if oe1 == Orientation::Reversed {
            vec1.reverse();
        }
        let sense = vec1.dot(&vec) > 0.0;
        if u1 > vv1 && u1 > 2.0 * PI {
            (u1, vv1) = elclib::adjust_periodic(0.0, 2.0 * PI, precision::confusion(), u1, vv1);
        }
        let make = |forward: bool| -> Result<Edge> {
            let m = if forward {
                MakeEdge::pcurve_vertices_params(&circle, &ref_surf, &extr1, &extr2, u1, vv1)?
            } else {
                MakeEdge::pcurve_vertices_params(&circle, &ref_surf, &extr2, &extr1, vv1, u1)?
            };
            Ok(m.edge()?.clone())
        };
        let from_first = (o1 == Orientation::Forward && oe1 == Orientation::Forward)
            || (o1 == Orientation::Reversed && oe1 == Orientation::Reversed);
        let mut fillet_edge = make(from_first)?;
        if !sense {
            let s1 = fillet_edge.orientation();
            fillet_edge = make(!from_first)?;
            fillet_edge.set_orientation(if s1 == Orientation::Forward {
                Orientation::Reversed
            } else {
                Orientation::Forward
            });
        }
        build_curves3d(fillet_edge.as_shape(), 1.0e-5, Continuity::C1, 14, 0)?;
        Ok((fillet_edge, extr1, extr2))
    }

    /// BuildChamferEdge(V, AdjEdge1, AdjEdge2, D1, D2, ...): the chamfer and its vertices.
    fn build_chamfer_edge(
        &mut self,
        v: &Vertex,
        adj1: &Edge,
        adj2: &Edge,
        d1: f64,
        d2: f64,
    ) -> Result<(Edge, Vertex, Vertex)> {
        if d1 <= 0.0 || d2 <= 0.0 {
            self.status = Status::ParametersError;
            return Ok(Default::default());
        }
        let (p1, param1) = point_at_distance(v, adj1, d1)?;
        let (p2, param2) = point_at_distance(v, adj2, d2)?;
        let line = Line::from_pnt_dir(p1, Dir::from_vec(Vec3::from_points(&p1, &p2))?);
        self.chamfer_edge(v, adj1, adj2, line, (p1, param1), (p2, param2))
    }

    /// BuildChamferEdge(V, AdjEdge1, D, Ang, AdjEdge2, ...): the chamfer and its vertices.
    fn build_chamfer_edge_angle(
        &mut self,
        v: &Vertex,
        adj1: &Edge,
        d: f64,
        ang: f64,
        adj2: &Edge,
    ) -> Result<(Edge, Vertex, Vertex)> {
        if d <= 0.0 || ang <= 0.0 {
            self.status = Status::ParametersError;
            return Ok(Default::default());
        }
        let (p1, param1) = point_at_distance(v, adj1, d)?;
        let p = tool::pnt(v);
        let my_vec = Vec3::from_points(&p1, &p);

        // The tangent of the second edge at the corner, away from it.
        let c = BRepAdaptorCurve::on_face(adj2, &self.ref_face)?;
        let mut at = c.d1(c.first_parameter())?;
        if at.p.distance(&p) > precision::confusion() {
            at = c.d1(c.last_parameter())?;
        }
        let (v1, v2) = top_exp::vertices(adj2, false);
        let orient = if v1.is_same(v) {
            v1.orientation()
        } else {
            v2.orientation()
        };
        let mut tan = at.d1;
        if orient == Orientation::Reversed {
            tan.multiply(-1.0);
        }

        let rot_axe = Ax1::new(p1, Dir::from_vec(tan.crossed(&my_vec))?);
        let line = Line::from_pnt_dir(p1, Dir::from_vec(my_vec.rotated(&rot_axe, -ang))?);
        let (p2, param2) = point_on_line(&self.ref_face, &line, adj2)?;
        self.chamfer_edge(v, adj1, adj2, line, (p1, param1), (p2, param2))
    }

    /// The end of both BuildChamferEdge: the edge from `p1` to `p2` on the line, oriented like the outline, and the
    /// vertices oriented as the ends they replace and put on the two edges.
    fn chamfer_edge(
        &mut self,
        v: &Vertex,
        adj1: &Edge,
        adj2: &Edge,
        line: Line,
        (p1, param1): (Pnt, f64),
        (p2, param2): (Pnt, f64),
    ) -> Result<(Edge, Vertex, Vertex)> {
        let tol = precision::confusion();
        let b = BRepBuilder;
        let extr1 = b.make_vertex(&p1, tol).oriented(Orientation::Forward);
        let extr2 = b.make_vertex(&p2, tol).oriented(Orientation::Reversed);
        let param = elclib::parameter_lin(&line.lin(), &p2);
        let chamfer = b.make_edge(Some(Arc::new(Curve::Line(line))), tol);
        b.range(&chamfer, 0.0, param, false)?;
        b.add(&chamfer, &extr1)?;
        b.update_vertex_on_edge(&extr1, 0.0, &chamfer, tol)?;
        b.add(&chamfer, &extr2)?;
        b.update_vertex_on_edge(&extr2, param, &chamfer, tol)?;
        let chamfer = oriented_chamfer(&chamfer, adj1, v);

        let as_the_corner = |extr: &Vertex, adj: &Edge| {
            let v1 = top_exp::first_vertex(adj, false);
            let v2 = top_exp::last_vertex(adj, false);
            extr.oriented(if v1.is_same(v) {
                v1.orientation()
            } else {
                v2.orientation()
            })
        };
        let extr1 = as_the_corner(&extr1, adj1);
        let extr2 = as_the_corner(&extr2, adj2);
        b.update_vertex_on_edge(&extr1, param1, adj1, tol)?;
        b.update_vertex_on_edge(&extr2, param2, adj2, tol)?;
        self.status = Status::IsDone;
        Ok((chamfer, extr1, extr2))
    }
}

/// Whether the face lies on a Geom_Plane.
fn is_plane(f: &Face) -> bool {
    matches!(tool::surface(f).0.as_deref(), Some(Surface::Plane(_)))
}

/// The edges of a face or a wire in the order of TopExp_Explorer.
fn edges_of(s: &Shape) -> Vec<Edge> {
    let mut edges = Vec::new();
    let mut ex = Explorer::find(s, ShapeEnum::Edge);
    while ex.more() {
        occt_parallel::tick();
        edges.push(Edge::from_shape_unchecked(ex.current().clone()));
        ex.next();
    }
    edges
}

/// IsIssuedFrom: the edge of the map that lies on the same curve and holds an end of `e`, oriented like `e`.
fn issued_from(e: &Edge, map: &IndexedMapOfShape) -> Option<Edge> {
    let (c1, _, f1, l1) = tool::curve(e);
    map.iter().find_map(|s| {
        let current = Edge::from_shape_unchecked(s.clone());
        let (c2, _, f2, l2) = tool::curve(&current);
        let same = match (&c1, &c2) {
            (Some(a), Some(b)) => Arc::ptr_eq(a, b),
            (None, None) => true,
            _ => false,
        };
        let between = |x: f64, a: f64, b: f64| x > a && x < b;
        let inside = between(f1, f2, l2) || between(l1, f2, l2) || between(f1, l2, f2) || between(l1, l2, f2);
        (same && inside).then(|| current.oriented(e.orientation()))
    })
}

/// The curve of the edge on the face with its range.
fn pcurve(e: &Edge, f: &Face) -> Result<(HCurve2d, f64, f64)> {
    let (c, first, last, _) = tool::curve_on_surface(e, f);
    Ok((
        c.ok_or(Error::NullObject("ChFi2d_Builder: an edge without a curve on the face"))?,
        first,
        last,
    ))
}

/// The curve, or what a Geom2d_TrimmedCurve is cut from.
fn basis_curve(c: &HCurve2d) -> HCurve2d {
    match &**c {
        Curve2d::Trimmed(t) => t.basis_curve().clone(),
        _ => c.clone(),
    }
}

/// IsLineOrCircle
fn is_line_or_circle(e: &Edge, f: &Face) -> Result<bool> {
    if e.is_null() {
        return Err(Error::NullObject("ChFi2d_Builder: an edge"));
    }
    Ok(matches!(
        &*basis_curve(&pcurve(e, f)?.0),
        Curve2d::Circle(_) | Curve2d::Line(_)
    ))
}

/// The point and the tangent of a line or circle at a parameter, and whether its left side is its inside.
fn corner_tangent(c: &HCurve2d, u: f64) -> Result<(Pnt2d, Vec2d, bool)> {
    match &**c {
        Curve2d::Circle(c) => {
            let c = c.circ2d();
            let (p, v) = elclib::d1_circ2d(u, &c);
            Ok((p, v, c.is_direct()))
        }
        Curve2d::Line(l) => {
            let (p, v) = elclib::d1_lin2d(u, &l.lin2d());
            Ok((p, v, true))
        }
        _ => Err(Error::TypeMismatch("ChFi2d_Builder: neither a line nor a circle")),
    }
}

/// Whether an arc between two parameters runs over the origin of its circle.
fn holds_origin(a: f64, b: f64) -> bool {
    (2.0 * PI < a && 2.0 * PI > b) || (2.0 * PI < b && 2.0 * PI > a)
}

/// Whether `u` in [0, 2 PI) lies on an arc between two parameters that runs over the origin.
fn inside_over_origin(u: f64, a: f64, b: f64) -> bool {
    (a < u && u < 2.0 * PI)
        || (0.0 <= u && u < b - 2.0 * PI)
        || (b < u && u < 2.0 * PI)
        || (0.0 <= u && u < a - 2.0 * PI)
}

/// BuildNewEdge(E1, OldExtr, NewExtr, IsDegenerated): the edge with another vertex at one end, or the edge itself and
/// true when nothing would be left of it.
fn build_new_edge(e1: &Edge, old_extr: &Vertex, new_extr: &Vertex) -> Result<(Edge, bool)> {
    let (first_vertex, last_vertex) = top_exp::vertices(e1, false);
    let pnew = tool::pnt(new_extr);
    let curve = tool::curve_transformed(e1)?
        .0
        .ok_or(Error::NullObject("ChFi2d_Builder: an edge without a 3D curve"))?;
    let (made, other) = if first_vertex.is_same(old_extr) {
        (MakeEdgeP::curve_vertices(&curve, new_extr, &last_vertex)?, last_vertex)
    } else {
        (
            MakeEdgeP::curve_vertices(&curve, &first_vertex, new_extr)?,
            first_vertex,
        )
    };
    let punctual = pnew.distance(&tool::pnt(&other)) < precision::confusion();
    if made.error() == EdgeError::LineThroughIdenticPoints || punctual {
        return Ok((e1.clone(), true));
    }
    Ok((made.edge()?.oriented(e1.orientation()), false))
}

/// The edge `e` with its end at the removed fillet or chamfer back at the corner: the edge of the first face when the
/// other end is that edge's too.
///
/// `made` is what OCCT's one BRepLib_MakeEdge holds: an edge that cannot be built leaves the one built before it there,
/// and OCCT takes that. It happens on an outline of two edges, where the common vertex may be the wrong one.
fn rebuilt_edge(
    kind: Kind,
    e: &Edge,
    basis: &Edge,
    common: &Vertex,
    connection: &Vertex,
    made: &mut Option<Edge>,
) -> Result<Edge> {
    let (first_vertex, last_vertex) = top_exp::vertices(e, false);
    let (v1, v2) = top_exp::vertices(basis, false);
    let v = if v1.is_same(common) { v2 } else { v1 };
    if first_vertex.is_same(&v) || last_vertex.is_same(&v) {
        return Ok(basis.clone());
    }
    let (a, b) = if first_vertex.is_same(connection) {
        (common, &last_vertex)
    } else if last_vertex.is_same(connection) {
        (&first_vertex, common)
    } else {
        return Ok(Edge::default());
    };
    let curve = tool::curve(e)
        .0
        .ok_or(Error::NullObject("ChFi2d_Builder: an edge without a 3D curve"))?;
    let make_edge = MakeEdgeP::curve_vertices(&curve, a, b)?;
    let edge = match (make_edge.edge(), &*made) {
        (Err(_), Some(before)) => before.clone(),
        (edge, _) => edge?.clone(),
    };
    *made = Some(edge.clone());
    let like = if kind == Kind::Fillet { e } else { basis };
    Ok(edge.oriented(like.orientation()).located(like.location().clone()))
}

/// ComputePoint(V, E, D, Param): the point at the distance `d` from the vertex along the edge, and its parameter.
fn point_at_distance(v: &Vertex, e: &Edge, d: f64) -> Result<(Pnt, f64)> {
    if e.is_null() {
        return Err(Error::NullObject("ChFi2d_Builder: an edge that is not on the face"));
    }
    let c = BRepAdaptorCurve::new(e)?;
    let (v1, v2) = top_exp::vertices(e, false);
    match c.get_type() {
        CurveType::Line => {
            let (p1, p2) = (tool::pnt(&v1), tool::pnt(&v2));
            let mut my_vec = Vec3::from_points(&p1, &p2);
            my_vec.normalize()?;
            my_vec.multiply(d);
            let the_point = if v2.is_same(v) {
                my_vec.multiply(-1.0);
                p2.translated(&my_vec)
            } else {
                p1.translated(&my_vec)
            };
            let param = elclib::parameter_lin(&c.line()?, &the_point);
            Ok((c.d0(param)?, param))
        }
        CurveType::Circle => {
            let radius = c.circle()?.radius();
            let (param1, param2) = if v.is_same(&v1) {
                (tool::parameter(&v1, e)?, tool::parameter(&v2, e)?)
            } else {
                (tool::parameter(&v2, e)?, tool::parameter(&v1, e)?)
            };
            let delta_alpha = d / radius;
            let param = if param1 > param2 {
                param1 - delta_alpha
            } else {
                param1 + delta_alpha
            };
            Ok((c.d0(param)?, param))
        }
        _ => {
            let p = tool::pnt(if v.is_same(&v1) { &v1 } else { &v2 });
            let (first, last) = (c.first_parameter(), c.last_parameter());
            let from = if p.distance(&c.d0(first)?) <= precision::confusion() {
                first
            } else {
                last
            };
            // OCCT measures on the curve without the location of the edge.
            let cc = c.geom_curve();
            let param = AbscissaPoint::new(cc, d, from)?.parameter()?;
            Ok((cc.d0(param)?, param))
        }
    }
}

/// ComputePoint(F, L, E, Param): where the line first meets the curve of the edge on the face, and the parameter
/// there. As in OCCT the curve is not cut to the edge, and without a crossing the answer is the origin of the face.
fn point_on_line(f: &Face, l: &Line, e: &Edge) -> Result<(Pnt, f64)> {
    let surface = BRepAdaptorSurface::new(f, true)?;
    let lin = Arc::new(Curve::Line(*l));
    let lin2d = occt_extrema::geom_api::to_2d(&lin, &surface.plane()?)?
        .ok_or(Error::NullObject("GeomAPI::To2d: a line that is not on the plane"))?;
    let (c2d, ..) = pcurve(e, f)?;
    let (adaptor_l, adaptor_c) = (Geom2dAdaptorCurve::new(&lin2d)?, Geom2dAdaptorCurve::new(&c2d)?);
    let mut intersection = GInter::new();
    intersection.perform(
        &adaptor_l,
        &adaptor_c,
        precision::p_intersection(),
        precision::p_intersection(),
    )?;
    let (mut param_on_line, mut p2d, mut param) = (1.0e300, Pnt2d::default(), 0.0);
    if intersection.is_done() {
        for ip in intersection.points() {
            if ip.param_on_first() < param_on_line {
                p2d = *ip.value();
                param_on_line = ip.param_on_first();
                param = ip.param_on_second();
            }
        }
    }
    Ok((surface.d0(p2d.x(), p2d.y())?, param))
}

/// OrientChamfer: the chamfer oriented as the outline runs.
fn oriented_chamfer(chamfer: &Edge, e: &Edge, v: &Vertex) -> Edge {
    let orient = e.orientation();
    let (v1, v2) = top_exp::vertices(e, false);
    let v_orient = if v1.is_same(v) {
        v2.orientation()
    } else {
        v1.orientation()
    };
    let forward = (orient == Orientation::Forward && v_orient == Orientation::Forward)
        || (orient == Orientation::Reversed && v_orient == Orientation::Reversed);
    chamfer.oriented(if forward {
        Orientation::Forward
    } else {
        Orientation::Reversed
    })
}
