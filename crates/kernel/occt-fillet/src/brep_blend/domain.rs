// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! The domain of a surface as the walkers see it: `BRepTopAdaptor_TopolTool` and `BRepTopAdaptor_HVertex` for a face,
//! `Adaptor3d_TopolTool` and `Adaptor3d_HVertex` for a surface with its natural bounds.
//!
//! The iterators over arcs and over the vertices of an arc belong to the domain, as in the C++: whoever holds the handle
//! sees the same position.

use std::cell::{Cell, OnceCell, RefCell};
use std::rc::Rc;
use std::sync::Arc;

use occt_blend::error::{Error, Result};
use occt_blend::linear::{linear2, std_max, std_min};
use occt_brepadaptor::{BRepAdaptorCurve2d, BRepAdaptorSurface, Curve2dAdaptor, SurfaceAdaptor};
use occt_classify::fclass2d::FClass2d;
use occt_geom::Geom2dAdaptorCurve;
use occt_gp::Pnt2d;
use occt_intss::adaptor::topol_tool::TopolTool;
use occt_intss::adaptor::HVertexHandle;
use occt_topo::brep::tool as brep_tool;
use occt_topo::top_abs::{Orientation, ShapeEnum, State};
use occt_topo::top_exp::Explorer;
use occt_topo::{Edge, Face, Vertex};

use super::ext;
use super::tools::as_geom2d;

/// A restriction of a domain: `Adaptor2d_Curve2d`, which is a `BRepAdaptor_Curve2d` when it comes from a face.
#[derive(Clone, Debug)]
pub struct DomainArc {
    curve: Curve2dAdaptor,
    geom: Geom2dAdaptorCurve,
    edge: Option<(Edge, Face)>,
}

/// The handle of an arc. The C++ compares arcs by handle: `Rc::ptr_eq`.
pub type HArc = Rc<DomainArc>;

impl DomainArc {
    /// `BRepAdaptor_Curve2d(E, F)`.
    pub fn from_edge(edge: &Edge, face: &Face) -> Result<DomainArc> {
        let c = BRepAdaptorCurve2d::new(edge, face)?;
        Ok(DomainArc {
            curve: c.to_curve2d(),
            geom: c.adaptor().clone(),
            edge: Some((edge.clone(), face.clone())),
        })
    }

    /// An arc that is no edge of a face.
    pub fn from_curve(curve: Curve2dAdaptor) -> Result<DomainArc> {
        let geom = as_geom2d(&curve)?;
        Ok(DomainArc {
            curve,
            geom,
            edge: None,
        })
    }

    pub fn curve(&self) -> &Curve2dAdaptor {
        &self.curve
    }

    /// The curve as a `Geom2dAdaptor_Curve`.
    pub fn geom(&self) -> &Geom2dAdaptorCurve {
        &self.geom
    }

    /// `BRepAdaptor_Curve2d::Edge`.
    pub fn edge(&self) -> Option<&Edge> {
        self.edge.as_ref().map(|e| &e.0)
    }

    /// `BRepAdaptor_Curve2d::Face`.
    pub fn face(&self) -> Option<&Face> {
        self.edge.as_ref().map(|e| &e.1)
    }

    fn edge_and_face(&self, what: &'static str) -> Result<&(Edge, Face)> {
        self.edge.as_ref().ok_or(Error::NullObject(what))
    }
}

/// Handle of an `Adaptor3d_HVertex` or of a `BRepTopAdaptor_HVertex`.
#[derive(Clone, Debug)]
pub enum HVertex {
    /// A vertex of the face, found on the given arc.
    BRep(Vertex, HArc),
    /// An end of a natural bound.
    Natural(HVertexHandle),
}

impl HVertex {
    /// The vertex of the shape (`BRepTopAdaptor_HVertex::Vertex`).
    pub fn vertex(&self) -> Option<&Vertex> {
        match self {
            HVertex::BRep(v, _) => Some(v),
            HVertex::Natural(_) => None,
        }
    }

    /// `Value`. The vertex of a face has no point of its own, as in the C++.
    pub fn value(&self) -> Pnt2d {
        match self {
            HVertex::BRep(..) => Pnt2d::new(f64::MIN, f64::MIN),
            HVertex::Natural(v) => v.value(),
        }
    }

    pub fn orientation(&self) -> Orientation {
        match self {
            HVertex::BRep(v, _) => v.orientation(),
            HVertex::Natural(v) => v.orientation(),
        }
    }

    pub fn is_same(&self, other: &HVertex) -> Result<bool> {
        match (self, other) {
            (HVertex::BRep(a, _), HVertex::BRep(b, _)) => Ok(a.is_same(b)),
            (HVertex::Natural(a), HVertex::Natural(b)) => Ok(a.is_same(b)),
            // The C++ downcasts the other vertex and reads through a null handle.
            _ => Err(Error::NullObject("BRepTopAdaptor_HVertex::IsSame")),
        }
    }

    /// `Parameter(C)`: the parameter of the vertex on the arc.
    pub fn parameter(&self, c: &DomainArc) -> Result<f64> {
        match self {
            HVertex::BRep(v, _) => {
                let (e, f) = c.edge_and_face("BRepTopAdaptor_HVertex::Parameter")?;
                Ok(brep_tool::parameter_on_face(v, e, f)?)
            }
            HVertex::Natural(v) => {
                let l = c.curve.line()?;
                Ok(occt_gp::elclib::parameter_lin2d(&l, &v.value()))
            }
        }
    }

    /// `Resolution(C)`: the tolerance of the vertex as a length of the parameter of the arc.
    pub fn resolution(&self, arc: &DomainArc) -> Result<f64> {
        let v = match self {
            HVertex::BRep(v, _) => v,
            HVertex::Natural(v) => return Ok(v.resolution()),
        };
        let (e, f) = arc.edge_and_face("BRepTopAdaptor_HVertex::Resolution")?;
        let c = &arc.curve;
        let s = BRepAdaptorSurface::new(f, false)?.to_surface();
        let tv = brep_tool::tolerance_vertex(v);
        let p = brep_tool::parameter_on_face(v, e, f)?;
        let reversed = v.orientation() == Orientation::Reversed;
        let at = c.d1(p)?;
        let on_s = s.d1(at.p.x(), at.p.y())?;
        let mut dc = linear2(at.d1.x(), on_s.d1u, at.d1.y(), on_s.d1v);
        let mut mag = dc.magnitude();
        let t_ures = c.resolution(s.u_resolution(tv)?);
        let t_vres = c.resolution(s.v_resolution(tv)?);
        let res_uv1 = std_max(t_ures, t_vres);
        if mag < 1e-12 {
            return Ok(res_uv1);
        }
        // The solution is limited to ten million times the tolerance of the point.
        let mut res_uv = if tv > 1.0e7 * mag { 1.0e7 } else { tv / mag };

        let (umin, umax) = (c.first_parameter(), c.last_parameter());
        let inside = |pp: f64| {
            let mut pp = pp;
            if pp > umax {
                pp = umax;
            }
            if pp < umin {
                pp = umin;
            }
            pp
        };
        let moved = |by: f64| inside(if reversed { p + by } else { p - by });

        // Control.
        let mut p2d = c.value(moved(res_uv))?;
        let mut p1 = s.value(p2d.x(), p2d.y())?;
        let mut dist = on_s.p.distance(&p1);
        if dist > 1e-12 && (dist > 1.1 * tv || dist < 0.8 * tv) {
            // Refine if possible.
            let at = c.d1(moved(tv / dist))?;
            let there = s.d1(at.p.x(), at.p.y())?;
            dc = linear2(at.d1.x(), there.d1u, at.d1.y(), there.d1v);
            let mut dist1 = on_s.p.distance(&there.p);
            if (dist1 - tv).abs() < (dist - tv).abs() {
                // Take the result of the interpolation.
                res_uv = tv / dist;
                dist = dist1;
            }
            mag = dc.magnitude();
            if tv > 1.0e7 * mag {
                mag = tv * 1.0e-7;
            }
            p2d = c.value(moved(tv / mag))?;
            p1 = s.value(p2d.x(), p2d.y())?;
            dist1 = on_s.p.distance(&p1);
            if (dist1 - tv).abs() < (dist - tv).abs() {
                // Take the new estimate.
                res_uv = tv / mag;
            }
        }
        Ok(std_min(res_uv, res_uv1))
    }
}

enum Kind {
    /// The classifier is built on first use, with the tolerance of that call.
    Face(Face, OnceCell<Box<FClass2d>>),
    Natural(Arc<SurfaceAdaptor>),
}

/// The domain of a surface: its restrictions, their vertices, and which points lie inside.
pub struct Domain {
    kind: Kind,
    arcs: Vec<HArc>,
    at: Cell<usize>,
    vertices: RefCell<Vec<HVertex>>,
    at_vertex: Cell<usize>,
}

/// Handle of an `Adaptor3d_TopolTool`.
pub type HDomain = Rc<Domain>;

impl Domain {
    fn new(kind: Kind, arcs: Vec<HArc>) -> HDomain {
        Rc::new(Domain {
            kind,
            arcs,
            at: Cell::new(0),
            vertices: RefCell::new(Vec::new()),
            at_vertex: Cell::new(0),
        })
    }

    /// `BRepTopAdaptor_TopolTool(S)` for the surface of a face.
    pub fn from_face(face: &Face) -> Result<HDomain> {
        let face = face.oriented(Orientation::Forward);
        let mut arcs = Vec::new();
        let mut ex = Explorer::find(&face, ShapeEnum::Edge);
        while ex.more() {
            occt_parallel::tick();
            let e = Edge::try_from(ex.current().clone())?;
            arcs.push(Rc::new(DomainArc::from_edge(&e, &face)?));
            ex.next();
        }
        Ok(Domain::new(Kind::Face(face, OnceCell::new()), arcs))
    }

    /// `Adaptor3d_TopolTool(S)`: the finite bounds of the surface.
    #[allow(clippy::arc_with_non_send_sync)] // `TopolTool` takes an `Arc`.
    pub fn from_surface(s: &SurfaceAdaptor) -> Result<HDomain> {
        let s = Arc::new(s.clone());
        let arcs = {
            let tool = TopolTool::new(&s).map_err(ext)?;
            let mut arcs = Vec::new();
            for a in tool.arcs() {
                arcs.push(Rc::new(DomainArc::from_curve((**a).clone())?));
            }
            arcs
        };
        Ok(Domain::new(Kind::Natural(s), arcs))
    }

    /// The restrictions, in the order of the iterator.
    pub fn arcs(&self) -> &[HArc] {
        &self.arcs
    }

    /// `Init`.
    pub fn init(&self) {
        self.at.set(0);
    }

    pub fn more(&self) -> bool {
        self.at.get() < self.arcs.len()
    }

    pub fn next(&self) {
        self.at.set(self.at.get() + 1);
    }

    /// `Value`: the arc the iterator is on.
    pub fn value(&self) -> Result<HArc> {
        self.arcs
            .get(self.at.get())
            .cloned()
            .ok_or(Error::DomainError("Adaptor3d_TopolTool::Value"))
    }

    /// `Initialize(arc)` and `InitVertexIterator`.
    pub fn init_vertex_iterator(&self, arc: &HArc) -> Result<()> {
        let mut out = Vec::new();
        match &self.kind {
            Kind::Face(..) => {
                let (e, _) = arc.edge_and_face("BRepTopAdaptor_TopolTool::Initialize")?;
                let mut ex = Explorer::find(e, ShapeEnum::Vertex);
                while ex.more() {
                    occt_parallel::tick();
                    out.push(HVertex::BRep(Vertex::try_from(ex.current().clone())?, arc.clone()));
                    ex.next();
                }
            }
            Kind::Natural(s) => {
                let mut tool = TopolTool::new(s).map_err(ext)?;
                #[allow(clippy::arc_with_non_send_sync)]
                tool.initialize_arc(&Arc::new(arc.curve.clone())).map_err(ext)?;
                tool.init_vertex_iterator();
                while tool.more_vertex() {
                    occt_parallel::tick();
                    out.push(HVertex::Natural(tool.vertex().map_err(ext)?));
                    tool.next_vertex();
                }
            }
        }
        *self.vertices.borrow_mut() = out;
        self.at_vertex.set(0);
        Ok(())
    }

    pub fn more_vertex(&self) -> bool {
        self.at_vertex.get() < self.vertices.borrow().len()
    }

    pub fn next_vertex(&self) {
        self.at_vertex.set(self.at_vertex.get() + 1);
    }

    /// `Vertex`: the vertex the iterator is on.
    pub fn vertex(&self) -> Result<HVertex> {
        self.vertices
            .borrow()
            .get(self.at_vertex.get())
            .cloned()
            .ok_or(Error::DomainError("Adaptor3d_TopolTool::Vertex"))
    }

    /// `Identical(V1, V2)`.
    pub fn identical(&self, v1: &HVertex, v2: &HVertex) -> Result<bool> {
        v1.is_same(v2)
    }

    fn face_classifier<'a>(face: &Face, class: &'a OnceCell<Box<FClass2d>>, tol: f64) -> Result<&'a FClass2d> {
        if let Some(c) = class.get() {
            return Ok(c);
        }
        let _aside = occt_parallel::work::Aside::begin();
        let c = Box::new(FClass2d::new(face, tol).map_err(ext)?);
        Ok(class.get_or_init(|| c))
    }

    /// `Classify(P, Tol, RecadreOnPeriodic)`.
    pub fn classify(&self, p: Pnt2d, tol: f64, recadre_on_periodic: bool) -> Result<State> {
        match &self.kind {
            Kind::Face(face, class) => Self::face_classifier(face, class, tol)?
                .perform(&p, recadre_on_periodic)
                .map_err(ext),
            Kind::Natural(s) => Ok(TopolTool::new(s).map_err(ext)?.classify(&p, tol, recadre_on_periodic)),
        }
    }

    /// `IsThePointOn(P, Tol, RecadreOnPeriodic)`.
    pub fn is_the_point_on(&self, p: Pnt2d, tol: f64, recadre_on_periodic: bool) -> Result<bool> {
        match &self.kind {
            Kind::Face(face, class) => {
                let class = Self::face_classifier(face, class, tol)?;
                Ok(class.test_on_restriction(&p, tol, recadre_on_periodic).map_err(ext)? == State::On)
            }
            Kind::Natural(s) => Ok(TopolTool::new(s)
                .map_err(ext)?
                .is_the_point_on(&p, tol, recadre_on_periodic)),
        }
    }

    /// `Orientation(C)` of a restriction.
    pub fn orientation(&self, arc: &DomainArc) -> Orientation {
        arc.edge().map_or(Orientation::Forward, |e| e.orientation())
    }
}
