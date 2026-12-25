// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of BRepTopAdaptor_TopolTool, BRepTopAdaptor_HVertex and BRepTopAdaptor_Tool (TKTopAlgo): the edges of a face
//! as the domain of its surface, with the sample points the searches start from.
//!
//! An arc is the curve of the edge on the face; the tool knows the edge behind each of its arcs (OCCT asks the
//! BRepAdaptor_Curve2d itself). BRepTopAdaptor_HVertex is the vertex: its curve is never read.

use crate::{Error, Result};
use occt_brepadaptor::{BRepAdaptorCurve2d, BRepAdaptorSurface, SurfaceAdaptor};
use occt_classify::fclass2d::FClass2d;
use occt_geom::SurfaceType;
use occt_gp::{precision, Pnt, Pnt2d, Vec3};
use occt_intss::adaptor::{ArcDomain, HCurve2d};
use occt_topo::brep::tool as brep_tool;
use occt_topo::top_abs::{Orientation, ShapeEnum, State};
use occt_topo::{Edge, Explorer, Face, IndexedDataMapOfShape, Shape, Vertex};
use std::cell::RefCell;
use std::rc::Rc;
use std::sync::Arc;

type IntSsResult<T> = occt_intss::Result<T>;

fn failure(what: &'static str) -> occt_intss::Error {
    occt_intss::Error::Failure(what)
}

/// BRepTopAdaptor_TopolTool
pub struct TopolTool {
    face: Face,
    /// The surface on its whole range, for the resolution of a vertex.
    whole: SurfaceAdaptor,
    surf: SurfaceAdaptor,
    curves: Vec<(HCurve2d, Edge)>,
    cur: usize,
    /// The edge whose vertices are asked for.
    curve: Option<usize>,
    vertices: Explorer,
    fclass2d: Option<FClass2d>,
    nb_samples_u: i32,
    nb_samples_v: i32,
    u0: f64,
    v0: f64,
    du: f64,
    dv: f64,
}

impl TopolTool {
    /// Initialize(S), S being BRepAdaptor_Surface(F, true).
    #[allow(clippy::arc_with_non_send_sync)]
    pub fn new(f: &Face, surf: SurfaceAdaptor) -> Result<TopolTool> {
        let face = Face::from_shape_unchecked(f.as_shape().oriented(Orientation::Forward));
        let mut curves = Vec::new();
        for e in Explorer::find(face.as_shape(), ShapeEnum::Edge) {
            let e = Edge::from_shape_unchecked(e);
            let c = BRepAdaptorCurve2d::new(&e, &face)?;
            curves.push((Arc::new(c.to_curve2d()), e));
        }
        Ok(TopolTool {
            whole: BRepAdaptorSurface::new(&face, false)?.to_surface(),
            face,
            surf,
            cur: curves.len(),
            curves,
            curve: None,
            vertices: Explorer::default(),
            fclass2d: None,
            nb_samples_u: -1,
            nb_samples_v: 0,
            u0: 0.0,
            v0: 0.0,
            du: 0.0,
            dv: 0.0,
        })
    }

    pub fn face(&self) -> &Face {
        &self.face
    }

    fn index_of(&self, a: &HCurve2d) -> Option<usize> {
        // The arc asked about is nearly always the one the iteration stands at.
        let is = |i: &usize| self.curves.get(*i).is_some_and(|(c, _)| Arc::ptr_eq(c, a));
        Some(self.cur).filter(is).or_else(|| (0..self.curves.len()).find(is))
    }

    /// The edge behind an arc of this tool (BRepAdaptor_Curve2d::Edge).
    pub fn edge_of(&self, a: &HCurve2d) -> Option<&Edge> {
        self.index_of(a).map(|i| &self.curves[i].1)
    }

    fn edge_of_arc(&self, a: &HCurve2d) -> IntSsResult<&Edge> {
        self.edge_of(a).ok_or(failure("BRepTopAdaptor_TopolTool: an arc of another face"))
    }

    fn parameter(&self, v: &Vertex, a: &HCurve2d) -> IntSsResult<f64> {
        brep_tool::parameter_on_face(v, self.edge_of_arc(a)?, &self.face).map_err(|_| failure("BRep_Tool::Parameter"))
    }

    /// Classify(P, Tol, RecadreOnPeriodic)
    pub fn classify_point(&mut self, p: &Pnt2d, tol: f64, recadre_on_periodic: bool) -> Result<State> {
        if self.fclass2d.is_none() {
            self.fclass2d = Some(FClass2d::new(&self.face, tol)?);
        }
        match &self.fclass2d {
            Some(c) => Ok(c.perform(p, recadre_on_periodic)?),
            None => Ok(State::Unknown),
        }
    }

    /// ComputeSamplePoints()
    fn compute_sample_points(&mut self) -> IntSsResult<()> {
        let s = &self.surf;
        let (uinf, usup, vinf, vsup) = finite_bounds(s);
        let typ = s.get_type()?;
        let to_int = |x: f64| x as i32;
        let (mut nbsu, mut nbsv) = match typ {
            SurfaceType::Plane => (2, 2),
            SurfaceType::BezierSurface => (3 + s.nb_u_poles()?, 3 + s.nb_v_poles()?),
            SurfaceType::BSplineSurface => {
                let b = s.bspline()?;
                ((b.nb_u_knots() * b.u_degree()).max(4), (b.nb_v_knots() * b.v_degree()).max(4))
            }
            SurfaceType::Cylinder | SurfaceType::Cone | SurfaceType::Sphere | SurfaceType::Torus => {
                (to_int(8.0 * (usup - uinf)).clamp(5, 30), to_int(7.0 * (vsup - vinf)).clamp(5, 15))
            }
            SurfaceType::SurfaceOfRevolution | SurfaceType::SurfaceOfExtrusion => (25, 15),
            _ => (10, 10),
        };
        nbsu = nbsu.max(10);
        nbsv = nbsv.max(10);
        if nbsu > 10 || nbsv > 10 {
            use occt_intss::adaptor::topol_tool::analyse;
            if typ == SurfaceType::BSplineSurface {
                let b = s.bspline()?;
                (nbsu, nbsv) = analyse(b.poles(), b.nb_u_poles(), b.nb_v_poles());
            } else if typ == SurfaceType::BezierSurface {
                let b = s.bezier()?;
                (nbsu, nbsv) = analyse(b.poles(), b.nb_u_poles(), b.nb_v_poles());
            }
        }
        self.nb_samples_u = nbsu.max(10);
        self.nb_samples_v = nbsv.max(10);
        self.u0 = uinf;
        self.v0 = vinf;
        self.du = (usup - uinf) / (self.nb_samples_u + 1) as f64;
        self.dv = (vsup - vinf) / (self.nb_samples_v + 1) as f64;
        Ok(())
    }

    fn with_samples(&mut self) -> IntSsResult<()> {
        if self.nb_samples_u < 0 {
            self.compute_sample_points()?;
        }
        Ok(())
    }
}

/// The parameter ranges, ordered, an open one cut to 2e5.
pub(crate) fn finite_bounds(s: &SurfaceAdaptor) -> (f64, f64, f64, f64) {
    let cut = |a: f64, b: f64| {
        let (inf, sup) = if b < a { (b, a) } else { (a, b) };
        match (inf == precision::REAL_FIRST, sup == precision::REAL_LAST) {
            (true, true) => (-1.0e5, 1.0e5),
            (true, false) => (sup - 2.0e5, sup),
            (false, true) => (inf, inf + 2.0e5),
            (false, false) => (inf, sup),
        }
    };
    let (uinf, usup) = cut(s.first_u_parameter(), s.last_u_parameter());
    let (vinf, vsup) = cut(s.first_v_parameter(), s.last_v_parameter());
    (uinf, usup, vinf, vsup)
}

impl ArcDomain for TopolTool {
    type Vertex = Vertex;
    fn init(&mut self) {
        self.cur = 0;
    }
    fn more(&self) -> bool {
        self.cur < self.curves.len()
    }
    fn value(&self) -> IntSsResult<HCurve2d> {
        self.curves.get(self.cur).map(|c| c.0.clone()).ok_or(failure("BRepTopAdaptor_TopolTool::Value"))
    }
    fn next(&mut self) {
        self.cur += 1;
    }
    fn initialize_arc(&mut self, a: &HCurve2d) -> IntSsResult<()> {
        self.curve = Some(self.index_of(a).ok_or(occt_intss::Error::Construction("BRepTopAdaptor_TopolTool::Initialize"))?);
        Ok(())
    }
    fn init_vertex_iterator(&mut self) {
        if let Some(i) = self.curve {
            self.vertices = Explorer::find(self.curves[i].1.as_shape(), ShapeEnum::Vertex);
        }
    }
    fn more_vertex(&self) -> bool {
        self.vertices.more()
    }
    fn vertex(&self) -> IntSsResult<Vertex> {
        Ok(Vertex::from_shape_unchecked(self.vertices.current().clone()))
    }
    fn next_vertex(&mut self) {
        self.vertices.next();
    }
    /// Adaptor3d_TopolTool::Identical: BRepTopAdaptor_HVertex::IsSame.
    fn identical(&self, v1: &Vertex, v2: &Vertex) -> bool {
        v1.as_shape().is_same(v2.as_shape())
    }
    fn vertex_parameter(&self, v: &Vertex, a: &HCurve2d) -> IntSsResult<f64> {
        self.parameter(v, a)
    }
    /// BRepTopAdaptor_HVertex::Resolution(C)
    fn vertex_tolerance(&self, v: &Vertex, c: &HCurve2d) -> IntSsResult<f64> {
        let s = &self.whole;
        let tv = brep_tool::tolerance_vertex(v);
        let p = self.parameter(v, c)?;
        let reversed = v.as_shape().orientation() == Orientation::Reversed;
        let on_surface = |u: f64| -> IntSsResult<(Pnt, Vec3)> {
            let c1 = c.d1(u)?;
            let d = s.d1(c1.p.x(), c1.p.y())?;
            let mut dc = Vec3::default();
            dc.set_linear_form_a2(c1.d1.x(), &d.d1u, c1.d1.y(), &d.d1v);
            Ok((d.p, dc))
        };
        let (pt, dc) = on_surface(p)?;
        let mut mag = dc.magnitude();
        let res_uv1 = c.resolution(s.u_resolution(tv)?).max(c.resolution(s.v_resolution(tv)?));
        if mag < 1e-12 {
            return Ok(res_uv1);
        }
        // For lack of better options the parameter is limited to 10 million times the tolerance of the point.
        let mut res_uv = if tv > 1.0e7 * mag { 1.0e7 } else { tv / mag };
        let (umin, umax) = (c.first_parameter(), c.last_parameter());
        let beside = |step: f64| {
            let mut pp = if reversed { p + step } else { p - step };
            if pp > umax {
                pp = umax;
            }
            if pp < umin {
                pp = umin;
            }
            pp
        };
        let distance = |pp: f64| -> IntSsResult<f64> {
            let q = c.value(pp)?;
            Ok(pt.distance(&s.value(q.x(), q.y())?))
        };
        let mut dist = distance(beside(res_uv))?;
        if dist > 1e-12 && (dist > 1.1 * tv || dist < 0.8 * tv) {
            let (p1, dc) = on_surface(beside(tv / dist))?;
            let dist1 = pt.distance(&p1);
            if (dist1 - tv).abs() < (dist - tv).abs() {
                res_uv = tv / dist;
                dist = dist1;
            }
            mag = dc.magnitude();
            if tv > 1.0e7 * mag {
                mag = tv * 1.0e-7;
            }
            let dist1 = distance(beside(tv / mag))?;
            if (dist1 - tv).abs() < (dist - tv).abs() {
                res_uv = tv / mag;
            }
        }
        Ok(if res_uv1 < res_uv { res_uv1 } else { res_uv })
    }
    fn orientation_arc(&self, a: &HCurve2d) -> Orientation {
        self.edge_of(a).map_or(Orientation::Forward, |e| e.as_shape().orientation())
    }
    fn orientation_vertex(&self, v: &Vertex) -> Orientation {
        v.as_shape().orientation()
    }
    fn classify(&mut self, p: &Pnt2d, tol: f64, recadre_on_periodic: bool) -> IntSsResult<State> {
        self.classify_point(p, tol, recadre_on_periodic).map_err(|_| failure("BRepTopAdaptor_FClass2d::Perform"))
    }
    fn nb_samples_u(&mut self) -> IntSsResult<i32> {
        self.with_samples()?;
        Ok(self.nb_samples_u)
    }
    fn nb_samples_v(&mut self) -> IntSsResult<i32> {
        self.with_samples()?;
        Ok(self.nb_samples_v)
    }
    fn nb_samples(&mut self) -> IntSsResult<i32> {
        self.with_samples()?;
        Ok(self.nb_samples_u * self.nb_samples_v)
    }
    fn sample_point(&self, i: i32) -> IntSsResult<(Pnt2d, Pnt)> {
        let iv = 1 + i / self.nb_samples_u;
        let iu = 1 + i - (iv - 1) * self.nb_samples_u;
        let u = self.u0 + iu as f64 * self.du;
        let v = self.v0 + iv as f64 * self.dv;
        Ok((Pnt2d::new(u, v), self.surf.value(u, v)?))
    }
    fn edge(&self) -> Option<&Edge> {
        self.curves.get(self.cur).map(|c| &c.1)
    }
}

/// BRepTopAdaptor_Tool: a face's domain and its surface.
pub struct Tool {
    pub topol_tool: TopolTool,
    pub surface: SurfaceAdaptor,
}

impl Tool {
    /// BRepTopAdaptor_Tool(F, Tol2d)
    pub fn new(f: &Face) -> Result<Tool> {
        let surface = BRepAdaptorSurface::new(f, true)?.to_surface();
        Ok(Tool { topol_tool: TopolTool::new(f, surface.clone())?, surface })
    }
}

/// `MST`: the tools of the faces met so far. A face and its outlined copy share one.
#[derive(Clone, Default)]
pub struct MapOfShapeTool(IndexedDataMapOfShape<Rc<RefCell<Tool>>>);

impl MapOfShapeTool {
    pub fn find(&self, f: &Shape) -> Option<Rc<RefCell<Tool>>> {
        self.0.seek(f).cloned()
    }
    pub fn bind(&mut self, f: &Shape, t: Rc<RefCell<Tool>>) {
        match self.0.change_seek(f) {
            Some(old) => *old = t,
            None => {
                self.0.add(f, t);
            }
        }
    }
    /// The tool of `f`, made on the first call.
    pub fn of_face(&mut self, f: &Face) -> Result<Rc<RefCell<Tool>>> {
        if let Some(t) = self.find(f.as_shape()) {
            return Ok(t);
        }
        let t = Rc::new(RefCell::new(Tool::new(f)?));
        self.bind(f.as_shape(), t.clone());
        Ok(t)
    }
    pub fn clear(&mut self) {
        self.0.clear();
    }
}

/// A shape that has to be there, as TopoDS::Edge and the like of a null shape throw.
pub(crate) fn no_edge(what: &'static str) -> Error {
    Error::NoSuchObject(what)
}
