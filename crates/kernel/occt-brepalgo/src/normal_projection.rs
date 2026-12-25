// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepAlgo_NormalProjection.{hxx,cxx}`: projects edges and wires onto the faces of a shape, along the normals.

use std::sync::Arc;

use occt_approx2::approx_curve_on_surface::ApproxCurveOnSurface;
use occt_bop::SectionApi;
use occt_brepadaptor::{
    BRepAdaptorCurve, BRepAdaptorSurface, Curve2dAdaptor, CurveAdaptor, SurfaceAdaptor,
};
use occt_brepbuilder::make_edge::{MakeEdge, MakeVertex};
use occt_brepbuilder2::make_wire::MakeWire;
use occt_classify::fclass2d::FClass2d;
use occt_geom::geom2d::{BSplineCurve2d, Curve2d, GeomCurve2d, HCurve2d, TrimmedCurve2d};
use occt_geom::{
    BSplineCurve, Circle, Curve, CurveType, Ellipse, Geom2dAdaptorCurve, GeomCurve, HCurve, Hyperbola, Line, Parabola,
    TrimmedCurve,
};
use occt_gp::{precision, Pnt, XYZ};
use occt_projapprox::hcomp::CompProjectedCurve;
use occt_topo::brep::Continuity;
use occt_topo::{top_exp, topods, Builder, DataMapOfShape, Edge, Explorer, Face, Orientation, Shape, ShapeEnum, State};

use crate::error::{Error, Result};

/// `BRepAlgo_NormalProjection`
pub struct NormalProjection {
    shape: Shape,
    is_done: bool,
    tol3d: f64,
    tol2d: f64,
    max_dist: f64,
    with3d: bool,
    continuity: Continuity,
    max_degree: i32,
    max_seg: i32,
    face_bounds: bool,
    to_proj: Shape,
    ancestor_map: DataMapOfShape<Shape>,
    corresp: DataMapOfShape<Shape>,
    descendants: DataMapOfShape<Vec<Shape>>,
    res: Shape,
}

impl Default for NormalProjection {
    fn default() -> Self {
        Self::new()
    }
}

impl NormalProjection {
    pub fn new() -> Self {
        let mut p = Self {
            shape: Shape::default(),
            is_done: false,
            tol3d: 0.0,
            tol2d: 0.0,
            max_dist: -1.0,
            with3d: true,
            continuity: Continuity::C1,
            max_degree: 0,
            max_seg: 0,
            face_bounds: true,
            to_proj: Builder.make_compound().into_shape(),
            ancestor_map: DataMapOfShape::new(),
            corresp: DataMapOfShape::new(),
            descendants: DataMapOfShape::new(),
            res: Shape::default(),
        };
        p.set_default_params();
        p
    }

    pub fn from_shape(s: &Shape) -> Self {
        let mut p = Self::new();
        p.init(s);
        p
    }

    /// The shape to project onto.
    pub fn init(&mut self, s: &Shape) {
        self.shape = s.clone();
    }

    /// Adds an edge or a wire to be projected.
    pub fn add(&mut self, to_proj: &Shape) -> Result<()> {
        Ok(Builder.add(&self.to_proj, to_proj)?)
    }

    pub fn set_params(
        &mut self,
        tol3d: f64,
        tol2d: f64,
        internal_continuity: Continuity,
        max_degree: i32,
        max_seg: i32,
    ) {
        self.tol3d = tol3d;
        self.tol2d = tol2d;
        self.continuity = internal_continuity;
        self.max_degree = max_degree;
        self.max_seg = max_seg;
    }

    pub fn set_default_params(&mut self) {
        self.tol3d = 1.0e-4;
        self.tol2d = self.tol3d.powf(2.0 / 3.0);
        self.continuity = Continuity::C1;
        self.max_degree = 14;
        self.max_seg = 16;
    }

    /// Whether the result is cut at the borders of the faces. C++ default: true.
    pub fn set_limit(&mut self, face_boundaries: bool) {
        self.face_bounds = face_boundaries;
    }

    /// Parts of the result further away than this are left out; a negative value turns that off.
    pub fn set_max_distance(&mut self, max_dist: f64) {
        self.max_dist = max_dist;
    }

    /// Whether 3D curves are computed; else the edges keep the given ones. C++ default: true.
    pub fn compute3d(&mut self, with3d: bool) {
        self.with3d = with3d;
    }

    pub fn is_done(&self) -> bool {
        self.is_done
    }

    pub fn projection(&self) -> &Shape {
        &self.res
    }

    /// The given edge that the resulting edge `e` comes from.
    pub fn ancestor(&self, e: &Edge) -> Result<&Shape> {
        Ok(self.ancestor_map.find(e)?)
    }

    /// The face the resulting edge `e` lies on.
    pub fn couple(&self, e: &Edge) -> Result<&Shape> {
        Ok(self.corresp.find(e)?)
    }

    /// The edges made from the given edge `s`.
    pub fn generated(&self, s: &Shape) -> Result<&[Shape]> {
        Ok(self.descendants.find(s)?)
    }

    pub fn is_elementary(&self, c: &CurveAdaptor) -> bool {
        matches!(
            c.get_type(),
            CurveType::Line | CurveType::Circle | CurveType::Ellipse | CurveType::Hyperbola | CurveType::Parabola
        )
    }

    /// Projects every edge onto every face. Ask `is_done` afterwards.
    pub fn build(&mut self) -> Result<()> {
        self.is_done = false;
        let edges: Vec<Shape> = Explorer::find(&self.to_proj, ShapeEnum::Edge).collect();
        let faces: Vec<Shape> = Explorer::find(&self.shape, ShapeEnum::Face).collect();
        self.res = Builder.make_compound().into_shape();
        let vertex_res = Builder.make_compound();
        let mut ya_vertex_res = false;
        for e in &edges {
            let mut descen_list = Vec::new();
            let hcur = CurveAdaptor::from(BRepAdaptorCurve::new(&topods::edge(e)?)?);
            for f in &faces {
                let face = topods::face(f)?;
                let hsur = BRepAdaptorSurface::new(&face, true)?.to_surface();
                let tol_u = hsur.u_resolution(self.tol3d)? / 20.0;
                let tol_v = hsur.v_resolution(self.tol3d)? / 20.0;
                let projector = CompProjectedCurve::new(&hsur, &hcur, tol_u, tol_v, self.max_dist)?;
                for k in 1..=projector.nb_curves() {
                    let (is_single, p2d) = projector.is_single_pnt(k)?;
                    if is_single {
                        let prj = MakeVertex::new(&hsur.d0(p2d.x(), p2d.y())?).into_shape();
                        Builder.add(&vertex_res, &prj)?;
                        ya_vertex_res = true;
                        self.ancestor_map.bind(&prj, e.clone());
                        descen_list.push(prj);
                        continue;
                    }
                    let Some(part) = self.project_part(&hcur, &hsur, &projector, k, &face)? else {
                        continue;
                    };
                    self.store_part(part, e, &face, &mut descen_list)?;
                }
            }
            self.descendants.bind(e, descen_list);
        }
        if ya_vertex_res {
            Builder.add(&self.res, &vertex_res)?;
        }
        self.is_done = true;
        Ok(())
    }

    /// The edge of the part `k` of a projection. Nothing when it cannot be approximated well enough.
    fn project_part(
        &self,
        hcur: &CurveAdaptor,
        hsur: &SurfaceAdaptor,
        projector: &CompProjectedCurve,
        k: i32,
        face: &Face,
    ) -> Result<Option<Part>> {
        const NAME: &str = "BRepAlgo_NormalProjection::Build";
        let (udeb, ufin) = projector.bounds(k)?;
        // Along an isoline the pcurve is a line: only the 3D curve is approximated.
        let only3d = projector.is_u_iso(k)?.0 || projector.is_v_iso(k)?.0;
        let mut p_cur2d: Option<HCurve2d> = None;
        let hp_cur = if only3d {
            let poles = vec![projector.d0(udeb)?, projector.d0(ufin)?];
            let bs2d = BSplineCurve2d::new(poles, vec![udeb, ufin], vec![2, 2], 1, false)?;
            let bs2d = Arc::new(Curve2d::BSpline(bs2d));
            let c: HCurve2d = Arc::new(Curve2d::Trimmed(TrimmedCurve2d::new(bs2d, udeb, ufin, true, true)?));
            let a = Geom2dAdaptorCurve::new(&c)?;
            p_cur2d = Some(c);
            Curve2dAdaptor::Geom(a)
        } else {
            Curve2dAdaptor::Other(Box::new(projector.clone()))
        };
        // The edge lies on the face as it is: only the pcurve is approximated.
        let only2d = (!self.with3d || self.is_elementary(hcur)) && projector.max_distance(k)? <= self.tol3d;
        let on_given_curve = || -> Result<Edge> {
            Ok(MakeEdge::curve_params(&make_curve(hcur)?, udeb, ufin)?.edge()?.clone())
        };

        let prj;
        let tol;
        let mut degenerated = false;
        if only2d && only3d {
            prj = on_given_curve()?;
            tol = self.tol3d;
        } else {
            let mut appr = ApproxCurveOnSurface::init(hp_cur, hsur.clone(), udeb, ufin, self.tol3d);
            appr.perform(self.max_seg, self.max_degree, self.continuity, only3d, only2d)?;
            tol = appr.max_error_3d();
            if tol > 1.0e3 * self.tol3d {
                return Ok(None);
            }
            if !only3d {
                p_cur2d = appr.curve2d().map(|c| Arc::new(Curve2d::BSpline(c.clone())));
            }
            if only2d {
                prj = on_given_curve()?;
            } else {
                let bs3d = appr.curve3d().ok_or(Error::NullObject(NAME))?;
                // 3 points show soon that an edge is not degenerated; only then look at 10.
                let mut p1 = Pnt::default();
                degenerated = true;
                for nb_point in [3, 10] {
                    if degenerated {
                        (p1, degenerated) = within(bs3d, nb_point, self.tol3d)?;
                    }
                }
                if degenerated {
                    let vv = Builder.make_vertex(&p1, self.tol3d);
                    prj = Builder.make_edge_empty();
                    Builder.add(&prj, &vv.oriented(Orientation::Forward))?;
                    Builder.add(&prj, &vv.oriented(Orientation::Reversed))?;
                    Builder.degenerated(&prj, true)?;
                } else {
                    prj = MakeEdge::curve(&Arc::new(Curve::BSpline(bs3d.clone())))?.edge()?.clone();
                }
            }
        }
        Builder.update_edge_pcurve_face(&prj, p_cur2d.clone(), face, tol)?;
        Builder.update_vertex_tol(&top_exp::first_vertex(&prj, false), tol)?;
        Builder.update_vertex_tol(&top_exp::last_vertex(&prj, false), tol)?;
        if degenerated {
            Builder.range_face(&prj, face, udeb, ufin)?;
        }
        Ok(Some(Part { prj, p_cur2d, degenerated }))
    }

    /// Adds what lies in the face of a projected edge to the result. `e`: the edge it was projected from.
    fn store_part(&mut self, part: Part, e: &Shape, face: &Face, descen_list: &mut Vec<Shape>) -> Result<()> {
        if self.face_bounds {
            if !part.degenerated {
                let a_section = SectionApi::new(face.as_shape().clone(), part.prj.as_shape().clone(), true);
                if a_section.is_done() {
                    for a_e in Explorer::find(a_section.shape(), ShapeEnum::Edge) {
                        Builder.add(&self.res, &a_e)?;
                        self.ancestor_map.bind(&a_e, e.clone());
                        self.corresp.bind(&a_e, face.as_shape().clone());
                    }
                    return Ok(());
                }
            }
            // The section failed or makes no sense: is the middle in the face?
            let classifier = FClass2d::new(face, precision::confusion())?;
            let c = part.p_cur2d.as_ref().ok_or(Error::NullObject("BRepAlgo_NormalProjection::Build"))?;
            let puv = c.d0((c.first_parameter() + c.last_parameter()) / 2.0)?;
            if !matches!(classifier.perform(&puv, true)?, State::In | State::On) {
                return Ok(());
            }
        }
        let prj = part.prj.into_shape();
        Builder.add(&self.res, &prj)?;
        self.ancestor_map.bind(&prj, e.clone());
        self.corresp.bind(&prj, face.as_shape().clone());
        descen_list.push(prj);
        Ok(())
    }

    /// Appends the wire when all resulting edges make one.
    pub fn build_wire(&self, list_of_wire: &mut Vec<Shape>) -> Result<bool> {
        let list = Explorer::find(&self.res, ShapeEnum::Edge)
            .map(|e| topods::edge(&e))
            .collect::<occt_topo::Result<Vec<Edge>>>()?;
        if list.is_empty() {
            return Ok(false);
        }
        let mut mw = MakeWire::new();
        mw.add_list(&list)?;
        if !mw.is_done() {
            return Ok(false);
        }
        // With fewer edges the result consists of several wires.
        let wire = mw.wire()?;
        if Explorer::find(wire, ShapeEnum::Edge).count() != list.len() {
            return Ok(false);
        }
        list_of_wire.push(wire.as_shape().clone());
        Ok(true)
    }
}

/// A projected edge.
struct Part {
    prj: Edge,
    p_cur2d: Option<HCurve2d>,
    degenerated: bool,
}

/// The middle of `nb_point` points of the curve, and whether all of them are nearer to it than `tol`.
fn within(c: &BSplineCurve, nb_point: i32, tol: f64) -> Result<(Pnt, bool)> {
    let first = c.first_parameter();
    let d_par = (c.last_parameter() - first) / f64::from(nb_point - 1);
    let points = (0..nb_point).map(|i| c.value(first + f64::from(i) * d_par)).collect::<occt_geom::Result<Vec<_>>>()?;
    let mut sum = XYZ::new(0.0, 0.0, 0.0);
    for p in &points {
        sum += p.xyz().divided(f64::from(nb_point));
    }
    let middle = Pnt::from_xyz(sum);
    let far = points.iter().any(|p| middle.distance(p) > tol);
    Ok((middle, !far))
}

/// `GeomAdaptor::MakeCurve`: the curve of the adaptor, bounded as that one.
fn make_curve(hc: &CurveAdaptor) -> Result<HCurve> {
    let c = match hc.get_type() {
        CurveType::Line => Curve::Line(Line::from_lin(&hc.line()?)),
        CurveType::Circle => Curve::Circle(Circle::from_circ(&hc.circle()?)),
        CurveType::Ellipse => Curve::Ellipse(Ellipse::from_elips(&hc.ellipse()?)),
        CurveType::Parabola => Curve::Parabola(Parabola::from_parab(&hc.parabola()?)),
        CurveType::Hyperbola => Curve::Hyperbola(Hyperbola::from_hypr(&hc.hyperbola()?)),
        CurveType::BezierCurve => Curve::Bezier(hc.bezier()?),
        CurveType::BSplineCurve => Curve::BSpline(hc.bspline()?),
        _ => return Err(Error::Construction("GeomAdaptor::MakeCurve : OtherCurve")),
    };
    let (first, last) = (hc.first_parameter(), hc.last_parameter());
    if first != c.first_parameter() || last != c.last_parameter() {
        return Ok(Arc::new(Curve::Trimmed(TrimmedCurve::new(Arc::new(c), first, last, true, false)?)));
    }
    Ok(Arc::new(c))
}
