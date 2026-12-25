// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepFill_TrimSurfaceTool: where a bisector of the spine cuts the edges of the two faces beside it, and the line in
//! which the two faces meet.

use std::f64::consts::PI;
use std::sync::Arc;

use occt_bnd::{brep_bnd_lib, BndBox};
use occt_brepadaptor::{BRepAdaptorSurface, CurveAdaptor, SurfaceOfRevolutionAdaptor};
use occt_classify::curves_face::TopolTool;
use occt_extrema2::int_cs::HInter;
use occt_geom::geom2d::{Curve2d, GeomCurve2d, HCurve2d, TrimmedCurve2d};
use occt_geom::{Curve, CurveType, Geom2dAdaptorCurve, GeomAdaptorCurve, GeomAdaptorSurface, HCurve, Line, Shape as Continuity, Surface, SurfaceType, TrimmedCurve};
use occt_gp::{precision, Ax1, Ax3, Dir, Lin, Pnt, Pnt2d, Vec3};
use occt_int2d::GInter;
use occt_topo::brep::tool;
use occt_topo::top_exp;
use occt_topo::{Edge, Explorer, Face, ShapeEnum, State};

use super::multi_line::{on_plane, plane_xoy, surface_of, Common, MultiLine};
use crate::helpers::point;
use crate::{Error, Result};

/// A crossing: its parameters on the bisector and on the edges of the two faces (a gp_Pnt in OCCT).
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Crossing {
    pub on_bisector: f64,
    pub on_edge1: f64,
    pub on_edge2: f64,
}

/// BRepFill_TrimSurfaceTool
pub(super) struct TrimSurfaceTool<'a> {
    /// An intersection may prolong the bisector a little, for all that follows.
    pub bis: &'a mut TrimmedCurve2d,
    pub faces: [&'a Face; 2],
    /// The edges of the faces on the side of the spine.
    pub edges: [&'a Edge; 2],
    /// Whether these edges run against the spine.
    pub inv: [bool; 2],
}

fn handle(t: &TrimmedCurve2d) -> HCurve2d {
    Arc::new(Curve2d::Trimmed(t.clone()))
}

/// EvalPhase: PI when the face lies on the other side of the apex than the point (0, 0) of the surface.
fn eval_phase(edge: &Edge, face: &Face, surface: &GeomAdaptorSurface, axis: &Ax3) -> Result<f64> {
    let v_deg = tool::uv_points_face(edge, face).0.y();
    let mut v = 0.;
    if let Some(e) = Explorer::find(face, ShapeEnum::Edge).find(|e| !e.is_same(edge)) {
        let (p1, p2) = tool::uv_points_face(&Edge::from_shape_unchecked(e), face);
        v = if (p1.y() - v_deg).abs() > (p2.y() - v_deg).abs() { p1.y() } else { p2.y() };
    }
    let p = surface.value(0., v)?;
    Ok(if Vec3::from_points(axis.location(), &p).dot(&Vec3::from_dir(axis.x_direction())) < 0. { PI } else { 0. })
}

impl TrimSurfaceTool<'_> {
    /// EvalParameters: the crossings of the bisector with an edge seen from above, as parameters on both.
    fn eval_parameters(&mut self, edge: &Edge, face: &Face) -> Result<Vec<(f64, f64)>> {
        const TOL: f64 = 1.0e-6;
        const NOT_DONE: Error = Error::NotDone("BRepFill_TrimSurfaceTool::IntersectWith");
        if tool::degenerated(edge) {
            return self.eval_degenerated(edge, face);
        }
        let (c, f, l) = tool::curve_transformed(edge)?;
        let c = c.ok_or(Error::NullObject("BRep_Tool::Curve"))?;
        let c: HCurve = Arc::new(Curve::Trimmed(TrimmedCurve::with_defaults(c, f, l)?));
        let mut flat = on_plane(&c, &plane_xoy()?)?;
        let mut ac = Geom2dAdaptorCurve::new(&flat)?;
        let mut on_bis = Geom2dAdaptorCurve::new(&handle(self.bis))?;
        let mut inter = GInter::new();
        inter.perform(&on_bis, &ac, 0., TOL)?;
        if !inter.is_done() {
            return Err(NOT_DONE);
        }
        if inter.points().is_empty() {
            // Again with prolonged curves and a larger tolerance; not at once, or there would be too many crossings.
            let free = |t: CurveType| matches!(t, CurveType::BezierCurve | CurveType::BSplineCurve | CurveType::OffsetCurve | CurveType::OtherCurve);
            let longer = |t: &mut TrimmedCurve2d| t.set_trim(t.first_parameter() - TOL, t.last_parameter() + TOL, true, true);
            if !free(ac.get_type()) {
                let Curve2d::Trimmed(t) = &*flat else {
                    return Err(Error::NullObject("BRepFill_TrimSurfaceTool: not a trimmed curve"));
                };
                let mut t = t.clone();
                longer(&mut t)?;
                flat = Arc::new(Curve2d::Trimmed(t));
                ac = Geom2dAdaptorCurve::new(&flat)?;
            }
            if !free(on_bis.get_type()) {
                longer(self.bis)?;
                on_bis = Geom2dAdaptorCurve::new(&handle(self.bis))?;
            }
            inter = GInter::new();
            inter.perform(&on_bis, &ac, 0., TOL * 10.)?;
            if !inter.is_done() {
                return Err(NOT_DONE);
            }
        }
        let mut seq: Vec<(f64, f64)> = inter.points().iter().map(|p| (p.param_on_first(), p.param_on_second())).collect();
        let mut nb = seq.len();
        for seg in inter.segments() {
            let (a, b) = (seg.first_point()?, seg.last_point()?);
            seq.push(((a.param_on_first() + b.param_on_first()) / 2., (a.param_on_second() + b.param_on_second()) / 2.));
        }
        // Bubble: in the order of the bisector.
        seq.sort_by(|a, b| a.0.total_cmp(&b.0));
        // Points that are one go; as in OCCT the segments do not count here.
        let mut i = 0;
        while i + 1 < nb {
            if seq[i + 1].0 - seq[i].0 < TOL {
                seq.remove(i);
                nb -= 1;
            } else {
                i += 1;
            }
        }
        Ok(seq)
    }

    /// The crossing with a degenerated edge, which is a point: there is one when the bisector ends there.
    fn eval_degenerated(&self, edge: &Edge, face: &Face) -> Result<Vec<(f64, f64)>> {
        const TOL: f64 = 1.0e-6;
        let p = point(&top_exp::first_vertex(edge, false))?;
        let p = Pnt2d::new(p.x(), p.y());
        let far = |x: f64| precision::is_positive_infinite(x.abs());
        let mut u_bis = self.bis.first_parameter();
        let on_bis = self.bis.d0(u_bis)?;
        if far(on_bis.x()) || far(on_bis.y()) || on_bis.distance(&p) > TOL {
            u_bis = self.bis.last_parameter();
            if u_bis >= precision::infinite() || self.bis.d0(u_bis)?.distance(&p) > TOL {
                return Ok(Vec::new());
            }
        }
        let hs = surface_of(face)?;
        let surface = GeomAdaptorSurface::new(&hs)?;
        let mut phase = 0.;
        let axis = match surface.get_type() {
            SurfaceType::Sphere => *surface.sphere()?.position(),
            SurfaceType::Torus => *surface.torus()?.position(),
            SurfaceType::Cylinder => *surface.cylinder()?.position(),
            SurfaceType::Cone => {
                let axis = *surface.cone()?.position();
                phase = eval_phase(edge, face, &surface, &axis)?;
                axis
            }
            SurfaceType::SurfaceOfRevolution => {
                let Surface::Revolution(rev) = &*hs else {
                    return Err(Error::NullObject("BRepFill_TrimSurfaceTool: not a surface of revolution"));
                };
                let basis = CurveAdaptor::Geom(GeomAdaptorCurve::new(rev.basis_curve())?);
                let axis: Ax1 = rev.axis();
                let axis = *SurfaceOfRevolutionAdaptor::new(basis, &axis)?.axis();
                phase = eval_phase(edge, face, &surface, &axis)?;
                axis
            }
            _ => return Err(Error::NotImplemented(" BRepFill_TrimSurfaceTool")),
        };
        let d = self.bis.dn(u_bis, 1)?;
        let normal = axis.x_direction().crossed(axis.y_direction())?;
        let mut u = Vec3::from_dir(axis.x_direction()).angle_with_ref(&Vec3::new(d.x(), d.y(), 0.), &Vec3::from_dir(&normal))?;
        u += phase;
        if u < 0. {
            u += 2. * PI;
        }
        Ok(vec![(self.bis.first_parameter(), u)])
    }

    /// IntersectWith: the crossings of the bisector with an edge of each face, in the order of the bisector.
    pub fn intersect_with(&mut self, edge1: &Edge, edge2: &Edge) -> Result<Vec<Crossing>> {
        let [f1, f2] = self.faces;
        let points1 = self.eval_parameters(edge1, f1)?;
        let points2 = self.eval_parameters(edge2, f2)?;
        // OCCT's release build lets other numbers of crossings pass. Those of the first edge count, and a sequence that is
        // asked for more than it has gives its last item.
        points1
            .iter()
            .enumerate()
            .map(|(i, a)| {
                let b = points2.get(i).or(points2.last()).ok_or(Error::NotDone("BRepFill_TrimSurfaceTool::IntersectWith: incoherent intersection"))?;
                Ok(Crossing { on_bisector: a.0, on_edge1: a.1, on_edge2: b.1 })
            })
            .collect()
    }

    /// IsOnFace: whether the upright line through the point meets one of the faces.
    pub fn is_on_face(&self, p: &Pnt2d) -> Result<bool> {
        let line = Lin::from_pnt_dir(Pnt::new(p.x(), p.y(), 0.), Dir::DZ);
        Ok(line_meets_face(self.faces[0], &line, 1.0e-6)? || line_meets_face(self.faces[1], &line, 1.0e-6)?)
    }

    /// Project: the line in which the faces meet above the bisector between two parameters.
    pub fn project(&self, u1: f64, u2: f64) -> Result<(Common, Continuity)> {
        let part = handle(&TrimmedCurve2d::with_defaults(handle(self.bis), u1, u2)?);
        let line = MultiLine::new(self.faces, self.edges, self.inv, &part)?;
        Ok((line.curves()?, line.continuity))
    }
}

/// BRepIntCurveSurface_Inter::Init(F, L, Tol) with More(): whether the line meets the face.
fn line_meets_face(face: &Face, line: &Lin, tol: f64) -> Result<bool> {
    let mut b = BndBox::new();
    brep_bnd_lib::add(face, &mut b, true)?;
    b.set_gap(tol);
    if b.is_out_lin(line) {
        return Ok(false);
    }
    let curve: HCurve = Arc::new(Curve::Line(Line::from_lin(line)));
    let inter = HInter::perform(&GeomAdaptorCurve::new(&curve)?, &BRepAdaptorSurface::new(face, true)?.to_surface())?;
    let mut classifier = TopolTool::new(face);
    for p in &inter.points {
        if matches!(classifier.classify(&Pnt2d::new(p.u, p.v), tol)?, State::On | State::In) {
            return Ok(true);
        }
    }
    Ok(false)
}
