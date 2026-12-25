// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepTools_NurbsConvertModification, BRepTools::EvalAndUpdateTol, BRepBuilderAPI_NurbsConvert and
//! BRepBuilderAPI_GTransform.
//!
//! Surfaces and 3D curves are converted with GeomConvert, restricted to the face's UV bounds or the edge's range, the
//! knots reparametrised to keep the old parameters. The curves on the surfaces are made anew: the 3D curve is projected
//! on the new surface.

use std::cell::RefCell;
use std::sync::Arc;

use occt_approx2::extrema_pc::LocateExtPC;
use occt_brepadaptor::{Curve2dAdaptor, CurveAdaptor, CurveOnSurface, SurfaceAdaptor};
use occt_geom::geom2d::{Curve2d, GeomCurve2d, HCurve2d, TrimmedCurve2d};
use occt_geom::{
    Curve, Geom2dAdaptorCurve, GeomAdaptorCurve, GeomAdaptorSurface, GeomCurve, GeomSurface, HCurve, HSurface,
    RectangularTrimmedSurface, Surface, TrimmedCurve,
};
use occt_gp::{precision as prec, GTrsf, Pnt, Pnt2d, Vec2d};
use occt_extrema2::ext_pc2d::ExtPC2d;
use occt_extrema2::gen_locate_ext_ps::GenLocateExtPS;
use occt_extrema2::locate_ext_pc::LocateExtPC2d;
use occt_projapprox::check_curve_on_surface::CheckCurveOnSurface;
use occt_projapprox::compute_approx::ComputeApprox;
use occt_projapprox::polar::ComputeApproxOnPolarSurface;
use occt_topo::brep::tool as bt;
use occt_topo::brep::{Continuity, CurveRepresentation};
use occt_topo::poly::{HTriangulation, Polygon3D, PolygonOnTriangulation};
use occt_topo::{Builder, Edge, Explorer, Face, IndexedDataMapOfShape, Location, MapOfShape, Shape, ShapeEnum, Vertex};

use super::gtrsf::GTrsfModification;
use super::modification::{CopyModification, Modification, NewSurface};
use super::modifier::Modifier;
use crate::reshape::ReShape;
use occt_gp::{cmax, cmin};
use crate::{Error, Result};

/// The old geometry → new geometry map (myMap), keyed by handle identity.
/// NewCurve2d's answer.
type Answer2d = Option<(Option<HCurve2d>, f64)>;

#[derive(Default)]
struct GeomMap {
    curves: Vec<(HCurve, HCurve)>,
    surfaces: Vec<(HSurface, HSurface)>,
    curves2d: Vec<(HCurve2d, HCurve2d)>,
}

#[derive(Default)]
pub struct NurbsConvertModification {
    map: RefCell<GeomMap>,
    /// myled: the seams met once.
    seams: RefCell<Vec<Edge>>,
    /// mylcu: at the same place the curve that the second pass over the seam is to get.
    second_curves: RefCell<Vec<HCurve2d>>,
    /// myUpdatedEdges: the new edges whose tolerance grew.
    updated_edges: RefCell<Vec<Edge>>,
}

/// BRepTools::EvalAndUpdateTol(E, C3d, C2d, S, f, l): the tolerance of the edge, raised to how far the curves are apart.
fn eval_and_update_tol(e: &Edge, c3d: &HCurve, c2d: &HCurve2d, s: &HSurface, f: f64, l: f64) -> Result<f64> {
    let (mut first, mut last) = (f, l);
    if !c3d.is_periodic() {
        first = cmax(first, c3d.first_parameter());
        last = cmin(last, c3d.last_parameter());
    }
    if !c2d.is_periodic() {
        first = cmax(first, c2d.first_parameter());
        last = cmin(last, c2d.last_parameter());
    }
    let curve = CurveAdaptor::Geom(GeomAdaptorCurve::with_bounds(c3d, first, last)?);
    let on_surface = CurveOnSurface::new(
        Curve2dAdaptor::Geom(Geom2dAdaptorCurve::with_bounds(c2d, first, last)?),
        SurfaceAdaptor::Geom(GeomAdaptorSurface::new(s)?),
    )?;
    let mut check = CheckCurveOnSurface::new(&curve, prec::p_confusion());
    check.perform(&on_surface);
    let mut new_tol = 0.0;
    if check.is_done() {
        new_tol = check.max_distance();
    } else if check.error_status() == 3
        || (check.error_status() == 2 && (c3d.is_periodic() || c2d.is_periodic()))
    {
        // The check does not work or not on this range: measure at 23 points.
        let square_distance = |t: f64| -> Result<f64> {
            let p2d = c2d.value(t)?;
            Ok(s.value(p2d.x(), p2d.y())?.square_distance(&c3d.value(t)?))
        };
        let nbint = 22;
        let dt = cmax((last - first) / nbint as f64, prec::confusion());
        let mut dmax = 0.0;
        let mut count = 0;
        let mut t = first;
        while t <= last {
            occt_parallel::tick();
            count += 1;
            let d = square_distance(t)?;
            if d > dmax {
                dmax = d;
            }
            t += dt;
        }
        if count < nbint + 1 {
            let d = square_distance(last)?;
            if d > dmax {
                dmax = d;
            }
        }
        new_tol = 1.2 * dmax.sqrt();
    }
    let tol = bt::tolerance_edge(e);
    if new_tol > tol {
        Builder.update_edge_tol(e, new_tol)?;
        return Ok(new_tol);
    }
    Ok(tol)
}

/// The surface with a tenth more on every side, but not more than its period.
fn enlarged(s: &HSurface) -> Result<SurfaceAdaptor> {
    let (uinf, usup, vinf, vsup) = s.bounds();
    let more = |inf: f64, sup: f64, period: Option<f64>| match period {
        Some(p) if p < (sup + 2.0 * ((sup - inf) * 0.1) - inf) => {
            if p <= (sup - inf) {
                0.0
            } else {
                (p - (sup - inf)) * 0.5
            }
        }
        _ => (sup - inf) * 0.1,
    };
    let u = more(uinf, usup, if s.is_u_periodic() { Some(s.u_period()?) } else { None });
    let v = more(vinf, vsup, if s.is_v_periodic() { Some(s.v_period()?) } else { None });
    Ok(SurfaceAdaptor::Geom(GeomAdaptorSurface::with_bounds(s, uinf - u, usup + u, vinf - v, vsup + v, 0.0, 0.0)?))
}

fn to_bspline(c: &HCurve2d) -> Result<HCurve2d> {
    let b = occt_convert::geom2d_convert::curve_to_bspline_curve(c, occt_convert::ParameterisationType::TgtThetaOver2)?;
    Ok(Arc::new(Curve2d::BSpline(b)))
}

fn trimmed(c: HCurve2d, f: f64, l: f64) -> Result<HCurve2d> {
    Ok(Arc::new(Curve2d::Trimmed(TrimmedCurve2d::new(c, f, l, true, true)?)))
}

/// IsConvert: some pcurve lies on a surface that is not a B-spline or Bezier, or is not itself a B-spline or Bezier.
fn is_convert(e: &Edge) -> bool {
    e.tshape()
        .and_then(|ts| ts.edge_data())
        .map(|te| {
            let mut conv = false;
            for cr in &te.curves {
                if conv {
                    break;
                }
                let (s, pc) = match cr {
                    CurveRepresentation::CurveOnSurface { surface, pcurve, .. } => (surface, pcurve),
                    CurveRepresentation::CurveOnClosedSurface { surface, pcurve, .. } => (surface, pcurve),
                    _ => continue,
                };
                // A null surface is dereferenced by OCCT (IsKind on a null handle); it does not occur on a pcurve.
                conv = !matches!(s.as_deref(), Some(Surface::BSpline(_)) | Some(Surface::Bezier(_)))
                    || !matches!(pc.as_ref(), Curve2d::BSpline(_) | Curve2d::Bezier(_));
            }
            conv
        })
        .unwrap_or(false)
}

fn new_parameter_3d(p: &Pnt, c: &HCurve, first: f64, last: f64, tol: f64, param: f64) -> Result<Option<f64>> {
    let ca = CurveAdaptor::Geom(GeomAdaptorCurve::new(c)?);
    let mut proj = LocateExtPC::new(&ca, first, last, prec::p_confusion())?;
    proj.perform(p, param)?;
    if proj.is_done() {
        let d2 = proj.square_distance()?;
        if d2 < tol * tol {
            return Ok(Some(proj.point()?.parameter()));
        }
    }
    Ok(None)
}

/// newParameter (static), on a curve of a surface.
fn new_parameter_2d(p: &Pnt2d, c: &HCurve2d, first: f64, last: f64, tol: f64, param: f64) -> Result<Option<f64>> {
    let c = Geom2dAdaptorCurve::new(c)?;
    let proj = LocateExtPC2d::new(p, &c, param, prec::p_confusion())?;
    if proj.is_done() {
        return Ok(if proj.square_distance()? < tol * tol { Some(proj.point()?.parameter()) } else { None });
    }
    let ext = ExtPC2d::with_range(p, &c, first, last, 1.0e-10)?;
    let mut nearest = 0;
    let mut least = prec::infinite();
    if ext.is_done() {
        for i in 1..=ext.nb_ext()? {
            let d = ext.square_distance(i)?;
            if d < least {
                (least, nearest) = (d, i);
            }
        }
    }
    Ok(if least < tol * tol { Some(ext.point(nearest)?.parameter()) } else { None })
}

/// newUV (static)
fn new_uv(p: &Pnt, s: &SurfaceAdaptor, tol: f64, uv: &Pnt2d) -> Result<Option<Pnt2d>> {
    let mut proj = GenLocateExtPS::new(s, prec::p_confusion(), prec::p_confusion());
    proj.perform(p, uv.x(), uv.y(), false)?;
    if !proj.is_done() || proj.square_distance()? >= tol * tol {
        return Ok(None);
    }
    let (u, v) = proj.point()?.parameter();
    Ok(Some(Pnt2d::new(u, v)))
}

/// BRepTools_CopyModification, which this one is derived from.
const COPY: CopyModification = CopyModification { copy_geom: true, copy_mesh: true };

impl NurbsConvertModification {
    pub fn new() -> Self {
        Self::default()
    }

    /// The end of every branch of NewCurve2d: the edge gets the tolerance that the new curve needs.
    fn accept(&self, new_e: &Edge, c3d: &HCurve, c2d: HCurve2d, s: &HSurface, f: f64, l: f64, tol: f64) -> Result<Answer2d> {
        let new_tol = eval_and_update_tol(new_e, c3d, &c2d, s, f, l)?;
        if new_tol > tol {
            self.updated_edges.borrow_mut().push(new_e.clone());
            return Ok(Some((Some(c2d), new_tol)));
        }
        Ok(Some((Some(c2d), tol)))
    }

    /// NewCurve2d for an edge that the face has once.
    fn curve2d_of_edge(&self, e: &Edge, f: &Face, new_e: &Edge, new_f: Option<&Face>, tol: f64) -> Result<Answer2d> {
        let (Some(mut c2d), mut f2d, mut l2d, _) = bt::curve_on_surface(e, f) else {
            return Err(Error::NullObject("NewCurve2d: no pcurve"));
        };
        if let Curve2d::Trimmed(t) = c2d.as_ref() {
            c2d = t.basis_curve().clone();
        }
        if !c2d.is_periodic() {
            if c2d.first_parameter() - f2d > prec::p_confusion() {
                f2d = c2d.first_parameter();
            }
            if l2d - c2d.last_parameter() > prec::p_confusion() {
                l2d = c2d.last_parameter();
            }
        }
        c2d = trimmed(c2d, f2d, l2d)?;
        let (mut c3d, mut f3d, mut l3d) = bt::curve_transformed(new_e)?;
        if c3d.is_none() {
            (c3d, f3d, l3d) = bt::curve_transformed(e)?;
        }
        let Some(c3d) = c3d else { return Ok(None) };
        let curve = CurveAdaptor::Geom(GeomAdaptorCurve::with_bounds(&c3d, f3d, l3d)?);
        let mut s = bt::surface_transformed(f)?.ok_or(Error::NullObject("NewCurve2d: face without surface"))?;
        if matches!(s.as_ref(), Surface::Plane(_)) {
            // The parameters of a plane stay as they are.
            let proj = ComputeApprox::new(&curve, &SurfaceAdaptor::Geom(GeomAdaptorSurface::new(&s)?), tol)?;
            let made = match (proj.bspline(), proj.bezier()) {
                (Some(b), _) => Arc::new(Curve2d::BSpline(b.clone())),
                (None, Some(b)) => to_bspline(&Arc::new(Curve2d::Bezier(b.clone())))?,
                (None, None) => return Err(Error::NullObject("NewCurve2d: ProjLib_ComputeApprox without a curve")),
            };
            return self.accept(new_e, &c3d, made, &s, f3d, l3d, tol);
        }
        if let Some(new_f) = new_f {
            if let Some(ns) = bt::surface_transformed(new_f)? {
                s = ns;
            }
        }
        let init = Curve2dAdaptor::Geom(Geom2dAdaptorCurve::with_bounds(&c2d, f2d, l2d)?);
        let proj = ComputeApproxOnPolarSurface::with_init(&init, &curve, &enlarged(&s)?, tol)?;
        let made = match proj.bspline() {
            Some(b) if proj.is_done() => {
                let mut b = b.clone();
                let mut min_dist = prec::infinite();
                if s.is_u_periodic() {
                    min_dist = cmin(0.5 * s.u_period()?, min_dist);
                }
                if s.is_v_periodic() {
                    min_dist = cmin(0.5 * s.v_period()?, min_dist);
                }
                if s.is_u_periodic() || s.is_v_periodic() {
                    // It may have come out a period beside the old one.
                    let t = Vec2d::from_points(&b.value(f2d)?, &c2d.value(f2d)?);
                    if t.square_magnitude() > min_dist * min_dist {
                        b.translate(&t)?;
                    }
                }
                Arc::new(Curve2d::BSpline(b))
            }
            _ => to_bspline(&c2d)?,
        };
        self.accept(new_e, &c3d, made, &s, f3d, l3d, tol)
    }

    /// NewCurve2d for a seam: the first pass makes both curves, the second takes the other one.
    fn curve2d_of_seam(&self, e: &Edge, f: &Face, new_e: &Edge, new_f: Option<&Face>, tol: f64) -> Result<Answer2d> {
        let known = self.seams.borrow().iter().position(|x| x.as_shape().is_same(e.as_shape()));
        if let Some(c) = known.and_then(|i| self.second_curves.borrow().get(i).cloned()) {
            return Ok(match c.as_ref() {
                Curve2d::BSpline(_) | Curve2d::Bezier(_) => Some((Some(to_bspline(&c)?), tol)),
                _ => None,
            });
        }
        let null = Error::NullObject("NewCurve2d: no pcurve");
        let (Some(c2d), f2d, l2d, _) = bt::curve_on_surface(e, f) else { return Err(null) };
        let c2d = trimmed(c2d, f2d, l2d)?;
        let mut other = e.clone();
        other.set_orientation(e.orientation().reverse());
        let (Some(bis), f2d_bis, l2d_bis, _) = bt::curve_on_surface(&other, f) else { return Err(null) };
        let bis = trimmed(bis, f2d_bis, l2d_bis)?;
        let (old, _, _) = bt::curve_transformed(e)?;
        if old.is_none() {
            // OCCT goes on with the null curve where the edge needs a conversion.
            return Ok(None);
        }
        let (Some(c3d), f3d, l3d) = bt::curve_transformed(new_e)? else {
            return Err(Error::NullObject("NewCurve2d: the new edge has no curve"));
        };
        let on = new_f.unwrap_or(f);
        let s = bt::surface_transformed(on)?.ok_or(Error::NullObject("NewCurve2d: face without surface"))?;
        if new_f.is_none() {
            self.second_curves.borrow_mut().push(bis.clone());
        }
        let curve = CurveAdaptor::Geom(GeomAdaptorCurve::with_bounds(&c3d, f3d, l3d)?);
        let init = Curve2dAdaptor::Geom(Geom2dAdaptorCurve::with_bounds(&c2d, f2d, l2d)?);
        let init_bis = Curve2dAdaptor::Geom(Geom2dAdaptorCurve::with_bounds(&bis, f2d_bis, l2d_bis)?);
        let proj = ComputeApproxOnPolarSurface::with_two_inits(&init, &init_bis, &curve, &enlarged(&s)?, tol)?;
        let (made, second) = match (proj.bspline(), proj.curve2d()) {
            (Some(b), Ok(Some(second))) if proj.is_done() => (Arc::new(Curve2d::BSpline(b.clone())), second.clone()),
            _ => (to_bspline(&c2d)?, bis),
        };
        self.seams.borrow_mut().push(e.clone());
        self.second_curves.borrow_mut().push(second);
        self.accept(new_e, &c3d, made, &s, f3d, l3d, tol)
    }

    /// NewCurve2d, without the entry in the map.
    fn curve2d_of(&self, e: &Edge, f: &Face, new_e: &Edge, new_f: Option<&Face>) -> Result<Answer2d> {
        let tol = bt::tolerance_edge(e);
        if bt::degenerated(e) {
            let (Some(c2d), f2d, l2d, _) = bt::curve_on_surface(e, f) else {
                return Err(Error::NullObject("NewCurve2d: no pcurve"));
            };
            let c2d = if matches!(c2d.as_ref(), Curve2d::Trimmed(_)) { c2d } else { trimmed(c2d, f2d, l2d)? };
            return Ok(Some((Some(to_bspline(&c2d)?), tol)));
        }
        if occt_brepbuilder::tools::is_really_closed(e, f) {
            self.curve2d_of_seam(e, f, new_e, new_f, tol)
        } else {
            self.curve2d_of_edge(e, f, new_e, new_f, tol)
        }
    }

    /// newSurface (static): the converted surface of the face, transformed by the face's location.
    fn new_surface_of(&self, f: &Face) -> Result<Option<HSurface>> {
        let (s, l) = bt::surface(f);
        let Some(s) = s else { return Ok(None) };
        let map = self.map.borrow();
        match map.surfaces.iter().find(|(k, _)| Arc::ptr_eq(k, &s)) {
            Some((_, v)) => Ok(Some(Arc::new(v.transformed(l.transformation())?))),
            None => Ok(None),
        }
    }

    /// newCurve (static): the converted curve of the edge's 3D curve, transformed by the edge's location.
    fn new_curve_of(&self, e: &Edge) -> Result<Option<(HCurve, f64, f64)>> {
        let (c, l, f, la) = bt::curve(e);
        let Some(c) = c else { return Ok(None) };
        let map = self.map.borrow();
        match map.curves.iter().find(|(k, _)| Arc::ptr_eq(k, &c)) {
            Some((_, v)) => Ok(Some((Arc::new(v.transformed(l.transformation())?), f, la))),
            None => Ok(None),
        }
    }
}

fn change_bounds(knots: &[f64], a: f64, b: f64) -> Vec<f64> {
    let mut k = knots.to_vec();
    occt_bspl::bsplclib::reparametrize(a, b, &mut k);
    k
}

impl Modification for NurbsConvertModification {
    fn new_surface(&self, f: &Face) -> Result<Option<NewSurface>> {
        let (ss, l) = bt::surface(f);
        let Some(ss) = ss else { return Ok(None) };
        if matches!(ss.as_ref(), Surface::BSpline(_) | Surface::Bezier(_)) {
            return Ok(None);
        }
        let mut s: HSurface = ss.clone();
        let (curv_u1, curv_u2, curv_v1, curv_v2) = occt_bnd::brep_bnd_lib::uv_bounds(f)?;
        let tol = bt::tolerance_face(f);
        let tol_par = 0.1 * tol;
        let is_up = s.is_u_periodic();
        let is_vp = s.is_v_periodic();
        let (mut u1, mut u2, mut v1, mut v2) = (curv_u1, curv_u2, curv_v1, curv_v2);
        let (mut su1, mut su2, mut sv1, mut sv2) = s.bounds();
        if (u1 - su1).abs() <= tol_par {
            u1 = su1;
        }
        if (u2 - su2).abs() <= tol_par {
            u2 = su2;
        }
        if (v1 - sv1).abs() <= tol_par {
            v1 = sv1;
        }
        if (v2 - sv2).abs() <= tol_par {
            v2 = sv2;
        }
        if !is_up {
            u1 = cmax(su1, curv_u1);
            u2 = cmin(su2, curv_u2);
        }
        if !is_vp {
            v1 = cmax(sv1, curv_v1);
            v2 = cmin(sv2, curv_v2);
        }
        if is_up {
            let up = s.u_period()?;
            if u2 - u1 > up {
                u2 = u1 + up;
            }
        }
        if is_vp {
            let vp = s.v_period()?;
            if v2 - v1 > vp {
                v2 = v1 + vp;
            }
        }
        if (su1 - u1).abs() > tol || (su2 - u2).abs() > tol || (sv1 - v1).abs() > tol || (sv2 - v2).abs() > tol {
            s = Arc::new(Surface::RectangularTrimmed(RectangularTrimmedSurface::new(s, u1, u2, v1, v2, true, true)?));
        }
        (su1, su2, sv1, sv2) = s.bounds();
        let _ = (su2, sv2);
        let mut bs = occt_convert::geom_convert::surface_to_bspline_surface(&s)?;
        let (utol, vtol) = bs.resolution(tol);
        if (curv_u1 - su1).abs() > utol && !bs.is_u_periodic() {
            let k = change_bounds(bs.u_knots(), u1, u2);
            bs.set_u_knots(1, &k)?;
        }
        if (curv_v1 - sv1).abs() > vtol && !bs.is_v_periodic() {
            let k = change_bounds(bs.v_knots(), v1, v2);
            bs.set_v_knots(1, &k)?;
        }
        let ns: HSurface = Arc::new(Surface::BSpline(bs));
        let mut map = self.map.borrow_mut();
        if !map.surfaces.iter().any(|(k, _)| Arc::ptr_eq(k, &ss)) {
            map.surfaces.push((ss, ns.clone()));
        }
        Ok(Some(NewSurface { surface: Some(ns), loc: l, tol, rev_wires: false, rev_face: false }))
    }

    fn new_curve(&self, e: &Edge) -> Result<Option<(Option<HCurve>, Location, f64)>> {
        let tol = bt::tolerance_edge(e);
        if bt::degenerated(e) {
            return Ok(Some((None, Location::default(), tol)));
        }
        let (caux, l, f, la) = bt::curve(e);
        let Some(caux) = caux else { return Ok(None) };
        if matches!(caux.as_ref(), Curve::BSpline(_) | Curve::Bezier(_)) {
            if is_convert(e) {
                return Ok(Some((Some(Arc::new((*caux).clone())), l, tol)));
            }
            return Ok(None);
        }
        let mut c: HCurve = caux.clone();
        let tol_par = tol * 0.1;
        let keep_whole = if c.is_periodic() {
            let p = c.period()?;
            let d = (la - f).abs();
            (d - p).abs() <= tol_par && la <= p
        } else {
            false
        };
        if !keep_whole {
            c = Arc::new(Curve::Trimmed(TrimmedCurve::new(c, f, la, true, true)?));
        }
        let mut bc = occt_convert::geom_convert::curve_to_bspline_curve(&c, occt_convert::ParameterisationType::TgtThetaOver2)?;
        let (fnew, lnew) = (bc.first_parameter(), bc.last_parameter());
        if !bc.is_periodic() {
            let utol = bc.resolution(tol);
            if (f - fnew).abs() > utol || (la - lnew).abs() > utol {
                let k = change_bounds(bc.knots(), f, la);
                bc.set_knots(&k)?;
            }
        }
        let nc: HCurve = Arc::new(Curve::BSpline(bc));
        let mut map = self.map.borrow_mut();
        if !map.curves.iter().any(|(k, _)| Arc::ptr_eq(k, &caux)) {
            map.curves.push((caux, nc.clone()));
        }
        Ok(Some((Some(nc), l, tol)))
    }

    fn new_point(&self, _: &Vertex) -> Result<Option<(Pnt, f64)>> {
        Ok(None)
    }

    fn new_curve2d(&self, e: &Edge, f: &Face, new_e: &Edge, new_f: Option<&Face>) -> Result<Answer2d> {
        let made = self.curve2d_of(e, f, new_e, new_f)?;
        if let (Some((Some(new), _)), (Some(old), ..)) = (&made, bt::curve_on_surface(e, f)) {
            let mut map = self.map.borrow_mut();
            if !map.curves2d.iter().any(|(k, _)| Arc::ptr_eq(k, &old)) {
                map.curves2d.push((old, new.clone()));
            }
        }
        Ok(made)
    }

    fn new_parameter(&self, v: &Vertex, e: &Edge) -> Result<Option<(f64, f64)>> {
        let tol = bt::tolerance_vertex(v);
        if bt::degenerated(e) {
            return Ok(None);
        }
        let pnt = bt::pnt(v);
        let p = bt::parameter(v, e)?;
        match self.new_curve_of(e)? {
            None => Ok(None),
            Some((nc, first, last)) => Ok(new_parameter_3d(&pnt, &nc, first, last, tol, p)?.map(|np| (np, tol))),
        }
    }

    fn continuity(&self, e: &Edge, f1: &Face, f2: &Face, _: &Edge, _: &Face, _: &Face) -> Result<Continuity> {
        Ok(bt::continuity_faces(e, f1, f2))
    }

    fn new_triangulation(&self, f: &Face) -> Result<Option<HTriangulation>> {
        let Some(t) = COPY.new_triangulation(f)? else { return Ok(None) };
        if t.read().has_uv_nodes() {
            if let (Some(old), Some(new)) = (bt::surface(f).0, self.new_surface_of(f)?) {
                let tol = bt::tolerance_face(f);
                let new = SurfaceAdaptor::Geom(GeomAdaptorSurface::new(&new)?);
                for uv in &mut t.write().uv_nodes {
                    let p = old.value(uv.x(), uv.y())?;
                    if let Some(moved) = new_uv(&p, &new, tol, uv)? {
                        *uv = moved;
                    }
                }
            }
        }
        Ok(Some(t))
    }

    fn new_polygon(&self, e: &Edge) -> Result<Option<Arc<Polygon3D>>> {
        let Some(p) = COPY.new_polygon(e)?.filter(|p| p.has_parameters()) else { return Ok(None) };
        let tol = bt::tolerance_edge(e);
        let ((Some(old), _, _), Some((new, first, last))) = (bt::curve_transformed(e)?, self.new_curve_of(e)?) else {
            return Ok(None);
        };
        let mut p = (*p).clone();
        for t in &mut p.parameters {
            if let Some(moved) = new_parameter_3d(&old.value(*t)?, &new, first, last, tol, *t)? {
                *t = moved;
            }
        }
        Ok(Some(Arc::new(p)))
    }

    fn new_polygon_on_triangulation(&self, e: &Edge, f: &Face) -> Result<Option<Arc<PolygonOnTriangulation>>> {
        let Some(p) = COPY.new_polygon_on_triangulation(e, f)? else { return Ok(None) };
        if !p.has_parameters() {
            return Ok(Some(p));
        }
        let mut p = (*p).clone();
        let tol = cmax(bt::tolerance_edge(e), p.deflection);
        let (old_c, first, last, _) = bt::curve_on_surface(e, f);
        let new_c = old_c.as_ref().and_then(|c| {
            self.map.borrow().curves2d.iter().find(|(k, _)| Arc::ptr_eq(k, c)).map(|(_, new)| new.clone())
        });
        if let (Some(old_s), Some(new_s), Some(old_c), Some(new_c)) = (bt::surface(f).0, self.new_surface_of(f)?, old_c, new_c) {
            let on = GeomAdaptorSurface::new(&old_s)?;
            let tol_2d = cmax(on.u_resolution(tol), on.v_resolution(tol));
            let new_s = SurfaceAdaptor::Geom(GeomAdaptorSurface::new(&new_s)?);
            for t in &mut p.parameters {
                let uv = old_c.value(*t)?;
                let Some(uv) = new_uv(&old_s.value(uv.x(), uv.y())?, &new_s, tol, &uv)? else { continue };
                if let Some(moved) = new_parameter_2d(&uv, &new_c, first, last, tol_2d, *t)? {
                    *t = moved;
                }
            }
        }
        Ok(Some(Arc::new(p)))
    }
}

/// BRepBuilderAPI_NurbsConvert: all geometry of a shape as B-splines.
pub struct NurbsConvert {
    modifier: Modifier,
    shape: Shape,
    /// Vertices of the input that got a bigger tolerance: the input keeps its own.
    replaced: IndexedDataMapOfShape<Shape>,
    subs: ReShape,
}

impl NurbsConvert {
    pub fn new(s: &Shape) -> Result<Self> {
        if s.is_null() {
            return Err(Error::NullObject("BRepBuilderAPI_ModifyShape::DoModif"));
        }
        let mut modifier = Modifier::new(s);
        let modification = NurbsConvertModification::new();
        modifier.perform(&modification)?;
        let shape = if modifier.is_done() { modifier.modified_shape(s)?.clone() } else { Shape::default() };
        let mut me = Self { modifier, shape, replaced: IndexedDataMapOfShape::new(), subs: ReShape::new() };
        me.correct_vertex_tol(s, &modification.updated_edges.borrow())?;
        Ok(me)
    }

    /// CorrectVertexTol()
    fn correct_vertex_tol(&mut self, input: &Shape, updated: &[Edge]) -> Result<()> {
        let mut own = MapOfShape::new();
        let mut exp = Explorer::find(input, ShapeEnum::Vertex);
        while exp.more() {
            occt_parallel::tick();
            own.add(exp.current());
            exp.next();
        }
        for e in updated {
            let tol = bt::tolerance_edge(e);
            let above = tol + (tol.next_up() - tol);
            let mut it = occt_topo::topods::Iterator::new(e.as_shape(), true, true);
            while it.more() {
                occt_parallel::tick();
                let v = Vertex::from_shape_unchecked(it.value().clone());
                it.next();
                if !own.contains(v.as_shape()) {
                    Builder.update_vertex_tol(&v, above)?;
                    continue;
                }
                let known = self.replaced.find_index(v.as_shape());
                if known > 0 {
                    let new = Vertex::from_shape_unchecked(self.replaced.find_from_index(known).clone());
                    Builder.update_vertex_tol(&new, above)?;
                } else if bt::tolerance_vertex(&v) < tol {
                    let mut new = Builder.make_vertex(&bt::pnt(&v), above);
                    new.set_orientation(v.orientation());
                    self.replaced.add(v.as_shape(), new.into_shape());
                }
            }
        }
        if self.replaced.extent() == 0 {
            return Ok(());
        }
        for i in 1..=self.replaced.extent() {
            self.subs.replace(self.replaced.find_key(i), self.replaced.find_from_index(i));
        }
        self.subs.apply(&self.shape, ShapeEnum::Shape)?;
        self.shape = self.subs.value(&self.shape);
        Ok(())
    }

    pub fn is_done(&self) -> bool {
        self.modifier.is_done()
    }

    pub fn shape(&self) -> &Shape {
        &self.shape
    }

    /// ModifiedShape(S)
    pub fn modified_shape(&self, s: &Shape) -> Result<Shape> {
        let i = self.replaced.find_index(s);
        if s.shape_type() == ShapeEnum::Vertex && i > 0 {
            return Ok(self.replaced.find_from_index(i).clone());
        }
        let new = self.modifier.modified_shape(s)?;
        Ok(if self.replaced.extent() == 0 { new.clone() } else { self.subs.value(new) })
    }
}

/// BRepBuilderAPI_GTransform(S, T): NurbsConvert, then the Modifier with a GTrsfModification on its result.
pub fn gtransform(s: &Shape, t: &GTrsf) -> Result<Shape> {
    let nurbs = NurbsConvert::new(s)?;
    let mut m = Modifier::new(nurbs.shape());
    m.perform(&GTrsfModification::new(t))?;
    Ok(if m.is_done() { m.modified_shape(nurbs.shape())?.clone() } else { Shape::default() })
}
