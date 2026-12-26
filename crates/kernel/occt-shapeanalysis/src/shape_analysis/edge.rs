// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of `ShapeAnalysis_Edge.{hxx,cxx}`.

use crate::Result;
use std::ops::Sub;
use std::sync::Arc;

use occt_brepadaptor::{BRepAdaptorCurve, Curve2dAdaptor, CurveAdaptor, CurveOnSurface, SurfaceAdaptor};
use occt_brepbuilder2::gcpnts::abscissa::AbscissaPoint;
use occt_brepextrema::DistShapeShape;
use occt_check::validate_edge::ValidateEdge;
use occt_geom::geom2d::{Curve2d, GeomCurve2d, HCurve2d};
use occt_geom::Geom2dAdaptorCurve;
use occt_geom::{GeomAdaptorCurve, GeomAdaptorSurface, GeomCurve, GeomSurface, HCurve, HSurface, Surface};
use occt_gp::{Pnt, Pnt2d, precision, Vec2d};
use occt_topo::brep::tool as bt;
use occt_topo::top_exp;
use occt_topo::topods::{Edge, Face, Vertex};
use occt_topo::{Builder, Location, Orientation};

use crate::prelude::{point_of, tol_of};
use crate::shape_extend::{decode_status, encode_status, Status};

/// `ShapeAnalysis_Edge`: edge geometry queries and consistency checks.
#[derive(Clone, Copy, Debug, Default)]
pub struct ShapeAnalysisEdge {
    status: i32,
}

impl ShapeAnalysisEdge {
    pub fn new() -> Self {
        Self { status: 0 }
    }

    pub fn status(&self, status: Status) -> bool {
        decode_status(self.status, status)
    }

    pub fn status_flags(&self) -> i32 {
        self.status
    }

    pub fn bound_uv_face(&self, edge: &Edge, face: &Face) -> Result<Option<(Pnt2d, Pnt2d)>> {
        let (s, l) = bt::surface(face);
        s.map_or(Ok(None), |s| self.bound_uv(edge, &s, &l))
    }

    pub fn bound_uv(&self, edge: &Edge, surface: &HSurface, location: &Location) -> Result<Option<(Pnt2d, Pnt2d)>> {
        let (Some(c2d), uf, ul) = self.pcurve(edge, surface, location, true) else { return Ok(None) };
        Ok(Some((c2d.value(uf)?, c2d.value(ul)?)))
    }

    pub fn has_curve3d(&self, edge: &Edge) -> bool {
        if edge.as_shape().is_null() {
            return false;
        }
        let (c3d, _, _, _) = bt::curve(edge);
        c3d.is_some()
    }

    pub fn curve3d(&self, edge: &Edge, orient: bool) -> (Option<HCurve>, f64, f64) {
        let (mut c3d, loc, mut cf, mut cl) = bt::curve(edge);
        if let Some(c) = c3d.take() {
            if !loc.is_identity() {
                if let Ok(tc) = c.transformed(loc.transformation()) {
                    cf = tc.transformed_parameter(cf, loc.transformation());
                    cl = tc.transformed_parameter(cl, loc.transformation());
                    c3d = Some(Arc::new(tc));
                } else {
                    c3d = Some(c);
                }
            } else {
                c3d = Some(c);
            }
        }
        if orient && edge.as_shape().orientation() == Orientation::Reversed {
            std::mem::swap(&mut cf, &mut cl);
        }
        (c3d, cf, cl)
    }

    pub fn is_closed3d(&self, edge: &Edge) -> bool {
        let (c3d, _, _, _) = bt::curve(edge);
        let Some(c3d) = c3d else { return false };
        if !c3d.is_closed() {
            return false;
        }
        self.first_vertex(edge).as_shape().is_same(self.last_vertex(edge).as_shape())
    }

    pub fn has_pcurve_face(&self, edge: &Edge, face: &Face) -> bool {
        let (s, l) = bt::surface(face);
        match s {
            Some(s) => self.has_pcurve(edge, &s, &l),
            None => false,
        }
    }

    pub fn has_pcurve(&self, edge: &Edge, surface: &HSurface, location: &Location) -> bool {
        let (c2d, _, _, _) = crate::prelude::curve_on_surface_sl(edge, Some(surface), location);
        c2d.is_some()
    }

    pub fn pcurve_face(&self, edge: &Edge, face: &Face, orient: bool) -> (Option<HCurve2d>, f64, f64) {
        let (s, l) = bt::surface(face);
        match s {
            Some(s) => self.pcurve(edge, &s, &l, orient),
            None => (None, 0.0, 0.0),
        }
    }

    pub fn pcurve(&self, edge: &Edge, surface: &HSurface, location: &Location, orient: bool) -> (Option<HCurve2d>, f64, f64) {
        let (c2d, mut cf, mut cl, _) = crate::prelude::curve_on_surface_sl(edge, Some(surface), location);
        if orient && edge.as_shape().orientation() == Orientation::Reversed {
            std::mem::swap(&mut cf, &mut cl);
        }
        (c2d, cf, cl)
    }

    pub fn is_seam_face(&self, edge: &Edge, face: &Face) -> bool {
        bt::is_closed_on_face(edge, face)
    }

    pub fn is_seam(&self, edge: &Edge, surface: &HSurface, location: &Location) -> bool {
        bt::is_closed_on_surface(edge, Some(surface), location)
    }

    pub fn first_vertex(&self, edge: &Edge) -> Vertex {
        if edge.as_shape().orientation() == Orientation::Reversed {
            let mut v = top_exp::last_vertex(edge, false);
            v.reverse();
            v
        } else {
            top_exp::first_vertex(edge, false)
        }
    }

    pub fn last_vertex(&self, edge: &Edge) -> Vertex {
        if edge.as_shape().orientation() == Orientation::Reversed {
            let mut v = top_exp::first_vertex(edge, false);
            v.reverse();
            v
        } else {
            top_exp::last_vertex(edge, false)
        }
    }

    pub fn get_end_tangent2d_face(&self, edge: &Edge, face: &Face, at_end: bool, dparam: f64) -> Result<Option<(Pnt2d, Vec2d)>> {
        let (s, l) = bt::surface(face);
        s.map_or(Ok(None), |s| self.get_end_tangent2d(edge, &s, &l, at_end, dparam))
    }

    pub fn get_end_tangent2d(
        &self,
        edge: &Edge,
        s: &HSurface,
        l: &Location,
        at_end: bool,
        dparam: f64,
    ) -> Result<Option<(Pnt2d, Vec2d)>> {
        let (mut pnt, mut v) = (Pnt2d::new(0.0, 0.0), Vec2d::new(0.0, 0.0));
        Ok(self.end_tangent2d(edge, s, l, at_end, &mut pnt, &mut v, dparam)?.then_some((pnt, v)))
    }

    /// `ShapeAnalysis_Edge::GetEndTangent2d` with the results where the caller has them: without a tangent the point
    /// is still set, without a pcurve it is left as it was.
    #[allow(clippy::too_many_arguments)]
    pub fn end_tangent2d(&self, edge: &Edge, s: &HSurface, l: &Location, at_end: bool, pnt: &mut Pnt2d, v: &mut Vec2d, dparam: f64) -> Result<bool> {
        let (c2d, cf, cl) = self.pcurve(edge, s, l, true);
        let Some(c2d) = c2d else {
            *v = Vec2d::new(0.0, 0.0);
            return Ok(false);
        };
        let mut dpnew = dparam;
        let pc2 = precision::p_confusion() * precision::p_confusion();
        if dpnew > precision::confusion() {
            let delta = (cl - cf) * dpnew;
            if delta.abs() < precision::p_confusion() {
                dpnew = 0.0;
            } else {
                if at_end {
                    *pnt = c2d.d0(cl)?;
                    *v = Vec2d::from_xy(pnt.xy().sub(c2d.d0(cl - delta)?.xy()));
                } else {
                    *pnt = c2d.d0(cf)?;
                    *v = Vec2d::from_xy(c2d.d0(cf + delta)?.xy().sub(pnt.xy()));
                }
                if v.square_magnitude() < pc2 {
                    dpnew = 0.0;
                }
            }
        }
        if dpnew <= precision::confusion() {
            let par = if at_end { cl } else { cf };
            let d1 = c2d.d1(par)?;
            (*pnt, *v) = (d1.p, d1.d1);
            if v.square_magnitude() < pc2 {
                let d2 = c2d.d2(par)?;
                (*pnt, *v) = (d2.p, d2.d2);
                if v.square_magnitude() < pc2 {
                    let d3 = c2d.d3(par)?;
                    (*pnt, *v) = (d3.p, d3.d3);
                    if v.square_magnitude() < pc2 {
                        let p2 = c2d.d0(if at_end { cf } else { cl })?;
                        *v = Vec2d::from_xy(p2.xy().sub(pnt.xy()));
                        if v.square_magnitude() < pc2 {
                            return Ok(false);
                        }
                    }
                }
            }
            if edge.as_shape().orientation() == Orientation::Reversed {
                v.reverse();
            }
        }
        Ok(true)
    }

    pub fn check_curve3d_with_pcurve_face(&mut self, edge: &Edge, face: &Face) -> Result<bool> {
        let (s, l) = bt::surface(face);
        Ok(match s {
            Some(s) => self.check_curve3d_with_pcurve(edge, &s, &l)?,
            None => {
                self.status = encode_status(Status::Fail1);
                false
            }
        })
    }

    pub fn check_curve3d_with_pcurve(&mut self, edge: &Edge, surface: &HSurface, location: &Location) -> Result<bool> {
        self.status = encode_status(Status::Ok);
        if matches!(surface.as_ref(), Surface::Plane(_)) {
            return Ok(false);
        }
        let (c2d, f2d, l2d) = self.pcurve(edge, surface, location, false);
        let Some(c2d) = c2d else {
            self.status |= encode_status(Status::Fail1);
            return Ok(false);
        };
        let (c3d, f3d, l3d) = self.curve3d(edge, false);
        let Some(c3d) = c3d else {
            self.status |= encode_status(Status::Fail2);
            return Ok(false);
        };
        let fv = self.first_vertex(edge);
        let lv = self.last_vertex(edge);
        if fv.as_shape().is_null() || lv.as_shape().is_null() {
            return Ok(false);
        }
        let preci1 = tol_of(&fv)?;
        let preci2 = tol_of(&lv)?;
        let (p2d1, p2d2) = (c2d.value(f2d)?, c2d.value(l2d)?);
        let (p1a, p1b) = (c3d.value(f3d)?, c3d.value(l3d)?);
        let p2a = surface.value(p2d1.x(), p2d1.y())?.transformed(location.transformation());
        let p2b = surface.value(p2d2.x(), p2d2.y())?.transformed(location.transformation());
        Ok(self.check_points(&p1a, &p1b, &p2a, &p2b, preci1, preci2))
    }

    pub fn check_points(&mut self, p1a: &Pnt, p1b: &Pnt, p2a: &Pnt, p2b: &Pnt, preci1: f64, preci2: f64) -> bool {
        self.status = encode_status(Status::Ok);
        if p1a.square_distance(p2a) <= preci1 * preci1 && p1b.square_distance(p2b) <= preci2 * preci2 {
            false
        } else {
            if p1a.distance(p2b) + p1b.distance(p2a) < p1a.distance(p2a) + p1b.distance(p2b) {
                self.status |= encode_status(Status::Done1);
            }
            true
        }
    }

    pub fn check_vertices_with_curve3d(&mut self, edge: &Edge, preci: f64, vtx: i32) -> Result<bool> {
        self.status = encode_status(Status::Ok);
        let v1 = self.first_vertex(edge);
        let v2 = self.last_vertex(edge);
        let p1v = point_of(&v1)?;
        let p2v = point_of(&v2)?;
        let (c3d, cf, cl) = self.curve3d(edge, true);
        let Some(c3d) = c3d else {
            self.status |= encode_status(Status::Fail1);
            return Ok(false);
        };
        for (nb, v, p, u, done) in [(1, &v1, p1v, cf, Status::Done1), (2, &v2, p2v, cl, Status::Done2)] {
            if vtx == 3 - nb {
                continue;
            }
            let tol = if preci < 0.0 { tol_of(v)? } else { preci };
            if p.distance(&c3d.value(u)?) > tol {
                self.status |= encode_status(done);
            }
        }
        Ok(self.status(Status::Done))
    }

    pub fn check_vertices_with_pcurve_face(&mut self, edge: &Edge, face: &Face, preci: f64, vtx: i32) -> Result<bool> {
        let (s, l) = bt::surface(face);
        Ok(match s {
            Some(s) => self.check_vertices_with_pcurve(edge, &s, &l, preci, vtx)?,
            None => {
                self.status = encode_status(Status::Fail1);
                false
            }
        })
    }

    pub fn check_vertices_with_pcurve(
        &mut self,
        edge: &Edge,
        surf: &HSurface,
        loc: &Location,
        preci: f64,
        vtx: i32,
    ) -> Result<bool> {
        self.status = encode_status(Status::Ok);
        let v1 = self.first_vertex(edge);
        let v2 = self.last_vertex(edge);
        let p1v = point_of(&v1)?;
        let p2v = point_of(&v2)?;
        let (c2d, cf, cl) = self.pcurve(edge, surf, loc, true);
        let Some(c2d) = c2d else {
            self.status |= encode_status(Status::Fail1);
            return Ok(false);
        };
        for (nb, v, p, u, done) in [(1, &v1, p1v, cf, Status::Done1), (2, &v2, p2v, cl, Status::Done2)] {
            if vtx == 3 - nb {
                continue;
            }
            let uv = c2d.value(u)?;
            let mut on_surface = surf.value(uv.x(), uv.y())?;
            if !loc.is_identity() {
                on_surface.transform(loc.transformation());
            }
            let tol = if preci < 0.0 { tol_of(v)? } else { preci };
            if p.distance(&on_surface) > tol {
                self.status |= encode_status(done);
            }
        }
        Ok(self.status(Status::Done))
    }

    fn check_vertex_tol_impl(&mut self, edge: &Edge, face: Option<&Face>, check_all: bool) -> Result<(bool, f64, f64)> {
        let mut status = encode_status(Status::Ok);
        let v1 = self.first_vertex(edge);
        let v2 = self.last_vertex(edge);
        if v1.as_shape().is_null() || v2.as_shape().is_null() {
            self.status = status | encode_status(Status::Fail1);
            return Ok((false, 0.0, 0.0));
        }
        let old1 = tol_of(&v1)?;
        let old2 = tol_of(&v2)?;
        let pnt1 = point_of(&v1)?;
        let pnt2 = point_of(&v2)?;

        let mut toler1 = 0.0_f64;
        let mut toler2 = 0.0_f64;
        let (c3d, a, b) = self.curve3d(edge, true);
        if let Some(c3d) = c3d {
            toler1 = pnt1.square_distance(&c3d.value(a)?);
            toler2 = pnt2.square_distance(&c3d.value(b)?);
        } else if !bt::degenerated(edge) {
            status |= encode_status(Status::Fail2);
        }

        let mut on_surface = |sae: &Self, s: &HSurface, l: &Location| -> Result<bool> {
            let (Some(pc), a, b) = sae.pcurve(edge, s, l, true) else { return Ok(false) };
            let place = |u: f64| -> Result<Pnt> {
                let p = pc.value(u)?;
                Ok(s.value(p.x(), p.y())?.transformed(l.transformation()))
            };
            toler1 = toler1.max(pnt1.square_distance(&place(a)?));
            toler2 = toler2.max(pnt2.square_distance(&place(b)?));
            Ok(true)
        };
        if check_all {
            let curves = edge.tshape().and_then(|t| t.edge_data()).map(|te| te.curves.clone()).unwrap_or_default();
            for cr in curves.iter().filter(|cr| cr.is_gcurve() && cr.is_curve_on_surface()) {
                if let Some(s) = cr.surface() {
                    on_surface(self, s, &edge.location().multiplied(cr.location()))?;
                }
            }
        } else if let Some(face) = face.filter(|f| !f.is_null()) {
            if let (Some(s), l) = bt::surface(face) {
                if !on_surface(self, &s, &l)? {
                    status |= encode_status(Status::Fail3);
                }
            }
        }

        let tole = bt::tolerance_edge(edge);
        toler1 = (1.0000001 * toler1.sqrt()).max(tole);
        toler2 = (1.0000001 * toler2.sqrt()).max(tole);
        if toler1 > old1 {
            status |= encode_status(Status::Done1);
        }
        if toler2 > old2 {
            status |= encode_status(Status::Done2);
        }
        self.status = status;
        Ok((self.status(Status::Done), toler1, toler2))
    }

    pub fn check_vertex_tolerance_face(&mut self, edge: &Edge, face: &Face) -> Result<(bool, f64, f64)> {
        Ok(self.check_vertex_tol_impl(edge, Some(face), false)?)
    }

    pub fn check_vertex_tolerance(&mut self, edge: &Edge) -> Result<(bool, f64, f64)> {
        Ok(self.check_vertex_tol_impl(edge, None, true)?)
    }

    pub fn check_same_parameter(&mut self, edge: &Edge, nb_control: i32) -> Result<(bool, f64)> {
        self.check_same_parameter_face(edge, &Face::default(), nb_control)
    }

    /// CheckSameParameter: how far the pcurves of an edge are from its curve, that on one face or all.
    pub fn check_same_parameter_face(&mut self, edge: &Edge, face: &Face, nb_control: i32) -> Result<(bool, f64)> {
        self.status = encode_status(Status::Ok);
        let mut maxdev = 0.0_f64;
        if bt::degenerated(edge) {
            return Ok((false, maxdev));
        }
        // The tolerance as it is stored: BRep_Tool::Tolerance gives at least 1e-7.
        let stored = edge.tshape().and_then(|t| t.edge_data()).map(|te| (te.same_parameter(), te.tolerance));
        let (same_parameter, tolerance) = stored.unwrap_or((false, 0.));
        let (Some(c3d), a_first, a_last) = self.curve3d(edge, false) else {
            self.status |= encode_status(Status::Fail1);
            return Ok((false, maxdev));
        };
        let gac = CurveAdaptor::Geom(GeomAdaptorCurve::with_bounds(&c3d, a_first, a_last)?);
        let (face_surf, face_loc) = if face.is_null() { (None, Location::default()) } else { bt::surface(face) };

        let mut measure = |pc: &HCurve2d, f: f64, l: f64, s: &HSurface, loc: &Location| -> Result<bool> {
            let s = if loc.is_identity() { s.clone() } else { Arc::new(s.transformed(loc.transformation())?) };
            let pc = Curve2dAdaptor::Geom(Geom2dAdaptorCurve::with_bounds(pc, f, l)?);
            let acs = CurveOnSurface::new(pc, SurfaceAdaptor::Geom(GeomAdaptorSurface::new(&s)?))?;
            let mut v = ValidateEdge::new(&gac, &acs, same_parameter);
            v.set_control_points_number(nb_control - 1);
            v.process()?;
            v.update_tolerance(&mut maxdev);
            Ok(v.is_done())
        };
        let mut is_done = true;
        let mut is_pcurve_found = false;
        let mut i = 1;
        while let Some((Some(pc), Some(s), loc, f, l)) = bt::curve_on_surface_index(edge, i) {
            occt_parallel::tick();
            i += 1;
            if face_surf.as_ref().is_some_and(|fs| !Arc::ptr_eq(fs, &s) || face_loc != loc) {
                continue;
            }
            is_pcurve_found = true;
            is_done &= measure(&pc, f, l, &s, &loc)?;
        }
        if let (false, Some(fs)) = (is_pcurve_found, &face_surf) {
            // On a plane without a pcurve: the projection of the curve.
            if let (Some(pc), _, _) = bt::curve_on_plane(edge, Some(fs), &face_loc)? {
                is_done &= measure(&pc, a_first, a_last, fs, &face_loc)?;
            }
        }
        if !is_done {
            self.status |= encode_status(Status::Fail2);
        }
        if maxdev > tolerance {
            self.status |= encode_status(Status::Done1);
        }
        if !same_parameter {
            self.status |= encode_status(Status::Done2);
        }
        Ok((self.status(Status::Done), maxdev))
    }

    pub fn check_overlapping(&mut self, edge1: &Edge, edge2: &Edge, tol_overlap: &mut f64, domain_dist: f64) -> Result<bool> {
        let mut is_overlap;
        let len1 = AbscissaPoint::length_all(&CurveAdaptor::from(BRepAdaptorCurve::new(edge1)?), None)?;
        let len2 = AbscissaPoint::length_all(&CurveAdaptor::from(BRepAdaptorCurve::new(edge2)?), None)?;
        let (first_edge, sec_edge) = if len1 >= len2 { (edge2, edge1) } else { (edge1, edge2) };
        let length = len1.min(len2);
        let step = length / 2.0;
        is_overlap = is_overlap_part_edges(first_edge, sec_edge, *tol_overlap, step, 0.0, length)?;
        if is_overlap {
            self.status |= encode_status(Status::Done3);
            return Ok(true);
        }
        if domain_dist == 0.0 {
            return Ok(false);
        }

        let domain_tol = if domain_dist > length { length } else { domain_dist };
        let mut min_dist = DistShapeShape::default();
        min_dist.set_deflection(*tol_overlap);
        min_dist.load_s1(first_edge.as_shape());
        min_dist.load_s2(sec_edge.as_shape());
        let mut res_tol = *tol_overlap;
        min_dist.perform()?;
        if min_dist.is_done() {
            res_tol = min_dist.value()?;
            if res_tol >= *tol_overlap {
                return Ok(false);
            }
            let nb_sol = min_dist.nb_solution();
            let mut i = 1;
            while i <= nb_sol && !is_overlap {
                occt_parallel::tick();
                let length_p = match min_dist.support_type_shape1(i)? {
                    occt_brepextrema::SupportType::IsVertex => {
                        let (v1, _) = top_exp::vertices(first_edge, true);
                        if v1.is_same(&min_dist.support_on_shape1(i)?) { 0.0 } else { length }
                    }
                    occt_brepextrema::SupportType::IsOnEdge => {
                        let (a_first, _) = bt::range(first_edge);
                        let curve = CurveAdaptor::from(BRepAdaptorCurve::new(first_edge)?);
                        AbscissaPoint::length(&curve, a_first, min_dist.par_on_edge_s1(i)?, None)?
                    }
                    _ => {
                        i += 1;
                        continue;
                    }
                };
                let mut start_length = length_p - domain_tol / 2.0;
                if start_length < 0.0 {
                    start_length = 0.0;
                }
                let mut end_length = length_p + domain_tol / 2.0;
                if end_length > length {
                    end_length = length;
                    start_length = end_length - domain_tol;
                }
                let step = (end_length - start_length) / 5.0;
                is_overlap = is_overlap_part_edges(first_edge, sec_edge, *tol_overlap, step, start_length, end_length)?;
                i += 1;
            }
        }
        if is_overlap {
            self.status |= encode_status(Status::Done4);
        }
        *tol_overlap = res_tol;
        Ok(is_overlap)
    }

    pub fn check_pcurve_range(the_first: f64, the_last: f64, the_pc: &HCurve2d) -> bool {
        let eps = precision::p_confusion();
        let mut is_valid = true;
        let mut is_periodic = the_pc.is_periodic();
        let mut a_period = precision::REAL_LAST;
        if is_periodic {
            a_period = the_pc.period().unwrap_or(precision::REAL_LAST);
        }
        let mut fp = the_pc.first_parameter();
        let mut lp = the_pc.last_parameter();
        if let Curve2d::Trimmed(t) = the_pc.as_ref() {
            fp = t.basis_curve().first_parameter();
            lp = t.basis_curve().last_parameter();
            is_periodic = t.basis_curve().is_periodic();
            if is_periodic {
                a_period = t.basis_curve().period().unwrap_or(precision::REAL_LAST);
            }
        }
        #[allow(clippy::if_same_then_else)]
        if is_periodic && (the_last - the_first > a_period + eps) {
            is_valid = false;
        } else if !is_periodic && (the_first < fp - eps || the_last > lp + eps) {
            is_valid = false;
        }
        is_valid
    }
}

/// Whether the points of `first_edge` between two arc lengths lie on `sec_edge`. A step of nothing asks one point only.
fn is_overlap_part_edges(first_edge: &Edge, sec_edge: &Edge, tolerance: f64, step: f64, start_length: f64, end_length: f64) -> Result<bool> {
    let curve = CurveAdaptor::from(BRepAdaptorCurve::new(first_edge)?);
    let mut min_dist = DistShapeShape::default();
    min_dist.load_s1(sec_edge.as_shape());

    let mut a_s = start_length;
    while a_s <= end_length {
        occt_parallel::tick();
        let point = if a_s <= precision::confusion() {
            Some(point_of(&top_exp::first_vertex(first_edge, true))?)
        } else {
            let at = AbscissaPoint::new_tol(precision::confusion(), &curve, a_s, curve.first_parameter())?;
            if at.is_done() { Some(curve.d0(at.parameter()?)?) } else { None }
        };
        if let Some(p) = point {
            min_dist.load_s2(Builder.make_vertex(&p, precision::confusion()).as_shape());
            min_dist.perform()?;
            if min_dist.is_done() && min_dist.value()? >= tolerance {
                return Ok(false);
            }
        }
        if step <= 0.0 {
            break;
        }
        a_s += step / 2.0;
    }
    Ok(true)
}
