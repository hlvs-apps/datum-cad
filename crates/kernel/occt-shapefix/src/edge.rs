// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Port of OCCT 8.0.2 TKShHealing/ShapeFix/ShapeFix_Edge.{hxx,cxx}
// Copyright (c) 1999-2014 OPEN CASCADE SAS
// Licensed under LGPL-2.1-only WITH OCCT-exception-1.0

//! Port of `ShapeFix_Edge.{hxx,cxx}`: repair pcurves, 3D curves, vertex tolerances, reversed 2D
//! curves, and same-parameter flags on edges.

use crate::Result;
use std::sync::Arc;

use occt_approx2::geomlib::same_range as same_range_2d;
use occt_brepbuilder2::brep_lib::same_parameter::same_parameter_edge;
use occt_geom::geom2d::{
    BezierCurve2d, Curve2d, GeomCurve2d, HCurve2d, Line2d, TrimmedCurve2d,
};
use occt_geom::{GeomCurve, GeomSurface, HSurface, Surface};
use occt_gp::{precision, Pnt2d, Trsf2d, Vec2d};
use occt_shapeanalysis::shape_analysis::{
    HSurfaceAnalysis, ShapeAnalysisCurve, ShapeAnalysisEdge,
};
use occt_shapeanalysis::prelude::curve3d;
use occt_shapeanalysis::shape_build::{HReShape, ShapeBuildEdge};
use occt_shapeanalysis::shape_construct::ProjectCurveOnSurface;
use occt_shapeanalysis::shape_extend::{decode_status, encode_status, Status};
use occt_topo::brep::tool as bt;
use occt_topo::brep::CurveRepresentation;
use occt_topo::top_exp;
use occt_topo::{Builder, Edge, Face, Location, Orientation, ShapeEnum};

use occt_shapeanalysis::prelude::tol_of;
use crate::shape_tolerance::ShapeFixShapeTolerance;

/// `ShapeFix_Edge`.
#[derive(Clone)]
pub struct ShapeFixEdge {
    status: i32,
    projector: ProjectCurveOnSurface,
    context: Option<HReShape>,
}

impl Default for ShapeFixEdge {
    fn default() -> Self {
        Self {
            status: encode_status(Status::Ok),
            projector: ProjectCurveOnSurface::new(),
            context: None,
        }
    }
}

impl ShapeFixEdge {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn projector(&self) -> &ProjectCurveOnSurface {
        &self.projector
    }

    pub fn projector_mut(&mut self) -> &mut ProjectCurveOnSurface {
        &mut self.projector
    }

    pub fn status(&self, status: Status) -> bool {
        decode_status(self.status, status)
    }

    pub fn status_flags(&self) -> i32 {
        self.status
    }

    pub fn context(&self) -> Option<&HReShape> {
        self.context.as_ref()
    }

    pub fn set_context(&mut self, context: Option<HReShape>) {
        self.context = context;
    }

    /// `ShapeFix_Edge::FixRemovePCurve(edge, face)`.
    pub fn fix_remove_pcurve_face(&mut self, edge: &Edge, face: &Face) -> Result<bool> {
        let (Some(surf), loc) = bt::surface(face) else {
            return Ok(false);
        };
        Ok(self.fix_remove_pcurve(edge, &surf, &loc)?)
    }

    /// `ShapeFix_Edge::FixRemovePCurve(edge, surface, location)`.
    pub fn fix_remove_pcurve(&mut self, edge: &Edge, surface: &HSurface, loc: &Location) -> Result<bool> {
        self.status = encode_status(Status::Ok);
        let mut ea = ShapeAnalysisEdge::new();
        let result = ea.check_vertices_with_pcurve(edge, surface, loc, -1.0, 0)?;
        if result {
            ShapeBuildEdge.remove_pcurve_surface(edge, surface, loc);
        }
        Ok(result)
    }

    /// `ShapeFix_Edge::FixRemoveCurve3d`.
    pub fn fix_remove_curve3d(&mut self, edge: &Edge) -> Result<bool> {
        self.status = encode_status(Status::Ok);
        let mut ea = ShapeAnalysisEdge::new();
        let result = ea.check_vertices_with_curve3d(edge, -1.0, 0)?;
        if result {
            ShapeBuildEdge.remove_curve3d(edge);
        }
        Ok(result)
    }

    /// `ShapeFix_Edge::FixAddPCurve(edge, face, isSeam, prec)`.
    pub fn fix_add_pcurve_face(
        &mut self,
        edge: &Edge,
        face: &Face,
        is_seam: bool,
        prec: f64,
    ) -> Result<bool> {
        let (Some(surf), loc) = bt::surface(face) else {
            return Ok(false);
        };
        Ok(self.fix_add_pcurve(edge, &surf, &loc, is_seam, prec)?)
    }

    /// `ShapeFix_Edge::FixAddPCurve(edge, surface, location, isSeam, prec)`.
    pub fn fix_add_pcurve(
        &mut self,
        edge: &Edge,
        surface: &HSurface,
        loc: &Location,
        is_seam: bool,
        prec: f64,
    ) -> Result<bool> {
        let trans_surf = if loc.is_identity() {
            surface.clone()
        } else {
            let mut s = (**surface).clone();
            let _ = s.transform(loc.transformation());
            Arc::new(s)
        };
        Ok(self.fix_add_pcurve_sas(edge, surface, loc, is_seam, &HSurfaceAnalysis::from_surface(&trans_surf), prec)?)
    }

    /// `ShapeFix_Edge::FixAddPCurve(edge, face, isSeam, surfana, prec)`.
    pub fn fix_add_pcurve_face_sas(
        &mut self,
        edge: &Edge,
        face: &Face,
        is_seam: bool,
        sas: &HSurfaceAnalysis,
        prec: f64,
    ) -> Result<bool> {
        let (Some(surf), loc) = bt::surface(face) else {
            return Ok(false);
        };
        Ok(self.fix_add_pcurve_sas(edge, &surf, &loc, is_seam, sas, prec)?)
    }

    /// `ShapeFix_Edge::FixAddPCurve(edge, surf, location, isSeam, sas, prec)`.
    pub fn fix_add_pcurve_sas(
        &mut self,
        edge: &Edge,
        surf: &HSurface,
        loc: &Location,
        is_seam: bool,
        sas: &HSurfaceAnalysis,
        prec: f64,
    ) -> Result<bool> {
        let sae = ShapeAnalysisEdge::new();
        self.status = encode_status(Status::Ok);
        if (!is_seam && sae.has_pcurve(edge, surf, loc))
            || (is_seam && sae.is_seam(edge, surf, loc))
        {
            return Ok(false);
        }
        // PCurve on Plane not computed.
        if matches!(surf.as_ref(), Surface::Plane(_)) {
            return Ok(false);
        }

        let preci = if prec > 0.0 {
            prec
        } else {
            bt::tolerance_edge(edge)
        };
        let (Some(c3d), first, last) = curve3d(edge) else {
            self.status |= encode_status(Status::Fail1);
            return Ok(false);
        };

        let b = Builder;
        let (c2d, a1, b1) = if !sae.has_pcurve(edge, surf, loc) {
            let (v1, v2) = top_exp::vertices(edge, false);
            let tol_first = if v1.is_null() {
                -1.0
            } else {
                tol_of(&v1)?
            };
            let tol_last = if v2.is_null() {
                -1.0
            } else {
                tol_of(&v2)?
            };
            self.projector.init_analysis(sas, preci);
            let proj = match self.projector.perform(&c3d, first, last, tol_first, tol_last) {
                Ok(Some(c)) => c,
                // No curve was found: OCCT takes a pcurve that is there away and says that it added one.
                Ok(None) if !is_seam => {
                    if self.projector.status(Status::Done4) {
                        self.status |= encode_status(Status::Done2);
                    }
                    let _ = b.update_edge_pcurve(edge, None, Some(surf), loc, 0.0);
                    self.status |= encode_status(Status::Done1);
                    return Ok(true);
                }
                _ => {
                    self.status |= encode_status(Status::Fail2);
                    self.status |= encode_status(Status::Done1);
                    return Ok(true);
                }
            };
            if self.projector.status(Status::Done4) {
                self.status |= encode_status(Status::Done2);
            }
            (proj, first, last)
        } else {
            let (Some(pc), f, l) = sae.pcurve(edge, surf, loc, false) else {
                self.status |= encode_status(Status::Fail2);
                self.status |= encode_status(Status::Done1);
                return Ok(true);
            };
            (pc, f, l)
        };

        if is_seam {
            let mut c2d2 = Arc::new((*c2d).clone());
            let (uf, ul, vf, vl) = surf.bounds();
            let mut sas = sas.borrow_mut();
            let u_closed = sas.is_u_closed(prec);
            let v_closed = sas.is_v_closed(prec);
            if u_closed && !v_closed {
                let mut inner = (*c2d2).clone();
                let _ = inner.translate(&Vec2d::new(ul - uf, 0.0));
                c2d2 = Arc::new(inner);
            } else if v_closed && !u_closed {
                let mut inner = (*c2d2).clone();
                let _ = inner.translate(&Vec2d::new(0.0, vl - vf));
                c2d2 = Arc::new(inner);
            } else if sas.is_u_closed(-1.0) && sas.is_v_closed(-1.0) {
                match translate_pcurve(sas.surface(), &c2d2, prec) {
                    Ok(c) => c2d2 = c,
                    // A spline that ends where it begins has no direction.
                    Err(_) => {
                        self.status |= encode_status(Status::Fail2) | encode_status(Status::Done1);
                        return Ok(true);
                    }
                }
            }
            let _ = b.update_edge_pcurves(edge, Some(c2d), Some(c2d2), Some(&surf.clone()), loc, 0.0);
            let _ = b.range_on_surface(edge, Some(&surf.clone()), loc, a1, b1);
        } else {
            let _ = b.update_edge_pcurve(edge, Some(c2d), Some(&surf.clone()), loc, 0.0);
        }

        if self.projector.status(Status::Done3) {
            let g3_f = c3d.first_parameter();
            let g3_l = c3d.last_parameter();
            let _ = b.update_edge_curve(edge, Some(c3d), &Location::default(), 0.0);
            let _ = b.range(edge, g3_f, g3_l, true);
        }

        self.status |= encode_status(Status::Done1);
        Ok(true)
    }

    /// `ShapeFix_Edge::FixAddCurve3d`.
    pub fn fix_add_curve3d(&mut self, edge: &Edge) -> bool {
        self.status = encode_status(Status::Ok);
        let sae = ShapeAnalysisEdge::new();
        if bt::degenerated(edge) || sae.has_curve3d(edge) {
            return false;
        }
        if !bt::same_range(edge) {
            temp_same_range(edge, precision::p_confusion());
        }
        if !ShapeBuildEdge.build_curve3d(edge) {
            self.status |= encode_status(Status::Fail1);
            return false;
        }
        self.status |= encode_status(Status::Done1);
        true
    }

    /// `ShapeFix_Edge::FixVertexTolerance(edge, face)`.
    pub fn fix_vertex_tolerance_face(&mut self, edge: &Edge, face: &Face) -> Result<bool> {
        self.status = encode_status(Status::Ok);
        let mut edge_copy = edge.clone();
        if let Some(ctx) = self.context.as_mut() {
            let sh = ctx.apply(edge);
            if sh.is_null() || sh.shape_type() != ShapeEnum::Edge {
                return Ok(false);
            }
            if let Ok(e) = Edge::try_from(sh) {
                edge_copy = e;
            } else {
                return Ok(false);
            }
        }
        let mut sae = ShapeAnalysisEdge::new();
        let (changed, tol1, tol2) = sae.check_vertex_tolerance_face(&edge_copy, face)?;
        if !changed {
            return Ok(false);
        }
        if sae.status(Status::Done1) {
            self.status = encode_status(Status::Done1);
        }
        if sae.status(Status::Done2) {
            self.status = encode_status(Status::Done2);
        }
        let v1 = sae.first_vertex(&edge_copy);
        let v2 = sae.last_vertex(&edge_copy);
        if let Some(ctx) = self.context.as_mut() {
            let _ = ctx.copy_vertex(&v1, tol1);
            let _ = ctx.copy_vertex(&v2, tol2);
        } else {
            let b = Builder;
            let _ = b.update_vertex_tol(&v1, tol1);
            let _ = b.update_vertex_tol(&v2, tol2);
        }
        Ok(true)
    }

    /// `ShapeFix_Edge::FixVertexTolerance(edge)`.
    pub fn fix_vertex_tolerance(&mut self, edge: &Edge) -> Result<bool> {
        self.status = encode_status(Status::Ok);
        let mut edge_copy = edge.clone();
        if let Some(ctx) = self.context.as_mut() {
            let sh = ctx.apply(edge);
            if sh.is_null() || sh.shape_type() != ShapeEnum::Edge {
                return Ok(false);
            }
            if let Ok(e) = Edge::try_from(sh) {
                edge_copy = e;
            } else {
                return Ok(false);
            }
        }
        let mut sae = ShapeAnalysisEdge::new();
        let (changed, tol1, tol2) = sae.check_vertex_tolerance(&edge_copy)?;
        if !changed {
            return Ok(false);
        }
        if sae.status(Status::Done1) {
            self.status = encode_status(Status::Done1);
        }
        if sae.status(Status::Done2) {
            self.status = encode_status(Status::Done2);
        }
        let v1 = sae.first_vertex(&edge_copy);
        let v2 = sae.last_vertex(&edge_copy);
        if let Some(ctx) = self.context.as_mut() {
            let _ = ctx.copy_vertex(&v1, tol1);
            let _ = ctx.copy_vertex(&v2, tol2);
        } else {
            let b = Builder;
            let _ = b.update_vertex_tol(&v1, tol1);
            let _ = b.update_vertex_tol(&v2, tol2);
        }
        Ok(true)
    }

    /// `ShapeFix_Edge::FixReversed2d(edge, face)`.
    pub fn fix_reversed_2d_face(&mut self, edge: &Edge, face: &Face) -> Result<bool> {
        let (Some(surf), loc) = bt::surface(face) else {
            return Ok(false);
        };
        Ok(self.fix_reversed_2d(edge, &surf, &loc)?)
    }

    /// `ShapeFix_Edge::FixReversed2d(edge, surface, location)`.
    pub fn fix_reversed_2d(&mut self, edge: &Edge, surface: &HSurface, loc: &Location) -> Result<bool> {
        self.status = encode_status(Status::Ok);
        let mut ea = ShapeAnalysisEdge::new();
        ea.check_curve3d_with_pcurve(edge, surface, loc)?;
        if ea.status(Status::Fail1) {
            self.status |= encode_status(Status::Fail1);
        }
        if ea.status(Status::Fail2) {
            self.status |= encode_status(Status::Fail2);
        }
        if !ea.status(Status::Done) {
            return Ok(false);
        }
        let (Some(mut c2d), f, l) = ea.pcurve(edge, surface, loc, false) else {
            return Ok(false);
        };
        let newf = c2d.reversed_parameter(l);
        let newl = c2d.reversed_parameter(f);
        let mut rev = (*c2d).clone();
        rev.reverse();
        c2d = Arc::new(rev);
        let b = Builder;
        if let Some(ts) = edge.as_shape().tshape() {
            if let Some(mut te) = ts.edge_data_mut() {
                for cr in &mut te.curves {
                    if cr.is_curve_on_surface()
                        && cr.surface().is_some_and(|s| Arc::ptr_eq(s, surface))
                        && cr.location() == loc
                    {
                        if let CurveRepresentation::CurveOnSurface { g, pcurve, .. } = cr {
                            *pcurve = c2d.clone();
                            g.first = newf;
                            g.last = newl;
                            break;
                        }
                    } else if cr.is_curve_on_closed_surface()
                        && cr.surface().is_some_and(|s| Arc::ptr_eq(s, surface))
                        && cr.location() == loc
                    {
                        if let CurveRepresentation::CurveOnClosedSurface {
                            g,
                            pcurve,
                            pcurve2,
                            ..
                        } = cr
                        {
                            if edge.as_shape().orientation() == Orientation::Reversed {
                                *pcurve2 = c2d.clone();
                            } else {
                                *pcurve = c2d.clone();
                            }
                            g.first = newf;
                            g.last = newl;
                            break;
                        }
                    }
                }
            }
        }
        let (first, last) = bt::range(edge);
        if first != newf || last != newl {
            let _ = b.same_range(edge, false);
            let _ = b.same_parameter(edge, false);
        }
        self.status |= encode_status(Status::Done1);
        Ok(true)
    }

    /// `ShapeFix_Edge::FixSameParameter(edge, tolerance)`.
    pub fn fix_same_parameter(&mut self, edge: &Edge, tolerance: f64) -> Result<bool> {
        Ok(self.fix_same_parameter_face(edge, &Face::default(), tolerance)?)
    }

    /// `ShapeFix_Edge::FixSameParameter(edge, face, tolerance)`.
    pub fn fix_same_parameter_face(
        &mut self,
        edge: &Edge,
        face: &Face,
        tolerance: f64,
    ) -> Result<bool> {
        self.status = encode_status(Status::Ok);
        let b = Builder;
        if bt::degenerated(edge) {
            if !bt::same_range(edge) {
                temp_same_range(edge, precision::p_confusion());
            }
            let _ = b.same_parameter(edge, true);
            return Ok(false);
        }

        let sfst = ShapeFixShapeTolerance;
        let mut sae = ShapeAnalysisEdge::new();
        let v1 = sae.first_vertex(edge);
        let v2 = sae.last_vertex(edge);
        let tol_fv = if v1.is_null() {
            0.0
        } else {
            tol_of(&v1)?
        };
        let tol_lv = if v2.is_null() {
            0.0
        } else {
            tol_of(&v2)?
        };
        let tol = bt::tolerance_edge(edge);

        let was_sp = bt::same_parameter(edge);
        let mut sp = false;
        let mut copy_edge = Edge::default();

        if !bt::same_range(edge) {
            temp_same_range(edge, precision::p_confusion());
        }
        if !was_sp {
            copy_edge = ShapeBuildEdge.copy(edge, false);
            let _ = b.same_parameter(&copy_edge, false);
            let (af, al) = bt::range(edge);
            let _ = b.range(&copy_edge, af, al, true);
            let sp_tol = if tolerance >= precision::confusion() {
                tolerance
            } else {
                tol
            };
            if same_parameter_edge(&copy_edge, sp_tol).is_ok() {
                sp = bt::same_parameter(&copy_edge);
            }
            if !sp {
                self.status |= encode_status(Status::Fail2);
            }
        }

        let _ = b.same_parameter(edge, true);
        let empty_face = Face::default();
        let a_face = if !was_sp { &empty_face } else { face };

        let (_, mut maxdev) = sae.check_same_parameter_face(edge, a_face, 23);
        if sae.status(Status::Fail2) {
            self.status |= encode_status(Status::Fail1);
        }

        if sp {
            let mut brl_tol = bt::tolerance_edge(&copy_edge);
            let (_, brl_dev) = sae.check_same_parameter(&copy_edge, 23);
            self.status |= encode_status(Status::Done3);
            if brl_tol < brl_dev {
                brl_tol = brl_dev;
            }
            if brl_tol < maxdev {
                if sae.status(Status::Fail2) {
                    self.status |= encode_status(Status::Fail1);
                }
                ShapeBuildEdge.copy_pcurves(edge, &copy_edge);
                maxdev = brl_tol;
                sfst.set_tolerance(edge.as_shape(), brl_tol, ShapeEnum::Edge);
                self.status |= encode_status(Status::Done5);
            }
        }

        if !v1.is_null() {
            sfst.set_tolerance(v1.as_shape(), maxdev.max(tol_fv), ShapeEnum::Vertex);
        }
        if !v2.is_null() {
            sfst.set_tolerance(v2.as_shape(), maxdev.max(tol_lv), ShapeEnum::Vertex);
        }
        if maxdev > tol {
            self.status |= encode_status(Status::Done1);
            let _ = b.update_edge_tol(edge, maxdev);
            self.fix_vertex_tolerance(edge)?;
        }
        if !was_sp && !sp {
            self.status |= encode_status(Status::Done2);
        }
        Ok(self.status(Status::Done))
    }
}

/// `TranslatePCurve` helper from `ShapeFix_Edge.cxx`.
fn translate_pcurve(surf: &HSurface, c2d: &HCurve2d, tol: f64) -> Result<HCurve2d> {
    let (uf, ul, vf, vl) = surf.bounds();
    if let Curve2d::Line(l2d) = c2d.as_ref() {
        let loc = l2d.location();
        let dir = l2d.direction();
        let mut res = c2d.clone();
        if dir.x().abs() <= tol && dir.y().abs() >= tol {
            let new_x = if (loc.x() - uf).abs() < (loc.x() - ul).abs() {
                loc.x() + (ul - uf)
            } else {
                loc.x() - (ul - uf)
            };
            res = Arc::new(Curve2d::Line(Line2d::new(occt_gp::Ax2d::new(Pnt2d::new(new_x, loc.y()), *dir))));
        }
        if dir.x().abs() >= tol && dir.y().abs() <= tol {
            let new_y = if (loc.y() - vf).abs() < (loc.y() - vl).abs() { loc.y() + (vl - vf) } else { loc.y() - (vl - vf) };
            res = Arc::new(Curve2d::Line(Line2d::new(occt_gp::Ax2d::new(Pnt2d::new(loc.x(), new_y), *dir))));
        }
        return Ok(res);
    }

    let Curve2d::BSpline(bs) = c2d.as_ref() else {
        return Ok(c2d.clone());
    };
    let mut new_c = bs.clone();
    let fp = bs.start_point();
    let lp = bs.end_point();
    let v = Vec2d::from_points(&fp, &lp);
    let p00 = Pnt2d::new(uf, vf);
    let p01 = Pnt2d::new(uf, vl);
    let p10 = Pnt2d::new(ul, vf);
    let v_uf = Vec2d::from_points(&p00, &p01);
    let v_vf = Vec2d::from_points(&p00, &p10);
    let mut tr = Trsf2d::default();
    if v.is_parallel(&v_uf, tol)? {
        if (fp.x() - uf).abs() < (fp.x() - ul).abs() {
            tr.set_translation(&Vec2d::from_points(&p00, &p10));
        } else {
            tr.set_translation(&Vec2d::from_points(&p10, &p00));
        }
        new_c.transform(&tr)?;
        Ok(Arc::new(Curve2d::BSpline(new_c)))
    } else if v.is_parallel(&v_vf, tol)? {
        if (fp.y() - vf).abs() < (fp.y() - vl).abs() {
            tr.set_translation(&Vec2d::from_points(&p00, &p01));
        } else {
            tr.set_translation(&Vec2d::from_points(&p01, &p00));
        }
        new_c.transform(&tr)?;
        Ok(Arc::new(Curve2d::BSpline(new_c)))
    } else {
        Ok(c2d.clone())
    }
}

/// `TempSameRange` from `ShapeFix_Edge.cxx`.
pub(crate) fn temp_same_range(edge: &Edge, tolerance: f64) {
    let (c3d, _, mut current_first, mut current_last) = bt::curve(edge);
    let mut first_time_in = c3d.is_none();

    if let Some(ts) = edge.as_shape().tshape() {
        if let Some(mut te) = ts.edge_data_mut() {
            for cr in &mut te.curves {
                let (first, last, has_curve, has_closed) = match cr {
                    CurveRepresentation::CurveOnSurface { g, .. } => (g.first, g.last, true, false),
                    CurveRepresentation::CurveOnClosedSurface { g, .. } => {
                        (g.first, g.last, true, true)
                    }
                    _ => continue,
                };
                if first_time_in {
                    current_first = first;
                    current_last = last;
                    first_time_in = false;
                }
                if (first - current_first).abs() > precision::p_confusion()
                    || (last - current_last).abs() > precision::p_confusion()
                {
                    let mut old_first = first;
                    let mut old_last = last;
                    if has_curve {
                        let pc = match cr {
                            CurveRepresentation::CurveOnSurface { pcurve, .. }
                            | CurveRepresentation::CurveOnClosedSurface { pcurve, .. } => {
                                Some(pcurve.clone())
                            }
                            _ => None,
                        };
                        if let Some(mut c2d) = pc {
                            if ShapeAnalysisCurve::is_periodic_2d(&c2d) {
                                if let Ok(tc) =
                                    TrimmedCurve2d::new(c2d.clone(), old_first, old_last, true, true)
                                {
                                    let shift = tc.first_parameter() - old_first;
                                    old_first += shift;
                                    old_last += shift;
                                }
                            }
                            let mut old_f1 = old_first;
                            let mut old_l1 = old_last;
                            if let Curve2d::Bezier(bez) = c2d.as_ref() {
                                let preci = precision::p_confusion();
                                if old_first.abs() > preci || (old_last - 1.0).abs() > preci {
                                    let mut b2: BezierCurve2d = bez.clone();
                                    let _ = b2.segment(old_first, old_last);
                                    c2d = Arc::new(Curve2d::Bezier(b2));
                                }
                                old_f1 = 0.0;
                                old_l1 = 1.0;
                            }
                            if let Ok(Some(new_c)) = same_range_2d(
                                tolerance,
                                &c2d,
                                old_f1,
                                old_l1,
                                current_first,
                                current_last,
                            ) {
                                match cr {
                                    CurveRepresentation::CurveOnSurface { pcurve, .. }
                                    | CurveRepresentation::CurveOnClosedSurface { pcurve, .. } => {
                                        *pcurve = new_c;
                                    }
                                    _ => {}
                                }
                            }
                        }
                    }
                    if has_closed {
                        if let CurveRepresentation::CurveOnClosedSurface { pcurve2, .. } = cr {
                            let mut c2d2 = pcurve2.clone();
                            let mut old_f2 = old_first;
                            let mut old_l2 = old_last;
                            if let Curve2d::Bezier(bez) = c2d2.as_ref() {
                                let preci = precision::p_confusion();
                                if old_first.abs() > preci || (old_last - 1.0).abs() > preci {
                                    let mut b2: BezierCurve2d = bez.clone();
                                    let _ = b2.segment(old_first, old_last);
                                    c2d2 = Arc::new(Curve2d::Bezier(b2));
                                }
                                old_f2 = 0.0;
                                old_l2 = 1.0;
                            }
                            if let Ok(Some(new_c2)) = same_range_2d(
                                tolerance,
                                &c2d2,
                                old_f2,
                                old_l2,
                                current_first,
                                current_last,
                            ) {
                                *pcurve2 = new_c2;
                            }
                        }
                    }
                }
            }
        }
    }

    let b = Builder;
    let _ = b.range(edge, current_first, current_last, false);
    let _ = b.same_range(edge, true);
}

/// Puts `new` wherever the edge holds the pcurve `old`. The C++ changes the curve itself, which all holders of the
/// handle see.
pub fn replace_shared_pcurve(e: &Edge, old: &HCurve2d, new: &HCurve2d) {
    use occt_topo::brep::CurveRepresentation as Cr;
    let Some(mut te) = e.tshape().and_then(|t| t.edge_data_mut()) else { return };
    for cr in &mut te.curves {
        let handles = match cr {
            Cr::CurveOnSurface { pcurve, .. } => [Some(pcurve), None],
            Cr::CurveOnClosedSurface { pcurve, pcurve2, .. } => [Some(pcurve), Some(pcurve2)],
            _ => continue,
        };
        for h in handles.into_iter().flatten() {
            if std::sync::Arc::ptr_eq(h, old) {
                *h = new.clone();
            }
        }
    }
}
