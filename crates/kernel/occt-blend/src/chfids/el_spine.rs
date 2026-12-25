// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1995-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `ChFiDS_ElSpine.{hxx,cxx}`.

use std::sync::Arc;

use occt_brepadaptor::curve::{HSpineCurve, SpineCurve};
use occt_brepadaptor::CurveAdaptor;
use occt_extrema::CurveTool;
use occt_geom::{
    BSplineCurve, BezierCurve, Curve, CurveD1, CurveD2, CurveD3, CurveType, GeomAdaptorCurve, HCurve,
    Shape as GeomAbsShape,
};
use occt_gp::{Ax1, Circ, Elips, Hypr, Lin, Parab, Pnt, Vec3};

use super::HSurfData;
use crate::error::{Error, Result};

/// A smooth piece of the guideline, along which a surface is built: a curve with a range of its own.
///
/// In the C++ it is an `Adaptor3d_Curve`, and the blend functions take it as their guide: `adaptor()` is that curve. It
/// follows every change of the spine, also for a function that has it already.
#[derive(Clone)]
pub struct ChFiDSElSpine {
    /// The curve, the range and the period as `adaptor()` gives them.
    guide: HSpineCurve,
    curve: GeomAdaptorCurve,
    ptfirst: Pnt,
    ptlast: Pnt,
    tgfirst: Vec3,
    tglast: Vec3,
    vertices_with_tangents: Vec<Ax1>,
    previous: Option<HSurfData>,
    next: Option<HSurfData>,
    pfirst: f64,
    plast: f64,
    period: f64,
    periodic: bool,
    pfirstsav: f64,
    plastsav: f64,
}

impl Default for ChFiDSElSpine {
    fn default() -> Self {
        let curve = SpineCurve { curve: GeomAdaptorCurve::default(), first: 0.0, last: 0.0, period: None };
        Self {
            guide: HSpineCurve::new(curve),
            curve: GeomAdaptorCurve::default(),
            ptfirst: Pnt::default(),
            ptlast: Pnt::default(),
            tgfirst: Vec3::default(),
            tglast: Vec3::default(),
            vertices_with_tangents: Vec::new(),
            previous: None,
            next: None,
            pfirst: 0.0,
            plast: 0.0,
            period: 0.0,
            periodic: false,
            pfirstsav: occt_gp::precision::infinite(),
            plastsav: occt_gp::precision::infinite(),
        }
    }
}

impl ChFiDSElSpine {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn first_parameter(&self) -> f64 {
        self.pfirst
    }

    pub fn last_parameter(&self) -> f64 {
        self.plast
    }

    pub fn set_first_parameter(&mut self, p: f64) {
        self.pfirst = p;
        self.move_guide();
    }

    pub fn set_last_parameter(&mut self, p: f64) {
        self.plast = p;
        self.move_guide();
    }

    pub fn get_saved_first_parameter(&self) -> f64 {
        self.pfirstsav
    }

    pub fn get_saved_last_parameter(&self) -> f64 {
        self.plastsav
    }

    pub fn save_first_parameter(&mut self) {
        self.pfirstsav = self.pfirst;
    }

    pub fn save_last_parameter(&mut self) {
        self.plastsav = self.plast;
    }

    pub fn is_periodic(&self) -> bool {
        self.periodic
    }

    pub fn set_periodic(&mut self, i: bool) {
        self.periodic = i;
        self.period = self.plast - self.pfirst;
        self.move_guide();
    }

    pub fn period(&self) -> Result<f64> {
        if !self.periodic {
            return Err(Error::DomainError("ElSpine is not periodic"));
        }
        Ok(self.period)
    }

    pub fn set_origin(&mut self, o: f64) -> Result<()> {
        if !self.periodic {
            return Err(Error::DomainError("Elspine non periodique"));
        }
        if let Some(Curve::BSpline(bs)) = self.curve.curve().map(|c| &**c) {
            let mut bs = bs.clone();
            bs.set_origin_param(o, occt_gp::precision::p_confusion())?;
            self.curve = GeomAdaptorCurve::new(&Arc::new(Curve::BSpline(bs)))?;
            self.move_guide();
        }
        Ok(())
    }

    pub fn set_first_point_and_tgt(&mut self, p: Pnt, t: Vec3) {
        self.ptfirst = p;
        self.tgfirst = t;
    }

    pub fn set_last_point_and_tgt(&mut self, p: Pnt, t: Vec3) {
        self.ptlast = p;
        self.tglast = t;
    }

    pub fn first_point_and_tgt(&self) -> (Pnt, Vec3) {
        (self.ptfirst, self.tgfirst)
    }

    pub fn last_point_and_tgt(&self) -> (Pnt, Vec3) {
        (self.ptlast, self.tglast)
    }

    pub fn add_vertex_with_tangent(&mut self, ax1: Ax1) {
        self.vertices_with_tangents.push(ax1);
    }

    pub fn nb_vertices(&self) -> i32 {
        self.vertices_with_tangents.len() as i32
    }

    /// `VertexWithTangent(Index)`, from 1.
    pub fn vertex_with_tangent(&self, index: i32) -> Result<&Ax1> {
        let i = usize::try_from(index).ok().and_then(|i| i.checked_sub(1));
        i.and_then(|i| self.vertices_with_tangents.get(i)).ok_or(Error::OutOfRange("ChFiDS_ElSpine::VertexWithTangent"))
    }

    pub fn set_curve(&mut self, c: &HCurve) -> Result<()> {
        self.curve = GeomAdaptorCurve::new(c)?;
        self.move_guide();
        Ok(())
    }

    /// The object as the `Adaptor3d_Curve` that the blend functions take for a guide, with the bounds and the period of
    /// the spine.
    pub fn adaptor(&self) -> CurveAdaptor {
        self.guide.clone().into()
    }

    fn move_guide(&self) {
        let period = self.periodic.then_some(self.period);
        self.guide.set(SpineCurve { curve: self.curve.clone(), first: self.pfirst, last: self.plast, period });
    }

    pub fn line(&self) -> Result<Lin> {
        Ok(self.curve.line()?)
    }

    pub fn circle(&self) -> Result<Circ> {
        Ok(self.curve.circle()?)
    }

    pub fn curve(&self) -> &GeomAdaptorCurve {
        &self.curve
    }

    pub fn previous(&self) -> Option<&HSurfData> {
        self.previous.as_ref()
    }

    /// `ChangePrevious() = S`.
    pub fn set_previous(&mut self, s: Option<HSurfData>) {
        self.previous = s;
    }

    pub fn next(&self) -> Option<&HSurfData> {
        self.next.as_ref()
    }

    /// `ChangeNext() = S`.
    pub fn set_next(&mut self, s: Option<HSurfData>) {
        self.next = s;
    }

    pub fn continuity(&self) -> Result<GeomAbsShape> {
        Ok(self.curve.continuity()?)
    }

    pub fn nb_intervals(&self, s: GeomAbsShape) -> Result<i32> {
        Ok(self.curve.nb_intervals(s)?)
    }

    pub fn intervals(&self, s: GeomAbsShape) -> Result<Vec<f64>> {
        Ok(self.curve.intervals(s)?)
    }

    pub fn resolution(&self, r3d: f64) -> f64 {
        self.curve.resolution(r3d)
    }

    pub fn value(&self, abs_c: f64) -> Result<Pnt> {
        Ok(self.curve.value(abs_c)?)
    }

    pub fn d0(&self, abs_c: f64) -> Result<Pnt> {
        Ok(self.curve.d0(abs_c)?)
    }

    pub fn d1(&self, abs_c: f64) -> Result<CurveD1> {
        Ok(self.curve.d1(abs_c)?)
    }

    pub fn d2(&self, abs_c: f64) -> Result<CurveD2> {
        Ok(self.curve.d2(abs_c)?)
    }

    pub fn d3(&self, abs_c: f64) -> Result<CurveD3> {
        Ok(self.curve.d3(abs_c)?)
    }

    pub fn dn(&self, abs_c: f64, order: i32) -> Result<Vec3> {
        Ok(self.curve.dn(abs_c, order)?)
    }

    /// `Trim`: the curve alone, without the ends of the spine.
    pub fn trim(&self, first: f64, last: f64, tol: f64) -> Result<GeomAdaptorCurve> {
        Ok(self.curve.trim(first, last, tol)?)
    }

    pub fn get_type(&self) -> CurveType {
        self.curve.get_type()
    }
}

/// `Adaptor3d_Curve` as the extrema see it: the curve with the bounds and the period of the spine.
impl CurveTool for ChFiDSElSpine {
    fn first_parameter(&self) -> f64 {
        self.pfirst
    }
    fn last_parameter(&self) -> f64 {
        self.plast
    }
    fn get_type(&self) -> CurveType {
        self.curve.get_type()
    }
    fn nb_intervals(&self, s: GeomAbsShape) -> occt_extrema::Result<i32> {
        CurveTool::nb_intervals(&self.curve, s)
    }
    fn intervals(&self, s: GeomAbsShape) -> occt_extrema::Result<Vec<f64>> {
        CurveTool::intervals(&self.curve, s)
    }
    fn is_periodic(&self) -> occt_extrema::Result<bool> {
        Ok(self.periodic)
    }
    fn period(&self) -> occt_extrema::Result<f64> {
        if !self.periodic {
            return Err(occt_extrema::Error::NoSuchObject("ElSpine non periodique"));
        }
        Ok(self.period)
    }
    fn resolution(&self, r3d: f64) -> f64 {
        self.curve.resolution(r3d)
    }
    fn value(&self, u: f64) -> occt_extrema::Result<Pnt> {
        CurveTool::value(&self.curve, u)
    }
    fn d1(&self, u: f64) -> occt_extrema::Result<(Pnt, Vec3)> {
        CurveTool::d1(&self.curve, u)
    }
    fn d2(&self, u: f64) -> occt_extrema::Result<(Pnt, Vec3, Vec3)> {
        CurveTool::d2(&self.curve, u)
    }
    fn dn(&self, u: f64, n: i32) -> occt_extrema::Result<Vec3> {
        CurveTool::dn(&self.curve, u, n)
    }
    fn line(&self) -> occt_extrema::Result<Lin> {
        CurveTool::line(&self.curve)
    }
    fn circle(&self) -> occt_extrema::Result<Circ> {
        CurveTool::circle(&self.curve)
    }
    fn ellipse(&self) -> occt_extrema::Result<Elips> {
        CurveTool::ellipse(&self.curve)
    }
    fn hyperbola(&self) -> occt_extrema::Result<Hypr> {
        CurveTool::hyperbola(&self.curve)
    }
    fn parabola(&self) -> occt_extrema::Result<Parab> {
        CurveTool::parabola(&self.curve)
    }
    fn bezier(&self) -> occt_extrema::Result<&BezierCurve> {
        CurveTool::bezier(&self.curve)
    }
    fn bspline(&self) -> occt_extrema::Result<&BSplineCurve> {
        CurveTool::bspline(&self.curve)
    }
}
