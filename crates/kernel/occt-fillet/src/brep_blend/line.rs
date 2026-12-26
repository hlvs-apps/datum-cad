// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! Port of `BRepBlend_PointOnRst`, `BRepBlend_Extremity` and `BRepBlend_Line`.

use std::collections::VecDeque;

use occt_blend::blend::BlendPoint;
use occt_blend::error::{Error, Result};
use occt_gp::{Pnt, Vec3};
use occt_intss::intsurf::transition::{Transition, TypeTrans};

use super::{HArc, HVertex};

/// Port of `BRepBlend_PointOnRst`: where a blend line meets a restriction.
#[derive(Clone, Debug)]
pub struct PointOnRst {
    arc: HArc,
    traline: Transition,
    traarc: Transition,
    prm: f64,
}

impl PointOnRst {
    /// `BRepBlend_PointOnRst(A, Param, TLine, TArc)`.
    pub fn new(arc: HArc, param: f64, t_line: Transition, t_arc: Transition) -> Self {
        Self {
            arc,
            traline: t_line,
            traarc: t_arc,
            prm: param,
        }
    }

    pub fn arc(&self) -> &HArc {
        &self.arc
    }

    pub fn transition_on_line(&self) -> &Transition {
        &self.traline
    }

    pub fn transition_on_arc(&self) -> &Transition {
        &self.traarc
    }

    pub fn parameter_on_arc(&self) -> f64 {
        self.prm
    }
}

/// Port of `BRepBlend_Extremity`: an end of the blend line on one surface or curve.
#[derive(Clone, Debug, Default)]
pub struct Extremity {
    vtx: Option<HVertex>,
    seqpt: Vec<PointOnRst>,
    pt: Pnt,
    tang: Vec3,
    param: f64,
    u: f64,
    v: f64,
    tol: f64,
    isvtx: bool,
    hastang: bool,
}

impl Extremity {
    /// `BRepBlend_Extremity(P, U, V, Param, Tol)`.
    pub fn on_surface(p: Pnt, u: f64, v: f64, param: f64, tol: f64) -> Self {
        Self {
            pt: p,
            param,
            u,
            v,
            tol,
            ..Self::default()
        }
    }

    /// `BRepBlend_Extremity(P, U, V, Param, Tol, Vtx)`.
    pub fn on_vertex(p: Pnt, u: f64, v: f64, param: f64, tol: f64, vtx: HVertex) -> Self {
        Self {
            vtx: Some(vtx),
            pt: p,
            param,
            u,
            v,
            tol,
            isvtx: true,
            ..Self::default()
        }
    }

    /// `BRepBlend_Extremity(P, W, Param, Tol)`: on a curve, at its parameter `w`.
    pub fn on_curve(p: Pnt, w: f64, param: f64, tol: f64) -> Self {
        Self {
            pt: p,
            param,
            u: w,
            tol,
            ..Self::default()
        }
    }

    /// `SetValue(P, U, V, Param, Tol)`.
    pub fn set_value(&mut self, p: Pnt, u: f64, v: f64, param: f64, tol: f64) {
        self.v = v;
        self.set_value_on_curve(p, u, param, tol);
    }

    /// `SetValue(P, U, V, Param, Tol, Vtx)`.
    pub fn set_value_on_vertex(&mut self, p: Pnt, u: f64, v: f64, param: f64, tol: f64, vtx: HVertex) {
        self.set_value(p, u, v, param, tol);
        self.set_vertex(vtx);
    }

    /// `SetValue(P, W, Param, Tol)`. The second parameter on the surface stays as it was.
    pub fn set_value_on_curve(&mut self, p: Pnt, w: f64, param: f64, tol: f64) {
        self.pt = p;
        self.u = w;
        self.param = param;
        self.tol = tol;
        self.isvtx = false;
        self.seqpt.clear();
    }

    pub fn value(&self) -> Pnt {
        self.pt
    }

    pub fn set_tangent(&mut self, tangent: Vec3) {
        self.hastang = true;
        self.tang = tangent;
    }

    pub fn has_tangent(&self) -> bool {
        self.hastang
    }

    pub fn tangent(&self) -> Result<Vec3> {
        if !self.hastang {
            return Err(Error::DomainError("BRepBlend_Extremity::Tangent"));
        }
        Ok(self.tang)
    }

    pub fn tolerance(&self) -> f64 {
        self.tol
    }

    pub fn set_vertex(&mut self, v: HVertex) {
        self.isvtx = true;
        self.vtx = Some(v);
    }

    pub fn add_arc(&mut self, arc: HArc, param: f64, t_line: Transition, t_arc: Transition) {
        self.seqpt.push(PointOnRst::new(arc, param, t_line, t_arc));
    }

    /// `Parameters(U, V)`.
    pub fn parameters(&self) -> (f64, f64) {
        (self.u, self.v)
    }

    pub fn is_vertex(&self) -> bool {
        self.isvtx
    }

    pub fn vertex(&self) -> Result<&HVertex> {
        match &self.vtx {
            Some(v) if self.isvtx => Ok(v),
            _ => Err(Error::DomainError("BRepBlend_Extremity::Vertex")),
        }
    }

    pub fn nb_point_on_rst(&self) -> usize {
        self.seqpt.len()
    }

    /// `PointOnRst(Index)`, from 1.
    pub fn point_on_rst(&self, index: usize) -> Result<&PointOnRst> {
        index
            .checked_sub(1)
            .and_then(|i| self.seqpt.get(i))
            .ok_or(Error::OutOfRange("BRepBlend_Extremity::PointOnRst"))
    }

    /// `Parameter()`: the parameter on the curve.
    pub fn parameter(&self) -> f64 {
        self.u
    }

    pub fn parameter_on_guide(&self) -> f64 {
        self.param
    }
}

/// Port of `BRepBlend_Line`: the sections found by a walker, in the order of the guide's parameter.
#[derive(Clone, Debug)]
pub struct Line {
    seqpt: VecDeque<BlendPoint>,
    tras1: TypeTrans,
    tras2: TypeTrans,
    stp1: Extremity,
    stp2: Extremity,
    endp1: Extremity,
    endp2: Extremity,
    hass1: bool,
    hass2: bool,
}

impl Default for Line {
    fn default() -> Self {
        Self {
            seqpt: VecDeque::new(),
            tras1: TypeTrans::Undecided,
            tras2: TypeTrans::Undecided,
            stp1: Extremity::default(),
            stp2: Extremity::default(),
            endp1: Extremity::default(),
            endp2: Extremity::default(),
            hass1: false,
            hass2: false,
        }
    }
}

impl Line {
    pub fn new() -> Self {
        Self::default()
    }

    /// `Clear`: the ends stay.
    pub fn clear(&mut self) {
        self.seqpt.clear();
        self.hass1 = false;
        self.hass2 = false;
        self.tras1 = TypeTrans::Undecided;
        self.tras2 = TypeTrans::Undecided;
    }

    pub fn append(&mut self, p: BlendPoint) {
        self.seqpt.push_back(p);
    }

    pub fn prepend(&mut self, p: BlendPoint) {
        self.seqpt.push_front(p);
    }

    /// `InsertBefore(Index, P)`, from 1.
    pub fn insert_before(&mut self, index: usize, p: BlendPoint) -> Result<()> {
        if index == 0 || index > self.seqpt.len() {
            return Err(Error::OutOfRange("BRepBlend_Line::InsertBefore"));
        }
        self.seqpt.insert(index - 1, p);
        Ok(())
    }

    /// `Remove(FromIndex, ToIndex)`, from 1, both ends included.
    pub fn remove(&mut self, from_index: usize, to_index: usize) -> Result<()> {
        if from_index == 0 || to_index < from_index || to_index > self.seqpt.len() {
            return Err(Error::OutOfRange("BRepBlend_Line::Remove"));
        }
        self.seqpt.drain(from_index - 1..to_index);
        Ok(())
    }

    /// `Set(TranS1, TranS2)`.
    pub fn set_transitions(&mut self, tran_s1: TypeTrans, tran_s2: TypeTrans) {
        self.hass1 = true;
        self.hass2 = true;
        self.tras1 = tran_s1;
        self.tras2 = tran_s2;
    }

    /// `Set(Trans)`: the line on one surface only.
    pub fn set_transition(&mut self, trans: TypeTrans) {
        self.hass1 = true;
        self.hass2 = false;
        self.tras1 = trans;
    }

    pub fn set_start_points(&mut self, start1: Extremity, start2: Extremity) {
        self.stp1 = start1;
        self.stp2 = start2;
    }

    pub fn set_end_points(&mut self, end1: Extremity, end2: Extremity) {
        self.endp1 = end1;
        self.endp2 = end2;
    }

    pub fn nb_points(&self) -> usize {
        self.seqpt.len()
    }

    /// `Point(Index)`, from 1.
    pub fn point(&self, index: usize) -> Result<&BlendPoint> {
        index
            .checked_sub(1)
            .and_then(|i| self.seqpt.get(i))
            .ok_or(Error::OutOfRange("BRepBlend_Line::Point"))
    }

    /// All sections in order.
    pub fn points(&self) -> impl ExactSizeIterator<Item = &BlendPoint> {
        self.seqpt.iter()
    }

    pub fn transition_on_s1(&self) -> Result<TypeTrans> {
        if !self.hass1 {
            return Err(Error::DomainError("BRepBlend_Line::TransitionOnS1"));
        }
        Ok(self.tras1)
    }

    pub fn transition_on_s2(&self) -> Result<TypeTrans> {
        if !self.hass2 {
            return Err(Error::DomainError("BRepBlend_Line::TransitionOnS2"));
        }
        Ok(self.tras2)
    }

    pub fn start_point_on_first(&self) -> &Extremity {
        &self.stp1
    }

    pub fn start_point_on_second(&self) -> &Extremity {
        &self.stp2
    }

    pub fn end_point_on_first(&self) -> &Extremity {
        &self.endp1
    }

    pub fn end_point_on_second(&self) -> &Extremity {
        &self.endp2
    }

    /// `TransitionOnS`: of a line on one surface only.
    pub fn transition_on_s(&self) -> Result<TypeTrans> {
        if !self.hass1 {
            return Err(Error::DomainError("BRepBlend_Line::TransitionOnS"));
        }
        Ok(self.tras1)
    }
}
