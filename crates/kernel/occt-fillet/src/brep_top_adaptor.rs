// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `BRepTopAdaptor_TopolTool` and `BRepTopAdaptor_HVertex` of `TKTopAlgo`, with the base class `Adaptor3d_TopolTool`: the
//! edges and vertices that bound a surface, and the state of points in it.
//!
//! Declared for `ChFi3d` and `BRepBlend`; package `blend` ports it.
//!
//! One type stands for both classes: [`TopolTool::new`] is `BRepTopAdaptor_TopolTool`, which goes over the edges of a
//! face, [`TopolTool::of_bounds`] is `Adaptor3d_TopolTool`, which goes over the bounds of any surface. The C++ passes a
//! handle and changes the object behind it, so a function that takes one takes `&mut TopolTool`. A tool keeps a copy of
//! its surface: after a change of the surface, `initialize` it again.

// For the functions that are not ported yet.
#![allow(dead_code, unused_variables)]

use std::sync::Arc;

use occt_brepadaptor::{Curve2dAdaptor, SurfaceAdaptor};
use occt_gp::{Pnt, Pnt2d};
use occt_topo::{Edge, Orientation, State, Vertex};

use crate::error::{Error, Result};

/// `occ::handle<Adaptor2d_Curve2d>` where the C++ compares handles: `Arc::ptr_eq` is `==`.
pub type HArc = Arc<Curve2dAdaptor>;

/// `BRepTopAdaptor_HVertex`: a vertex at the end of a curve on a face.
#[derive(Clone, Debug)]
pub struct HVertex {
    vertex: Vertex,
    curve: HArc,
}

impl HVertex {
    /// `new BRepTopAdaptor_HVertex(Vtx, Curve)`.
    #[allow(clippy::new_ret_no_self)]
    pub fn new(vertex: Vertex, curve: HArc) -> Arc<Self> {
        Arc::new(Self { vertex, curve })
    }

    /// `Vertex()`.
    pub fn vertex(&self) -> &Vertex {
        &self.vertex
    }

    /// `BRepTopAdaptor_HVertex::Value()`: the place of the vertex on the surface.
    pub fn value(&self) -> Result<Pnt2d> {
        Err(Error::NotImplemented("BRepTopAdaptor_HVertex::Value"))
    }

    /// `BRepTopAdaptor_HVertex::Parameter(C)`.
    pub fn parameter(&self, c: &HArc) -> Result<f64> {
        Err(Error::NotImplemented("BRepTopAdaptor_HVertex::Parameter"))
    }

    /// `BRepTopAdaptor_HVertex::Resolution(C)`.
    pub fn resolution(&self, c: &HArc) -> Result<f64> {
        Err(Error::NotImplemented("BRepTopAdaptor_HVertex::Resolution"))
    }

    /// `BRepTopAdaptor_HVertex::Orientation()`.
    pub fn orientation(&self) -> Result<Orientation> {
        Err(Error::NotImplemented("BRepTopAdaptor_HVertex::Orientation"))
    }

    /// `BRepTopAdaptor_HVertex::IsSame(Other)`.
    pub fn is_same(&self, other: &HVertex) -> bool {
        self.vertex.is_same(&other.vertex)
    }
}

/// `BRepTopAdaptor_TopolTool` and `Adaptor3d_TopolTool`.
#[derive(Clone, Debug, Default)]
pub struct TopolTool {
    surface: Option<SurfaceAdaptor>,
    of_bounds: bool,
}

impl TopolTool {
    /// `new BRepTopAdaptor_TopolTool(Surface)`: the surface has to be that of a face.
    pub fn new(s: &SurfaceAdaptor) -> Result<Self> {
        let mut t = Self::default();
        t.initialize(s)?;
        Ok(t)
    }

    /// `new Adaptor3d_TopolTool(Surface)`.
    pub fn of_bounds(s: &SurfaceAdaptor) -> Result<Self> {
        let mut t = Self { surface: None, of_bounds: true };
        t.initialize(s)?;
        Ok(t)
    }

    /// `Initialize(S)`.
    pub fn initialize(&mut self, s: &SurfaceAdaptor) -> Result<()> {
        Err(Error::NotImplemented("BRepTopAdaptor_TopolTool::Initialize"))
    }

    /// `Initialize(Curve)`: the vertices are those of this curve.
    pub fn initialize_arc(&mut self, curve: &HArc) -> Result<()> {
        Err(Error::NotImplemented("BRepTopAdaptor_TopolTool::Initialize"))
    }

    /// `Init()`: goes to the first arc.
    pub fn init(&mut self) -> Result<()> {
        Err(Error::NotImplemented("BRepTopAdaptor_TopolTool::Init"))
    }

    /// `More()`.
    pub fn more(&self) -> Result<bool> {
        Err(Error::NotImplemented("BRepTopAdaptor_TopolTool::More"))
    }

    /// `Value()`: the arc.
    pub fn value(&self) -> Result<HArc> {
        Err(Error::NotImplemented("BRepTopAdaptor_TopolTool::Value"))
    }

    /// `Next()`.
    pub fn next(&mut self) -> Result<()> {
        Err(Error::NotImplemented("BRepTopAdaptor_TopolTool::Next"))
    }

    /// `Edge()`: the edge of the arc, `None` for `Adaptor3d_TopolTool`.
    pub fn edge(&self) -> Result<Option<Edge>> {
        Err(Error::NotImplemented("BRepTopAdaptor_TopolTool::Edge"))
    }

    /// `InitVertexIterator()`.
    pub fn init_vertex_iterator(&mut self) -> Result<()> {
        Err(Error::NotImplemented("BRepTopAdaptor_TopolTool::InitVertexIterator"))
    }

    /// `MoreVertex()`.
    pub fn more_vertex(&self) -> Result<bool> {
        Err(Error::NotImplemented("BRepTopAdaptor_TopolTool::MoreVertex"))
    }

    /// `Vertex()`.
    pub fn vertex(&self) -> Result<Arc<HVertex>> {
        Err(Error::NotImplemented("BRepTopAdaptor_TopolTool::Vertex"))
    }

    /// `NextVertex()`.
    pub fn next_vertex(&mut self) -> Result<()> {
        Err(Error::NotImplemented("BRepTopAdaptor_TopolTool::NextVertex"))
    }

    /// `Classify(P2d, Tol, RecadreOnPeriodic = true)`.
    pub fn classify(&mut self, p2d: &Pnt2d, tol: f64, recadre_on_periodic: bool) -> Result<State> {
        Err(Error::NotImplemented("BRepTopAdaptor_TopolTool::Classify"))
    }

    /// `IsThePointOn(P2d, Tol, RecadreOnPeriodic = true)`.
    pub fn is_the_point_on(&mut self, p2d: &Pnt2d, tol: f64, recadre_on_periodic: bool) -> Result<bool> {
        Err(Error::NotImplemented("BRepTopAdaptor_TopolTool::IsThePointOn"))
    }

    /// `Orientation(C)` of an arc.
    pub fn orientation(&self, c: &HArc) -> Result<Orientation> {
        Err(Error::NotImplemented("BRepTopAdaptor_TopolTool::Orientation"))
    }

    /// `Orientation(V)` of a vertex.
    pub fn orientation_of_vertex(&self, v: &HVertex) -> Result<Orientation> {
        Err(Error::NotImplemented("BRepTopAdaptor_TopolTool::Orientation"))
    }

    /// `Identical(V1, V2)`.
    pub fn identical(&self, v1: &HVertex, v2: &HVertex) -> Result<bool> {
        Err(Error::NotImplemented("Adaptor3d_TopolTool::Identical"))
    }

    /// `Has3d()`.
    pub fn has_3d(&self) -> Result<bool> {
        Err(Error::NotImplemented("BRepTopAdaptor_TopolTool::Has3d"))
    }

    /// `Tol3d(C)` of an arc.
    pub fn tol_3d(&self, c: &HArc) -> Result<f64> {
        Err(Error::NotImplemented("BRepTopAdaptor_TopolTool::Tol3d"))
    }

    /// `Tol3d(V)` of a vertex.
    pub fn tol_3d_of_vertex(&self, v: &HVertex) -> Result<f64> {
        Err(Error::NotImplemented("BRepTopAdaptor_TopolTool::Tol3d"))
    }

    /// `Pnt(V)`.
    pub fn pnt(&self, v: &HVertex) -> Result<Pnt> {
        Err(Error::NotImplemented("BRepTopAdaptor_TopolTool::Pnt"))
    }

    /// `NbSamplesU()`.
    pub fn nb_samples_u(&mut self) -> Result<i32> {
        Err(Error::NotImplemented("BRepTopAdaptor_TopolTool::NbSamplesU"))
    }

    /// `NbSamplesV()`.
    pub fn nb_samples_v(&mut self) -> Result<i32> {
        Err(Error::NotImplemented("BRepTopAdaptor_TopolTool::NbSamplesV"))
    }

    /// `NbSamples()`.
    pub fn nb_samples(&mut self) -> Result<i32> {
        Err(Error::NotImplemented("BRepTopAdaptor_TopolTool::NbSamples"))
    }

    /// `SamplePoint(Index, P2d, P3d)`.
    pub fn sample_point(&mut self, index: i32) -> Result<(Pnt2d, Pnt)> {
        Err(Error::NotImplemented("BRepTopAdaptor_TopolTool::SamplePoint"))
    }

    /// `DomainIsInfinite()`.
    pub fn domain_is_infinite(&self) -> Result<bool> {
        Err(Error::NotImplemented("BRepTopAdaptor_TopolTool::DomainIsInfinite"))
    }
}
