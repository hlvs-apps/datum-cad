// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_Interference.{hxx,cxx}` and the class hierarchy below it.
//!
//! The classes of the C++ hierarchy are one struct with an enum: [`Interference`] holds what the base class holds, and
//! [`InterferenceClass`] what the class of the object adds. `occ::down_cast` and `DynamicType` are the functions
//! `as_...` and `class()`. The constructors of the classes stay in one file per C++ class.

use super::curve_point_interference::CurvePointInterference;
use super::edge_vertex_interference::EdgeVertexInterference;
use super::shape_shape_interference::ShapeShapeInterference;
use super::surface_curve_interference::SurfaceCurveInterference;
use super::{Kind, Transition};
use crate::handle::Handle;

/// `occ::handle<TopOpeBRepDS_Interference>`.
pub type HInterference = Handle<Interference>;

/// `NCollection_List<occ::handle<TopOpeBRepDS_Interference>>`.
pub type ListOfInterference = Vec<HInterference>;

/// The class of an interference, with the members it adds to the base class.
#[derive(Clone, Debug)]
pub enum InterferenceClass {
    /// `TopOpeBRepDS_Interference` itself.
    Interference,
    /// `TopOpeBRepDS_CurvePointInterference`.
    CurvePoint(CurvePointInterference),
    /// `TopOpeBRepDS_SurfaceCurveInterference`.
    SurfaceCurve(SurfaceCurveInterference),
    /// `TopOpeBRepDS_SolidSurfaceInterference`.
    SolidSurface,
    /// `TopOpeBRepDS_ShapeShapeInterference`.
    ShapeShape(ShapeShapeInterference),
    /// `TopOpeBRepDS_EdgeVertexInterference`, a `ShapeShapeInterference`.
    EdgeVertex(EdgeVertexInterference),
    /// `TopOpeBRepDS_FaceEdgeInterference`, a `ShapeShapeInterference`.
    FaceEdge(ShapeShapeInterference),
}

/// A transition on a support (`SupportType`, `Support`) at a geometry (`GeometryType`, `Geometry`).
#[derive(Clone, Debug)]
pub struct Interference {
    transition: Transition,
    support: i32,
    geometry: i32,
    support_type: Kind,
    geometry_type: Kind,
    class: InterferenceClass,
}

impl Default for Interference {
    /// `TopOpeBRepDS_Interference()`.
    fn default() -> Self {
        Self {
            transition: Transition::new(),
            support: 0,
            geometry: 0,
            support_type: Kind::Unknown,
            geometry_type: Kind::Unknown,
            class: InterferenceClass::Interference,
        }
    }
}

impl Interference {
    /// `TopOpeBRepDS_Interference(Transition, SupportType, Support, GeometryType, Geometry)`.
    pub fn new(t: Transition, st: Kind, s: i32, gt: Kind, g: i32) -> Self {
        Self::with_class(t, st, s, gt, g, InterferenceClass::Interference)
    }

    /// The base class part of the constructors of the classes below.
    pub(crate) fn with_class(t: Transition, st: Kind, s: i32, gt: Kind, g: i32, class: InterferenceClass) -> Self {
        Self { transition: t, support: s, geometry: g, support_type: st, geometry_type: gt, class }
    }

    /// `TopOpeBRepDS_Interference(const occ::handle<TopOpeBRepDS_Interference>&)`: only the base class is copied.
    pub fn from_interference(i: &Interference) -> Self {
        Self::with_class(
            i.transition,
            i.support_type,
            i.support,
            i.geometry_type,
            i.geometry,
            InterferenceClass::Interference,
        )
    }

    /// `DynamicType()`.
    pub fn class(&self) -> &InterferenceClass {
        &self.class
    }

    pub(crate) fn set_class(&mut self, class: InterferenceClass) {
        self.class = class;
    }

    pub fn transition(&self) -> &Transition {
        &self.transition
    }

    pub fn change_transition(&mut self) -> &mut Transition {
        &mut self.transition
    }

    /// `Transition(T)`.
    pub fn set_transition(&mut self, t: Transition) {
        self.transition = t;
    }

    /// `GKGSKS(GK, G, SK, S)`: geometry kind and index, support kind and index.
    pub fn gkgsks(&self) -> (Kind, i32, Kind, i32) {
        (self.geometry_type, self.geometry, self.support_type, self.support)
    }

    /// Are these the kinds, and is this the index of the support?
    pub fn gkgsks_is(&self, gk: Kind, sk: Kind, s: i32) -> bool {
        self.geometry_type == gk && self.support_type == sk && self.support == s
    }

    pub fn support_type(&self) -> Kind {
        self.support_type
    }

    pub fn support(&self) -> i32 {
        self.support
    }

    pub fn geometry_type(&self) -> Kind {
        self.geometry_type
    }

    pub fn geometry(&self) -> i32 {
        self.geometry
    }

    /// `SetGeometry(GI)` and `Geometry(G)`.
    pub fn set_geometry(&mut self, g: i32) {
        self.geometry = g;
    }

    /// `SupportType(ST)`.
    pub fn set_support_type(&mut self, st: Kind) {
        self.support_type = st;
    }

    /// `Support(S)`.
    pub fn set_support(&mut self, s: i32) {
        self.support = s;
    }

    /// `GeometryType(GT)`.
    pub fn set_geometry_type(&mut self, gt: Kind) {
        self.geometry_type = gt;
    }

    pub fn has_same_support(&self, i: &Interference) -> bool {
        self.support_type == i.support_type && self.support == i.support
    }

    pub fn has_same_geometry(&self, i: &Interference) -> bool {
        self.geometry_type == i.geometry_type && self.geometry == i.geometry
    }

    /// `occ::down_cast<TopOpeBRepDS_CurvePointInterference>`.
    pub fn as_curve_point(&self) -> Option<&CurvePointInterference> {
        match &self.class {
            InterferenceClass::CurvePoint(c) => Some(c),
            _ => None,
        }
    }

    pub fn as_curve_point_mut(&mut self) -> Option<&mut CurvePointInterference> {
        match &mut self.class {
            InterferenceClass::CurvePoint(c) => Some(c),
            _ => None,
        }
    }

    /// `occ::down_cast<TopOpeBRepDS_SurfaceCurveInterference>`.
    pub fn as_surface_curve(&self) -> Option<&SurfaceCurveInterference> {
        match &self.class {
            InterferenceClass::SurfaceCurve(c) => Some(c),
            _ => None,
        }
    }

    pub fn as_surface_curve_mut(&mut self) -> Option<&mut SurfaceCurveInterference> {
        match &mut self.class {
            InterferenceClass::SurfaceCurve(c) => Some(c),
            _ => None,
        }
    }

    /// `occ::down_cast<TopOpeBRepDS_ShapeShapeInterference>`: the two classes below it are found too.
    pub fn as_shape_shape(&self) -> Option<&ShapeShapeInterference> {
        match &self.class {
            InterferenceClass::ShapeShape(c) | InterferenceClass::FaceEdge(c) => Some(c),
            InterferenceClass::EdgeVertex(c) => Some(c.shape_shape()),
            _ => None,
        }
    }

    pub fn as_shape_shape_mut(&mut self) -> Option<&mut ShapeShapeInterference> {
        match &mut self.class {
            InterferenceClass::ShapeShape(c) | InterferenceClass::FaceEdge(c) => Some(c),
            InterferenceClass::EdgeVertex(c) => Some(c.shape_shape_mut()),
            _ => None,
        }
    }

    /// `occ::down_cast<TopOpeBRepDS_EdgeVertexInterference>`.
    pub fn as_edge_vertex(&self) -> Option<&EdgeVertexInterference> {
        match &self.class {
            InterferenceClass::EdgeVertex(c) => Some(c),
            _ => None,
        }
    }

    pub fn as_edge_vertex_mut(&mut self) -> Option<&mut EdgeVertexInterference> {
        match &mut self.class {
            InterferenceClass::EdgeVertex(c) => Some(c),
            _ => None,
        }
    }

    /// `occ::down_cast<TopOpeBRepDS_FaceEdgeInterference>`.
    pub fn as_face_edge(&self) -> Option<&ShapeShapeInterference> {
        match &self.class {
            InterferenceClass::FaceEdge(c) => Some(c),
            _ => None,
        }
    }
}
