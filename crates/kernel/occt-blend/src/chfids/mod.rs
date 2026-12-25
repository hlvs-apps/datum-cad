// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `ChFiDS`: what a fillet or chamfer in the making consists of.
//!
//! `SurfData`, `ElSpine`, `Spine` and `Stripe` are shared by several lists and changed through each of them: `HSurfData`,
//! `HElSpine`, `HSpine` and `HStripe` are handles to them, see [`occt_topopebrep::Handle`] and the rules in that crate.

use occt_geom::geom2d::HCurve2d;
use occt_gp::{Circ, Lin, Pnt, Vec3};
use occt_topo::{top_exp, Edge, IndexedDataMapOfShapeListOfShape, Orientation, Shape, ShapeEnum, Vertex};
use occt_topopebrep::Handle;

use crate::error::{Error, Result};

pub mod any_spine;
pub mod chamf_spine;
pub mod el_spine;
pub mod fil_spine;
pub mod spine;
pub mod stripe;
pub mod stripe_map;
pub mod surf_data;

pub use any_spine::AnySpine;
pub use chamf_spine::ChFiDSChamfSpine;
pub use el_spine::ChFiDSElSpine;
pub use fil_spine::ChFiDSFilSpine;
pub use spine::ChFiDSSpine;
pub use stripe::ChFiDSStripe;
pub use stripe_map::ChFiDSStripeMap;
pub use surf_data::ChFiDSSurfData;

/// `occ::handle<ChFiDS_SurfData>`.
pub type HSurfData = Handle<ChFiDSSurfData>;
/// `occ::handle<ChFiDS_ElSpine>`.
pub type HElSpine = Handle<ChFiDSElSpine>;
/// `occ::handle<ChFiDS_Spine>`.
pub type HSpine = Handle<AnySpine>;
/// `occ::handle<ChFiDS_Stripe>`.
pub type HStripe = Handle<ChFiDSStripe>;

/// Port of `ChFiDS_ChamfMethod`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum ChamfMethod {
    Sym = 0,
    TwoDist = 1,
    DistAngle = 2,
}

/// Port of `ChFiDS_ChamfMode`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum ChamfMode {
    ClassicChamfer = 0,
    ConstThroatChamfer = 1,
    ConstThroatWithPenetrationChamfer = 2,
}

/// Port of `ChFiDS_ErrorStatus`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum ErrorStatus {
    Ok = 0,
    Error = 1,
    WalkingFailure = 2,
    StartsolFailure = 3,
    TwistedSurface = 4,
}

/// Port of `ChFiDS_State`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum State {
    OnSame = 0,
    OnDiff = 1,
    AllSame = 2,
    BreakPoint = 3,
    FreeBoundary = 4,
    Closed = 5,
    Tangent = 6,
}

/// Port of `ChFiDS_TypeOfConcavity`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum TypeOfConcavity {
    Concave = 0,
    Convex = 1,
    Tangential = 2,
    FreeBound = 3,
    Other = 4,
    Mixed = 5,
}

/// Port of `ChFiDS_CircSection`.
#[derive(Clone, Debug)]
pub struct ChFiDSCircSection {
    my_circ: Option<Circ>,
    my_lin: Option<Lin>,
    my_f: f64,
    my_l: f64,
}

impl Default for ChFiDSCircSection {
    fn default() -> Self {
        Self {
            my_circ: None,
            my_lin: None,
            my_f: 0.0,
            my_l: 0.0,
        }
    }
}

impl ChFiDSCircSection {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn set_circ(&mut self, c: Circ, f: f64, l: f64) {
        self.my_circ = Some(c);
        self.my_f = f;
        self.my_l = l;
    }

    pub fn set_lin(&mut self, c: Lin, f: f64, l: f64) {
        self.my_lin = Some(c);
        self.my_f = f;
        self.my_l = l;
    }

    pub fn get_circ(&self) -> (Option<Circ>, f64, f64) {
        (self.my_circ, self.my_f, self.my_l)
    }

    pub fn get_lin(&self) -> (Option<Lin>, f64, f64) {
        (self.my_lin, self.my_f, self.my_l)
    }
}

/// Port of `ChFiDS_CommonPoint`.
#[derive(Clone, Debug)]
pub struct ChFiDSCommonPoint {
    arc: Option<Edge>,
    vtx: Option<Vertex>,
    point: Pnt,
    vec: Vec3,
    tol: f64,
    prmarc: f64,
    prmtg: f64,
    traarc: Orientation,
    isonarc: bool,
    isvtx: bool,
    hasvector: bool,
}

impl Default for ChFiDSCommonPoint {
    fn default() -> Self {
        Self {
            arc: None,
            vtx: None,
            point: Pnt::default(),
            vec: Vec3::default(),
            tol: 0.0,
            prmarc: 0.0,
            prmtg: 0.0,
            traarc: Orientation::Forward,
            isonarc: false,
            isvtx: false,
            hasvector: false,
        }
    }
}

impl ChFiDSCommonPoint {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn reset(&mut self) {
        self.tol = 0.0;
        self.isvtx = false;
        self.isonarc = false;
        self.hasvector = false;
    }

    pub fn set_vertex(&mut self, v: Vertex) {
        self.isvtx = true;
        self.vtx = Some(v);
    }

    pub fn set_arc(&mut self, tol: f64, a: Edge, param: f64, t_arc: Orientation) {
        self.isonarc = true;
        if tol > self.tol {
            self.tol = tol;
        }
        self.arc = Some(a);
        self.prmarc = param;
        self.traarc = t_arc;
    }

    pub fn set_parameter(&mut self, param: f64) {
        self.prmtg = param;
    }

    pub fn set_point(&mut self, p: Pnt) {
        self.point = p;
    }

    pub fn set_tolerance(&mut self, tol: f64) {
        if tol > self.tol {
            self.tol = tol;
        }
    }

    pub fn set_vector(&mut self, v: Vec3) {
        self.hasvector = true;
        self.vec = v;
    }

    pub fn tolerance(&self) -> f64 {
        self.tol
    }

    pub fn is_vertex(&self) -> bool {
        self.isvtx
    }

    pub fn vertex(&self) -> Result<&Vertex> {
        if !self.isvtx {
            return Err(Error::DomainError("CommonPoint not on Vertex"));
        }
        self.vtx
            .as_ref()
            .ok_or(Error::DomainError("CommonPoint vertex unset"))
    }

    pub fn is_on_arc(&self) -> bool {
        self.isonarc
    }

    pub fn arc(&self) -> Result<&Edge> {
        if !self.isonarc {
            return Err(Error::DomainError("CommonPoint not on Arc"));
        }
        self.arc
            .as_ref()
            .ok_or(Error::DomainError("CommonPoint arc unset"))
    }

    pub fn transition_on_arc(&self) -> Result<Orientation> {
        if !self.isonarc {
            return Err(Error::DomainError("CommonPoint not on Arc"));
        }
        Ok(self.traarc)
    }

    pub fn parameter_on_arc(&self) -> Result<f64> {
        if !self.isonarc {
            return Err(Error::DomainError("CommonPoint not on Arc"));
        }
        Ok(self.prmarc)
    }

    pub fn parameter(&self) -> f64 {
        self.prmtg
    }

    pub fn point(&self) -> &Pnt {
        &self.point
    }

    pub fn has_vector(&self) -> bool {
        self.hasvector
    }

    pub fn vector(&self) -> Result<&Vec3> {
        if !self.hasvector {
            return Err(Error::DomainError("CommonPoint has no Vector"));
        }
        Ok(&self.vec)
    }
}

/// Port of `ChFiDS_FaceInterference`.
#[derive(Clone, Debug)]
pub struct ChFiDSFaceInterference {
    first_param: f64,
    last_param: f64,
    p_curve_on_face: Option<HCurve2d>,
    p_curve_on_surf: Option<HCurve2d>,
    line_index: i32,
    line_transition: Orientation,
}

impl Default for ChFiDSFaceInterference {
    fn default() -> Self {
        Self {
            first_param: 0.0,
            last_param: 0.0,
            p_curve_on_face: None,
            p_curve_on_surf: None,
            line_index: 0,
            line_transition: Orientation::Forward,
        }
    }
}

impl ChFiDSFaceInterference {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn set_interference(
        &mut self,
        line_index: i32,
        trans: Orientation,
        p_curv1: Option<HCurve2d>,
        p_curv2: Option<HCurve2d>,
    ) {
        self.line_index = line_index;
        self.line_transition = trans;
        self.p_curve_on_face = p_curv1;
        self.p_curve_on_surf = p_curv2;
    }

    pub fn set_transition(&mut self, trans: Orientation) {
        self.line_transition = trans;
    }

    pub fn set_first_parameter(&mut self, u1: f64) {
        self.first_param = u1;
    }

    pub fn set_last_parameter(&mut self, u1: f64) {
        self.last_param = u1;
    }

    pub fn set_parameter(&mut self, u1: f64, is_first: bool) {
        if is_first {
            self.first_param = u1;
        } else {
            self.last_param = u1;
        }
    }

    pub fn line_index(&self) -> i32 {
        self.line_index
    }

    pub fn set_line_index(&mut self, i: i32) {
        self.line_index = i;
    }

    pub fn transition(&self) -> Orientation {
        self.line_transition
    }

    pub fn set_pcurve_on_face(&mut self, p: Option<HCurve2d>) {
        self.p_curve_on_face = p;
    }

    pub fn change_pcurve_on_face(&mut self) -> &mut Option<HCurve2d> {
        &mut self.p_curve_on_face
    }

    pub fn p_curve_on_face(&self) -> Option<&HCurve2d> {
        self.p_curve_on_face.as_ref()
    }

    pub fn p_curve_on_surf(&self) -> Option<&HCurve2d> {
        self.p_curve_on_surf.as_ref()
    }

    pub fn change_pcurve_on_surf(&mut self) -> &mut Option<HCurve2d> {
        &mut self.p_curve_on_surf
    }

    pub fn first_parameter(&self) -> f64 {
        self.first_param
    }

    pub fn last_parameter(&self) -> f64 {
        self.last_param
    }

    pub fn parameter(&self, is_first: bool) -> f64 {
        if is_first {
            self.first_param
        } else {
            self.last_param
        }
    }
}

/// Port of `ChFiDS_Regul`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ChFiDSRegul {
    icurv: i32,
    is1: i32,
    is2: i32,
}

impl ChFiDSRegul {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn set_curve(&mut self, ic: i32) {
        self.icurv = ic;
    }

    pub fn set_s1(&mut self, is1: i32, is_face: bool) {
        self.is1 = if is_face { is1.abs() } else { -is1.abs() };
    }

    pub fn set_s2(&mut self, is2: i32, is_face: bool) {
        self.is2 = if is_face { is2.abs() } else { -is2.abs() };
    }

    pub fn is_surface1(&self) -> bool {
        self.is1 < 0
    }

    pub fn is_surface2(&self) -> bool {
        self.is2 < 0
    }

    pub fn curve(&self) -> i32 {
        self.icurv
    }

    pub fn s1(&self) -> i32 {
        self.is1.abs()
    }

    pub fn s2(&self) -> i32 {
        self.is2.abs()
    }
}

/// Port of `ChFiDS_Map`.
#[derive(Clone, Default)]
pub struct ChFiDSMap {
    my_map: IndexedDataMapOfShapeListOfShape,
}

impl ChFiDSMap {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn fill(&mut self, s: &Shape, t1: ShapeEnum, t2: ShapeEnum) {
        top_exp::map_shapes_and_ancestors(s, t1, t2, &mut self.my_map);
    }

    pub fn contains(&self, s: &Shape) -> bool {
        self.my_map.contains(s)
    }

    /// `FindFromKey(S)`, also `operator()(S)`.
    pub fn find_from_key(&self, s: &Shape) -> Result<&[Shape]> {
        self.my_map.seek(s).map(Vec::as_slice).ok_or(Error::NoSuchObject("ChFiDS_Map::FindFromKey"))
    }

    /// `FindFromIndex(I)`, from 1, also `operator()(I)`.
    pub fn find_from_index(&self, i: usize) -> Result<&[Shape]> {
        if i == 0 || i > self.my_map.extent() {
            return Err(Error::OutOfRange("ChFiDS_Map::FindFromIndex"));
        }
        Ok(self.my_map.find_from_index(i))
    }

    pub fn extent(&self) -> usize {
        self.my_map.extent()
    }
}
