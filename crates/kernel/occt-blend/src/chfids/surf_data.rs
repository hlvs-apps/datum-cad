// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `ChFiDS_SurfData.{hxx,lxx,cxx}`.

use std::rc::Rc;

use occt_gp::Pnt2d;
use occt_topo::Orientation;

use super::{ChFiDSCircSection, ChFiDSCommonPoint, ChFiDSFaceInterference};

/// One surface of a fillet or chamfer: its index in the data structure, and how it meets the two faces it lies between.
#[derive(Clone, Debug)]
pub struct ChFiDSSurfData {
    pfirst_on_s1: ChFiDSCommonPoint,
    plast_on_s1: ChFiDSCommonPoint,
    pfirst_on_s2: ChFiDSCommonPoint,
    plast_on_s2: ChFiDSCommonPoint,
    intf1: ChFiDSFaceInterference,
    intf2: ChFiDSFaceInterference,
    p2df1: Pnt2d,
    p2dl1: Pnt2d,
    p2df2: Pnt2d,
    p2dl2: Pnt2d,
    ufspine: f64,
    ulspine: f64,
    myfirstextend: f64,
    mylastextend: f64,
    simul: Option<Rc<Vec<ChFiDSCircSection>>>,
    index_of_s1: i32,
    index_of_s2: i32,
    index_of_c1: i32,
    index_of_c2: i32,
    surf: i32,
    orientation: Orientation,
    twistons1: bool,
    twistons2: bool,
}

impl Default for ChFiDSSurfData {
    fn default() -> Self {
        Self {
            pfirst_on_s1: ChFiDSCommonPoint::new(),
            plast_on_s1: ChFiDSCommonPoint::new(),
            pfirst_on_s2: ChFiDSCommonPoint::new(),
            plast_on_s2: ChFiDSCommonPoint::new(),
            intf1: ChFiDSFaceInterference::new(),
            intf2: ChFiDSFaceInterference::new(),
            p2df1: Pnt2d::new(0.0, 0.0),
            p2dl1: Pnt2d::new(0.0, 0.0),
            p2df2: Pnt2d::new(0.0, 0.0),
            p2dl2: Pnt2d::new(0.0, 0.0),
            ufspine: 0.0,
            ulspine: 0.0,
            myfirstextend: 0.0,
            mylastextend: 0.0,
            simul: None,
            index_of_s1: 0,
            index_of_s2: 0,
            index_of_c1: 0,
            index_of_c2: 0,
            surf: 0,
            orientation: Orientation::Forward,
            twistons1: false,
            twistons2: false,
        }
    }
}

impl ChFiDSSurfData {
    pub fn new() -> Self {
        Self::default()
    }

    /// `Copy(Other)`: the indices of the curves are not copied.
    pub fn copy(&mut self, other: &Self) {
        let (c1, c2) = (self.index_of_c1, self.index_of_c2);
        *self = other.clone();
        self.index_of_c1 = c1;
        self.index_of_c2 = c2;
    }

    pub fn index(&self, of_s: i32) -> i32 {
        if of_s == 1 {
            self.index_of_s1
        } else {
            self.index_of_s2
        }
    }

    pub fn index_of_s1(&self) -> i32 {
        self.index_of_s1
    }
    pub fn index_of_s2(&self) -> i32 {
        self.index_of_s2
    }
    pub fn change_index_of_s1(&mut self, idx: i32) {
        self.index_of_s1 = idx;
    }
    pub fn change_index_of_s2(&mut self, idx: i32) {
        self.index_of_s2 = idx;
    }

    pub fn index_of_c1(&self) -> i32 {
        self.index_of_c1
    }
    pub fn index_of_c2(&self) -> i32 {
        self.index_of_c2
    }
    pub fn set_index_of_c1(&mut self, idx: i32) {
        self.index_of_c1 = idx;
    }
    pub fn set_index_of_c2(&mut self, idx: i32) {
        self.index_of_c2 = idx;
    }

    pub fn surf(&self) -> i32 {
        self.surf
    }
    pub fn change_surf(&mut self, idx: i32) {
        self.surf = idx;
    }

    pub fn orientation(&self) -> Orientation {
        self.orientation
    }
    pub fn change_orientation(&mut self) -> &mut Orientation {
        &mut self.orientation
    }

    /// `IndexOfC(OnS)`.
    pub fn index_of_c(&self, on_s: i32) -> i32 {
        if on_s == 1 {
            self.index_of_c1
        } else {
            self.index_of_c2
        }
    }

    /// `IsOnCurve(OnS)`.
    pub fn is_on_curve(&self, on_s: i32) -> bool {
        self.index_of_c(on_s) != 0
    }

    pub fn is_on_curve1(&self) -> bool {
        self.index_of_c1 != 0
    }
    pub fn is_on_curve2(&self) -> bool {
        self.index_of_c2 != 0
    }
    pub fn twist_on_s1(&self) -> bool {
        self.twistons1
    }
    pub fn twist_on_s2(&self) -> bool {
        self.twistons2
    }
    pub fn set_twist_on_s1(&mut self, t: bool) {
        self.twistons1 = t;
    }
    pub fn set_twist_on_s2(&mut self, t: bool) {
        self.twistons2 = t;
    }

    pub fn interference(&self, on_s: i32) -> &ChFiDSFaceInterference {
        if on_s == 1 {
            &self.intf1
        } else {
            &self.intf2
        }
    }

    pub fn change_interference(&mut self, on_s: i32) -> &mut ChFiDSFaceInterference {
        if on_s == 1 {
            &mut self.intf1
        } else {
            &mut self.intf2
        }
    }

    pub fn interference_on_s1(&self) -> &ChFiDSFaceInterference {
        &self.intf1
    }
    pub fn interference_on_s2(&self) -> &ChFiDSFaceInterference {
        &self.intf2
    }
    pub fn change_interference_on_s1(&mut self) -> &mut ChFiDSFaceInterference {
        &mut self.intf1
    }
    pub fn change_interference_on_s2(&mut self) -> &mut ChFiDSFaceInterference {
        &mut self.intf2
    }

    pub fn vertex(&self, first: bool, on_s: i32) -> &ChFiDSCommonPoint {
        match (first, on_s) {
            (true, 1) => &self.pfirst_on_s1,
            (true, _) => &self.pfirst_on_s2,
            (false, 1) => &self.plast_on_s1,
            (false, _) => &self.plast_on_s2,
        }
    }

    pub fn change_vertex(&mut self, first: bool, on_s: i32) -> &mut ChFiDSCommonPoint {
        match (first, on_s) {
            (true, 1) => &mut self.pfirst_on_s1,
            (true, _) => &mut self.pfirst_on_s2,
            (false, 1) => &mut self.plast_on_s1,
            (false, _) => &mut self.plast_on_s2,
        }
    }

    /// `VertexFirstOnS1()`.
    pub fn vertex_first_on_s1(&self) -> &ChFiDSCommonPoint {
        &self.pfirst_on_s1
    }

    /// `ChangeVertexFirstOnS1()`.
    pub fn change_vertex_first_on_s1(&mut self) -> &mut ChFiDSCommonPoint {
        &mut self.pfirst_on_s1
    }

    /// `VertexFirstOnS2()`.
    pub fn vertex_first_on_s2(&self) -> &ChFiDSCommonPoint {
        &self.pfirst_on_s2
    }

    /// `ChangeVertexFirstOnS2()`.
    pub fn change_vertex_first_on_s2(&mut self) -> &mut ChFiDSCommonPoint {
        &mut self.pfirst_on_s2
    }

    /// `VertexLastOnS1()`.
    pub fn vertex_last_on_s1(&self) -> &ChFiDSCommonPoint {
        &self.plast_on_s1
    }

    /// `ChangeVertexLastOnS1()`.
    pub fn change_vertex_last_on_s1(&mut self) -> &mut ChFiDSCommonPoint {
        &mut self.plast_on_s1
    }

    /// `VertexLastOnS2()`.
    pub fn vertex_last_on_s2(&self) -> &ChFiDSCommonPoint {
        &self.plast_on_s2
    }

    /// `ChangeVertexLastOnS2()`.
    pub fn change_vertex_last_on_s2(&mut self) -> &mut ChFiDSCommonPoint {
        &mut self.plast_on_s2
    }

    pub fn first_spine_param(&self) -> f64 {
        self.ufspine
    }
    pub fn last_spine_param(&self) -> f64 {
        self.ulspine
    }
    pub fn set_first_spine_param(&mut self, par: f64) {
        self.ufspine = par;
    }
    pub fn set_last_spine_param(&mut self, par: f64) {
        self.ulspine = par;
    }

    pub fn first_extension_value(&self) -> f64 {
        self.myfirstextend
    }
    pub fn last_extension_value(&self) -> f64 {
        self.mylastextend
    }
    pub fn set_first_extension_value(&mut self, ext: f64) {
        self.myfirstextend = ext;
    }
    pub fn set_last_extension_value(&mut self, ext: f64) {
        self.mylastextend = ext;
    }

    /// `Simul()`: the sections that a simulation computed.
    pub fn simul(&self) -> Option<&Rc<Vec<ChFiDSCircSection>>> {
        self.simul.as_ref()
    }

    pub fn set_simul(&mut self, s: Rc<Vec<ChFiDSCircSection>>) {
        self.simul = Some(s);
    }

    pub fn reset_simul(&mut self) {
        self.simul = None;
    }

    /// `Get2dPoints(P2df1, P2dl1, P2df2, P2dl2)`.
    pub fn get_2d_points(&self) -> (Pnt2d, Pnt2d, Pnt2d, Pnt2d) {
        (self.p2df1, self.p2dl1, self.p2df2, self.p2dl2)
    }

    /// `Get2dPoints(First, OnS)`.
    pub fn get_2d_point(&self, first: bool, on_s: i32) -> Pnt2d {
        match (first, on_s) {
            (true, 1) => self.p2df1,
            (false, 1) => self.p2dl1,
            (true, 2) => self.p2df2,
            _ => self.p2dl2,
        }
    }

    pub fn set_2d_points(&mut self, p2df1: Pnt2d, p2dl1: Pnt2d, p2df2: Pnt2d, p2dl2: Pnt2d) {
        self.p2df1 = p2df1;
        self.p2dl1 = p2dl1;
        self.p2df2 = p2df2;
        self.p2dl2 = p2dl2;
    }
}
