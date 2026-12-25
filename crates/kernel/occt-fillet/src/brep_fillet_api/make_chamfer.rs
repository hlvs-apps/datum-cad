// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `BRepFilletAPI_MakeChamfer.{hxx,cxx}`.

use std::rc::Rc;

use occt_blend::chfids::{ChFiDSCircSection, ChamfMethod, ChamfMode};
use occt_topo::{Edge, Face, Shape};

use super::{LocalOperation, MakeShape};
use crate::chfi3d::{Builder, ChBuilder};
use crate::error::Result;

/// `BRepFilletAPI_MakeChamfer`.
pub struct MakeChamfer {
    builder: ChBuilder,
    make_shape: MakeShape,
}

impl LocalOperation for MakeChamfer {
    fn base(&self) -> &Builder {
        &self.builder
    }

    fn base_mut(&mut self) -> &mut Builder {
        &mut self.builder
    }

    fn make_shape(&self) -> &MakeShape {
        &self.make_shape
    }

    fn make_shape_mut(&mut self) -> &mut MakeShape {
        &mut self.make_shape
    }

    fn add(&mut self, e: &Edge) -> Result<()> {
        self.builder.add_edge(e)
    }

    fn reset_contour(&mut self, ic: i32) -> Result<()> {
        self.builder.reset_contour(ic)
    }

    fn simulate(&mut self, ic: i32) -> Result<()> {
        self.builder.simulate(ic)
    }

    fn nb_surf(&self, ic: i32) -> Result<i32> {
        self.builder.nb_surf(ic)
    }

    fn sect(&self, ic: i32, is: i32) -> Result<Option<Rc<Vec<ChFiDSCircSection>>>> {
        self.builder.sect(ic, is)
    }
}

impl MakeChamfer {
    /// `BRepFilletAPI_MakeChamfer(S)`.
    pub fn new(s: &Shape) -> Self {
        let mut builder = ChBuilder::new(s, 1.0e-2);
        builder.repair(true);
        Self { builder, make_shape: MakeShape::default() }
    }

    /// `Add(Dis, E)`: the same distance on both faces.
    pub fn add_dist(&mut self, dis: f64, e: &Edge) -> Result<()> {
        self.builder.add(dis, e)
    }

    /// `SetDist(Dis, IC, F)`.
    pub fn set_dist(&mut self, dis: f64, ic: i32, f: &Face) -> Result<()> {
        self.builder.set_dist(dis, ic, f)
    }

    /// `GetDist(IC, Dis)`.
    pub fn get_dist(&self, ic: i32, dis: &mut f64) -> Result<()> {
        self.builder.get_dist(ic, dis)
    }

    /// `Add(Dis1, Dis2, E, F)`: `dis1` on the face `f`, `dis2` on the other.
    pub fn add_dists(&mut self, dis1: f64, dis2: f64, e: &Edge, f: &Face) -> Result<()> {
        self.builder.add_dists(dis1, dis2, e, f)
    }

    /// `SetDists(Dis1, Dis2, IC, F)`.
    pub fn set_dists(&mut self, dis1: f64, dis2: f64, ic: i32, f: &Face) -> Result<()> {
        self.builder.set_dists(dis1, dis2, ic, f)
    }

    /// `Dists(IC, Dis1, Dis2)`.
    pub fn dists(&self, ic: i32, dis1: &mut f64, dis2: &mut f64) -> Result<()> {
        self.builder.dists(ic, dis1, dis2)
    }

    /// `AddDA(Dis, Angle, E, F)`: a distance on the face `f`, and the angle to it.
    pub fn add_da(&mut self, dis: f64, angle: f64, e: &Edge, f: &Face) -> Result<()> {
        self.builder.add_da(dis, angle, e, f)
    }

    /// `SetDistAngle(Dis, Angle, IC, F)`.
    pub fn set_dist_angle(&mut self, dis: f64, angle: f64, ic: i32, f: &Face) -> Result<()> {
        self.builder.set_dist_angle(dis, angle, ic, f)
    }

    /// `GetDistAngle(IC, Dis, Angle)`.
    pub fn get_dist_angle(&self, ic: i32, dis: &mut f64, angle: &mut f64) -> Result<()> {
        self.builder.get_dist_angle(ic, dis, angle)
    }

    /// `SetMode(theMode)`.
    pub fn set_mode(&mut self, mode: ChamfMode) {
        self.builder.set_mode(mode);
    }

    /// `IsSymetric(IC)`.
    pub fn is_symetric(&self, ic: i32) -> Result<bool> {
        Ok(self.builder.is_chamfer(ic)? == ChamfMethod::Sym)
    }

    /// `IsTwoDistances(IC)`.
    pub fn is_two_distances(&self, ic: i32) -> Result<bool> {
        Ok(self.builder.is_chamfer(ic)? == ChamfMethod::TwoDist)
    }

    /// `IsDistanceAngle(IC)`.
    pub fn is_distance_angle(&self, ic: i32) -> Result<bool> {
        Ok(self.builder.is_chamfer(ic)? == ChamfMethod::DistAngle)
    }
}
