// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `BRepFilletAPI_MakeFillet.{hxx,cxx}`.

use std::rc::Rc;

use occt_blend::chfids::{ChFiDSCircSection, ErrorStatus};
use occt_geom::{HSurface, Shape as GeomAbsShape};
use occt_geomfill::law::HLawFunction;
use occt_gp::{precision, Pnt2d, XY};
use occt_topo::{Edge, Shape, Vertex};

use super::{LocalOperation, MakeShape};
use crate::chfi3d::{Builder, FilBuilder, FilletShape};
use crate::error::{Error, Result};

/// `BRepFilletAPI_MakeFillet`.
pub struct MakeFillet {
    builder: FilBuilder,
    make_shape: MakeShape,
}

impl LocalOperation for MakeFillet {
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

impl MakeFillet {
    /// `BRepFilletAPI_MakeFillet(S, FShape = ChFi3d_Rational)`.
    pub fn new(s: &Shape, f_shape: FilletShape) -> Self {
        let mut builder = FilBuilder::new(s, f_shape, 1.0e-2);
        builder.repair(true);
        Self { builder, make_shape: MakeShape::default() }
    }

    /// `SetParams(Tang, Tesp, T2d, TApp3d, TolApp2d, Fleche)`.
    pub fn set_params(&mut self, tang: f64, tesp: f64, t2d: f64, tapp3d: f64, tolapp2d: f64, fleche: f64) {
        self.builder.set_params(tang, tesp, t2d, tapp3d, tolapp2d, fleche);
    }

    /// `SetContinuity(InternalContinuity, AngularTolerance)`.
    pub fn set_continuity(&mut self, internal_continuity: GeomAbsShape, angular_tolerance: f64) {
        self.builder.set_continuity(internal_continuity, angular_tolerance);
    }

    /// Adds the contour of the edge and gives its index and that of the edge in it, `None` when the edge is in none.
    fn add_contour(&mut self, e: &Edge) -> Result<Option<(i32, i32)>> {
        self.builder.add_edge(e)?;
        let (ic, iin_c) = self.builder.contains_in_spine(e);
        Ok((ic != 0).then_some((ic, iin_c)))
    }

    /// `Add(Radius, E)`: a constant radius.
    pub fn add_radius(&mut self, radius: f64, e: &Edge) -> Result<()> {
        match self.add_contour(e)? {
            Some((ic, iin_c)) => self.set_radius(radius, ic, iin_c),
            None => Ok(()),
        }
    }

    /// `Add(R1, R2, E)`: a radius that goes from `r1` to `r2`.
    pub fn add_radii(&mut self, r1: f64, r2: f64, e: &Edge) -> Result<()> {
        match self.add_contour(e)? {
            Some((ic, iin_c)) => self.set_radii(r1, r2, ic, iin_c),
            None => Ok(()),
        }
    }

    /// `Add(L, E)`: a law for the radius.
    pub fn add_law(&mut self, l: &HLawFunction, e: &Edge) -> Result<()> {
        match self.add_contour(e)? {
            Some((ic, iin_c)) => self.set_radius_law(l, ic, iin_c),
            None => Ok(()),
        }
    }

    /// `Add(UandR, E)`: a radius that goes through these pairs of parameter and radius.
    pub fn add_u_and_r(&mut self, u_and_r: &[Pnt2d], e: &Edge) -> Result<()> {
        match self.add_contour(e)? {
            Some((ic, iin_c)) => self.set_u_and_r(u_and_r, ic, iin_c),
            None => Ok(()),
        }
    }

    /// `SetRadius(Radius, IC, IinC)`.
    pub fn set_radius(&mut self, radius: f64, ic: i32, iin_c: i32) -> Result<()> {
        self.builder.set_radius(&XY::new(0.0, radius), ic, iin_c)?;
        self.builder.set_radius(&XY::new(1.0, radius), ic, iin_c)
    }

    /// `SetRadius(R1, R2, IC, IinC)`.
    pub fn set_radii(&mut self, r1: f64, r2: f64, ic: i32, iin_c: i32) -> Result<()> {
        let mean = (r1 + r2) * 0.5;
        let (r1, r2) = if (r1 - r2).abs() < precision::confusion() { (mean, mean) } else { (r1, r2) };
        self.builder.set_radius(&XY::new(0.0, r1), ic, iin_c)?;
        self.builder.set_radius(&XY::new(1.0, r2), ic, iin_c)
    }

    /// `SetRadius(L, IC, IinC)`.
    pub fn set_radius_law(&mut self, l: &HLawFunction, ic: i32, iin_c: i32) -> Result<()> {
        self.builder.set_radius_law(l, ic, iin_c)
    }

    /// `SetRadius(UandR, IC, IinC)`.
    pub fn set_u_and_r(&mut self, u_and_r: &[Pnt2d], ic: i32, iin_c: i32) -> Result<()> {
        match u_and_r {
            [] => Err(Error::OutOfRange("BRepFilletAPI_MakeFillet::SetRadius")),
            [p] => self.set_radius(p.y(), ic, iin_c),
            [p, q] => self.set_radii(p.y(), q.y(), ic, iin_c),
            [p, .., q] => {
                let (uf, ul) = (p.x(), q.x());
                for p in u_and_r {
                    let u = (p.x() - uf) / (ul - uf);
                    self.builder.set_radius(&XY::new(u, p.y()), ic, iin_c)?;
                }
                Ok(())
            }
        }
    }

    /// `IsConstant(IC)`.
    pub fn is_constant(&mut self, ic: i32) -> Result<bool> {
        self.builder.is_constant(ic)
    }

    /// `Radius(IC)`: -1 when it is not constant.
    pub fn radius(&mut self, ic: i32) -> Result<f64> {
        self.builder.radius(ic)
    }

    /// `IsConstant(IC, E)`.
    pub fn is_constant_on_edge(&mut self, ic: i32, e: &Edge) -> Result<bool> {
        self.builder.is_constant_on_edge(ic, e)
    }

    /// `Radius(IC, E)`.
    pub fn radius_on_edge(&mut self, ic: i32, e: &Edge) -> Result<f64> {
        self.builder.radius_on_edge(ic, e)
    }

    /// `SetRadius(Radius, IC, E)`.
    pub fn set_radius_on_edge(&mut self, radius: f64, ic: i32, e: &Edge) -> Result<()> {
        self.builder.set_radius_on_edge(radius, ic, e)
    }

    /// `SetRadius(Radius, IC, V)`.
    pub fn set_radius_on_vertex(&mut self, radius: f64, ic: i32, v: &Vertex) -> Result<()> {
        self.builder.set_radius_on_vertex(radius, ic, v)
    }

    /// `GetBounds(IC, E, F, L)`.
    pub fn get_bounds(&mut self, ic: i32, e: &Edge, f: &mut f64, l: &mut f64) -> Result<bool> {
        self.builder.get_bounds(ic, e, f, l)
    }

    /// `GetLaw(IC, E)`.
    pub fn get_law(&mut self, ic: i32, e: &Edge) -> Result<Option<HLawFunction>> {
        self.builder.get_law(ic, e)
    }

    /// `SetLaw(IC, E, L)`.
    pub fn set_law(&mut self, ic: i32, e: &Edge, l: &HLawFunction) -> Result<()> {
        self.builder.set_law(ic, e, l)
    }

    /// `SetFilletShape(FShape)`.
    pub fn set_fillet_shape(&mut self, f_shape: FilletShape) {
        self.builder.set_fillet_shape(f_shape);
    }

    /// `GetFilletShape()`.
    pub fn get_fillet_shape(&self) -> FilletShape {
        self.builder.get_fillet_shape()
    }

    /// `NbSurfaces()`: the number of new surfaces.
    pub fn nb_surfaces(&self) -> Result<i32> {
        let ds = self.builder.builder().data_structure();
        Ok(ds.ok_or(Error::NotDone("BRepFilletAPI_MakeFillet::NbSurfaces"))?.nb_surfaces())
    }

    /// `NewFaces(I)`: the faces made on a new surface.
    pub fn new_faces(&self, i: i32) -> Result<Vec<Shape>> {
        Ok(self.builder.builder().new_faces(i)?.to_vec())
    }

    /// `NbFaultyContours()`.
    pub fn nb_faulty_contours(&self) -> i32 {
        self.builder.nb_faulty_contours()
    }

    /// `FaultyContour(I)`.
    pub fn faulty_contour(&self, i: i32) -> i32 {
        self.builder.faulty_contour(i)
    }

    /// `NbComputedSurfaces(IC)`.
    pub fn nb_computed_surfaces(&self, ic: i32) -> i32 {
        self.builder.nb_computed_surfaces(ic)
    }

    /// `ComputedSurface(IC, IS)`.
    pub fn computed_surface(&self, ic: i32, is: i32) -> Result<Option<HSurface>> {
        self.builder.computed_surface(ic, is)
    }

    /// `NbFaultyVertices()`.
    pub fn nb_faulty_vertices(&self) -> i32 {
        self.builder.nb_faulty_vertices()
    }

    /// `FaultyVertex(IV)`.
    pub fn faulty_vertex(&self, iv: i32) -> Result<Vertex> {
        self.builder.faulty_vertex(iv)
    }

    /// `HasResult()`: whether there is a part of a result to look at.
    pub fn has_result(&self) -> bool {
        self.builder.has_result()
    }

    /// `BadShape()`: the part of a result.
    pub fn bad_shape(&self) -> Result<Shape> {
        self.builder.bad_shape().cloned()
    }

    /// `StripeStatus(IC)`.
    pub fn stripe_status(&self, ic: i32) -> Result<ErrorStatus> {
        self.builder.stripe_status(ic)
    }
}
