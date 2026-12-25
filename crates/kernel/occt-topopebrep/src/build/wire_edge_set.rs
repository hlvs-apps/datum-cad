// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepBuild_WireEdgeSet.{hxx,cxx}`.

use occt_brepadaptor::BRepAdaptorSurface;
use occt_gp::{Pnt2d, Vec2d};
use occt_topo::{Edge, Face, Orientation, Shape, ShapeEnum};

use crate::build::{ShapeSet, ShapeSetClass};
use crate::error::{Error, Result};
use occt_topo::topods;

/// The wires and edges on a face from which new faces are built.
pub struct WireEdgeSet {
    base: ShapeSet,
    face: Face,
}

impl WireEdgeSet {
    /// `TopOpeBRepBuild_WireEdgeSet(F, Addr = nullptr)`: the C++ does not use the address.
    pub fn new(f: &Shape) -> Result<Self> {
        Ok(Self { base: ShapeSet::new(ShapeEnum::Vertex, true)?, face: topods::face(f)? })
    }

    /// `Face()`.
    pub fn face(&self) -> &Face {
        &self.face
    }
}

impl ShapeSetClass for WireEdgeSet {
    fn base(&self) -> &ShapeSet {
        &self.base
    }

    fn base_mut(&mut self) -> &mut ShapeSet {
        &mut self.base
    }

    /// `AddShape`: a wire on a closed surface is not checked.
    fn add_shape(&mut self, s: &Shape) -> Result<()> {
        let mut to_check = true;
        if s.shape_type() == ShapeEnum::Wire {
            let bas = BRepAdaptorSurface::new(&self.face, false)?;
            to_check = !(bas.is_u_closed() || bas.is_v_closed());
        }
        if !to_check || self.base.check_shape_of(s, false)? {
            self.base.process_add_shape(s);
        }
        Ok(())
    }

    /// `TopOpeBRepBuild_WireEdgeSet::AddStartElement`, line 88.
    fn add_start_element(&mut self, s: &Shape) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_WireEdgeSet::AddStartElement"))
    }

    /// `TopOpeBRepBuild_WireEdgeSet::AddElement`, line 117.
    fn add_element(&mut self, s: &Shape) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_WireEdgeSet::AddElement"))
    }

    /// `TopOpeBRepBuild_WireEdgeSet::InitNeighbours`, line 131.
    fn init_neighbours(&mut self, e: &Shape) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_WireEdgeSet::InitNeighbours"))
    }

    /// `TopOpeBRepBuild_WireEdgeSet::FindNeighbours`, line 141.
    fn find_neighbours(&mut self) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_WireEdgeSet::FindNeighbours"))
    }

    /// `TopOpeBRepBuild_WireEdgeSet::MakeNeighboursList`, line 172.
    fn make_neighbours_list(&mut self, e: &Shape, v: &Shape) -> Result<Vec<Shape>> {
        Err(Error::NotImplemented("TopOpeBRepBuild_WireEdgeSet::MakeNeighboursList"))
    }
}

impl WireEdgeSet {
    /// `TopOpeBRepBuild_WireEdgeSet::VertexConnectsEdges`, TopOpeBRepBuild_WireEdgeSet.cxx line 292.
    pub fn vertex_connects_edges(
        &self,
        v: &Shape,
        e1: &Shape,
        e2: &Shape,
        o1: &mut Orientation,
        o2: &mut Orientation,
    ) -> Result<bool> {
        Err(Error::NotImplemented("TopOpeBRepBuild_WireEdgeSet::VertexConnectsEdges"))
    }

    /// `TopOpeBRepBuild_WireEdgeSet::VertexConnectsEdgesClosing`, TopOpeBRepBuild_WireEdgeSet.cxx line 322.
    pub fn vertex_connects_edges_closing(&self, v: &Shape, e1: &Shape, e2: &Shape) -> Result<bool> {
        Err(Error::NotImplemented("TopOpeBRepBuild_WireEdgeSet::VertexConnectsEdgesClosing"))
    }

    /// `TopOpeBRepBuild_WireEdgeSet::NbClosingShapes`, TopOpeBRepBuild_WireEdgeSet.cxx line 392.
    pub fn nb_closing_shapes(&self, l: &[Shape]) -> Result<i32> {
        Err(Error::NotImplemented("TopOpeBRepBuild_WireEdgeSet::NbClosingShapes"))
    }

    /// `TopOpeBRepBuild_WireEdgeSet::LocalD1`, TopOpeBRepBuild_WireEdgeSet.cxx line 408.
    pub fn local_d1(&self, sf: &Shape, se: &Shape, sv: &Shape, p_e: &mut Pnt2d, d1_e: &mut Vec2d) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_WireEdgeSet::LocalD1"))
    }

    /// `TopOpeBRepBuild_WireEdgeSet::IsClosed`, TopOpeBRepBuild_WireEdgeSet.cxx line 443.
    pub fn is_closed(&self, e: &Shape) -> Result<bool> {
        Err(Error::NotImplemented("TopOpeBRepBuild_WireEdgeSet::IsClosed"))
    }

    /// `TopOpeBRepBuild_WireEdgeSet::IsUVISO`, TopOpeBRepBuild_WireEdgeSet.cxx line 459.
    pub fn is_uviso(e: &Edge, f: &Face, uiso: &mut bool, viso: &mut bool) -> Result<()> {
        Err(Error::NotImplemented("TopOpeBRepBuild_WireEdgeSet::IsUVISO"))
    }

    /// `TopOpeBRepBuild_WireEdgeSet::IsUClosed`, TopOpeBRepBuild_WireEdgeSet.cxx line 494.
    pub fn is_u_closed(&self, e: &Shape) -> Result<bool> {
        Err(Error::NotImplemented("TopOpeBRepBuild_WireEdgeSet::IsUClosed"))
    }

    /// `TopOpeBRepBuild_WireEdgeSet::IsVClosed`, TopOpeBRepBuild_WireEdgeSet.cxx line 504.
    pub fn is_v_closed(&self, e: &Shape) -> Result<bool> {
        Err(Error::NotImplemented("TopOpeBRepBuild_WireEdgeSet::IsVClosed"))
    }
}
