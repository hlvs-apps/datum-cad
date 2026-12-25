// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepBuild_ShellFaceSet.{hxx,cxx}`.

use occt_topo::{Shape, ShapeEnum, Solid};

use crate::build::{ShapeSet, ShapeSetClass};
use crate::error::Result;
use occt_topo::topods;

/// The shells and faces from which new solids are built.
pub struct ShellFaceSet {
    base: ShapeSet,
    solid: Solid,
}

impl ShellFaceSet {
    /// `TopOpeBRepBuild_ShellFaceSet()`.
    pub fn new() -> Result<Self> {
        Ok(Self { base: ShapeSet::new(ShapeEnum::Edge, true)?, solid: Solid::default() })
    }

    /// `TopOpeBRepBuild_ShellFaceSet(S, Addr = nullptr)`: the address is for traces.
    pub fn with_solid(s: &Shape) -> Result<Self> {
        Ok(Self { solid: topods::solid(s)?, ..Self::new()? })
    }

    /// `Solid()`.
    pub fn solid(&self) -> &Solid {
        &self.solid
    }
}

/// `AddShape`, `AddStartElement` and `AddElement` of the C++ call those of the base class and trace.
impl ShapeSetClass for ShellFaceSet {
    fn base(&self) -> &ShapeSet {
        &self.base
    }

    fn base_mut(&mut self) -> &mut ShapeSet {
        &mut self.base
    }
}
