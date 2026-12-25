// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepBuild_Loop.{hxx,cxx}`.

use occt_topo::Shape;

use super::{BlockIterator, Pave};
use crate::handle::Handle;

/// `occ::handle<TopOpeBRepBuild_Loop>`.
pub type HLoop = Handle<Loop>;

/// `NCollection_List<occ::handle<TopOpeBRepBuild_Loop>>`.
pub type ListOfLoop = Vec<HLoop>;

/// What a face, a solid or an edge is bounded by: an old shape (a wire, a shell), a block of elements, or a vertex on
/// an edge. The class `TopOpeBRepBuild_Pave` below it is a member here: [`Loop::as_pave`] is the `down_cast`.
#[derive(Clone, Debug, Default)]
pub struct Loop {
    is_shape: bool,
    shape: Shape,
    block_iterator: BlockIterator,
    pave: Option<Pave>,
}

impl Loop {
    /// `new TopOpeBRepBuild_Loop(S)`.
    #[allow(clippy::new_ret_no_self)]
    pub fn new(s: &Shape) -> HLoop {
        Handle::new(Self { is_shape: true, shape: s.clone(), ..Self::default() })
    }

    /// `new TopOpeBRepBuild_Loop(BI)`.
    pub fn from_block(bi: BlockIterator) -> HLoop {
        Handle::new(Self { block_iterator: bi, ..Self::default() })
    }

    pub(crate) fn from_pave(pave: Pave) -> HLoop {
        Handle::new(Self { is_shape: true, shape: pave.vertex().clone(), pave: Some(pave), ..Self::default() })
    }

    /// `IsShape()`, virtual.
    pub fn is_shape(&self) -> bool {
        self.pave.as_ref().map_or(self.is_shape, Pave::is_shape)
    }

    /// `Shape()`, virtual.
    pub fn shape(&self) -> &Shape {
        self.pave.as_ref().map_or(&self.shape, Pave::shape)
    }

    pub fn block_iterator(&self) -> &BlockIterator {
        &self.block_iterator
    }

    /// `occ::down_cast<TopOpeBRepBuild_Pave>`.
    pub fn as_pave(&self) -> Option<&Pave> {
        self.pave.as_ref()
    }

    pub fn as_pave_mut(&mut self) -> Option<&mut Pave> {
        self.pave.as_mut()
    }
}
