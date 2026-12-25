// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepBuild_LoopClassifier.{hxx,cxx}`.

use occt_topo::State;

use super::HLoop;
use crate::error::Result;

/// Says where one loop lies with respect to another.
pub trait LoopClassifier {
    /// `Compare(L1, L2)`: the state of `L1` in the part of space that `L2` bounds.
    fn compare(&mut self, l1: &HLoop, l2: &HLoop) -> Result<State>;
}
