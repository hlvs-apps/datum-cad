// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepBuild_GridFF.cxx`: the function of the file that `HBuilder` reaches.

use occt_topo::{Orientation, Shape};

use crate::error::Result;
use crate::tool::shapes_same_oriented;

/// `TopOpeBRepBuild_FUN_aresamegeom(S1, S2)`: does the geometry of both shapes point the same way?
pub fn top_ope_b_rep_build_fun_aresamegeom(s1: &Shape, s2: &Shape) -> Result<bool> {
    shapes_same_oriented(&s1.oriented(Orientation::Forward), &s2.oriented(Orientation::Forward))
}
