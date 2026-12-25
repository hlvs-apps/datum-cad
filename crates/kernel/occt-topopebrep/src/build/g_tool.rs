// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepBuild_GTool.{hxx,cxx}`: the two rules that splitting an edge uses.

use occt_topo::ShapeEnum;

use super::GTopo;
use crate::ds::Config;

/// `GCutUnsh(s1, s2)`: of shapes without common geometry, the first without the second.
pub fn g_cut_unsh(t1: ShapeEnum, t2: ShapeEnum) -> GTopo {
    let cases = [[false, true, false], [false, false, true], [false, false, false]];
    GTopo::new(cases, t1, t2, Config::UnshGeometry, Config::UnshGeometry)
}

/// `GComUnsh(s1, s2)`: of shapes without common geometry, what both have.
pub fn g_com_unsh(t1: ShapeEnum, t2: ShapeEnum) -> GTopo {
    let cases = [[false, true, false], [true, false, false], [false, false, false]];
    GTopo::new(cases, t1, t2, Config::UnshGeometry, Config::UnshGeometry)
}
