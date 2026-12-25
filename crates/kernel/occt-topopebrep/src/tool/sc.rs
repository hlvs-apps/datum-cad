// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepTool_SC.{hxx,cxx}`.

use occt_topo::Shape;

use crate::error::Result;
use crate::tool::ShapeClassifier;

/// `FSC_GetPSC()`: the C++ keeps one classifier for each thread, which is given its shapes anew by each call; here the
/// caller gets one of its own.
pub fn fsc_get_psc() -> ShapeClassifier {
    ShapeClassifier::new()
}

/// `FSC_GetPSC(S)`: a classifier with the reference `S`.
pub fn fsc_get_psc_of(s: &Shape) -> Result<ShapeClassifier> {
    let mut psc = ShapeClassifier::new();
    psc.set_reference(s)?;
    Ok(psc)
}
