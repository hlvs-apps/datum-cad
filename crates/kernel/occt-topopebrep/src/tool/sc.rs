// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepTool_SC.{hxx,cxx}`.

use occt_extrema2::gen_ext_ps::{ExtAlgo, ExtFlag};
use occt_gp::{Pnt, Pnt2d};
use occt_topo::brep::tool as bt;
use occt_topo::{topods, Shape, State};

use crate::error::{Error, Result};
use crate::tool::{fun_tool_proj_pon_s, ShapeClassifier};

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

/// `FSC_StatePonFace(P, F, PSC)`: projects the point on the surface and classifies it in the face.
pub fn fsc_state_pon_face(p: &Pnt, f: &Shape, psc: &mut ShapeClassifier) -> Result<State> {
    let s = bt::surface_transformed(&topods::face(f)?)?.ok_or(Error::NullObject("FSC_StatePonFace"))?;
    let (mut uv, mut dist) = (Pnt2d::default(), 0.0);
    if !fun_tool_proj_pon_s(p, &s, &mut uv, &mut dist, ExtFlag::MinMax, ExtAlgo::Grad)? {
        return Ok(State::Unknown);
    }
    psc.set_reference(f)?;
    psc.state_p2d_reference(&uv)?;
    Ok(psc.state())
}
