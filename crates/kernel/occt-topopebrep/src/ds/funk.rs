// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_funk.cxx`.

use occt_gp::Pnt;
use occt_topo::{Edge, Face, State};

use crate::error::{Error, Result};
use crate::tool::ShapeClassifier;

/// `FUN_staPinF3d`, TopOpeBRepDS_funk.cxx line 44.
pub(crate) fn fun_sta_pin_f3d(p: &Pnt, f: &Face) -> Result<State> {
    Err(Error::NotImplemented("FUN_staPinF3d"))
}

/// `FUN_UNKFstasta`, TopOpeBRepDS_funk.cxx line 74.
pub fn fun_unk_fstasta(
    ff: &Face,
    fs: &Face,
    ee: &Edge,
    e_eof_ff: bool,
    stateb: &mut State,
    statea: &mut State,
    p_classif: Option<&mut ShapeClassifier>,
) -> Result<()> {
    Err(Error::NotImplemented("FUN_UNKFstasta"))
}
