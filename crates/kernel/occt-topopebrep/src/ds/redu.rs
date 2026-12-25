// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_redu.cxx`. `FUN_ds_redu2d1d`, the only one here that needs `TopOpeBRepTool_makeTransition`, is not
//! called by anything in OCCT and left out.

use occt_topo::{Orientation, ShapeEnum, State};

use crate::ds::{
    fds_assign, fun_ds_has_i2d, fun_select_s_kinterference, fun_select_traor_iinterference,
    fun_select_trash_ainterference, DataStructure, HInterference, Kind, Transition,
};
use crate::error::Result;

/// `FUN_scanloi`, TopOpeBRepDS_redu.cxx line 35.
pub fn fun_scanloi(
    l_i: &[HInterference],
    l_for: &mut Vec<HInterference>,
    for_: &mut i32,
    l_rev: &mut Vec<HInterference>,
    rev: &mut i32,
    l_int: &mut Vec<HInterference>,
    int: &mut i32,
    l_ext: &mut Vec<HInterference>,
    ext: &mut i32,
) -> Result<()> {
    l_for.clear();
    l_rev.clear();
    l_int.clear();
    fds_assign(l_i, l_ext)?;
    *for_ = fun_select_traor_iinterference(l_ext, Orientation::Forward, l_for)?;
    *rev = fun_select_traor_iinterference(l_ext, Orientation::Reversed, l_rev)?;
    *int = fun_select_traor_iinterference(l_ext, Orientation::Internal, l_int)?;
    *ext = l_ext.len() as i32;
    Ok(())
}

/// The interferences of one dimension by orientation: what `FUN_scanloi` gives.
#[derive(Default)]
struct Scan {
    l_for: Vec<HInterference>,
    l_rev: Vec<HInterference>,
    l_int: Vec<HInterference>,
    l_ext: Vec<HInterference>,
}

impl Scan {
    fn of(l: &[HInterference]) -> Result<Self> {
        let mut s = Self::default();
        let (mut f, mut r, mut i, mut e) = (0, 0, 0, 0);
        fun_scanloi(
            l,
            &mut s.l_for,
            &mut f,
            &mut s.l_rev,
            &mut r,
            &mut s.l_int,
            &mut i,
            &mut s.l_ext,
            &mut e,
        )?;
        Ok(s)
    }
}

/// `FUN_ds_GetTr`, TopOpeBRepDS_redu.cxx line 181.
///
/// `lig = {I=(Tr,G,S)}` is attached to the edge `ise`. It gives the new transition
/// `(stb(isb,seb),sta(isa,sea))`, assuming IN1d > I2d > I3d and OUT3d > OUT2d > OUT1d.
pub fn fun_ds_get_tr(
    bds: &DataStructure,
    ise: i32,
    g: i32,
    lig: &[HInterference],
    stb: &mut State,
    isb: &mut i32,
    bdim: &mut i32,
    sta: &mut State,
    isa: &mut i32,
    adim: &mut i32,
) -> Result<bool> {
    let _ = (bds, g);
    let mut l3d = Vec::new();
    fun_select_s_kinterference(&mut lig.to_vec(), Kind::Face, &mut l3d)?;
    let mut l2d = Vec::new();
    fun_ds_has_i2d(ise, lig, &mut l2d)?;
    let mut l1d = Vec::new();
    fun_select_trash_ainterference(&mut lig.to_vec(), ShapeEnum::Edge, &mut l1d)?;
    let (s1, s2, s3) = (Scan::of(&l1d)?, Scan::of(&l2d)?, Scan::of(&l3d)?);

    type Lists<'a> = [(State, i32, &'a [HInterference], &'a [HInterference]); 6];
    // The first of the six that has an interference decides: its state, its dimension and its first transition.
    let first = |l: Lists| -> Option<(State, i32, Transition)> {
        l.iter().find_map(|(st, dim, a, b)| a.iter().chain(b.iter()).next().map(|i| (*st, *dim, *i.get().transition())))
    };

    // state before
    (*stb, *isb, *bdim) = (State::Unknown, 0, 0);
    if let Some((st, dim, t)) = first([
        (State::In, 1, &s1.l_rev, &s1.l_int),
        (State::In, 2, &s2.l_rev, &s2.l_int),
        (State::In, 3, &s3.l_rev, &s3.l_int),
        (State::Out, 3, &s3.l_for, &s3.l_ext),
        (State::Out, 2, &s2.l_for, &s2.l_ext),
        (State::Out, 1, &s1.l_for, &s1.l_ext),
    ]) {
        (*stb, *isb, *bdim) = (st, t.index_before(), dim);
    }

    // state after
    (*sta, *isa, *adim) = (State::Unknown, 0, 0);
    if let Some((st, dim, t)) = first([
        (State::In, 1, &s1.l_for, &s1.l_int),
        (State::In, 2, &s2.l_for, &s2.l_int),
        (State::In, 3, &s3.l_for, &s3.l_int),
        (State::Out, 3, &s3.l_rev, &s3.l_ext),
        (State::Out, 2, &s2.l_rev, &s2.l_ext),
        (State::Out, 1, &s1.l_rev, &s1.l_ext),
    ]) {
        (*sta, *isa, *adim) = (st, t.index_after(), dim);
    }
    Ok(true)
}
