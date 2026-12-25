// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_FilterEdgeInterferences.cxx`.

use std::rc::Rc;

use occt_topo::ShapeEnum;

use super::process_edge_interferences::{
    fun_order_ff_same_domain, fun_order_state_trans, fun_purge_ds_on_se, fun_resolve_e_unknown,
    fun_unkeep_e_interferences,
};
use crate::ds::{
    fun_reducedoublons, fun_select_trash_ainterference, fun_select_traun_kinterference, Filter, HDataStructure,
    HInterference,
};
use crate::error::Result;

/// `FUN_FilterEdge`, TopOpeBRepDS_FilterEdgeInterferences.cxx line 47.
fn fun_filter_edge(li: &mut Vec<HInterference>, hds: &Rc<HDataStructure>, six: i32) -> Result<()> {
    fun_order_ff_same_domain(li, hds, six);
    fun_order_state_trans(li, hds, six)?;
    fun_unkeep_e_interferences(li, hds.ds(), six)?;
    fun_reducedoublons(li, hds.ds(), six)
}

impl Filter<'_> {
    /// `TopOpeBRepDS_Filter::ProcessEdgeInterferences`, TopOpeBRepDS_FilterEdgeInterferences.cxx line 63.
    pub fn process_edge_interferences_of(&mut self, six: i32) -> Result<()> {
        let bds = self.hds.ds();
        let mut lall = bds.change_shape_interferences(six, |l| l.clone())?;

        // deleting faulty interferences attached to section edge EIX
        // I = (T(Ftrasha),G,Ftrasha), Ftrasha sdm with FancestorofEIX
        fun_purge_ds_on_se(&self.hds, six, &mut lall)?;
        let mut luu = Vec::new();
        fun_select_traun_kinterference(&mut lall, &mut luu)?;
        fun_resolve_e_unknown(&mut luu, bds, six)?;
        let mut lw = lall;
        lw.append(&mut luu);
        let (mut lf, mut le) = (Vec::new(), Vec::new());
        fun_select_trash_ainterference(&mut lw, ShapeEnum::Face, &mut lf)?;
        fun_select_trash_ainterference(&mut lw, ShapeEnum::Edge, &mut le)?;
        fun_filter_edge(&mut lf, &self.hds, six)?;
        fun_filter_edge(&mut le, &self.hds, six)?;

        lf.append(&mut le);
        bds.change_shape_interferences(six, |l| *l = lf)
    }
}
