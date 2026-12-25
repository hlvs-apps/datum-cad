// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_FilterFaceInterferences.cxx`.

use occt_topo::ShapeEnum;

use crate::ds::{
    fun_reducedoublons, fun_resolve_funknown, fun_select_g_kinterference, fun_select_s_kinterference,
    fun_select_trash_ainterference, fun_select_traun_kinterference, DataMapOfShapeListOfShapeOn1State, Filter, Kind,
};
use crate::error::Result;

impl Filter<'_> {
    /// `TopOpeBRepDS_Filter::ProcessFaceInterferences`, TopOpeBRepDS_FilterFaceInterferences.cxx line 37.
    pub fn process_face_interferences_of(&mut self, six: i32, m_esp: &DataMapOfShapeListOfShapeOn1State) -> Result<()> {
        let hds = self.hds.clone();
        let bds = hds.ds();
        let mut li = bds.change_shape_interferences(six, |l| l.clone())?;
        fun_reducedoublons(&mut li, bds, six)?;
        bds.change_shape_interferences(six, |l| l.clone_from(&li))?;

        let mut lall = li;
        let mut luu = Vec::new();
        fun_select_traun_kinterference(&mut lall, &mut luu)?;
        fun_resolve_funknown(&mut luu, bds, six, m_esp, self.p_shape_classif.as_deref_mut())?;
        let mut lw = lall;
        lw.append(&mut luu);

        let (mut lf, mut lfe, mut lfef, mut le) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
        fun_select_trash_ainterference(&mut lw, ShapeEnum::Face, &mut lf)?;
        fun_select_g_kinterference(&mut lf, Kind::Edge, &mut lfe)?;
        fun_select_s_kinterference(&mut lfe, Kind::Face, &mut lfef)?;
        fun_select_trash_ainterference(&mut lw, ShapeEnum::Edge, &mut le)?;

        lf.append(&mut lfe);
        lf.append(&mut lfef);
        lf.append(&mut le);
        bds.change_shape_interferences(six, |l| *l = lf)
    }
}
