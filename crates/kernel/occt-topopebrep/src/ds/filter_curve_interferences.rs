// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_FilterCurveInterferences.cxx`.

use occt_topo::State;

use crate::ds::{Filter, HInterference, Kind};

impl Filter<'_> {
    /// `TopOpeBRepDS_Filter::ProcessCurveInterferences`, TopOpeBRepDS_FilterCurveInterferences.cxx line 22: of the
    /// interferences at one vertex, one of each orientation stays.
    pub fn process_curve_interferences_of(&mut self, cix: i32) {
        self.hds.ds().change_curve_interferences(cix, |li| {
            let key = |i: &HInterference| {
                let i = i.get();
                (i.geometry_type(), i.geometry(), i.transition().orientation(State::In))
            };
            let mut it1 = 0;
            while let Some(k1) = li.get(it1).map(key) {
                occt_parallel::tick();
                if k1.0 == Kind::Vertex {
                    let mut n = 0;
                    li.retain(|i| {
                        n += 1;
                        n <= it1 + 1 || key(i) != k1
                    });
                }
                it1 += 1;
            }
        });
    }
}
