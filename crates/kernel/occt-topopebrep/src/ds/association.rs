// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_Association.{hxx,cxx}`.

use std::collections::HashMap;

use crate::ds::HInterference;

/// Which interferences belong together, for the `GapFiller`.
#[derive(Clone, Debug, Default)]
pub struct Association {
    /// Keyed by the object, which its entry keeps alive.
    map: HashMap<usize, (HInterference, Vec<HInterference>)>,
}

fn contains(li: &[HInterference], i: &HInterference) -> bool {
    li.iter().any(|x| i.get().has_same_geometry(&x.get()))
}

impl Association {
    pub fn new() -> Self {
        Self::default()
    }

    /// `Associate(I, K)`, TopOpeBRepDS_Association.cxx line 44: both ways.
    pub fn associate(&mut self, i: &HInterference, k: &HInterference) {
        for (a, b) in [(i, k), (k, i)] {
            match self.map.get_mut(&a.id()) {
                None => {
                    self.map.insert(a.id(), (a.clone(), vec![b.clone()]));
                }
                Some((_, l)) if !contains(l, b) => l.push(b.clone()),
                Some(_) => {}
            }
        }
    }

    /// `Associate(I, LI)`, TopOpeBRepDS_Association.cxx line 71.
    pub fn associate_list(&mut self, i: &HInterference, li: &[HInterference]) {
        li.iter().for_each(|k| self.associate(i, k));
    }

    pub fn has_association(&self, i: &HInterference) -> bool {
        self.map.contains_key(&i.id())
    }

    /// `Associated(I)`: empty when there are none.
    pub fn associated(&self, i: &HInterference) -> &[HInterference] {
        self.map.get(&i.id()).map_or(&[], |(_, l)| l.as_slice())
    }

    pub fn are_associated(&self, i: &HInterference, k: &HInterference) -> bool {
        contains(self.associated(i), k)
    }
}
