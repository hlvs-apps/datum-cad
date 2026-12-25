// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_TKI.{hxx,cxx}`.

use std::collections::BTreeMap;

use super::{HInterference, Kind, ListOfInterference};
use crate::error::{Error, Result};

/// The kinds that have a place in the table, from `Point` to `Solid`.
const KINDS: [Kind; 9] = [
    Kind::Point,
    Kind::Curve,
    Kind::Surface,
    Kind::Vertex,
    Kind::Edge,
    Kind::Wire,
    Kind::Face,
    Kind::Shell,
    Kind::Solid,
];

/// Interferences sorted by the kind and index of their geometry or of their support.
///
/// It goes through the indices of a kind in ascending order. The C++ goes by the buckets of its hash map, that is by the
/// index modulo the number of buckets.
#[derive(Clone, Debug, Default)]
pub struct Tki {
    table: [BTreeMap<i32, ListOfInterference>; KINDS.len()],
    /// The kind and index the iteration stands at.
    at: Option<(Kind, i32)>,
}

fn place(k: Kind) -> Option<usize> {
    KINDS.iter().position(|&x| x == k)
}

impl Tki {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn clear(&mut self) {
        self.table = Default::default();
    }

    pub fn fill_on_geometry(&mut self, l: &[HInterference]) -> Result<()> {
        l.iter().try_for_each(|i| {
            let (gt, g, _, _) = i.get().gkgsks();
            self.add_interference(gt, g, i)
        })
    }

    pub fn fill_on_support(&mut self, l: &[HInterference]) -> Result<()> {
        l.iter().try_for_each(|i| {
            let (_, _, st, s) = i.get().gkgsks();
            self.add_interference(st, s, i)
        })
    }

    pub fn is_bound(&self, k: Kind, g: i32) -> bool {
        g > 0 && place(k).and_then(|p| self.table.get(p)).is_some_and(|m| m.contains_key(&g))
    }

    /// `Interferences(K, G)`: empty when there are none.
    pub fn interferences(&self, k: Kind, g: i32) -> &[HInterference] {
        place(k).and_then(|p| self.table.get(p)).and_then(|m| m.get(&g)).map_or(&[], Vec::as_slice)
    }

    /// `ChangeInterferences(K, G)`: `None` where the C++ hands out an empty list of its own.
    pub fn change_interferences(&mut self, k: Kind, g: i32) -> Option<&mut ListOfInterference> {
        place(k).and_then(|p| self.table.get_mut(p)).and_then(|m| m.get_mut(&g))
    }

    pub fn has_interferences(&self, k: Kind, g: i32) -> bool {
        !self.interferences(k, g).is_empty()
    }

    /// `Add(K, G)`: a place without interferences.
    pub fn add(&mut self, k: Kind, g: i32) -> Result<()> {
        self.entry(k, g).map(|_| ())
    }

    /// `Add(K, G, HI)`.
    pub fn add_interference(&mut self, k: Kind, g: i32, i: &HInterference) -> Result<()> {
        self.entry(k, g)?.push(i.clone());
        Ok(())
    }

    fn entry(&mut self, k: Kind, g: i32) -> Result<&mut ListOfInterference> {
        let m = place(k).filter(|_| g > 0).and_then(|p| self.table.get_mut(p));
        Ok(m.ok_or(Error::Program("TopOpeBRepDS_TKI : Add K G"))?.entry(g).or_default())
    }

    /// `Init()`: goes to the first kind and index that have interferences.
    pub fn init(&mut self) {
        self.at = self.first_from(0, 0);
    }

    pub fn more(&self) -> bool {
        self.at.is_some()
    }

    #[allow(clippy::should_implement_trait)]
    pub fn next(&mut self) {
        self.at = self.at.and_then(|(k, g)| place(k).and_then(|p| self.first_from(p, g)));
    }

    /// The first place with interferences after the index `g` of the kind at `p`.
    fn first_from(&self, p: usize, g: i32) -> Option<(Kind, i32)> {
        let after = |p: usize| if p == 0 { g } else { 0 };
        KINDS
            .iter()
            .zip(&self.table)
            .skip(p)
            .enumerate()
            .find_map(|(d, (&k, m))| m.iter().find(|(&i, l)| i > after(d) && !l.is_empty()).map(|(&i, _)| (k, i)))
    }

    /// `Value(K, G)`: the kind, the index and their interferences; `None` past the end.
    pub fn value(&self) -> Option<(Kind, i32, &[HInterference])> {
        self.at.map(|(k, g)| (k, g, self.interferences(k, g)))
    }
}
