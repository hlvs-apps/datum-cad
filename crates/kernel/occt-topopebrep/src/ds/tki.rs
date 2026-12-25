// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_TKI.{hxx,cxx}`. `DumpTKIIterator` prints and is left out.

use super::{HInterference, Kind, ListOfInterference};
use crate::error::{Error, Result};
use crate::maps::DataMapOfInteger;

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
#[derive(Clone, Debug, Default)]
pub struct Tki {
    table: [DataMapOfInteger<ListOfInterference>; KINDS.len()],
    /// The kind and index the iteration stands at.
    at: Option<(Kind, i32)>,
}

/// `KindToTableIndex`: `None` where `IsValidK` is false.
fn table_index(k: Kind) -> Option<usize> {
    KINDS.iter().position(|&x| x == k)
}

impl Tki {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn clear(&mut self) {
        self.table.iter_mut().for_each(DataMapOfInteger::clear);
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

    fn map(&self, k: Kind) -> Option<&DataMapOfInteger<ListOfInterference>> {
        table_index(k).and_then(|p| self.table.get(p))
    }

    pub fn is_bound(&self, k: Kind, g: i32) -> bool {
        g > 0 && self.map(k).is_some_and(|m| m.is_bound(g))
    }

    /// `Interferences(K, G)`: empty when there are none.
    pub fn interferences(&self, k: Kind, g: i32) -> &[HInterference] {
        self.map(k).and_then(|m| m.seek(g)).map_or(&[], Vec::as_slice)
    }

    /// `ChangeInterferences(K, G)`: `None` where the C++ hands out an empty list of its own.
    pub fn change_interferences(&mut self, k: Kind, g: i32) -> Option<&mut ListOfInterference> {
        table_index(k).and_then(|p| self.table.get_mut(p)).and_then(|m| m.change_seek(g))
    }

    pub fn has_interferences(&self, k: Kind, g: i32) -> bool {
        !self.interferences(k, g).is_empty()
    }

    /// `Add(K, G)`: a place without interferences.
    pub fn add(&mut self, k: Kind, g: i32) -> Result<()> {
        let m = table_index(k).filter(|_| g > 0).and_then(|p| self.table.get_mut(p));
        let m = m.ok_or(Error::Program("TopOpeBRepDS_TKI : Add K G"))?;
        if !m.is_bound(g) {
            m.bind(g, Vec::new());
        }
        Ok(())
    }

    /// `Add(K, G, HI)`.
    pub fn add_interference(&mut self, k: Kind, g: i32, i: &HInterference) -> Result<()> {
        self.add(k, g)?;
        if let Some(l) = self.change_interferences(k, g) {
            l.push(i.clone());
        }
        Ok(())
    }

    /// `Init()`: goes to the first kind and index that have interferences.
    pub fn init(&mut self) {
        self.at = self.find(0, None);
    }

    pub fn more(&self) -> bool {
        self.at.is_some()
    }

    #[allow(clippy::should_implement_trait)]
    pub fn next(&mut self) {
        self.at = self.at.and_then(|(k, g)| table_index(k).and_then(|p| self.find(p, Some(g))));
    }

    /// `Find()`: the first place with interferences after the index `g` of the kind at `p`.
    fn find(&self, p: usize, g: Option<i32>) -> Option<(Kind, i32)> {
        let mut after = g;
        for (&k, m) in KINDS.iter().zip(&self.table).skip(p) {
            while let Some(g) = m.key_after(after) {
                occt_parallel::tick();
                if m.seek(g).is_some_and(|l| !l.is_empty()) {
                    return Some((k, g));
                }
                after = Some(g);
            }
            after = None;
        }
        None
    }

    /// `Value(K, G)`: the kind, the index and their interferences; `None` past the end. To change them, take
    /// `change_interferences(K, G)`.
    pub fn value(&self) -> Option<(Kind, i32, &[HInterference])> {
        self.at.map(|(k, g)| (k, g, self.interferences(k, g)))
    }

    /// The kinds and indices with interferences, in the order of the iteration: what a loop from `Init()` to the last
    /// `Next()` sees while nothing is added.
    pub fn places(&self) -> Vec<(Kind, i32)> {
        KINDS
            .iter()
            .zip(&self.table)
            .flat_map(|(&k, m)| m.iter().filter(|(_, l)| !l.is_empty()).map(move |(g, _)| (k, g)))
            .collect()
    }
}
