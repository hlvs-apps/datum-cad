// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1995-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `ChFiDS_StripeMap.{hxx,lxx,cxx}`.

use occt_topo::{topods, IndexedDataMapOfShape, Vertex};

use super::HStripe;
use crate::error::{Error, Result};

/// The stripes that end at each vertex. Indices start at 1.
#[derive(Clone, Default)]
pub struct ChFiDSStripeMap {
    map: IndexedDataMapOfShape<Vec<HStripe>>,
}

impl ChFiDSStripeMap {
    pub fn new() -> Self {
        Self::default()
    }

    /// `Add(V, F)`.
    pub fn add(&mut self, v: &Vertex, f: &HStripe) {
        let i = self.map.add(v, Vec::new());
        self.map.change_from_index(i).push(f.clone());
    }

    pub fn extent(&self) -> i32 {
        self.map.extent() as i32
    }

    /// `FindFromKey(V)`, also `operator()(V)`.
    pub fn find_from_key(&self, v: &Vertex) -> Result<&[HStripe]> {
        self.map.seek(v).map(Vec::as_slice).ok_or(Error::NoSuchObject("ChFiDS_StripeMap::FindFromKey"))
    }

    fn index(&self, i: i32) -> Result<usize> {
        usize::try_from(i)
            .ok()
            .filter(|&i| i >= 1 && i <= self.map.extent())
            .ok_or(Error::OutOfRange("ChFiDS_StripeMap: no vertex with this index"))
    }

    /// `FindFromIndex(I)`, also `operator()(I)`.
    pub fn find_from_index(&self, i: i32) -> Result<&[HStripe]> {
        Ok(self.map.find_from_index(self.index(i)?))
    }

    /// `FindKey(I)`.
    pub fn find_key(&self, i: i32) -> Result<Vertex> {
        Ok(topods::vertex(self.map.find_key(self.index(i)?))?)
    }

    pub fn clear(&mut self) {
        self.map.clear();
    }
}
