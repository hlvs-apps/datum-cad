// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! Maps keyed by shapes with `TopoDS_Shape::IsEqual`, orientation included: `NCollection_IndexedMap<TopoDS_Shape>`
//! and `NCollection_IndexedDataMap<TopoDS_Shape, V>` without `TopTools_ShapeMapHasher`. The maps that leave the
//! orientation out are in `occt_topo`.

use std::collections::HashMap;

use occt_topo::Shape;

/// `NCollection_IndexedMap<TopoDS_Shape>`: indices start at 1 and follow the order of insertion.
#[derive(Clone, Debug, Default)]
pub struct IndexedMapOfOrientedShape {
    keys: Vec<Shape>,
    table: HashMap<u64, Vec<usize>>,
}

impl IndexedMapOfOrientedShape {
    pub fn new() -> Self {
        Self::default()
    }

    /// `Add`: the index of the key, new or not.
    pub fn add(&mut self, k: &Shape) -> i32 {
        let i = self.find_index(k);
        if i != 0 {
            return i;
        }
        self.keys.push(k.clone());
        self.table.entry(k.hash_code()).or_default().push(self.keys.len());
        self.keys.len() as i32
    }

    /// `FindIndex`: 0 when the key is not there.
    pub fn find_index(&self, k: &Shape) -> i32 {
        self.table
            .get(&k.hash_code())
            .and_then(|l| l.iter().find(|&&i| self.keys.get(i - 1).is_some_and(|s| s.is_equal(k))))
            .map_or(0, |&i| i as i32)
    }

    pub fn contains(&self, k: &Shape) -> bool {
        self.find_index(k) != 0
    }

    /// `FindKey`.
    pub fn find_key(&self, i: i32) -> Option<&Shape> {
        usize::try_from(i).ok().and_then(|i| i.checked_sub(1)).and_then(|i| self.keys.get(i))
    }

    pub fn extent(&self) -> i32 {
        self.keys.len() as i32
    }

    pub fn is_empty(&self) -> bool {
        self.keys.is_empty()
    }

    pub fn clear(&mut self) {
        self.keys.clear();
        self.table.clear();
    }

    pub fn iter(&self) -> std::slice::Iter<'_, Shape> {
        self.keys.iter()
    }
}
