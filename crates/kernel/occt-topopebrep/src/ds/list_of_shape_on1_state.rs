// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_ListOfShapeOn1State.{hxx,cxx}`.

use occt_topo::{IndexedDataMapOfShape, Shape};

/// `NCollection_DataMap<TopoDS_Shape, TopOpeBRepDS_ListOfShapeOn1State, TopTools_ShapeMapHasher>`, which goes through
/// its entries in the order of insertion: the C++ follows a hash of addresses.
pub type DataMapOfShapeListOfShapeOn1State = IndexedDataMapOfShape<ListOfShapeOn1State>;

/// The parts of a shape with one state, and whether the shape was split for it.
#[derive(Clone, Debug, Default)]
pub struct ListOfShapeOn1State {
    list: Vec<Shape>,
    splits: i32,
}

impl ListOfShapeOn1State {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn list_on_state(&self) -> &Vec<Shape> {
        &self.list
    }

    pub fn change_list_on_state(&mut self) -> &mut Vec<Shape> {
        &mut self.list
    }

    pub fn is_split(&self) -> bool {
        self.splits & 1 != 0
    }

    /// `Split(B = true)`.
    pub fn split(&mut self, b: bool) {
        if b {
            self.splits |= 1;
        } else {
            self.splits &= !1;
        }
    }

    pub fn clear(&mut self) {
        self.list.clear();
        self.splits = 0;
    }
}
