// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepBuild_BlockIterator.{hxx,lxx,cxx}`.

/// Goes through the indices of a block of elements.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BlockIterator {
    lower: i32,
    upper: i32,
    value: i32,
}

impl Default for BlockIterator {
    /// `TopOpeBRepBuild_BlockIterator()`: past the end.
    fn default() -> Self {
        Self { lower: 0, upper: 0, value: 1 }
    }
}

impl BlockIterator {
    /// `TopOpeBRepBuild_BlockIterator(Lower, Upper)`.
    pub fn new(lower: i32, upper: i32) -> Self {
        Self { lower, upper, value: lower }
    }

    pub fn initialize(&mut self) {
        self.value = self.lower;
    }

    pub fn more(&self) -> bool {
        self.value <= self.upper
    }

    #[allow(clippy::should_implement_trait)]
    pub fn next(&mut self) {
        self.value += 1;
    }

    pub fn value(&self) -> i32 {
        self.value
    }

    pub fn extent(&self) -> i32 {
        if self.lower != 0 {
            self.upper - self.lower + 1
        } else {
            0
        }
    }
}
