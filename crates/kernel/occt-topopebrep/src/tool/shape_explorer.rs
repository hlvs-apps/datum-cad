// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepTool_ShapeExplorer.hxx`.

use std::ops::Deref;

use occt_topo::{Explorer, Shape, ShapeEnum};

/// A `TopExp_Explorer` that counts.
#[derive(Default)]
pub struct ShapeExplorer {
    explorer: Explorer,
    index: i32,
}

impl Deref for ShapeExplorer {
    type Target = Explorer;
    fn deref(&self) -> &Explorer {
        &self.explorer
    }
}

impl ShapeExplorer {
    /// `TopOpeBRepTool_ShapeExplorer(S, ToFind, ToAvoid = TopAbs_SHAPE)`.
    pub fn new(s: &Shape, to_find: ShapeEnum, to_avoid: ShapeEnum) -> Self {
        let mut e = Self::default();
        e.init(s, to_find, to_avoid);
        e
    }

    /// `Init(S, ToFind, ToAvoid = TopAbs_SHAPE)`.
    pub fn init(&mut self, s: &Shape, to_find: ShapeEnum, to_avoid: ShapeEnum) {
        self.explorer.init(s, to_find, to_avoid);
        self.index = i32::from(self.explorer.more());
    }

    #[allow(clippy::should_implement_trait)]
    pub fn next(&mut self) {
        if self.explorer.more() {
            self.index += 1;
        }
        self.explorer.next();
    }

    pub fn index(&self) -> i32 {
        self.index
    }
}
