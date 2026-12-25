// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_Kind.hxx`.

/// The kinds of geometry and topology that the data structure holds.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum Kind {
    Point = 0,
    Curve = 1,
    Surface = 2,
    Vertex = 3,
    Edge = 4,
    Wire = 5,
    Face = 6,
    Shell = 7,
    Solid = 8,
    CompSolid = 9,
    Compound = 10,
    Unknown = 11,
}
