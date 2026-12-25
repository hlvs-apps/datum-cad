// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_SurfaceData.{hxx,cxx}`.

use super::{GeometryData, Surface};

/// A surface of the data structure and its interferences.
#[derive(Clone, Debug, Default)]
pub struct SurfaceData {
    pub(crate) geometry: GeometryData,
    pub(crate) surface: Surface,
}

impl SurfaceData {
    /// `TopOpeBRepDS_SurfaceData(S)`.
    pub fn new(s: Surface) -> Self {
        Self { geometry: GeometryData::new(), surface: s }
    }
}
