// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_GeometryData.{hxx,cxx}`.

use super::{HInterference, ListOfInterference};

/// The interferences of a geometry.
#[derive(Clone, Debug, Default)]
pub struct GeometryData {
    interferences: ListOfInterference,
}

impl GeometryData {
    pub fn new() -> Self {
        Self::default()
    }

    /// `Assign`: a list of its own with the same interferences.
    pub fn assign(&mut self, other: &GeometryData) {
        self.interferences = other.interferences.clone();
    }

    pub fn interferences(&self) -> &ListOfInterference {
        &self.interferences
    }

    pub fn change_interferences(&mut self) -> &mut ListOfInterference {
        &mut self.interferences
    }

    pub fn add_interference(&mut self, i: HInterference) {
        self.interferences.push(i);
    }
}
