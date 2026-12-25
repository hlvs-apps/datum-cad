// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `FilletSurf`: the surfaces of a fillet of constant radius, without a new shape.

// For the functions that are not ported yet.
#![allow(dead_code, unused_variables)]

mod builder;
mod internal_builder;

pub use builder::FilletSurfBuilder;
pub use internal_builder::InternalBuilder;

/// `FilletSurf_ErrorTypeStatus`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ErrorTypeStatus {
    EmptyList,
    EdgeNotG1,
    FacesNotG1,
    EdgeNotOnShape,
    NotSharpEdge,
    PbFilletCompute,
}

/// `FilletSurf_StatusDone`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StatusDone {
    IsOk,
    IsNotOk,
    IsPartial,
}

/// `FilletSurf_StatusType`: where a section at the end of the fillet lies.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StatusType {
    TwoExtremityOnEdge,
    OneExtremityOnEdge,
    NoExtremityOnEdge,
}
