// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `ChFi3d_FilletShape.hxx`.

/// `ChFi3d_FilletShape`: how the section of a fillet is made.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum FilletShape {
    /// The usual NURBS form of a circle.
    #[default]
    Rational,
    /// A NURBS form of a circle whose parameter is that of the circle.
    QuasiAngular,
    /// A polynomial near the circle.
    Polynomial,
}
