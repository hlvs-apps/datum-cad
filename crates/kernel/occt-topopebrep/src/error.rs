// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! Errors of `occt-topopebrep`: the C++ exceptions, and what is not ported.

use std::fmt;

/// Result of the functions of this crate.
pub type Result<T> = std::result::Result<T, Error>;

/// A C++ exception, or `NotImplemented` with the name of the C++ function.
#[derive(Clone, Debug, PartialEq)]
pub enum Error {
    /// `Standard_ProgramError`.
    Program(&'static str),
    /// `Standard_OutOfRange`.
    OutOfRange(&'static str),
    /// `Standard_NoSuchObject`.
    NoSuchObject(&'static str),
    /// `Standard_DomainError`.
    Domain(&'static str),
    /// `Standard_ConstructionError`.
    Construction(&'static str),
    /// `Standard_NullObject`.
    NullObject(&'static str),
    /// `Standard_Failure` and `StdFail_NotDone`.
    Failure(&'static str),
    /// The C++ function has no port.
    NotImplemented(&'static str),
    /// An error of a crate below, in words.
    Below(String),
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Error::Program(s) => write!(f, "ProgramError: {s}"),
            Error::OutOfRange(s) => write!(f, "OutOfRange: {s}"),
            Error::NoSuchObject(s) => write!(f, "NoSuchObject: {s}"),
            Error::Domain(s) => write!(f, "DomainError: {s}"),
            Error::Construction(s) => write!(f, "ConstructionError: {s}"),
            Error::NullObject(s) => write!(f, "NullObject: {s}"),
            Error::Failure(s) => write!(f, "Failure: {s}"),
            Error::NotImplemented(s) => write!(f, "NotImplemented: {s}"),
            Error::Below(s) => f.write_str(s),
        }
    }
}

impl std::error::Error for Error {}

macro_rules! from_below {
    ($($crate_name:ident),*) => {$(
        impl From<$crate_name::Error> for Error {
            fn from(e: $crate_name::Error) -> Self {
                Error::Below(e.to_string())
            }
        }
    )*};
}

from_below!(
    occt_gp,
    occt_geom,
    occt_bnd,
    occt_topo,
    occt_brepadaptor,
    occt_brepbuilder,
    occt_brepbuilder2,
    occt_extrema,
    occt_extrema2,
    occt_classify,
    occt_check,
    occt_approx,
    occt_approx2,
    occt_projapprox,
    occt_gce,
    occt_geomint
);
