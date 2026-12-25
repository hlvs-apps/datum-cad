// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1995-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! Error types for `occt-fillet`.

use std::fmt;

/// Result type for `occt-fillet` operations.
pub type Result<T> = std::result::Result<T, Error>;

/// Errors returned by `BRepBlend`, `ChFi3d`, and `BRepFilletAPI` operations.
#[derive(Clone, Debug)]
pub enum Error {
    Domain(&'static str),
    Construction(&'static str),
    OutOfRange(&'static str),
    NoSuchObject(&'static str),
    NotImplemented(&'static str),
    NotDone(&'static str),
    RadiusTooBig(&'static str),
    Message(String),
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Error::Domain(s) => write!(f, "DomainError: {s}"),
            Error::Construction(s) => write!(f, "ConstructionError: {s}"),
            Error::OutOfRange(s) => write!(f, "OutOfRange: {s}"),
            Error::NoSuchObject(s) => write!(f, "NoSuchObject: {s}"),
            Error::NotImplemented(s) => write!(f, "NotImplemented: {s}"),
            Error::NotDone(s) => write!(f, "NotDone: {s}"),
            Error::RadiusTooBig(s) => write!(f, "RadiusTooBig: {s}"),
            Error::Message(s) => f.write_str(s),
        }
    }
}

impl std::error::Error for Error {}

impl From<occt_gp::Error> for Error {
    fn from(e: occt_gp::Error) -> Self {
        Error::Message(e.to_string())
    }
}

impl From<occt_math::Error> for Error {
    fn from(e: occt_math::Error) -> Self {
        Error::Message(e.to_string())
    }
}

impl From<occt_geom::Error> for Error {
    fn from(e: occt_geom::Error) -> Self {
        Error::Message(e.to_string())
    }
}

impl From<occt_topo::Error> for Error {
    fn from(e: occt_topo::Error) -> Self {
        Error::Message(e.to_string())
    }
}

impl From<occt_brepadaptor::Error> for Error {
    fn from(e: occt_brepadaptor::Error) -> Self {
        Error::Message(e.to_string())
    }
}

impl From<occt_brepbuilder::Error> for Error {
    fn from(e: occt_brepbuilder::Error) -> Self {
        Error::Message(e.to_string())
    }
}

impl From<occt_blend::Error> for Error {
    fn from(e: occt_blend::Error) -> Self {
        match e {
            occt_blend::Error::NotImplemented(s) => Error::NotImplemented(s),
            e => Error::Message(e.to_string()),
        }
    }
}

impl From<occt_geomfill::Error> for Error {
    fn from(e: occt_geomfill::Error) -> Self {
        match e {
            occt_geomfill::Error::NotImplemented(s) => Error::NotImplemented(s),
            e => Error::Message(e.to_string()),
        }
    }
}

impl From<occt_topopebrep::Error> for Error {
    fn from(e: occt_topopebrep::Error) -> Self {
        match e {
            occt_topopebrep::Error::NotImplemented(s) => Error::NotImplemented(s),
            e => Error::Message(e.to_string()),
        }
    }
}

impl From<occt_bop::Error> for Error {
    fn from(e: occt_bop::Error) -> Self {
        Error::Message(e.to_string())
    }
}

impl From<occt_sewing::Error> for Error {
    fn from(e: occt_sewing::Error) -> Self {
        Error::Message(e.to_string())
    }
}

/// Error kinds that have a variant for what is not ported.
macro_rules! keep_not_implemented {
    ($($t:path),* $(,)?) => {
        $(impl From<$t> for Error {
            fn from(e: $t) -> Self {
                use $t as E;
                match e {
                    E::NotImplemented(s) => Error::NotImplemented(s),
                    e => Error::Message(format!("{e:?}")),
                }
            }
        })*
    };
}

keep_not_implemented!(
    occt_check::Error,
    occt_shapefix::Error,
    occt_brepalgo::Error,
    occt_extrema::Error,
    occt_extrema2::Error,
    occt_brepbuilder2::Error,
    occt_int2d::Error,
    occt_approx::Error,
    occt_intss::Error,
    occt_classify::Error,
    occt_inttools::Error,
    occt_geomplate::Error,
);

/// Error kinds that say themselves whether something below them is not ported.
macro_rules! ask_not_implemented {
    ($($t:path),* $(,)?) => {
        $(impl From<$t> for Error {
            fn from(e: $t) -> Self {
                if e.is_not_implemented() {
                    Error::NotImplemented(stringify!($t))
                } else {
                    Error::Message(format!("{e:?}"))
                }
            }
        })*
    };
}

ask_not_implemented!(occt_approx2::Error, occt_projapprox::Error, occt_geomint::Error);

impl From<occt_bnd::bnd_box::VoidBox> for Error {
    fn from(_: occt_bnd::bnd_box::VoidBox) -> Self {
        Error::Construction("Bnd_Box is void")
    }
}

impl From<occt_faircurve::Error> for Error {
    fn from(e: occt_faircurve::Error) -> Self {
        Error::Message(e.to_string())
    }
}

impl From<occt_bnd::Error> for Error {
    fn from(e: occt_bnd::Error) -> Self {
        Error::Message(format!("{e:?}"))
    }
}

impl From<occt_intana::Error> for Error {
    fn from(e: occt_intana::Error) -> Self {
        Error::Message(format!("{e:?}"))
    }
}
