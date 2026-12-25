// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Error and alert types for `occt-bop`.
//!
//! Port of alerts used by OCCT 8.0.2 `ModelingAlgorithms/TKBO/BOPAlgo/BOPAlgo_Alerts.hxx`.
//! Licensed under LGPL-2.1-only WITH OCCT-exception-1.0.

pub use occt_bopds::{Alert as BopAlert, AlertKind as BopAlertKind, Report as BopReport};

/// Errors returned by fallible helpers in `occt-bop`.
#[derive(Debug, Clone)]
pub enum Error {
    Topo(occt_topo::Error),
    Bopds(occt_bopds::Error),
    IntTools(occt_inttools::Error),
    Classify(occt_classify::Error),
    Geom(occt_geom::Error),
    BRepAdaptor(occt_brepadaptor::Error),
    BRepBuilder(occt_brepbuilder::Error),
    BRepBuilder2(occt_brepbuilder2::Error),
    ShapeUpgrade(occt_shapeupgrade::Error),
    Extrema(occt_extrema::Error),
    Extrema2(occt_extrema2::Error),
    Check(occt_check::Error),
    Gp(occt_gp::Error),
    InvalidInput(&'static str),
    Failed(&'static str),
    /// The named C++ function is not ported.
    NotImplemented(&'static str),
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Error::Topo(e) => write!(f, "topo: {e}"),
            Error::Bopds(e) => write!(f, "bopds: {e}"),
            Error::IntTools(e) => write!(f, "inttools: {e}"),
            Error::Classify(e) => write!(f, "classify: {e}"),
            Error::Geom(e) => write!(f, "geom: {e}"),
            Error::BRepAdaptor(e) => write!(f, "brepadaptor: {e}"),
            Error::BRepBuilder(e) => write!(f, "brepbuilder: {e}"),
            Error::BRepBuilder2(e) => write!(f, "brepbuilder2: {e}"),
            Error::ShapeUpgrade(e) => write!(f, "shapeupgrade: {e}"),
            Error::Extrema(e) => write!(f, "extrema: {e}"),
            Error::Extrema2(e) => write!(f, "extrema: {e}"),
            Error::Check(e) => write!(f, "check: {e}"),
            Error::Gp(e) => write!(f, "gp: {e}"),
            Error::InvalidInput(msg) => write!(f, "invalid input: {msg}"),
            Error::Failed(msg) => write!(f, "failed: {msg}"),
            Error::NotImplemented(msg) => write!(f, "not implemented: {msg}"),
        }
    }
}

impl std::error::Error for Error {}

impl From<occt_topo::Error> for Error {
    fn from(e: occt_topo::Error) -> Self {
        Error::Topo(e)
    }
}
impl From<occt_bopds::Error> for Error {
    fn from(e: occt_bopds::Error) -> Self {
        Error::Bopds(e)
    }
}
impl From<occt_bnd::Error> for Error {
    fn from(e: occt_bnd::Error) -> Self {
        Error::Bopds(e.into())
    }
}
impl From<occt_int2d::Error> for Error {
    fn from(e: occt_int2d::Error) -> Self {
        Error::Bopds(e.into())
    }
}
impl From<occt_inttools::Error> for Error {
    fn from(e: occt_inttools::Error) -> Self {
        Error::IntTools(e)
    }
}
impl From<occt_classify::Error> for Error {
    fn from(e: occt_classify::Error) -> Self {
        Error::Classify(e)
    }
}
impl From<occt_geom::Error> for Error {
    fn from(e: occt_geom::Error) -> Self {
        Error::Geom(e)
    }
}
impl From<occt_brepadaptor::Error> for Error {
    fn from(e: occt_brepadaptor::Error) -> Self {
        Error::BRepAdaptor(e)
    }
}
impl From<occt_brepbuilder::Error> for Error {
    fn from(e: occt_brepbuilder::Error) -> Self {
        Error::BRepBuilder(e)
    }
}
impl From<occt_brepbuilder2::Error> for Error {
    fn from(e: occt_brepbuilder2::Error) -> Self {
        Error::BRepBuilder2(e)
    }
}
impl From<occt_shapeupgrade::Error> for Error {
    fn from(e: occt_shapeupgrade::Error) -> Self {
        Error::ShapeUpgrade(e)
    }
}
impl From<occt_gp::Error> for Error {
    fn from(e: occt_gp::Error) -> Self {
        Error::Gp(e)
    }
}
impl From<occt_extrema::Error> for Error {
    fn from(e: occt_extrema::Error) -> Self {
        Error::Extrema(e)
    }
}

impl From<occt_extrema2::Error> for Error {
    fn from(e: occt_extrema2::Error) -> Self {
        Error::Extrema2(e)
    }
}
impl From<occt_check::Error> for Error {
    fn from(e: occt_check::Error) -> Self {
        Error::Check(e)
    }
}

pub type Result<T> = std::result::Result<T, Error>;
