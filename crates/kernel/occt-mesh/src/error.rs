// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Errors of this crate: where OCCT raises, and what is not ported.

use std::fmt;

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Error {
    Gp(String),
    Geom(String),
    Topo(String),
    Bnd(String),
    Adaptor(String),
    BRepBuilder2(String),
    Extrema2(String),
    /// Something below this crate is not ported.
    NotImplemented(String),
    OutOfRange(&'static str),
    Failure(&'static str),
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Error::Gp(s) => write!(f, "gp error: {s}"),
            Error::Geom(s) => write!(f, "geom error: {s}"),
            Error::Topo(s) => write!(f, "topo error: {s}"),
            Error::Bnd(s) => write!(f, "bnd error: {s}"),
            Error::Adaptor(s) => write!(f, "brepadaptor error: {s}"),
            Error::BRepBuilder2(s) => write!(f, "brepbuilder2 error: {s}"),
            Error::Extrema2(s) => write!(f, "extrema2 error: {s}"),
            Error::NotImplemented(s) => write!(f, "not ported: {s}"),
            Error::OutOfRange(s) => write!(f, "out of range: {s}"),
            Error::Failure(s) => write!(f, "mesh failure: {s}"),
        }
    }
}

impl std::error::Error for Error {}

/// An error of another crate. Each has its own words for what is not ported.
fn from_below(kind: fn(String) -> Error, e: impl fmt::Display) -> Error {
    let text = e.to_string();
    if ["NotImplemented", "not implemented", "not ported"].iter().any(|w| text.contains(w)) {
        return Error::NotImplemented(text);
    }
    kind(text)
}

impl From<occt_gp::Error> for Error {
    fn from(e: occt_gp::Error) -> Self {
        from_below(Error::Gp, e)
    }
}

impl From<occt_geom::Error> for Error {
    fn from(e: occt_geom::Error) -> Self {
        from_below(Error::Geom, e)
    }
}

impl From<occt_topo::Error> for Error {
    fn from(e: occt_topo::Error) -> Self {
        from_below(Error::Topo, e)
    }
}

impl From<occt_bnd::Error> for Error {
    fn from(e: occt_bnd::Error) -> Self {
        from_below(Error::Bnd, e)
    }
}

impl From<occt_bnd::bnd_box::VoidBox> for Error {
    fn from(_: occt_bnd::bnd_box::VoidBox) -> Self {
        Error::Failure("Bnd_Box is void")
    }
}

impl From<occt_brepadaptor::Error> for Error {
    fn from(e: occt_brepadaptor::Error) -> Self {
        from_below(Error::Adaptor, e)
    }
}

impl From<occt_brepbuilder2::Error> for Error {
    fn from(e: occt_brepbuilder2::Error) -> Self {
        from_below(Error::BRepBuilder2, e)
    }
}

impl From<occt_approx2::Error> for Error {
    fn from(e: occt_approx2::Error) -> Self {
        from_below(Error::Geom, e)
    }
}

impl From<occt_extrema::Error> for Error {
    fn from(e: occt_extrema::Error) -> Self {
        Error::Extrema2(e.to_string())
    }
}

impl From<occt_extrema2::Error> for Error {
    fn from(e: occt_extrema2::Error) -> Self {
        from_below(Error::Extrema2, e)
    }
}

pub type Result<T> = std::result::Result<T, Error>;
