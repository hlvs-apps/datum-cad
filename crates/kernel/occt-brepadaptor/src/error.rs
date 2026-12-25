// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! OCCT exceptions raised by the adaptors, as `Err` values.

/// An OCCT exception. Each variant is the exception class; the string names the place that raises it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// Standard_NullObject (e.g. "BRepAdaptor_Curve::No geometry").
    NullObject(&'static str),
    /// Standard_NoSuchObject (asking a line adaptor for its circle, ...).
    NoSuchObject(&'static str),
    /// Standard_NotImplemented.
    NotImplemented(&'static str),
    /// Standard_DomainError.
    Domain(&'static str),
    /// Standard_OutOfRange.
    OutOfRange(&'static str),
    /// Standard_ConstructionError.
    Construction(&'static str),
    /// Standard_Failure.
    Failure(&'static str),
    /// StdFail_NotDone: the result of an algorithm that did not succeed.
    NotDone(&'static str),
    /// An exception from Geom / GeomAdaptor.
    Geom(occt_geom::Error),
    /// An exception from gp.
    Gp(occt_gp::Error),
    /// An exception from math.
    Math(occt_math::Error),
    /// An exception from TopoDS / BRep.
    Topo(occt_topo::Error),
    /// An exception from Bnd / BRepTools::UVBounds.
    Bnd(occt_bnd::Error),
    /// An exception from Extrema.
    Extrema(occt_extrema::Error),
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{self:?}")
    }
}
impl std::error::Error for Error {}

impl From<occt_geom::Error> for Error {
    fn from(e: occt_geom::Error) -> Self {
        Error::Geom(e)
    }
}
impl From<occt_gp::Error> for Error {
    fn from(e: occt_gp::Error) -> Self {
        Error::Gp(e)
    }
}
impl From<occt_math::Error> for Error {
    fn from(e: occt_math::Error) -> Self {
        Error::Math(e)
    }
}
impl From<occt_extrema::Error> for Error {
    fn from(e: occt_extrema::Error) -> Self {
        Error::Extrema(e)
    }
}
impl From<occt_topo::Error> for Error {
    fn from(e: occt_topo::Error) -> Self {
        Error::Topo(e)
    }
}
impl From<occt_bnd::Error> for Error {
    fn from(e: occt_bnd::Error) -> Self {
        Error::Bnd(e)
    }
}

pub type Result<T> = std::result::Result<T, Error>;
