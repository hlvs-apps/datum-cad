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
    /// An exception from Geom / GeomAdaptor.
    Geom(occt_geom::Error),
    /// An exception from gp.
    Gp(occt_gp::Error),
    /// An exception from TopoDS / BRep.
    Topo(occt_topo::Error),
    /// An exception from Bnd / BRepTools::UVBounds.
    Bnd(occt_bnd::Error),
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

/// For the algorithms of TKGeomBase that work on these adaptors.
impl From<Error> for occt_extrema::Error {
    fn from(e: Error) -> Self {
        use occt_extrema::Error as X;
        match e {
            Error::NullObject(m) | Error::NoSuchObject(m) => X::NoSuchObject(m),
            Error::NotImplemented(m) => X::NotImplemented(m),
            Error::Domain(m) => X::Domain(m),
            Error::OutOfRange(m) => X::OutOfRange(m),
            Error::Construction(m) => X::Construction(m),
            Error::Failure(m) => X::NotDone(m),
            Error::Geom(e) => X::Geom(e),
            Error::Gp(e) => X::Gp(e),
            Error::Topo(_) => X::NotDone("adaptor: TopoDS / BRep"),
            Error::Bnd(_) => X::NotDone("adaptor: Bnd / BRepTools::UVBounds"),
        }
    }
}

pub type Result<T> = std::result::Result<T, Error>;
