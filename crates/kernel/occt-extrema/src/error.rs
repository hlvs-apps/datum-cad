// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! OCCT exceptions raised by Extrema / ProjLib / GeomAPI, as a plain error enum.

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// StdFail_NotDone
    NotDone(&'static str),
    /// Standard_OutOfRange
    OutOfRange(&'static str),
    /// Standard_NoSuchObject
    NoSuchObject(&'static str),
    /// Standard_NotImplemented, or a branch of OCCT that this port does not have yet (approximation, ...)
    NotImplemented(&'static str),
    /// Standard_DomainError
    Domain(&'static str),
    /// Standard_ConstructionError
    Construction(&'static str),
    /// Standard_TypeMismatch
    TypeMismatch(&'static str),
    Gp(occt_gp::Error),
    Geom(occt_geom::Error),
    Math(occt_math::Error),
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Error::NotDone(m) => write!(f, "StdFail_NotDone: {m}"),
            Error::OutOfRange(m) => write!(f, "Standard_OutOfRange: {m}"),
            Error::NoSuchObject(m) => write!(f, "Standard_NoSuchObject: {m}"),
            Error::NotImplemented(m) => write!(f, "Standard_NotImplemented: {m}"),
            Error::Domain(m) => write!(f, "Standard_DomainError: {m}"),
            Error::Construction(m) => write!(f, "Standard_ConstructionError: {m}"),
            Error::TypeMismatch(m) => write!(f, "Standard_TypeMismatch: {m}"),
            Error::Gp(e) => write!(f, "{e}"),
            Error::Geom(e) => write!(f, "{e}"),
            Error::Math(e) => write!(f, "{e:?}"),
        }
    }
}

impl std::error::Error for Error {}

impl From<occt_gp::Error> for Error {
    fn from(e: occt_gp::Error) -> Self {
        Error::Gp(e)
    }
}
impl From<occt_geom::Error> for Error {
    fn from(e: occt_geom::Error) -> Self {
        Error::Geom(e)
    }
}
impl From<occt_math::Error> for Error {
    fn from(e: occt_math::Error) -> Self {
        Error::Math(e)
    }
}

impl From<occt_approx::Error> for Error {
    fn from(e: occt_approx::Error) -> Self {
        use occt_approx::Error as E;
        match e {
            E::NotDone(m) => Error::NotDone(m),
            E::Construction(m) => Error::Construction(m),
            E::OutOfRange(m) => Error::OutOfRange(m),
            E::Domain(m) => Error::Domain(m),
            E::NoSuchObject(m) => Error::NoSuchObject(m),
            E::NotImplemented(m) => Error::NotImplemented(m),
            E::Dimension(m) => Error::Geom(occt_geom::Error::Dimension(m)),
            E::Failure(m) => Error::Geom(occt_geom::Error::Failure(m)),
            E::Gp(e) => Error::Gp(e),
            E::Geom(e) => Error::Geom(e),
            E::Math(e) => Error::Math(e),
            E::Bspl(e) => Error::Geom(e.into()),
        }
    }
}

pub type Result<T> = std::result::Result<T, Error>;
