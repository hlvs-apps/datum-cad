// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! OCCT exceptions raised by the classifiers, as a plain error enum.

/// An OCCT exception, raised under the conditions of the OCCT source as built in release (`No_Exception`: checks
/// compiled out of the library's .cxx files and of the headers it inlines are not raised; explicit `throw`s are).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Error {
    /// StdFail_NotDone.
    NotDone(&'static str),
    /// Standard_OutOfRange.
    OutOfRange(&'static str),
    /// Standard_NoSuchObject.
    NoSuchObject(&'static str),
    /// Standard_DomainError.
    Domain(&'static str),
    /// Standard_ConstructionError.
    Construction(&'static str),
    /// LProp_NotDefined.
    LPropNotDefined,
    /// A path of OCCT this port does not cover (see docs/occt-classify.md).
    NotImplemented(&'static str),
    Gp(occt_gp::Error),
    Geom(occt_geom::Error),
    Math(occt_math::Error),
    Topo(occt_topo::error::Error),
    Bnd(occt_bnd::Error),
    Extrema(occt_extrema::Error),
    Extrema2(occt_extrema2::Error),
    Int2d(occt_int2d::Error),
    IntAna(occt_intana::Error),
    BRepAdaptor(occt_brepadaptor::Error),
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Error::NotDone(m) => write!(f, "StdFail_NotDone: {m}"),
            Error::OutOfRange(m) => write!(f, "Standard_OutOfRange: {m}"),
            Error::NoSuchObject(m) => write!(f, "Standard_NoSuchObject: {m}"),
            Error::Domain(m) => write!(f, "Standard_DomainError: {m}"),
            Error::Construction(m) => write!(f, "Standard_ConstructionError: {m}"),
            Error::LPropNotDefined => write!(f, "LProp_NotDefined"),
            Error::NotImplemented(m) => write!(f, "not ported: {m}"),
            Error::Gp(e) => write!(f, "{e}"),
            Error::Geom(e) => write!(f, "{e}"),
            Error::Math(e) => write!(f, "{e:?}"),
            Error::Topo(e) => write!(f, "{e:?}"),
            Error::Bnd(e) => write!(f, "{e:?}"),
            Error::Extrema(e) => write!(f, "{e:?}"),
            Error::Extrema2(e) => write!(f, "{e:?}"),
            Error::Int2d(e) => write!(f, "{e}"),
            Error::IntAna(e) => write!(f, "{e:?}"),
            Error::BRepAdaptor(e) => write!(f, "{e:?}"),
        }
    }
}

impl std::error::Error for Error {}

macro_rules! from_err {
    ($t:ty, $v:ident) => {
        impl From<$t> for Error {
            fn from(e: $t) -> Self {
                Error::$v(e)
            }
        }
    };
}
from_err!(occt_gp::Error, Gp);
from_err!(occt_geom::Error, Geom);
from_err!(occt_math::Error, Math);
from_err!(occt_topo::error::Error, Topo);
from_err!(occt_bnd::Error, Bnd);
/// A path occt-extrema does not port is a path this crate does not cover either.
impl From<occt_extrema::Error> for Error {
    fn from(e: occt_extrema::Error) -> Self {
        match e {
            occt_extrema::Error::NotImplemented(m) => Error::NotImplemented(m),
            e => Error::Extrema(e),
        }
    }
}
impl From<occt_extrema2::Error> for Error {
    fn from(e: occt_extrema2::Error) -> Self {
        match e {
            occt_extrema2::Error::NotImplemented(m) => Error::NotImplemented(m),
            e => Error::Extrema2(e),
        }
    }
}
/// For the algorithms of Extrema that ask a classifier.
impl From<Error> for occt_extrema2::Error {
    fn from(e: Error) -> Self {
        match e {
            Error::NotDone(m) => Self::NotDone(m),
            Error::OutOfRange(m) => Self::OutOfRange(m),
            Error::NoSuchObject(m) => Self::NoSuchObject(m),
            Error::Domain(m) => Self::Domain(m),
            Error::Construction(m) => Self::Construction(m),
            Error::LPropNotDefined => Self::Geom(occt_geom::Error::LPropNotDefined),
            Error::NotImplemented(m) => Self::NotImplemented(m),
            Error::Gp(e) => e.into(),
            Error::Geom(e) => e.into(),
            Error::Math(e) => e.into(),
            Error::Topo(e) => e.into(),
            Error::Bnd(e) => e.into(),
            Error::Extrema(e) => e.into(),
            Error::Extrema2(e) => e,
            Error::Int2d(_) => Self::Failure("Geom2dInt_GInter"),
            Error::IntAna(e) => e.into(),
            Error::BRepAdaptor(e) => e.into(),
        }
    }
}
from_err!(occt_int2d::Error, Int2d);
from_err!(occt_intana::Error, IntAna);
from_err!(occt_brepadaptor::Error, BRepAdaptor);

pub type Result<T> = std::result::Result<T, Error>;
