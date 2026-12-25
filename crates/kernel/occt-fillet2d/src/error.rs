// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The exceptions of ChFi2d. A fillet that does not fit is no exception but a [`crate::ConstructionError`].

#[derive(Clone, Debug)]
pub enum Error {
    /// A shape without content where OCCT reads through a null handle.
    NullObject(&'static str),
    /// StdFail_NotDone.
    NotDone(&'static str),
    /// Standard_NoSuchObject.
    NoSuchObject(&'static str),
    /// Standard_TypeMismatch.
    TypeMismatch(&'static str),
    /// Standard_ConstructionError.
    Construction(&'static str),
    /// Standard_OutOfRange.
    OutOfRange(&'static str),
    /// Standard_Failure.
    Failure(&'static str),
    Gp(occt_gp::Error),
    Geom(occt_geom::Error),
    Topo(occt_topo::Error),
    Adaptor(occt_brepadaptor::Error),
    Builder(occt_brepbuilder::Error),
    Builder2(occt_brepbuilder2::Error),
    Extrema(occt_extrema::Error),
    Extrema2(occt_extrema2::Error),
    IntAna(occt_intana::Error),
    Int2d(occt_int2d::Error),
    ProjApprox(occt_projapprox::Error),
    Gcc(occt_gcc::Error),
    Gce(occt_gce::Error),
    ShapeAnalysis(occt_shapeanalysis::Error),
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Error::NullObject(m) => write!(f, "Standard_NullObject: {m}"),
            Error::NotDone(m) => write!(f, "StdFail_NotDone: {m}"),
            Error::NoSuchObject(m) => write!(f, "Standard_NoSuchObject: {m}"),
            Error::TypeMismatch(m) => write!(f, "Standard_TypeMismatch: {m}"),
            Error::Construction(m) => write!(f, "Standard_ConstructionError: {m}"),
            Error::OutOfRange(m) => write!(f, "Standard_OutOfRange: {m}"),
            Error::Failure(m) => write!(f, "Standard_Failure: {m}"),
            Error::Gp(e) => write!(f, "{e}"),
            Error::Geom(e) => write!(f, "{e}"),
            Error::Topo(e) => write!(f, "{e}"),
            Error::Adaptor(e) => write!(f, "{e}"),
            Error::Builder(e) => write!(f, "{e}"),
            Error::Builder2(e) => write!(f, "{e}"),
            Error::Extrema(e) => write!(f, "{e}"),
            Error::Extrema2(e) => write!(f, "{e}"),
            Error::IntAna(e) => write!(f, "{e}"),
            Error::Int2d(e) => write!(f, "{e}"),
            Error::ProjApprox(e) => write!(f, "{e}"),
            Error::Gcc(e) => write!(f, "{e}"),
            Error::Gce(e) => write!(f, "{e}"),
            Error::ShapeAnalysis(e) => write!(f, "{e}"),
        }
    }
}

impl std::error::Error for Error {}

macro_rules! from {
    ($($variant:ident: $ty:ty),*) => {
        $(impl From<$ty> for Error {
            fn from(e: $ty) -> Self {
                Error::$variant(e)
            }
        })*
    };
}
from!(
    Gp: occt_gp::Error,
    Geom: occt_geom::Error,
    Topo: occt_topo::Error,
    Adaptor: occt_brepadaptor::Error,
    Builder: occt_brepbuilder::Error,
    Builder2: occt_brepbuilder2::Error,
    Extrema: occt_extrema::Error,
    Extrema2: occt_extrema2::Error,
    IntAna: occt_intana::Error,
    Int2d: occt_int2d::Error,
    ProjApprox: occt_projapprox::Error,
    Gcc: occt_gcc::Error,
    Gce: occt_gce::Error,
    ShapeAnalysis: occt_shapeanalysis::Error
);

pub type Result<T> = std::result::Result<T, Error>;
