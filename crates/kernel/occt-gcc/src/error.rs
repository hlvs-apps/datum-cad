// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The exceptions of the Gcc packages.

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Error {
    /// GccEnt_BadQualifier.
    BadQualifier,
    /// StdFail_NotDone.
    NotDone,
    /// Standard_OutOfRange.
    OutOfRange,
    /// Standard_NegativeValue.
    NegativeValue,
    /// Standard_ConstructionError.
    Construction,
    /// Standard_DimensionError.
    Dimension,
    /// Standard_NotImplemented, where OCCT throws it.
    NotImplemented,
    /// GccAna_NoSolution.
    NoSolution,
    /// Geom2dGcc_IsParallel.
    IsParallel,
    /// Standard_Failure.
    Failure,
    /// An exception from gp.
    Gp(occt_gp::Error),
    /// An exception from math.
    Math(occt_math::Error),
    /// An exception from Geom2d / Geom2dAdaptor.
    Geom(occt_geom::Error),
    /// An exception from IntAna2d.
    IntAna(occt_intana::Error),
    /// An exception from the intersection of plane curves.
    Int2d(occt_int2d::Error),
    /// An exception from Extrema.
    Extrema(occt_extrema2::Error),
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Error::BadQualifier => write!(f, "GccEnt_BadQualifier"),
            Error::NotDone => write!(f, "StdFail_NotDone"),
            Error::OutOfRange => write!(f, "Standard_OutOfRange"),
            Error::NegativeValue => write!(f, "Standard_NegativeValue"),
            Error::Construction => write!(f, "Standard_ConstructionError"),
            Error::Dimension => write!(f, "Standard_DimensionError"),
            Error::NotImplemented => write!(f, "Standard_NotImplemented"),
            Error::NoSolution => write!(f, "GccAna_NoSolution"),
            Error::IsParallel => write!(f, "Geom2dGcc_IsParallel"),
            Error::Failure => write!(f, "Standard_Failure"),
            Error::Gp(e) => write!(f, "{e}"),
            Error::Math(e) => write!(f, "{e}"),
            Error::Geom(e) => write!(f, "{e}"),
            Error::IntAna(e) => write!(f, "{e}"),
            Error::Int2d(e) => write!(f, "{e}"),
            Error::Extrema(e) => write!(f, "{e}"),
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
from!(Gp: occt_gp::Error, Math: occt_math::Error, Geom: occt_geom::Error, IntAna: occt_intana::Error, Int2d: occt_int2d::Error, Extrema: occt_extrema2::Error);

pub type Result<T> = std::result::Result<T, Error>;
