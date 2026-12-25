// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! gce_ErrorType, and the exceptions of the packages below.

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Error {
    /// gce_ConfusedPoints: two points are the same.
    ConfusedPoints,
    /// gce_NegativeRadius
    NegativeRadius,
    /// gce_ColinearPoints
    ColinearPoints,
    /// gce_IntersectionError
    IntersectionError,
    /// gce_NullAxis
    NullAxis,
    /// gce_NullAngle
    NullAngle,
    /// gce_NullRadius
    NullRadius,
    /// gce_InvertAxis
    InvertAxis,
    /// gce_BadAngle
    BadAngle,
    /// gce_InvertRadius
    InvertRadius,
    /// gce_NullFocusLength
    NullFocusLength,
    /// gce_NullVector
    NullVector,
    /// gce_BadEquation
    BadEquation,
    /// An exception from gp.
    Gp(occt_gp::Error),
    /// An exception from Geom or Geom2d.
    Geom(occt_geom::Error),
    /// An exception from IntAna2d.
    IntAna(occt_intana::Error),
    /// An exception from Extrema.
    Extrema(occt_extrema::Error),
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Error::Gp(e) => write!(f, "{e}"),
            Error::Geom(e) => write!(f, "{e}"),
            Error::IntAna(e) => write!(f, "{e}"),
            Error::Extrema(e) => write!(f, "{e}"),
            status => write!(f, "gce_{status:?}"),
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
from!(Gp: occt_gp::Error, Geom: occt_geom::Error, IntAna: occt_intana::Error, Extrema: occt_extrema::Error);

pub type Result<T> = std::result::Result<T, Error>;
