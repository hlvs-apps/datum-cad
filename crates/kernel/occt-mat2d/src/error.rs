// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! OCCT exceptions raised by the bisecting locus, as `Err` values.

/// An OCCT exception. Each variant is the exception class; the string names the place that raises it.
#[derive(Clone, Debug)]
pub enum Error {
    /// StdFail_NotDone
    NotDone(&'static str),
    /// Standard_OutOfRange
    OutOfRange(&'static str),
    /// Standard_NoSuchObject, or a null handle that OCCT would follow.
    NoSuchObject(&'static str),
    /// Standard_NotImplemented
    NotImplemented(&'static str),
    /// Standard_DomainError
    Domain(&'static str),
    /// Standard_ConstructionError
    Construction(&'static str),
    /// Standard_Failure
    Failure(&'static str),
    Gp(occt_gp::Error),
    Geom(occt_geom::Error),
    Math(occt_math::Error),
    Int2d(occt_int2d::Error),
    Extrema(occt_extrema2::Error),
    Topo(occt_topo::Error),
    Adaptor(occt_brepadaptor::Error),
    Builder(occt_brepbuilder::Error),
    Builder2(occt_brepbuilder2::Error),
    ProjApprox(occt_projapprox::Error),
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{self:?}")
    }
}
impl std::error::Error for Error {}

macro_rules! from {
    ($t:ty, $v:ident) => {
        impl From<$t> for Error {
            fn from(e: $t) -> Self {
                Error::$v(e)
            }
        }
    };
}
from!(occt_gp::Error, Gp);
from!(occt_geom::Error, Geom);
from!(occt_math::Error, Math);
from!(occt_int2d::Error, Int2d);
from!(occt_extrema2::Error, Extrema);
from!(occt_topo::Error, Topo);
from!(occt_brepadaptor::Error, Adaptor);
from!(occt_brepbuilder::Error, Builder);
from!(occt_brepbuilder2::Error, Builder2);
from!(occt_projapprox::Error, ProjApprox);

/// An error inside the evaluation of a bisector, which is a Geom2d curve and reports occt-geom's errors.
pub(crate) fn to_geom(e: Error) -> occt_geom::Error {
    match e {
        Error::Geom(g) => g,
        Error::Gp(g) => occt_geom::Error::Gp(g),
        Error::Construction(m) => occt_geom::Error::Construction(m),
        Error::OutOfRange(m) => occt_geom::Error::OutOfRange(m),
        Error::Domain(m) => occt_geom::Error::Domain(m),
        Error::NoSuchObject(m) => occt_geom::Error::NoSuchObject(m),
        Error::NotImplemented(m) => occt_geom::Error::NotImplemented(m),
        _ => occt_geom::Error::Failure("the evaluation of a bisector failed"),
    }
}

/// Result with an [`Error`] of this crate.
pub type Result<T> = std::result::Result<T, Error>;
