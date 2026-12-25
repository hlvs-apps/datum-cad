// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! OCCT exceptions raised by the intersection algorithms, as `Err` values.

/// An OCCT exception. Each variant is the exception class; the string names the place that raises it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Error {
    /// StdFail_NotDone
    NotDone(&'static str),
    /// Standard_OutOfRange
    OutOfRange(&'static str),
    /// Standard_DomainError
    Domain(&'static str),
    /// Standard_ConstructionError
    Construction(&'static str),
    /// Standard_TypeMismatch
    TypeMismatch(&'static str),
    /// Standard_Failure (and anything OCCT throws as a bare failure)
    Failure(&'static str),
    /// Standard_NotImplemented, or a branch that needs code not ported yet (approximation: card T6b).
    NotImplemented(&'static str),
    Gp(occt_gp::Error),
    Geom(occt_geom::Error),
    Math(occt_math::Error),
    Intana(occt_intana::Error),
    Adaptor(occt_brepadaptor::Error),
    Topo(occt_topo::Error),
    Extrema(occt_extrema::Error),
    Extrema2(occt_extrema2::Error),
    Int2d(occt_int2d::Error),
    ProjApprox(occt_projapprox::Error),
    Approx2(occt_approx2::Error),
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
from!(occt_intana::Error, Intana);
from!(occt_brepadaptor::Error, Adaptor);
from!(occt_topo::Error, Topo);
from!(occt_extrema::Error, Extrema);
from!(occt_extrema2::Error, Extrema2);
from!(occt_int2d::Error, Int2d);
from!(occt_projapprox::Error, ProjApprox);
from!(occt_approx2::Error, Approx2);

pub type Result<T> = std::result::Result<T, Error>;
