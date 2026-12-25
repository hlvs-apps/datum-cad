// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The exceptions of Plate and GeomPlate, and the errors of the crates below.

#[derive(Clone, Debug)]
pub enum Error {
    /// Standard_ConstructionError
    Construction(&'static str),
    /// Standard_OutOfRange
    OutOfRange(&'static str),
    /// Standard_DimensionMismatch
    Dimension(&'static str),
    /// Standard_NoSuchObject
    NoSuchObject(&'static str),
    /// Standard_Failure
    Failure(&'static str),
    /// A branch of OCCT that this port does not have.
    NotImplemented(&'static str),
    Gp(occt_gp::Error),
    Math(occt_math::Error),
    Bspl(occt_bspl::Error),
    Geom(occt_geom::Error),
    Approx2(occt_approx2::Error),
    Extrema(occt_extrema::Error),
    Extrema2(occt_extrema2::Error),
    Adaptor(occt_brepadaptor::Error),
    BRepBuilder2(occt_brepbuilder2::Error),
    ProjApprox(occt_projapprox::Error),
    GeomFill(occt_geomfill::Error),
    Int2d(occt_int2d::Error),
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{self:?}")
    }
}

impl std::error::Error for Error {}

macro_rules! from_err {
    ($($t:ty => $v:ident),* $(,)?) => {
        $(impl From<$t> for Error {
            fn from(e: $t) -> Self {
                Error::$v(e)
            }
        })*
    };
}
from_err!(
    occt_gp::Error => Gp,
    occt_math::Error => Math,
    occt_bspl::Error => Bspl,
    occt_geom::Error => Geom,
    occt_approx2::Error => Approx2,
    occt_extrema::Error => Extrema,
    occt_extrema2::Error => Extrema2,
    occt_brepadaptor::Error => Adaptor,
    occt_brepbuilder2::Error => BRepBuilder2,
    occt_projapprox::Error => ProjApprox,
    occt_geomfill::Error => GeomFill,
    occt_int2d::Error => Int2d,
);

pub type Result<T> = std::result::Result<T, Error>;
