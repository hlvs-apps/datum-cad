// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The exceptions of OCCT that `BRepAlgo` throws or lets through.

/// An OCCT exception, or a C++ function that is not ported.
#[derive(Debug, Clone)]
pub enum Error {
    /// The named C++ function is not ported.
    NotImplemented(&'static str),
    /// Standard_ConstructionError
    Construction(&'static str),
    /// Standard_NoSuchObject
    NoSuchObject(&'static str),
    /// StdFail_NotDone
    NotDone(&'static str),
    /// Standard_NullObject, or a null handle that C++ reads.
    NullObject(&'static str),
    Gp(occt_gp::Error),
    Geom(occt_geom::Error),
    Topo(occt_topo::Error),
    Approx2(occt_approx2::Error),
    ProjApprox(occt_projapprox::Error),
    BRepAdaptor(occt_brepadaptor::Error),
    BRepBuilder(occt_brepbuilder::Error),
    BRepBuilder2(occt_brepbuilder2::Error),
    Classify(occt_classify::Error),
    Bop(occt_bop::Error),
    GeomFill(occt_geomfill::Error),
    Extrema(occt_extrema::Error),
    TopOpe(occt_topopebrep::Error),
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Error::NotImplemented(m) => write!(f, "not implemented: {m}"),
            Error::Construction(m) => write!(f, "Standard_ConstructionError: {m}"),
            Error::NoSuchObject(m) => write!(f, "Standard_NoSuchObject: {m}"),
            Error::NotDone(m) => write!(f, "StdFail_NotDone: {m}"),
            Error::NullObject(m) => write!(f, "Standard_NullObject: {m}"),
            Error::Gp(e) => write!(f, "{e}"),
            Error::Geom(e) => write!(f, "{e}"),
            Error::Topo(e) => write!(f, "{e}"),
            Error::Approx2(e) => write!(f, "{e}"),
            Error::ProjApprox(e) => write!(f, "{e}"),
            Error::BRepAdaptor(e) => write!(f, "{e}"),
            Error::BRepBuilder(e) => write!(f, "{e}"),
            Error::BRepBuilder2(e) => write!(f, "{e}"),
            Error::Classify(e) => write!(f, "{e}"),
            Error::Bop(e) => write!(f, "{e}"),
            Error::GeomFill(e) => write!(f, "{e}"),
            Error::Extrema(e) => write!(f, "{e}"),
            Error::TopOpe(e) => write!(f, "{e}"),
        }
    }
}

impl std::error::Error for Error {}

macro_rules! from {
    ($($variant:ident($error:ty)),* $(,)?) => {
        $(impl From<$error> for Error {
            fn from(e: $error) -> Self {
                Error::$variant(e)
            }
        })*
    };
}
from!(
    Gp(occt_gp::Error),
    Geom(occt_geom::Error),
    Topo(occt_topo::Error),
    Approx2(occt_approx2::Error),
    ProjApprox(occt_projapprox::Error),
    BRepAdaptor(occt_brepadaptor::Error),
    BRepBuilder(occt_brepbuilder::Error),
    BRepBuilder2(occt_brepbuilder2::Error),
    Classify(occt_classify::Error),
    Bop(occt_bop::Error),
    GeomFill(occt_geomfill::Error),
    Extrema(occt_extrema::Error),
    TopOpe(occt_topopebrep::Error),
);

pub type Result<T> = std::result::Result<T, Error>;
