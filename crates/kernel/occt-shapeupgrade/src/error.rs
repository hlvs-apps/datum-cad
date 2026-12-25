// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Error types for `occt-shapeupgrade`.

use std::fmt;

/// Errors returned by `occt-shapeupgrade` operations.
#[derive(Debug, Clone)]
pub enum Error {
    Gp(occt_gp::Error),
    Bspl(occt_bspl::Error),
    Geom(occt_geom::Error),
    Topo(occt_topo::Error),
    GProp(occt_gprop::Error),
    BRepBuilder(occt_brepbuilder::Error),
    BRepBuilder2(occt_brepbuilder2::Error),
    ShapeAnalysis(occt_shapeanalysis::Error),
    ShapeFix(occt_shapefix::Error),
    Approx2(occt_approx2::Error),
    BRepAdaptor(occt_brepadaptor::Error),
    Classify(occt_classify::Error),
    Extrema2(occt_extrema2::Error),
    GeomFill(occt_geomfill::Error),
    IntSS(occt_intss::Error),
    ProjApprox(occt_projapprox::Error),
    Sewing(occt_sewing::Error),
    NotImplemented(&'static str),
    InvalidInput(&'static str),
    Construction(&'static str),
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Error::Gp(e) => write!(f, "gp: {e}"),
            Error::Bspl(e) => write!(f, "bspl: {e}"),
            Error::Geom(e) => write!(f, "geom: {e}"),
            Error::Topo(e) => write!(f, "topo: {e}"),
            Error::GProp(e) => write!(f, "gprop: {e}"),
            Error::BRepBuilder(e) => write!(f, "brepbuilder: {e}"),
            Error::BRepBuilder2(e) => write!(f, "brepbuilder2: {e}"),
            Error::ShapeAnalysis(e) => write!(f, "shapeanalysis: {e}"),
            Error::ShapeFix(e) => write!(f, "shapefix: {e}"),
            Error::Approx2(e) => write!(f, "approx: {e}"),
            Error::BRepAdaptor(e) => write!(f, "adaptor: {e}"),
            Error::Classify(e) => write!(f, "classify: {e}"),
            Error::Extrema2(e) => write!(f, "extrema: {e}"),
            Error::GeomFill(e) => write!(f, "geomfill: {e}"),
            Error::IntSS(e) => write!(f, "intersection: {e}"),
            Error::ProjApprox(e) => write!(f, "projection: {e}"),
            Error::Sewing(e) => write!(f, "sewing: {e}"),
            Error::NotImplemented(what) => write!(f, "not ported: {what}"),
            Error::InvalidInput(msg) => write!(f, "invalid input: {msg}"),
            Error::Construction(msg) => write!(f, "construction error: {msg}"),
        }
    }
}

impl std::error::Error for Error {}

macro_rules! impl_from {
    ($src:ty, $var:ident) => {
        impl From<$src> for Error {
            fn from(e: $src) -> Self {
                Error::$var(e)
            }
        }
    };
}

impl_from!(occt_gp::Error, Gp);
impl_from!(occt_bspl::Error, Bspl);
impl_from!(occt_geom::Error, Geom);
impl_from!(occt_topo::Error, Topo);
impl_from!(occt_gprop::Error, GProp);
impl_from!(occt_brepbuilder::Error, BRepBuilder);
impl_from!(occt_brepbuilder2::Error, BRepBuilder2);
impl_from!(occt_shapeanalysis::Error, ShapeAnalysis);
impl_from!(occt_shapefix::Error, ShapeFix);
impl_from!(occt_approx2::Error, Approx2);
impl_from!(occt_brepadaptor::Error, BRepAdaptor);
impl_from!(occt_classify::Error, Classify);
impl_from!(occt_extrema2::Error, Extrema2);
impl_from!(occt_geomfill::Error, GeomFill);
impl_from!(occt_intss::Error, IntSS);
impl_from!(occt_projapprox::Error, ProjApprox);
impl_from!(occt_sewing::Error, Sewing);

pub type Result<T> = std::result::Result<T, Error>;
