// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! OCCT exceptions raised while a box is laid round a shape, as `Err` values.

/// An exception of the part of OCCT that raises it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Error {
    Bnd(occt_bnd::Error),
    Adaptor(occt_brepadaptor::Error),
    Extrema(occt_extrema2::Error),
    Classify(occt_classify::Error),
    GProp(occt_gprop::Error),
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Error::Bnd(e) => write!(f, "{e}"),
            Error::Adaptor(e) => write!(f, "{e}"),
            Error::Extrema(e) => write!(f, "{e}"),
            Error::Classify(e) => write!(f, "{e}"),
            Error::GProp(e) => write!(f, "{e}"),
        }
    }
}
impl std::error::Error for Error {}

impl From<occt_bnd::Error> for Error {
    fn from(e: occt_bnd::Error) -> Self {
        Error::Bnd(e)
    }
}
impl From<occt_brepadaptor::Error> for Error {
    fn from(e: occt_brepadaptor::Error) -> Self {
        Error::Adaptor(e)
    }
}
impl From<occt_extrema2::Error> for Error {
    fn from(e: occt_extrema2::Error) -> Self {
        Error::Extrema(e)
    }
}
impl From<occt_classify::Error> for Error {
    fn from(e: occt_classify::Error) -> Self {
        Error::Classify(e)
    }
}
impl From<occt_gprop::Error> for Error {
    fn from(e: occt_gprop::Error) -> Self {
        Error::GProp(e)
    }
}
impl From<occt_bnd::bnd_box::VoidBox> for Error {
    fn from(e: occt_bnd::bnd_box::VoidBox) -> Self {
        Error::Bnd(e.into())
    }
}
impl From<occt_geom::Error> for Error {
    fn from(e: occt_geom::Error) -> Self {
        Error::Bnd(e.into())
    }
}
impl From<occt_gp::Error> for Error {
    fn from(e: occt_gp::Error) -> Self {
        Error::Bnd(e.into())
    }
}

pub type Result<T> = std::result::Result<T, Error>;
