// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The errors of this crate and of those below it.

use std::fmt;

#[derive(Debug, Clone)]
pub enum Error {
    InvalidInput(&'static str),
    NotImplemented(&'static str),
    Gp(occt_gp::Error),
    Geom(occt_geom::Error),
    Topo(occt_topo::Error),
    Bnd(occt_bnd::Error),
    Approx2(occt_approx2::Error),
    ProjApprox(occt_projapprox::Error),
    BRepBuilder2(occt_brepbuilder2::Error),
    ShapeAnalysis(occt_shapeanalysis::Error),
    ShapeFix(occt_shapefix::Error),
    ShapeUpgrade(occt_shapeupgrade::Error),
}

pub type Result<T> = std::result::Result<T, Error>;

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{self:?}")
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
from_err!(occt_topo::Error, Topo);
from_err!(occt_bnd::Error, Bnd);
from_err!(occt_approx2::Error, Approx2);
from_err!(occt_projapprox::Error, ProjApprox);
from_err!(occt_brepbuilder2::Error, BRepBuilder2);
from_err!(occt_shapeanalysis::Error, ShapeAnalysis);
from_err!(occt_shapefix::Error, ShapeFix);
from_err!(occt_shapeupgrade::Error, ShapeUpgrade);
