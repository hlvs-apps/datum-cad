// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! TKTopAlgo/MAT2d: the bisecting locus of planar contours. [`circuit::Circuit`] joins the contours to one ring of
//! elements, [`tool2d::Tool2d`] holds the geometry of the bisectors, [`algo::Mat2d`] builds the tree.

pub mod algo;
pub mod circuit;
pub mod cut_curve;
pub mod mini_path;
pub mod tool2d;

use occt_geom::geom2d::{Curve2d, HCurve2d, TrimmedCurve2d};
use occt_gp::Pnt2d;

use crate::{Error, Result};

pub use algo::Mat2d;
pub use circuit::Circuit;
pub use cut_curve::cut_curve;
pub use mini_path::MiniPath;
pub use tool2d::Tool2d;

/// `Handle(Geom2d_Geometry)` as the contours use it: a point (Geom2d_CartesianPoint) or a trimmed curve.
#[derive(Clone, Debug)]
pub enum Geometry {
    Point(Pnt2d),
    Curve(HCurve2d),
}

impl Geometry {
    pub fn is_point(&self) -> bool {
        matches!(self, Geometry::Point(_))
    }
    /// `down_cast<Geom2d_TrimmedCurve>`
    pub fn trimmed(&self) -> Result<&TrimmedCurve2d> {
        match self {
            Geometry::Curve(c) => match &**c {
                Curve2d::Trimmed(t) => Ok(t),
                _ => Err(Error::NoSuchObject("Geom2d_TrimmedCurve")),
            },
            Geometry::Point(_) => Err(Error::NoSuchObject("Geom2d_TrimmedCurve")),
        }
    }
    /// `down_cast<Geom2d_Curve>`
    pub fn curve(&self) -> Result<&HCurve2d> {
        match self {
            Geometry::Curve(c) => Ok(c),
            Geometry::Point(_) => Err(Error::NoSuchObject("Geom2d_Curve")),
        }
    }
}

/// The item with a number from 1 on, as OCCT's sequences count.
pub(crate) fn at<T>(s: &[T], index: i32) -> Result<&T> {
    usize::try_from(index - 1).ok().and_then(|i| s.get(i)).ok_or(Error::OutOfRange("NCollection_Sequence::Value"))
}
pub(crate) fn at_mut<T>(s: &mut [T], index: i32) -> Result<&mut T> {
    usize::try_from(index - 1).ok().and_then(|i| s.get_mut(i)).ok_or(Error::OutOfRange("NCollection_Sequence::Value"))
}
