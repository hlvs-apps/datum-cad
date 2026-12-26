//! The nearest place of two shapes, found from bounds.
//!
//! This is not from OCCT. [`DistShapeShape`](crate::DistShapeShape) looks for the nearest place of two faces, or of an
//! edge and a face, from one start point on a coarse grid. It ends in the nearest place of the two whole surfaces, or in
//! one that is only nearer than what lies around it. If that is outside of the faces nothing is left of the pair, and if
//! it is another one than the nearest the distance is too large.
//!
//! Here both shapes are cut into ever smaller pieces that are nearly flat ([`occt_classify::pieces`]). How far two pieces are apart at least is known
//! from their middles, their directions and how much they can be bent. The two that may be nearest are looked at first. A
//! pair is left out when it cannot be nearer than a place that is already found, or when the distance between them has no
//! smallest value within both: there the nearest place lies on an edge or a corner, which are parts of their own. From
//! what remains, Newton's method finds the place itself.

mod itself;
mod search;

pub use occt_classify::pieces::Body;
pub use itself::crossing_itself;
pub use search::{crossing, nearest, within, within_counted, Crossing, Place};
