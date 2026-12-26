//! Faces and edges in ever smaller pieces that are nearly flat, to find places on them without a grid of start points.
//!
//! This is not from OCCT. Of every piece is known where its middle is, which way it goes from there and how much it can be
//! bent. So it can be told that a piece holds no place of the kind that is looked for, or one at most, which Newton's
//! method finds. Any other piece is cut in two.
//!
//! [`Crosser`] finds where a line crosses a face. `occt_brepextrema::nearest` finds the nearest place of two shapes.

mod body;
mod carrier;
mod geometry;
mod line;
mod trim;
pub mod vec3;

pub use body::{point_of, Body, Node, Part, Piece, Sheet, What};
pub use carrier::{Seen, Side};
pub use geometry::{At, Bend, Geometry, Jet, Range, UNSEEN};
pub use line::{Crosser, Crossing, Line, Met};
pub use trim::{Stretch, Trim};
