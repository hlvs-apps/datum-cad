// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The faces of which a file does not show on which side of their border they lie. Not a part of OCCT.

use std::collections::BTreeSet;

use crate::entities::step_shape::FaceSurface;
use crate::entities::{Any, Ref};
use occt_topo::Face;

/// A face with edges that have no curve on its surface.
///
/// Where its border goes through a pole, both sides of the border are faces, and only the flags of the file tell which one is
/// meant. If one of them is wrong the healing finds a body all the same, but another one.
#[derive(Clone)]
pub struct UnsureFace {
    pub entity: Ref<FaceSurface>,
    /// As it was translated.
    pub face: Face,
    /// It lies on a circle or an ellipse that is turned about a diameter, and the file does not say which half is meant: its
    /// flag means nothing.
    pub is_half_unknown: bool,
}

/// What is known about the sides of the faces of an item.
#[derive(Clone, Default)]
pub struct Sides {
    /// Faces and bounds whose flag is taken for the opposite of what it says.
    pub turned: BTreeSet<Ref<Any>>,
    pub unsure: Vec<UnsureFace>,
}
