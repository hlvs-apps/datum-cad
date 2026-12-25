// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! On which side of their borders the faces of an item lie, where that is a question. Not a part of OCCT.

use std::collections::BTreeSet;

use crate::entities::step_shape::FaceSurface;
use crate::entities::Ref;
use occt_shapeanalysis::prelude::{surface_of, HSurface};
use occt_topo::Face;

/// A face on a surface that is neither a plane nor a cylinder.
///
/// If the surface has a pole and the border goes through it or round it, both sides of the border are faces.
#[derive(Clone)]
pub struct CurvedFace {
    pub entity: Ref<FaceSurface>,
    /// As it was translated.
    pub face: Face,
    /// It lies on a circle or an ellipse that is turned about a diameter, and the file does not say which half is meant: its
    /// flag means nothing.
    pub is_half_unknown: bool,
    /// The file has a vertex for its border, and does not say where the surface ends.
    pub is_whole: bool,
}

/// What is known about the sides of the faces of an item.
#[derive(Clone, Default)]
pub struct Sides {
    /// Faces whose flag is taken for the opposite of what it says.
    pub turned: BTreeSet<Ref<FaceSurface>>,
    /// Faces of whose bounds the flags are.
    pub with_turned_border: BTreeSet<Ref<FaceSurface>>,
    /// The faces that the healing puts on the side that the file says. For the others it does as OCCT does.
    pub by_sectors: BTreeSet<Ref<FaceSurface>>,
    pub faces: Vec<CurvedFace>,
}

impl Sides {
    /// Whether both ask for the same body.
    pub fn is_same(&self, other: &Self) -> bool {
        (&self.turned, &self.with_turned_border, &self.by_sectors) == (&other.turned, &other.with_turned_border, &other.by_sectors)
    }

    /// The surfaces of the faces in `by_sectors`.
    pub fn surfaces_by_sectors(&self) -> Vec<HSurface> {
        self.faces.iter().filter(|f| self.by_sectors.contains(&f.entity)).filter_map(|f| surface_of(&f.face)).collect()
    }
}
