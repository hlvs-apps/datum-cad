// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! What single entity classes of the C++ can do besides holding their fields.

use super::step_geom::{CartesianPoint, Direction};
use super::step_repr::RepresentationItem;
use super::{Coords, Handle, Text};

impl RepresentationItem {
    pub fn new(name: Text) -> Self {
        Self { name }
    }
}

impl CartesianPoint {
    /// `Init3D`.
    pub fn new3d(name: &str, x: f64, y: f64, z: f64) -> Self {
        let mut p = Self { coordinates: Coords::new3d(x, y, z), ..Self::default() };
        p.name = Some(name.into());
        p
    }

    /// `Init2D`.
    pub fn new2d(name: &str, x: f64, y: f64) -> Self {
        let mut p = Self { coordinates: Coords::new2d(x, y), ..Self::default() };
        p.name = Some(name.into());
        p
    }
}

impl Direction {
    /// `Init3D`.
    pub fn new3d(name: &str, x: f64, y: f64, z: f64) -> Self {
        let mut d = Self { direction_ratios: Coords::new3d(x, y, z), ..Self::default() };
        d.name = Some(name.into());
        d
    }

    /// `Init2D`.
    pub fn new2d(name: &str, x: f64, y: f64) -> Self {
        let mut d = Self { direction_ratios: Coords::new2d(x, y), ..Self::default() };
        d.name = Some(name.into());
        d
    }
}

/// Whether two handles lead to the same entity, or both are null.
pub fn same<T>(a: Handle<T>, b: Handle<T>) -> bool {
    a == b
}
