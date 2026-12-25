// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `Draft_FaceInfo.{hxx,cxx}`: what the draft knows of a face.

use occt_geom::{HCurve, HSurface, Surface};
use occt_topo::Face;

/// `Draft_FaceInfo`. `geometry` is `Geometry` and `ChangeGeometry`, `curve` is `Curve` and `ChangeCurve`.
#[derive(Clone, Default)]
pub struct FaceInfo {
    new_geom: bool,
    /// The new surface.
    pub geometry: Option<HSurface>,
    root_face: Face,
    f1: Face,
    f2: Face,
    pub curve: Option<HCurve>,
}

impl FaceInfo {
    /// A trimmed surface is taken without its bounds. Without a surface: it is computed later.
    pub fn new(s: Option<&HSurface>, has_new_geometry: bool) -> Self {
        let geometry = s.map(|s| match s.as_ref() {
            Surface::RectangularTrimmed(t) => t.basis_surface().clone(),
            _ => s.clone(),
        });
        Self { new_geom: has_new_geometry, geometry, ..Self::default() }
    }

    pub fn set_root_face(&mut self, f: &Face) {
        self.root_face = f.clone();
    }

    pub fn new_geometry(&self) -> bool {
        self.new_geom
    }

    /// Adds a neighbour. The first two are kept.
    pub fn add(&mut self, f: &Face) {
        if self.f1.is_null() {
            self.f1 = f.clone();
        } else if self.f2.is_null() {
            self.f2 = f.clone();
        }
    }

    pub fn first_face(&self) -> &Face {
        &self.f1
    }

    pub fn second_face(&self) -> &Face {
        &self.f2
    }

    pub fn root_face(&self) -> &Face {
        &self.root_face
    }
}
