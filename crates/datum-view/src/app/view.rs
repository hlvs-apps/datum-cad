//! The 3D view as the app sees it.

use std::sync::Arc;

use datum_view_proto::{Arrangement, BBox, Camera, NamedView, Scene};

use crate::scroll::Scrolling;
use crate::viewport::{EarlyBodies, Look, Viewport, ViewportOutput};

/// What the app needs from the 3D view. Tests put one in that says what the pointer hit.
pub trait View3d {
    /// Another scene, everything in it in its place.
    fn set_scene(&mut self, scene: Arc<Scene>);
    fn set_early(&mut self, bodies: Option<EarlyBodies>);
    /// From now on the bodies stand like this. An empty one puts everything back.
    fn set_arrangement(&mut self, arrangement: &Arrangement);
    fn ui(&mut self, ui: &mut egui::Ui, look: &Look) -> ViewportOutput;
    fn camera(&self) -> Option<Camera>;
    /// The same, once it stands still.
    fn heads_for(&self) -> Option<Camera>;
    fn set_camera(&mut self, camera: Camera);
    fn look_from(&mut self, view: NamedView, nodes: &[u32], look: &Look);
    fn fit(&mut self, nodes: &[u32], look: &Look);
    fn shows_all(&self, look: &Look) -> bool;
    /// The same, and nothing of the app lies over it.
    fn shows_clear(&self, look: &Look) -> bool;
    fn set_scrolling(&mut self, scrolling: Scrolling);
}

impl View3d for Viewport {
    fn set_scene(&mut self, scene: Arc<Scene>) {
        Viewport::set_scene(self, scene);
    }
    fn set_early(&mut self, bodies: Option<EarlyBodies>) {
        Viewport::set_early(self, bodies);
    }
    fn set_arrangement(&mut self, arrangement: &Arrangement) {
        Viewport::set_arrangement(self, arrangement);
    }
    fn ui(&mut self, ui: &mut egui::Ui, look: &Look) -> ViewportOutput {
        Viewport::ui(self, ui, look)
    }
    fn camera(&self) -> Option<Camera> {
        Viewport::camera(self)
    }
    fn heads_for(&self) -> Option<Camera> {
        Viewport::heads_for(self)
    }
    fn set_camera(&mut self, camera: Camera) {
        Viewport::set_camera(self, camera);
    }
    fn look_from(&mut self, view: NamedView, nodes: &[u32], look: &Look) {
        Viewport::look_from(self, view, nodes, look);
    }
    fn fit(&mut self, nodes: &[u32], look: &Look) {
        Viewport::fit(self, nodes, look);
    }
    fn shows_all(&self, look: &Look) -> bool {
        Viewport::shows_all(self, look)
    }
    fn shows_clear(&self, look: &Look) -> bool {
        Viewport::shows_clear(self, look)
    }
    fn set_scrolling(&mut self, scrolling: Scrolling) {
        Viewport::set_scrolling(self, scrolling);
    }
}

pub fn corners(b: &BBox) -> [[f64; 3]; 8] {
    std::array::from_fn(|i| {
        std::array::from_fn(|k| if i >> k & 1 == 0 { b.min[k] } else { b.max[k] })
    })
}
