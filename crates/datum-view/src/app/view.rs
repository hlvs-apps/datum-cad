//! The 3D view as the app sees it, and the camera arithmetic the app does itself.

use std::sync::Arc;

use datum_view_proto::{BBox, Camera, NamedView, Scene};

use super::geo::{add, cross, dot, len, scale, sub, unit};
use crate::viewport::{Look, Viewport, ViewportOutput};

/// What the app needs from the 3D view. Tests put one in that says what the pointer hit.
pub trait View3d {
    fn set_scene(&mut self, scene: Arc<Scene>);
    fn ui(&mut self, ui: &mut egui::Ui, look: &Look) -> ViewportOutput;
    fn camera(&self) -> Option<Camera>;
    fn set_camera(&mut self, camera: Camera);
    fn look_from(&mut self, view: NamedView, nodes: &[u32], look: &Look);
}

impl View3d for Viewport {
    fn set_scene(&mut self, scene: Arc<Scene>) {
        Viewport::set_scene(self, scene);
    }
    fn ui(&mut self, ui: &mut egui::Ui, look: &Look) -> ViewportOutput {
        Viewport::ui(self, ui, look)
    }
    fn camera(&self) -> Option<Camera> {
        Viewport::camera(self)
    }
    fn set_camera(&mut self, camera: Camera) {
        Viewport::set_camera(self, camera);
    }
    fn look_from(&mut self, view: NamedView, nodes: &[u32], look: &Look) {
        Viewport::look_from(self, view, nodes, look);
    }
}

/// `camera` moved, without turning, so that `what` fills a picture of `aspect`
/// (width / height).
pub fn framed(camera: &Camera, what: &BBox, aspect: f64) -> Camera {
    let back = sub(camera.eye, camera.target);
    let dir = unit(back).unwrap_or([0.0, -1.0, 0.0]);
    let right = unit(cross(camera.up, dir)).unwrap_or([1.0, 0.0, 0.0]);
    let up = cross(dir, right);
    let center = scale(add(what.min, what.max), 0.5);
    let (mut x, mut y) = (0.0_f64, 0.0_f64);
    for c in corners(what) {
        let d = sub(c, center);
        x = x.max(dot(d, right).abs());
        y = y.max(dot(d, up).abs());
    }
    // Some air around it, and a flat or tiny thing still gets a picture.
    let height = (2.0 * 1.2 * y.max(x / aspect.max(0.1))).max(0.5);
    // The same opening angle as before.
    let far = if camera.height > 0.0 {
        len(back) / camera.height
    } else {
        2.0
    };
    Camera {
        eye: add(center, scale(dir, far.max(0.5) * height)),
        target: center,
        up: camera.up,
        height,
        perspective: camera.perspective,
    }
}

pub fn corners(b: &BBox) -> [[f64; 3]; 8] {
    std::array::from_fn(|i| {
        std::array::from_fn(|k| if i >> k & 1 == 0 { b.min[k] } else { b.max[k] })
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn framing_keeps_the_direction_and_holds_the_whole_box() {
        let cam = Camera {
            eye: [100.0, -100.0, 80.0],
            target: [0.0; 3],
            up: [0.0, 0.0, 1.0],
            height: 60.0,
            perspective: true,
        };
        let b = BBox {
            min: [10.0, 10.0, 0.0],
            max: [50.0, 20.0, 5.0],
        };
        for aspect in [0.5, 1.0, 2.0] {
            let f = framed(&cam, &b, aspect);
            let (d0, d1) = (
                unit(sub(cam.eye, cam.target)).unwrap(),
                unit(sub(f.eye, f.target)).unwrap(),
            );
            assert!(dot(d0, d1) > 1.0 - 1e-12);
            let right = unit(cross(f.up, d1)).unwrap();
            let up = cross(d1, right);
            for c in corners(&b) {
                let d = sub(c, f.target);
                assert!(dot(d, up).abs() < f.height / 2.0);
                assert!(dot(d, right).abs() < f.height * aspect / 2.0);
            }
            assert!(f.perspective);
        }
    }
}
