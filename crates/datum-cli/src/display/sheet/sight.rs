//! How much the parts of an exploded view hide of each other, from the scene's own triangles: near
//! enough to choose how far apart they are drawn. The kernel takes minutes for the lines of a large
//! machine, so it draws them once.

use datum_core::draw::ViewDir;
use datum_view_proto::{Arrangement, BBox, Camera, Pose, Scene};

use super::super::math::{cross, dot, norm};
use super::super::paint::NOTHING;
use super::super::raster::{Draw, Model, View};
use super::Listed;

/// A body shows itself when one sees so much of what it covers. By then one sees about as much of
/// its lines as the list asks for ([`super::paper`]), rather more than less.
const SHOWS: f64 = 0.15;

/// The longer side of the picture, in pixels.
const PIXELS: f64 = 2400.0;

/// How many rows of the list one sees nothing of when everything stands like `apart`.
pub(super) fn hidden(scene: &Scene, apart: &Arrangement, list: &[Listed]) -> usize {
    let Some(view) = iso(scene, apart) else {
        return 0;
    };
    let model = Model::new(scene).standing(apart);
    let mut seen = vec![0usize; scene.nodes.len()];
    for face in model.look(&view, &vec![Draw::Yes; scene.faces.len()], None) {
        if face != NOTHING {
            seen[model.body[scene.faces[face as usize].node as usize] as usize] += 1;
        }
    }
    let covers = model.covers(&view);
    // What is too thin for a pixel is not behind anything.
    let shows = |n: &u32| seen[*n as usize] as f64 >= SHOWS * covers[*n as usize] as f64;
    let is_hidden = |row: &&Listed| !row.pieces.iter().flatten().any(shows);
    list.iter().filter(is_hidden).count()
}

/// The view the sheet is drawn from, with everything in it.
fn iso(scene: &Scene, apart: &Arrangement) -> Option<View> {
    let array = |(x, y, z): (f64, f64, f64)| [x, y, z];
    let (dir, up) = (array(ViewDir::Iso.dir()), array(ViewDir::Iso.up()));
    let boxes = scene.bodies().filter_map(|n| {
        let own = scene.nodes.get(n as usize)?.bbox?;
        Some(apart.pose(n).unwrap_or(&Pose::STILL).boxed(&own))
    });
    let all = boxes.reduce(BBox::joined)?;
    let target: [f64; 3] = std::array::from_fn(|k| 0.5 * (all.min[k] + all.max[k]));
    let across = cross(up, dir);
    // How long the box is in a direction of the paper.
    let long = |axis: [f64; 3]| {
        let sides: [f64; 3] = std::array::from_fn(|k| (all.max[k] - all.min[k]) * axis[k].abs());
        sides.iter().sum::<f64>() / norm(axis)
    };
    let (wide, high) = (long(across), long(cross(dir, across)));
    let scale = PIXELS / wide.max(high);
    if !scale.is_finite() || dot(dir, dir) == 0.0 {
        return None;
    }
    let size = [wide, high].map(|mm| ((mm * scale).ceil() as usize).max(1));
    let camera = Camera {
        eye: std::array::from_fn(|k| target[k] + dir[k]),
        target,
        up,
        height: size[1] as f64 / scale,
        perspective: false,
    };
    Some(View::new(&camera, size))
}
