//! Where a face ends. Its surface goes on beyond that, and the triangles do not end there either:
//! along a round border they run up to [`DRAWN`] beside it, so a hole is drawn smaller than it is.

use datum_view_proto::{Curve, PointOn, PointRule, Target};

use super::camera::Ray;
use super::exact::{self, Solved};
use super::math::*;
use super::model::Model;
use super::pick::Shear;

/// How far (mm) the drawn lines and triangles may lie beside the exact ones.
pub const DRAWN: f64 = 0.06;

/// Nearer to a border than this (mm) a point is on it. Faces and edges of bought parts do not
/// meet any better.
const ON: f64 = 5e-5;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Place {
    Within,
    Beside,
    /// Too near to a border that has no formula here: only the kernel can tell.
    Unsure,
}

/// Where `p`, a point of the surface of `face`, lies.
pub fn place(model: &Model, face: u32, p: Vec3) -> Place {
    match look(model, face, p) {
        Ok(place) => place,
        // Right on the border as it is drawn, so neither here nor there. A little on towards the
        // true one is as good.
        Err(on) => look(model, face, on).unwrap_or(Place::Unsure),
    }
}

/// `Err`: look there instead.
fn look(model: &Model, face: u32, p: Vec3) -> Result<Place, Vec3> {
    let scene = &model.scene;
    let surface = scene.faces.get(face as usize).map(|f| &f.surface);
    let Some(up) = surface.and_then(|s| exact::normal(s, p)) else {
        return Ok(Place::Unsure);
    };
    let mut within = is_drawn(model, face, p, up);
    // What counts is the way along the face.
    let flat = |q: Vec3| along(sub(q, p), up, -dot(sub(q, p), up));
    for edge in model.edges_of(face) {
        let Some(drawn) = model.nearest_drawn(*edge, p) else {
            continue;
        };
        let away = length(sub(drawn, p));
        if away > 2.0 * DRAWN {
            continue;
        }
        match on_edge(model, *edge, p) {
            Some(q) if length(sub(q, p)) <= ON => return Ok(Place::Within),
            Some(q) if away < 1e-6 => return Err(lerp(p, q, 0.1)),
            // Between the border as it is drawn and as it is.
            Some(q) => within ^= dot(flat(drawn), flat(q)) < 0.0,
            None if away <= DRAWN => return Ok(Place::Unsure),
            None => {}
        }
    }
    Ok(match within {
        true => Place::Within,
        false => Place::Beside,
    })
}

/// The point of the borders of `face` nearest to `p`, as exactly as it is known here.
pub fn nearest(model: &Model, face: u32, p: Vec3) -> Option<Vec3> {
    let edges = model.edges_of(face).iter();
    edges
        .filter_map(|e| on_edge(model, *e, p).or_else(|| model.nearest_drawn(*e, p)))
        .min_by(|a, b| length(sub(*a, p)).total_cmp(&length(sub(*b, p))))
}

/// The exact point of an edge nearest to `p`; `None` without a formula.
fn on_edge(model: &Model, edge: u32, p: Vec3) -> Option<Vec3> {
    let curve = &model.scene.edges.get(edge as usize)?.curve;
    let rule = PointOn {
        on: Target::Edge { edge },
        rule: PointRule::Nearest,
        near: p,
    };
    match exact::solve(&model.scene, &rule) {
        Solved::At(q) => Some(q),
        // In the middle of a circle all of it is as near.
        Solved::Nowhere if matches!(curve, Curve::Circle { .. }) => model.nearest_drawn(edge, p),
        _ => None,
    }
}

/// Whether the face is drawn right above or below `p`.
fn is_drawn(model: &Model, face: u32, p: Vec3, up: Vec3) -> bool {
    let reach = 2.0 * DRAWN;
    let ray = Ray {
        origin: along(p, up, reach),
        dir: scale(up, -1.0),
        t_min: 0.0,
    };
    let shear = Shear::new(ray.dir);
    let (mut found, mut left) = (false, 2.0 * reach);
    model.triangle_bvh.cast(&ray, &mut left, |i, left| {
        let hit = || shear.hit(ray.origin, model.corners(i));
        if model.triangle_face[i as usize] == face
            && hit().is_some_and(|t| (0.0..=2.0 * reach).contains(&t))
        {
            found = true;
            *left = f64::NEG_INFINITY;
        }
    });
    found
}
