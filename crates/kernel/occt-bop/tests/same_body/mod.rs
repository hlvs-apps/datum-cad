// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Two results of one task whose texts differ: are they the same body all the same? Another point on a line where two
//! faces cross makes another spline of it, and another number of a face. What is asked for then is what does not depend on
//! that: a body that the checker takes, the volume, the middle and the area, integrated until they stand still, and the
//! history of the pieces, each known by its place and its size.
#![allow(dead_code)] // (Each file of tests uses its own part.)

use occt_gprop::{brep_gprop, GProps};
use occt_topo::{brep::tool, top_exp, IndexedMapOfShape, Shape, ShapeEnum, Vertex};

/// No volume may be off by more, in mm3, nor by more than 1e-7 of itself, as in `occt_shapediff`.
pub const VOLUME: f64 = 1e-3;

pub fn is_valid(s: &Shape) -> bool {
    occt_check::Analyzer::new(s, true).is_ok_and(|a| a.is_valid_shape().unwrap_or(false))
}

/// The volume, not of the solids together with their shared walls but of each solid, to 1e-9 of it. (The integral of a
/// fixed number of points is off by up to 1e-2 mm3 at a face with a curved border.)
pub fn volume(s: &Shape) -> f64 {
    brep_gprop::volume_properties_eps(s, 1e-9, false, false).unwrap().0.mass()
}

pub fn area(s: &Shape) -> f64 {
    brep_gprop::surface_properties_eps(s, 1e-9, false).unwrap().0.mass()
}

fn parts(s: &Shape, kind: ShapeEnum) -> IndexedMapOfShape {
    let mut m = IndexedMapOfShape::new();
    top_exp::map_shapes(s, kind, &mut m);
    m
}

/// How many solids, faces, edges and vertices.
pub fn counts(s: &Shape) -> [usize; 4] {
    [ShapeEnum::Solid, ShapeEnum::Face, ShapeEnum::Edge, ShapeEnum::Vertex].map(|k| parts(s, k).extent())
}

/// Is `ours` a body, with as much in it as `theirs`? None if so.
pub fn other_volume(theirs: f64, ours: &Shape) -> Option<String> {
    let v = volume(ours);
    if !is_valid(ours) {
        return Some(format!("no valid body, volume {v}, right {theirs}"));
    }
    ((v - theirs).abs() > VOLUME.min(1e-7 * theirs.abs().max(1.0))).then(|| format!("volume {v}, right {theirs}"))
}

/// Do the two hold the same, each piece of the one a piece of the other? None if so.
pub fn other_body(theirs: &Shape, ours: &Shape) -> Option<String> {
    let (a, b) = (counts(theirs), counts(ours));
    if a != b {
        return Some(format!("solids, faces, edges, vertices {b:?} for {a:?}"));
    }
    if let Some(d) = other_volume(volume(theirs), ours) {
        return Some(d);
    }
    let (a, b) = (area(theirs), area(ours));
    ((a - b).abs() > 1e-6 * a).then(|| format!("area {b} for {a}"))
}

/// The place and the size of a shape: its middle, its mass and how that is spread.
fn signature(s: &Shape) -> [f64; 10] {
    if s.shape_type() == ShapeEnum::Vertex {
        let p = tool::pnt(&Vertex::from_shape_unchecked(s.clone()));
        return [p.x(), p.y(), p.z(), 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
    }
    let g: GProps = match s.shape_type() {
        ShapeEnum::Edge | ShapeEnum::Wire => brep_gprop::linear_properties(s, false),
        ShapeEnum::Face | ShapeEnum::Shell => brep_gprop::surface_properties(s, false),
        _ => brep_gprop::volume_properties(s, false, false),
    }
    .unwrap();
    let (c, m, i) = (g.centre_of_mass(), g.mass(), g.matrix_of_inertia());
    // (An inertia by the mass is a length squared; its root is a length as the rest.)
    let r = |a: i32, b: i32| {
        let x = i.value(a, b).unwrap() / m.abs().max(1e-12);
        x.abs().sqrt().copysign(x)
    };
    [c.x(), c.y(), c.z(), m, r(1, 1), r(2, 2), r(3, 3), r(1, 2), r(1, 3), r(2, 3)]
}

/// For each number of a shape of `theirs` (all kinds, as the histories count them) the number in `ours` of the shape that
/// lies there. None where two of them have one and the same.
pub fn places(theirs: &Shape, ours: &Shape) -> Option<Vec<usize>> {
    let all = |s: &Shape| {
        let mut m = IndexedMapOfShape::new();
        top_exp::map_shapes_all(s, &mut m, true, true);
        m.iter().map(|x| (x.shape_type(), signature(x))).collect::<Vec<_>>()
    };
    let (a, b) = (all(theirs), all(ours));
    let far = |x: &[f64; 10], y: &[f64; 10]| x.iter().zip(y).map(|(p, q)| (p - q).abs()).sum::<f64>();
    let mut to = vec![0; a.len() + 1];
    let mut free = vec![true; b.len()];
    for (i, (kind, x)) in a.iter().enumerate() {
        let near = (0..b.len()).filter(|&j| free[j] && b[j].0 == *kind).min_by(|&j, &k| far(x, &b[j].1).total_cmp(&far(x, &b[k].1)))?;
        free[near] = false;
        to[i + 1] = near + 1;
    }
    Some(to)
}
