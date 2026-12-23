//! Picking, snapping and cutting, on small solids whose answers are known.

use std::collections::BTreeSet;
use std::sync::Arc;

use datum_view_proto::{NodeRole, Scene, SectionPlane};

use super::camera::View;
use super::demo::{self, Builder, Outline, Place};
use super::math::*;
use super::model::{Model, Shown};
use super::pick::Picker;
use super::section::Section;
use super::{Hit, Snap};

const SIZE: [f64; 2] = [400.0, 400.0];
const X: Vec3 = [1.0, 0.0, 0.0];
const Z: Vec3 = [0.0, 0.0, 1.0];

/// Everything the widget keeps for one look, with one point of the screen per 0.1 mm.
struct Bench {
    model: Model,
    shown: Shown,
    section: Option<Section>,
    view: View,
}

impl Bench {
    fn new(scene: Scene, from: Vec3) -> Bench {
        let model = Model::new(Arc::new(scene));
        let shown = Shown::new(&model, &BTreeSet::new(), None);
        let view = View {
            target: model.bounds.center(),
            height: 40.0,
            ..View::default()
        }
        .looking_from(from);
        Bench {
            model,
            shown,
            section: None,
            view,
        }
    }

    fn look(mut self, hidden: &[u32], cut: Option<(Vec3, f64)>) -> Bench {
        let plane = cut.map(|(normal, offset)| SectionPlane { normal, offset });
        let hidden = hidden.iter().copied().collect();
        self.shown = Shown::new(&self.model, &hidden, plane.as_ref());
        self.section = Section::new(&self.model, &self.shown);
        self
    }

    fn picker(&self) -> Picker<'_> {
        Picker {
            model: &self.model,
            shown: &self.shown,
            section: self.section.as_ref(),
            view: &self.view,
            size: SIZE,
        }
    }

    /// Pick at the pixel where `p` is seen, some points off.
    fn at(&self, p: Vec3, off: [f64; 2]) -> Option<Hit> {
        let s = self.view.project(p, SIZE).unwrap();
        self.picker().pick([s[0] + off[0], s[1] + off[1]])
    }

    fn name(&self, hit: &Hit) -> &str {
        &self.model.scene.nodes[hit.node as usize].name
    }

    /// The face of `name` turned towards `normal`.
    fn face(&self, name: &str, normal: Vec3) -> u32 {
        let scene = &self.model.scene;
        scene
            .faces
            .iter()
            .position(|f| {
                let n = match f.surface {
                    datum_view_proto::Surface::Plane { normal, .. } => normal,
                    _ => [0.0; 3],
                };
                scene.nodes[f.node as usize].name == name && dot(n, normal) > 0.99
            })
            .unwrap() as u32
    }
}

fn near(a: Vec3, b: Vec3) -> bool {
    length(sub(a, b)) < 1e-5
}

/// A 20 x 20 x 10 block on the origin, and a 10 x 10 x 5 one on top of its middle.
fn two_blocks() -> Scene {
    let mut b = Builder::default();
    b.block("low", [-10.0, -10.0, 0.0], [10.0, 10.0, 10.0]);
    b.block("high", [-5.0, -5.0, 10.0], [5.0, 5.0, 15.0]);
    b.finish("")
}

/// A 30 x 30 x 10 plate with a 10 mm bore through its middle.
fn plate() -> Scene {
    let mut b = Builder::default();
    let part = b.node(None, NodeRole::Part, "plate", "cut");
    let body = b.node(Some(part), NodeRole::Feature, "body", "box");
    let bore = b.node(Some(part), NodeRole::Feature, "bore", "bore_hole");
    let outline = Outline::polygon(&[[-15., -15.], [15., -15.], [15., 15.], [-15., 15.]]);
    b.extrude(
        body,
        Place::at(0.0, 0.0, 0.0),
        &outline,
        &[(bore, Outline::circle([0.0, 0.0], 5.0))],
        [0.0, 10.0],
    );
    b.finish("")
}

#[test]
fn a_hit_names_the_face_its_node_and_the_exact_point() {
    let b = Bench::new(two_blocks(), Z);
    let hit = b.at([2.0, 3.0, 15.0], [0.0; 2]).unwrap();
    assert_eq!(hit.face, b.face("high", Z));
    assert_eq!(b.name(&hit), "high");
    assert!(near(hit.point, [2.0, 3.0, 15.0]), "{:?}", hit.point);
    let hit = b.at([8.0, 3.0, 10.0], [0.0; 2]).unwrap();
    assert_eq!(b.name(&hit), "low");
    assert!(b.at([15.0, 3.0, 0.0], [0.0; 2]).is_none(), "beside it");
}

#[test]
fn the_search_tree_finds_what_trying_every_triangle_finds() {
    let model = Model::new(Arc::new(demo::machine()));
    let bench = Bench::new(demo::machine(), [1.0, -1.0, 1.0]);
    let mut state = 7u64;
    let mut random = || {
        state = state
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        (state >> 33) as f64 / (1u64 << 31) as f64
    };
    let mut hits = 0;
    for perspective in [false, true] {
        for _ in 0..400 {
            let from = [random() - 0.5, random() - 0.5, random() - 0.5];
            let view = View {
                target: model.bounds.center(),
                height: 150.0,
                perspective,
                ..View::default()
            }
            .looking_from(from);
            let ray = view.ray([random() * 400.0, random() * 400.0], SIZE);
            let slow = (0..model.triangles.len() as u32)
                .filter_map(|i| {
                    // Plain Moeller-Trumbore.
                    let [a, b, c] = model.corners(i);
                    let (e1, e2) = (sub(b, a), sub(c, a));
                    let p = cross(ray.dir, e2);
                    let det = dot(e1, p);
                    let s = sub(ray.origin, a);
                    let u = dot(s, p) / det;
                    let q = cross(s, e1);
                    let v = dot(ray.dir, q) / det;
                    let t = dot(e2, q) / det;
                    (u >= 0.0 && v >= 0.0 && u + v <= 1.0 && t >= ray.t_min).then_some(t)
                })
                .min_by(f64::total_cmp);
            let picker = Picker {
                view: &view,
                ..bench.picker()
            };
            let fast = picker.surface(&ray).map(|s| s.t);
            match (slow, fast) {
                (Some(a), Some(b)) => {
                    assert!((a - b).abs() < 1e-4, "{a} {b}");
                    hits += 1;
                }
                (None, None) => {}
                other => panic!("{other:?}"),
            }
        }
    }
    assert!(hits > 200, "the rays must meet something: {hits}");
}

#[test]
fn no_ray_slips_through_between_two_triangles() {
    let b = Bench::new(two_blocks(), Z);
    let top = b.face("high", Z);
    // Along both diagonals of the square top, one of which its two triangles share.
    for i in 0..=200 {
        let s = -4.999 + 9.998 * f64::from(i) / 200.0;
        for p in [[s, s, 15.0], [s, -s, 15.0]] {
            let ray = b.view.ray(b.view.project(p, SIZE).unwrap(), SIZE);
            assert_eq!(b.picker().surface(&ray).unwrap().face, top, "{p:?}");
        }
    }
}

#[test]
fn a_grazing_ray_meets_the_side_and_one_above_meets_nothing() {
    let b = Bench::new(two_blocks(), [0.0, -1.0, 0.0]);
    let hit = b.at([0.0, -5.0, 15.0 - 1e-6], [0.0; 2]).unwrap();
    assert_eq!(hit.face, b.face("high", [0.0, -1.0, 0.0]));
    let ray = b.view.ray(
        b.view.project([0.0, -5.0, 15.0 + 1e-3], SIZE).unwrap(),
        SIZE,
    );
    assert!(b.picker().surface(&ray).is_none());
}

#[test]
fn of_faces_in_one_place_the_one_turned_to_the_viewer_wins_then_the_first() {
    // Two overlapping blocks with a common top.
    let mut s = Builder::default();
    s.block("a", [-10.0, -10.0, 0.0], [5.0, 10.0, 10.0]);
    s.block("b", [-5.0, -10.0, 2.0], [10.0, 10.0, 10.0]);
    let b = Bench::new(s.finish(""), Z);
    for x in [-4.0, -1.3, 0.0, 2.7, 4.0] {
        assert_eq!(b.name(&b.at([x, 1.0, 10.0], [0.0; 2]).unwrap()), "a");
    }
    // Where `high` stands on `low` both have a face. With the plane just above, seen from
    // below through nothing: the top of `low` from above, never the bottom of `high`.
    let b = Bench::new(two_blocks(), Z).look(&[1], None);
    let hit = b.at([0.0, 1.0, 10.0], [0.0; 2]).unwrap();
    assert_eq!(hit.face, b.face("low", Z));
}

#[test]
fn hidden_nodes_are_looked_through() {
    let b = Bench::new(two_blocks(), Z).look(&[1], None);
    assert_eq!(b.name(&b.at([0.0, 1.0, 10.0], [0.0; 2]).unwrap()), "low");
    let b = Bench::new(two_blocks(), Z).look(&[0, 1], None);
    assert!(b.at([0.0, 1.0, 10.0], [0.0; 2]).is_none());
    // Hiding a part hides its steps.
    let b = Bench::new(plate(), Z).look(&[0], None);
    assert!(b.at([10.0, 10.0, 10.0], [0.0; 2]).is_none());
}

#[test]
fn a_cut_is_picked_on_the_plane_and_names_the_part_and_the_nearest_face() {
    let b = Bench::new(plate(), Z).look(&[], Some((Z, 4.0)));
    // Next to the bore: the bore wall; far from it: the outside there.
    let hit = b.at([6.5, 0.5, 4.0], [0.0; 2]).unwrap();
    assert!((hit.point[2] - 4.0).abs() < 1e-4, "{:?}", hit.point);
    assert_eq!(b.name(&hit), "bore");
    let hit = b.at([13.0, 0.5, 4.0], [0.0; 2]).unwrap();
    assert_eq!(hit.face, b.face("body", X));
    // Through the open bore there is nothing.
    assert!(b.at([0.0, 0.5, 4.0], [0.0; 2]).is_none());
    // From below the plate looks whole.
    let mut below = Bench::new(plate(), [0.0, 0.0, -1.0]).look(&[], Some((Z, 4.0)));
    let hit = below.at([12.0, 2.0, 0.0], [0.0; 2]).unwrap();
    assert_eq!(hit.face, below.face("body", [0.0, 0.0, -1.0]));
    // In perspective too.
    below.view = View {
        perspective: true,
        ..below.view.looking_from(Z)
    };
    let hit = below.at([12.0, 2.0, 4.0], [0.0; 2]).unwrap();
    assert!(near(hit.point, [12.0, 2.0, 4.0]), "{:?}", hit.point);
}

#[test]
fn what_the_plane_removed_is_not_picked() {
    let b = Bench::new(two_blocks(), Z).look(&[], Some((Z, 12.0)));
    let hit = b.at([0.0, 1.0, 12.0], [0.0; 2]).unwrap();
    assert_eq!(b.name(&hit), "high");
    assert!((hit.point[2] - 12.0).abs() < 1e-4);
    let b = Bench::new(two_blocks(), Z).look(&[], Some((Z, 5.0)));
    let hit = b.at([0.0, 1.0, 5.0], [0.0; 2]).unwrap();
    assert_eq!(b.name(&hit), "low");
}

#[test]
fn a_plane_exactly_between_two_parts_shows_the_lower_ones_own_face() {
    // 10.2 is not exact in f32, on either side of the plane.
    for z in [10.0, 10.1, 10.2, 10.3] {
        let mut s = Builder::default();
        s.block("low", [-10.0, -10.0, 0.0], [10.0, 10.0, z]);
        s.block("high", [-12.0, -5.0, z], [12.0, 5.0, 15.0]);
        let b = Bench::new(s.finish(""), Z).look(&[], Some((Z, z)));
        let hit = b.at([1.0, 2.0, z], [0.0; 2]).unwrap();
        assert_eq!(hit.face, b.face("low", Z), "{z}");
        assert!(
            b.at([11.5, 0.0, z], [0.0; 2]).is_none(),
            "{z}: high is gone"
        );
        let outlines: Vec<u32> = b
            .section
            .iter()
            .flat_map(|s| &s.bodies)
            .map(|b| b.node)
            .collect();
        assert_eq!(outlines, vec![0], "{z}");
    }
}

/// Exactly on a face the face is what is there, and the renderer draws no cap over it. Where its
/// step is hidden there is no face, and one sees into the material.
#[test]
fn a_plane_on_a_face_meets_the_face_and_not_the_cut() {
    let top = [10.0, 10.0, 10.0];
    let b = Bench::new(plate(), Z).look(&[], Some((Z, 10.0)));
    let hit = b.at(top, [0.0; 2]).unwrap();
    assert_eq!((hit.face, hit.cut), (b.face("body", Z), false));
    let area = |s: &Section| {
        let twice = |[a, b, c]: &[Vec3; 3]| length(cross(sub(*b, *a), sub(*c, *a)));
        0.5 * s.flush.iter().map(twice).sum::<f64>()
    };
    let bore = std::f64::consts::PI * 25.0;
    let flush = area(b.section.as_ref().unwrap());
    assert!((flush - (900.0 - bore)).abs() < 1.0, "{flush}");

    let b = Bench::new(plate(), Z).look(&[1], Some((Z, 10.0)));
    assert!(b.at(top, [0.0; 2]).unwrap().cut);
    assert!(b.section.unwrap().flush.is_empty());
    // A little deeper it is the cut, and the bottom faces the other way.
    for z in [9.99, 0.0] {
        let b = Bench::new(plate(), Z).look(&[], Some((Z, z)));
        assert!(b.section.as_ref().unwrap().flush.is_empty(), "{z}");
        assert_eq!(
            b.at(top, [0.0; 2]).map(|h| h.cut),
            (z > 0.0).then_some(true)
        );
    }
}

/// Area inside a body's outline.
fn area(s: &Section, body: usize) -> f64 {
    let lines = &s.lines[s.bodies[body].lines.clone()];
    let twice: f64 = lines
        .iter()
        .map(|l| l.a[0] * l.b[1] - l.a[1] * l.b[0])
        .sum();
    (0.5 * twice).abs()
}

#[test]
fn outlines_have_the_area_of_the_cut_material() {
    let b = Bench::new(plate(), Z).look(&[], Some((Z, 4.0)));
    let s = b.section.as_ref().unwrap();
    let bore = std::f64::consts::PI * 25.0;
    assert!((area(s, 0) - (900.0 - bore)).abs() < 1.0, "{}", area(s, 0));

    // Through the bore's axis, and the same with the plane turned around and scaled.
    for (n, o) in [(X, 0.0), ([-1.0, 0.0, 0.0], 0.0), ([3.0, 0.0, 0.0], 0.0)] {
        let b = Bench::new(plate(), Z).look(&[], Some((n, o)));
        let a = area(b.section.as_ref().unwrap(), 0);
        assert!((a - 200.0).abs() < 1.0, "{a}");
    }

    // Hiding the bore does not fill it, hiding the part removes its cap.
    let b = Bench::new(plate(), Z).look(&[2], Some((Z, 4.0)));
    assert!((area(b.section.as_ref().unwrap(), 0) - (900.0 - bore)).abs() < 1.0);
    let b = Bench::new(plate(), Z).look(&[0], Some((Z, 4.0)));
    assert!(b.section.unwrap().bodies.is_empty());
}

#[test]
fn where_parts_overlap_the_smaller_one_is_cut_on_top() {
    let mut s = Builder::default();
    s.block("pin", [-2.0, -2.0, -5.0], [2.0, 2.0, 15.0]);
    s.block("block", [-10.0, -10.0, 0.0], [10.0, 10.0, 10.0]);
    let b = Bench::new(s.finish(""), Z).look(&[], Some((Z, 5.0)));
    assert_eq!(b.name(&b.at([0.5, 1.0, 5.0], [0.0; 2]).unwrap()), "pin");
    assert_eq!(b.name(&b.at([5.0, 1.0, 5.0], [0.0; 2]).unwrap()), "block");
}

#[test]
fn a_broken_plane_cuts_nothing() {
    for n in [[0.0; 3], [f64::NAN, 0.0, 1.0]] {
        let b = Bench::new(two_blocks(), Z).look(&[], Some((n, 5.0)));
        assert!(b.section.is_none());
        assert_eq!(b.name(&b.at([0.0, 1.0, 15.0], [0.0; 2]).unwrap()), "high");
    }
}

#[test]
fn corners_win_over_edges_and_edges_over_the_face() {
    let b = Bench::new(two_blocks(), Z);
    // Ten points of the screen are 1 mm.
    let corner = [5.0, 5.0, 15.0];
    match b.at(corner, [-4.0, 5.0]).unwrap().snap {
        Snap::Corner(p) => assert!(near(p, corner), "{p:?}"),
        other => panic!("{other:?}"),
    }
    let side = [5.0, 0.0, 15.0];
    match b.at(side, [-4.0, 0.0]).unwrap().snap {
        Snap::Edge(e) => {
            let faces = &b.model.scene.edges[e as usize].faces;
            assert!(faces.contains(&b.face("high", Z)) && faces.contains(&b.face("high", X)));
        }
        other => panic!("{other:?}"),
    }
    let hit = b.at(side, [-20.0, 0.0]).unwrap();
    assert_eq!(hit.snap, Snap::Face(hit.face));
}

/// It goes to the kernel to be measured from, and the drawn line has only 32 bits for it.
#[test]
fn a_corner_is_where_the_curve_ends_not_where_the_drawn_line_does() {
    let mut s = Builder::default();
    let corner = [2000.1, 1000.7, 15.3];
    s.block("far", [1995.0, 995.0, 5.0], corner);
    let b = Bench::new(s.finish(""), Z);
    assert_ne!(corner.map(|x| f64::from(x as f32)), corner);
    assert_eq!(
        b.at(corner, [-2.0, 2.0]).unwrap().snap,
        Snap::Corner(corner)
    );
}

#[test]
fn just_beside_the_silhouette_the_edge_is_still_there() {
    let b = Bench::new(two_blocks(), Z);
    let hit = b.at([10.0, 0.0, 10.0], [3.0, 0.0]).unwrap();
    assert!(matches!(hit.snap, Snap::Edge(_)));
    assert!(near(hit.point, [10.0, 0.0, 10.0]), "{:?}", hit.point);
    assert!(b.at([10.0, 0.0, 10.0], [12.0, 0.0]).is_none());
}

#[test]
fn nothing_behind_material_hidden_or_cut_away_is_snapped_to() {
    let mut s = Builder::default();
    s.block("lid", [-8.0, -8.0, 20.0], [8.0, 8.0, 22.0]);
    s.block("inside", [-3.0, -3.0, 0.0], [3.0, 3.0, 10.0]);
    let scene = s.finish("");
    let corner = [3.0, 3.0, 10.0];

    let b = Bench::new(scene.clone(), Z);
    let hit = b.at(corner, [0.0; 2]).unwrap();
    assert_eq!(hit.snap, Snap::Face(hit.face), "covered by the lid");

    let b = Bench::new(scene.clone(), Z).look(&[0], None);
    let hit = b.at(corner, [0.0; 2]).unwrap();
    assert!(matches!(hit.snap, Snap::Corner(p) if near(p, corner)));

    // Cut at 5 the corner at 10 is gone, and a cap has no corners.
    let b = Bench::new(scene, Z).look(&[], Some((Z, 5.0)));
    let hit = b.at(corner, [-1.0, 1.0]).unwrap();
    assert!(
        !matches!(hit.snap, Snap::Corner(p) if near(p, corner)),
        "{hit:?}"
    );
}

#[test]
fn a_cap_covers_the_edges_behind_it() {
    // Seen a little from the side, a bottom corner of `low` lies behind its own cap, with
    // no face in between.
    let b = Bench::new(two_blocks(), [0.2, 0.1, 1.0]).look(&[], Some((Z, 5.0)));
    let hit = b.at([8.0, 8.0, 5.0], [0.0; 2]).unwrap();
    assert!((hit.point[2] - 5.0).abs() < 1e-4);
    let bottom = [-10.0, -10.0, 0.0];
    let hit = b.at(bottom, [0.0; 2]);
    assert!(
        !hit.is_some_and(|h| matches!(h.snap, Snap::Corner(p) if near(p, bottom))),
        "{hit:?}"
    );
}

#[test]
fn broken_meshes_are_survived() {
    let mut s = two_blocks();
    s.mesh.positions[0] = [f32::NAN; 3];
    s.mesh.triangles.push([9999, 0, 1]);
    s.mesh.triangle_face.push(0);
    s.mesh.edge_points[3] = [f32::INFINITY; 3];
    let b = Bench::new(s, Z);
    assert_eq!(b.name(&b.at([1.0, 2.0, 15.0], [0.0; 2]).unwrap()), "high");
    assert!(b.model.bounds.diagonal().is_finite());
}

/// However the bodies are divided at the top of the tree, every triangle is below its own.
#[test]
fn every_body_is_found_alone_and_all_of_them_together() {
    for bodies in 1..24usize {
        let mut b = Builder::default();
        for i in 0..bodies {
            // Some in one place, some in a row, so that there is nothing to divide them by.
            let x = 30.0 * (i / 3) as f64;
            b.block(&format!("b{i}"), [x, 0.0, 0.0], [x + 10.0, 10.0, 10.0]);
        }
        let model = Model::new(Arc::new(b.finish("")));
        let all = model.triangles.len() as u32;
        // Along x, through all of them.
        let ray = super::camera::Ray {
            origin: [-50.0, 5.1, 5.2],
            dir: X,
            t_min: 0.0,
        };
        let met = |body: Option<u32>| {
            let mut found = BTreeSet::new();
            let mut reach = f64::INFINITY;
            let bvh = &model.triangle_bvh;
            bvh.cast_in(body, &ray, &mut reach, |t, _| {
                found.insert(t);
            });
            found
        };
        let one = |body: u32| -> BTreeSet<u32> {
            let of = |t: &u32| model.face_slot[model.triangle_face[*t as usize] as usize];
            (0..all).filter(|t| of(t) == body).collect()
        };
        let mut together = BTreeSet::new();
        for body in 0..bodies as u32 {
            let found = met(Some(body));
            assert!(found.len() >= 4, "{bodies} {body}: both ends of it");
            assert!(found.is_subset(&one(body)), "{bodies} {body}");
            together.extend(found);
        }
        assert_eq!(met(None), together, "{bodies}");
        assert!(met(Some(bodies as u32)).is_empty());
    }
}

// ---------------------------------------------------------------------------
// Bodies that are not in their places
// ---------------------------------------------------------------------------

use datum_view_proto::{Arrangement, Moved, Pose};

use super::model::Apart;

/// The plate stays, the pin is pulled out and turned, the block lies on its side beside them.
fn poses() -> [Pose; 3] {
    let turned = |v: Vec3| Pose::turned(v).turn;
    [
        Pose::STILL,
        Pose::about([0.0, 0.0, 5.0], turned([0.3, -0.5, 1.1]), [-6.0, 3.0, 21.0]),
        Pose::about(
            [12.0, 6.0, 8.0],
            turned([0.0, 1.4, 0.0]),
            [22.0, -9.0, -4.0],
        ),
    ]
}

/// The nodes of the three are the first of the scene.
fn arrangement(poses: [Pose; 3]) -> Arrangement {
    let moved = (0u32..).zip(poses).filter(|(_, p)| !p.is_still());
    Arrangement {
        moved: moved.map(|(node, pose)| Moved { node, pose }).collect(),
        ..Arrangement::default()
    }
}

fn round_trip(pose: &Pose, p: Vec3) -> Vec3 {
    pose.inverse().point(p)
}

/// The same bodies, built where the poses put them, are found under every pixel, and each point
/// is said where it is in the design.
#[test]
fn a_displaced_part_is_found_where_it_stands_and_told_where_it_belongs() {
    let poses = poses();
    for (from, perspective) in [
        ([1.0, -1.0, 1.0], false),
        ([1.0, -1.0, 1.0], true),
        ([-0.4, -1.0, 0.3], true),
        ([0.0, 0.0, 1.0], false),
    ] {
        let mut built = Bench::new(demo::stood(poses), from);
        built.view.perspective = perspective;
        built.view.height = 90.0;
        let mut moved = Bench::new(demo::stood([Pose::STILL; 3]), from);
        moved.view = built.view;
        moved.shown.apart = Apart::new(&moved.model, &arrangement(poses));
        let (mut hits, mut snaps, mut parts) = (0, 0, BTreeSet::new());
        for i in 0..90 * 90 {
            let pos = [i % 90, i / 90].map(|k| 4.4 * f64::from(k) + 1.3);
            let (Some(a), Some(b)) = (built.picker().pick(pos), moved.picker().pick(pos)) else {
                let [a, b] = [&built, &moved].map(|x| x.picker().pick(pos).is_some());
                assert_eq!(a, b, "{pos:?}");
                continue;
            };
            assert_eq!((a.face, a.node), (b.face, b.node), "{pos:?}");
            let pose = &poses[built.model.face_slot[a.face as usize] as usize];
            let far = |p: Vec3, q: Vec3| length(sub(round_trip(pose, p), q));
            assert!(far(a.point, b.point) < 1e-4, "{pos:?}: {a:?} {b:?}");
            match (a.snap, b.snap) {
                (Snap::Corner(p), Snap::Corner(q)) => {
                    assert!(far(p, q) < 1e-4, "{pos:?}: {p:?} {q:?}");
                    snaps += 1;
                }
                (p, q) => assert_eq!(p, q, "{pos:?}"),
            }
            hits += 1;
            parts.insert(moved.model.face_body[b.face as usize]);
        }
        assert!(hits > 800 && snaps > 5, "{hits} {snaps}");
        assert_eq!(parts.len(), 3, "all of them are seen");
    }
}

/// Where a part was there is nothing now, and one in its place is found as if nothing had moved.
#[test]
fn what_is_in_its_place_is_found_as_before() {
    let from = [1.0, -1.0, 1.0];
    let plain = Bench::new(demo::machine(), from);
    let mut moved = Bench::new(demo::machine(), from);
    let last = *moved.model.bodies.last().unwrap();
    let away = Arrangement {
        moved: vec![Moved {
            node: last,
            pose: Pose::shifted([0.0, 0.0, 1e4]),
        }],
        ..Arrangement::default()
    };
    moved.shown.apart = Apart::new(&moved.model, &away);
    let without = Bench::new(demo::machine(), from).look(&[last], None);
    let mut found = 0;
    for i in 0..60 * 60 {
        let pos = [i % 60, i / 60].map(|k| 6.6 * f64::from(k) + 0.7);
        let (a, b) = (without.picker().pick(pos), moved.picker().pick(pos));
        assert_eq!(a, b, "{pos:?}");
        let before = plain.picker().pick(pos);
        found += usize::from(b.is_some() && before == b);
    }
    assert!(found > 500, "{found}");
    // Nothing moved at all: there is nothing to know.
    assert!(Apart::new(&moved.model, &Arrangement::default()).is_none());
}

/// A group that is moved takes along what is below it.
#[test]
fn a_moved_group_takes_its_parts_along() {
    let mut b = Builder::default();
    let group = b.node(None, NodeRole::Group, "group", "assembly");
    let part = b.node(Some(group), NodeRole::Part, "part", "box");
    b.block_in(part, [0.0; 3], [10.0; 3]);
    let model = Model::new(Arc::new(b.finish("")));
    let pose = Pose::shifted([0.0, 0.0, 30.0]);
    let moved = Arrangement {
        moved: vec![Moved { node: group, pose }],
        ..Arrangement::default()
    };
    let apart = Apart::new(&model, &moved).unwrap();
    assert_eq!(apart.bodies[0].pose.unwrap().0, pose);
    assert_eq!(apart.bounds.min[2], 30.0);
}
