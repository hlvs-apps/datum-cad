//! The points one measures from, against values worked out by hand: on solids that stand
//! straight and on slanted ones far from the origin, in parallel and perspective views.

use std::collections::BTreeSet;
use std::sync::Arc;

use datum_view_proto::{Curve, NamedView, NodeRole, Scene, SectionPlane, SnapKind, Surface};

use super::camera::View;
use super::demo::{Builder, Outline, Place, Seg};
use super::math::*;
use super::model::{Model, Shown};
use super::pick::Picker;
use super::plane::{spacing, Plane};
use super::section::Section;
use super::snap::{Aim, Aimed, Blind, Caught, Keys, Line, Snaps, Spot};

const SIZE: [f64; 2] = [800.0, 600.0];

const ALL: [SnapKind; 8] = [
    SnapKind::End,
    SnapKind::Intersection,
    SnapKind::Mid,
    SnapKind::Quad,
    SnapKind::Center,
    SnapKind::Perpendicular,
    SnapKind::Tangent,
    SnapKind::Edge,
];

/// The owner's tolerance is 1e-4 mm; what has a formula has to be right to rounding.
const RIGHT: f64 = 1e-9;

struct Bench {
    model: Model,
    shown: Shown,
    section: Option<Section>,
    view: View,
    aim: Aim,
    keys: Keys,
}

impl Bench {
    /// With 20 points of the screen to a mm.
    fn new(scene: Scene, from: Vec3) -> Bench {
        let model = Model::new(Arc::new(scene));
        let shown = Shown::new(&model, &BTreeSet::new(), None);
        let view = View {
            target: model.bounds.center(),
            height: 30.0,
            ..View::default()
        }
        .looking_from(from);
        let plane = Plane::of_view(NamedView::Top, [0.0; 3]).unwrap();
        Bench {
            model,
            shown,
            section: None,
            view,
            aim: Aim {
                snaps: Snaps::of(&ALL),
                from: None,
                line: None,
                plane,
            },
            keys: Keys::default(),
        }
    }

    fn cut(mut self, normal: Vec3, offset: f64) -> Bench {
        let plane = SectionPlane { normal, offset };
        self.shown = Shown::new(&self.model, &BTreeSet::new(), Some(&plane));
        self.section = Section::new(&self.model, &self.shown);
        self
    }

    fn only(mut self, kinds: &[SnapKind]) -> Bench {
        self.aim.snaps = Snaps::of(kinds);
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

    fn screen(&self, p: Vec3) -> [f64; 2] {
        self.view.project(p, SIZE).unwrap()
    }

    fn aimed(&self, pos: [f64; 2]) -> Aimed {
        self.picker().spot(pos, &self.aim, self.keys)
    }

    /// With the pointer where `p` is seen, some points off.
    fn at(&self, p: Vec3, off: [f64; 2]) -> Option<Spot> {
        let s = self.screen(p);
        self.aimed([s[0] + off[0], s[1] + off[1]]).spot
    }

    #[track_caller]
    fn must(&self, p: Vec3, off: [f64; 2], kind: SnapKind, want: Vec3) -> Caught {
        let s = self.at(p, off).expect("a point");
        assert_eq!(s.caught.snap, kind, "{:?}", s.caught);
        let d = length(sub(s.at, want));
        assert!(
            d < RIGHT,
            "{kind:?}: {d:.3e} mm off: {:?}, not {want:?}",
            s.at
        );
        assert!(!s.caught.asks);
        s.caught
    }
}

fn slanted() -> Place {
    Place {
        at: [8000.1, -3000.7, 512.3],
        x: [0.36, 0.48, -0.8],
        y: [-0.8, 0.6, 0.0],
        z: [0.48, 0.64, 0.6],
    }
}

fn put(place: &Place, v: Vec3) -> Vec3 {
    along(
        along(along(place.at, place.x, v[0]), place.y, v[1]),
        place.z,
        v[2],
    )
}

/// A plate of 24 x 16 x 4 with rounded corners of 2 and a bore of 3 in its middle.
fn plate(place: Place) -> Scene {
    let mut b = Builder::default();
    let part = b.node(None, NodeRole::Part, "plate", "cut");
    let bore = b.node(Some(part), NodeRole::Feature, "bore", "cylinder");
    b.extrude(
        part,
        place,
        &Outline::rounded(24.0, 16.0, 2.0),
        &[(bore, Outline::circle([0.0, 0.0], 3.0))],
        [0.0, 4.0],
    );
    b.finish("plate")
}

#[test]
fn every_snap_is_exact_wherever_the_part_stands() {
    for (place, perspective) in [
        (Place::at(0.0, 0.0, 0.0), false),
        (slanted(), false),
        (slanted(), true),
    ] {
        // From above, a little from the side: of the bore one sees the wall.
        let from = [0.25, -0.35, 1.0];
        let p = |x: f64, y: f64, z: f64| put(&place, [x, y, z]);
        let towards = sub(put(&place, from), place.at);
        let mut b = Bench::new(plate(place), towards);
        b.view.perspective = perspective;
        let off = [3.0, -4.0];
        // Where a side runs into the rounding.
        b.must(p(-10.0, -8.0, 4.0), off, SnapKind::End, p(-10.0, -8.0, 4.0));
        b.must(p(0.0, -8.0, 4.0), off, SnapKind::Mid, p(0.0, -8.0, 4.0));
        let s = 2.0_f64.sqrt();
        let arc = p(10.0 + s, 6.0 + s, 4.0);
        b.must(arc, [2.0, 1.0], SnapKind::Mid, arc);
        // The middle of the bore is empty; its rim and its wall name it as well.
        let c = b.must(p(0.0, 0.0, 4.0), off, SnapKind::Center, p(0.0, 0.0, 4.0));
        let face = &b.model.scene.faces[c.face.unwrap() as usize];
        assert_eq!(b.model.scene.nodes[face.node as usize].name, "bore");
        let rim = |deg: f64, z: f64| {
            let a = f64::to_radians(deg);
            p(3.0 * a.cos(), 3.0 * a.sin(), z)
        };
        let alone = |b: &Bench| b.only_at(&[SnapKind::Center]);
        alone(&b).must(rim(40.0, 4.0), [0.0; 2], SnapKind::Center, p(0.0, 0.0, 4.0));
        alone(&b).must(
            rim(100.0, 3.2),
            [0.0; 2],
            SnapKind::Center,
            p(0.0, 0.0, 4.0),
        );
        // The rounded corner is an arc, its face no bore.
        let corner = p(10.0, 6.0, 4.0);
        alone(&b).must(arc, [0.0; 2], SnapKind::Center, corner);
        // Anywhere on a straight edge: right on it, beside the pointer.
        let on = b.at(p(5.0, -8.0, 4.0), [0.0, 3.0]).unwrap();
        assert_eq!(on.caught.snap, SnapKind::Edge);
        let local = sub(on.at, place.at);
        let (x, y, z) = (
            dot(local, place.x),
            dot(local, place.y),
            dot(local, place.z),
        );
        assert!((y + 8.0).abs() < RIGHT && (z - 4.0).abs() < RIGHT);
        assert!((x - 5.0).abs() < 0.2, "{x}");
        // Anywhere on the face, exactly under the pointer.
        let on = p(6.0, 3.0, 4.0);
        b.must(on, [0.0; 2], SnapKind::Face, on);
        // With snapping off also right beside a corner.
        b.keys.free = true;
        let on = p(-9.9, -7.9, 4.0);
        b.must(on, [0.0; 2], SnapKind::Face, on);
    }
}

impl Bench {
    /// The same view with only these snaps.
    fn only_at(&self, kinds: &[SnapKind]) -> Bench {
        Bench {
            model: Model::new(self.model.scene.clone()),
            shown: Shown::new(
                &self.model,
                &BTreeSet::new(),
                self.shown.cut.map(|c| c.plane()).as_ref(),
            ),
            section: Section::new(&self.model, &self.shown),
            view: self.view,
            aim: Aim {
                snaps: Snaps::of(kinds),
                ..self.aim
            },
            keys: self.keys,
        }
    }
}

#[test]
fn quadrants_are_the_outermost_points_of_a_circle() {
    let b = Bench::new(plate(Place::at(0.0, 0.0, 0.0)), [0.0, 0.0, 1.0]);
    for q in [[3.0, 0.0], [0.0, 3.0], [-3.0, 0.0], [0.0, -3.0]] {
        let q = [q[0], q[1], 4.0];
        b.must(q, [4.0, 4.0], SnapKind::Quad, q);
    }
    // Slanted there are six: the highest and the lowest of the rim as well.
    let place = slanted();
    let b = Bench::new(plate(place), place.z);
    let up = sub([0.0, 0.0, 1.0], scale(place.z, place.z[2]));
    let highest = along(put(&place, [0.0, 0.0, 4.0]), unit(up).unwrap(), 3.0);
    b.must(highest, [2.0, 3.0], SnapKind::Quad, highest);
    for k in 0..720 {
        let a = f64::from(k).to_radians() / 2.0;
        let p = put(&place, [3.0 * a.cos(), 3.0 * a.sin(), 4.0]);
        assert!(p[2] <= highest[2] + RIGHT);
    }
}

#[test]
fn perpendiculars_and_tangents_start_at_the_point_before() {
    for place in [Place::at(0.0, 0.0, 0.0), slanted()] {
        let p = |x: f64, y: f64, z: f64| put(&place, [x, y, z]);
        let mut b = Bench::new(plate(place), place.z);
        b.aim.from = Some(p(5.0, 2.0, 4.0));
        // On a side of the plate.
        let foot = p(5.0, -8.0, 4.0);
        b.must(foot, [3.0, 2.0], SnapKind::Perpendicular, foot);
        // On the rim of the bore: towards the point, and on the far side.
        let l = 29.0_f64.sqrt();
        let near = p(15.0 / l, 6.0 / l, 4.0);
        let far = p(-15.0 / l, -6.0 / l, 4.0);
        b.must(near, [1.0, 1.0], SnapKind::Perpendicular, near);
        b.must(far, [1.0, -1.0], SnapKind::Perpendicular, far);
        // From a point of the rim's plane two lines touch the circle.
        b.aim.from = Some(p(7.0, 0.0, 4.0));
        let x = 9.0 / 7.0;
        for y in [1.0, -1.0] {
            let t = p(x, y * (9.0 - x * x).sqrt(), 4.0);
            let c = b
                .only_at(&[SnapKind::Tangent])
                .must(t, [2.0, 1.0], SnapKind::Tangent, t);
            assert!(c.edge.is_some());
        }
        // From above no line can: it would have to leave the plane of the circle.
        b.aim.from = Some(p(7.0, 0.0, 9.0));
        let t = p(x, (9.0 - x * x).sqrt(), 4.0);
        assert_ne!(b.at(t, [0.0; 2]).unwrap().caught.snap, SnapKind::Tangent);
        // Straight down onto the face.
        let foot = p(7.0, 0.0, 4.0);
        b.must(foot, [4.0, 4.0], SnapKind::Perpendicular, foot);
        // Too far to take, it is shown all the same.
        let there = b.screen(p(8.5, 2.5, 4.0));
        let aimed = b.aimed(there);
        assert_eq!(aimed.spot.unwrap().caught.snap, SnapKind::Face);
        assert!(length(sub(aimed.foot.unwrap(), foot)) < RIGHT);
        // Where the face has a hole there is no foot.
        b.aim.from = Some(p(1.0, 1.0, 9.0));
        let aimed = b.aimed(b.screen(p(3.4, 1.0, 4.0)));
        assert_ne!(
            aimed.spot.unwrap().caught.snap,
            SnapKind::Perpendicular,
            "{aimed:?}"
        );
    }
}

/// A turned part: a cylinder of 5, a cone to 2 and a ball on top, on a slanted axis.
fn turned(place: Place) -> Scene {
    let mut b = Builder::default();
    let part = b.node(None, NodeRole::Part, "pin", "revolve");
    b.revolve(
        part,
        place,
        &Outline {
            start: [0.0, 0.0],
            segs: vec![
                Seg::Line([5.0, 0.0]),
                Seg::Line([5.0, 4.0]),
                Seg::Arc([4.0, 4.0], 90.0),
                Seg::Line([2.0, 8.0]),
                Seg::Arc([0.0, 8.0], 90.0),
                Seg::Line([0.0, 0.0]),
            ],
        },
    );
    b.finish("pin")
}

/// How far a point is from the true surface of [`turned`] at its height.
fn off_turned(local: Vec3) -> f64 {
    let (r, z) = (local[0].hypot(local[1]), local[2]);
    if z < 4.0 {
        r - 5.0
    } else if r >= 4.0 {
        (r - 4.0).hypot(z - 4.0) - 1.0
    } else if z < 8.0 {
        // The line from (4, 5) to (2, 8).
        ((r - 4.0) * 3.0 + (z - 5.0) * 2.0) / 13.0_f64.sqrt()
    } else {
        r.hypot(z - 8.0) - 2.0
    }
}

#[test]
fn a_free_point_lies_on_the_true_surface_under_the_pointer() {
    for place in [Place::at(0.0, 0.0, 0.0), slanted()] {
        for perspective in [false, true] {
            let mut b = Bench::new(turned(place), [1.0, -2.0, 0.6]);
            b.view.perspective = perspective;
            b.keys.free = true;
            let mut worst = 0.0_f64;
            let (mut seen, mut grazed) = (0, 0);
            for i in 0..80 {
                for k in 0..60 {
                    let pos = [f64::from(i) * 10.0 + 3.0, f64::from(k) * 10.0 + 3.0];
                    let Some(s) = b.aimed(pos).spot else {
                        continue;
                    };
                    if s.caught.snap != SnapKind::Face {
                        continue;
                    }
                    let d = sub(s.at, place.at);
                    let local = [dot(d, place.x), dot(d, place.y), dot(d, place.z)];
                    if local[2].abs() < 1e-6 {
                        continue;
                    }
                    // Right at a border the triangles may already be those of the next face.
                    if [4.0, 5.0, 8.0].iter().any(|z| (local[2] - z).abs() < 0.06) {
                        continue;
                    }
                    worst = worst.max(off_turned(local).abs());
                    let at = b.view.project(s.at, SIZE).unwrap();
                    let beside = (at[0] - pos[0]).hypot(at[1] - pos[1]);
                    // At the very rim of a round thing the line of sight may miss it.
                    assert!(beside < 1.5, "{beside} at {local:?}");
                    grazed += usize::from(beside > 1e-6);
                    seen += 1;
                }
            }
            assert!(seen > 200 && grazed < seen / 50, "{grazed} of {seen}");
            assert!(worst < 1e-8, "{worst:.3e}");
        }
    }
}

#[test]
fn a_cut_is_measured_at_its_outline_its_corners_and_anywhere_on_it() {
    let place = slanted();
    let p = |x: f64, y: f64, z: f64| put(&place, [x, y, z]);
    // Through the axis of the bore, so the cut shows two walls 8 to 9 wide.
    let offset = dot(place.y, place.at);
    let back = scale(place.y, -1.0);
    let b = Bench::new(plate(place), back).cut(back, -offset);
    let mut b = b;
    // Where the edge of the top goes through the plane, and the rim of the bore.
    for (x, z) in [(12.0, 4.0), (3.0, 4.0), (-3.0, 0.0), (-12.0, 0.0)] {
        b.must(
            p(x, 0.0, z),
            [3.0, 3.0],
            SnapKind::Intersection,
            p(x, 0.0, z),
        );
    }
    // On the outline, and right across to the other wall: its thickness.
    let wall = b.at(p(12.0, 0.0, 1.4), [-2.0, 0.0]).unwrap();
    assert_eq!(wall.caught.snap, SnapKind::Edge);
    let d = sub(wall.at, place.at);
    assert!((dot(d, place.x) - 12.0).abs() < RIGHT && dot(d, place.y).abs() < RIGHT);
    b.aim.from = Some(wall.at);
    let z = dot(d, place.z);
    let other = b.must(
        p(3.0, 0.0, z),
        [2.0, 3.0],
        SnapKind::Perpendicular,
        p(3.0, 0.0, z),
    );
    assert!((length(sub(other.at, wall.at)) - 9.0).abs() < RIGHT);
    // Anywhere on the cut surface.
    let on = p(7.0, 0.0, 2.0);
    b.must(on, [0.0; 2], SnapKind::Cut, on);
    // What was cut away is gone: the middle of the edge in front of the plane too.
    let gone = b.at(p(0.0, -8.0, 4.0), [0.0; 2]).unwrap();
    assert_ne!(gone.caught.snap, SnapKind::Mid);
}

#[test]
fn a_round_outline_in_a_cut_has_a_middle_and_quadrants() {
    // Square to the axis of a turned part: at height 2 a circle of 5, at 6.5 one of 3 on the
    // cone, at 9 one on the ball.
    for (z, r) in [(2.0, 5.0), (6.5, 3.0), (9.0, 3.0_f64.sqrt())] {
        for place in [Place::at(0.0, 0.0, 0.0), slanted()] {
            let offset = dot(place.z, put(&place, [0.0, 0.0, z]));
            let b = Bench::new(turned(place), place.z).cut(place.z, offset);
            let middle = put(&place, [0.0, 0.0, z]);
            let a = 0.6_f64;
            let on = put(&place, [r * a.cos(), r * a.sin(), z]);
            let c = b.only_at(&[SnapKind::Center]);
            c.must(on, [0.0; 2], SnapKind::Center, middle);
            let edge = b.only_at(&[SnapKind::Edge]);
            let s = edge.at(on, [0.0; 2]).unwrap();
            assert!(!s.caught.asks);
            let d = sub(s.at, middle);
            assert!((length(d) - r).abs() < RIGHT && dot(d, place.z).abs() < RIGHT);
            // Straight through the middle from there: the diameter.
            let mut across = b.only_at(&[SnapKind::Perpendicular]);
            across.aim.from = Some(s.at);
            let far = sub(scale(middle, 2.0), s.at);
            across.must(far, [2.0, 2.0], SnapKind::Perpendicular, far);
        }
    }
    let b = Bench::new(turned(Place::at(0.0, 0.0, 0.0)), [0.0, 0.0, 1.0]);
    let b = b.cut([0.0, 0.0, 1.0], 2.0);
    let q = [0.0, 5.0, 2.0];
    b.must(q, [3.0, 3.0], SnapKind::Quad, q);
}

/// How far a point of the wall of the bore in [`plate`] is beyond the ends of that wall.
fn beyond_wall(p: Vec3) -> f64 {
    assert!((p[0].hypot(p[1]) - 3.0).abs() < RIGHT, "{p:?}");
    (-p[2]).max(p[2] - 4.0)
}

/// The surface of a wall goes on beyond the wall, and behind a point of it out there one sees the
/// wall on the other side.
#[test]
fn a_perpendicular_ends_on_the_face_and_not_beyond_it() {
    let mut b = Bench::new(plate(Place::at(0.0, 0.0, 0.0)), [0.4, -0.2, 0.5]);
    let mut b = {
        b.view.target = [0.0, 0.0, 4.0];
        b.view.height = 12.0;
        b.only(&[SnapKind::Perpendicular])
    };
    let mut caught = 0;
    for cut in [false, true] {
        if cut {
            b = b.cut([0.6, -0.8, 0.0], 0.0);
        }
        for from in [[1.0, 0.5, 4.6], [-1.0, -0.5, 6.0], [0.4, 1.0, 3.0]] {
            b.aim.from = Some(from);
            for i in 0..80 {
                for k in 0..60 {
                    let a = b.aimed([f64::from(i) * 10.0 + 3.0, f64::from(k) * 10.0 + 3.0]);
                    let perp = |s: &Spot| s.caught.snap == SnapKind::Perpendicular;
                    let spot = a.spot.filter(perp).filter(|s| {
                        let face = s.caught.face.unwrap() as usize;
                        let face = &b.model.scene.faces[face].surface;
                        s.caught.edge.is_none() && !matches!(face, Surface::Plane { .. })
                    });
                    if let Some(s) = spot {
                        caught += 1;
                        assert!(beyond_wall(s.at) < RIGHT, "{from:?} cut {cut}: {:?}", s.at);
                    }
                }
            }
        }
    }
    assert!(caught > 3, "{caught}");
}

/// A round hole is drawn with straight pieces, so a little smaller than it is, and a disc too.
#[test]
fn a_round_border_is_where_it_is_and_not_where_it_is_drawn() {
    let top = [0.0, 0.0, 1.0];
    let mut s = Builder::default();
    let disc = s.node(None, NodeRole::Part, "disc", "cylinder");
    let hole = s.node(Some(disc), NodeRole::Feature, "hole", "cylinder");
    s.extrude(
        disc,
        Place::at(0.0, 0.0, 0.0),
        &Outline::circle([0.0, 0.0], 9.0),
        &[(hole, Outline::circle([0.0, 0.0], 5.0))],
        [0.0, 2.0],
    );
    let mut b = Bench::new(s.finish("disc"), top).only(&[SnapKind::Perpendicular]);
    b.view.height = 6.0;
    let points = b.model.scene.mesh.edge_points.clone();
    let (mut holes, mut rims) = (0, 0);
    for w in points.windows(2) {
        let [p, q] = [wide(w[0]), wide(w[1])];
        let middle = lerp(p, q, 0.5);
        let (r, full) = (middle[0].hypot(middle[1]), p[0].hypot(p[1]));
        if p[2] != 2.0 || q[2] != 2.0 || full - r < 1e-3 || full - r > 0.05 {
            continue;
        }
        // Half way between the border as it is drawn and as it is.
        let between = scale([middle[0], middle[1], 0.0], (r + full) / 2.0 / r);
        let foot = add(between, [0.0, 0.0, 2.0]);
        b.aim.from = Some(add(foot, [0.0, 0.0, 3.0]));
        // Over the material beside it.
        let inwards = if full < 7.0 { 1.0 } else { -1.0 };
        let beside = along(foot, between, inwards * 0.06 / length(between));
        b.view.target = foot;
        let spot = b.at(beside, [0.0; 2]);
        let on_face = |c: &Caught| c.snap == SnapKind::Perpendicular && c.edge.is_none();
        let found = spot.is_some_and(|s| on_face(&s.caught));
        // In the hole there is none, at the rim there is.
        assert_eq!(found, full > 7.0, "{foot:?}: {spot:?}");
        let many = if full < 7.0 { &mut holes } else { &mut rims };
        *many += 1;
        // What one points at by eye where the hole is drawn too small lies on its border.
        if full < 7.0 {
            let s = b.only_at(&[]).at(foot, [0.0; 2]).unwrap();
            assert_eq!(s.caught.snap, SnapKind::Face);
            assert!((s.at[0].hypot(s.at[1]) - 5.0).abs() < RIGHT, "{:?}", s.at);
        }
    }
    assert!(holes > 10 && rims > 10, "{holes} {rims}");
}

/// The rounded corner of a plate is a quarter of a cylinder.
#[test]
fn a_line_touches_only_the_part_of_the_round_that_is_there() {
    let (z, r) = (2.0, 2.0);
    let b = Bench::new(plate(Place::at(0.0, 0.0, 0.0)), [0.0, 0.0, 1.0]);
    let mut b = b.cut([0.0, 0.0, 1.0], z).only(&[SnapKind::Tangent]);
    // From beyond the corner one of the two is on it, from the middle none.
    for (from, there) in [
        ([13.0, -2.0, z], 1),
        ([0.0, 0.0, z], 0),
        ([11.6, 7.6, z], 2),
    ] {
        b.aim.from = Some(from);
        let (dx, dy) = (from[0] - 10.0, from[1] - 6.0);
        let (toward, open) = (dy.atan2(dx), (r / dx.hypot(dy)).acos());
        let touched = [open, -open].map(|a| {
            let (s, c) = (toward + a).sin_cos();
            let at = [10.0 + r * c, 6.0 + r * s, z];
            let spot = b.at(at, [0.0; 2]);
            let found = spot.is_some_and(|s| s.caught.snap == SnapKind::Tangent);
            assert!(!found || (s >= 0.0 && c >= 0.0), "{from:?}: {spot:?}");
            found
        });
        assert_eq!(touched.iter().filter(|t| **t).count(), there, "{from:?}");
    }
}

/// A bore whose upper end is no circle, under a plane that is above it.
#[test]
fn a_cut_gives_a_bore_no_middle_where_it_does_not_reach() {
    let mut scene = plate(Place::at(0.0, 0.0, 0.0));
    for e in &mut scene.edges {
        let at = e.points as usize;
        let high = scene.mesh.edge_points[at][2] == 4.0;
        if matches!(e.curve, Curve::Circle { radius: 3.0, .. }) && high {
            let name = "ellipse".into();
            e.curve = Curve::Other { name };
        }
    }
    let b = Bench::new(scene, [0.5, -0.3, 1.0]).only(&[SnapKind::Center]);
    let wall = [-3.0 * 0.6, 3.0 * 0.8, 3.0];
    let end = [0.0; 3];
    b.must(wall, [0.0; 2], SnapKind::Center, end);
    let b = b.cut([0.0, 0.0, 1.0], 4.5);
    b.must(wall, [0.0; 2], SnapKind::Center, end);
    // Where it is cut it has one.
    let b = b.cut([0.0, 0.0, 1.0], 3.5);
    b.must(wall, [0.0; 2], SnapKind::Center, [0.0, 0.0, 3.5]);
}

/// Cut at a slant a cylinder shows an ellipse, which only the two surfaces together describe.
#[test]
fn the_outline_of_a_slanted_cut_lies_on_both_surfaces() {
    let n = unit([0.2, 0.0, 1.0]).unwrap();
    let b = Bench::new(turned(Place::at(0.0, 0.0, 0.0)), n).cut(n, 2.0 * n[2]);
    let b = b.only(&[SnapKind::Edge]);
    for deg in [10.0_f64, 75.0, 200.0, 290.0] {
        let a = deg.to_radians();
        let (x, y) = (5.0 * a.cos(), 5.0 * a.sin());
        let p = [x, y, 2.0 - 0.2 * x];
        let s = b.at(p, [0.0; 2]).unwrap();
        assert_eq!(s.caught.snap, SnapKind::Edge, "{deg}");
        assert!((s.at[0].hypot(s.at[1]) - 5.0).abs() < RIGHT);
        assert!((dot(s.at, n) - 2.0 * n[2]).abs() < RIGHT, "{deg} {s:?}");
        assert!(length(sub(s.at, p)) < 0.15);
    }
    // Across the ellipse from the middle: its shorter half axis is the radius.
    let mut b = b.only_at(&[SnapKind::Perpendicular]);
    b.aim.from = Some([0.0, 0.0, 2.0]);
    let foot = [0.0, 5.0, 2.0];
    b.must(foot, [3.0, 2.0], SnapKind::Perpendicular, foot);
    let long = [5.0, 0.0, 1.0];
    b.must(long, [2.0, 3.0], SnapKind::Perpendicular, long);
}

#[test]
fn edges_of_two_parts_meet_where_they_cross() {
    let mut b = Builder::default();
    b.block("plate", [0.0, 0.0, 0.0], [20.0, 12.0, 2.0]);
    b.block("bar", [6.0, -3.0, 2.0], [9.5, 15.0, 4.0]);
    let disc = b.node(None, NodeRole::Part, "disc", "cylinder");
    b.extrude(
        disc,
        Place::at(20.0, 5.0, 2.0),
        &Outline::circle([0.0, 0.0], 2.5),
        &[],
        [0.0, 1.0],
    );
    // From below one sees where the bar leaves the plate.
    let b = Bench::new(b.finish("crossing"), [0.2, -0.3, -1.0]);
    let p = [9.5, 0.0, 2.0];
    let spot = b.at(p, [2.0, -3.0]);
    assert_eq!(spot.map(|s| s.caught.snap), Some(SnapKind::Intersection));
    b.must(p, [2.0, -3.0], SnapKind::Intersection, p);
    let rim = [20.0, 2.5, 2.0];
    b.only_at(&[SnapKind::Intersection])
        .must(rim, [2.0, 2.0], SnapKind::Intersection, rim);
}

#[test]
fn the_nearest_point_wins_and_the_rank_only_among_equals() {
    // A tab of 0.8 mm: its corners and the middle between them are 8 points apart.
    let mut b = Builder::default();
    b.block("tab", [0.0, 0.0, 0.0], [10.0, 0.8, 1.0]);
    let b = Bench::new(b.finish("tab"), [0.0, 0.0, 1.0]);
    let (end, mid) = ([10.0, 0.0, 1.0], [10.0, 0.4, 1.0]);
    b.must(end, [1.0, 0.0], SnapKind::End, end);
    // Short as the edge is, its middle takes only what is right on it, and loses to a corner
    // just as near.
    b.must(mid, [0.0, 0.0], SnapKind::Mid, mid);
    let between = [10.0, 0.2, 1.0];
    b.must(between, [0.0, 0.0], SnapKind::End, end);
    // Nothing sticks: what was found before makes no difference.
    let far = b.at([5.0, 0.0, 1.0], [40.0, -3.0]).unwrap();
    assert_eq!(far.caught.snap, SnapKind::Edge);
    let none = b.only_at(&[]);
    assert_eq!(
        none.at(end, [-1.0, -1.0]).unwrap().caught.snap,
        SnapKind::Face
    );
}

#[test]
fn a_finger_reaches_farther_than_a_mouse() {
    let mut b = Bench::new(plate(Place::at(0.0, 0.0, 0.0)), [0.0, 0.0, 1.0]);
    let (p, off) = ([0.0, -8.0, 4.0], [0.0, -15.0]);
    assert_eq!(b.at(p, off).unwrap().caught.snap, SnapKind::Face);
    b.keys.touch = true;
    b.must(p, off, SnapKind::Mid, p);
}

#[test]
fn nothing_is_caught_behind_the_model_or_on_hidden_parts() {
    let mut s = Builder::default();
    s.block("front", [-10.0, 0.0, -5.0], [10.0, 2.0, 5.0]);
    let back = s.block("back", [-4.0, 5.0, -3.0], [4.0, 7.0, 3.0]);
    let beside = s.block("beside", [11.0, 5.0, -3.0], [14.0, 7.0, 3.0]);
    let mut b = Bench::new(s.finish("two"), [0.0, -1.0, 0.0]);
    let corner = [4.0, 5.0, 3.0];
    assert_eq!(
        b.at(corner, [1.0, 1.0]).unwrap().caught.snap,
        SnapKind::Face
    );
    let seen = [11.0, 5.0, 3.0];
    b.must(seen, [1.0, 1.0], SnapKind::End, seen);
    b.shown = Shown::new(&b.model, &BTreeSet::from([beside, back]), None);
    let spot = b.at(seen, [1.0, 1.0]);
    assert!(spot.is_none_or(|s| s.caught.face.is_none()), "{spot:?}");
}

// ---- empty space ---------------------------------------------------------------------------

fn small() -> Scene {
    let mut b = Builder::default();
    b.block("cube", [0.0, 0.0, 0.0], [2.0, 2.0, 2.0]);
    b.finish("cube")
}

/// Every plane one can choose, moved and slanted ones too.
fn planes() -> Vec<Plane> {
    use NamedView::*;
    let mut all: Vec<Plane> = [Top, Bottom, Front, Back, Right, Left]
        .into_iter()
        .flat_map(|v| [[0.0; 3], [3.0, -7.25, 11.5]].map(|o| Plane::of_view(v, o).unwrap()))
        .collect();
    all.push(Plane::facing([0.48, 0.64, 0.6], [5.0, 1.0, -2.0]));
    all
}

#[test]
fn in_empty_space_the_point_lies_on_the_plane_under_the_pointer() {
    for plane in planes() {
        let [u, v, n] = plane.axes();
        assert!(length(sub(cross(u, v), n)) < 1e-12);
        assert!([u, v, n].iter().all(|a| (length(*a) - 1.0).abs() < 1e-12));
        for perspective in [false, true] {
            // Over the shoulder of the plane, not square to it.
            let from = along(along(n, u, 0.4), v, -0.7);
            let mut b = Bench::new(small(), from);
            b.view.perspective = perspective;
            b.view.target = plane.point([40.0, 30.0, 0.0]);
            b.aim.plane = plane;
            for (x, y) in [(40.0, 30.0), (46.5, 33.25), (31.0, 24.0)] {
                let p = plane.point([x, y, 0.0]);
                let s = b.at(p, [0.0; 2]).expect("a point");
                assert_eq!(s.caught.snap, SnapKind::Free);
                assert!(length(sub(s.at, p)) < RIGHT, "{plane:?}: {:?} {p:?}", s.at);
            }
        }
    }
}

#[test]
fn a_plane_seen_edge_on_gives_no_wild_points() {
    for perspective in [false, true] {
        let mut b = Bench::new(small(), [0.0, -1.0, 0.0]);
        b.view.perspective = perspective;
        b.view.target = [100.0, 0.0, 0.0];
        for y in [10.0, 290.0, 310.0, 590.0] {
            let a = b.aimed([400.0, y]);
            assert_eq!(a.spot, None, "{y}");
            assert_eq!(a.blind, Some(Blind::Plane));
        }
    }
    // In perspective the plane runs to a horizon. Short of it the points are near enough to
    // mean something, beyond it there is none.
    let mut b = Bench::new(small(), [0.0, -1.0, 0.18]);
    b.view.perspective = true;
    b.view.target = [100.0, 0.0, 0.0];
    let mut last = None;
    for y in (0..600).rev() {
        match b.aimed([400.0, f64::from(y)]).spot {
            Some(s) => {
                assert!(last != Some(false), "a point above the horizon");
                assert!(length(sub(s.at, b.view.target)) < 20.0 * b.view.distance());
                last = Some(true);
            }
            None => last = Some(false),
        }
    }
    assert_eq!(last, Some(false));
}

#[test]
fn the_grid_follows_the_zoom_and_its_crossings_catch() {
    let mut b = Bench::new(small(), [0.0, 0.0, 1.0]);
    for (height, step) in [(5.0, 0.1), (30.0, 1.0), (600.0, 10.0), (5000.0, 100.0)] {
        b.view.height = height;
        assert_eq!(spacing(&b.view, SIZE), step, "{height}");
        let points = step * SIZE[1] / height;
        assert!(points >= 10.0, "{points}");
    }
    b.view.target = [40.0, 30.0, 0.0];
    b.view.height = 30.0;
    let near = [43.3, 27.8, 0.0];
    assert_eq!(b.at(near, [0.0; 2]).unwrap().caught.snap, SnapKind::Free);
    b.aim.snaps = b.aim.snaps.with(SnapKind::Grid, true);
    b.must(near, [0.0; 2], SnapKind::Grid, [43.0, 28.0, 0.0]);
    // On a moved plane the grid starts at its origin.
    b.aim.plane.origin = [0.25, 0.5, 3.0];
    let p = [43.3, 27.8, 3.0];
    b.must(p, [0.0; 2], SnapKind::Grid, [43.25, 27.5, 3.0]);
    b.view.height = 3.0;
    b.view.target = [40.0, 30.0, 3.0];
    let p = [40.33, 30.18, 3.0];
    b.must(p, [0.0; 2], SnapKind::Grid, [40.35, 30.2, 3.0]);
    // The model goes before the grid.
    b.view.height = 30.0;
    b.view.target = [1.0, 1.0, 2.0];
    b.must([2.0, 2.0, 2.0], [4.0, -4.0], SnapKind::End, [2.0, 2.0, 2.0]);
}

#[test]
fn shift_keeps_to_the_axis_nearest_to_the_pointer() {
    for perspective in [false, true] {
        for plane in planes() {
            let mut b = Bench::new(small(), [0.8, -1.0, 0.7]);
            b.view.perspective = perspective;
            b.aim.plane = plane;
            let from = plane.point([20.0, 30.0, 0.0]);
            b.view.target = from;
            b.aim.from = Some(from);
            b.keys.axis = true;
            for axis in plane.axes() {
                if dot(axis, b.view.back).abs() > 0.97 {
                    continue;
                }
                let p = along(from, axis, 4.5);
                // Beside the axis by less than to any other.
                let s = b.at(p, [2.0, -2.0]).expect("a point");
                let line = s.line.expect("a line");
                assert!(dot(line.dir, axis).abs() > 1.0 - 1e-12, "{plane:?}");
                let far = dot(sub(s.at, from), axis);
                assert!((far - 4.5).abs() < 0.3, "{far}");
                assert!(length(sub(s.at, along(from, axis, far))) < RIGHT);
                // Without the key the point is free.
                b.keys.axis = false;
                let free = b.at(p, [2.0, -2.0]);
                assert!(free.is_none_or(|s| s.line.is_none()));
                b.keys.axis = true;
            }
        }
    }
}

#[test]
fn a_kept_direction_takes_its_length_from_what_is_caught() {
    for perspective in [false, true] {
        let mut b = Bench::new(plate(Place::at(0.0, 0.0, 0.0)), [0.3, -0.5, 1.0]);
        b.view.perspective = perspective;
        let from = [-10.0, -8.0, 4.0];
        let dir = unit([3.0, 1.0, 0.0]).unwrap();
        b.aim.from = Some(from);
        let line = Line { through: from, dir };
        b.aim.line = Some(line);
        // As far along as the corner over there, not to it.
        let corner = [10.0, 8.0, 4.0];
        let s = b.at(corner, [2.0, 2.0]).unwrap();
        assert_eq!(s.caught.snap, SnapKind::End);
        assert!(length(sub(s.caught.at, corner)) < RIGHT);
        let far = dot(sub(corner, from), dir);
        assert!(length(sub(s.at, along(from, dir, far))) < RIGHT);
        // Over the empty face only the pointer counts.
        let p = along(from, dir, 7.0);
        let s = b.at(p, [0.0; 2]).unwrap();
        assert_eq!(s.caught.snap, SnapKind::Free);
        assert!(length(sub(s.at, p)) < RIGHT, "{:?}", s.at);
    }
    // A face square to the line is all at one height, so anywhere on it will do.
    let mut b = Bench::new(plate(Place::at(0.0, 0.0, 0.0)), [0.3, -0.5, 1.0]);
    b.aim.from = Some([0.0, 0.0, -20.0]);
    b.keys.axis = true;
    b.aim.line = Some(Line {
        through: [0.0, 0.0, -20.0],
        dir: [0.0, 0.0, 1.0],
    });
    let s = b.at([8.0, -5.0, 4.0], [0.0; 2]).unwrap();
    assert_eq!(s.caught.snap, SnapKind::Face);
    assert!(length(sub(s.at, [0.0, 0.0, 4.0])) < RIGHT);
}

#[test]
fn a_direction_seen_end_on_gives_no_point() {
    let mut b = Bench::new(small(), [0.0, 0.0, 1.0]);
    b.aim.line = Some(Line {
        through: [1.0, 1.0, 0.0],
        dir: [0.0, 0.0, 1.0],
    });
    let a = b.aimed([100.0, 100.0]);
    assert_eq!((a.spot, a.blind), (None, Some(Blind::Line)));

    // In perspective a line runs to a point of the picture. Near that there is no length to
    // choose either.
    b = Bench::new(small(), [0.0, -1.0, 0.1]);
    b.view.perspective = true;
    b.aim.line = Some(Line {
        through: [1.0, 1.0, -8.0],
        dir: [0.0, 1.0, 0.0],
    });
    for y in 0..600 {
        if let Some(s) = b.aimed([400.0, f64::from(y)]).spot {
            assert!(
                b.view.depth(s.at) < 20.0 * b.view.distance(),
                "{y}: {:?}",
                s.at
            );
        }
    }
}

/// With the key for it one points through the model at the plane below it, and snaps all the
/// same.
#[test]
fn the_plane_can_be_pointed_at_through_the_model() {
    let mut b = Bench::new(plate(Place::at(0.0, 0.0, 0.0)), [0.3, -0.5, 1.0]);
    b.aim.plane = Plane::of_view(NamedView::Top, [0.0, 0.0, -3.0]).unwrap();
    let p = [6.0, 2.0, -3.0];
    assert_eq!(b.at(p, [0.0; 2]).unwrap().caught.snap, SnapKind::Face);
    b.keys.plane = true;
    b.must(p, [0.0; 2], SnapKind::Free, p);
    let corner = [10.0, 8.0, 4.0];
    b.must(corner, [2.0, 2.0], SnapKind::End, corner);
}

#[test]
fn the_automatic_plane_faces_the_viewer_and_is_calm() {
    use NamedView::*;
    let best = |from: Vec3, now| Plane::best(unit(from).unwrap(), now);
    for (from, view) in [
        ([0.1, -0.2, 1.0], Top),
        ([0.1, -0.2, -1.0], Bottom),
        ([0.3, -1.0, 0.2], Front),
        ([0.3, 1.0, 0.2], Back),
        ([1.0, 0.2, 0.2], Right),
        ([-1.0, 0.2, 0.2], Left),
    ] {
        assert_eq!(best(from, Top), view);
    }
    // From the corner three are as good: whatever it is, it stays.
    for now in [Top, Front, Right] {
        assert_eq!(best([1.0, -1.05, 1.1], now), now);
    }
}

/// How long one move of the pointer takes to find its point. For people:
///
/// ```sh
/// datum __display-build <design> --out DIR
/// DATUM_VIEW_SCENE=DIR/scene.bin cargo test --release -p datum-view one_move -- --ignored --nocapture
/// ```
#[test]
#[ignore = "measures, and needs a scene"]
fn one_move_of_the_pointer() {
    let path = std::env::var_os("DATUM_VIEW_SCENE").expect("a scene.bin");
    let scene = datum_view_proto::decode_scene(&std::fs::read(path).unwrap()).unwrap();
    let edges = scene.edges.len();
    let mut b = Bench::new(scene, [1.0, -1.0, 0.8]);
    let size = b.model.size();
    println!("{} triangles, {edges} edges", b.model.triangles.len());
    let middle = b.model.bounds.center();
    let half = b.model.bounds.half();
    let cut = b.model.bounds.center()[1];
    for (section, perspective) in [(false, false), (true, false), (true, true)] {
        if section {
            b = b.cut([0.0, -1.0, 0.0], -cut);
        }
        b.view.perspective = perspective;
        for zoom in [1.0, 2.5, 6.0, 16.0] {
            b.view.height = size / zoom;
            // Where there is something to see: the first surface in the middle of the whole.
            b.view.target = middle;
            if let Some(s) = b.aimed([0.5 * SIZE[0], 0.5 * SIZE[1]]).spot {
                b.view.target = s.caught.at;
            }
            for from in [false, true] {
                b.aim.from = from.then_some(along(middle, half, 0.3));
                let mut times = Vec::new();
                for i in 0..80 {
                    for k in 0..60 {
                        let pos = [f64::from(i) * 10.0 + 1.7, f64::from(k) * 10.0 + 2.3];
                        // Other programs take time too: the quickest of three counts.
                        let (mut spent, mut spot) = (f64::MAX, None);
                        for _ in 0..3 {
                            let t = std::time::Instant::now();
                            spot = b.aimed(pos).spot;
                            spent = spent.min(t.elapsed().as_secs_f64() * 1e3);
                        }
                        if spot.is_some_and(|s| s.caught.face.is_some()) {
                            times.push(spent);
                        }
                    }
                }
                if times.is_empty() {
                    continue;
                }
                times.sort_by(f64::total_cmp);
                let at = |q: f64| times[((times.len() - 1) as f64 * q) as usize];
                println!(
                    "cut {section:5} perspective {perspective:5} zoom {zoom:4} second point {from:5}: \
                     {} moves, median \
                     {:.2} ms, 99 % {:.2} ms, worst {:.2} ms",
                    times.len(),
                    at(0.5),
                    at(0.99),
                    at(1.0)
                );
            }
        }
    }
}
