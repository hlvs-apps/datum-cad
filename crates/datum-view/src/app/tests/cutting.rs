//! The cut view: where it starts, what its number says, when a click moves it.

use datum_view_proto::*;
use egui_kittest::kittest::Queryable;

use super::super::section::{Along, Section};
use super::demo::{self, Build};
use super::fakes::FakeServer;
use super::Rig;
use crate::viewport::{Hit, Pull, PullStep, Snap};

/// In front, on the right, above, as the standard view.
const EYE: Camera = Camera {
    eye: [100.0, -100.0, 100.0],
    target: [0.0; 3],
    up: [0.0, 0.0, 1.0],
    height: 100.0,
    perspective: false,
};

/// `from` the same distance, at the same target.
fn looking_from(eye: [f64; 3]) -> Camera {
    Camera { eye, ..EYE }
}

/// Where the faces of [`block`] are in the list, after the six of the box.
const STEP: u32 = 6;
const POCKET: u32 = 7;
const SLANT: u32 = 8;
const BORE: u32 = 9;
const BALL: u32 = 10;
const FREE: u32 = 11;
/// The top of the box itself.
const TOP: u32 = 5;

/// An assembly of a 60 x 40 x 20 part with a step, a pocket, a slanted face and a bore on a
/// table that reaches 100 mm further down.
fn block() -> Scene {
    let mut b = Build::default();
    let all = b.node(None, NodeRole::Group, "all", "assembly");
    let part = b.node(Some(all), NodeRole::Part, "block", "cut");
    let body = b.node(Some(part), NodeRole::Feature, "body", "box");
    b.cuboid(body, [0.0; 3], [60.0, 40.0, 20.0]);
    let up = [0.0, 0.0, 1.0];
    let flat = |z: f64| Surface::Plane {
        origin: [1.0, 2.0, z],
        normal: up,
    };
    let square = |z: f64| [[30., 0., z], [60., 0., z], [60., 40., z], [30., 40., z]];
    b.face(body, flat(12.0), 1200.0, &[(square(12.0), up)]);
    b.face(body, flat(5.0), 1200.0, &[(square(5.0), up)]);
    // From the upper left edge down to the right, 30 degrees.
    let (s, c) = 30.0_f64.to_radians().sin_cos();
    let normal = [-s, 0.0, c];
    let origin = [0.0, 0.0, 5.0];
    let z = |x: f64| 5.0 + x * s / c;
    let slope = [
        [0., 0., z(0.)],
        [20., 0., z(20.)],
        [20., 40., z(20.)],
        [0., 40., z(0.)],
    ];
    b.face(
        body,
        Surface::Plane { origin, normal },
        900.0,
        &[(slope, normal)],
    );
    b.round(body, [15.0, 20.0], 5.0, [0.0, 20.0], true);
    let ball = Surface::Sphere {
        center: [30.0, 20.0, 20.0],
        radius: 5.0,
        internal: false,
    };
    b.face(body, ball, 10.0, &[(square(20.0), up)]);
    let free = Surface::Other {
        name: "bspline".into(),
    };
    b.face(body, free, 10.0, &[(square(20.0), up)]);
    let table = b.node(Some(all), NodeRole::Part, "table", "box");
    b.cuboid(table, [-50.0, -50.0, -100.0], [150.0, 150.0, 0.0]);
    b.scene.generation = 12;
    b.scene
}

/// The cut after "Face" was pressed with this face selected.
fn along(scene: &Scene, face: u32, camera: &Camera) -> Section {
    let mut s = Section::default();
    let shown = vec![true; scene.nodes.len()];
    s.open();
    s.choose_face(Some((face, None)), Some(camera), scene, &shown);
    s
}

#[track_caller]
fn near(a: f64, b: f64) {
    assert!((a - b).abs() < 1e-4, "{a} is not {b}");
}

/// Halfway between the face and the far side of its PART: the table below it does not count.
/// The number is the depth, the slider goes from the face to that far side.
#[test]
fn a_flat_face_is_cut_halfway_through_its_part() {
    let scene = block();
    for (face, at, deep) in [(TOP, 20.0, 20.0), (STEP, 12.0, 12.0), (POCKET, 5.0, 5.0)] {
        let s = along(&scene, face, &EYE);
        let plane = s.plane().unwrap();
        assert_eq!(plane.normal, [0.0, 0.0, 1.0], "{face}");
        near(plane.offset, at - deep / 2.0);
        near(s.value(), deep / 2.0);
        assert_eq!(s.range().0, 0.0);
        near(s.range().1, deep);
        assert!(!s.misses() && s.ask.is_none() && s.along == Along::Face);
    }
    // At a side the part is as deep as it is long.
    let front = scene.faces.iter().position(
        |f| matches!(f.surface, Surface::Plane { normal, .. } if normal == [0.0, -1.0, 0.0]),
    );
    let s = along(&scene, front.unwrap() as u32, &EYE);
    assert_eq!(s.plane().unwrap().normal, [0.0, -1.0, 0.0]);
    near(s.plane().unwrap().offset, -20.0);
    near(s.value(), 20.0);
    near(s.range().1, 40.0);
}

#[test]
fn a_slanted_face_is_cut_parallel_to_it() {
    let scene = block();
    let s = along(&scene, SLANT, &looking_from([-100.0, -50.0, 100.0]));
    let plane = s.plane().unwrap();
    let (sin, cos) = 30.0_f64.to_radians().sin_cos();
    // The far corner of the part is at (60, 0, 0).
    let (face, far) = (5.0 * cos, -60.0 * sin);
    near(plane.offset, (face + far) / 2.0);
    near(plane.normal[0], -sin);
    near(s.value(), (face - far) / 2.0);
    near(s.range().1, face - far);
}

/// Through the axis of a bore, on the side the user sees it from, and the number is the way from
/// the axis into the part.
#[test]
fn a_bore_is_cut_through_its_axis() {
    let scene = block();
    let s = along(&scene, BORE, &EYE);
    let plane = s.plane().unwrap();
    assert_eq!((plane.normal, plane.offset), ([0.0, -1.0, 0.0], -20.0));
    assert_eq!(s.value(), 0.0);
    assert_eq!(s.range(), (0.0, 20.0));
    // From the right a plane across Y would be seen edge on.
    let s = along(&scene, BORE, &looking_from([100.0, -10.0, 5.0]));
    let plane = s.plane().unwrap();
    assert_eq!((plane.normal, plane.offset), ([1.0, 0.0, 0.0], 15.0));
    assert_eq!(s.range(), (0.0, 15.0));
}

/// What is nearer to the user goes away, also when they came around to the other side since the
/// click. The depth is still that below the face.
#[test]
fn the_cut_opens_towards_the_user() {
    let scene = block();
    let mut s = along(&scene, STEP, &looking_from([10.0, -10.0, -100.0]));
    let plane = s.plane().unwrap();
    assert_eq!((plane.normal, plane.offset), ([0.0, 0.0, -1.0], -6.0));
    near(s.value(), 6.0);
    s.move_to(2.0, true);
    assert_eq!(s.plane().unwrap().offset, -10.0);
    // Near the edge of a perspective picture one sees a face that is turned away from the
    // middle of it.
    let mut scene = scene;
    scene.faces[STEP as usize].centroid = [0.0, -500.0, 12.0];
    let aside = Camera {
        eye: [0.0, 0.0, 20.0],
        target: [0.0, 100.0, 60.0],
        perspective: true,
        ..EYE
    };
    let s = along(&scene, STEP, &aside);
    assert_eq!(s.plane().unwrap().normal, [0.0, 0.0, 1.0]);
}

/// The slider, the number and the arrow are one value.
#[test]
fn the_arrow_says_what_the_number_says() {
    let scene = block();
    let mut s = along(&scene, STEP, &EYE);
    let says = |s: &Section| {
        let arrow = s.arrow().unwrap();
        let plane = s.plane().unwrap();
        near(arrow.reading.value(plane.offset), s.value());
        arrow.reading.text(plane.offset)
    };
    assert_eq!(says(&s), "6.00 mm deep");
    s.flipped = !s.flipped;
    assert_eq!(says(&s), "6.00 mm deep");
    // Beyond both ends.
    s.move_to(-3.0, true);
    assert_eq!(says(&s), "-3.00 mm deep");
    s.move_to(500.0, true);
    assert_eq!(says(&s), "500.00 mm deep");
    assert!(s.misses());
    assert_eq!(says(&along(&scene, BORE, &EYE)), "0.00 mm from the axis");

    let shown = vec![true; scene.nodes.len()];
    let part = scene.nodes[1].bbox.unwrap();
    let mut s = Section::default();
    s.across_axis(Along::X, Some((1, &part)), &scene, &shown);
    assert_eq!(says(&s), "X 30.00 mm");
    s.flipped = true;
    assert_eq!((says(&s), s.value()), ("X 30.00 mm".into(), 30.0));
    let agents = SectionPlane {
        normal: [0.0, 0.6, 0.8],
        offset: 7.5,
    };
    s.set(Some(agents), &scene, &shown);
    assert_eq!(says(&s), "7.50 mm");
    assert_eq!((s.plane(), s.along), (Some(agents), Along::Free));
}

/// A hidden part still has its far side, and what the agent changes in the part moves the face,
/// not the plane.
#[test]
fn the_depth_is_still_right_after_another_build() {
    let scene = block();
    let mut s = along(&scene, STEP, &EYE);
    let before = s.plane();
    let mut next = scene.clone();
    // One node more in front, and the step is 2 mm lower.
    for f in &mut next.faces {
        f.node += 1;
    }
    for n in &mut next.nodes {
        n.parent = n.parent.map(|p| p + 1);
    }
    next.nodes.insert(0, scene.nodes[0].clone());
    next.nodes[0].name = "note".into();
    let Surface::Plane { origin, .. } = &mut next.faces[STEP as usize].surface else {
        panic!()
    };
    origin[2] = 10.0;
    next.generation = 13;
    s.rebuilt(&scene, &next);
    assert_eq!(s.plane(), before);
    near(s.value(), 4.0);
    near(s.range().1, 10.0);
    assert!(s.follows);

    // Without the face there is nothing to be below of.
    next.faces.iter_mut().for_each(|f| {
        f.surface = Surface::Other { name: "x".into() };
    });
    let last = next.clone();
    s.rebuilt(&next, &last);
    assert_eq!((s.plane(), s.along), (before, Along::Free));
    near(s.value(), 6.0);
}

fn depth(rig: &Rig) -> f64 {
    rig.app().section.value()
}

fn plane(rig: &Rig) -> SectionPlane {
    rig.view.get().look.section.expect("the model is cut")
}

/// The face of the demo's head plate that points there.
fn side(rig: &Rig, wanted: [f64; 3]) -> u32 {
    let (scene, plate) = (rig.scene(), rig.node("plate", 0));
    let is = |f: &Face| {
        f.node == plate && matches!(f.surface, Surface::Plane { normal, .. } if normal == wanted)
    };
    scene.faces.iter().position(is).unwrap() as u32
}

fn click(rig: &mut Rig, face: u32, how: &str) {
    let scene = rig.scene();
    rig.view.click_face(&scene, face, how);
    rig.settle();
}

/// Pressed without a face it waits and says for what; a click on something round or free says why
/// nothing happens; the next good one cuts.
#[test]
fn face_waits_for_a_click_on_one() {
    let mut rig = Rig::new(FakeServer::with(block()));
    rig.key(egui::Key::S);
    let across = plane(&rig);
    rig.click("Cut along a face");
    rig.must_say("Click a flat face or a bore");
    assert_eq!(plane(&rig), across, "until then the cut stays");

    click(&mut rig, BALL, "");
    rig.must_say("A sphere has no flat side");
    click(&mut rig, FREE, "");
    rig.must_say("curved freely");
    assert_eq!(plane(&rig), across);
    click(&mut rig, STEP, "");
    assert!(!rig.says("Click a flat face"));
    assert_eq!((plane(&rig).offset, depth(&rig)), (6.0, 6.0));

    // With something selected that has no face.
    let table = rig.node("table", 0);
    rig.h.state_mut().selection.picks.clear();
    let pick = super::super::selection::Pick::node(&rig.scene(), table, None, None);
    rig.h.state_mut().selection.picks.extend(pick);
    rig.click("Cut along a face");
    rig.must_say("Click a flat face or a bore");
    // Whoever cuts across an axis instead does not wait any more.
    rig.click("Cut across Z");
    assert!(!rig.says("Click a flat face"));
    let before = plane(&rig);
    click(&mut rig, STEP, "");
    assert_eq!(plane(&rig), before);
}

#[test]
fn a_click_on_another_face_takes_the_cut_there_until_the_user_moves_it() {
    let mut rig = Rig::ready();
    rig.key(egui::Key::S);
    let (top, front) = (side(&rig, [0.0, 0.0, 1.0]), side(&rig, [0.0, -1.0, 0.0]));
    click(&mut rig, top, "");
    assert_eq!(
        plane(&rig).normal,
        [1.0, 0.0, 0.0],
        "not before it is asked for"
    );
    rig.click("Cut along a face");
    assert_eq!((plane(&rig).offset, depth(&rig)), (66.0, 6.0));
    click(&mut rig, front, "");
    assert_eq!((plane(&rig).offset, depth(&rig)), (-40.0, 40.0));

    // Flipping is not moving, and the same face again changes nothing.
    rig.click("Keep the other side");
    click(&mut rig, front, "");
    assert_eq!(plane(&rig).offset, 40.0);
    // A cut surface is part of what one looks at, not a face to cut along.
    let scene = rig.scene();
    let hit = Hit {
        face: top,
        node: scene.faces[top as usize].node,
        point: [10.0, 40.0, 65.0],
        snap: Snap::Face(top),
        cut: true,
    };
    rig.view.click(Some(hit), "");
    rig.settle();
    assert_eq!(plane(&rig).offset, 40.0);
    assert_eq!(rig.selected(), ["plate"], "it is selected all the same");
    // Nor does it follow into the background.
    rig.view.click(None, "");
    rig.settle();
    assert_eq!(plane(&rig).offset, 40.0);

    for moved in ["number", "slider", "arrow"] {
        click(&mut rig, top, "");
        rig.click("Cut along a face");
        assert_eq!(depth(&rig), 6.0, "{moved}");
        match moved {
            "number" => {
                let number = rig.h.get_by_label("Section position");
                number.focus();
                rig.h.step();
                rig.h.key_press(egui::Key::ArrowUp);
            }
            "slider" => {
                rig.h.get_by_label("Where the section is").focus();
                rig.h.step();
                rig.h.key_press(egui::Key::ArrowRight);
            }
            _ => {
                for (offset, step) in [(64.0, PullStep::Held), (63.0, PullStep::LetGo)] {
                    pull(&mut rig, offset, step);
                }
                assert_eq!(depth(&rig), 9.0);
            }
        }
        rig.settle();
        let there = plane(&rig);
        assert!(depth(&rig) != 6.0, "{moved}");
        rig.h.get_by_label("Section position").focus();
        click(&mut rig, front, "");
        assert_eq!(plane(&rig), there, "{moved}");
        assert_eq!(rig.selected(), ["plate"]);
    }
}

/// The field shows two decimals. Looking into it must not move the cut to what it shows.
#[test]
fn the_position_is_moved_by_typing_not_by_a_visit() {
    let mut rig = Rig::ready();
    rig.key(egui::Key::S);
    pull(&mut rig, 50.12345, PullStep::LetGo);
    let enter = |rig: &mut Rig, text: Option<&str>, key| {
        let at = rig.h.get_by_label("Section position").rect().center();
        rig.point_at(at);
        rig.mouse_click(at);
        if let Some(text) = text {
            rig.type_over(text);
        }
        rig.key(key);
        (plane(rig).offset.abs(), rig.app().section.by_hand)
    };
    use egui::Key::{Enter, Escape, Tab};
    for key in [Enter, Tab, Escape] {
        assert_eq!(enter(&mut rig, None, key), (50.12345, true), "{key:?}");
    }
    assert_eq!(enter(&mut rig, Some("30"), Escape), (50.12345, true));
    // That the user took something back says nothing about the next visit.
    assert_eq!(enter(&mut rig, None, Enter), (50.12345, true));
    // The number it seemed to have already is a number all the same.
    assert_eq!(enter(&mut rig, Some("50.12"), Enter), (50.12, false));
    assert_eq!(enter(&mut rig, Some("30,125 mm"), Enter), (30.125, false));
    assert_eq!(enter(&mut rig, None, Enter), (30.125, false));
    let rail = rig.h.get_by_label("Where the section is").rect();
    rig.mouse_click(rail.center());
    assert!(rig.app().section.by_hand);
    for (text, key) in [("50", Enter), ("50.00", Tab)] {
        pull(&mut rig, 50.0, PullStep::LetGo);
        assert_eq!(enter(&mut rig, Some(text), key), (50.0, false), "{text}");
    }
    // Another cut is another place.
    rig.click("Cut across Y");
    assert!(!rig.app().section.by_hand);
}

fn pull(rig: &mut Rig, offset: f64, step: PullStep) {
    rig.view.pull(Pull { offset, step });
    rig.settle();
}

/// The card shows the same in the very frame the arrow moved, the keys are quiet meanwhile, and
/// Esc leaves everything as it was, the following too.
#[test]
fn the_arrow_moves_the_plane_and_esc_puts_it_back() {
    let mut rig = Rig::ready();
    let (top, front) = (side(&rig, [0.0, 0.0, 1.0]), side(&rig, [0.0, -1.0, 0.0]));
    click(&mut rig, top, "");
    rig.key(egui::Key::S);
    rig.click("Cut along a face");
    pull(&mut rig, 66.0, PullStep::Held);
    pull(&mut rig, 61.5, PullStep::Held);
    let number = rig.h.get_by_label("Section position").value();
    assert_eq!(number.as_deref(), Some("10.50 mm"));
    for key in [egui::Key::Escape, egui::Key::S, egui::Key::M, egui::Key::F] {
        rig.key(key);
    }
    assert!(rig.app().section.on && !rig.app().measure.on);
    assert_eq!(rig.selected(), ["plate"], "Esc is the arrow's");
    assert!(rig.view.get().fits.is_empty());
    pull(&mut rig, 66.0, PullStep::Back);
    assert_eq!(depth(&rig), 6.0);
    click(&mut rig, front, "");
    assert_eq!(plane(&rig).normal, [0.0, -1.0, 0.0], "it still follows");

    // A press that moved nothing is nothing.
    let before = plane(&rig);
    for step in [PullStep::Held, PullStep::LetGo] {
        pull(&mut rig, before.offset, step);
    }
    click(&mut rig, top, "");
    assert_eq!(plane(&rig).offset, 66.0);
    rig.key(egui::Key::Escape);
    assert!(rig.selected() != ["plate"], "and Esc is the app's again");
}

/// The design fails to build, or another one comes, while the arrow is held: the keys must not
/// stay dead.
#[test]
fn a_model_that_goes_away_takes_the_arrow_along() {
    let mut rig = Rig::ready();
    rig.key(egui::Key::S);
    pull(&mut rig, 50.0, PullStep::Held);
    assert!(rig.app().section.held());
    let mut empty = rig.scene().as_ref().clone();
    empty.faces.clear();
    empty.generation += 1;
    rig.h.state_mut().new_scene(empty.into());
    rig.settle();
    assert!(!rig.app().section.held());
}

/// The first click of a double click may take away what was under the pointer. The second is
/// about the same thing all the same.
#[test]
fn a_double_click_zooms_to_what_was_clicked_first() {
    let mut rig = Rig::ready();
    rig.key(egui::Key::S);
    rig.click("Cut along a face");
    let scene = rig.scene();
    let (top, screw) = (side(&rig, [0.0, 0.0, 1.0]), rig.node("M6x20_ISO4762", 0));
    rig.view.click_face(&scene, top, "");
    rig.h.step();
    let cut = plane_after(&mut rig);
    rig.view
        .click_face(&scene, demo::face_of(&scene, screw), "double");
    rig.settle();
    assert_eq!(rig.view.get().fits, [[rig.node("plate", 0)]]);
    assert_eq!(rig.selected(), ["plate"]);
    assert_eq!(plane(&rig), cut);
}

fn plane_after(rig: &mut Rig) -> SectionPlane {
    rig.h.step();
    plane(rig)
}

/// While measuring a click measures, unless "Face" has just asked for one.
#[test]
fn measuring_leaves_the_cut_alone() {
    let mut rig = Rig::ready();
    rig.key(egui::Key::S);
    super::measuring::things(&mut rig);
    rig.click("Cut along a face");
    let (top, front) = (side(&rig, [0.0, 0.0, 1.0]), side(&rig, [0.0, -1.0, 0.0]));
    click(&mut rig, top, "");
    assert_eq!(depth(&rig), 6.0);
    assert!(rig.app().measure.entries.is_empty());
    click(&mut rig, front, "");
    assert_eq!(depth(&rig), 6.0);
    assert_eq!(rig.app().measure.entries.len(), 1);
}

/// What the agent gets says nothing of the arrow, and a click that moved the cut is told with the
/// cut the user saw when they clicked.
#[test]
fn a_pick_remembers_the_cut_from_before_it_moved() {
    let mut rig = Rig::ready();
    rig.key(egui::Key::S);
    rig.click("Cut along a face");
    let before = plane(&rig);
    let top = side(&rig, [0.0, 0.0, 1.0]);
    click(&mut rig, top, "");
    assert_ne!(plane(&rig), before);
    let seen = rig.app().selection.picks[0].context.view.clone();
    assert_eq!(seen.unwrap().section, Some(before));
    assert_eq!(rig.app().section.ask, None);
}
