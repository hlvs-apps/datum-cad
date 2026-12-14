//! The tree: hiding, finding, walking with the keyboard, and staying quick when it is long.

use super::*;

#[test]
fn hiding_a_part_hides_it_in_the_view_and_survives_a_rebuild() {
    let mut rig = Rig::ready();
    let leg = rig.node("2102_leg", 1);
    let eyes: Vec<_> = rig.h.query_all_by_label("Hide 2102_leg").collect();
    eyes[1].click_accesskit();
    rig.settle();
    assert!(rig.view.get().look.hidden.contains(&leg));
    rig.must_say("1 hidden");

    // The next build has one more part in front, so every number shifts.
    let mut next = demo::scene(13);
    let mut b = demo::Build::default();
    b.node(None, NodeRole::Part, "cover", "box");
    let shift = b.scene.nodes.len() as u32;
    for n in &mut next.nodes {
        n.parent = n.parent.map(|p| p + shift);
    }
    for f in &mut next.faces {
        f.node += shift;
    }
    next.nodes.splice(0..0, b.scene.nodes);
    rig.server.get().rebuilt(next);
    rig.settle();
    let hidden: Vec<u32> = rig.view.get().look.hidden.iter().copied().collect();
    assert_eq!(hidden, [leg + shift]);
    rig.click("Show all");
    assert!(rig.view.get().look.hidden.is_empty());
}

/// With the mouse at rest: hide, look, show again. The rows must not move meanwhile, or the
/// second click meets the eye of another part.
#[test]
fn two_clicks_on_an_eye_hide_the_part_and_show_it_again() {
    let mut rig = Rig::ready();
    let leg = rig.node("2102_leg", 1);
    let eyes = rig.h.query_all_by_label("Hide 2102_leg");
    let eye = eyes.last().unwrap().rect().center();
    rig.point_at(eye);
    rig.mouse_click(eye);
    let hidden: Vec<u32> = rig.view.get().look.hidden.iter().copied().collect();
    assert_eq!(hidden, [leg]);
    rig.must_say("1 hidden");
    rig.mouse_click(eye);
    assert!(rig.view.get().look.hidden.is_empty());
    assert!(rig.selected().is_empty());
}

#[test]
fn only_this_hides_what_is_beside_it_and_nothing_above_or_below() {
    let mut rig = Rig::ready();
    let kopf = rig.node("2101_kopf", 0);
    rig.h.get_by_label("2101_kopf, part").click_secondary();
    rig.settle();
    rig.click("Show only this");
    let scene = rig.scene();
    for (i, n) in scene.nodes.iter().enumerate() {
        let i = i as u32;
        let wanted = scene.is_below(i, kopf) || scene.is_below(kopf, i);
        assert_eq!(rig.app().shown[i as usize], wanted, "{}", n.name);
    }
}

#[test]
fn the_keyboard_walks_opens_and_selects() {
    let mut rig = Rig::ready();
    rig.h.get_by_label("2101_kopf, part").focus();
    rig.settle();
    assert!(!rig.says("plate, step"));
    rig.key(egui::Key::ArrowRight);
    rig.must_say("plate, step");
    rig.key(egui::Key::ArrowRight);
    rig.key(egui::Key::ArrowDown);
    rig.key(egui::Key::Enter);
    assert_eq!(rig.selected(), ["bores"]);
    rig.key(egui::Key::ArrowLeft);
    rig.key(egui::Key::ArrowLeft);
    assert!(!rig.says("plate, step"));
}

#[test]
fn ten_thousand_nodes_draw_only_the_rows_in_sight() {
    let mut rig = Rig::new(FakeServer::with(demo::crowd(1000, 10)));
    let rows = |rig: &Rig| rig.h.query_all_by_label_contains(", part").count();
    assert!((10..60).contains(&rows(&rig)), "{}", rows(&rig));
    // A click in the view brings the far row into sight.
    let node = rig.node("part_699", 0);
    let hit = crate::viewport::Hit {
        face: 0,
        node,
        point: [0.0; 3],
        snap: crate::viewport::Snap::Face(0),
        cut: false,
    };
    rig.view.click(Some(hit), "");
    rig.settle();
    rig.must_say("part_699, part");
    assert!((10..60).contains(&rows(&rig)));

    rig.h.get_by_label("Find a part, a step or a line").focus();
    rig.h.step();
    rig.h
        .get_by_label("Find a part, a step or a line")
        .type_text("step_42_7");
    rig.settle();
    rig.must_say("part_42, part");
    rig.must_say("step_42_7, step");
    assert_eq!(rows(&rig), 1);
}
