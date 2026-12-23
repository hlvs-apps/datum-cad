//! What a click selects, what goes up, and what a rebuild does to it.

use super::*;

#[test]
fn a_click_takes_the_deepest_step_and_says_where_it_comes_from() {
    let mut rig = Rig::ready();
    rig.hit("bore_hole", 2, "");
    assert_eq!(rig.selected(), ["bore_hole"]);
    rig.must_say("A step of 2101_kopf, made with cylinder");
    rig.must_say("kopf.datum:42");
    rig.must_say("cylinder(d: 6mm, h: 20mm)");
    rig.must_say("bore_row, called from kopf.datum:88");
    rig.must_say("pass i = 2 of the loop at kopf.datum:41");
    rig.must_say("Bore wall");
    // The same bore is marked in the view and in the tree, which opened up to it.
    let bore = rig.node("bore_hole", 2);
    assert_eq!(
        rig.view.get().look.selected,
        [crate::viewport::Marked::Node(bore)]
    );
    let rows: Vec<_> = rig.h.query_all_by_label("bore_hole, step").collect();
    let on: Vec<_> = rows
        .iter()
        .map(|r| r.accesskit_node().is_selected() == Some(true))
        .collect();
    assert_eq!(on, [false, false, true, false]);
}

#[test]
fn escape_and_the_breadcrumb_go_up_and_remember_the_face() {
    let mut rig = Rig::ready();
    rig.hit("bore_hole", 1, "alt");
    assert_eq!(rig.selected(), ["face of bore_hole"]);
    let face = rig.app().selection.picks[0].face;
    assert!(face.is_some());
    for up in ["bore_hole", "bores", "2101_kopf", "kopf_assembly"] {
        rig.key(egui::Key::Escape);
        assert_eq!(rig.selected(), [up]);
        assert_eq!(rig.app().selection.picks[0].face, face);
    }
    rig.key(egui::Key::Escape);
    assert!(rig.selected().is_empty());

    rig.hit("bore_hole", 1, "");
    rig.click("Go up to 2101_kopf");
    assert_eq!(rig.selected(), ["2101_kopf"]);
    let pick = &rig.app().selection.picks[0].context;
    assert_eq!(pick.scope, PickScope::Part);
    assert_eq!(pick.path.len(), 2);
    assert!(pick.face.is_some());
}

#[test]
fn shift_adds_and_takes_back_and_the_background_clears() {
    let mut rig = Rig::ready();
    rig.hit("bore_hole", 0, "");
    rig.hit("2102_leg", 1, "shift");
    assert_eq!(rig.selected(), ["bore_hole", "2102_leg"]);
    // Missing the second thing does not lose the first.
    rig.view.click(None, "shift");
    rig.settle();
    assert_eq!(rig.selected(), ["bore_hole", "2102_leg"]);
    rig.hit("bore_hole", 0, "shift");
    assert_eq!(rig.selected(), ["2102_leg"]);
    rig.hit("plate", 0, "");
    assert_eq!(rig.selected(), ["plate"]);
    rig.view.click(None, "");
    rig.settle();
    assert!(rig.selected().is_empty());
    rig.must_say("Nothing selected");
}

#[test]
fn an_approximate_face_is_called_so() {
    let mut rig = Rig::ready();
    rig.hit("bore_hole", 0, "alt");
    // The bar counts such faces, so the tag itself is looked for.
    let tag = |rig: &Rig| rig.h.query_by_label("approximate").is_some();
    assert!(!tag(&rig));
    rig.hit("M6x20_ISO4762", 0, "alt");
    assert!(tag(&rig));
    rig.must_say("does not record which of its inputs");
    rig.must_say("No line of the source makes this directly");

    // A file has no inputs.
    for kind in ["import_geometry", "import_assembly"] {
        let mut read = demo::scene(13);
        let screw = demo::node(&read, "M6x20_ISO4762", 0);
        read.nodes[screw as usize].kind = kind.into();
        rig.server.get().rebuilt(read);
        rig.settle();
        rig.hit("M6x20_ISO4762", 0, "alt");
        assert!(!tag(&rig));
        rig.must_say("comes from a file, datum did not build it");
        rig.must_say("no source line belongs to a single face");
        assert!(!rig.says("does not record which of its inputs"));
        // The bar speaks of the same faces.
        rig.must_say("of faces: read from a file");
        rig.server.get().rebuilt(demo::scene(14));
        rig.settle();
    }
}

#[test]
fn a_double_click_zooms_without_turning() {
    let mut rig = Rig::ready();
    rig.hit("bore_hole", 2, "double");
    rig.key(egui::Key::F);
    let bore = rig.node("bore_hole", 2);
    let view = rig.view.get();
    assert_eq!(view.fits, [vec![bore], vec![]]);
    assert!(view.views.is_empty());
}

#[test]
fn a_rebuild_clears_the_selection_and_says_so() {
    let mut rig = Rig::ready();
    rig.hit("bore_hole", 2, "");
    rig.server.get().rebuilt(demo::scene(13));
    rig.settle();
    assert!(rig.selected().is_empty());
    rig.must_say("Build 13 is here. The selection was cleared.");
    assert!(!rig.says("About"));
}

#[test]
fn copy_reference_gives_the_line_the_name_and_the_pass() {
    let mut rig = Rig::ready();
    rig.hit("bore_hole", 2, "");
    rig.h.get_by_label("Copy reference").click();
    let mut copied = None;
    for _ in 0..4 {
        rig.h.step();
        for c in &rig.h.output().platform_output.commands {
            if let egui::OutputCommand::CopyText(t) = c {
                copied = Some(t.clone());
            }
        }
    }
    assert_eq!(
        copied.as_deref(),
        Some(
            "kopf.datum:42 bore_hole (bore_row, called from kopf.datum:88, \
             pass i = 2 of the loop at kopf.datum:41)"
        )
    );
}

#[test]
fn the_agents_layout_is_applied_once_its_build_is_here() {
    let mut rig = Rig::ready();
    let leg = rig.node("2102_leg", 1);
    let bore = rig.node("bore_hole", 2);
    let layout = Layout {
        generation: 13,
        request: 1,
        camera: Some(CameraSpec::Named {
            name: NamedView::Top,
            fit: vec![bore],
        }),
        hidden: vec![leg],
        highlight: vec![bore],
        color_by: ColorBy::Feature,
        section: Some(SectionPlane {
            normal: [0.0, 0.0, 1.0],
            offset: 66.0,
        }),
        apart: None,
    };
    rig.server.get().say(ServerMsg::Layout(layout.clone()));
    rig.settle();
    assert!(rig.view.get().views.is_empty());

    rig.server.get().rebuilt(demo::scene(13));
    rig.settle();
    rig.must_say("The agent set the view.");
    rig.must_say("The agent marked bore_hole");
    {
        let view = rig.view.get();
        assert_eq!(view.views, [(NamedView::Top, vec![bore])]);
        assert!(view.look.hidden.contains(&leg));
        assert!(view.look.highlight.contains(&bore));
        assert_eq!(view.look.section, layout.section);
        assert_eq!(view.look.color_by, ColorBy::Feature);
    }
    // Everything stays in the user's hands.
    rig.click("Take the marks away");
    rig.click("Show all");
    rig.click("Close the section");
    let view = rig.view.get();
    assert!(view.look.hidden.is_empty() && view.look.highlight.is_empty());
    assert_eq!(view.look.section, None);
}

#[test]
fn a_section_starts_in_the_middle_of_what_is_selected_and_owns_up_to_missing() {
    let mut rig = Rig::ready();
    rig.key(egui::Key::S);
    let plane = |rig: &Rig| rig.view.get().look.section;
    assert_eq!(
        plane(&rig),
        Some(SectionPlane {
            normal: [1.0, 0.0, 0.0],
            offset: 60.0
        })
    );
    rig.click("Keep the other side");
    assert_eq!(
        plane(&rig),
        Some(SectionPlane {
            normal: [-1.0, 0.0, 0.0],
            offset: -60.0
        })
    );
    // Through the axis of the bore, whichever way it is turned.
    rig.hit("bore_hole", 2, "");
    rig.click("Cut along a face");
    let p = plane(&rig).unwrap();
    let axis_point = [75.0, 40.0, 0.0];
    let d: f64 = (0..3).map(|i| p.normal[i] * axis_point[i]).sum();
    assert!((d - p.offset).abs() < 1e-9 && p.normal[2].abs() < 1e-9);
    assert!(!rig.says("misses the model"));

    // The eye is in front, at -Y: what is nearer to it goes away. And the bore is what it is
    // about, not the middle of everything.
    rig.click("Cut across Y");
    let p = plane(&rig).unwrap();
    assert_eq!((p.normal, p.offset), ([0.0, -1.0, 0.0], -40.0));

    rig.h.state_mut().section.move_to(1e4, true);
    rig.settle();
    rig.must_say("The plane misses the model");
    rig.key(egui::Key::S);
    assert_eq!(plane(&rig), None);
}

#[test]
fn a_section_does_not_start_in_the_gap_between_two_parts() {
    let mut b = demo::Build::default();
    for (name, x) in [("left", 0.0), ("right", 50.0), ("far", 90.0)] {
        let n = b.node(None, NodeRole::Part, name, "box");
        b.cuboid(n, [x, 0.0, 0.0], [x + 10.0, 10.0, 10.0]);
    }
    let mut scene = b.scene;
    scene.generation = 12;
    let mut rig = Rig::new(FakeServer::with(scene));
    // The middle is at 50, where `right` only begins.
    rig.key(egui::Key::S);
    assert_eq!(rig.view.get().look.section.unwrap().offset, 55.0);
}

#[test]
fn keys_belong_to_the_text_field_while_one_types() {
    let mut rig = Rig::ready();
    rig.h.get_by_label("Message to the agent").focus();
    rig.settle();
    for k in [egui::Key::M, egui::Key::S, egui::Key::Num2] {
        rig.key(k);
    }
    assert!(!rig.app().measure.on && !rig.app().section.on);
    assert!(rig.view.get().views.is_empty());
    // Leaving the field with Esc is not also going up.
    rig.hit("bore_hole", 0, "");
    rig.h.get_by_label("Message to the agent").focus();
    rig.settle();
    rig.key(egui::Key::Escape);
    assert_eq!(rig.selected(), ["bore_hole"]);
    rig.key(egui::Key::Num2);
    assert_eq!(rig.view.get().views, [(NamedView::Front, vec![])]);
}

#[test]
fn a_slash_goes_to_the_message_box_on_every_keyboard() {
    let mut rig = Rig::ready();
    // German: Shift and 7.
    rig.h
        .key_press_modifiers(egui::Modifiers::SHIFT, egui::Key::Num7);
    rig.h.event(egui::Event::Text("/".into()));
    rig.settle();
    let text = rig.h.get_by_label("Message to the agent");
    assert!(text.is_focused());
    assert_eq!(text.value().as_deref(), Some(""));
    assert!(rig.view.get().views.is_empty());
}

/// What the agent's camera is framed on has another number in the next build, and is the same.
#[test]
fn a_view_framed_on_a_part_is_known_again_in_the_next_build() {
    let layout = |scene: &Scene, camera: bool| {
        let leg = demo::node(scene, "2102_leg", 1);
        Layout {
            generation: scene.generation,
            hidden: vec![leg],
            camera: camera.then(|| CameraSpec::Named {
                name: NamedView::Top,
                fit: vec![demo::node(scene, "plate", 0)],
            }),
            ..Default::default()
        }
    };
    let mut server = FakeServer::with(demo::scene(12));
    server.layout = Some(layout(&demo::scene(12), true));
    let mut rig = Rig::new(server);
    rig.click("Show all");

    let mut next = demo::scene(13);
    for node in &mut next.nodes {
        node.parent = node.parent.map(|p| p + u32::from(p > 0));
    }
    next.faces.iter_mut().for_each(|f| f.node += 1);
    let washer = Node {
        name: "washer".into(),
        ..next.nodes[1].clone()
    };
    next.nodes.insert(1, washer);
    rig.server.get().rebuilt(next.clone());
    rig.server
        .get()
        .say(ServerMsg::Layout(layout(&next, false)));
    rig.settle();
    rig.server.get().layout = Some(layout(&next, true));
    rig.server.get().hang_up();
    for _ in 0..3 {
        rig.settle();
    }
    assert_eq!(rig.server.get().dials, 2);
    assert!(rig.view.get().look.hidden.is_empty());
    assert_eq!(rig.view.get().views.len(), 1);

    // Framed on something else it is another view.
    let mut other = layout(&next, true);
    other.request += 1;
    let fit = vec![demo::node(&next, "2102_leg", 0)];
    other.camera = Some(CameraSpec::Named {
        name: NamedView::Top,
        fit: fit.clone(),
    });
    rig.server.get().say(ServerMsg::Layout(other));
    rig.settle();
    assert_eq!(rig.view.get().views.last(), Some(&(NamedView::Top, fit)));
}

#[test]
fn the_agents_old_layout_does_not_come_back_over_the_users_changes() {
    let mut server = FakeServer::with(demo::scene(12));
    let leg = demo::node(&demo::scene(12), "2102_leg", 1);
    let plate = demo::node(&demo::scene(12), "plate", 0);
    let layout = |generation, hidden: &[u32], camera| Layout {
        generation,
        hidden: hidden.to_vec(),
        camera,
        ..Default::default()
    };
    let top = CameraSpec::Named {
        name: NamedView::Top,
        fit: vec![],
    };
    server.layout = Some(layout(12, &[leg], Some(top)));
    let mut rig = Rig::new(server);
    rig.click("Show all");
    let hidden = |rig: &Rig| -> Vec<u32> { rig.view.get().look.hidden.iter().copied().collect() };

    // The server repeats it with the next build and after a reconnect.
    rig.server.get().rebuilt(demo::scene(13));
    rig.server
        .get()
        .say(ServerMsg::Layout(layout(13, &[leg], None)));
    rig.settle();
    assert!(hidden(&rig).is_empty());
    {
        let mut s = rig.server.get();
        let camera = s.layout.take().and_then(|l| l.camera);
        s.layout = Some(layout(13, &[leg], camera));
    }
    rig.server.get().hang_up();
    for _ in 0..3 {
        rig.settle();
    }
    assert_eq!(rig.server.get().dials, 2);
    assert!(hidden(&rig).is_empty());
    assert_eq!(rig.view.get().views.len(), 1);

    // What the agent newly asks for counts, also when it asks for the same again.
    for (request, node) in [(1, leg), (2, plate)] {
        let l = Layout {
            request,
            ..layout(13, &[node], None)
        };
        rig.server.get().say(ServerMsg::Layout(l));
        rig.settle();
        assert_eq!(hidden(&rig), [node]);
    }

    // Another server counts from the start again: what its agent asks for is new.
    rig.click("Show all");
    let mut other = FakeServer::with(demo::scene(13));
    other.session += 1;
    other.layout = Some(Layout {
        request: 2,
        ..layout(13, &[plate], None)
    });
    rig.server.get().restart(other);
    for _ in 0..3 {
        rig.settle();
    }
    assert_eq!(hidden(&rig), [plate]);
}

/// The names of an old view may mean other nodes in the next build. The view stays an old one.
#[test]
fn a_rebuild_does_not_make_an_old_view_a_new_one() {
    let layout = |scene: &Scene, camera: bool| {
        let named = |name: &str| -> Vec<u32> {
            let nodes = (0u32..).zip(&scene.nodes);
            nodes
                .filter(|(_, n)| n.name == name)
                .map(|(i, _)| i)
                .collect()
        };
        Layout {
            generation: scene.generation,
            request: 1,
            camera: camera.then(|| CameraSpec::Named {
                name: NamedView::Top,
                fit: named("2102_leg"),
            }),
            highlight: named("2102_leg"),
            hidden: named("washer"),
            ..Default::default()
        }
    };
    for taken_back in [false, true] {
        let first = demo::scene(12);
        let [near, far] = [0, 1].map(|nth| demo::node(&first, "2102_leg", nth));
        let plate = demo::node(&first, "plate", 0);
        let mut server = FakeServer::with(first.clone());
        server.layout = Some(layout(&first, true));
        let mut rig = Rig::new(server);
        if taken_back {
            rig.click("Take the marks away");
        }
        rig.app_mut().look.hidden.insert(plate);
        rig.settle();
        let build = |rig: &mut Rig, generation, change: &dyn Fn(&mut Scene)| {
            let mut next = demo::scene(generation);
            change(&mut next);
            rig.server.get().rebuilt(next.clone());
            let again = ServerMsg::Layout(layout(&next, false));
            rig.server.get().say(again);
            rig.settle();
            rig.server.get().layout = Some(layout(&next, true));
            rig.server.get().hang_up();
            for _ in 0..3 {
                rig.settle();
            }
            let view = rig.view.get();
            assert_eq!(view.views.len(), 1, "{taken_back} {generation}");
            let list = |set: &std::collections::BTreeSet<u32>| Vec::from_iter(set.iter().copied());
            (list(&view.look.hidden), list(&view.look.highlight))
        };
        // One of the two it was framed on has another name.
        let rename = |s: &mut Scene| s.nodes[far as usize].name = "2103_foot".into();
        let marked = if taken_back { vec![] } else { vec![near] };
        assert_eq!(build(&mut rig, 13, &rename), (vec![plate], marked));
        // It has its name again. And what the agent wanted hidden is there for the first time.
        let washer = demo::scene(14).nodes.len() as u32;
        let add = |s: &mut Scene| {
            let washer = Node {
                name: "washer".into(),
                ..s.nodes[far as usize].clone()
            };
            s.nodes.push(washer);
        };
        let marked = if taken_back { vec![] } else { vec![near, far] };
        assert_eq!(build(&mut rig, 14, &add), (vec![plate, washer], marked));
    }
}

#[test]
fn the_pointer_reaches_the_view_but_not_through_the_tools() {
    let mut rig = Rig::ready();
    let at = |rig: &mut Rig, p: egui::Pos2| {
        rig.h.hover_at(p);
        rig.h.drag_at(p);
        rig.h.drop_at(p);
        rig.settle();
    };
    let middle = rig.app().view_rect.center();
    at(&mut rig, middle);
    assert_eq!(rig.view.get().clicks, 1);
    let tool = rig.h.get_by_label("Measure").rect().center();
    at(&mut rig, tool);
    assert_eq!(rig.view.get().clicks, 1);
    assert!(rig.app().measure.on);
}

#[test]
fn the_face_can_be_had_without_the_alt_key() {
    let mut rig = Rig::ready();
    rig.hit("bore_hole", 2, "");
    rig.click("Go up to 2101_kopf");
    rig.click("Select only this face");
    assert_eq!(rig.selected(), ["face of bore_hole"]);
}

#[test]
fn selecting_does_not_move_the_model_under_the_pointer() {
    for size in [[1280.0, 800.0], [1000.0, 600.0]] {
        let server = FakeServer::with(demo::scene(12));
        let mut rig = Rig::sized(server, size, egui::Theme::Dark);
        let before = rig.app().view_rect;
        rig.hit("bore_hole", 2, "");
        assert_eq!(rig.app().view_rect, before);
        rig.hit("2102_leg", 1, "shift");
        assert_eq!(rig.app().view_rect, before);
        rig.key(egui::Key::M);
        rig.hit("plate", 0, "");
        assert_eq!(rig.app().view_rect, before);
    }
}
