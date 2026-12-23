//! The parameter panel against a server that owns the pins.

use super::*;

pub fn params() -> Params {
    let row = |name: &str, value: f64| ParamRow {
        name: name.into(),
        group: None,
        source: None,
        doc: None,
        dimension: "Length".into(),
        unit: "mm".into(),
        value: Some(value),
        pin: None,
        formula: None,
        range: None,
        error: None,
    };
    Params {
        of: ParamsOf::Function {
            function: "kopf".into(),
            output: "kopf_configured.datum".into(),
        },
        rows: vec![
            ParamRow {
                doc: Some("How wide the head plate is, outside.".into()),
                pin: Some("120mm".into()),
                range: Some([80.0, 200.0]),
                ..row("width", 120.0)
            },
            ParamRow {
                doc: Some("Room for the M6 screws.".into()),
                ..row("bore_d", 6.0)
            },
            ParamRow {
                formula: Some("(width - 2 * margin) / (bores - 1)".into()),
                ..row("pitch", 30.0)
            },
            ParamRow {
                dimension: "Count".into(),
                unit: String::new(),
                range: Some([2.0, 8.0]),
                ..row("bores", 4.0)
            },
            ParamRow {
                dimension: "Angle".into(),
                unit: "deg".into(),
                error: Some("the draft must be between 0° and 10°".into()),
                ..row("draft", 2.0)
            },
        ],
    }
}

fn rig() -> Rig {
    let mut server = FakeServer::with(demo::scene(12));
    server.params = Some(params());
    let mut rig = Rig::new(server);
    rig.click("Parameters (1 set)");
    rig
}

/// Type `value` into the field of `name`.
fn set(rig: &mut Rig, name: &str, value: f64) {
    let field = rig
        .h
        .get_by_role_and_label(egui::accesskit::Role::SpinButton, name);
    field.set_value_accesskit(value);
    rig.settle();
}

fn pins(list: &[(&str, &str)]) -> std::collections::BTreeMap<String, String> {
    list.iter()
        .map(|(k, v)| ((*k).to_owned(), (*v).to_owned()))
        .collect()
}

/// The server takes the pins of the last request, as a real one does.
fn confirm(rig: &mut Rig) {
    let mut p = rig.server.get().params.clone().unwrap();
    let pins = rig.server.get().pins().last().cloned().unwrap_or_default();
    for r in &mut p.rows {
        r.pin = pins.get(&r.name).cloned();
    }
    rig.server.get().set_params(p);
    rig.settle();
}

#[test]
fn the_tab_is_there_only_when_the_design_has_parameters() {
    let rig = Rig::ready();
    assert!(!rig.says("Parameters"));
}

#[test]
fn a_row_shows_its_text_its_formula_and_its_error() {
    let rig = rig();
    rig.must_say("kopf()");
    rig.must_say("How wide the head plate is, outside.");
    rig.must_say("follows  (width - 2 * margin) / (bores - 1)");
    rig.must_say("the draft must be between 0° and 10°");
    rig.must_say("parameters overridden");
    let save = rig.h.get_by_label("Save");
    assert!(save.accesskit_node().is_disabled());
}

#[test]
fn a_change_pins_the_value_in_its_unit_and_keeps_the_others() {
    let mut rig = rig();
    set(&mut rig, "bore_d", 6.4);
    assert_eq!(
        rig.server.get().pins(),
        [pins(&[("bore_d", "6.4mm"), ("width", "120mm")])]
    );
    rig.must_say("Parameters (2 set)");
    set(&mut rig, "pitch", 25.0);
    assert_eq!(
        rig.server.get().pins().last().unwrap(),
        &pins(&[("bore_d", "6.4mm"), ("pitch", "25mm"), ("width", "120mm")])
    );
    rig.must_say("set by you instead of");
    set(&mut rig, "bores", 5.0);
    let last = rig.server.get().pins().last().cloned().unwrap();
    assert_eq!(last["bores"], "5");
}

#[test]
fn an_answer_to_an_earlier_change_does_not_undo_a_later_one() {
    let mut rig = rig();
    set(&mut rig, "width", 130.0);
    let first = rig.server.get().pins().last().cloned().unwrap();
    set(&mut rig, "width", 140.0);
    let mut p = params();
    p.rows[0].pin = Some(first["width"].clone());
    p.rows[0].value = Some(130.0);
    rig.server.get().set_params(p);
    rig.settle();
    let value = |rig: &Rig| {
        let role = egui::accesskit::Role::SpinButton;
        rig.h.get_by_role_and_label(role, "width").value()
    };
    assert_eq!(value(&rig).as_deref(), Some("140.0 mm"));
    confirm(&mut rig);
    assert_eq!(value(&rig).as_deref(), Some("140.0 mm"));
}

#[test]
fn resetting_one_lets_it_follow_again_and_resetting_all_drops_every_pin() {
    let mut rig = rig();
    set(&mut rig, "pitch", 25.0);
    confirm(&mut rig);
    rig.click("Reset pitch");
    assert_eq!(
        rig.server.get().pins().last().unwrap(),
        &pins(&[("width", "120mm")])
    );
    rig.must_say("follows  (width - 2 * margin) / (bores - 1)");
    rig.click("Reset all");
    assert_eq!(rig.server.get().heard.last(), Some(&ClientMsg::ResetParams));
    assert!(!rig.says("parameters overridden"));
}

/// From the field straight to the button, as one does on a phone.
#[test]
fn what_was_just_typed_is_saved_too() {
    let mut rig = rig();
    let mut p = params();
    p.rows[4].error = None;
    rig.server.get().set_params(p);
    rig.settle();
    let role = egui::accesskit::Role::SpinButton;
    let at = (rig.h.get_by_role_and_label(role, "bore_d").rect()).center();
    rig.mouse_click(at);
    rig.type_over("7.5");
    let save = rig.h.get_by_label("Save").rect().center();
    rig.mouse_click(save);
    let server = rig.server.get();
    let [.., set, last] = &server.heard[..] else {
        panic!("too little was said")
    };
    assert_eq!(last, &ClientMsg::SaveParams);
    let ClientMsg::SetParams { pins, .. } = set else {
        panic!("{set:?}")
    };
    assert_eq!(pins.get("bore_d").map(String::as_str), Some("7.5mm"));
}

#[test]
fn saving_names_the_file_it_wrote() {
    let mut rig = rig();
    let mut p = params();
    p.rows[4].error = None;
    rig.server.get().set_params(p);
    rig.settle();
    rig.click("Save");
    assert_eq!(rig.server.get().heard.last(), Some(&ClientMsg::SaveParams));
    rig.server.get().say(ServerMsg::ParamsSaved {
        path: "designs/kopf_configured.datum".into(),
    });
    rig.settle();
    rig.must_say("Saved to designs/kopf_configured.datum");
}

#[test]
fn a_required_argument_without_a_value_blocks_saving_and_says_which() {
    let mut rig = rig();
    let mut p = params();
    p.rows[4].error = None;
    p.rows[1].value = None;
    rig.server.get().set_params(p);
    rig.settle();
    rig.must_say("needs a value");
    rig.must_say("Before saving, set bore_d");
    set(&mut rig, "bore_d", 6.0);
    assert!(!rig.says("needs a value"));
}

#[test]
fn dragging_a_slider_asks_for_one_build_at_the_end() {
    let mut rig = rig();
    let rail = rig.h.get_by_label("width slider").rect();
    let at = |x: f32| egui::pos2(rail.min.x + x * rail.width(), rail.center().y);
    rig.h.hover_at(at(0.3));
    rig.h.drag_at(at(0.3));
    for x in [0.4, 0.5, 0.6, 0.7] {
        rig.h.hover_at(at(x));
        rig.h.step();
        rig.must_say("Parameters (1 set)");
    }
    assert!(rig.server.get().pins().is_empty());
    rig.h.drop_at(at(0.7));
    rig.settle();
    let sent = rig.server.get().pins();
    assert_eq!(sent.len(), 1);
    let width: f64 = sent[0]["width"]
        .strip_suffix("mm")
        .unwrap()
        .parse()
        .unwrap();
    assert!((155.0..175.0).contains(&width), "{width}");
}

#[test]
fn holding_the_slider_still_is_enough() {
    let mut rig = rig();
    let rail = rig.h.get_by_label("width slider").rect();
    let at = egui::pos2(rail.center().x, rail.center().y);
    rig.h.hover_at(at);
    rig.h.drag_at(at);
    rig.settle();
    assert_eq!(rig.server.get().pins().len(), 1);
}

#[test]
fn a_typed_value_may_lie_beyond_the_slider() {
    let mut rig = rig();
    set(&mut rig, "width", 500.0);
    assert_eq!(rig.server.get().pins(), [pins(&[("width", "500mm")])]);
    confirm(&mut rig);
    for _ in 0..4 {
        rig.settle();
    }
    // Showing it is not changing it.
    assert_eq!(rig.server.get().pins().len(), 1);
}

/// Click into the field of `name`, type `text` over what is there (or nothing), and leave by `key`.
fn type_into(rig: &mut Rig, name: &str, text: Option<&str>, key: egui::Key) {
    let role = egui::accesskit::Role::SpinButton;
    let at = rig.h.get_by_role_and_label(role, name).rect().center();
    rig.point_at(at);
    rig.mouse_click(at);
    if let Some(text) = text {
        rig.type_over(text);
    }
    rig.key(key);
}

/// The panel with another row in the place of `bore_d`.
fn rig_with(row: ParamRow) -> Rig {
    let mut rig = rig();
    let mut p = params();
    p.rows[1] = row;
    rig.server.get().set_params(p);
    rig.settle();
    rig
}

/// The field shows fewer digits than the value has. That is no edit, and must not take the place
/// of a formula.
#[test]
fn a_field_that_is_only_visited_changes_nothing() {
    for value in [Some(100.0 / 3.0), Some(0.1 + 0.2), Some(12.3456789), None] {
        for key in [egui::Key::Tab, egui::Key::Enter, egui::Key::Escape] {
            let mut rig = rig_with(ParamRow {
                value,
                formula: value.map(|_| "width / 3".into()),
                ..params().rows[1].clone()
            });
            // Nor does what was typed and taken back, for this visit and the next.
            type_into(&mut rig, "bore_d", Some("7"), egui::Key::Escape);
            type_into(&mut rig, "bore_d", None, key);
            let sent = rig.server.get().pins();
            assert!(sent.is_empty(), "{value:?} {key:?}: {sent:?}");
            rig.must_say("Parameters (1 set)");
        }
    }
}

#[test]
fn a_typed_number_is_sent_as_it_was_typed() {
    for (dimension, unit, value, text, pin) in [
        ("Length", "mm", Some(6.0), "1.5875", "1.5875mm"),
        ("Length", "mm", Some(6.0), "0,0004 mm", "0.0004mm"),
        ("Angle", "deg", Some(2.0), "7.125°", "7.125deg"),
        ("Force", "N", Some(2.0), "1234.5678", "1234.5678N"),
        // What is wrong with these the server says.
        ("Count", "", Some(4.0), "2.5", "2.5"),
        ("Length", "mm", Some(6.0), "nan", "nan"),
        // The number the field shows, but from now on held, and only with the digits one sees.
        ("Length", "mm", Some(6.0), "6", "6mm"),
        ("Length", "mm", Some(6.0), "6.0", "6mm"),
        ("Length", "mm", Some(33.4), "33.4", "33.4mm"),
        ("Length", "mm", Some(33333.3333), "33333.3", "33333.3mm"),
        ("Count", "", Some(4.0), "4", "4"),
        // Needed and without a value, so there is nothing to see in the field.
        ("Length", "mm", None, "0", "0mm"),
        ("Count", "", None, "0", "0"),
    ] {
        let mut rig = rig_with(ParamRow {
            dimension: dimension.into(),
            unit: unit.into(),
            value,
            formula: value.map(|_| "width / 3".into()),
            ..params().rows[1].clone()
        });
        let before = rig
            .h
            .get_by_role_and_label(egui::accesskit::Role::SpinButton, "bore_d");
        eprintln!("{:?}", before.value());
        type_into(&mut rig, "bore_d", Some(text), egui::Key::Enter);
        let sent = rig.server.get().pins();
        let wanted = pins(&[("bore_d", pin), ("width", "120mm")]);
        assert_eq!(sent, [wanted], "{text}");
        assert!(!rig.says("needs a value"), "{text}");
    }
}

/// What is no number goes to the server, which says in the row what is wrong with it.
#[test]
fn a_typed_text_that_is_no_number_is_not_dropped_silently() {
    let mut rig = rig();
    type_into(&mut rig, "width", Some("12 bananas"), egui::Key::Enter);
    assert_eq!(rig.server.get().pins(), [pins(&[("width", "12 bananas")])]);
}

/// Only for parameters: after an edit of the agent the camera stays where the user put it.
#[test]
fn a_part_tuned_out_of_the_picture_is_fitted_again() {
    for (trigger, fits) in [(Trigger::Params, 1), (Trigger::Agent, 0)] {
        let mut rig = rig();
        rig.view.get().outgrown = Some(13);
        rig.server.get().status(BuildStatus {
            generation: 13,
            state: BuildState::Running { trigger },
            shown: Some(12),
            finished: Some(12),
            tried: vec![],
        });
        rig.server.get().rebuilt(demo::scene(13));
        rig.settle();
        assert_eq!(rig.view.get().fits.len(), fits, "{trigger:?}");
    }
}

/// `datum configure`: a session without an agent.
fn alone(size: [f32; 2]) -> Rig {
    let mut server = FakeServer::with(demo::scene(12));
    server.params = Some(params());
    server.agent = AgentLink::Absent;
    Rig::sized(server, size, egui::Theme::Dark)
}

#[test]
fn without_an_agent_the_parameters_are_open_and_nothing_speaks_of_one() {
    for size in [[1280.0, 800.0], [760.0, 600.0]] {
        let mut rig = alone(size);
        rig.must_say("How wide the head plate is, outside.");
        assert!(rig.h.query_by_label("Message to the agent").is_none());
        assert!(rig.h.query_by_label("Send").is_none());
        assert!(!rig.says("Agent") && !rig.says("agent"), "{size:?}");
        // There is no box to write into, so the key must not swallow the next ones.
        rig.h.event(egui::Event::Text("/".into()));
        rig.settle();
        rig.key(egui::Key::M);
        assert!(rig.app().measure.on);
    }
}

#[test]
fn without_an_agent_the_tools_work_and_the_tab_stays_where_it_was_put() {
    let mut rig = alone([1280.0, 800.0]);
    set(&mut rig, "bore_d", 6.4);
    assert_eq!(rig.server.get().pins().len(), 1);
    rig.hit("bore_hole", 2, "");
    assert_eq!(rig.selected(), ["bore_hole"]);
    rig.key(egui::Key::S);
    assert!(rig.view.get().look.section.is_some());

    rig.click("Parts");
    rig.server.get().rebuilt(demo::scene(13));
    rig.settle();
    rig.server.get().hang_up();
    for _ in 0..3 {
        rig.settle();
    }
    assert_eq!(rig.server.get().dials, 2);
    rig.must_say("2101_kopf");
    assert!(!rig.says("How wide the head plate is"));
}

#[test]
fn the_end_of_datum_configure_is_not_the_end_of_an_agent() {
    let mut rig = alone([1280.0, 800.0]);
    rig.server.get().say(ServerMsg::Agent {
        link: AgentLink::Ended,
    });
    rig.server.get().down = true;
    rig.server.get().hang_up();
    rig.settle();
    rig.must_say("datum configure has ended.");
    assert!(!rig.says("agent"));
    assert!(rig.h.query_by_label("Message to the agent").is_none());
}
