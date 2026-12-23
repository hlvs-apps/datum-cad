//! Every state of the plan's table says what is going on and what one can do.

use super::*;
use crate::scroll::Scrolling;

fn diagnostic(error: bool) -> Diagnostic {
    let source = demo::scene(1).nodes[2].source.clone().unwrap();
    Diagnostic {
        code: Some(if error { "E0402" } else { "W0491" }.into()),
        error,
        message: "a Length is needed here, this is an Angle".into(),
        rendered: "E0402: a Length is needed here, this is an Angle\n   ╭─[ kopf.datum:28:17 ]\n   │\n28 │ let plate = box(120deg, 80mm, 12mm);\n   │                 ───┬──\n   │                    ╰──── an Angle\n───╯".into(),
        source: Some(source),
    }
}

pub fn rejected() -> BuildState {
    BuildState::Rejected {
        diagnostics: vec![diagnostic(true), diagnostic(false)],
    }
}

pub fn crashed() -> BuildState {
    BuildState::Crashed {
        status: "signal 11, segmentation fault".into(),
        stderr_tail: "lowering fillet at kopf.datum:51\nBRepFilletAPI_MakeFillet::Build\n".into(),
    }
}

pub fn running() -> BuildState {
    BuildState::Running {
        trigger: Trigger::Agent,
    }
}

fn state(state: BuildState, scene: Option<Scene>) -> Rig {
    Rig::new(FakeServer::state(state, scene))
}

fn old() -> Option<Scene> {
    Some(demo::scene(12))
}

#[test]
fn nothing_opened_yet() {
    let rig = Rig::new(FakeServer::idle());
    rig.must_say("No design yet");
    rig.must_say("The agent opens one");
    let reload = rig.h.get_by_label("Reload");
    assert!(reload.accesskit_node().is_disabled());
}

#[test]
fn the_first_build_says_how_long_it_runs() {
    let mut rig = state(running(), None);
    rig.must_say("Building the design");
    for _ in 0..20 {
        rig.h.step();
    }
    let time = rig.app().now - rig.app().build_since;
    assert!(time >= 5.0);
    rig.must_say(&format!("Building… {time:.0} s", time = time.floor()));
}

/// The user moves a parameter twice: the seconds are those of the build that runs now.
#[test]
fn a_build_that_replaces_a_running_one_counts_from_zero() {
    let mut rig = state(running(), None);
    let says = |rig: &Rig, s: f64| rig.must_say(&format!("Building… {s:.0} s"));
    let wait = |rig: &mut Rig| (0..20).for_each(|_| rig.h.step());
    let runs = |generation| BuildStatus {
        generation,
        state: running(),
        shown: None,
        finished: None,
        tried: vec![],
    };
    wait(&mut rig);
    // The same build told again goes on counting.
    let since = rig.app().build_since;
    rig.server.get().status(runs(1));
    rig.settle();
    assert_eq!(rig.app().build_since, since);

    let before = rig.app().now;
    rig.server.get().status(runs(2));
    rig.settle();
    assert!(rig.app().build_since >= before);
    let time = rig.app().now - rig.app().build_since;
    says(&rig, time.floor());
}

/// A page opened while the source is being repaired: the model is from before the mistake.
#[test]
fn a_page_opened_during_the_next_build_knows_that_the_last_one_failed() {
    let mut server = FakeServer::state(running(), old());
    server.build.finished = Some(13);
    server.build.generation = 14;
    let rig = Rig::new(server);
    assert!(rig.view.get().look.stale);
}

#[test]
fn a_rebuild_leaves_the_old_model_in_use() {
    let mut rig = state(running(), old());
    rig.must_say("Building…");
    assert!(!rig.view.get().look.stale);
    rig.hit("plate", 0, "");
    assert_eq!(rig.selected(), ["plate"]);
}

#[test]
fn errors_are_listed_with_their_place_and_the_old_model_turns_grey() {
    let mut rig = state(rejected(), old());
    assert!(rig.view.get().look.stale);
    rig.must_say("The source has 1 error");
    rig.must_say("You still see build 12, drawn grey");
    rig.must_say("E0402");
    rig.must_say("kopf.datum:28");
    rig.must_say("───┬──");
    rig.must_say("1 error, showing build 12");
    // The list can be put away and fetched back.
    rig.click("Hide this list");
    assert!(!rig.says("E0402"));
    rig.click("1 error, showing build 12");
    rig.must_say("E0402");

    // Building again does not make the old model fresh.
    rig.server.get().status(BuildStatus {
        generation: 14,
        state: running(),
        shown: Some(12),
        finished: Some(13),
        tried: vec![],
    });
    rig.settle();
    assert!(rig.view.get().look.stale);
    rig.server.get().rebuilt(demo::scene(14));
    rig.settle();
    assert!(!rig.view.get().look.stale);
    assert!(!rig.says("E0402"));
}

#[test]
fn a_crash_shows_the_signal_and_the_last_words() {
    let rig = state(crashed(), None);
    rig.must_say("The build crashed (signal 11, segmentation fault)");
    rig.must_say("not in your source");
    rig.must_say("BRepFilletAPI_MakeFillet");
}

#[test]
fn a_build_that_took_too_long_and_a_missing_file() {
    let rig = state(BuildState::TimedOut { seconds: 300.0 }, old());
    rig.must_say("The build was stopped after 5 min 00 s");
    rig.must_say("--build-timeout");
    assert!(rig.view.get().look.stale);

    let path = "designs/kopf.datum".into();
    let rig = state(BuildState::SourceMissing { path }, old());
    rig.must_say("The source file is gone");
    rig.must_say("designs/kopf.datum");
    let reload = rig.h.get_by_label("Reload");
    assert!(!reload.accesskit_node().is_disabled());
}

#[test]
fn a_design_without_parts_says_how_to_emit_one() {
    let mut server = FakeServer::with(Scene {
        generation: 3,
        ..Default::default()
    });
    server.build.state = BuildState::Done {
        seconds: 0.1,
        triangles: 0,
        faces_exact: 0,
        faces: 0,
        empty: true,
        warnings: vec![],
    };
    let rig = Rig::new(server);
    rig.must_say("This design makes nothing");
    rig.must_say("emit\u{a0}bracket();");
}

/// While one tries out parameters, a `require` that fails is no error of the source.
#[test]
fn values_that_break_a_requirement_are_not_blamed_on_the_source() {
    let BuildState::Rejected { mut diagnostics } = rejected() else {
        unreachable!()
    };
    for d in &mut diagnostics {
        d.code = None;
    }
    let mut server = FakeServer::state(BuildState::Rejected { diagnostics }, old());
    server.agent = AgentLink::Absent;
    let rig = Rig::new(server);
    rig.must_say("These values do not work together");
    assert!(!rig.says("The source has"));
}

#[test]
fn warnings_wait_in_the_bar() {
    let mut server = FakeServer::with(demo::scene(12));
    if let BuildState::Done { warnings, .. } = &mut server.build.state {
        warnings.push(diagnostic(false));
    }
    let mut rig = Rig::new(server);
    assert!(!rig.says("W0491"));
    assert!(!rig.view.get().look.stale);
    rig.click("1 warning");
    rig.must_say("W0491");
}

#[test]
fn a_build_whose_model_is_still_on_the_way_says_so() {
    let mut server = FakeServer::with(demo::scene(12));
    server.scene = None;
    let rig = Rig::new(server);
    rig.must_say("Receiving the model");
}

#[test]
fn another_version_means_reload_the_page_and_nothing_else() {
    let mut server = FakeServer::with(demo::scene(12));
    server.proto = PROTO_VERSION + 1;
    let mut rig = Rig::new(server);
    rig.must_say("This page is out of date");
    rig.h.get_by_label("Reload the page");
    assert!(!rig.says("kopf_assembly"));
    // Dialling again would meet the same server.
    for _ in 0..100 {
        rig.h.step();
    }
    assert_eq!(rig.server.get().dials, 1);
}

#[test]
fn when_the_agent_is_gone_one_can_look_but_not_talk() {
    let mut server = FakeServer::with(demo::scene(12));
    server.agent = AgentLink::Ended;
    let mut rig = Rig::new(server);
    rig.must_say("The agent session has ended");
    rig.hit("plate", 0, "");
    assert_eq!(rig.selected(), ["plate"]);
    for name in ["Send", "Reload", "Message to the agent"] {
        let node = rig.h.get_by_label(name);
        assert!(node.accesskit_node().is_disabled(), "{name}");
    }
    // The server closes the line right after; that is not a lost connection.
    rig.server.get().down = true;
    rig.server.get().hang_up();
    rig.settle();
    rig.must_say("The agent session has ended");
    assert!(!rig.says("Connection lost"));
}

#[test]
fn a_narrow_window_starts_with_the_model_alone() {
    let mut rig = Rig::sized(
        FakeServer::with(demo::scene(12)),
        [760.0, 600.0],
        egui::Theme::Dark,
    );
    assert!(!rig.says("2101_kopf"));
    rig.click("Show the parts");
    rig.must_say("2101_kopf");
    // There is room for one of them.
    rig.click("Show the details");
    assert!(!rig.says("2101_kopf"));
    rig.must_say("Nothing selected");
}

#[test]
fn a_window_in_which_nothing_happens_comes_to_rest() {
    let mut rig = Rig::ready();
    rig.hit("bore_hole", 2, "");
    assert!(rig.h.try_run().is_ok(), "it keeps drawing for nothing");
}

#[test]
fn the_view_menus_turn_the_camera_and_the_colours() {
    let mut rig = Rig::ready();
    rig.click("View ▾");
    rig.click("Perspective");
    assert!(rig.view.get().camera.unwrap().perspective);
    rig.click("View ▾");
    rig.click("Top");
    assert_eq!(rig.view.get().views, [(NamedView::Top, vec![])]);
    let before = rig.app().colors.clone();
    rig.click("Colours ▾");
    rig.click("One per step");
    assert_eq!(rig.view.get().look.color_by, ColorBy::Feature);
    // The swatches follow, or they would lie.
    assert_ne!(rig.app().colors, before);
}

#[test]
fn the_user_can_say_what_they_scroll_with() {
    let mut rig = Rig::ready();
    rig.must_say("Two fingers");
    rig.click("View ▾");
    rig.click("Mouse");
    assert_eq!(rig.view.get().scrolling, Scrolling::Mouse);
    // What two fingers do now, the wheel's line says.
    assert!(!rig.says("Two fingers"));
    rig.click("View ▾");
    rig.click("Touchpad");
    assert_eq!(rig.view.get().scrolling, Scrolling::Touchpad);
}

#[test]
fn a_mac_has_other_keys() {
    let mut rig = Rig::ready();
    rig.must_say("Alt + click");
    rig.must_say("Right button, drag");
    rig.h.ctx.set_os(egui::os::OperatingSystem::Mac);
    // None of our fonts has ⌥. In the browser eframe asks the browser to draw it.
    rig.h
        .ctx
        .set_missing_glyph_policy(egui::epaint::text::MissingGlyphPolicy::Tofu);
    rig.settle();
    rig.must_say("⌥ + click");
    rig.must_say("Two fingers pressed, drag");
    assert!(!rig.says("Alt"));
}

#[test]
fn the_tools_fit_into_a_narrow_view() {
    let mut rig = Rig::sized(
        FakeServer::with(demo::scene(12)),
        [760.0, 600.0],
        egui::Theme::Dark,
    );
    rig.click("Show the details");
    rig.key(egui::Key::S);
    let view = rig.app().view_rect;
    assert!(view.width() < 500.0);
    for tool in ["Measure", "Colours ▾", "Cut across X", "Close the section"] {
        let rect = rig.h.get_by_label(tool).rect();
        assert!(view.contains_rect(rect), "{tool} at {rect} in {view}");
    }
}

#[test]
fn the_bar_speaks_of_origins_only_when_some_are_approximate() {
    let with = |exact: u64, all: u64| {
        let mut server = FakeServer::with(demo::scene(12));
        if let BuildState::Done {
            faces_exact, faces, ..
        } = &mut server.build.state
        {
            (*faces_exact, *faces) = (exact, all);
        }
        Rig::new(server)
    };
    assert!(!with(23, 23).says("of faces"));
    with(95, 100).must_say("5 % of faces: origin approximate");
    // One in many is still one.
    with(4999, 5000).must_say("Under 1 % of faces: origin approximate");
}
