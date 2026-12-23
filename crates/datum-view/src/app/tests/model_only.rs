//! The model only: what lies over it comes when it is wanted and goes again, and never moves it.

use egui::{pos2, vec2, Event, Key, PointerButton, Pos2, Rect};

use super::super::screen::Esc;
use super::*;
use crate::viewport::{Pull, PullStep};

impl Rig {
    fn only(server: FakeServer) -> Rig {
        let mut rig = Rig::new(server);
        rig.key(Key::O);
        rig.wait(1.0);
        rig
    }

    fn model() -> Rig {
        Self::only(FakeServer::with(demo::scene(12)))
    }

    /// Frames for so many seconds, as they come when nothing happens.
    fn wait(&mut self, seconds: f64) {
        let until = self.app().now + seconds;
        while self.app().now < until {
            self.h.step();
        }
    }

    /// Rest the pointer there.
    fn rest(&mut self, at: Pos2) {
        self.h.hover_at(at);
        self.wait(1.2);
    }

    fn left_edge(&self) -> Pos2 {
        self.app().view_rect.left_center() + vec2(5.0, 80.0)
    }

    fn right_edge(&self) -> Pos2 {
        self.app().view_rect.right_center() + vec2(-5.0, 80.0)
    }

    fn middle(&self) -> Pos2 {
        self.app().view_rect.center()
    }

    fn parts(&self) -> bool {
        self.says("2101_kopf")
    }

    fn details(&self) -> bool {
        self.says("Nothing selected")
    }

    /// The agent answers the message with this number.
    fn reply(&mut self, id: u64, text: &str) {
        let mut server = self.server.get();
        let i = server.messages.iter().position(|m| m.id == id).unwrap();
        let record = &mut server.messages[i];
        record.state = MessageState::Answered;
        record.replies.push(text.into());
        let record = record.clone();
        server.say(ServerMsg::Message(record));
        drop(server);
        self.settle();
    }
}

#[test]
fn the_model_gets_the_whole_window_and_gives_it_back() {
    let mut rig = Rig::ready();
    let before = rig.app().view_rect;
    let window = rig.h.ctx.content_rect();
    rig.click("Model only");
    rig.wait(1.0);
    let now = rig.app().view_rect;
    assert!(
        now.width() > window.width() - 20.0 && now.height() > window.height() - 20.0,
        "{now} of {window}"
    );
    for gone in ["Reload", "Agent is waiting", "Send", "Build 12"] {
        assert!(!rig.says(gone), "{gone}");
    }
    assert!(!rig.parts() && !rig.details());
    rig.click("Leave model only");
    rig.wait(1.0);
    assert_eq!(rig.app().view_rect, before);
    assert!(rig.parts() && rig.details());
}

/// Full screen is the browser's, the model only is ours. Neither switches the other.
#[test]
fn both_modes_are_switched_in_any_order() {
    for order in [
        ["o", "f", "o", "f"],
        ["f", "o", "o", "f"],
        ["o", "f", "f", "o"],
    ] {
        let mut rig = Rig::ready();
        let (mut only, mut full) = (false, false);
        for key in order {
            if key == "o" {
                rig.key(Key::O);
                only = !only;
            } else {
                assert_eq!(rig.shift_f(), [!full]);
                full = !full;
                rig.full_screen(full);
            }
            assert_eq!(rig.app().only.on, only, "{order:?}");
            rig.h.get_by_label(if only {
                "Leave model only"
            } else {
                "Model only"
            });
            rig.h.get_by_label(if full {
                "Leave full screen"
            } else {
                "Full screen"
            });
        }
    }
}

#[test]
fn a_panel_comes_to_a_resting_pointer_and_goes_after_it() {
    let mut rig = Rig::model();
    let model = rig.app().view_rect;
    rig.h.hover_at(rig.left_edge());
    rig.h.step();
    assert!(!rig.parts(), "who only passes wants nothing");
    rig.rest(rig.left_edge());
    assert!(rig.parts());
    // The pointer is on it, also far from the edge.
    rig.rest(pos2(200.0, 300.0));
    assert!(rig.parts());
    rig.rest(rig.middle());
    assert!(!rig.parts());

    rig.rest(rig.right_edge());
    assert!(rig.details());
    assert_eq!(rig.app().view_rect, model);
    rig.rest(rig.middle());
    assert!(!rig.details());
}

/// There the system has its menu bar, its Dock and its hot corners.
#[test]
fn corners_call_no_panel() {
    let mut rig = Rig::model();
    let view = rig.app().view_rect;
    for at in [
        view.left_top(),
        view.left_bottom(),
        view.right_top(),
        view.right_bottom(),
    ] {
        rig.rest(at + (view.center() - at).normalized() * 12.0);
        assert!(!rig.parts() && !rig.details(), "{at}");
    }
}

#[test]
fn nothing_slides_in_while_something_is_dragged_or_scrolled() {
    let mut rig = Rig::model();
    let edge = rig.left_edge();
    rig.h.hover_at(rig.middle());
    rig.h.drag_at(rig.middle());
    rig.rest(edge);
    assert!(!rig.parts(), "a button is held");
    rig.h.drop_at(edge);
    rig.h.step();

    rig.point_at(rig.middle());
    rig.h.hover_at(edge);
    for _ in 0..8 {
        rig.h.event(Event::MouseWheel {
            unit: egui::MouseWheelUnit::Point,
            delta: vec2(3.0, 0.0),
            phase: egui::TouchPhase::Move,
            source: egui::MouseWheelSource::Unknown,
            modifiers: Default::default(),
        });
        rig.h.step();
    }
    assert!(!rig.parts(), "two fingers move the model");

    // The arrow of the cut is the view's: the button is down.
    rig.rest(rig.middle());
    rig.key(Key::S);
    rig.h.hover_at(edge);
    let held = Pull {
        offset: 3.0,
        step: PullStep::Held,
    };
    rig.h.event(Event::PointerButton {
        pos: edge,
        button: PointerButton::Primary,
        pressed: true,
        modifiers: Default::default(),
    });
    rig.view.pull(held);
    rig.wait(1.0);
    assert!(!rig.parts(), "the cut is dragged");
}

#[test]
fn a_panel_comes_by_its_key_and_stays_until_it_was_used() {
    let mut rig = Rig::model();
    rig.point_at(rig.middle());
    rig.key(Key::P);
    rig.wait(2.0);
    assert!(rig.parts(), "the pointer had no time to get there");
    rig.rest(pos2(120.0, 200.0));
    rig.rest(rig.middle());
    assert!(!rig.parts());
    rig.key(Key::D);
    rig.wait(0.5);
    assert!(rig.details());
    rig.key(Key::D);
    rig.wait(0.5);
    assert!(!rig.details());
    rig.click("Show the details");
    rig.wait(0.5);
    assert!(rig.details());
}

#[test]
fn a_pinned_panel_stays_and_is_remembered_and_the_rest_makes_room() {
    let mut rig = Rig::model();
    let model = rig.app().view_rect;
    let fit = |rig: &Rig| rig.h.get_by_label("Fit").rect().center().x;
    let before = fit(&rig);
    rig.rest(rig.left_edge());
    rig.click("Keep the parts here");
    rig.rest(rig.middle());
    assert!(rig.parts());
    assert_eq!(rig.app().view_rect, model);
    assert!(fit(&rig) > before + 50.0);
    // Whatever is framed from now on stays clear of it.
    let covered = rig.view.get().look.covered;
    assert!(covered.left > 200.0 && covered.right == 0.0);

    let [_, word, ..] = rig.app().habits();
    let mut next = Rig::model();
    let app = next.h.state_mut();
    super::super::panels::from_word([&mut app.left, &mut app.right], &word);
    next.settle();
    assert!(next.parts() && !next.details());

    // Let go, it is there until the pointer leaves it.
    rig.rest(pos2(150.0, 200.0));
    rig.click("Keep the parts here");
    assert!(rig.parts());
    rig.rest(rig.middle());
    assert!(!rig.parts());
}

#[test]
fn who_writes_in_a_panel_keeps_it() {
    let mut rig = Rig::model();
    rig.key(Key::P);
    rig.wait(0.5);
    rig.h.get_by_label("Find a part, a step or a line").focus();
    rig.settle();
    rig.rest(pos2(120.0, 200.0));
    rig.rest(rig.middle());
    assert!(rig.parts());
}

#[test]
fn what_is_selected_is_said_in_short() {
    let mut rig = Rig::model();
    rig.hit("bore_hole", 2, "");
    for said in ["bore_hole", "kopf.datum:42", "Diameter", "6.00 mm"] {
        rig.must_say(said);
    }
    assert!(!rig.says("Copy reference"));
    let card = overlay_rect(&rig, "selected");
    rig.click("Details");
    rig.wait(0.5);
    rig.must_say("Copy reference");
    assert!(card.is_positive());
    // The panel says it all.
    assert!(!rig.says("Everything about it"));
    rig.key(Key::D);
    rig.key(Key::M);
    assert!(rig.says("Stop measuring") && !rig.says("Details"));
}

fn overlay_rect(rig: &Rig, id: &str) -> Rect {
    let id = egui::Id::unique(id);
    rig.h
        .ctx
        .memory(|m| m.area_rect(id))
        .unwrap_or(Rect::NOTHING)
}

#[test]
fn a_message_is_written_over_the_model() {
    let mut rig = Rig::model();
    let model = rig.app().view_rect;
    rig.hit("bore_hole", 2, "");
    rig.h.event(Event::Text("/".into()));
    rig.settle();
    rig.must_say("About");
    assert_eq!(rig.app().view_rect, model);
    rig.type_message("2 mm bigger");
    // Adding to it does not close it.
    rig.hit("2102_leg", 0, "shift");
    rig.must_say("Message to the agent");
    rig.key(Key::Enter);
    let sent = rig.server.get().sent().last().cloned().cloned().unwrap();
    assert_eq!((sent.text.as_str(), sent.picks.len()), ("2 mm bigger", 2));
    // The agent's picture has the size of what the user saw.
    assert_eq!(
        sent.view.size,
        [f64::from(model.width()), f64::from(model.height())]
    );
    assert!(!rig.says("About"));
    rig.must_say("Sent");
}

#[test]
fn a_started_message_is_not_lost_when_the_line_is_closed() {
    let mut rig = Rig::ready();
    rig.type_message("make it");
    rig.click("Model only");
    rig.h.get_by_label("Message to the agent").focus();
    rig.settle();
    rig.key(Key::Escape);
    assert!(!rig.says("Send"));
    assert_eq!(rig.app().draft.text, "make it");
    rig.click("Message");
    rig.must_say("Send");
    assert_eq!(rig.app().draft.text, "make it");
}

/// Sent, answered, and the card with the answer is gone before anybody looked.
#[test]
fn an_unread_reply_is_never_missed() {
    let mut server = FakeServer::with(demo::scene(12));
    server.messages = messaging::conversation();
    let mut rig = Rig::only(server);
    let unread = |rig: &Rig| rig.app().unread();
    assert_eq!(unread(&rig), 0, "those were in sight before");

    rig.reply(2, "Yes, 20 mm are enough.");
    rig.must_say("Yes, 20 mm are enough.");
    rig.wait(40.0);
    assert!(!rig.says("Yes, 20 mm are enough."));
    assert_eq!(unread(&rig), 1);
    // Also after the connection was lost: it is told once more.
    rig.server.get().hang_up();
    rig.wait(5.0);
    assert_eq!(unread(&rig), 1);
    rig.wait(40.0);
    rig.click("Message");
    rig.must_say("Yes, 20 mm are enough.");
    assert_eq!(unread(&rig), 0);
    assert!(rig.app().toasts.shown.is_empty(), "it is said twice");

    // What is read in the conversation needs no card.
    rig.reply(2, "And the nut holds.");
    assert_eq!(unread(&rig), 0);
    assert!(rig.app().toasts.shown.is_empty());

    // Who closes the card has read it.
    rig.click("Message");
    rig.reply(2, "Anything else?");
    assert_eq!(unread(&rig), 1);
    rig.click("Close this note");
    assert_eq!(unread(&rig), 0);
}

/// The time a note stays begins when it can be read.
#[test]
fn an_answer_that_came_while_the_tab_was_hidden_is_shown() {
    let mut server = FakeServer::with(demo::scene(12));
    server.messages = messaging::conversation();
    let mut rig = Rig::only(server);
    let mut record = messaging::conversation().remove(1);
    record.replies.push("Yes, 20 mm are enough.".into());
    rig.server.get().say(ServerMsg::Message(record));
    rig.hide(600);
    rig.settle();
    rig.must_say("Yes, 20 mm are enough.");
    rig.wait(10.0);
    rig.must_say("Yes, 20 mm are enough.");
    rig.wait(30.0);
    assert!(!rig.says("Yes, 20 mm are enough."));
}

#[test]
fn a_failure_goes_by_itself_but_is_not_forgotten() {
    let mut rig = Rig::model();
    rig.server.get().garbage("{");
    rig.settle();
    rig.must_say("could not read");
    rig.wait(40.0);
    assert!(!rig.says("could not read"));
    assert_eq!(rig.app().toasts.missed.len(), 1);
    rig.click("The build and the agent");
    rig.must_say("could not read");
    rig.must_say("Agent is waiting");
    rig.must_say("Reload");
    assert!(rig.app().toasts.missed.is_empty());

    // With the bars back it waits there to be closed.
    let mut rig = Rig::model();
    rig.server.get().garbage("{");
    rig.wait(40.0);
    rig.key(Key::O);
    rig.wait(20.0);
    rig.must_say("could not read");
}

/// Every pin of an argument that has another name now is a failure of its own.
#[test]
fn many_failures_leave_the_model_in_sight_and_none_is_lost() {
    for only in [false, true] {
        let mut rig = if only { Rig::model() } else { Rig::ready() };
        let fail = |rig: &mut Rig, n: u32| {
            rig.server.get().say(ServerMsg::Failed {
                what: "parameter".into(),
                why: format!("no argument a{n}."),
            });
        };
        (0..60).for_each(|n| fail(&mut rig, n));
        rig.settle();
        let all = |rig: &Rig| -> Vec<egui::Rect> {
            let notes = rig.h.query_all_by_label_contains("A value was dropped");
            notes.map(|n| n.rect()).collect()
        };
        assert_eq!(all(&rig).len(), 3, "{only}");
        assert!(all(&rig).iter().all(|r| r.top() > 400.0), "{only}");
        rig.must_say("no argument a59.");
        rig.must_say("57 more failures");
        // The next one comes forward when one is closed, where they wait to be closed.
        rig.h
            .get_all_by_label("Close this note")
            .next()
            .unwrap()
            .click();
        rig.settle();
        assert_eq!(all(&rig).len(), if only { 2 } else { 3 });
        rig.click("Show them");
        assert_eq!(all(&rig).len(), 60, "{only}");
        rig.must_say("no argument a0.");
        rig.key(Key::Escape);
        assert!(!rig.says("more failure"), "{only}");
        assert!(rig.app().toasts.missed.is_empty());
    }
}

#[test]
fn only_what_is_wrong_is_said_in_words() {
    let mut rig = Rig::model();
    rig.server.get().status(BuildStatus {
        generation: 13,
        state: states::rejected(),
        shown: Some(12),
        finished: Some(13),
        tried: vec![],
    });
    rig.settle();
    rig.must_say("1 error, showing build 12");
    // The list covers the model only when it is asked for.
    assert!(!rig.says("E0402"));
    rig.click("1 error, showing build 12");
    rig.must_say("E0402");
    rig.click("Hide this list");
    rig.server.get().rebuilt(demo::scene(14));
    rig.settle();
    assert!(!rig.says("error"));

    rig.server.get().down = true;
    rig.server.get().hang_up();
    rig.settle();
    rig.must_say("Connection lost");
    rig.h.get_by_label("Try now");
}

/// Without a model there is nothing to measure or to cut, but the window is the same: one can leave
/// the mode, write to the agent, and read what is wrong.
#[test]
fn a_design_that_was_rejected_leaves_the_tools_of_the_window() {
    let before = Rig::only(FakeServer::state(states::rejected(), None));
    let mut during = Rig::only(FakeServer::idle());
    during.server.get().status(BuildStatus {
        generation: 1,
        state: states::rejected(),
        shown: None,
        finished: Some(1),
        tried: vec![],
    });
    during.settle();
    for mut rig in [before, during] {
        // There is no model it could hide, so nobody has to ask for it.
        rig.must_say("The source has 1 error");
        rig.must_say("E0402");
        rig.must_say("───┬──");
        rig.click("Hide this list");
        assert!(!rig.says("E0402"));
        rig.click("Show what went wrong");
        rig.must_say("E0402");
        rig.h.get_by_label("Full screen");
        assert!(rig.h.query_by_label("Measure").is_none());
        rig.click("Message");
        rig.type_message("What is wrong?");
        rig.click("Send");
        assert_eq!(rig.server.get().sent()[0].text, "What is wrong?");
        rig.click("Leave model only");
        assert!(!rig.app().only.on);
        rig.must_say("E0402");
    }
    // Nor while there is nothing at all.
    for server in [
        FakeServer::idle(),
        FakeServer::state(states::running(), None),
    ] {
        let mut rig = Rig::only(server);
        rig.h.get_by_label("Message");
        rig.h.get_by_label("Full screen");
        rig.click("Leave model only");
        assert!(!rig.app().only.on);
    }
}

/// Esc and Backspace do the same here, and neither leaves the mode.
#[test]
fn one_step_back_at_a_time_and_never_out_of_the_mode() {
    for (key, esc) in [
        (Key::Escape, Esc::Back),
        (Key::Backspace, Esc::Back),
        (Key::Backspace, Esc::EndsFullScreen),
    ] {
        let mut rig = Rig::model();
        rig.page_says(esc, &[]);
        rig.hit("bore_hole", 0, "");
        rig.key(Key::M);
        rig.key(Key::P);
        rig.wait(0.5);
        rig.key(key);
        assert!(!rig.app().measure.on);
        assert_eq!(rig.selected(), ["bore_hole"]);
        for _ in 0..8 {
            rig.key(key);
        }
        rig.wait(0.5);
        assert!(rig.selected().is_empty() && !rig.parts());
        assert!(rig.app().only.on);
    }
}

#[test]
fn parameters_are_changed_over_the_model() {
    let mut server = FakeServer::with(demo::scene(12));
    server.params = Some(parameters::params());
    server.agent = AgentLink::Absent;
    let mut rig = Rig::only(server);
    // Nobody would read a message.
    assert!(rig.h.query_by_label("Message").is_none());
    rig.rest(rig.left_edge());
    rig.must_say("Reset all");
    let slider = rig.h.get_by_label("width slider").rect().center();
    rig.h.drag_at(slider);
    rig.h.step();
    // Far out of the panel with the button held.
    rig.rest(rig.middle());
    rig.must_say("Reset all");
    rig.h.drop_at(rig.middle());
    rig.rest(rig.middle());
    assert!(!rig.says("Reset all"));
}

/// On the smallest window that is asked for, with everything there is.
#[test]
fn nothing_lies_over_anything_else_in_a_small_window() {
    let mut server = FakeServer::with(demo::scene(12));
    server.messages = messaging::conversation();
    let mut rig = Rig::sized(server, [1024.0, 700.0], egui::Theme::Dark);
    rig.key(Key::O);
    rig.hit("bore_hole", 2, "");
    rig.key(Key::S);
    rig.key(Key::M);
    rig.key(Key::M);
    rig.click("Message");
    rig.wait(1.0);
    let ids = ["state", "toolbar", "section", "selected", "message line"];
    let rects = ids.map(|id| overlay_rect(&rig, id));
    for (i, a) in rects.iter().enumerate() {
        assert!(rig.app().view_rect.contains_rect(*a), "{} {a}", ids[i]);
        for (j, b) in rects.iter().enumerate().skip(i + 1) {
            assert!(!a.intersects(*b), "{} {a} and {} {b}", ids[i], ids[j]);
        }
    }
    let top = rig.app().look.covered.top;
    assert!(rects[2].bottom() <= rig.app().view_rect.top() + top + 2.0);
}

/// Where there is no room for both, a pinned panel makes way for the other one and comes back.
#[test]
fn a_pin_outlives_the_other_panel_and_a_small_window() {
    let pins = |rig: &Rig| rig.app().habits()[1].rsplit('-').next().unwrap().to_owned();
    for (width, both) in [(760.0, true), (640.0, false)] {
        let server = FakeServer::with(demo::scene(12));
        let mut rig = Rig::sized(server, [width, 700.0], egui::Theme::Dark);
        rig.key(Key::O);
        rig.key(Key::P);
        rig.click("Keep the parts here");
        rig.rest(rig.right_edge());
        assert!(rig.details());
        assert_eq!(rig.parts(), both, "{width}");
        rig.rest(rig.middle() - vec2(if both { 0.0 } else { 200.0 }, 0.0));
        assert!(rig.parts() && !rig.details(), "{width}");
        assert_eq!(pins(&rig), "l");
    }

    let mut rig = Rig::model();
    rig.key(Key::P);
    rig.click("Keep the parts here");
    rig.key(Key::D);
    rig.click("Keep the details here");
    for size in [[640.0, 700.0], [1280.0, 800.0]] {
        rig.h.set_size(size.into());
        rig.settle();
        assert_eq!(pins(&rig), "lr");
    }
    assert!(rig.parts() && rig.details());
}
