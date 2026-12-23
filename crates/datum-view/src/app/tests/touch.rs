//! The window on a phone or a tablet: everything is there, nothing lies over anything else, and
//! nothing needs a keyboard.

use egui::accesskit::Role;
use egui::{pos2, Event, Key, Pos2, Rect, Theme, TouchPhase};

use super::super::{overlay, theme as style};
use super::*;

const UPRIGHT: [f32; 2] = [390.0, 760.0];
const SIDEWAYS: [f32; 2] = [844.0, 390.0];

/// With all that can stand in the bar, and something said.
fn busy() -> FakeServer {
    let mut server = FakeServer::with(demo::scene(12));
    server.messages = messaging::conversation();
    server.params = Some(parameters::params());
    server
}

impl Rig {
    fn phone(size: [f32; 2]) -> Rig {
        Rig::touched(busy(), size, Theme::Dark)
    }

    /// The number of a parameter; while one writes in it, it is a text.
    fn field<'a>(&'a self, name: &'a str) -> egui_kittest::Node<'a> {
        let is_it = |role: Role| self.h.query_by_role_and_label(role, name);
        is_it(Role::SpinButton)
            .or_else(|| is_it(Role::TextInput))
            .expect("a field")
    }

    fn rect(&self, label: &str) -> Rect {
        self.h.get_by_label(label).rect()
    }

    /// The cards over the model that are there, and the view cube.
    fn cards(&self) -> Vec<(&'static str, Rect)> {
        let ids = [
            "toolbar",
            "section",
            "measure",
            "kept",
            "state",
            "selected",
            "message line",
        ];
        let ctx = &self.h.ctx;
        let there = |id: &str| {
            let id = egui::Id::unique(id);
            ctx.memory(|m| m.areas().visible_layer_ids().iter().any(|l| l.id == id))
        };
        let shown = ids.into_iter().filter(|id| there(id));
        let mut out: Vec<_> = shown
            .filter_map(|id| Some((id, overlay::place_of(ctx, id)?)))
            .collect();
        let view = self.app().view_rect;
        let down = self.view.get().look.cube_down;
        // As the 3D view decides: in a small one there is none.
        let room = view.width() > 286.0 && view.height() - down > 234.0;
        if room && !self.view.get().look.no_cube {
            let at = pos2(view.right() - 134.0, view.top() + 4.0 + down);
            out.push(("cube", Rect::from_min_size(at, egui::vec2(130.0, 130.0))));
        }
        out
    }

    /// A finger comes down there or is lifted, as eframe says it.
    fn touch(&mut self, at: Pos2, down: bool) {
        self.h.event(Event::PointerButton {
            pos: at,
            button: egui::PointerButton::Primary,
            pressed: down,
            modifiers: Default::default(),
        });
        if !down {
            self.h.event(Event::PointerGone);
        }
        let phase = if down {
            TouchPhase::Start
        } else {
            TouchPhase::End
        };
        self.h.event(Event::Touch {
            device_id: egui::TouchDeviceId(0),
            id: egui::TouchId(0),
            phase,
            pos: at,
            force: None,
        });
    }

    /// A finger comes down there and stays for so many seconds.
    fn hold(&mut self, at: Pos2, seconds: f64) {
        self.touch(at, true);
        self.h.step();
        let until = self.app().now + seconds;
        while self.app().now < until {
            self.h.step();
        }
        self.touch(at, false);
        self.settle();
    }
}

/// A phone with the real 3D view, without a graphics device.
fn with_the_real_view(size: [f32; 2]) -> Rig {
    let server = Server::new(busy());
    let app = ViewerApp::with(
        Link::new("ws://test/ws".into(), server.dial()),
        Box::new(crate::viewport::Viewport::new()),
        Box::new(|ctx| ctx.input(|i| i.time)),
        "tab".into(),
    );
    let h = Harness::builder()
        .with_size(size)
        .with_context_setup(theme::install)
        .build_ui_state(
            |ui, app: &mut ViewerApp| {
                app.listen(ui.ctx());
                app.window(ui);
            },
            app,
        );
    let (view, hidden) = (View::default(), Rc::default());
    let mut rig = Rig {
        h,
        server,
        view,
        hidden,
    };
    let ctx = rig.h.ctx.clone();
    rig.app_mut().use_fingers(&ctx, true);
    (0..10).for_each(|_| rig.settle());
    rig
}

/// From the smallest phone to a tablet, also the sizes at which the bar changes.
#[test]
fn everything_in_the_bar_and_the_tools_can_be_touched() {
    for size in [
        [360.0, 600.0],
        UPRIGHT,
        [598.0, 800.0],
        [602.0, 800.0],
        [718.0, 800.0],
        [722.0, 800.0],
        SIDEWAYS,
        [820.0, 1100.0],
        [1024.0, 700.0],
    ] {
        let mut rig = Rig::phone(size);
        rig.key(Key::S);
        let window = rig.h.ctx.content_rect();
        let view = rig.app().view_rect;
        let buttons: Vec<(String, Rect)> = rig
            .h
            .query_all_by_role(Role::Button)
            .map(|b| (b.accesskit_node().label().unwrap_or_default(), b.rect()))
            // Rows may be scrolled out of a list.
            .filter(|(_, r)| r.max.y < view.min.y + 180.0)
            .collect();
        assert!(buttons.len() > 8, "{buttons:?}");
        for (i, (name, r)) in buttons.iter().enumerate() {
            assert!(window.contains_rect(*r), "{name} {r} in {window}");
            assert!(r.height() >= 32.0 && r.width() >= 28.0, "{name} {r}");
            for (other, o) in &buttons[i + 1..] {
                let both = r.intersect(*o);
                let apart = both.width() < 1.0 || both.height() < 1.0;
                assert!(apart, "{size:?}: {name} {r} and {other} {o}");
            }
        }
        // The build is said in full, and over it lies nothing either.
        let build = rig.h.get_all_by_label_contains("Build 12").next().unwrap();
        for (name, r) in &buttons {
            assert!(
                !build.rect().intersects(*r),
                "{size:?}: {name} on the build"
            );
        }
    }
}

#[test]
fn a_bar_without_room_keeps_the_rest_in_its_menu() {
    let mut rig = Rig::phone(UPRIGHT);
    for gone in ["Reload", "Agent is waiting", "Model only", "Full screen"] {
        assert!(!rig.says(gone), "{gone}");
    }
    rig.click("More");
    rig.must_say("Agent is waiting for messages");
    rig.must_say("values not in the source");
    rig.must_say("Full screen");
    rig.click("Reload");
    assert!(rig.server.get().heard.contains(&ClientMsg::Reload));
    assert!(!rig.says("Reload"), "the menu has done what it was for");
    rig.click("More");
    rig.click("Model only");
    assert!(rig.app().only.on);
    rig.click("Leave model only");
    assert!(!rig.app().only.on);

    // The colours have no menu of their own.
    assert!(!rig.says("Colours ▾"));
    rig.click("View ▾");
    rig.click("One per step");
    assert_eq!(rig.view.get().look.color_by, ColorBy::Feature);
    rig.click("View ▾");
    rig.click("Back");
    assert_eq!(rig.view.get().views, [(NamedView::Back, vec![])]);
}

#[test]
fn a_panel_lies_under_the_model_and_takes_the_place_of_the_conversation() {
    let mut rig = Rig::phone(UPRIGHT);
    rig.must_say("Is the screw long enough?");
    rig.click("Show the parts");
    let view = rig.app().view_rect;
    assert!(view.width() > 370.0 && view.height() > 200.0, "{view}");
    assert!(rig.rect("2101_kopf, part").min.y > view.max.y);
    assert!(!rig.says("Is the screw long enough?"));
    // One of them at a time.
    rig.click("Show the details");
    assert!(!rig.says("2101_kopf, part"));
    rig.must_say("Nothing selected");
    // And back to what was said.
    rig.click("Show the conversation");
    rig.must_say("Is the screw long enough?");
    assert!(!rig.says("Nothing selected"));
    rig.click("Show the details");
    rig.click("Hide the details");
    rig.must_say("Is the screw long enough?");
    assert!(rig.app().view_rect.height() > view.height());
}

/// On a phone held sideways, or upright with its keyboard out.
#[test]
fn a_low_window_shows_the_conversation_only_when_asked() {
    let mut rig = Rig::phone(SIDEWAYS);
    assert!(rig.app().view_rect.height() > 250.0);
    assert!(!rig.says("Is the screw long enough?"));
    // The agent answers: that is said, and counted until it was read.
    assert_eq!(rig.app().unread(), 0, "what was said before is no news");
    let record = {
        let mut server = rig.server.get();
        let record = server.messages.last_mut().unwrap();
        record.state = MessageState::Answered;
        record.replies.push("It is 2 mm too short.".into());
        record.clone()
    };
    rig.server.get().say(ServerMsg::Message(record));
    rig.settle();
    rig.must_say("It is 2 mm too short.");
    assert_eq!(rig.app().unread(), 1);
    rig.click("Show the conversation, 1 reply not read yet");
    rig.must_say("Is the screw long enough?");
    assert_eq!(rig.app().unread(), 0);
    rig.click("Hide the conversation");
    assert!(!rig.says("Is the screw long enough?"));
}

#[test]
fn who_writes_sees_the_model_and_not_the_panel() {
    // As high as what the keyboard leaves of it.
    let mut rig = Rig::phone([390.0, 420.0]);
    rig.click("Show the parts");
    rig.must_say("2101_kopf, part");
    let before = rig.app().view_rect.height();
    rig.type_message("thicker");
    assert!(!rig.says("2101_kopf, part"));
    assert!(rig.app().view_rect.height() > before + 100.0);
    rig.click("Send");
    rig.must_say("2101_kopf, part");
    // The keyboard goes, and does not come back by itself.
    assert!(!rig.h.ctx.text_edit_focused());
}

/// What the message is about never pushes the words or the button out of the window, and takes no
/// more room for five things than for one.
#[test]
fn a_message_about_many_things_can_still_be_sent() {
    let mut rig = Rig::phone([360.0, 640.0]);
    let window = rig.h.ctx.content_rect();
    rig.hit("bore_hole", 2, "");
    let view = rig.app().view_rect;
    for (name, nth) in [
        ("2102_leg", 1),
        ("bore_hole", 0),
        ("plate", 0),
        ("2101_kopf", 0),
    ] {
        rig.hit(name, nth, "shift");
        for label in ["Message to the agent", "Send"] {
            let r = rig.rect(label);
            assert!(window.contains_rect(r), "{label} {r} in {window}");
        }
    }
    assert_eq!(rig.selected().len(), 5);
    assert_eq!(rig.app().view_rect, view);
    // The latest can be taken out again.
    let latest = format!("Remove {} from the message", rig.selected()[4]);
    let crosses = rig.h.get_all_by_label(&latest);
    assert!(crosses.into_iter().any(|c| window.contains_rect(c.rect())));
}

#[test]
fn measuring_goes_a_step_back_without_a_key() {
    for size in [UPRIGHT, SIDEWAYS] {
        let mut rig = Rig::phone(size);
        rig.click("Measure");
        rig.click("Things");
        assert!(!rig.says("One step back"));
        rig.hit("bore_hole", 0, "");
        rig.must_say("Tap a second thing");
        let back = rig.rect("One step back");
        for other in ["Things", "Points", "Stop measuring"] {
            assert!(!back.intersects(rig.rect(other)), "{other}");
        }
        rig.click("One step back");
        rig.must_say("Tap a corner, an edge, a face");
        assert!(rig.app().measure.on);
    }
}

/// There is no right button, no Shift and no Esc.
#[test]
fn what_needs_a_key_elsewhere_is_done_by_touch() {
    let mut rig = Rig::phone(UPRIGHT);
    rig.hit("plate", 0, "");
    rig.click("Show the parts");
    // One that is not scrolled out of the panel.
    rig.hold(rig.rect("2101_kopf, part").center(), 1.2);
    rig.click("Select as well");
    assert_eq!(rig.selected(), ["plate", "2101_kopf"]);

    rig.click("Measure");
    rig.click("Path");
    rig.must_say("Tap the first point");
    assert!(!rig.says("Hold Alt"));
    rig.click("Hide the parts");
    rig.click("Stop measuring");
    assert!(!rig.app().measure.on);
}

#[test]
fn the_gestures_are_named_that_there_are() {
    let mut rig = Rig::phone(UPRIGHT);
    rig.click("Show the details");
    rig.must_say("Tap anything in the 3D view");
    rig.must_say("One finger");
    for key in ["Shift", "Esc", "wheel", "Right button"] {
        assert!(!rig.says(key), "{key}");
    }
    // A mouse is attached to the tablet.
    let ctx = rig.h.ctx.clone();
    rig.app_mut().use_fingers(&ctx, false);
    rig.settle();
    rig.must_say("Right button");
    assert!(!style::fingers(&ctx));
    assert!(rig.rect("Hide the details").height() < 30.0);
}

/// Over the model a panel goes when something else is touched: a finger rests nowhere.
#[test]
fn a_panel_over_the_model_goes_when_the_model_is_touched() {
    let mut rig = Rig::phone(UPRIGHT);
    rig.click("More");
    rig.click("Model only");
    rig.click("Show the parts");
    rig.must_say("2101_kopf, part");
    rig.hold(rig.rect("2101_kopf, part").center(), 0.05);
    assert_eq!(rig.selected(), ["2101_kopf"]);
    rig.must_say("2101_kopf, part");
    let view = rig.app().view_rect;
    rig.hold(pos2(view.max.x - 10.0, view.center().y - 90.0), 0.05);
    assert!(!rig.says("2101_kopf, part"));
}

/// The view cube is in the corner the tools end in when the window is narrow.
#[test]
fn the_view_cube_is_clear_of_the_tools() {
    let mut rig = Rig::phone(UPRIGHT);
    assert_eq!(rig.view.get().look.cube_down, 0.0, "they end before it");
    rig.click("Section");
    rig.settle();
    let card = overlay::place_of(&rig.h.ctx, "section").unwrap();
    let down = rig.view.get().look.cube_down;
    let top = rig.app().view_rect.top();
    assert!(top + down >= card.bottom() - 1.0, "{down} {card}");
    rig.click("Close the section");
    rig.settle();
    assert_eq!(rig.view.get().look.cube_down, 0.0, "it goes back up");
    assert_eq!(Rig::ready().view.get().look.cube_down, 0.0);
}

#[test]
fn no_card_lies_over_another() {
    for size in [
        [360.0, 640.0],
        [390.0, 664.0],
        UPRIGHT,
        [667.0, 375.0],
        [740.0, 360.0],
        SIDEWAYS,
        [932.0, 430.0],
        [602.0, 800.0],
        [820.0, 1100.0],
        [1024.0, 700.0],
        [1180.0, 820.0],
    ] {
        for panel in [None, Some("the parts"), Some("the details")] {
            let mut rig = Rig::phone(size);
            for at in ["the parts", "the details"] {
                let open = rig.says(&format!("Hide {at}"));
                if open != (panel == Some(at)) {
                    let now = if open { "Hide" } else { "Show" };
                    rig.click(&format!("{now} {at}"));
                }
            }
            for tool in ["Section", "Measure"] {
                rig.click(tool);
                rig.settle();
                let view = rig.app().view_rect;
                let cards = rig.cards();
                for (i, (name, r)) in cards.iter().enumerate() {
                    let what = format!("{size:?}, {panel:?}, {tool}: {name} {r}");
                    assert!(view.expand(1.5).contains_rect(*r), "{what} in {view}");
                    for (other, o) in &cards[i + 1..] {
                        let both = r.intersect(*o);
                        let apart = both.width() < 1.0 || both.height() < 1.0;
                        assert!(apart, "{what} and {other} {o}");
                    }
                }
            }
        }
    }
}

/// Also when the build failed and parameters are held, and with a mouse in a narrow window.
#[test]
fn the_bar_has_room_for_what_is_wrong() {
    let crashed = states::crashed();
    let slow = BuildState::TimedOut { seconds: 60.0 };
    for state in [crashed, slow, states::rejected(), states::running()] {
        for fingers in [true, false] {
            for width in [
                320.0, 360.0, 598.0, 602.0, 680.0, 718.0, 722.0, 768.0, 898.0, 902.0, 1280.0,
            ] {
                let mut server = FakeServer::state(state.clone(), Some(demo::scene(12)));
                server.params = Some(parameters::params());
                server.agent = AgentLink::NotListening;
                let mut rig = Rig::sized(server, [width, 800.0], Theme::Dark);
                let ctx = rig.h.ctx.clone();
                rig.app_mut().use_fingers(&ctx, fingers);
                rig.settle();
                let window = ctx.content_rect();
                let all: Vec<(String, Rect)> = [Role::Button, Role::Label]
                    .into_iter()
                    .flat_map(|role| rig.h.query_all_by_role(role))
                    .map(|n| {
                        let node = n.accesskit_node();
                        let text = node.label().or(node.value()).unwrap_or_default();
                        (text, n.rect())
                    })
                    .filter(|(_, r)| r.center().y < window.min.y + 40.0)
                    .collect();
                for (i, (name, r)) in all.iter().enumerate() {
                    let what = format!("{state:?} {width} {fingers}: {name} {r}");
                    assert!(window.contains_rect(*r), "{what}");
                    for (other, o) in &all[i + 1..] {
                        let both = r.intersect(*o);
                        let apart = both.width() < 1.5 || both.height() < 1.5;
                        assert!(apart, "{what} and {other} {o}");
                    }
                }
            }
        }
    }
}

/// The tap that ends the writing is a tap on the model all the same.
#[test]
fn the_first_tap_after_writing_counts() {
    for (size, panel) in [
        ([390.0, 420.0], false),
        ([390.0, 420.0], true),
        (UPRIGHT, false),
        (UPRIGHT, true),
        (SIDEWAYS, false),
    ] {
        let mut rig = Rig::phone(size);
        if panel {
            rig.click("Show the parts");
        }
        rig.type_message("thicker");
        rig.settle();
        let before = rig.view.get().clicks;
        let view = rig.app().view_rect;
        let at = pos2(view.min.x + 60.0, view.max.y - 30.0);
        rig.hold(at, 0.05);
        assert_eq!(rig.view.get().clicks, before + 1, "{size:?} {panel}");
        // It met the picture that was there, not one a panel had just come back beside.
        assert_eq!(rig.view.get().met, Some(view), "{size:?} {panel}");
        assert_eq!(rig.says("2101_kopf, part"), panel);
        assert!(!rig.h.ctx.text_edit_focused());
    }
}

#[test]
fn a_message_that_was_not_taken_is_shown_in_a_low_window() {
    let mut server = busy();
    server.mute = true;
    let mut rig = Rig::touched(server, SIDEWAYS, Theme::Dark);
    rig.type_message("thicker");
    rig.click("Send");
    let sent = rig.app().outbox[0].client_id.clone();
    rig.type_message("and longer");
    rig.server.get().say(ServerMsg::Refused {
        client_id: sent,
        why: "too much of it".into(),
    });
    rig.settle();
    rig.must_say("not taken: too much of it");
    rig.must_say("Write it again");
}

/// It is wide enough for both, and so low that the model would be a stamp between them.
#[test]
fn a_large_phone_held_sideways_starts_with_the_model() {
    let mut rig = Rig::phone([932.0, 430.0]);
    assert!(rig.app().view_rect.width() > 900.0);
    rig.click("Show the parts");
    rig.click("Show the details");
    assert!(!rig.says("2101_kopf, part"), "one at a time");
    // The keyboard of a tablet takes no panel away, least of all the one that is written in.
    let mut rig = Rig::phone([1180.0, 820.0]);
    rig.must_say("2101_kopf, part");
    rig.h.set_size(egui::vec2(1180.0, 420.0));
    rig.settle();
    rig.must_say("2101_kopf, part");
}

#[test]
fn the_panel_under_the_model_is_as_high_as_before_the_keyboard() {
    let mut rig = Rig::phone(UPRIGHT);
    rig.click("Show the parts");
    let before = rig.app().view_rect;
    let pull = |rig: &mut Rig, to: f32| {
        let from = pos2(195.0, rig.app().view_rect.max.y + 2.0);
        rig.h.hover_at(from);
        rig.h.step();
        rig.h.drag_at(from);
        rig.h.step();
        for k in 1..=6 {
            rig.h.hover_at(from.lerp(pos2(195.0, to), k as f32 / 6.0));
            rig.h.step();
        }
        rig.h.drop_at(pos2(195.0, to));
        rig.settle();
    };
    for pulled in [false, true] {
        if pulled {
            pull(&mut rig, before.max.y - 60.0);
        }
        let high = rig.app().view_rect;
        assert_eq!(high.max.y < before.max.y - 40.0, pulled, "{high}");
        for size in [[390.0, 420.0], UPRIGHT] {
            rig.h.set_size(size.into());
            rig.settle();
            rig.settle();
        }
        assert_eq!(rig.app().view_rect, high);
    }
    // Pulled down it is gone.
    pull(&mut rig, 740.0);
    assert!(!rig.says("2101_kopf, part"));
}

#[test]
fn a_mouse_finds_everything_as_it_was_before_the_fingers() {
    let rig = Rig::ready();
    let ctx = rig.h.ctx.clone();
    let state = |theme| {
        let style = ctx.style_of(theme);
        let clicks = ctx.options(|o| o.input_options.max_click_dist);
        let texts = style.text_styles.clone();
        (
            style.spacing.clone(),
            style.interaction.clone(),
            texts,
            clicks,
        )
    };
    let before = [Theme::Dark, Theme::Light].map(state);
    style::set_fingers(&ctx, true);
    assert!([Theme::Dark, Theme::Light].map(state) != before);
    style::set_fingers(&ctx, false);
    assert!([Theme::Dark, Theme::Light].map(state) == before);
}

/// What is wrong is said in full, and the title gets what that leaves.
#[test]
fn the_title_gives_way_to_what_is_wrong() {
    let slow = BuildState::TimedOut { seconds: 60.0 };
    for (state, says) in [
        (slow, "Build took too long"),
        (states::crashed(), "Build crashed"),
    ] {
        let wide = |width: f32| {
            let server = FakeServer::state(state.clone(), None);
            let rig = Rig::touched(server, [width, 760.0], Theme::Dark);
            rig.rect(says).width()
        };
        let whole = wide(1280.0);
        for width in [360.0, 390.0, 598.0, 700.0] {
            assert!((wide(width) - whole).abs() < 1.0, "{says} at {width}");
        }
    }
}

/// Pinned or not: on a phone there is no room for the model between two panels.
#[test]
fn over_a_narrow_model_there_is_one_panel_at_a_time() {
    for size in [[360.0, 640.0], UPRIGHT, [700.0, 800.0]] {
        let mut rig = Rig::phone(size);
        rig.key(Key::O);
        rig.click("Show the parts");
        rig.click("Keep the parts here");
        // The key does not need the handle, which the panel may cover.
        rig.key(Key::D);
        rig.click("Keep the details here");
        assert!(!rig.says("2101_kopf, part"), "{size:?}");
        rig.must_say("Nothing selected");
        rig.click("Message");
        let room = rig.app().room;
        assert!(room.width() > 200.0, "{size:?}: {room}");
        // A step back changes nothing about what is pinned.
        rig.key(Key::Escape);
        rig.key(Key::Escape);
        rig.must_say("Nothing selected");
        rig.key(Key::P);
        rig.must_say("2101_kopf, part");
        assert!(!rig.says("Nothing selected"));
    }
}

#[test]
fn a_long_message_stays_in_its_box() {
    for size in [[360.0, 640.0], [390.0, 420.0], SIDEWAYS, [1280.0, 800.0]] {
        let mut rig = Rig::phone(size);
        rig.app_mut().draft.text = "Make the plate thicker. ".repeat(160);
        rig.settle();
        rig.settle();
        let window = rig.h.ctx.content_rect();
        let send = rig.rect("Send");
        assert!(window.contains_rect(send), "{size:?}: {send}");
        let view = rig.app().view_rect;
        assert!(view.height() > 0.3 * size[1], "{size:?}: {view}");
    }
}

/// Or the battery is empty before the message is written.
#[test]
fn a_phone_that_waits_for_the_next_letter_draws_nothing() {
    let mut rig = Rig::phone([390.0, 420.0]);
    rig.type_message("thicker");
    let mut drawn = 0;
    for _ in 0..40 {
        rig.h.step();
        let now = |v: &egui::ViewportOutput| v.repaint_delay.is_zero();
        drawn += usize::from(rig.h.output().viewport_output.values().any(now));
    }
    assert!(drawn < 4, "{drawn} of 40 frames asked for another one");
}

/// With the keyboard out a field in the panel gets the room of the model and of the message.
#[test]
fn what_is_written_in_a_panel_is_in_sight() {
    for size in [[375.0, 337.0], [390.0, 410.0], [360.0, 314.0]] {
        let upright = [size[0], size[1] + 320.0];
        let mut rig = Rig::phone(upright);
        let before = rig.app().view_rect;
        rig.click("Show the parts");
        rig.click("Parameters (1 set)");
        let view = rig.app().view_rect;
        assert!(view.height() < before.height());
        for name in ["width", "bores"] {
            rig.field(name).focus();
            rig.settle();
            // The keyboard comes out, and for a while nothing happens.
            rig.h.set_size(size.into());
            (0..4).for_each(|_| rig.settle());
            assert!(
                rig.h.ctx.text_edit_focused(),
                "{size:?}: the field lost the cursor"
            );
            let window = rig.h.ctx.content_rect();
            let field = rig.field(name).rect();
            assert!(window.contains_rect(field), "{size:?}: {name} {field}");
            let tab = rig.rect("Parameters (1 set)");
            assert!(
                tab.max.y <= field.min.y && window.contains_rect(tab),
                "{tab} {field}"
            );
            rig.key(Key::Enter);
            rig.h.set_size(upright.into());
            (0..4).for_each(|_| rig.settle());
            assert_eq!(rig.app().view_rect, view, "{size:?}: all is as before");
        }

        rig.click("Parts");
        rig.h.get_by_label("Find a part, a step or a line").focus();
        rig.settle();
        rig.h.set_size(size.into());
        rig.settle();
        rig.h
            .get_by_label("Find a part, a step or a line")
            .type_text("leg");
        (0..4).for_each(|_| rig.settle());
        let window = rig.h.ctx.content_rect();
        for row in rig.h.get_all_by_label("2102_leg, part") {
            assert!(window.contains_rect(row.rect()), "{size:?}: {}", row.rect());
        }
    }
}

/// A finger on another field, or on a button of the panel, meets what it was meant for.
#[test]
fn a_tap_in_a_panel_that_is_written_in_is_not_lost() {
    let mut rig = Rig::phone([390.0, 410.0]);
    rig.click("Show the parts");
    rig.click("Parameters (1 set)");
    rig.field("width").focus();
    (0..3).for_each(|_| rig.settle());
    rig.hold(rig.rect("Parts").center(), 0.05);
    rig.must_say("2101_kopf, part");
}

#[test]
fn the_view_cube_finds_its_place_when_the_window_changes() {
    for (from, to) in [
        ([1280.0, 800.0], SIDEWAYS),
        (UPRIGHT, [640.0, 700.0]),
        (SIDEWAYS, UPRIGHT),
    ] {
        for tool in ["Section", "Measure"] {
            let mut rig = Rig::phone(from);
            rig.key(Key::O);
            rig.click(tool);
            rig.settle();
            rig.h.set_size(to.into());
            // As many frames as are asked for, and no more.
            let _ = rig.h.try_run();
            let place = |rig: &Rig| {
                let look = &rig.view.get().look;
                (look.cube_down, look.no_cube)
            };
            let now = place(&rig);
            rig.settle();
            assert_eq!(now, place(&rig), "{from:?} {to:?} {tool}");
        }
    }
}

/// What a pinned panel took of the model is given back when the phone is turned.
#[test]
fn a_turned_phone_keeps_its_tools() {
    let mut rig = Rig::phone(SIDEWAYS);
    rig.key(Key::O);
    rig.click("Show the parts");
    rig.click("Keep the parts here");
    for size in [[390.0, 844.0], SIDEWAYS, [590.0, 800.0], [360.0, 640.0]] {
        rig.h.set_size(size.into());
        rig.settle();
        let view = rig.app().view_rect;
        let left = rig.view.get().look.covered.left;
        assert_eq!(left > 0.0, size[0] > 600.0, "{size:?}");
        for tool in ["Fit", "Message", "Leave model only"] {
            assert!(view.contains_rect(rig.rect(tool)), "{size:?}: {tool}");
        }
    }
}

/// The cards over the model have fields as well: those need the model, and the card itself.
#[test]
fn the_number_of_a_cut_can_be_written_while_a_panel_is_open() {
    for panel in ["Show the parts", "Show the details"] {
        for size in [[360.0, 640.0], UPRIGHT] {
            let mut rig = Rig::phone(size);
            rig.click(panel);
            rig.click("Section");
            rig.field("Section position").focus();
            rig.settle();
            rig.h.set_size(egui::vec2(size[0], size[1] - 300.0));
            (0..4).for_each(|_| rig.settle());
            assert!(rig.h.ctx.text_edit_focused(), "{panel} {size:?}");
            let window = rig.h.ctx.content_rect();
            assert!(window.contains_rect(rig.field("Section position").rect()));
        }
    }
}

/// The model is not drawn while a panel has all the room, not even once in no room at all: the
/// camera would be set for that.
#[test]
fn the_model_comes_back_as_it_was() {
    let mut rig = Rig::phone([390.0, 740.0]);
    rig.click("Show the parts");
    rig.click("Parameters (1 set)");
    rig.view.get().lowest = None;
    for name in ["width", "bore_d"] {
        rig.field(name).focus();
        rig.settle();
        rig.h.set_size(egui::vec2(390.0, 410.0));
        (0..3).for_each(|_| rig.settle());
        assert!(rig.app().filling);
        rig.key(Key::Enter);
        rig.h.set_size(egui::vec2(390.0, 740.0));
        (0..3).for_each(|_| rig.settle());
        assert!(!rig.app().filling);
    }
    let lowest = rig.view.get().lowest.unwrap();
    assert!(lowest > 100.0, "drawn {lowest} high");
}

/// Who looks at the next field while the cursor is in this one is not done yet.
#[test]
fn a_list_that_is_scrolled_keeps_its_room() {
    let mut rig = Rig::phone([390.0, 410.0]);
    rig.click("Show the parts");
    rig.click("Parameters (1 set)");
    rig.field("width").focus();
    (0..3).for_each(|_| rig.settle());
    assert!(rig.app().filling);
    rig.h.hover_at(pos2(195.0, 260.0));
    for _ in 0..8 {
        rig.h.event(Event::MouseWheel {
            unit: egui::MouseWheelUnit::Point,
            delta: egui::vec2(0.0, -40.0),
            phase: TouchPhase::Move,
            source: egui::MouseWheelSource::Unknown,
            modifiers: Default::default(),
        });
        rig.settle();
        assert!(rig.app().filling && rig.h.ctx.text_edit_focused());
    }
    assert!(
        rig.field("width").rect().max.y < 180.0,
        "it was scrolled away"
    );
}

#[test]
fn the_cursor_of_a_long_message_is_in_sight() {
    let cursor = |rig: &Rig| {
        let ime = rig.h.output().platform_output.ime;
        ime.expect("one writes").cursor_rect
    };
    for (size, then, lines) in [
        ([390.0, 740.0], [390.0, 410.0], 9),
        ([1280.0, 800.0], [1280.0, 800.0], 16),
        ([1280.0, 800.0], [1280.0, 800.0], 40),
    ] {
        let mut rig = Rig::phone(size);
        rig.type_message("one");
        // Pasted in one go; the cursor is at the end.
        let text = "\nand another line".repeat(lines);
        rig.h.event(Event::Paste(text));
        (0..2).for_each(|_| rig.settle());
        rig.h.set_size(then.into());
        (0..4).for_each(|_| rig.settle());
        let (at, window) = (cursor(&rig), rig.h.ctx.content_rect());
        assert!(
            at.max.y <= window.max.y,
            "{size:?} {lines}: {at} in {window}"
        );
        assert!(
            at.min.y >= rig.app().view_rect.max.y,
            "{size:?} {lines}: {at}"
        );
    }
}

#[test]
fn a_panel_does_not_vanish_from_under_the_hand_that_pulls_it() {
    let mut rig = Rig::phone([820.0, 700.0]);
    rig.key(Key::O);
    rig.key(Key::P);
    rig.click("Keep the parts here");
    rig.key(Key::D);
    rig.click("Keep the details here");
    let parts = |rig: &Rig| rig.says("2101_kopf, part");
    assert!(parts(&rig) && rig.says("Nothing selected"));
    let from = pos2(rig.app().room.min.x + 2.0, 400.0);
    rig.h.hover_at(from);
    rig.h.step();
    rig.h.drag_at(from);
    rig.h.step();
    for k in 1..=12 {
        rig.h.hover_at(from + egui::vec2(10.0 * k as f32, 0.0));
        rig.h.step();
        assert!(parts(&rig), "gone after {k} steps");
    }
    rig.h.drop_at(from + egui::vec2(120.0, 0.0));
    rig.settle();
    // There is no room for both any more: the other one makes way.
    assert!(parts(&rig) && !rig.says("Nothing selected"));
}

/// The keyboard comes and goes with every message. The model must not come nearer each time.
#[test]
fn writing_leaves_the_camera_where_it_is() {
    for panel in [None, Some("Show the parts")] {
        for nearer in [0.3, 0.5, 0.8] {
            let mut rig = with_the_real_view([390.0, 740.0]);
            if let Some(panel) = panel {
                rig.click(panel);
            }
            let camera = |rig: &Rig| rig.app().view.camera().unwrap();
            let mut near = camera(&rig);
            near.height *= nearer;
            rig.app_mut().view.set_camera(near);
            (0..4).for_each(|_| rig.settle());
            let before = camera(&rig);
            for _ in 0..5 {
                rig.type_message("thicker");
                rig.h.set_size(egui::vec2(390.0, 410.0));
                (0..2).for_each(|_| rig.settle());
                rig.click("Send");
                rig.h.set_size(egui::vec2(390.0, 740.0));
                (0..2).for_each(|_| rig.settle());
            }
            let after = camera(&rig);
            let (h, now) = (before.height, after.height);
            assert!(
                (now / h - 1.0).abs() < 0.02,
                "{panel:?} {nearer}: {h} {now}"
            );
            for k in 0..3 {
                let moved = (after.target[k] - before.target[k]).abs();
                assert!(moved < 0.02 * h, "{panel:?} {nearer}: {before:?} {after:?}");
            }
        }
    }
}
