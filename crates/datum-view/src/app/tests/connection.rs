//! Connecting, losing the connection and picking up where things were.

use std::net::TcpListener;
use std::sync::mpsc::channel;
use std::time::{Duration, Instant};

use super::*;
use crate::app::link::{dial, LinkEvent, LinkState};
use crate::app::messages::Attached;

fn wait(rig: &mut Rig, seconds: f64) {
    // One step is a quarter of a second.
    for _ in 0..(seconds * 4.0) as usize {
        rig.h.step();
    }
}

#[test]
fn a_server_that_is_not_there_is_tried_again_ever_more_slowly() {
    let mut server = FakeServer::with(demo::scene(12));
    server.down = true;
    let mut rig = Rig::new(server);
    rig.must_say("datum does not answer");
    rig.must_say("connection refused");
    wait(&mut rig, 60.0);
    let tries = rig.server.get().dials;
    assert!((8..=14).contains(&tries), "{tries} tries in a minute");

    rig.server.get().down = false;
    rig.click("Try now");
    rig.must_say("Build 12");
    assert!(!rig.says("datum does not answer"));
}

#[test]
fn a_hidden_tab_connects_again_and_counts_the_seconds() {
    let mut rig = Rig::ready();
    rig.server.get().hang_up();
    rig.hide(3);
    assert_eq!(rig.server.get().dials, 2);

    rig.server.get().status(BuildStatus {
        generation: 13,
        state: BuildState::Running {
            trigger: Trigger::Agent,
        },
        shown: Some(12),
        finished: Some(12),
        tried: vec![],
    });
    rig.hide(30);
    rig.settle();
    rig.must_say("Building… 30 s");
}

#[test]
fn a_dropped_connection_costs_nothing_when_nothing_changed() {
    let mut rig = Rig::ready();
    rig.hit("bore_hole", 2, "");
    rig.type_message("wider");
    rig.server.get().down = true;
    rig.server.get().hang_up();
    rig.settle();
    rig.must_say("Connection lost");
    // Nothing can be sent into the void, and nothing typed is lost.
    let send = rig.h.get_by_label("Send");
    assert!(send.accesskit_node().is_disabled());

    rig.server.get().down = false;
    wait(&mut rig, 3.0);
    assert!(!rig.says("Connection lost"));
    assert_eq!(rig.selected(), ["bore_hole"]);
    rig.click("Send");
    assert_eq!(rig.server.get().sent()[0].text, "wider");
}

#[test]
fn a_restarted_server_is_believed_in_everything() {
    let mut server = FakeServer::with(demo::scene(12));
    server.messages = messaging::conversation();
    server.params = Some(parameters::params());
    let mut rig = Rig::new(server);
    rig.must_say("Make the plate 2 mm thicker");
    rig.server.get().restart(FakeServer::idle());
    wait(&mut rig, 3.0);
    rig.must_say("No design yet");
    assert!(!rig.says("Make the plate 2 mm thicker"));
    assert!(!rig.says("Parameters"));
    assert!(rig.app().scene.is_none());
}

/// The agent was started anew at the same port, and its server has built as often as the one
/// before: build 12 there is another build 12.
#[test]
fn the_builds_of_another_server_are_not_mixed_up_with_those_before() {
    let mut rig = Rig::ready();
    rig.server.get().mute = true;
    rig.hit("plate", 0, "");
    rig.type_message("thinner");
    rig.click("Send");
    rig.hit("bore_hole", 2, "");
    rig.type_message("wider");
    let before = rig.app().selection.picks[0].context.clone();
    let mut other = FakeServer::with(demo::scene(12));
    other.session = 2;
    rig.server.get().restart(other);
    wait(&mut rig, 3.0);
    rig.must_say("earlier session");
    rig.hit("2102_leg", 0, "shift");
    rig.click("Send");

    let server = rig.server.get();
    let sent = server.sent();
    assert_eq!(
        (sent[0].text.as_str(), sent[1].text.as_str()),
        ("thinner", "wider")
    );
    for pick in [&sent[0].picks[0], &sent[1].picks[0]] {
        assert_eq!((pick.generation, &pick.view), (0, &None));
    }
    assert_eq!(sent[0].view.generation, 0);
    // What the user saw is told all the same.
    assert_eq!(
        (&sent[1].picks[0].path, &sent[1].picks[0].face),
        (&before.path, &before.face)
    );
    assert_eq!(sent[1].picks[1].generation, 12);
}

/// The new server has built too, but its model is still on the way: what is on screen is of no
/// build it knows, though it may have one of that number.
#[test]
fn what_is_done_before_the_model_of_another_server_arrives_names_none_of_its_builds() {
    let mut rig = Rig::ready();
    rig.server.get().mute = true;
    let restart = |rig: &mut Rig| {
        let mut other = FakeServer::state(BuildState::Idle, None);
        other.build = fakes::done(12);
        other.session = rig.server.get().session + 1;
        rig.server.get().restart(other);
        wait(rig, 3.0);
    };
    // A measurement the kernel was asked for and did not answer.
    rig.key(egui::Key::M);
    rig.app_mut().measure.things = true;
    rig.hit("plate", 0, "");
    rig.key(egui::Key::M);
    assert_eq!(rig.server.get().last_query().unwrap().1, 12);
    restart(&mut rig);
    rig.must_say("receiving the model");
    rig.hit("bore_hole", 2, "");
    let measured = {
        let app = rig.app();
        let context = app.measure.context(&rig.scene(), 0).unwrap();
        vec![Attached::alone(context)]
    };
    rig.app_mut().draft.measured = measured;
    rig.type_message("wider");
    rig.click("Send");
    rig.type_message("thinner");
    let of_none = |m: &ViewerMessage| {
        let picks = m
            .picks
            .iter()
            .all(|p| p.generation == 0 && p.view.is_none());
        picks && m.measurements.iter().all(|d| d.generation == 0) && !m.picks.is_empty()
    };
    {
        let server = rig.server.get();
        assert_eq!(server.last_query(), None);
        let told = |m: &ClientMsg| matches!(m, ClientMsg::RefersTo { .. });
        assert!(!server.heard.iter().any(told), "{:?}", server.heard);
        let sent = server.sent()[0];
        assert!(of_none(sent), "{sent:?}");
        assert_eq!((sent.measurements.len(), sent.view.generation), (1, 0));
    }

    // Its model is another one: the draft goes on about what was seen.
    let mut scene = demo::scene(12);
    scene.nodes[0].name = "other".into();
    rig.server.get().rebuilt(scene);
    rig.settle();
    rig.click("Send");
    assert!(of_none(rig.server.get().sent()[1]));

    // The same one: then the numbers are right, and what was asked of the last server is asked
    // again.
    rig.app_mut().measure.on = true;
    rig.hit("plate", 0, "");
    rig.app_mut().measure.leave();
    let same = (*rig.scene()).clone();
    restart(&mut rig);
    assert_eq!(rig.server.get().last_query(), None);
    rig.server.get().rebuilt(same);
    rig.settle();
    assert_eq!(rig.server.get().last_query().unwrap().1, 12);
    rig.hit("bore_hole", 2, "");
    rig.type_message("wider");
    rig.click("Send");
    let server = rig.server.get();
    assert_eq!(server.sent()[0].picks[0].generation, 12);
    assert_eq!(server.sent()[0].view.generation, 12);
}

#[test]
fn a_message_lost_on_the_way_is_sent_again_under_the_same_id() {
    let mut rig = Rig::ready();
    rig.server.get().mute = true;
    rig.type_message("wider");
    rig.click("Send");
    rig.must_say("sending");
    rig.server.get().hang_up();
    rig.server.get().mute = false;
    wait(&mut rig, 3.0);
    let server = rig.server.get();
    let ids: Vec<_> = server.sent().iter().map(|m| m.client_id.clone()).collect();
    assert_eq!(ids.len(), 2);
    assert_eq!(ids[0], ids[1]);
    assert_eq!(server.messages.len(), 1);
    drop(server);
    assert!(!rig.says("sending"));
    rig.must_say("on its way");
}

#[test]
fn a_frame_nobody_understands_is_reported() {
    let mut rig = Rig::ready();
    rig.server.get().garbage("{\"type\":\"surprise\"}");
    rig.settle();
    rig.must_say("The server sent something this page could not read");
    // A failure stays until it was seen.
    wait(&mut rig, 30.0);
    rig.must_say("The server sent something this page could not read");
}

#[test]
fn a_refusal_is_shown_with_its_reason() {
    let mut rig = Rig::ready();
    rig.server.get().say(ServerMsg::Failed {
        what: "save".into(),
        why: "kopf_configured.datum is read-only".into(),
    });
    rig.settle();
    rig.must_say("The parameters were not saved: kopf_configured.datum is read-only");
}

#[test]
fn another_design_in_the_same_session_keeps_the_conversation() {
    let mut server = FakeServer::with(demo::scene(12));
    server.messages = messaging::conversation();
    let mut rig = Rig::new(server);
    rig.hit("plate", 0, "");
    rig.key(egui::Key::S);
    rig.key(egui::Key::M);
    rig.server.get().open("gear.datum");
    rig.settle();
    rig.must_say("gear.datum");
    rig.must_say("No design yet");
    rig.must_say("Make the plate 2 mm thicker");
    rig.must_say("Agent is waiting for messages");
    assert!(rig.selected().is_empty());

    let mut gear = demo::crowd(3, 2);
    gear.title = "gear.datum".into();
    rig.server.get().rebuilt(gear);
    rig.settle();
    rig.must_say("part_2, part");
    assert!(rig.view.get().look.section.is_none() && !rig.app().measure.on);
    // The old viewpoint says nothing about another design.
    let views = rig.view.get().views.clone();
    assert_eq!(views, [(NamedView::Iso, vec![])]);
}

// Value: protects=the first model of another design, also in a tab that looks at its frames only now
// and then (in the background, on a slow line); fails_when=forgetting the old scene is done after
// the first frames of the new one were taken, so that the rest is waited for until the next build.
#[test]
fn a_scene_that_has_begun_to_arrive_is_not_forgotten_with_the_old_one() {
    let mut rig = Rig::ready();
    let mut gear = demo::crowd(3, 2);
    gear.title = "gear.datum".into();
    let frames = fakes::scene_frames(&gear);
    let (begun, rest) = frames.split_at(2);
    {
        let mut server = rig.server.get();
        server.open("gear.datum");
        server.status(fakes::done(gear.generation));
        begun.iter().for_each(|f| server.frame(f.clone()));
    }
    rig.settle();
    rig.must_say("receiving the model");
    rest.iter().for_each(|f| rig.server.get().frame(f.clone()));
    rig.settle();
    assert_eq!(rig.scene().title, "gear.datum");
    assert!(!rig.says("receiving the model"));

    // What was half here of the old design stays away.
    let old = fakes::scene_frames(&demo::scene(12));
    let mut server = rig.server.get();
    old[..2].iter().for_each(|f| server.frame(f.clone()));
    server.open("empty.datum");
    old[2..].iter().for_each(|f| server.frame(f.clone()));
    drop(server);
    rig.settle();
    assert!(rig.app().scene.is_none());
}

// Value: protects=a tab from a frame that broke on the way: it gets the scene without the user, and
// a server that sends nothing better is asked once for each build; fails_when=the broken chunk is
// kept, the server goes on believing it is here, or the two go on asking and sending for ever.
#[test]
fn what_arrives_broken_is_asked_for_once_more_and_only_once() {
    let mut rig = Rig::ready();
    let broken = "The server sent something this page could not read";
    rig.server.get().cut = 1;
    rig.server.get().rebuilt(demo::scene(13));
    rig.settle();
    assert_eq!(rig.scene().generation, 13);
    assert_eq!(rig.server.get().unusable(), [(1, true)]);
    assert!(!rig.says(broken));

    // The next one comes no better the second time: its table and its body are asked for once each.
    let mut other = demo::scene(14);
    other.nodes[0].name = "other".into();
    other.mesh.positions[0][0] += 1.0;
    rig.server.get().cut = usize::MAX;
    rig.server.get().rebuilt(other);
    rig.settle();
    rig.settle();
    assert_eq!(rig.scene().generation, 13, "the last one that came");
    let told = rig.server.get().unusable().split_off(1);
    let asked = told.iter().filter(|(_, again)| *again).count();
    assert_eq!((asked, told[0], told[1]), (2, (1, true), (2, true)));
    // So the server knows that nothing of it is here.
    assert_eq!(told.last(), Some(&(2, false)));
    rig.must_say(broken);

    rig.server.get().cut = 0;
    rig.server.get().rebuilt(demo::scene(15));
    rig.settle();
    assert_eq!(rig.scene().generation, 15);
    assert!(!rig.says(broken), "nothing is missing any more");
    // A new connection tells everything anew, also when that is no scene.
    rig.server.get().garbage("{");
    rig.settle();
    rig.must_say(broken);
    rig.server.get().scene = None;
    rig.server.get().build = FakeServer::idle().build;
    rig.server.get().hang_up();
    rig.settle();
    wait(&mut rig, 3.0);
    assert!(rig.app().link.online() && !rig.says(broken));
}

/// The server does not take the message with this text.
fn refuse(rig: &mut Rig, text: &str) {
    let mut server = rig.server.get();
    let sent = server.sent();
    let client_id = sent.iter().find(|m| m.text == text).unwrap();
    let client_id = client_id.client_id.clone();
    server.say(ServerMsg::Refused {
        client_id,
        why: "the text is too long".into(),
    });
    drop(server);
    rig.settle();
}

fn written(rig: &Rig) -> Option<String> {
    rig.h.get_by_label("Message to the agent").value()
}

#[test]
fn the_message_that_was_refused_comes_back_and_no_other() {
    let mut rig = Rig::ready();
    rig.server.get().mute = true;
    for text in ["first", "second"] {
        rig.type_message(text);
        rig.click("Send");
    }
    refuse(&mut rig, "second");
    assert_eq!(written(&rig).as_deref(), Some("second"));
    let waiting: Vec<_> = rig.app().outbox.iter().map(|m| &m.text).collect();
    assert_eq!(waiting, ["first"]);
}

#[test]
fn a_refused_message_waits_while_the_next_one_is_written() {
    for over_the_model in [false, true] {
        let mut rig = Rig::ready();
        if over_the_model {
            rig.key(egui::Key::O);
            rig.h.event(egui::Event::Text("/".into()));
            rig.settle();
        }
        rig.server.get().mute = true;
        rig.hit("bore_hole", 2, "");
        rig.type_message("wider");
        rig.key(egui::Key::Enter);
        if over_the_model {
            rig.h.event(egui::Event::Text("/".into()));
            rig.settle();
        }
        rig.type_message("next");
        refuse(&mut rig, "wider");
        assert_eq!(written(&rig).as_deref(), Some("next"));
        rig.must_say("not taken: the text is too long");
        let off = rig.h.get_by_label("Write it again");
        assert!(off.accesskit_node().is_disabled());

        // Its builds are still needed.
        rig.server.get().rebuilt(demo::scene(13));
        rig.settle();
        assert!(rig.app().referred.contains(&12));

        rig.key(egui::Key::Enter);
        if over_the_model {
            rig.h.event(egui::Event::Text("/".into()));
            rig.settle();
            if !rig.says("Write it again") {
                rig.click("Show the conversation");
            }
        }
        rig.click("Write it again");
        assert_eq!(written(&rig).as_deref(), Some("wider"));
        assert!(rig.h.query_by_label("Write it again").is_none());
        rig.click("Send");
        let server = rig.server.get();
        let texts: Vec<_> = server.sent().iter().map(|m| m.text.clone()).collect();
        assert_eq!(texts, ["wider", "next", "wider"]);
        assert_eq!(server.sent()[2].picks, server.sent()[0].picks);
    }
}

#[test]
fn a_refused_message_comes_back_to_be_corrected() {
    let mut rig = Rig::ready();
    rig.server.get().mute = true;
    rig.hit("bore_hole", 2, "");
    rig.type_message("wider");
    rig.click("Send");
    refuse(&mut rig, "wider");
    rig.must_say("The message was not taken: the text is too long");
    let text = rig.h.get_by_label("Message to the agent");
    assert_eq!(text.value().as_deref(), Some("wider"));
    assert!(!rig.says("sending"));
    rig.server.get().mute = false;
    rig.click("Send");
    let server = rig.server.get();
    assert_eq!(server.sent()[1].picks, server.sent()[0].picks);
    assert_ne!(server.sent()[1].client_id, server.sent()[0].client_id);
}

/// The link alone, over a real socket: hello, a scene, a cut line, and the way back.
#[test]
fn a_real_socket_carries_the_handshake_the_scene_and_a_reconnect() {
    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let url = format!("ws://{}/ws", listener.local_addr().unwrap());
    let (heard, hears) = channel();
    let server = std::thread::spawn(move || {
        for generation in [1, 2] {
            let mut ws = tungstenite::accept(listener.accept().unwrap().0).unwrap();
            heard.send(ws.read().unwrap().into_text().unwrap()).unwrap();
            let hello = ServerMsg::Hello {
                proto: PROTO_VERSION,
                datum: "test".into(),
                title: "kopf".into(),
                session: generation,
            };
            let text = serde_json::to_string(&hello).unwrap();
            ws.send(tungstenite::Message::Text(text)).unwrap();
            let scene = encode_scene(&demo::scene(generation)).unwrap();
            for frame in frames(&scene).unwrap() {
                let frame = tungstenite::Message::Binary(frame.to_vec());
                ws.send(frame).unwrap();
            }
            heard.send(ws.read().unwrap().into_text().unwrap()).unwrap();
            // Dropped without a goodbye, as when a process dies.
        }
    });

    let mut link = Link::new(url, dial());
    let ctx = egui::Context::default();
    let start = Instant::now();
    let mut events = Vec::new();
    let mut until = |link: &mut Link, done: &dyn Fn(&LinkEvent) -> bool| {
        while !events.iter().any(done) {
            assert!(start.elapsed() < Duration::from_secs(20), "{events:?}");
            events.extend(link.poll(&ctx, start.elapsed().as_secs_f64()));
            std::thread::sleep(Duration::from_millis(2));
        }
        events.clear();
    };
    // It comes in one piece, which the original does not say.
    let is_it = |s: &Scene, generation| {
        let bodies = s.bodies.clone();
        let original = demo::scene(generation);
        *s == Scene { bodies, ..original }
    };
    for generation in [1, 2] {
        until(
            &mut link,
            &|e| matches!(e, LinkEvent::Scene(s) if is_it(s, generation)),
        );
        assert_eq!(link.state, LinkState::Online);
        assert!(link.send(&ClientMsg::Reload));
        until(&mut link, &|e| matches!(e, LinkEvent::Lost));
        assert!(!link.send(&ClientMsg::Reload));
    }
    server.join().unwrap();
    let parsed: Vec<ClientMsg> = hears
        .iter()
        .map(|t| serde_json::from_str(&t).unwrap())
        .collect();
    // The second time it says what it has: the table and the one body.
    let hello = |n: usize, m: &ClientMsg| match m {
        ClientMsg::Hello { proto, holds } => (*proto, holds.len()) == (PROTO_VERSION, n),
        _ => false,
    };
    assert_eq!(parsed.len(), 4);
    assert!(hello(0, &parsed[0]) && hello(2, &parsed[2]), "{parsed:?}");
    assert_eq!([&parsed[1], &parsed[3]], [&ClientMsg::Reload; 2]);
}
