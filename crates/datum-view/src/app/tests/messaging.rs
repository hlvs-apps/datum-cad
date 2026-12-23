//! Writing to the agent: what goes along, what is shown, and that nothing is said twice.

use super::*;

pub fn conversation() -> Vec<MessageRecord> {
    let scene = demo::scene(11);
    let pick = |name: &str| {
        let node = demo::node(&scene, name, 0);
        crate::app::selection::Pick::node(&scene, node, None, None)
            .unwrap()
            .context
    };
    let record = |id: u64, text: &str, picks, state, replies: &[&str]| MessageRecord {
        id,
        message: ViewerMessage {
            client_id: format!("old-{id}"),
            text: text.into(),
            picks,
            measurements: vec![],
            parameters: vec![],
            view: ViewState::default(),
        },
        state,
        replies: replies.iter().map(|s| (*s).to_owned()).collect(),
        sent_at_generation: None,
    };
    vec![
        record(
            1,
            "Make the plate 2 mm thicker",
            vec![pick("plate")],
            MessageState::Answered,
            &["Done: 12 mm → 14 mm in kopf.datum:28. Rebuilt as build 12."],
        ),
        record(
            2,
            "Is the screw long enough?",
            vec![pick("M6x20_ISO4762")],
            MessageState::Queued,
            &[],
        ),
    ]
}

#[test]
fn a_message_carries_both_picks_and_the_view() {
    let mut rig = Rig::ready();
    rig.hit("bore_hole", 2, "");
    // All three bores are called so and come from the same line.
    rig.h.get_by_label("i = 2");
    rig.hit("2102_leg", 1, "shift");
    rig.type_message("Move this so it aligns with that");
    rig.h.get_by_label("Hide M6x20_ISO4762").click_accesskit();
    rig.settle();
    rig.click("Send");
    let server = rig.server.get();
    let sent = server.sent();
    assert_eq!(sent.len(), 1);
    assert_eq!(sent[0].text, "Move this so it aligns with that");
    let names: Vec<_> = sent[0]
        .picks
        .iter()
        .map(|p| p.path.last().unwrap().name.as_str())
        .collect();
    assert_eq!(names, ["bore_hole", "2102_leg"]);
    assert_eq!(sent[0].picks[0].path[3].chain.len(), 2);
    assert_eq!(sent[0].view.hidden, ["M6x20_ISO4762"]);
    assert!(sent[0].view.camera.is_some());
}

/// The agent can ask for a picture of what was on screen at a click, so each pick takes the
/// whole view of its moment along, and keeps it.
#[test]
fn every_pick_keeps_the_view_it_was_made_in() {
    let mut rig = Rig::ready();
    let turn = |rig: &Rig, x: f64, perspective: bool| {
        let mut seen = rig.view.get();
        let c = seen.camera.as_mut().unwrap();
        c.eye[0] = x;
        c.perspective = perspective;
        *c
    };
    let size = |rig: &Rig| {
        let s = rig.app().view_rect.size();
        [f64::from(s.x), f64::from(s.y)]
    };
    let first = (turn(&rig, 100.0, false), size(&rig));
    rig.hit("bore_hole", 2, "");
    // The user turns on, hides a part, cuts, and clicks the second thing.
    let screw = rig.node("M6x20_ISO4762", 0);
    rig.h.get_by_label("Hide M6x20_ISO4762").click_accesskit();
    rig.key(egui::Key::S);
    let second = (turn(&rig, -300.0, true), size(&rig));
    rig.hit("2102_leg", 1, "shift alt");
    let cut = rig.app().section.plane();
    assert!(cut.is_some());
    // What happens afterwards is in neither: not a step up, not another camera.
    rig.key(egui::Key::S);
    let last = turn(&rig, 7.0, false);
    rig.key(egui::Key::Escape);
    rig.type_message("Move this so it aligns with that");
    rig.click("Send");

    let server = rig.server.get();
    let sent = server.sent()[0];
    let views: Vec<_> = sent.picks.iter().map(|p| p.view.clone().unwrap()).collect();
    for (view, (camera, size)) in views.iter().zip([first, second]) {
        assert_eq!(
            (view.generation, view.camera, view.size),
            (12, Some(camera), size)
        );
    }
    assert!(views[0].hidden_nodes.is_empty());
    assert_eq!((views[0].section, views[1].section), (None, cut));
    assert_eq!(views[1].hidden_nodes, [screw]);
    assert_eq!(views[1].hidden, ["M6x20_ISO4762"]);
    assert_eq!(sent.view.camera, Some(last));
    assert_eq!((sent.view.generation, sent.view.section), (12, None));
    let (bore, leg) = (&sent.picks[0], &sent.picks[1]);
    assert_eq!(
        (bore.scope, leg.scope),
        (PickScope::Feature, PickScope::Part)
    );
    let scene = demo::scene(12);
    for (pick, name, nth) in [(bore, "bore_hole", 2), (leg, "2102_leg", 1)] {
        let node = demo::node(&scene, name, nth);
        assert_eq!(
            (pick.node, pick.face_index),
            (node, Some(demo::face_of(&scene, node)))
        );
    }
}

/// Chosen in the tree there is a view, but no click in it. Nothing chosen: the view at Send.
#[test]
fn a_pick_in_the_tree_takes_the_view_of_that_moment() {
    let mut rig = Rig::ready();
    rig.h.get_by_label("2101_kopf, part").click();
    rig.settle();
    let pick = rig.app().selection.picks[0].context.clone();
    assert_eq!((pick.point, pick.face_index), (None, None));
    assert_eq!(pick.node, rig.node("2101_kopf", 0));
    assert_eq!(pick.view.unwrap().camera, rig.view.get().camera);

    let mut empty = Rig::new(FakeServer::idle());
    empty.type_message("hello?");
    empty.click("Send");
    let server = empty.server.get();
    // It arrived, so it went over the wire as numbers.
    assert_eq!(server.sent()[0].view.generation, 0);
}

#[test]
fn a_draft_and_its_pick_survive_a_rebuild_unchanged() {
    let mut rig = Rig::ready();
    rig.hit("bore_hole", 2, "");
    rig.type_message("Move this 2 mm");
    let before = rig.app().selection.picks[0].context.clone();

    // In the next build the second bore sits where the third was.
    let mut next = demo::scene(13);
    next.nodes.swap(6, 7);
    rig.server.get().rebuilt(next);
    rig.settle();
    assert!(rig.selected().is_empty());
    rig.must_say("Your message still refers to what you picked before");
    rig.must_say("build 12");

    rig.click("Send");
    let server = rig.server.get();
    assert_eq!(server.sent()[0].text, "Move this 2 mm");
    assert_eq!(server.sent()[0].picks, [before]);
}

/// The server deletes what nobody needs, and only this page knows what is being written about.
#[test]
fn the_server_is_told_which_builds_a_draft_is_about() {
    let mut rig = Rig::ready();
    let told = |rig: &Rig| {
        let server = rig.server.get();
        let all = server.heard.iter().filter_map(|m| match m {
            ClientMsg::RefersTo { builds } => Some(builds.clone()),
            _ => None,
        });
        all.collect::<Vec<_>>()
    };
    let rebuild = |rig: &mut Rig, build| {
        rig.server.get().rebuilt(demo::scene(build));
        rig.settle();
    };
    assert_eq!(told(&rig), [[12]]);
    // Picked, but nothing written: the next build clears it.
    rig.hit("bore_hole", 2, "");
    rebuild(&mut rig, 13);
    rig.hit("bore_hole", 2, "");
    rig.type_message("Align this");
    rebuild(&mut rig, 14);
    rebuild(&mut rig, 15);
    rig.hit("2102_leg", 0, "shift");
    assert_eq!(told(&rig)[1..], [vec![13], vec![13, 14], vec![13, 15]]);

    // A new connection knows nothing, and a message on its way is still needed.
    rig.server.get().mute = true;
    rig.click("Send");
    rebuild(&mut rig, 16);
    rig.server.get().hang_up();
    for _ in 0..60 {
        rig.h.step();
    }
    rig.settle();
    assert_eq!(rig.server.get().dials, 2);
    assert_eq!(told(&rig)[4..], [vec![13, 15, 16], vec![13, 15, 16]]);
    // It arrived: now the server needs them itself.
    rig.server.get().mute = false;
    let sent = rig.server.get().sent()[0].clone();
    rig.server.get().say(ServerMsg::Message(MessageRecord {
        id: 1,
        message: sent,
        state: MessageState::Queued,
        replies: vec![],
        sent_at_generation: None,
    }));
    rig.settle();
    assert_eq!(told(&rig).last(), Some(&vec![16]));
}

#[test]
fn a_new_click_replaces_an_old_pick_and_shift_adds_to_it() {
    let mut rig = Rig::ready();
    let picks = |rig: &Rig| -> Vec<(u64, String)> {
        rig.app()
            .draft
            .picks(&rig.app().selection)
            .iter()
            .map(|p| (p.generation, p.path.last().unwrap().name.clone()))
            .collect()
    };
    rig.hit("bore_hole", 2, "");
    rig.type_message("Align this");
    rig.server.get().rebuilt(demo::scene(13));
    rig.settle();
    rig.hit("2102_leg", 0, "shift");
    assert_eq!(
        picks(&rig),
        [(12, "bore_hole".into()), (13, "2102_leg".into())]
    );
    // Clicking into the void only lets go of the live one.
    rig.view.click(None, "");
    rig.settle();
    assert_eq!(picks(&rig), [(12, "bore_hole".into())]);
    rig.hit("plate", 0, "");
    assert_eq!(picks(&rig), [(13, "plate".into())]);
    rig.click("Remove plate from the message");
    assert!(picks(&rig).is_empty() && rig.selected().is_empty());
}

#[test]
fn sending_twice_is_sending_once() {
    let mut rig = Rig::ready();
    rig.server.get().mute = true;
    rig.type_message("wider");
    let send = rig.h.get_by_label("Send");
    send.click();
    send.click();
    rig.settle();
    rig.key(egui::Key::Enter);
    assert_eq!(rig.server.get().sent().len(), 1);

    // Two messages are two, even with the same words.
    rig.type_message("wider");
    rig.key(egui::Key::Enter);
    let server = rig.server.get();
    let sent = server.sent();
    assert_eq!(sent.len(), 2);
    assert_ne!(sent[0].client_id, sent[1].client_id);
}

#[test]
fn enter_sends_and_shift_enter_starts_a_line() {
    let mut rig = Rig::ready();
    rig.type_message("one");
    rig.h
        .key_press_modifiers(egui::Modifiers::SHIFT, egui::Key::Enter);
    rig.settle();
    rig.h.get_by_label("Message to the agent").type_text("two");
    rig.settle();
    assert!(rig.server.get().sent().is_empty());
    rig.key(egui::Key::Enter);
    assert_eq!(rig.server.get().sent()[0].text, "one\ntwo");
    let text = rig.h.get_by_label("Message to the agent");
    assert_eq!(text.value().as_deref(), Some(""));
}

#[test]
fn empty_and_oversized_messages_stay_here() {
    let mut rig = Rig::ready();
    let off = |rig: &Rig| rig.h.get_by_label("Send").accesskit_node().is_disabled();
    assert!(off(&rig));
    rig.type_message("   ");
    assert!(off(&rig));
    rig.type_message(&"x".repeat(MAX_MESSAGE_TEXT));
    assert!(off(&rig));
    rig.must_say("3 characters too long");
    rig.key(egui::Key::Enter);
    assert!(rig.server.get().sent().is_empty());
}

#[test]
fn a_message_about_too_many_things_stays_here() {
    let mut rig = Rig::ready();
    rig.hit("bore_hole", 2, "");
    rig.type_message("all of these");
    let pick = rig.app().selection.picks[0].context.clone();
    rig.h.state_mut().draft.kept = vec![pick; MAX_PICKS];
    rig.settle();
    rig.key(egui::Key::Enter);
    assert!(rig.server.get().sent().is_empty());
    rig.h.state_mut().draft.kept.pop();
    rig.key(egui::Key::Enter);
    assert_eq!(rig.server.get().sent()[0].picks.len(), MAX_PICKS);
}

/// The server reads no frame above its limit, and could not say which message that was.
#[test]
fn a_message_too_large_to_be_sent_stays_here_and_says_why() {
    let mut rig = Rig::ready();
    rig.hit("bore_hole", 2, "");
    rig.type_message("all of these");
    let mut pick = rig.app().selection.picks[0].context.clone();
    pick.view.as_mut().unwrap().hidden = vec!["a part that is hidden".into(); 2000];
    rig.h.state_mut().draft.kept = vec![pick; MAX_PICKS - 1];
    rig.settle();
    rig.key(egui::Key::Enter);
    assert!(rig.server.get().sent().is_empty());
    rig.must_say("The message is too large");
    rig.must_say("at most 4 194 304 can be sent");
    let text = rig.h.get_by_label("Message to the agent");
    assert_eq!(text.value().as_deref(), Some("all of these"));

    rig.h.state_mut().draft.kept.truncate(50);
    rig.key(egui::Key::Enter);
    assert_eq!(rig.server.get().sent()[0].picks.len(), 51);
    assert!(!rig.says("The message is too large"));
}

/// The graphics device is lost, and the page has to start anew.
#[test]
fn what_was_not_sent_outlives_the_page() {
    let mut rig = Rig::ready();
    assert_eq!(rig.app_mut().unsent(), None);
    // Selected, but for no message.
    rig.hit("plate", 0, "");
    assert_eq!(rig.app_mut().unsent(), None);

    rig.server.get().mute = true;
    for text in ["arrived", "on its way", "refused"] {
        rig.type_message(text);
        rig.click("Send");
    }
    let on_the_way = rig.server.get().sent()[..2]
        .iter()
        .map(|m| (*m).clone())
        .collect::<Vec<_>>();
    rig.app_mut().measure.enter();
    rig.app_mut().measure.things = true;
    rig.hit("2102_leg", 0, "");
    rig.click("Add to message");
    let client_id = rig.server.get().sent()[2].client_id.clone();
    rig.server.get().say(ServerMsg::Refused {
        client_id,
        why: "no reason".into(),
    });
    rig.app_mut().measure.leave();
    rig.hit("bore_hole", 2, "");
    rig.type_message("wider");
    let draft = |rig: &Rig| {
        let app = rig.app();
        let measured = app.draft.measured.iter().map(|a| a.context.clone());
        let picks = app.draft.picks(&app.selection);
        (app.draft.text.clone(), picks, measured.collect::<Vec<_>>())
    };
    let before = draft(&rig);
    assert_eq!((before.1.len(), before.2.len()), (1, 1));
    let unsent = rig.app_mut().unsent().unwrap();

    for session in [1, 2] {
        let mut server = FakeServer::with(demo::scene(12));
        server.session = session;
        server.mute = true;
        if session == 1 {
            server.messages = vec![MessageRecord {
                id: 1,
                message: on_the_way[0].clone(),
                state: MessageState::Queued,
                replies: vec![],
                sent_at_generation: None,
            }];
        }
        let mut rig = Rig::started(server, [1280.0, 800.0], egui::Theme::Dark, Some(&unsent));
        rig.must_say("What you were writing is still here");
        rig.must_say("not taken: no reason");
        // Sent again under the same ids, and the one that is there is not "sending".
        let again: Vec<_> = {
            let server = rig.server.get();
            server.sent().iter().map(|m| m.client_id.clone()).collect()
        };
        assert_eq!(again, [0, 1].map(|i| on_the_way[i].client_id.clone()));
        let waiting: Vec<_> = rig.app().outbox.iter().map(|m| m.text.clone()).collect();
        let after = draft(&rig);
        assert_eq!(after.0, "wider");
        if session == 1 {
            assert_eq!(waiting, ["on its way"]);
            assert_eq!(after, before);
        } else {
            // Another server: of what was clicked there only what the user saw is true.
            assert_eq!(waiting, ["arrived", "on its way"]);
            assert_eq!((after.1[0].generation, after.2[0].generation), (0, 0));
            assert_eq!(after.1[0].path, before.1[0].path);
        }
        rig.click("Send");
        let server = rig.server.get();
        assert_eq!(server.sent().last().unwrap().text, "wider");
    }
    // From another version of datum.
    let mut server = FakeServer::with(demo::scene(12));
    server.mute = true;
    let rig = Rig::started(server, [1280.0, 800.0], egui::Theme::Dark, Some("{}"));
    assert!(!rig.says("still here"));
}

#[test]
fn the_conversation_takes_the_room_it_needs_and_more_on_demand() {
    let mut rig = Rig::ready();
    // Where the 3D view ends, the conversation begins.
    let top = |rig: &Rig| rig.app().view_rect.max.y;
    let mut last = top(&rig);
    for k in 1..=4 {
        rig.type_message(&format!("message {k}"));
        rig.key(egui::Key::Enter);
        assert!(top(&rig) < last, "no room for message {k}");
        last = top(&rig);
    }
    for k in 5..=12 {
        rig.type_message(&format!("message {k}"));
        rig.key(egui::Key::Enter);
    }
    let most = top(&rig);
    assert!(most > 0.6 * 800.0, "the model has too little room: {most}");
    rig.click("Show more of the conversation");
    assert!(top(&rig) < most - 100.0);
    rig.click("Show less of the conversation");
    assert_eq!(top(&rig), most);
}

#[test]
fn every_state_of_a_message_is_said_in_words() {
    let mut server = FakeServer::with(demo::scene(12));
    server.messages = conversation();
    server.agent = AgentLink::NotListening;
    let mut rig = Rig::new(server);
    rig.must_say("queued, the agent is not listening");
    rig.must_say("answered");
    rig.must_say("Done: 12 mm → 14 mm");

    rig.server.get().say(ServerMsg::Agent {
        link: AgentLink::Push,
    });
    let mut m = conversation().remove(1);
    rig.settle();
    rig.must_say("on its way");
    m.state = MessageState::Delivered;
    m.sent_at_generation = Some(13);
    rig.server.get().say(ServerMsg::Message(m.clone()));
    rig.settle();
    rig.must_say("the agent has it");
    rig.must_say("Picked in build 11; the model was already at build 13");
    m.state = MessageState::Answered;
    m.replies.push("Yes, 20 mm reach 8 mm into the nut.".into());
    rig.server.get().say(ServerMsg::Message(m));
    rig.settle();
    rig.must_say("Yes, 20 mm reach 8 mm into the nut.");
    assert_eq!(rig.app().messages.len(), 2);
}

#[test]
fn picking_in_the_middle_of_a_sentence_does_not_lose_the_cursor() {
    let mut rig = Rig::ready();
    rig.hit("bore_hole", 2, "");
    let text = |rig: &Rig| rig.h.get_by_label("Message to the agent").is_focused();
    assert!(!text(&rig));
    rig.type_message("Move this so it aligns with ");
    // A real press in the view takes the cursor away before the click is known.
    let middle = rig.app().view_rect.center();
    rig.h.hover_at(middle);
    rig.h.drag_at(middle);
    rig.h.drop_at(middle);
    rig.h.step();
    rig.hit("2102_leg", 1, "shift");
    assert!(text(&rig));
    rig.h.get_by_label("Message to the agent").type_text("that");
    rig.settle();
    rig.key(egui::Key::Enter);
    let server = rig.server.get();
    assert_eq!(server.sent()[0].text, "Move this so it aligns with that");
    assert_eq!(server.sent()[0].picks.len(), 2);
}
