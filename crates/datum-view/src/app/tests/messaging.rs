//! Writing to the agent: what goes along, what is shown, and that nothing is said twice.

use super::*;

pub fn conversation() -> Vec<MessageRecord> {
    let scene = demo::scene(11);
    let pick = |name: &str| {
        let node = demo::node(&scene, name, 0);
        crate::app::selection::Pick::node(&scene, node, None)
            .unwrap()
            .context
    };
    let record = |id: u64, text: &str, picks, state, replies: &[&str]| MessageRecord {
        id,
        message: ViewerMessage {
            client_id: format!("old-{id}"),
            text: text.into(),
            picks,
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
