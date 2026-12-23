//! The two promises: a message's picks are what the user saw (I1), and every message reaches
//! the agent at most once and is never lost (I2).

use super::*;
use datum_view_proto::{
    AgentLink, Apart, ApartWhy, Arrangement, Camera, Explode, MeasureContext, MeasureKind,
    MeasuredEnd, Measurement, MessageState, Moved, ParamChange, Pose, SectionPlane, Standing,
    MAX_MEASUREMENTS, MAX_MESSAGE_TEXT, MAX_PARAMETERS, MAX_PICKS,
};
use std::task::Poll;

const NOW: Duration = Duration::ZERO;
const LONG: Duration = Duration::from_secs(3600);

fn ids(records: &[MessageRecord]) -> Vec<u64> {
    records.iter().map(|r| r.id).collect()
}

/// Build once more; the folder the build wrote into.
async fn rebuild(bench: &Bench, title: &str) -> PathBuf {
    bench.scene(title, &Summary::default());
    bench.build("good; echo \"$out\" > \"$here/out\"");
    bench.show().await;
    let out = bench.read("out");
    Path::new(out.trim()).parent().unwrap().to_path_buf()
}

/// Start an `inbox` call and wait until the session knows of it.
async fn waiting_inbox(
    bench: &Bench,
) -> tokio::task::JoinHandle<Result<Vec<MessageRecord>, SessionError>> {
    let session = bench.session.clone();
    let call = tokio::spawn(async move { session.inbox(LONG).await.map(Claim::confirm) });
    until(bench, AgentLink::Polling).await;
    call
}

/// Until the link is this. Yielding lets the call's own task run on this one thread.
async fn until(bench: &Bench, link: AgentLink) {
    soon(async {
        while bench.session.status().await.unwrap().link != link {
            tokio::task::yield_now().await;
        }
    })
    .await;
}

#[tokio::test]
async fn picks_stay_what_the_user_saw_whenever_the_rebuild_lands() {
    let bench = Bench::new().await;
    bench.show().await;

    // Sent, then rebuilt.
    let before = bench.send("before", 1).await;
    assert_eq!(before.sent_at_generation, None);
    bench.show().await;
    // Picked, rebuilt, then sent.
    let after = bench.send("after", 1).await;
    assert_eq!(after.sent_at_generation, Some(2));

    let got = bench.session.inbox(NOW).await.unwrap().confirm();
    let sent = [message("before", 1), message("after", 1)];
    assert!(got.iter().map(|r| &r.message).eq(&sent));
    assert_eq!(got[0].sent_at_generation, None);
}

#[tokio::test]
async fn the_inbox_delivers_once_and_answers_are_kept() {
    let bench = Bench::new().await;
    assert!(bench.session.inbox(NOW).await.unwrap().confirm().is_empty());
    assert!(bench
        .session
        .inbox(Duration::from_millis(1))
        .await
        .unwrap()
        .confirm()
        .is_empty());
    bench.send("a", 0).await;
    bench.send("b", 0).await;
    let got = bench.session.inbox(NOW).await.unwrap().confirm();
    assert_eq!(ids(&got), [1, 2]);
    assert!(got.iter().all(|r| r.state == MessageState::Delivered));
    assert!(bench.session.inbox(NOW).await.unwrap().confirm().is_empty());

    bench.session.reply(2, "one".into()).await.unwrap();
    let record = bench.session.reply(2, "two".into()).await.unwrap();
    assert_eq!(record.state, MessageState::Answered);
    assert_eq!(record.replies, ["one", "two"]);
    for unknown in [0, 3] {
        assert_eq!(
            bench.session.reply(unknown, "?".into()).await,
            Err(SessionError::NoSuchMessage(unknown))
        );
    }
}

#[tokio::test]
async fn a_waiting_inbox_gets_the_message_when_it_is_sent() {
    let bench = Bench::new().await;
    let call = waiting_inbox(&bench).await;
    bench.send("a", 0).await;
    assert_eq!(ids(&soon(call).await.unwrap().unwrap()), [1]);
    until(&bench, AgentLink::NotListening).await;
}

/// A cancelled call is no longer shown as listening, and takes no message with it.
#[tokio::test]
async fn a_cancelled_inbox_call_loses_nothing() {
    let bench = Bench::new().await;
    let call = waiting_inbox(&bench).await;
    call.abort();
    until(&bench, AgentLink::NotListening).await;
    bench.send("a", 0).await;
    assert_eq!(ids(&bench.session.inbox(NOW).await.unwrap().confirm()), [1]);

    // Cancelled after the message was handed over, before the caller ran again.
    {
        let mut call = std::pin::pin!(bench.session.inbox(LONG));
        let waits = std::future::poll_fn(|cx| Poll::Ready(call.as_mut().poll(cx).is_pending()));
        assert!(waits.await);
        bench.send("b", 0).await;
        let queue = bench.session.messages().await.unwrap();
        assert_eq!(queue[1].state, MessageState::Queued);
    }
    assert_eq!(ids(&bench.session.inbox(NOW).await.unwrap().confirm()), [2]);
}

/// Between getting the messages and handing the answer on, a call still works (it asks for the
/// scene, it looks at files). Given up in that time, it gives them back, in their old order.
#[tokio::test]
async fn messages_of_an_answer_that_never_went_out_wait_again() {
    let bench = Bench::new().await;
    let session = &bench.session;
    for id in ["a", "b"] {
        bench.send(id, 0).await;
    }
    let claim = session.inbox(NOW).await.unwrap();
    assert_eq!(ids(&claim.records), [1, 2]);
    bench.send("c", 0).await;
    let state = |all: Vec<MessageRecord>| all.iter().map(|r| r.state).collect::<Vec<_>>();
    assert_eq!(
        state(session.messages().await.unwrap()),
        [MessageState::Queued; 3]
    );
    drop(claim);
    let got = session.inbox(NOW).await.unwrap().confirm();
    assert_eq!(ids(&got), [1, 2, 3]);

    // The answer went out, but the client had cancelled the call and ignores it. What it has
    // answered meanwhile it did get.
    session.reply(2, "done".into()).await.unwrap();
    session.requeue(ids(&got));
    assert_eq!(ids(&session.inbox(NOW).await.unwrap().confirm()), [1, 3]);
}

/// `reply` sets the state to answered, so before, such a message left the queue unread.
#[tokio::test]
async fn a_message_nobody_has_read_cannot_be_answered() {
    let bench = Bench::new().await;
    let session = &bench.session;
    bench.send("a", 0).await;
    assert_eq!(
        session.reply(1, "done".into()).await,
        Err(SessionError::Unread(1))
    );
    let claim = session.inbox(NOW).await.unwrap();
    assert_eq!(ids(&claim.records), [1]);
    // A fast agent answers a pushed message before the push is known to be written.
    session.reply(1, "done".into()).await.unwrap();
    drop(claim);
    assert!(session.inbox(NOW).await.unwrap().records.is_empty());
}

/// Pushed first, then polled; polled first, then pushed. Between taking a message and having
/// written it, nobody else gets it; a push that failed gives it back.
#[tokio::test]
async fn push_and_inbox_never_both_deliver() {
    let bench = Bench::new().await;
    let session = &bench.session;
    session.set_agent_push(true).await.unwrap();
    until(&bench, AgentLink::Push).await;

    bench.send("a", 0).await;
    let push = soon(session.next_push()).await.unwrap();
    assert_eq!(push.record.id, 1);
    assert!(session.inbox(NOW).await.unwrap().confirm().is_empty());
    assert_eq!(
        session.messages().await.unwrap()[0].state,
        MessageState::Queued
    );
    push.delivered();
    assert!(session.inbox(NOW).await.unwrap().confirm().is_empty());
    assert_eq!(
        session.messages().await.unwrap()[0].state,
        MessageState::Delivered
    );

    // The transport broke.
    bench.send("b", 0).await;
    drop(soon(session.next_push()).await.unwrap());
    assert_eq!(ids(&session.inbox(NOW).await.unwrap().confirm()), [2]);

    // Polled first: the push side gets the next one, not this one.
    bench.send("c", 0).await;
    assert_eq!(ids(&session.inbox(NOW).await.unwrap().confirm()), [3]);
    bench.send("d", 0).await;
    assert_eq!(soon(session.next_push()).await.unwrap().record.id, 4);
}

/// Who looks for messages that lie around sees them come and go, and is not told of one that
/// a waiting `inbox` call takes at once.
#[tokio::test]
async fn unread_messages_can_be_watched() {
    let bench = Bench::new().await;
    let mut unread = bench.session.unread();
    let lies = |count, newest| Unread { count, newest };
    bench.send("a", 0).await;
    bench.send("b", 0).await;
    assert_eq!(*unread.borrow_and_update(), lies(2, 2));
    bench.session.inbox(NOW).await.unwrap().confirm();
    soon(unread.wait_for(|u| *u == lies(0, 0))).await.unwrap();

    let call = waiting_inbox(&bench).await;
    unread.mark_unchanged();
    bench.send("c", 0).await;
    soon(call).await.unwrap().unwrap();
    assert!(!unread.has_changed().unwrap());
    soon(bench.session.shutdown()).await;
    assert!(soon(unread.changed()).await.is_err());
}

/// `datum configure`: nobody would ever read a message, so none is taken.
#[tokio::test]
async fn without_an_agent_messages_are_refused() {
    let bench = Bench::with(|cfg| cfg.agent = false).await;
    let sent = bench.session.send_message(message("a", 0)).await;
    assert!(matches!(sent, Err(SessionError::Refused(_))));
    let status = bench.session.status().await.unwrap();
    assert_eq!((status.link, status.queued), (AgentLink::Absent, 0));
}

/// Without a channel to push into, nothing is taken from the inbox.
#[tokio::test]
async fn nothing_is_pushed_while_pushing_is_off() {
    let bench = Bench::new().await;
    let session = bench.session.clone();
    let pusher = tokio::spawn(async move { session.next_push().await.map(|p| p.record.id) });
    bench.send("a", 0).await;
    tokio::task::yield_now().await;
    assert_eq!(ids(&bench.session.inbox(NOW).await.unwrap().confirm()), [1]);
    bench.send("b", 0).await;
    bench.session.set_agent_push(true).await.unwrap();
    assert_eq!(soon(pusher).await.unwrap(), Some(2));
}

#[tokio::test]
async fn a_repeat_is_ignored_and_a_bad_message_refused() {
    let bench = Bench::new().await;
    let first = bench.send("a", 0).await;
    bench.session.inbox(NOW).await.unwrap().confirm();
    bench.session.reply(1, "done".into()).await.unwrap();
    let again = bench.send("a", 0).await;
    assert_eq!((again.id, again.state), (first.id, MessageState::Answered));

    for text in ["x".repeat(MAX_MESSAGE_TEXT + 1), " \n".into()] {
        let message = ViewerMessage {
            text,
            ..message("b", 0)
        };
        assert!(matches!(
            bench.session.send_message(message).await,
            Err(SessionError::Refused(_))
        ));
    }
    let longest = ViewerMessage {
        text: "x".repeat(MAX_MESSAGE_TEXT),
        ..message("b", 0)
    };
    assert_eq!(bench.session.send_message(longest).await.unwrap().id, 2);
}

/// A picture of a view 1e308 points wide would take all memory there is. No number of a page
/// gets further than the door, and the user is told what is wrong.
#[tokio::test]
async fn a_message_with_impossible_numbers_is_refused() {
    let bench = Bench::new().await;
    bench.show().await;
    let view = ViewState {
        generation: 1,
        camera: Some(Camera {
            eye: [0.0, -1e5, 0.0],
            target: [0.0; 3],
            up: [0.0, 0.0, 1.0],
            height: 60.0,
            perspective: true,
        }),
        size: [1200.0, 700.0],
        section: Some(SectionPlane {
            normal: [0.0, 1.0, 0.0],
            offset: 2.0,
        }),
        hidden_nodes: vec![0],
        apart: Some(Box::new(Apart {
            why: ApartWhy::Explode {
                explode: Explode::default(),
                standing: Standing::NotChecked,
            },
            arrangement: Arrangement {
                moved: vec![Moved {
                    node: 0,
                    pose: Pose {
                        shift: [0.0, 0.0, 5.0],
                        ..Pose::STILL
                    },
                }],
                ..Arrangement::default()
            },
        })),
        ..ViewState::default()
    };
    let good = || {
        let mut m = message("good", 1);
        m.picks[0].view = Some(view.clone());
        m.measurements = vec![MeasureContext {
            generation: 1,
            kind: MeasureKind::Distance,
            shown: "2 mm".into(),
            value: 2.0,
            exact: true,
            ends: vec![MeasuredEnd {
                name: "plate".into(),
                snap: None,
                at: Some([0.0; 3]),
                on: None,
                plane: None,
            }],
            line: vec![[0.0; 3], [2.0, 0.0, 0.0]],
            numbers: Measurement::default(),
            view: Some(view.clone()),
        }];
        m
    };
    type Spoil = fn(&mut ViewerMessage);
    let spoilt: [(&str, Spoil); 27] = [
        ("size", |m| m.view.size = [1e308, 1e308]),
        ("size", |m| {
            m.picks[0].view.as_mut().unwrap().size = [1e6, 700.0]
        }),
        ("size", |m| m.view.size = [-1.0, 700.0]),
        ("camera", |m| camera(m).height = 0.0),
        ("camera", |m| camera(m).height = 1e300),
        ("camera", |m| camera(m).eye = camera(m).target),
        ("camera", |m| camera(m).up = [0.0, -2.0, 0.0]),
        ("camera", |m| camera(m).target = [1e200, 0.0, 0.0]),
        ("cut", |m| {
            m.picks[0]
                .view
                .as_mut()
                .unwrap()
                .section
                .as_mut()
                .unwrap()
                .offset = 1e99
        }),
        ("cut", |m| {
            m.picks[0]
                .view
                .as_mut()
                .unwrap()
                .section
                .as_mut()
                .unwrap()
                .normal = [0.0; 3]
        }),
        ("hides", |m| {
            m.picks[0].view.as_mut().unwrap().hidden_nodes = vec![4_000_000_000]
        }),
        ("hides", |m| {
            m.picks[0].view.as_mut().unwrap().hidden_nodes = vec![0; 1_000_000]
        }),
        ("stand nowhere", |m| apart(m).arrangement.moved[0].node = 1),
        ("stand nowhere", |m| {
            apart(m).arrangement.moved[0].pose.shift = [0.0, 0.0, 1e300]
        }),
        ("not in build 1", |m| m.picks[0].node = 1),
        ("not in build 1", |m| m.picks[0].face_index = Some(0)),
        ("no build 7", |m| m.picks[0].generation = 7),
        ("click on build 1 is too far", |m| {
            m.picks[0].point = Some([0.0, 1e13, 0.0])
        }),
        ("click on build 1 in a view of build 0", |m| {
            m.picks[0].view.as_mut().unwrap().generation = 0
        }),
        ("at most 100", |m| {
            m.measurements = vec![m.measurements[0].clone(); MAX_MEASUREMENTS + 1]
        }),
        ("no build 7", |m| m.measurements[0].generation = 7),
        ("measured on build 1 in a view of build 0", |m| {
            m.measurements[0].view.as_mut().unwrap().generation = 0
        }),
        ("size", |m| {
            m.measurements[0].view.as_mut().unwrap().size = [1e308, 1.0]
        }),
        ("more than 1000 points", |m| {
            m.measurements[0].line = vec![[0.0; 3]; 1001]
        }),
        ("more than 1000 points", |m| {
            m.measurements[0].ends = vec![m.measurements[0].ends[0].clone(); 1001]
        }),
        ("a measurement is too far away", |m| {
            m.measurements[0].line[1] = [0.0, 0.0, -1e13]
        }),
        ("a measurement is too far away", |m| {
            m.measurements[0].ends[0].at = Some([1e13, 0.0, 0.0])
        }),
    ];
    fn camera(m: &mut ViewerMessage) -> &mut Camera {
        m.picks[0].view.as_mut().unwrap().camera.as_mut().unwrap()
    }
    fn apart(m: &mut ViewerMessage) -> &mut Apart {
        m.picks[0].view.as_mut().unwrap().apart.as_mut().unwrap()
    }
    for (what, spoil) in spoilt {
        let mut m = good();
        spoil(&mut m);
        match bench.session.send_message(m).await {
            Err(SessionError::Refused(why)) => assert!(why.contains(what), "{what}: {why}"),
            other => panic!("{what}: {other:?}"),
        }
    }
    let mut many = good();
    many.picks = vec![many.picks[0].clone(); MAX_PICKS + 1];
    let refused = bench.session.send_message(many.clone()).await;
    assert!(matches!(refused, Err(SessionError::Refused(why)) if why.contains("at most 100")));
    many.picks.pop();
    many.measurements = vec![many.measurements[0].clone(); MAX_MEASUREMENTS];
    let value = ParamChange {
        name: "c.tb".into(),
        source: None,
        from: None,
        to: "4mm".into(),
        formula: None,
    };
    many.parameters = vec![value; MAX_PARAMETERS + 1];
    let refused = bench.session.send_message(many.clone()).await;
    assert!(matches!(refused, Err(SessionError::Refused(why)) if why.contains("101 values")));
    many.parameters.pop();
    bench.session.send_message(many).await.unwrap();

    // A build that is gone cannot be asked, and nothing is looked up in it either.
    bench.session.inbox(NOW).await.unwrap().confirm();
    bench.session.reply(1, "done".into()).await.unwrap();
    for _ in 2..=3 {
        bench.show().await;
    }
    let mut old = message("old", 1);
    old.picks[0].node = 1;
    bench.session.send_message(old).await.unwrap();
}

/// The agent may ask for what the user saw as long as it has not answered, however often it
/// builds meanwhile. Answered, the files go.
#[tokio::test]
async fn a_build_is_kept_while_a_message_about_it_waits() {
    let bench = Bench::new().await;
    let session = &bench.session;
    let title = async |generation| {
        let scene = session.scene_of(generation).await?;
        assert_eq!(scene.generation, generation);
        Some(scene.title.clone())
    };
    let first = rebuild(&bench, "first").await;
    bench.send("a", 1).await;
    let second = rebuild(&bench, "second").await;
    // Nothing selected: it is about the build on screen.
    let about_all = ViewerMessage {
        picks: Vec::new(),
        view: ViewState {
            generation: 2,
            ..ViewState::default()
        },
        ..message("b", 0)
    };
    session.send_message(about_all).await.unwrap();
    let third = rebuild(&bench, "third").await;
    let fourth = rebuild(&bench, "fourth").await;
    let fifth = rebuild(&bench, "fifth").await;
    let there = || [&first, &second, &third, &fourth, &fifth].map(|f| f.exists());
    // The fourth is what a message still being written may be about.
    assert_eq!(there(), [true, true, false, true, true]);
    assert_eq!(title(1).await.as_deref(), Some("first"));
    assert_eq!(title(2).await.as_deref(), Some("second"));
    assert_eq!(title(3).await, None);
    assert_eq!(title(4).await.as_deref(), Some("fourth"));
    assert_eq!(title(5).await.as_deref(), Some("fifth"));

    session.inbox(NOW).await.unwrap().confirm();
    session.reply(1, "done".into()).await.unwrap();
    assert_eq!(there(), [false, true, false, true, true]);
    assert_eq!(title(1).await, None);
    session.reply(2, "done".into()).await.unwrap();
    assert_eq!(there(), [false, false, false, true, true]);

    // Another design: the last one was on screen, so a message about it may still come.
    let other = bench.path("other.datum");
    std::fs::write(&other, DESIGN).unwrap();
    let open = Open {
        design: other,
        panel: None,
    };
    session.open(open).await.unwrap();
    assert_eq!(there(), [false, false, false, false, true]);
    assert_eq!(title(5).await.as_deref(), Some("fifth"));
    // Files somebody else deleted are no more than lost.
    std::fs::remove_dir_all(&fifth).unwrap();
    assert_eq!(title(5).await, None);
    soon(session.shutdown()).await;
    assert!(!fifth.parent().unwrap().exists());
}
