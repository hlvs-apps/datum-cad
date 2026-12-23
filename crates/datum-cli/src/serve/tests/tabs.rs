//! Browser tabs over a real socket.

use super::*;
use datum_view_proto::{
    AgentLink, Answer, Arrived, Assembler, CameraSpec, ChunkId, ClientMsg, ColorBy, Early, Frame,
    MessageState, NamedView, QueryError, SceneWord, ServerMsg, MAX_CLIENT_FRAME, PROTO_VERSION,
};
use futures_util::{SinkExt, StreamExt};
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio_tungstenite::tungstenite::protocol::WebSocketConfig;
use tokio_tungstenite::tungstenite::Message;

pub(super) struct Browser {
    socket: tokio_tungstenite::WebSocketStream<
        tokio_tungstenite::MaybeTlsStream<tokio::net::TcpStream>,
    >,
    /// The page's memory of scenes.
    pub scenes: Assembler,
    /// The chunks that were sent, and the bytes of all that is no text.
    pub chunks: Vec<ChunkId>,
    pub bytes: usize,
}

// A box would be in the way of the patterns below.
#[allow(clippy::large_enum_variant)]
#[derive(Debug)]
pub(super) enum Got {
    Msg(ServerMsg),
    Scene(std::sync::Arc<Scene>),
    Early(u64, Early),
    Forget(Vec<ChunkId>),
}

impl Browser {
    pub async fn connect(bench: &Bench) -> Self {
        Self::back(bench, Assembler::default()).await
    }

    /// A page that has something from an earlier connection.
    pub async fn back(bench: &Bench, scenes: Assembler) -> Self {
        let mut tab = Self::silent(bench).await;
        tab.say(&ClientMsg::Hello {
            proto: PROTO_VERSION,
            holds: scenes.holds(),
        })
        .await;
        tab.scenes = scenes;
        tab
    }

    async fn silent(bench: &Bench) -> Self {
        let url = format!("ws://{}/ws", bench.session.address());
        let config = WebSocketConfig::default()
            .max_frame_size(None)
            .max_message_size(None);
        let connect = tokio_tungstenite::connect_async_with_config(url, Some(config), false);
        Browser {
            socket: soon(connect).await.unwrap().0,
            scenes: Assembler::default(),
            chunks: Vec::new(),
            bytes: 0,
        }
    }

    pub async fn say(&mut self, msg: &ClientMsg) {
        self.raw(serde_json::to_string(msg).unwrap()).await;
    }

    async fn raw(&mut self, text: String) {
        self.socket.send(Message::text(text)).await.unwrap();
    }

    fn scene_frame(&mut self, bytes: &[u8]) -> Option<Got> {
        self.bytes += bytes.len();
        let forget = match Frame::read(bytes).unwrap() {
            Frame::Chunk(id, _) => {
                self.chunks.push(id);
                None
            }
            Frame::Word(SceneWord::Forget { chunks }) => Some(Got::Forget(chunks)),
            Frame::Word(_) => None,
        };
        match self.scenes.take(bytes.to_vec()).unwrap() {
            Some(Arrived::Scene(scene)) => Some(Got::Scene(scene)),
            Some(Arrived::Early {
                generation, body, ..
            }) => Some(Got::Early(generation, body)),
            None => forget,
        }
    }

    /// The next message, scene or word; `None` when the server hung up.
    pub async fn next(&mut self) -> Option<Got> {
        loop {
            return match soon(self.socket.next()).await {
                Some(Ok(Message::Text(text))) => {
                    Some(Got::Msg(serde_json::from_str(&text).unwrap()))
                }
                Some(Ok(Message::Binary(bytes))) => match self.scene_frame(&bytes) {
                    Some(got) => Some(got),
                    None => continue,
                },
                Some(Ok(Message::Ping(_) | Message::Pong(_))) => continue,
                Some(Ok(_)) | Some(Err(_)) | None => None,
            };
        }
    }

    /// Skip to the first message `wanted` takes.
    pub async fn until<T>(&mut self, mut wanted: impl FnMut(ServerMsg) -> Option<T>) -> T {
        loop {
            if let Got::Msg(msg) = self.next().await.expect("the server hung up") {
                if let Some(found) = wanted(msg) {
                    return found;
                }
            }
        }
    }

    pub async fn until_scene(&mut self) -> std::sync::Arc<Scene> {
        loop {
            if let Got::Scene(scene) = self.next().await.expect("the server hung up") {
                return scene;
            }
        }
    }

    pub async fn next_early(&mut self) -> (u64, Early) {
        loop {
            if let Got::Early(generation, body) = self.next().await.expect("the server hung up") {
                return (generation, body);
            }
        }
    }

    /// Everything a new tab gets, up to the agent link that ends it.
    pub async fn greeting(&mut self) -> Vec<Got> {
        let mut all = Vec::new();
        loop {
            let got = self.next().await.expect("the server hung up");
            let last = matches!(got, Got::Msg(ServerMsg::Agent { .. }));
            all.push(got);
            if last {
                return all;
            }
        }
    }
}

fn failed(msg: ServerMsg) -> Option<(String, String)> {
    match msg {
        ServerMsg::Failed { what, why } => Some((what, why)),
        _ => None,
    }
}

#[tokio::test]
async fn a_new_tab_and_a_reconnected_one_get_the_whole_state() {
    let bench = Bench::new().await;
    let mut tab = Browser::connect(&bench).await;
    match tab.greeting().await.as_slice() {
        [Got::Msg(ServerMsg::Hello { proto, title, .. }), Got::Msg(ServerMsg::Build(build)), Got::Msg(ServerMsg::Messages { all }), Got::Msg(ServerMsg::Params { params: None }), Got::Msg(ServerMsg::Agent {
            link: AgentLink::NotListening,
        })] => {
            assert_eq!((*proto, title.as_str()), (PROTO_VERSION, "design.datum"));
            assert_eq!((&build.state, all.len()), (&BuildState::Idle, 0));
        }
        other => panic!("{other:?}"),
    }
    drop(tab);

    // What it missed.
    bench.show().await;
    bench.send("a", 1).await;
    bench.session.inbox(Duration::ZERO).await.unwrap().confirm();
    bench.session.reply(1, "done".into()).await.unwrap();
    let hide = LayoutRequest {
        hide: vec!["plate".into()],
        ..LayoutRequest::default()
    };
    bench.session.set_layout(hide).await.unwrap();
    let mut tab = Browser::connect(&bench).await;
    match tab.greeting().await.as_slice() {
        [Got::Msg(ServerMsg::Hello { .. }), Got::Msg(ServerMsg::Build(build)), Got::Scene(scene), Got::Msg(ServerMsg::Layout(layout)), Got::Msg(ServerMsg::Messages { all }), Got::Msg(ServerMsg::Params { .. }), Got::Msg(ServerMsg::Agent { .. })] =>
        {
            assert_eq!(
                (build.shown, scene.generation, layout.generation),
                (Some(1), 1, 1)
            );
            assert_eq!(layout.hidden, [0]);
            assert_eq!(all[0].replies, ["done"]);
        }
        other => panic!("{other:?}"),
    }
}

/// While the user writes, nobody but their tab knows which builds they clicked on. What it names
/// is there however often the agent builds, until it names it no more or is gone.
#[tokio::test]
async fn a_build_is_kept_while_a_tab_refers_to_it() {
    let bench = Bench::new().await;
    let there = async || {
        let mut there = Vec::new();
        for generation in 1..=bench.session.status().await.unwrap().build.generation {
            if bench.session.scene_of(generation).await.is_some() {
                there.push(generation);
            }
        }
        there
    };
    async fn says(tab: &mut Browser, builds: &[u64]) {
        let builds = builds.to_vec();
        tab.say(&ClientMsg::RefersTo { builds }).await;
        // Frames are taken in order, and this one is refused.
        tab.say(&ClientMsg::SaveParams).await;
        tab.until(failed).await;
    }
    bench.show().await;
    let mut tab = Browser::connect(&bench).await;
    tab.greeting().await;
    let mut other = Browser::connect(&bench).await;
    other.greeting().await;
    says(&mut tab, &[1]).await;
    for _ in 2..=5 {
        bench.show().await;
    }
    // The fourth was on screen last: a tab may be about to name it.
    assert_eq!(there().await, [1, 4, 5]);
    says(&mut other, &[4, 5]).await;
    says(&mut tab, &[1, 5]).await;
    for _ in 6..=8 {
        bench.show().await;
    }
    assert_eq!(there().await, [1, 4, 5, 7, 8]);

    says(&mut tab, &[5, 8]).await;
    assert_eq!(there().await, [4, 5, 7, 8]);
    drop(other);
    soon(async {
        while bench.session.status().await.unwrap().viewers != 1 {
            tokio::task::yield_now().await;
        }
    })
    .await;
    bench.show().await;
    assert_eq!(there().await, [5, 8, 9]);

    // The message has arrived: from here on it is what needs the build.
    tab.say(&ClientMsg::Send(message("a", 5))).await;
    says(&mut tab, &[9]).await;
    bench.show().await;
    assert_eq!(there().await, [5, 9, 10]);
    bench.session.inbox(Duration::ZERO).await.unwrap().confirm();
    bench.session.reply(1, "done".into()).await.unwrap();
    assert_eq!(there().await, [9, 10]);
}

#[tokio::test]
async fn two_tabs_send_at_once() {
    let bench = Bench::new().await;
    let mut tabs = [
        Browser::connect(&bench).await,
        Browser::connect(&bench).await,
    ];
    for tab in &mut tabs {
        tab.greeting().await;
    }
    let [one, two] = &mut tabs;
    let (a, b) = (
        ClientMsg::Send(message("a", 0)),
        ClientMsg::Send(message("b", 0)),
    );
    // The first tab double-clicks.
    tokio::join!(
        async {
            one.say(&a).await;
            one.say(&a).await
        },
        two.say(&b)
    );

    let mut got = Vec::new();
    while got.len() < 2 {
        got.extend(
            soon(bench.session.inbox(Duration::from_secs(60)))
                .await
                .unwrap()
                .confirm(),
        );
    }
    let mut ids: Vec<_> = got
        .iter()
        .map(|r| (r.id, r.message.client_id.as_str()))
        .collect();
    ids.sort_unstable();
    assert_eq!(ids.iter().map(|(id, _)| *id).collect::<Vec<_>>(), [1, 2]);
    let mut senders: Vec<_> = ids.iter().map(|(_, sender)| *sender).collect();
    senders.sort_unstable();
    assert_eq!(senders, ["a", "b"]);
    // Both tabs see both arrive.
    for tab in &mut tabs {
        let mut delivered = std::collections::BTreeSet::new();
        while delivered.len() < 2 {
            delivered.insert(
                tab.until(|msg| match msg {
                    ServerMsg::Message(r) if r.state == MessageState::Delivered => Some(r.id),
                    _ => None,
                })
                .await,
            );
        }
    }
    // Over the socket too, the repeat made no third message.
    assert_eq!(bench.session.messages().await.unwrap().len(), 2);
}

/// The agent waits in `inbox`, so a message is delivered in the moment it is sent. An older
/// state that came after would stay on screen: "queued, the agent is not listening".
#[tokio::test]
async fn a_tab_hears_every_state_of_its_message_once_and_in_order() {
    let bench = Bench::new().await;
    let mut tab = Browser::connect(&bench).await;
    tab.greeting().await;
    let session = bench.session.clone();
    let inbox = tokio::spawn(async move { session.inbox(Duration::from_secs(3600)).await });
    let listens = |msg| match msg {
        ServerMsg::Agent { link } => Some(link),
        _ => None,
    };
    assert_eq!(tab.until(listens).await, AgentLink::Polling);

    let send = ClientMsg::Send(message("a", 0));
    tab.say(&send).await;
    assert_eq!(soon(inbox).await.unwrap().unwrap().confirm().len(), 1);
    // Sent again after a lost connection: the tab must hear that it had arrived.
    tab.say(&send).await;
    tab.say(&ClientMsg::SaveParams).await;
    let mut states = Vec::new();
    tab.until(|msg| match msg {
        ServerMsg::Message(r) => {
            states.push(r.state);
            None
        }
        // The refused save is the end of what there is to hear.
        other => failed(other),
    })
    .await;
    use MessageState::{Delivered, Queued};
    assert_eq!(states, [Queued, Delivered, Delivered]);
}

/// One tab stops reading in the middle of a scene bigger than any socket buffer. The session
/// and the other tab go on; once it reads again, it gets the newest scene and not all of them.
#[tokio::test(flavor = "multi_thread")]
async fn a_slow_tab_holds_nobody_up_and_skips_to_the_newest_scene() {
    let bench = Bench::new().await;
    let mut big = scene("big");
    // Numbers that cannot be packed.
    let mut state = 7u32;
    let mut random = || {
        state = state.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        f32::from_bits(state >> 2)
    };
    big.mesh.positions = (0..2_000_000)
        .map(|_| [random(), random(), random()])
        .collect();
    big.mesh.normals = vec![[0.0, 0.0, 1.0]; 2_000_000];
    bench.put("scene.bin", &encode_scene(&big).unwrap());
    bench.show().await;

    let mut slow = Browser::connect(&bench).await;
    // It has begun to receive the scene: its status came just before.
    slow.until(|msg| matches!(msg, ServerMsg::Build(_)).then_some(()))
        .await;
    let mut quick = Browser::connect(&bench).await;
    assert_eq!(quick.until_scene().await.generation, 1);
    for generation in 2..=4 {
        bench.scene("small", &Summary::default());
        assert_eq!(bench.show().await.status.shown, Some(generation));
        assert_eq!(quick.until_scene().await.generation, generation);
    }
    // At most the one it was in the middle of, then the newest.
    let mut seen = vec![slow.until_scene().await.generation];
    if seen != [4] {
        seen.push(slow.until_scene().await.generation);
    }
    assert_eq!(seen.last(), Some(&4), "{seen:?}");
}

/// The same without a socket: what replaces what, and what never gets lost.
#[tokio::test]
async fn a_waiting_tab_keeps_every_message_but_only_the_newest_scene() {
    use crate::serve::outbox::{Frame, Outbox};
    use crate::serve::parcel::Parcel;
    let outbox = Outbox::default();
    for generation in 1..=3u8 {
        let parcel = Parcel {
            word: vec![generation].into(),
            chunks: vec![],
        };
        outbox.put(|w| w.scene = Some(parcel.into()));
        outbox.failed("x", generation.to_string());
    }
    outbox.put(|w| w.closed = true);
    assert_eq!(outbox.next().await, Some(Frame::Binary(vec![3].into())));
    for generation in 1..=3 {
        match outbox.next().await {
            Some(Frame::Text(msg)) => {
                assert_eq!(failed(*msg).unwrap().1, generation.to_string());
            }
            other => panic!("{other:?}"),
        }
    }
    assert_eq!(outbox.next().await, None);
}

#[tokio::test]
async fn a_tab_is_told_about_frames_that_cannot_be_taken() {
    let bench = Bench::new().await;
    let mut tab = Browser::connect(&bench).await;
    for (frame, said) in [
        ("{".to_string(), "not understood"),
        ("x".repeat(MAX_CLIENT_FRAME + 1), "at most"),
    ] {
        tab.raw(frame).await;
        let (_, why) = tab.until(failed).await;
        assert!(why.contains(said), "{why}");
    }
    let empty = ViewerMessage {
        text: String::new(),
        ..message("a", 0)
    };
    tab.say(&ClientMsg::Send(empty)).await;
    let refused = |msg| match msg {
        ServerMsg::Refused { client_id, why } => Some((client_id, why)),
        _ => None,
    };
    let (client_id, why) = tab.until(refused).await;
    assert_eq!(
        (client_id.as_str(), why.as_str()),
        ("a", "the text is empty")
    );
    tab.say(&ClientMsg::SaveParams).await;
    assert_eq!(tab.until(failed).await.0, "save");

    // Still connected after all that.
    tab.say(&ClientMsg::Reload).await;
    tab.until(|msg| match msg {
        ServerMsg::Build(b) if b.shown == Some(1) => Some(()),
        _ => None,
    })
    .await;
    tab.say(&ClientMsg::Query {
        request: 7,
        generation: 1,
        query: measure(),
    })
    .await;
    tab.until(|msg| match msg {
        ServerMsg::Answer { request, result } => {
            assert!(request == 7 && result.is_ok());
            Some(())
        }
        _ => None,
    })
    .await;
}

/// The page's button that takes every parameter back to its default.
#[tokio::test]
async fn a_tab_resets_the_parameters() {
    let bench = Bench::new().await;
    bench.open_panel(pins(&[("w", "30mm")])).await.unwrap();
    let mut tab = Browser::connect(&bench).await;
    let pinned = |count: usize| {
        move |msg| match msg {
            ServerMsg::Params { params: Some(p) } => {
                (p.rows.iter().filter(|r| r.pin.is_some()).count() == count).then_some(())
            }
            _ => None,
        }
    };
    tab.until(pinned(1)).await;
    tab.say(&ClientMsg::ResetParams).await;
    tab.until(pinned(0)).await;
    tab.until_scene().await;
    assert!(
        bench.last_call().ends_with("--fn plate"),
        "{}",
        bench.last_call()
    );

    // Without parameters there is nothing to reset, and the tab hears that.
    bench.put("design.datum", b"fn main() {}\n");
    bench.session.open(bench.plain()).await.unwrap();
    tab.say(&ClientMsg::ResetParams).await;
    assert_eq!(tab.until(failed).await.0, "parameters");
}

/// A first frame that is no hello, and one too big to be read: the tab hears why and is hung up
/// on. A binary one is only not understood.
#[tokio::test]
async fn a_tab_that_does_not_speak_the_protocol_is_told_why_it_ends() {
    use crate::serve::http::HARD_LIMIT;
    let bench = Bench::new().await;
    let mut tab = Browser::silent(&bench).await;
    tab.say(&ClientMsg::Reload).await;
    match tab.next().await {
        Some(Got::Msg(ServerMsg::Hello { proto, .. })) => assert_eq!(proto, PROTO_VERSION),
        other => panic!("{other:?}"),
    }
    let (what, why) = tab.until(failed).await;
    assert_eq!(what, "connection");
    assert!(why.contains("must be a hello"), "{why}");
    assert!(tab.next().await.is_none());

    let mut tab = Browser::connect(&bench).await;
    tab.socket
        .send(Message::binary(vec![1, 2, 3]))
        .await
        .unwrap();
    let (_, why) = tab.until(failed).await;
    assert!(why.contains("binary"), "{why}");
    // It is refused by its length, and the server stops reading there.
    let _ = tab
        .socket
        .send(Message::text("x".repeat(HARD_LIMIT + 1)))
        .await;
    let (what, _) = tab.until(failed).await;
    assert_eq!(what, "frame");
    assert!(tab.next().await.is_none());
    assert!(
        matches!(bench.state().await, BuildState::Done { .. }),
        "nobody else is harmed"
    );
}

/// What a closed tab had asked must not stand before the questions of the others, and one tab
/// cannot fill the queue without end.
#[tokio::test]
async fn the_questions_of_a_tab_have_a_limit_and_go_with_it() {
    use crate::serve::http::MOST_QUESTIONS;
    let bench = Bench::new().await;
    bench.show().await;
    let gate = bench.pause_point("gate");
    bench.query("answer meet gate");
    let mut greedy = Browser::connect(&bench).await;
    let most = MOST_QUESTIONS as u64;
    let ask = |request| ClientMsg::Query {
        request,
        generation: 1,
        query: measure(),
    };
    let answer = |msg| match msg {
        ServerMsg::Answer { request, result } => Some((request, result)),
        _ => None,
    };
    for request in 0..=most {
        greedy.say(&ask(request)).await;
    }
    // Only the one too many is answered, at once: the child is still at the first.
    let held = gate.reached().await;
    match greedy.until(answer).await {
        (request, Err(QueryError::Kernel { why })) => {
            assert!(request == most && why.contains("1000 questions"), "{why}");
        }
        other => panic!("{other:?}"),
    }
    held.release();
    assert!(matches!(greedy.until(answer).await, (0, Ok(_))));
    greedy.say(&ask(most + 1)).await;
    let held = gate.reached().await;

    bench.query("read -r line; echo \"$line\" >> \"$here/heard\"; \
                 echo '{\"request\":1,\"missing\":[],\"result\":{\"Ok\":{\"answer\":\"measure\",\"distance\":7}}}'; \
                 cat > /dev/null");
    drop(greedy);
    let mut other = Browser::connect(&bench).await;
    other.say(&ask(1)).await;
    match other.until(answer).await {
        (1, Ok(Answer::Measure(m))) => assert_eq!(m.distance, Some(7.0)),
        other => panic!("{other:?}"),
    }
    assert_eq!(bench.read("heard").lines().count(), 1);
    drop(held);
}

#[tokio::test]
async fn another_protocol_version_gets_only_the_hello() {
    let bench = Bench::new().await;
    let mut tab = Browser::silent(&bench).await;
    tab.say(&ClientMsg::Hello {
        proto: PROTO_VERSION + 1,
        holds: vec![],
    })
    .await;
    match tab.next().await {
        Some(Got::Msg(ServerMsg::Hello { proto, .. })) => assert_eq!(proto, PROTO_VERSION),
        other => panic!("{other:?}"),
    }
    assert!(tab.next().await.is_none());
}

#[tokio::test]
async fn the_end_of_the_session_is_the_last_thing_a_tab_hears() {
    let bench = Bench::new().await;
    let mut tab = Browser::connect(&bench).await;
    tab.greeting().await;
    soon(bench.session.shutdown()).await;
    match tab.next().await {
        Some(Got::Msg(ServerMsg::Agent { link })) => assert_eq!(link, AgentLink::Ended),
        other => panic!("{other:?}"),
    }
    assert!(tab.next().await.is_none());
}

/// An id is good for one build, the layout for all that follow: the thing stays hidden when its
/// number has changed, and another thing does not take its place.
#[tokio::test]
async fn what_an_id_named_stays_hidden_in_later_builds() {
    let bench = Bench::new().await;
    let parts = |names: &[&str]| {
        let mut scene = scene("parts");
        for name in names {
            scene.nodes.push(node(None, NodeRole::Part, name, 5));
        }
        encode_scene(&scene).unwrap()
    };
    let hide = |id: &str| LayoutRequest {
        hide: vec![id.into()],
        ..LayoutRequest::default()
    };
    bench.put("scene.bin", &parts(&["lid", "box"]));
    bench.show().await;
    let result = bench.session.set_layout(hide("node:1@1")).await.unwrap();
    assert_eq!(result.layout.unwrap().hidden, [1]);
    assert!(result.unknown.is_empty());

    bench.put("scene.bin", &parts(&["box", "foot", "lid"]));
    assert!(bench.show().await.unknown.is_empty());
    let mut tab = Browser::connect(&bench).await;
    let layout = tab.until(|msg| match msg {
        ServerMsg::Layout(layout) => Some(layout),
        _ => None,
    });
    assert_eq!(layout.await.hidden, [3]);

    // The thing is gone, so its id stands for nothing; and an old id never did.
    bench.put("scene.bin", &parts(&["box"]));
    assert_eq!(bench.show().await.unknown, ["node:1@1"]);
    for old in ["node:1@1", "node:1@7", "node:9@3", "edge:0@3"] {
        let result = bench.session.set_layout(hide(old)).await.unwrap();
        assert_eq!(result.unknown, [old]);
    }
}

#[tokio::test]
async fn a_layout_is_resolved_again_for_every_scene() {
    let bench = Bench::new().await;
    let camera = CameraRequest::Named {
        view: NamedView::Top,
        fit: vec!["bore".into()],
    };
    let request = LayoutRequest {
        camera: Some(camera),
        hide: vec!["lid".into()],
        highlight: vec!["design.datum:7".into()],
        color_by: ColorBy::Feature,
        section: None,
        apart: None,
    };
    let result = bench.session.set_layout(request).await.unwrap();
    assert!(result.layout.is_none());
    let mut tab = Browser::connect(&bench).await;

    let two = |order: [(&str, u32); 2]| {
        let mut scene = scene("two");
        for (name, line) in order {
            scene.nodes.push(node(None, NodeRole::Part, name, line));
        }
        scene
            .nodes
            .push(node(Some(0), NodeRole::Feature, "bore", 7));
        scene
    };
    let layout = |msg| match msg {
        ServerMsg::Layout(layout) => Some(layout),
        _ => None,
    };
    bench.put(
        "scene.bin",
        &encode_scene(&two([("lid", 5), ("box", 6)])).unwrap(),
    );
    assert!(bench.show().await.unknown.is_empty());
    let first = tab.until(layout).await;
    assert_eq!(
        (first.generation, &first.hidden, &first.highlight),
        (1, &vec![1], &vec![3])
    );
    let named = CameraSpec::Named {
        name: NamedView::Top,
        fit: vec![3],
    };
    assert_eq!(first.camera, Some(named.clone()));

    // The nodes moved. The camera is the user's by now; only a new tab gets the agent's.
    bench.put(
        "scene.bin",
        &encode_scene(&two([("box", 5), ("lid", 6)])).unwrap(),
    );
    bench.show().await;
    let second = tab.until(layout).await;
    assert_eq!(
        (second.generation, &second.hidden, second.camera),
        (2, &vec![2], None)
    );
    let mut late = Browser::connect(&bench).await;
    let late = late.until(layout).await;
    assert_eq!(late.camera, Some(named));
    // Other nodes, but the same view, and a tab has to know that.
    assert_eq!(
        (second.request, late.request),
        (first.request, first.request)
    );

    bench.scene("without", &Summary::default());
    assert_eq!(
        bench.show().await.unknown,
        ["bore", "lid", "design.datum:7"]
    );
    let other = bench.session.set_layout(LayoutRequest::default()).await;
    assert!(other.unwrap().layout.unwrap().request != first.request);
}

/// What a name means: parts before steps of the same name, a line by what it makes (through a
/// helper too), and never both a thing and something inside it.
#[test]
fn names_and_lines_find_their_nodes() {
    use datum_view_proto::ChainStep;
    let at = |node: Node, file: &str, end_line: u32| {
        let mut source = node.source.clone().unwrap();
        source.file = file.into();
        source.end_line = end_line;
        Node {
            source: Some(source),
            ..node
        }
    };
    let mut bolt = at(
        node(Some(0), NodeRole::Feature, "bolt", 3),
        "lib/bolts.datum",
        3,
    );
    bolt.chain = vec![ChainStep::Call {
        function: "bolt_row".into(),
        at: SourceRef {
            file: "arm/kopf.datum".into(),
            line: 12,
            ..SourceRef::default()
        },
    }];
    let mut scene = scene("names");
    scene.nodes = vec![
        at(node(None, NodeRole::Part, "kopf", 10), "arm/kopf.datum", 20),
        at(
            node(Some(0), NodeRole::Feature, "leg", 11),
            "arm/kopf.datum",
            15,
        ),
        at(
            node(Some(1), NodeRole::Feature, "bore", 11),
            "arm/kopf.datum",
            11,
        ),
        bolt,
        at(node(None, NodeRole::Part, "leg", 30), "arm/kopf.datum", 30),
    ];
    for (name, found) in [
        ("leg", &[4][..]),
        ("bore", &[2]),
        ("kopf.datum:11", &[1]),
        ("arm/kopf.datum:12", &[3]),
        ("bolts.datum:3", &[3]),
        ("kopf.datum:14", &[1]),
        ("kopf.datum:19", &[0]),
        ("kopf.datum:25", &[]),
        ("opf.datum:11", &[]),
        ("nothing", &[]),
    ] {
        assert_eq!(select(name, &scene), found, "{name}");
    }
}

/// One plain HTTP request: the head of the answer in lower case, and its body as sent.
async fn get(bench: &Bench, path: &str, headers: &str) -> (String, Vec<u8>) {
    let mut socket = tokio::net::TcpStream::connect(bench.session.address())
        .await
        .unwrap();
    let ask = format!("GET {path} HTTP/1.1\r\nHost: x\r\nConnection: close\r\n{headers}\r\n");
    socket.write_all(ask.as_bytes()).await.unwrap();
    let mut answer = Vec::new();
    soon(socket.read_to_end(&mut answer)).await.unwrap();
    let end = answer.windows(4).position(|w| w == b"\r\n\r\n").unwrap();
    let body = answer.split_off(end + 4);
    (String::from_utf8(answer).unwrap().to_lowercase(), body)
}

#[tokio::test]
async fn the_page_is_served_and_nothing_else() {
    let bench = Bench::new().await;
    let (head, body) = get(&bench, "/", "").await;
    assert!(
        head.starts_with("http/1.1 200") && head.contains("text/html"),
        "{head}"
    );
    assert_eq!(body, crate::web_assets::asset("").unwrap().1);
    let (head, _) = get(&bench, "/../Cargo.toml", "").await;
    assert!(head.starts_with("http/1.1 404"), "{head}");
}

/// After an update of datum the browser must not run the viewer it kept.
#[tokio::test]
async fn a_kept_file_is_used_only_while_it_is_the_same() {
    let bench = Bench::new().await;
    let (head, _) = get(&bench, "/datum_view.js", "").await;
    assert!(head.contains("cache-control: no-cache"), "{head}");
    let etag = head.lines().find_map(|l| l.strip_prefix("etag: ")).unwrap();
    for known in [etag.to_string(), format!("\"old\", W/{etag}")] {
        let known = format!("If-None-Match: {known}\r\n");
        let (head, body) = get(&bench, "/datum_view.js", &known).await;
        assert!(
            head.starts_with("http/1.1 304") && body.is_empty(),
            "{head}"
        );
    }
    let (head, _) = get(&bench, "/datum_view.js", "If-None-Match: \"old\"\r\n").await;
    assert!(head.starts_with("http/1.1 200"), "{head}");
}

#[tokio::test]
async fn the_module_is_compressed_for_browsers_that_take_it() {
    let bench = Bench::new().await;
    let module = crate::web_assets::asset("datum_view_bg.wasm").unwrap().1;
    let path = "/datum_view_bg.wasm";
    let gzip = "Accept-Encoding: deflate, gzip;q=0.8\r\n";
    let (head, body) = get(&bench, path, gzip).await;
    assert!(head.contains("content-encoding: gzip"), "{head}");
    assert!(head.contains("application/wasm") && body.len() < module.len() / 2);
    let mut plain = Vec::new();
    std::io::Read::read_to_end(&mut flate2::read::GzDecoder::new(&body[..]), &mut plain).unwrap();
    assert!(plain == module);
    for refuses in ["", "Accept-Encoding: gzip;q=0, br\r\n"] {
        let (head, body) = get(&bench, path, refuses).await;
        assert!(
            !head.contains("content-encoding") && body == module,
            "{head}"
        );
    }
}

// Value: protects=the rows a tab gets say how many of ITS changes they have, after the build for
// them was announced, and a drag in one tab reaches the other; fails_when=the count is shared, or
// comes before "building", so that a page takes the old picture for the new one; why_new=new
// field; seam=real sockets, fake child; no_claim=what the page does with it (parameters.rs there)
#[tokio::test]
async fn each_tab_hears_which_of_its_changes_the_rows_have() {
    let bench = Bench::new().await;
    bench.open_panel(BTreeMap::new()).await.unwrap();
    bench.show().await;
    let mut one = Browser::connect(&bench).await;
    one.greeting().await;
    let mut two = Browser::connect(&bench).await;
    two.greeting().await;
    let point = bench.pause_point("point");
    bench.build("meet point; good");
    let change = |w: &str, live| ClientMsg::SetParams {
        pins: pins(&[("w", w)]),
        live,
        edited: None,
    };
    one.say(&change("30mm", true)).await;
    let mut building = false;
    let heard = one
        .until(|msg| match msg {
            ServerMsg::Build(b) => {
                building = matches!(b.state, BuildState::Running { .. });
                None
            }
            ServerMsg::Params { params: Some(p) } => Some(p.heard),
            _ => None,
        })
        .await;
    assert_eq!((heard, building), (1, true));
    let rows = |msg| match msg {
        ServerMsg::Params { params: Some(p) } => {
            let w = p.rows.into_iter().find(|r| r.name == "w")?;
            Some((p.heard, w.pin?))
        }
        _ => None,
    };
    assert_eq!(two.until(rows).await, (0, "30mm".to_string()));
    two.say(&change("31mm", true)).await;
    assert_eq!(two.until(rows).await, (1, "31mm".to_string()));
    assert_eq!(one.until(rows).await, (1, "31mm".to_string()));
    let held = point.reached().await;
    bench.build("good");
    held.release();
    one.until(|msg| match msg {
        ServerMsg::Build(b) if matches!(b.state, BuildState::Done { .. }) => Some(()),
        _ => None,
    })
    .await;
}
