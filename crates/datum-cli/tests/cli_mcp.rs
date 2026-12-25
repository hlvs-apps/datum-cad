//! `datum mcp` as an agent's client runs it: the real binary over stdio, spoken to by an MCP
//! client, with a browser tab on its socket. Most tests build with the stand-in child of the
//! viewer server (`fixtures/fake_datum.sh`), so they need no kernel; one uses the real one.
#![cfg(unix)]

#[path = "cli_mcp/apart.rs"]
mod apart;
#[path = "../../datum-view/examples/viewport/demo.rs"]
mod demo;
#[path = "../src/mcp/sample.rs"]
mod sample;

use std::future::Future;
use std::path::{Path, PathBuf};
use std::pin::Pin;
use std::process::Stdio;
use std::sync::{Arc, Mutex};
use std::task::{Context, Poll};
use std::time::Duration;

// The viewer's own camera, to say where a point of the model is in the user's view.
use datum_render::camera;
use datum_view_proto::{
    encode_scene, AgentLink, Arrived, Assembler, BuildState, BuildStatus, ClientMsg, MessageRecord,
    MessageState, PickContext, Scene, ServerMsg, ViewState, ViewerMessage, PROTO_VERSION,
};
use datum_view_proto::{
    MeasureContext, MeasureKind, MeasuredEnd, Measurement, PickScope, PickedNode, SnapKind,
};
#[cfg(feature = "occt")]
use datum_view_proto::{SectionPlane, Surface};
use futures_util::{SinkExt, StreamExt};
use rmcp::model::{
    CallToolRequest, CallToolRequestParams, CallToolResult, ClientCapabilities, ClientConfig,
    ClientRequest, CustomNotification, Implementation,
};
use rmcp::service::{NotificationContext, Peer, PeerRequestOptions, RoleClient, RunningService};
use rmcp::{ClientHandler, ServiceExt};
use serde_json::{json, Map, Value};
use tokio::io::{AsyncBufReadExt, AsyncRead, AsyncWriteExt, BufReader, ReadBuf};
use tokio::process::{Child, ChildStdin, ChildStdout, Command};
use tokio::sync::mpsc;
use tokio_tungstenite::tungstenite::protocol::WebSocketConfig;
use tokio_tungstenite::tungstenite::Message;

const CHANNEL: &str = "claude/channel";

/// Fail instead of hanging when something never comes.
async fn soon<T>(what: impl Future<Output = T>) -> T {
    tokio::time::timeout(Duration::from_secs(120), what)
        .await
        .expect("it never came")
}

// ---------------------------------------------------------------------------
// The agent's side
// ---------------------------------------------------------------------------

/// Everything the server wrote to stdout.
#[derive(Clone, Default)]
struct Tape(Arc<Mutex<Vec<u8>>>);

struct Taped(ChildStdout, Tape);

impl AsyncRead for Taped {
    fn poll_read(
        mut self: Pin<&mut Self>,
        cx: &mut Context<'_>,
        buf: &mut ReadBuf<'_>,
    ) -> Poll<std::io::Result<()>> {
        let before = buf.filled().len();
        let polled = Pin::new(&mut self.0).poll_read(cx, buf);
        self.1
             .0
            .lock()
            .unwrap()
            .extend_from_slice(&buf.filled()[before..]);
        polled
    }
}

/// An MCP client that keeps the channel events it gets.
struct Client {
    info: ClientConfig,
    events: mpsc::UnboundedSender<Value>,
}

impl ClientHandler for Client {
    fn get_info(&self) -> ClientConfig {
        self.info.clone()
    }

    async fn on_custom_notification(
        &self,
        notification: CustomNotification,
        _context: NotificationContext<RoleClient>,
    ) {
        assert_eq!(notification.method, "notifications/claude/channel");
        let _ = self.events.send(notification.params.unwrap_or_default());
    }
}

struct Agent {
    service: RunningService<RoleClient, Client>,
    server: Child,
    events: mpsc::UnboundedReceiver<Value>,
    tape: Tape,
    dir: tempfile::TempDir,
}

/// A folder with its own project file, so one further up is not looked for.
fn folder() -> tempfile::TempDir {
    let dir = tempfile::tempdir_in(env!("CARGO_TARGET_TMPDIR")).unwrap();
    std::fs::write(dir.path().join("datum.toml"), "").unwrap();
    dir
}

fn spawn(dir: &Path, fake: bool, options: &[&str]) -> Child {
    // Where the server keeps its files, to see that it leaves none.
    std::fs::create_dir_all(dir.join("tmp")).unwrap();
    let mut command = Command::new(env!("CARGO_BIN_EXE_datum"));
    command.arg("mcp").args(options);
    if fake {
        let exe = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/fake_datum.sh");
        command.arg("--datum-exe").arg(exe);
    }
    command
        .current_dir(dir)
        .env("XDG_STATE_HOME", dir.join("state"))
        .env("TMPDIR", dir.join("tmp"))
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::null())
        .kill_on_drop(true)
        .spawn()
        .unwrap()
}

/// What the server wrote into its log.
fn log(dir: &Path) -> String {
    let mut logs = std::fs::read_dir(dir.join("state/datum")).unwrap();
    std::fs::read_to_string(logs.next().unwrap().unwrap().path()).unwrap()
}

/// What the server has in its temporary folder.
fn files_left(dir: &Path) -> usize {
    std::fs::read_dir(dir.join("tmp")).unwrap().count()
}

impl Agent {
    async fn new() -> Self {
        Self::with(true, false).await
    }

    /// `fake`: build with the stand-in child. `channels`: the client says it takes channel
    /// events.
    async fn with(fake: bool, channels: bool) -> Self {
        Self::started(fake, channels, &[]).await
    }

    /// `options`: more arguments of `datum mcp`.
    async fn started(fake: bool, channels: bool, options: &[&str]) -> Self {
        let dir = folder();
        let mut server = spawn(dir.path(), fake, options);
        let tape = Tape::default();
        let input = Taped(server.stdout.take().unwrap(), tape.clone());
        let (events, received) = mpsc::unbounded_channel();
        let mut capabilities = ClientCapabilities::default();
        if channels {
            capabilities.experimental = Some([(CHANNEL.to_string(), Map::new())].into());
        }
        let client = Client {
            info: ClientConfig::new(capabilities, Implementation::new("test-agent", "1")),
            events,
        };
        let service = soon(client.serve((input, server.stdin.take().unwrap())))
            .await
            .unwrap();
        let agent = Agent {
            service,
            server,
            events: received,
            tape,
            dir,
        };
        agent.scene(&sample::scene());
        agent.build("good");
        agent.put("plate.datum", "fn main() {}\n");
        agent
    }

    fn put(&self, name: &str, text: impl AsRef<[u8]>) {
        std::fs::write(self.dir.path().join(name), text).unwrap();
    }

    /// What the next build child does (`fixtures/fake_datum.sh`).
    fn build(&self, script: &str) {
        self.put("build.sh", script);
    }

    /// What the next `good` build makes.
    fn scene(&self, scene: &Scene) {
        self.put("scene.bin", encode_scene(scene).unwrap());
        self.put(
            "summary.json",
            json!({"triangles": 12, "faces": 2, "faces_exact": 2, "empty": false, "warnings": []})
                .to_string(),
        );
    }

    fn design(&self) -> PathBuf {
        self.dir.path().join("plate.datum")
    }

    async fn call(&self, tool: &'static str, args: Value) -> CallToolResult {
        soon(call(self.service.peer().clone(), tool, args)).await
    }

    /// Call a tool that must work; its text and data.
    async fn ok(&self, tool: &'static str, args: Value) -> (String, Value) {
        let result = self.call(tool, args).await;
        let text = text(&result);
        assert_ne!(result.is_error, Some(true), "{tool}: {text}");
        let data = result.structured_content.unwrap();
        assert_eq!(
            data["summary"], text,
            "clients show one or the other, so both must say it all"
        );
        (text, data)
    }

    /// Call a tool that must refuse; what it says.
    async fn refused(&self, tool: &'static str, args: Value) -> String {
        let result = self.call(tool, args).await;
        let text = text(&result);
        assert_eq!(result.is_error, Some(true), "{tool}: {text}");
        text
    }

    /// Open the design and a browser tab on it, and take the tab to the first scene.
    async fn open(&self) -> (Tab, Value) {
        let (_, data) = self.ok("open", json!({"design": self.design()})).await;
        let mut tab = Tab::connect(data["url"].as_str().unwrap()).await;
        tab.scene().await;
        (tab, data)
    }

    async fn event(&mut self) -> Value {
        soon(self.events.recv()).await.unwrap()
    }

    /// Whether an answer says it is about older source, and what it says first.
    async fn stale(&self) -> (bool, String) {
        let (said, data) = self.ok("measure", json!({"a": "plate"})).await;
        let first = said.lines().next().unwrap().to_string();
        assert_eq!(data["stale"], first.starts_with("STALE"), "{said}");
        (data["stale"] == true, first)
    }

    fn files_left(&self) -> usize {
        files_left(self.dir.path())
    }

    /// End the connection as a client does and check what went over it.
    async fn close(mut self) {
        self.service.cancel().await.unwrap();
        let ended = soon(self.server.wait()).await.unwrap();
        assert!(ended.success(), "{ended}");
        assert_eq!(files_left(self.dir.path()), 0);
        let tape = self.tape.0.lock().unwrap().clone();
        for line in String::from_utf8(tape).unwrap().lines() {
            let frame: Value = serde_json::from_str(line)
                .unwrap_or_else(|_| panic!("not a protocol frame on stdout: {line}"));
            assert_eq!(frame["jsonrpc"], "2.0", "{line}");
        }
    }
}

async fn call(peer: Peer<RoleClient>, tool: &'static str, args: Value) -> CallToolResult {
    peer.call_tool(params(tool, args)).await.unwrap()
}

fn params(tool: &'static str, args: Value) -> CallToolRequestParams {
    let Value::Object(args) = args else {
        panic!("arguments are an object")
    };
    CallToolRequestParams::new(tool).with_arguments(args)
}

fn text(result: &CallToolResult) -> String {
    result.content[0].as_text().unwrap().text.clone()
}

// ---------------------------------------------------------------------------
// The user's side
// ---------------------------------------------------------------------------

struct Tab {
    socket: tokio_tungstenite::WebSocketStream<
        tokio_tungstenite::MaybeTlsStream<tokio::net::TcpStream>,
    >,
    scenes: Assembler,
}

impl Tab {
    async fn connect(url: &str) -> Self {
        let url = format!("{}ws", url.replace("http://", "ws://"));
        // A body is one frame, however big.
        let config = WebSocketConfig::default()
            .max_frame_size(None)
            .max_message_size(None);
        let connect = tokio_tungstenite::connect_async_with_config(url, Some(config), false);
        let mut tab = Tab {
            socket: soon(connect).await.unwrap().0,
            scenes: Assembler::default(),
        };
        tab.say(&ClientMsg::Hello {
            proto: PROTO_VERSION,
            holds: vec![],
        })
        .await;
        tab
    }

    async fn say(&mut self, msg: &ClientMsg) {
        let text = serde_json::to_string(msg).unwrap();
        soon(self.socket.send(Message::text(text))).await.unwrap();
    }

    async fn send(&mut self, client_id: &str, text: &str, picks: Vec<PickContext>) {
        let view = ViewState {
            hidden: vec!["lid".into()],
            ..ViewState::default()
        };
        self.send_from(client_id, text, picks, view).await;
    }

    async fn send_from(
        &mut self,
        client_id: &str,
        text: &str,
        picks: Vec<PickContext>,
        view: ViewState,
    ) {
        self.say(&ClientMsg::Send(ViewerMessage {
            client_id: client_id.into(),
            text: text.into(),
            picks,
            measurements: vec![],
            parameters: vec![],
            view,
        }))
        .await;
    }

    /// The user tries these values and lets go; the build that has them.
    async fn tries(&mut self, pins: &[(&str, &str)]) -> BuildStatus {
        let pins: std::collections::BTreeMap<_, _> = (pins.iter())
            .map(|(name, value)| (name.to_string(), value.to_string()))
            .collect();
        let count = pins.len();
        self.say(&ClientMsg::SetParams {
            pins,
            live: false,
            edited: None,
        })
        .await;
        self.until(|m| match m {
            ServerMsg::Build(b)
                if !matches!(b.state, BuildState::Running { .. }) && b.tried.len() == count =>
            {
                Some(b)
            }
            _ => None,
        })
        .await
    }

    /// As [`Self::tries`], and they do not build.
    async fn tries_in_vain(&mut self, name: &str, value: &str) {
        self.say(&ClientMsg::SetParams {
            pins: [(name.to_string(), value.to_string())].into(),
            live: false,
            edited: None,
        })
        .await;
        let rejected = |b: &BuildStatus| matches!(b.state, BuildState::Rejected { .. });
        self.until(|m| match m {
            ServerMsg::Build(b) => rejected(&b).then_some(()),
            _ => None,
        })
        .await;
    }

    /// "Send to agent": what the panel holds, as the page puts it together from its rows.
    async fn asks_for_what_it_tries(&mut self, client_id: &str, status: &BuildStatus) {
        self.say(&ClientMsg::Send(ViewerMessage {
            client_id: client_id.into(),
            text: String::new(),
            picks: vec![],
            measurements: vec![],
            parameters: status.tried.clone(),
            view: ViewState {
                generation: status.generation,
                ..ViewState::default()
            },
        }))
        .await;
    }

    /// The next frame: a message, or a scene that is complete with it.
    async fn next(&mut self) -> Result<ServerMsg, Option<Arc<Scene>>> {
        match soon(self.socket.next()).await.unwrap().unwrap() {
            Message::Text(text) => Ok(serde_json::from_str(&text).unwrap()),
            Message::Binary(bytes) => Err(match self.scenes.take(bytes.to_vec()).unwrap() {
                Some(Arrived::Scene(scene)) => Some(scene),
                _ => None,
            }),
            _ => Err(None),
        }
    }

    async fn scene(&mut self) -> Scene {
        loop {
            if let Err(Some(scene)) = self.next().await {
                return (*scene).clone();
            }
        }
    }

    /// Skip to the first message `wanted` takes.
    async fn until<T>(&mut self, mut wanted: impl FnMut(ServerMsg) -> Option<T>) -> T {
        loop {
            if let Ok(msg) = self.next().await {
                if let Some(found) = wanted(msg) {
                    return found;
                }
            }
        }
    }

    async fn link(&mut self, wanted: AgentLink) {
        self.until(|m| matches!(m, ServerMsg::Agent { link } if link == wanted).then_some(()))
            .await;
    }

    /// Wait for the end of build `generation`.
    async fn built(&mut self, generation: u64) -> BuildState {
        self.until(|m| match m {
            ServerMsg::Build(b)
                if b.generation == generation && !matches!(b.state, BuildState::Running { .. }) =>
            {
                Some(b.state)
            }
            _ => None,
        })
        .await
    }

    async fn message(&mut self, state: MessageState) -> MessageRecord {
        self.until(|m| match m {
            ServerMsg::Message(record) if record.state == state => Some(record),
            _ => None,
        })
        .await
    }
}

/// A click into the second bore, on build `generation`.
fn pick(generation: u64) -> PickContext {
    PickContext {
        generation,
        ..sample::pick()
    }
}

/// The user's view, with everything of `scene` in it.
fn seen_from(scene: &Scene, from: [f64; 3], size: [f64; 2], perspective: bool) -> ViewState {
    let mut view = camera::View {
        perspective,
        ..camera::View::default()
    }
    .looking_from(from);
    let corners: Vec<_> = (scene.mesh.positions.iter())
        .map(|p| p.map(f64::from))
        .collect();
    view.frame(&corners, size, Default::default());
    ViewState {
        generation: scene.generation,
        camera: Some(view.to_camera()),
        size,
        ..ViewState::default()
    }
}

/// Where the user saw `p`, in points of their view.
fn on_screen(view: &ViewState, p: [f64; 3]) -> [f64; 2] {
    let camera = camera::View::from_camera(&view.camera.unwrap()).unwrap();
    camera.project(p, view.size).unwrap()
}

/// A click on `face` of `scene` at `point`, in `view`.
fn click_on(scene: &Scene, face: u32, point: [f64; 3], view: &ViewState) -> PickContext {
    let f = &scene.faces[face as usize];
    let path = scene.path(f.node).into_iter().map(|i| {
        let n = scene.nodes[i as usize].clone();
        PickedNode {
            role: n.role,
            name: n.name,
            kind: n.kind,
            source: n.source,
            chain: n.chain,
            copy: n.copy,
            bbox: n.bbox,
        }
    });
    PickContext {
        generation: scene.generation,
        scope: PickScope::Feature,
        path: path.collect(),
        face: Some(f.clone()),
        point: Some(point),
        node: f.node,
        face_index: Some(face),
        view: Some(view.clone()),
    }
}

/// One picture of a `user_view` answer.
struct Picture {
    /// What stands before it.
    said: String,
    size: [usize; 2],
    rgb: Vec<u8>,
}

impl Picture {
    /// The colour at a pixel, by its name in the legend; `white`, `black` or `?` else.
    fn at(&self, [x, y]: [usize; 2]) -> String {
        let i = (y * self.size[0] + x) * 3;
        let hex = match &self.rgb[i..i + 3] {
            [r, g, b] => format!("#{r:02x}{g:02x}{b:02x}"),
            _ => unreachable!(),
        };
        // `  light yellow (#fff470)  body in plate …`
        let shown = format!(" ({hex})");
        let known = self.said.lines().find_map(|l| l.split_once(&shown));
        match (known, hex.as_str()) {
            (Some((color, _)), _) => color.trim().to_string(),
            (None, "#ffffff") => "white".to_string(),
            (None, "#000000") => "black".to_string(),
            _ => "?".to_string(),
        }
    }

    /// The colour where the user saw `p`.
    fn at_point(&self, view: &ViewState, p: [f64; 3]) -> String {
        let scale = 1500.0 / view.size[0].max(view.size[1]);
        self.at(on_screen(view, p).map(|x| (x * scale) as usize))
    }
}

/// The pictures of an answer: text, image, text, image, …, data.
fn pictures(result: &CallToolResult) -> Vec<Picture> {
    use base64::Engine;
    use std::io::Read;
    let said = text(result);
    assert_ne!(result.is_error, Some(true), "{said}");
    assert!(
        result.structured_content.is_none(),
        "clients would drop the pictures"
    );
    let (data, content) = result.content[1..].split_last().unwrap();
    let data: Value = serde_json::from_str(&data.as_text().unwrap().text).unwrap();
    let described = data["pictures"].as_array().unwrap();
    assert_eq!(content.len(), 2 * described.len());
    (content.chunks(2).zip(described))
        .map(|(pair, facts)| {
            let image = pair[1].as_image().unwrap();
            assert_eq!(image.mime_type, "image/png");
            let png = base64::engine::general_purpose::STANDARD
                .decode(&image.data)
                .unwrap();
            let word = |i: usize| u32::from_be_bytes(png[i..i + 4].try_into().unwrap()) as usize;
            let (w, h) = (word(16), word(20));
            // One data chunk, right after the header.
            let packed = &png[41..41 + word(33)];
            let mut raw = Vec::new();
            flate2::read::ZlibDecoder::new(packed)
                .read_to_end(&mut raw)
                .unwrap();
            assert_eq!(raw.len(), h * (1 + 3 * w));
            assert_eq!(facts["size"], json!([w, h]));
            Picture {
                said: pair[0].as_text().unwrap().text.clone(),
                size: [w, h],
                rgb: raw
                    .chunks(1 + 3 * w)
                    .flat_map(|row| row[1..].to_vec())
                    .collect(),
            }
        })
        .collect()
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[tokio::test(flavor = "multi_thread")]
async fn the_whole_loop_from_open_to_the_answer_under_the_message() {
    let agent = Agent::new().await;
    let (said, data) = agent.ok("open", json!({"design": agent.design()})).await;
    let url = data["url"].as_str().unwrap();
    assert!(said.starts_with("OK: build 1 of plate.datum"), "{said}");
    assert!(
        said.contains(&format!("Give the user this link: {url}")),
        "{said}"
    );
    assert_eq!(data["messages_arrive"], "inbox");
    let names: Vec<&Value> = data["parts"]
        .as_array()
        .unwrap()
        .iter()
        .map(|p| &p["name"])
        .collect();
    assert_eq!(names, ["plate", "lid"]);

    let mut tab = Tab::connect(url).await;
    assert_eq!(tab.scene().await.generation, 1);

    // The agent waits, and the user sees that somebody listens.
    let peer = agent.service.peer().clone();
    let waiting = tokio::spawn(call(peer, "inbox", json!({"wait_seconds": 100})));
    tab.link(AgentLink::Polling).await;
    tab.send("a", "make this 2 mm bigger", vec![pick(1)]).await;
    let got = soon(waiting).await.unwrap();
    let said = text(&got);
    for needed in [
        "MESSAGE 1 from the user: \"make this 2 mm bigger\"",
        "construction step bore_hole, in part plate",
        "breadcrumb: tower > plate > plate > bore_hole",
        "source: plate.datum:42:12  `bore_hole(body, 6mm, axis)`",
        "bolt_hole, called from plate.datum:88, pass i = 1",
        "bore wall Ø6 mm, axis along Z through (20, 0, 0)",
        "clicked at: (23, 0, 5)",
        "build: 1 (the one on screen)",
        "The user's view: hidden: lid",
    ] {
        assert!(said.contains(needed), "`{needed}` is missing in:\n{said}");
    }
    let message = &got.structured_content.unwrap()["messages"][0];
    assert_eq!(message["message_id"], 1);
    assert_eq!(message["picks"][0]["source"]["line"], 42);
    assert_eq!(message["stale"], false);
    tab.message(MessageState::Delivered).await;

    // Once is enough.
    let (said, _) = agent.ok("inbox", json!({"wait_seconds": 0})).await;
    assert!(said.starts_with("No new message"), "{said}");

    let (said, _) = agent.ok("show", json!({})).await;
    assert!(said.starts_with("OK: build 2"), "{said}");
    agent
        .ok(
            "reply",
            json!({"message_id": 1, "text": "The bore is 8 mm now."}),
        )
        .await;
    let answered = tab.message(MessageState::Answered).await;
    assert_eq!(answered.replies, ["The bore is 8 mm now."]);

    // A click on the build before says that it is old.
    tab.send("b", "and this?", vec![pick(1)]).await;
    let (said, data) = agent.ok("inbox", json!({"wait_seconds": 100})).await;
    assert!(said.contains("STALE: the scene is now build 2"), "{said}");
    assert_eq!(data["messages"][0]["stale"], true);

    let why = agent
        .refused("reply", json!({"message_id": 9, "text": "?"}))
        .await;
    assert!(why.contains("Still without an answer: 2"), "{why}");
    agent.close().await;
}

#[tokio::test(flavor = "multi_thread")]
async fn without_a_design_every_tool_says_to_open_one() {
    let agent = Agent::new().await;
    for (tool, args) in [
        ("show", json!({})),
        ("layout", json!({"hide": ["lid"]})),
        ("inbox", json!({})),
        ("reply", json!({"message_id": 1, "text": "done"})),
        ("user_view", json!({"message_id": 1})),
        ("lookup", json!({"point": [0, 0, 0]})),
        ("measure", json!({"a": "plate"})),
        ("section", json!({"plane": "z=1"})),
        ("render", json!({})),
    ] {
        let why = agent.refused(tool, args).await;
        assert!(why.contains("Call open("), "{tool}: {why}");
    }
    let why = agent.refused("open", json!({"design": "nope.datum"})).await;
    assert!(why.contains("there is no /"), "{why}");
    let why = agent
        .refused("open", json!({"desing": "plate.datum"}))
        .await;
    assert!(why.contains("desing") && why.contains("design"), "{why}");
    let why = agent.refused("rotate", json!({})).await;
    assert!(why.contains("open, show, layout"), "{why}");
    // Arguments that contradict each other are refused before anything else, by `open` too.
    let camera = json!({"eye": [9, 9, 9], "target": [0, 0, 0], "up": [0, 0, 1], "height": 20});
    for (layout, said) in [
        (
            json!({"hide": ["lid"], "only": ["plate"]}),
            "`hide` or `only`",
        ),
        (
            json!({"camera": camera, "view": "top"}),
            "`camera`, or `view`",
        ),
        (
            json!({"camera": camera, "frame": ["lid"]}),
            "`camera`, or `view`",
        ),
    ] {
        let open = json!({"design": agent.design(), "layout": layout});
        for (tool, args) in [("layout", layout), ("open", open)] {
            let why = agent.refused(tool, args).await;
            assert!(
                why.contains(said) && !why.contains("Call open("),
                "{tool}: {why}"
            );
        }
    }
    let why = agent.refused("inbox", json!({"wait_seconds": -1})).await;
    assert!(why.contains("wait_seconds must be 0 or more"), "{why}");
    // The connection has survived all of it.
    agent.open().await;
    agent.close().await;
}

#[tokio::test(flavor = "multi_thread")]
async fn a_name_that_does_not_exist_comes_back_with_the_closest() {
    let agent = Agent::new().await;
    agent.open().await;
    let why = agent.refused("measure", json!({"a": "plte"})).await;
    assert!(why.contains("Closest: plate"), "{why}");
    let why = agent
        .refused("layout", json!({"hide": ["lidd", "plate"], "view": "top"}))
        .await;
    assert!(why.contains("`lidd`: Closest: lid"), "{why}");
    // What is listed as done is what was found.
    assert!(why.contains("hidden: plate; camera moved"), "{why}");
    let why = agent
        .refused("layout", json!({"highlight": ["plate.datum:999:3"]}))
        .await;
    assert!(
        why.contains("`plate.datum:999`") && why.contains("nothing marked"),
        "{why}"
    );
    let why = agent.refused("layout", json!({"only": ["lidd"]})).await;
    assert!(why.contains("nothing was changed"), "{why}");
    // Ids of another build are refused, not taken for this one's.
    let why = agent.refused("measure", json!({"a": "face:0@7"})).await;
    assert!(why.contains("build 7") && why.contains("build 1"), "{why}");
    agent.close().await;
}

#[tokio::test(flavor = "multi_thread")]
async fn a_layout_reaches_the_tab() {
    let agent = Agent::new().await;
    let (mut tab, _) = agent.open().await;
    let (said, _) = agent
        .ok(
            "layout",
            json!({"only": ["plate"], "highlight": ["plate.datum:42:12"], "view": "front",
                   "section": "y=0"}),
        )
        .await;
    assert!(said.contains("only plate visible"), "{said}");
    let layout = tab
        .until(|m| match m {
            ServerMsg::Layout(l) if !l.hidden.is_empty() => Some(l),
            _ => None,
        })
        .await;
    // `lid` is node 5, the two bores of line 42 are nodes 3 and 4.
    assert_eq!(layout.hidden, [5]);
    assert_eq!(layout.highlight, [3, 4]);
    // What is between the front camera and the plane goes, so that the cut can be seen.
    assert_eq!(layout.section.unwrap().normal, [0.0, -1.0, 0.0]);
    agent.close().await;
}

#[tokio::test(flavor = "multi_thread")]
async fn a_layout_takes_the_ids_the_answers_give() {
    let agent = Agent::new().await;
    let (mut tab, _) = agent.open().await;
    let layout = json!({"hide": ["node:5@1"], "highlight": ["face:1@1"]});
    let (said, _) = agent.ok("layout", layout.clone()).await;
    assert!(said.contains("hidden: node:5@1 (lid)"), "{said}");
    assert!(said.contains("face:1@1 (the whole of bore_hole)"), "{said}");
    let sent = |m| match m {
        ServerMsg::Layout(l) => Some((l.hidden, l.highlight)),
        _ => None,
    };
    assert_eq!(tab.until(sent).await, (vec![5], vec![4]));

    agent.ok("show", json!({})).await;
    assert_eq!(tab.until(sent).await, (vec![5], vec![4]));
    let why = agent.refused("layout", layout).await;
    assert!(
        why.contains("from build 1, the scene is now build 2"),
        "{why}"
    );
    agent.close().await;
}

/// The design is open either way, and then the agent needs the errors and the link more than
/// the complaint about its layout.
#[tokio::test(flavor = "multi_thread")]
async fn a_layout_that_fits_nothing_costs_open_only_a_note() {
    let agent = Agent::new().await;
    agent.build(
        r#"echo '[{"code":"E0100","error":true,"message":"bad","source":null,
            "rendered":"[E0100] bad"}]' > "$out/diagnostics.json"; exit 1"#,
    );
    let open = |layout: Value| json!({"design": agent.design(), "layout": layout});
    let said = agent
        .refused("open", open(json!({"only": ["plate"]})))
        .await;
    for needed in [
        "REJECTED",
        "[E0100] bad",
        "`only` needs a scene",
        "link: http://",
    ] {
        assert!(said.contains(needed), "`{needed}` is missing in:\n{said}");
    }
    agent.build("good");
    for layout in [json!({"only": ["plte"]}), json!({"hide": ["plte"]})] {
        let (said, data) = agent.ok("open", open(layout)).await;
        for needed in ["OK: build", "`plte`: Closest: plate", "link: http://"] {
            assert!(said.contains(needed), "`{needed}` is missing in:\n{said}");
        }
        assert!(data["parts"].is_array() && data["url"].is_string());
    }
    agent.close().await;
}

/// The viewer wrote the file itself, so it must never be what keeps the agent out.
#[tokio::test(flavor = "multi_thread")]
async fn a_saved_wrapper_does_not_lock_the_part_function() {
    let agent = Agent::new().await;
    let source = "fn main() { process fdm; emit plate(); }\n\
                  fn plate(w: Length = 20mm) -> Solid { return box(w, w, w); }\n";
    agent.put("plate.datum", source);
    let open = json!({"design": agent.design(), "function": "plate"});
    let (_, data) = agent.ok("open", open.clone()).await;
    let mut tab = Tab::connect(data["url"].as_str().unwrap()).await;
    let pins = [("w".to_string(), "30mm".to_string())].into();
    tab.say(&ClientMsg::SetParams {
        pins,
        live: false,
        edited: None,
    })
    .await;
    tab.built(2).await;
    tab.say(&ClientMsg::SaveParams).await;
    let saved = |m| match m {
        ServerMsg::ParamsSaved { path } => Some(path),
        ServerMsg::Failed { why, .. } => panic!("{why}"),
        _ => None,
    };
    let path = tab.until(saved).await;
    assert!(path.ends_with("/plate.gen.datum"), "{path}");

    agent.put("plate.datum", source.replace("w: L", "width: L"));
    let (said, _) = agent.ok("open", open.clone()).await;
    assert!(said.contains("dropped: w = 30mm"), "{said}");
    let told = tab
        .until(|m| match m {
            ServerMsg::Failed { why, .. } => Some(why),
            _ => None,
        })
        .await;
    assert!(told.contains("w = 30mm"), "{told}");

    // Two parts of one name are two files.
    std::fs::create_dir(agent.dir.path().join("lib")).unwrap();
    agent.put(
        "lib/lib.datum",
        "pub fn plate(h: Length = 5mm) -> Solid { return box(h, h, h); }\n",
    );
    agent.put("plate.datum", format!("import \"lib\";\n{source}"));
    let (_, data) = agent
        .ok(
            "open",
            json!({"design": agent.design(), "function": "lib::plate"}),
        )
        .await;
    let path = data["wrapper"].as_str().unwrap();
    assert!(path.ends_with("/lib-plate.gen.datum"), "{path}");

    // One the user wrote is still theirs, and `open` has no `-o` to send the agent to.
    agent.put("plate.gen.datum", "fn mine() {}\n");
    let why = agent.refused("open", open).await;
    assert!(
        // `-o` in backticks: the path in the message may hold "-o" (a worktree `fix-foo-operand`).
        why.contains("E0479") && why.contains("Rename or move it") && !why.contains("`-o`"),
        "{why}"
    );
    agent.close().await;
}

/// A design with a context, a number in a call and a formula.
const MACHINE: &str = "\
struct Cfg { wall: Length }
context c: Cfg = cfg();
fn cfg(tb: Length = 3mm) -> Cfg { return Cfg { wall: tb }; }
fn main() { process fdm; emit plate(30mm); }
fn plate(w: Length = 20mm, h: Length = w / 2) -> Solid {
    return bore_hole(cylinder(w, h + c.wall, datum_z()), 5mm, datum_z());
}
";

// Value: protects=the agent learns from every answer that the numbers are of tried values and
// which, gets the values it is to write with place, old and new value and the formula they replace,
// and hears at its next `show` which of them the source still lacks; fails_when=an answer about
// tried geometry looks like one about the source, or a value asked for is forgotten silently;
// why_new=whole designs had no parameters; seam=fake child, real server and reading of the source;
// no_claim=lookup, section, render and user_view (the real kernel test below)
#[tokio::test(flavor = "multi_thread")]
async fn values_the_user_tries_reach_the_agent_and_never_pass_for_the_source() {
    let agent = Agent::new().await;
    agent.put("query.sh", "answer");
    agent.put("plate.datum", MACHINE);
    let (said, data) = agent.ok("open", json!({"design": agent.design()})).await;
    assert!(said.starts_with("OK: build 1"), "{said}");
    assert!(said.contains("other values for 3 parameters"), "{said}");
    assert_eq!(
        (&data["parameters"], &data["tried"]),
        (&json!(3), &json!([]))
    );
    let mut tab = Tab::connect(data["url"].as_str().unwrap()).await;
    let (said, data) = agent.ok("measure", json!({"a": "plate"})).await;
    assert!(
        !said.contains("TRIED") && data["tried"] == json!([]),
        "{said}"
    );

    let status = tab.tries(&[("c.tb", "4mm"), ("plate.h", "9mm")]).await;
    let first = "TRIED VALUES: build 2 was made with values the user is trying in the parameter \
                 panel, not with the source's: ";
    let named = [
        "c.tb = 4mm (3mm in the source, plate.datum:3)",
        "plate.h = 9mm (15mm in the source, from the formula `w / 2`, plate.datum:5)",
    ];
    let (said, data) = agent.ok("measure", json!({"a": "plate"})).await;
    let line = said.lines().next().unwrap();
    assert!(line.starts_with(first), "{said}");
    assert!(named.iter().all(|n| line.contains(n)), "{said}");
    let of = |name: &str| {
        let all = data["tried"].as_array().unwrap();
        all.iter().find(|v| v["name"] == name).unwrap().clone()
    };
    assert_eq!(
        (&of("c.tb")["from"], &of("c.tb")["to"]),
        (&json!("3mm"), &json!("4mm"))
    );
    assert_eq!(of("c.tb")["source"]["line"], 3);
    assert_eq!(of("plate.h")["replaces_formula"], "w / 2");
    // The agent edits something and shows it while the user is trying: both are said.
    agent.put(
        "plate.datum",
        MACHINE.replace("5mm, datum_z", "6mm, datum_z"),
    );
    let (said, _) = agent.ok("measure", json!({"a": "plate"})).await;
    let mut lines = said.lines();
    assert!(lines.next().unwrap().starts_with("STALE"), "{said}");
    assert!(lines.next().unwrap().starts_with(first), "{said}");
    let (said, data) = agent.ok("show", json!({})).await;
    assert!(said.starts_with("TRIED VALUES: build 3"), "{said}");
    assert!(said.contains("\nOK: build 3"), "{said}");
    assert_eq!(data["tried"].as_array().unwrap().len(), 2);

    // "Send to agent".
    tab.asks_for_what_it_tries("a", &status).await;
    let (said, data) = agent.ok("inbox", json!({"wait_seconds": 100})).await;
    for needed in [
        "They tried these values in the parameter panel and want them in the source:",
        "1. plate.h: 9mm instead of 15mm\n     set at plate.datum:5:40  `w / 2`\n     that is a formula",
        "2. c.tb: 4mm instead of 3mm\n     set at plate.datum:3:21  `3mm`",
        "The lines are those of build 2.",
        "reply(message_id = 1",
    ] {
        assert!(said.contains(needed), "`{needed}` is missing in:\n{said}");
    }
    assert!(!said.contains("Nothing is selected"), "{said}");
    let values = data["messages"][0]["parameters"].as_array().unwrap();
    assert_eq!(values.len(), 2);

    // It writes one of the two.
    agent.put("plate.datum", MACHINE.replace("= 3mm", "= 4mm"));
    let (said, data) = agent.ok("show", json!({})).await;
    let missing = "NOT IN THE SOURCE: the user sent you plate.h = 9mm (the source has 15mm, \
                   plate.datum:5).";
    assert!(said.starts_with(missing), "{said}");
    assert!(
        said.contains("\nOK: build 4") && !said.contains("TRIED"),
        "{said}"
    );
    assert_eq!(data["not_in_the_source"][0]["wanted"], "9mm");
    assert_eq!(data["tried"], json!([]));
    let (said, _) = agent.ok("show", json!({})).await;
    assert!(said.starts_with("OK: build 5"), "said once: {said}");

    // With values that fail it is not the source that is to blame.
    tab.tries(&[("c.tb", "9mm")]).await;
    agent.build("echo '[]' > \"$out/diagnostics.json\"; exit 1");
    let said = agent.refused("show", json!({})).await;
    assert!(
        said.starts_with("TRIED VALUES: build 7") && said.contains("REJECTED"),
        "{said}"
    );
    assert!(
        said.contains("may be these values that fail and not your source"),
        "{said}"
    );
    agent.close().await;
}

/// The same as a channel event.
#[tokio::test(flavor = "multi_thread")]
async fn values_are_pushed_with_their_places() {
    let mut agent = Agent::with(true, true).await;
    agent.put("plate.datum", MACHINE);
    let (mut tab, _) = agent.open().await;
    let status = tab.tries(&[("c.tb", "4mm")]).await;
    tab.asks_for_what_it_tries("a", &status).await;
    let event = agent.event().await;
    let said = event["content"].as_str().unwrap();
    assert!(said.contains("c.tb: 4mm instead of 3mm"), "{said}");
    assert!(said.contains("set at plate.datum:3:21  `3mm`"), "{said}");
    // A click on what was built with them says so too.
    tab.send("b", "is this too thin?", vec![pick(2)]).await;
    let event = agent.event().await;
    let said = event["content"].as_str().unwrap();
    assert!(
        said.contains("\nTRIED VALUES: build 2 was made with"),
        "{said}"
    );
    // And so do words alone: they are about what the user looks at.
    let view = ViewState {
        generation: 2,
        ..ViewState::default()
    };
    tab.send_from("c", "is this too thin?", vec![], view).await;
    let event = agent.event().await;
    let said = event["content"].as_str().unwrap();
    assert!(
        said.contains("\nTRIED VALUES: build 2 was made with"),
        "{said}"
    );
    agent.close().await;
}

// Value: protects=the agent from writing "2 mm thinner" for a thickness the source never had: a
// message says so of the build the user looked at, with a selection in another one too, and however
// many builds come before it is read; fails_when=only what is selected is looked at, or the values
// of that build are forgotten with its files; why_new=seen in a review; seam=fake child, real
// server; no_claim=user_view
#[tokio::test(flavor = "multi_thread")]
async fn a_message_says_which_tried_values_the_user_looked_at() {
    let agent = Agent::new().await;
    agent.put("plate.datum", MACHINE);
    let (mut tab, _) = agent.open().await;
    tab.tries(&[("c.tb", "5mm")]).await;
    let view = || ViewState {
        generation: 2,
        ..ViewState::default()
    };
    tab.send_from("a", "too thick", vec![], view()).await;
    tab.send_from("b", "as this was", vec![pick(1)], view())
        .await;
    tab.message(MessageState::Queued).await;
    tab.say(&ClientMsg::ResetParams).await;
    tab.built(3).await;
    for _ in 0..2 {
        agent.ok("show", json!({})).await;
    }
    let (said, data) = agent.ok("inbox", json!({"wait_seconds": 100})).await;
    let line = "TRIED VALUES: build 2 was made with values the user is trying in the parameter \
                panel, not with the source's: c.tb = 5mm (3mm in the source, plate.datum:3).";
    assert_eq!(said.matches(line).count(), 2, "{said}");
    for message in data["messages"].as_array().unwrap() {
        assert_eq!(message["tried"][0]["build"], 2, "{message}");
        assert_eq!(message["tried"][0]["values"][0]["to"], "5mm");
    }
    agent.close().await;
}

/// A folder of designs that have nothing to do with each other: a part of the same name in two of
/// them is two parts, each with a file of its own.
#[tokio::test(flavor = "multi_thread")]
async fn two_designs_in_one_folder_do_not_share_the_values_of_a_part() {
    let agent = Agent::new().await;
    let source = "fn main() { process fdm; emit plate(); }\n\
                  fn plate(w: Length = 20mm) -> Solid { return box(w, w, w); }\n";
    let there = |name: &str| agent.dir.path().join(name);
    // Opens `plate` of a design, saves it with this width, and says where that went.
    let save = async |design: &str, w: Option<&str>| {
        let open = json!({"design": there(design), "function": "plate"});
        let (_, data) = agent.ok("open", open).await;
        let mut tab = Tab::connect(data["url"].as_str().unwrap()).await;
        if let Some(w) = w {
            let pins = [("w".to_string(), w.to_string())].into();
            tab.say(&ClientMsg::SetParams {
                pins,
                live: false,
                edited: None,
            })
            .await;
        }
        tab.say(&ClientMsg::SaveParams).await;
        let path = tab
            .until(|m| match m {
                ServerMsg::ParamsSaved { path } => Some(path),
                ServerMsg::Failed { why, .. } => panic!("{why}"),
                _ => None,
            })
            .await;
        assert_eq!(data["wrapper"], path);
        let text = std::fs::read_to_string(&path).unwrap();
        let width = text.split_once("w: ").unwrap().1.split_once(',').unwrap().0;
        (
            there("")
                .join(path)
                .file_name()
                .unwrap()
                .to_str()
                .unwrap()
                .to_string(),
            width.to_string(),
        )
    };
    let is = |name: &str, w: &str| (name.to_string(), w.to_string());

    // One design: the name says only the part.
    agent.put("plate.datum", source);
    assert_eq!(
        save("plate.datum", Some("30mm")).await,
        is("plate.gen.datum", "30mm")
    );
    // A second design without such a part: the file still is of the first, with its values.
    agent.put("other.datum", source.replace("plate", "lid"));
    assert_eq!(
        save("plate.datum", None).await,
        is("plate.gen.datum", "30mm")
    );
    // Now it could be of either.
    agent.put("other.datum", source);
    // So its values are not taken over, and the panel says where they are.
    let open = json!({"design": there("plate.datum"), "function": "plate"});
    let (said, data) = agent.ok("open", open.clone()).await;
    for said in [&said, data["wrapper_lost"].as_str().unwrap()] {
        assert!(
            said.contains("`plate.gen.datum`") && said.contains("not taken over"),
            "{said}"
        );
    }
    assert_eq!(
        save("other.datum", None).await,
        is("other.plate.gen.datum", "20mm")
    );
    assert_eq!(
        save("plate.datum", Some("31mm")).await,
        is("plate.plate.gen.datum", "31mm")
    );
    assert_eq!(
        save("other.datum", None).await,
        is("other.plate.gen.datum", "20mm")
    );
    // Once a design has a file of its own there is nothing to say.
    let (_, data) = agent.ok("open", open).await;
    assert_eq!(data["wrapper_lost"], Value::Null);
    assert_eq!(
        save("plate.datum", None).await,
        is("plate.plate.gen.datum", "31mm")
    );

    // One module again. Two wrappers of one part would be an error there (E0383), so the one that
    // is there is used, under its name.
    for gone in ["other.datum", "other.plate.gen.datum", "plate.gen.datum"] {
        std::fs::remove_file(there(gone)).unwrap();
    }
    assert_eq!(
        save("plate.datum", None).await,
        is("plate.plate.gen.datum", "31mm")
    );
    agent.close().await;
}

#[tokio::test(flavor = "multi_thread")]
async fn a_picture_comes_with_what_its_colours_mean() {
    let agent = Agent::new().await;
    agent.open().await;
    let view = json!({"name": "front", "x": 0, "y": 0, "width": 1200, "height": 900});
    let entry = json!({
        "color": "red", "hex": "#e02020", "name": "plate", "part": "plate", "node": 1,
        "path": ["tower", "plate"], "source": null, "chain": [], "pixels": 750,
        "same_color_as": []
    });
    let mut second = entry.clone();
    second["name"] = json!("lid");
    second["color"] = json!("blue");
    second["pixels"] = json!(250);
    let legend = json!({
        "color_by": "part", "background": "white", "views": [view], "ambiguous": false,
        "entries": [entry, second], "not_visible": ["nut"]
    });
    agent.put("legend.json", legend.to_string());
    agent.put(
        "render.sh",
        r#"printf PNG > "$png"; cp "$here/legend.json" "$legend""#,
    );
    let result = agent
        .call(
            "render",
            json!({"view": "front", "parts": ["plate"], "section": "z=4"}),
        )
        .await;
    let said = text(&result);
    assert_ne!(result.is_error, Some(true), "{said}");
    assert!(
        said.contains("red (#e02020)  plate  node:1@1  75 %"),
        "{said}"
    );
    assert!(said.contains("Not to be seen: nut"), "{said}");
    // Clients that find structured content drop the picture.
    assert!(result.structured_content.is_none());
    let image = result.content[1].as_image().unwrap();
    assert_eq!(
        (image.data.as_str(), image.mime_type.as_str()),
        ("UE5H", "image/png")
    );

    let spec = std::fs::read(agent.dir.path().join("spec.json")).unwrap();
    let spec: Value = serde_json::from_slice(&spec).unwrap();
    // Node 5 is the lid.
    assert_eq!(spec["hidden"], json!([5]));
    assert_eq!(spec["section"]["offset"], 4.0);
    let why = agent.refused("render", json!({"parts": ["palte"]})).await;
    assert!(why.contains("Closest: plate"), "{why}");
    agent.close().await;
}

/// The user clicks one thing, turns the model, clicks another and writes. The agent asks what
/// they saw, also after it has built again, and until it has answered.
#[tokio::test(flavor = "multi_thread")]
async fn the_agent_gets_a_picture_of_every_click() {
    let agent = Agent::new().await;
    let mut machine = demo::machine();
    let wheel = (0u32..)
        .zip(&machine.nodes)
        .find(|(_, n)| n.name == "disc")
        .unwrap()
        .0;
    machine.nodes[wheel as usize].source = sample::pick().path[3].source.clone();
    machine.nodes[wheel as usize].chain = sample::pick().path[3].chain.clone();
    agent.scene(&machine);
    let (mut tab, _) = agent.open().await;

    let scene = Scene {
        generation: 1,
        ..machine
    };
    let top_of = |name: &str, p: [f64; 3]| {
        let on = |f: &datum_view_proto::Face| {
            scene.nodes[f.node as usize].name == name
                && (0..3).all(|k| (f.bbox.min[k] - 0.01..=f.bbox.max[k] + 0.01).contains(&p[k]))
        };
        (0u32..).zip(&scene.faces).find(|(_, f)| on(f)).unwrap().0
    };
    let first = seen_from(&scene, [1.0, -1.0, 1.0], [1012.0, 655.0], false);
    let second = ViewState {
        // The rest of the user's view is told in the same text.
        hidden: vec!["shaft".into()],
        hidden_nodes: vec![
            (0u32..)
                .zip(&scene.nodes)
                .find(|(_, n)| n.name == "shaft")
                .unwrap()
                .0,
        ],
        ..seen_from(&scene, [0.4, -1.0, 0.8], [1012.0, 590.0], true)
    };
    let (on_plate, on_wheel) = ([60.0, 0.0, 12.0], [8.0, 0.0, 85.0]);
    let picks = vec![
        click_on(&scene, top_of("plate", on_plate), on_plate, &first),
        click_on(&scene, top_of("disc", on_wheel), on_wheel, &second),
    ];
    let turned_on = seen_from(&scene, [0.0, 0.0, 1.0], [1012.0, 590.0], false);
    tab.send_from("a", "put this on that", picks, turned_on.clone())
        .await;
    let (said, data) = agent.ok("inbox", json!({"wait_seconds": 100})).await;
    assert!(
        said.contains(
            "To see what they saw at each click (2 pictures): user_view(message_id = 1)."
        ),
        "{said}"
    );
    let view = data["messages"][0]["view"].as_object().unwrap();
    assert!(
        view.keys().all(|k| k != "hidden_nodes" && k != "size"),
        "{view:?}"
    );

    let result = agent.call("user_view", json!({"message_id": 1})).await;
    let said = text(&result);
    assert!(
        said.starts_with("Message 1: \"put this on that\".") && said.contains("others = true"),
        "{said}"
    );
    let seen = pictures(&result);
    assert_eq!(
        seen.iter().map(|p| p.size).collect::<Vec<_>>(),
        [[1500, 971], [1500, 875]]
    );
    for (i, needed) in [
        "Picture 1 of 2: what the user saw when they clicked plate in base_plate (red, first pick); \
         clicked at pixel (",
        "It shows build 1, the one on screen.",
        "red (#e02020)  FIRST PICK: plate in base_plate  node:",
        "blue (#1850f0)  SECOND PICK: disc in wheel  node:",
        "plate.datum:42, made by bolt_hole, called from plate.datum:88, pass i = 1 of the loop",
    ]
    .into_iter()
    .map(|needed| (0, needed))
    .chain([
        (1, "Picture 2 of 2: what the user saw when they clicked disc in wheel (blue, second pick)"),
        (1, "hidden: shaft"),
    ]) {
        assert!(seen[i].said.contains(needed), "`{needed}` is missing in:\n{}", seen[i].said);
    }
    // The ring stands around the clicked pixel and leaves it free.
    for (picture, view, at, color) in [
        (&seen[0], &first, on_plate, "red"),
        (&seen[1], &second, on_wheel, "blue"),
    ] {
        assert_eq!(picture.at_point(view, at), color, "{}", picture.said);
        let at = on_screen(view, at).map(|x| (x * 1500.0 / 1012.0) as usize);
        assert!(picture
            .said
            .contains(&format!("clicked at pixel ({}, {})", at[0], at[1])));
        assert_eq!(picture.at([at[0] + 18, at[1]]), "black");
    }
    // What made the wheel is said once.
    assert!(!seen[1].said.contains("made by") && seen[1].said.contains("plate.datum:42"));
    // Only their parts are drawn: the near bearing block is not.
    let block = [48.0, -33.0, 22.0];
    assert!(!seen[0].said.contains("bearing_block"), "{}", seen[0].said);
    let result = agent
        .call("user_view", json!({"message_id": 1, "others": true}))
        .await;
    let all = pictures(&result);
    assert!(all[0].said.contains("bearing_block"), "{}", all[0].said);
    assert!(["gray", "tan", "blue gray"].contains(&all[0].at_point(&first, block).as_str()));
    assert!(all[0].said.contains("  shaft") && !all[1].said.contains("  shaft  "));

    // Two builds later the pictures are still those of the clicks, and say so.
    for _ in 0..2 {
        agent.ok("show", json!({})).await;
    }
    let result = agent.call("user_view", json!({"message_id": 1})).await;
    let later = pictures(&result);
    assert!(
        later[0]
            .said
            .contains("It shows build 1, the one they clicked on; on screen is build 3 now.")
            && !later[0].said.contains("node:"),
        "{}",
        later[0].said
    );
    assert!(later.iter().zip(&seen).all(|(a, b)| a.rgb == b.rgb));

    // Without a selection it is the view at Send, of everything.
    let about_all = ViewState {
        generation: 3,
        ..turned_on
    };
    tab.send_from("b", "nice", vec![], about_all).await;
    let (said, _) = agent.ok("inbox", json!({"wait_seconds": 100})).await;
    assert!(
        said.contains("To see it: user_view(message_id = 2)."),
        "{said}"
    );
    let one = pictures(&agent.call("user_view", json!({"message_id": 2})).await);
    assert_eq!(one.len(), 1);
    assert!(
        one[0]
            .said
            .starts_with("Picture 1 of 1: what the user saw when they sent the message."),
        "{}",
        one[0].said
    );
    assert!(one[0].said.contains("base_plate") && one[0].said.contains("wheel"));

    // Answered, and built twice since: gone, and said to be.
    agent
        .ok("reply", json!({"message_id": 1, "text": "Done."}))
        .await;
    let why = agent.refused("user_view", json!({"message_id": 1})).await;
    assert!(
        why.contains("The message is answered and the design was rebuilt since")
            && why.contains("build 1, on which the user clicked, is not kept any more"),
        "{why}"
    );
    let why = agent.refused("user_view", json!({"message_id": 7})).await;
    assert!(
        why.contains("there is no message 7. Still without an answer: 2"),
        "{why}"
    );
    agent.close().await;
}

/// The same geometry in a build whose faces are counted from one further on.
fn counted_anew(mut scene: Scene) -> Scene {
    scene.faces.rotate_left(1);
    let last = scene.faces.len() as u32 - 1;
    let moved = |f: &mut u32| *f = f.checked_sub(1).unwrap_or(last);
    scene.mesh.triangle_face.iter_mut().for_each(moved);
    (scene.edges.iter_mut().flat_map(|e| &mut e.faces)).for_each(moved);
    scene
}

/// The face on top of the wheel's disc and the one on top of the base plate.
fn two_faces(scene: &Scene) -> [(u32, [f64; 3]); 2] {
    [("disc", [8.0, 0.0, 85.0]), ("plate", [60.0, 0.0, 12.0])].map(|(name, p)| {
        let on = |f: &datum_view_proto::Face| {
            scene.nodes[f.node as usize].name == name
                && (0..3).all(|k| (f.bbox.min[k] - 0.01..=f.bbox.max[k] + 0.01).contains(&p[k]))
        };
        let face = (0u32..).zip(&scene.faces).find(|(_, f)| on(f));
        (face.unwrap().0, p)
    })
}

/// The agent builds between two clicks. An id in a picture is good for that picture's build: a
/// face clicked in the one before has another number there, and the old one is another face.
#[tokio::test(flavor = "multi_thread")]
async fn an_id_in_a_picture_is_of_the_build_in_the_picture() {
    let agent = Agent::new().await;
    let scenes = [demo::machine(), counted_anew(demo::machine())];
    let mut picks = Vec::new();
    let mut tab = None;
    for (i, scene) in scenes.iter().enumerate() {
        agent.scene(scene);
        let scene = Scene {
            generation: i as u64 + 1,
            ..scene.clone()
        };
        if i == 0 {
            tab = Some(agent.open().await.0);
        } else {
            agent.ok("show", json!({})).await;
        }
        let view = seen_from(&scene, [1.0, -1.0, 1.0], [1000.0, 700.0], false);
        let (face, at) = two_faces(&scene)[i];
        picks.push(PickContext {
            scope: PickScope::Face,
            ..click_on(&scene, face, at, &view)
        });
    }
    let here = two_faces(&scenes[1]).map(|(face, _)| face);
    assert_eq!(picks[0].face_index, Some(here[0] + 1));
    let view = picks[1].view.clone().unwrap();
    // It must outlive the message: closed with a scene unread, the connection is reset.
    let mut tab = tab.unwrap();
    tab.send_from("a", "this to that", picks, view).await;
    agent.ok("inbox", json!({"wait_seconds": 100})).await;
    let seen = pictures(&agent.call("user_view", json!({"message_id": 1})).await);
    for needed in [
        format!(
            "FIRST PICK: the picked face of disc in wheel  face:{}@2",
            here[0]
        ),
        format!(
            "SECOND PICK: the picked face of plate in base_plate  face:{}@2",
            here[1]
        ),
    ] {
        assert!(
            seen[1].said.contains(&needed),
            "`{needed}` is missing in:\n{}",
            seen[1].said
        );
    }
    agent.close().await;
}

/// The agent builds twice while the user is still writing. Their tab says what the message is
/// about, so every picture can be drawn. Without that the first build is gone, and then nothing
/// is said of where its things are now.
#[tokio::test(flavor = "multi_thread")]
async fn a_build_that_is_being_written_about_has_its_picture() {
    let agent = Agent::new().await;
    agent.scene(&demo::machine());
    let (mut tab, _) = agent.open().await;
    let pick = |generation: u64, which: usize| {
        let scene = Scene {
            generation,
            ..demo::machine()
        };
        let view = seen_from(&scene, [1.0, -1.0, 1.0], [1000.0, 700.0], false);
        let (face, at) = two_faces(&scene)[which];
        click_on(&scene, face, at, &view)
    };
    let picks = [pick(1, 0), pick(3, 1)];
    let view = picks[1].view.clone().unwrap();
    tab.say(&ClientMsg::RefersTo { builds: vec![1] }).await;
    for _ in 0..2 {
        agent.ok("show", json!({})).await;
    }
    tab.send_from("a", "this to that", picks.to_vec(), view.clone())
        .await;
    agent.ok("inbox", json!({"wait_seconds": 100})).await;
    let seen = pictures(&agent.call("user_view", json!({"message_id": 1})).await);
    assert!(
        seen[0].said.contains("It shows build 1, the one they"),
        "{}",
        seen[0].said
    );
    for picture in &seen {
        assert!(
            picture.said.contains("FIRST PICK: disc in wheel"),
            "{}",
            picture.said
        );
    }

    tab.say(&ClientMsg::RefersTo { builds: vec![3] }).await;
    agent
        .ok("reply", json!({"message_id": 1, "text": "Done."}))
        .await;
    tab.send_from("b", "this to that", picks.to_vec(), view)
        .await;
    agent.ok("inbox", json!({"wait_seconds": 100})).await;
    let result = agent.call("user_view", json!({"message_id": 2})).await;
    let said: Vec<&str> = (result.content.iter())
        .filter_map(|c| Some(c.as_text()?.text.as_str()))
        .collect();
    assert!(
        said[1].starts_with("Picture 1 of 2: none. The user clicked on build 1"),
        "{said:?}"
    );
    assert!(
        said[2].contains(
            "NOT IN THIS PICTURE: disc in wheel (red, first pick): it was clicked on build 1, and \
             the geometry of that build is not kept any more, so it could not be looked for here."
        ),
        "{said:?}"
    );

    // Clicked before this server was there.
    let mut older = pick(3, 0);
    (older.generation, older.view) = (0, None);
    tab.send_from("c", "and this", vec![older], ViewState::default())
        .await;
    let (said, _) = agent.ok("inbox", json!({"wait_seconds": 100})).await;
    assert!(
        said.contains("build: one of an earlier session, STALE"),
        "{said}"
    );
    let why = agent.refused("user_view", json!({"message_id": 3})).await;
    assert!(
        why.contains("the geometry of a build of an earlier session, on which the user clicked"),
        "{why}"
    );
    agent.close().await;
}

/// The user measures, the agent builds, the user sends. What they measured is on the earlier build,
/// and so is its picture.
#[tokio::test(flavor = "multi_thread")]
async fn what_was_measured_on_an_earlier_build_has_its_picture() {
    let agent = Agent::new().await;
    agent.scene(&demo::machine());
    let (mut tab, _) = agent.open().await;
    let before = Scene {
        generation: 1,
        ..demo::machine()
    };
    let there = seen_from(&before, [0.0, 0.0, 1.0], [1000.0, 700.0], false);
    let line = [[-60.0, -40.0, 12.0], [60.0, 40.0, 12.0]];
    let corner = |at| MeasuredEnd {
        name: "corner of plate".into(),
        snap: Some(SnapKind::End),
        at: Some(at),
        on: None,
        plane: None,
    };
    let measured = MeasureContext {
        generation: 1,
        kind: MeasureKind::Distance,
        shown: "144.22 mm".into(),
        value: 144.222,
        exact: true,
        ends: line.map(corner).into(),
        line: line.into(),
        numbers: Measurement::default(),
        view: Some(there.clone()),
    };
    tab.say(&ClientMsg::RefersTo { builds: vec![1] }).await;
    for _ in 0..2 {
        agent.ok("show", json!({})).await;
    }
    let now = ViewState {
        generation: 3,
        ..seen_from(&before, [1.0, -1.0, 1.0], [1000.0, 700.0], false)
    };
    tab.say(&ClientMsg::Send(ViewerMessage {
        client_id: "a".into(),
        text: "make this 150".into(),
        picks: vec![],
        measurements: vec![measured],
        parameters: vec![],
        view: now,
    }))
    .await;
    // Another tab is of the last build. The message alone keeps the first one now.
    tab.say(&ClientMsg::RefersTo { builds: vec![3] }).await;
    let (said, _) = agent.ok("inbox", json!({"wait_seconds": 100})).await;
    let offer = "To see it, and what they measured (2 pictures): user_view(message_id = 1).";
    assert!(said.contains(offer), "{said}");
    agent.ok("show", json!({})).await;
    let seen = pictures(&agent.call("user_view", json!({"message_id": 1})).await);
    assert_eq!(seen.len(), 2);
    for (i, needed) in [
        (0, "It shows build 3, the one they looked at; on screen is build 4 now."),
        (0, "NOT IN THIS PICTURE: measurement 1 (144.22 mm): taken on build 1, see picture 2."),
        (1, "Picture 2 of 2: what the user saw when they attached measurement 1 (144.22 mm), with everything they saw."),
        (1, "It shows build 1, the one they measured on; on screen is build 4 now."),
        (1, "is what they measured: measurement 1 (144.22 mm)."),
    ] {
        assert!(seen[i].said.contains(needed), "`{needed}` is missing in:\n{}", seen[i].said);
    }
    assert_eq!(seen[1].at_point(&there, [-30.0, -20.0, 12.0]), "black");
    agent.close().await;
}

/// Thirty pictures would take gigabytes to draw and fill the agent's memory. It gets some, and
/// hears how to get the others.
#[tokio::test(flavor = "multi_thread")]
async fn a_message_about_many_things_comes_in_several_answers() {
    let agent = Agent::new().await;
    let (mut tab, _) = agent.open().await;
    // Low, so that they are quick to draw.
    let view = ViewState {
        generation: 1,
        ..seen_from(&sample::scene(), [0.0, 0.0, 1.0], [1000.0, 10.0], false)
    };
    let one = PickContext {
        view: Some(view.clone()),
        ..pick(1)
    };
    tab.send_from("a", "these", vec![one; 10], view).await;
    agent.ok("inbox", json!({"wait_seconds": 100})).await;
    let result = agent.call("user_view", json!({"message_id": 1})).await;
    let said = text(&result);
    assert!(
        said.contains("There are 10 pictures; these are 1 to 8. LEFT OUT: the rest, from user_view(message_id = 1, first = 9) on."),
        "{said}"
    );
    let seen = pictures(&result);
    assert_eq!(seen.len(), 8);
    assert!(seen[7].said.starts_with("Picture 8 of 10:"));
    let rest = json!({"message_id": 1, "first": 9});
    let result = agent.call("user_view", rest).await;
    assert!(!text(&result).contains("LEFT OUT"), "{}", text(&result));
    let seen = pictures(&result);
    assert_eq!(seen.len(), 2);
    assert!(seen[1]
        .said
        .starts_with("Picture 10 of 10: what the user saw when they clicked bore_hole"));
    for first in [0, 11] {
        let none = json!({"message_id": 1, "first": first});
        let why = agent.refused("user_view", none).await;
        assert!(
            why.contains("message 1 has 10 pictures, counted from 1"),
            "{why}"
        );
    }
    agent.close().await;
}

/// Another design is open and its source has errors: what the user clicked before is not on
/// screen, and neither is anything else.
#[tokio::test(flavor = "multi_thread")]
async fn with_nothing_on_screen_no_build_is_said_to_be() {
    let agent = Agent::new().await;
    agent.scene(&demo::machine());
    let (mut tab, _) = agent.open().await;
    let view = seen_from(&demo::machine(), [1.0, -1.0, 1.0], [1000.0, 700.0], false);
    let view = ViewState {
        generation: 1,
        ..view
    };
    let scene = Scene {
        generation: 1,
        ..demo::machine()
    };
    let (face, at) = two_faces(&scene)[0];
    let pick = click_on(&scene, face, at, &view);
    tab.send_from("a", "wider", vec![pick], view).await;

    agent.put("other.datum", "fn main() {}\n");
    agent.build("echo '[]' > \"$out/diagnostics.json\"; exit 1");
    let other = agent.dir.path().join("other.datum");
    agent.refused("open", json!({"design": other})).await;
    let (said, data) = agent.ok("inbox", json!({"wait_seconds": 100})).await;
    assert!(
        said.contains("build: 1, STALE: no scene is on screen now"),
        "{said}"
    );
    assert_eq!(data["messages"][0]["stale"], true);
    let seen = pictures(&agent.call("user_view", json!({"message_id": 1})).await);
    assert!(
        seen[0]
            .said
            .contains("It shows build 1, the one they clicked on; no scene is on screen now.")
            && !seen[0].said.contains("node:"),
        "{}",
        seen[0].said
    );
    agent.close().await;
}

#[tokio::test(flavor = "multi_thread")]
async fn a_rejected_source_is_an_error_with_the_diagnostics_and_the_old_scene_stays() {
    let agent = Agent::new().await;
    agent.open().await;
    agent.put(
        "query.sh",
        r#"while read -r line; do
            request=$(echo "$line" | sed 's/^{"request":\([0-9]*\),.*/\1/')
            echo "{\"request\":$request,\"missing\":[],\"result\":{\"Ok\":{\"answer\":\"measure\",\"diameter\":6.0}}}"
        done"#,
    );
    agent.build(
        r#"cat > "$out/diagnostics.json" <<'END'
[{"code":"E0100","error":true,"message":"unknown function `bx`","source":null,
  "rendered":"[E0100] Error: unknown function `bx`\n  9 | bx(1mm)"}]
END
exit 1"#,
    );
    let why = agent.refused("show", json!({})).await;
    assert!(why.starts_with("REJECTED: build 2 has 1 error."), "{why}");
    assert!(
        why.contains("[E0100] Error: unknown function `bx`\n  9 | bx(1mm)"),
        "{why}"
    );
    assert!(why.contains("still shows build 1"), "{why}");

    // Questions are still answered, about the build before, and say so.
    let (said, data) = agent.ok("measure", json!({"a": "face:1@1"})).await;
    assert!(said.starts_with("STALE: the last build failed"), "{said}");
    assert!(said.contains("diameter: 6 mm"), "{said}");
    assert_eq!((&data["stale"], &data["build"]), (&json!(true), &json!(1)));

    agent.build("kill -SEGV $$");
    let why = agent.refused("show", json!({})).await;
    assert!(
        why.starts_with("CRASHED") && why.contains("datum build"),
        "{why}"
    );
    agent.close().await;
}

/// The other ways a build can end without a scene to ask about: each says what to do.
#[tokio::test(flavor = "multi_thread")]
async fn show_says_how_a_build_ended() {
    let agent = Agent::started(true, false, &["--build-timeout", "1"]).await;
    agent.build("sleep 1000");
    let why = agent
        .refused("open", json!({"design": agent.design()}))
        .await;
    for needed in ["TIMED OUT: build 1 took longer than 1 s", "--build-timeout"] {
        assert!(why.contains(needed), "`{needed}` is missing in:\n{why}");
    }
    agent.close().await;

    let agent = Agent::new().await;
    agent.open().await;
    let gone = agent.dir.path().join("plate.bak");
    std::fs::rename(agent.design(), &gone).unwrap();
    let why = agent.refused("show", json!({})).await;
    let path = agent.design().display().to_string();
    assert!(
        why.starts_with(&format!("SOURCE MISSING: {path} is gone")),
        "{why}"
    );
    assert!(why.contains("still shows build 1"), "{why}");

    std::fs::rename(&gone, agent.design()).unwrap();
    agent.build("good");
    agent.put(
        "summary.json",
        json!({"triangles": 0, "faces": 0, "faces_exact": 0, "empty": true, "warnings": []})
            .to_string(),
    );
    let (said, data) = agent.ok("show", json!({})).await;
    assert!(said.starts_with("OK, but EMPTY: build 3"), "{said}");
    assert!(said.contains("Add `emit your_part();`"), "{said}");
    assert_eq!(data["empty"], true);
    agent.close().await;
}

/// What a point belongs to, and the ids `measure` takes next.
#[tokio::test(flavor = "multi_thread")]
async fn lookup_and_section_answer_in_words_with_ids() {
    let agent = Agent::new().await;
    agent.open().await;
    // The child answers for generation 0, as the real one does.
    let found = json!({"Ok": {"answer": "lookup", "face": 1, "distance": 0.25, "pick": pick(0)}});
    let part = |radius: f64| {
        json!({"part": 1, "points": [[23, 0, 4], [23, 0, 4]], "curve":
            {"kind": "circle", "center": [20, 0, 4], "axis": [0, 0, 1], "radius": radius, "full": true}})
    };
    let cut = json!({"Ok": {"answer": "section", "curves": [part(3.0)]}});
    agent.put("found", format!("{found}\n"));
    agent.put("cut", format!("{cut}\n"));
    agent.put(
        "query.sh",
        r#"while read -r line; do
            request=$(echo "$line" | sed 's/^{"request":\([0-9]*\),.*/\1/')
            case "$line" in *lookup*) result=$(cat "$here/found") ;; *) result=$(cat "$here/cut") ;; esac
            echo "{\"request\":$request,\"missing\":[],\"result\":$result}"
        done"#,
    );
    let (said, data) = agent.ok("lookup", json!({"point": "20, 0, 4"})).await;
    assert!(
        said.starts_with("(20, 0, 4) is 0.25 mm away from the nearest face"),
        "{said}"
    );
    assert!(said.contains("source: plate.datum:42"), "{said}");
    assert!(
        said.contains("edge:0@1  circle Ø6 mm, centre (20, 0, 8)"),
        "{said}"
    );
    assert_eq!(data["face_id"], "face:1@1");
    assert_eq!(data["step_id"], "node:4@1");
    assert_eq!((&data["build"], &data["stale"]), (&json!(1), &json!(false)));

    let (said, _) = agent
        .ok(
            "section",
            json!({"plane": {"normal": [0, 0, 1], "offset": 4}}),
        )
        .await;
    assert_eq!(
        said,
        "The plane z = 4 cuts 1 part:\n\
         plate (node:1@1), 1 curve\n  circle Ø6 mm, centre (20, 0, 4)"
    );
    agent.close().await;
}

// Value: protects=the agent gets the volume of a part whose solids overlap in the same call, and the other
// numbers with the reason where it cannot be measured; fails_when=measure hands out a volume that was
// left open, or fails as a whole; why_new=no size came in two answers; seam=the fake child; no_claim=the
// numbers (cli_display.rs)
#[tokio::test(flavor = "multi_thread")]
async fn a_volume_that_takes_long_is_waited_for() {
    let agent = Agent::new().await;
    agent.open().await;
    let whole = r#""Ok":{"answer":"measure","area":800,"volume":1500}"#;
    let limit = r#""Err":{"error":"time_limit","seconds":300}"#;
    for (volume, said_of_it, known) in [
        (
            limit,
            "The volume could not be measured: it took longer than 300 s",
            json!(null),
        ),
        (whole, "volume: 1500 mm³", json!(1500.0)),
    ] {
        agent.put(
            "query.sh",
            format!(
                r#"while read -r line; do
                    request=$(echo "$line" | sed 's/^{{"request":\([0-9]*\),.*/\1/')
                    case "$line" in
                        *'"query":"volume"'*) said='{volume}' ;;
                        *) said='"Ok":{{"answer":"measure","area":800,"volume_open":true}}' ;;
                    esac
                    echo "{{\"request\":$request,\"missing\":[],\"result\":{{$said}}}}"
                done"#
            ),
        );
        // (Each build has children of its own.)
        agent.ok("show", json!({})).await;
        let (said, data) = agent.ok("measure", json!({"a": "plate"})).await;
        assert!(
            said.contains(said_of_it) && said.contains("area: 800 mm²"),
            "{said}"
        );
        assert_eq!(data["measured"]["volume"], known, "{data}");
        let open = &data["measured"]["volume_open"];
        assert_eq!(open.as_bool().unwrap_or(false), known.is_null(), "{data}");
    }
    agent.close().await;
}

// Value: protects=an id that no printer can have is refused as one that is missing; fails_when=the child
// takes it for an option of its own and the viewer reports a crash of datum; why_new=every other id
// begins with a letter; seam=the real build child; no_claim=none
#[tokio::test(flavor = "multi_thread")]
async fn a_printer_id_with_a_dash_is_a_missing_printer() {
    let agent = Agent::started(false, false, &["--printer=-x"]).await;
    let neu =
        "[printer.neu]\n[[printer.neu.thread]]\nsize = \"M10\"\nhole = { standing = \"0.1mm\" }\n";
    agent.put("datum-printer.toml", neu);
    let cube = "fn main() { process fdm; let c = box(9mm, 9mm, 9mm); emit c; }\n";
    agent.put("plate.datum", cube);
    let open = json!({"design": agent.design()});
    let said = agent.refused("open", open).await;
    assert!(
        said.starts_with("REJECTED") && said.contains("E0713") && said.contains("no printer `-x`"),
        "{said}"
    );
    agent.close().await;
}

/// The source changed and nobody called `show`: nothing failed, and still the numbers are old.
#[tokio::test(flavor = "multi_thread")]
async fn an_answer_about_source_edited_since_says_so() {
    let agent = Agent::new().await;
    agent.open().await;
    agent.put("query.sh", "answer");
    let (said, data) = agent.ok("measure", json!({"a": "plate"})).await;
    assert_eq!(data["stale"], false, "{said}");
    // Only touched: another time, the same source.
    let touched = std::fs::File::options()
        .write(true)
        .open(agent.design())
        .unwrap();
    touched
        .set_modified(std::time::SystemTime::now() + Duration::from_secs(5))
        .unwrap();
    let (said, data) = agent.ok("measure", json!({"a": "plate"})).await;
    assert_eq!(data["stale"], false, "{said}");
    agent.put("plate.datum", "fn mine() {}\n");
    let (said, data) = agent.ok("measure", json!({"a": "plate"})).await;
    assert!(
        said.starts_with("STALE: plate.datum was changed after build 1"),
        "{said}"
    );
    assert_eq!(data["stale"], true);
    agent.close().await;
}

/// Not only builds the agent asked for, and not only files that a shape names.
#[tokio::test(flavor = "multi_thread")]
async fn an_answer_is_old_after_any_edit_whoever_started_the_build() {
    use std::os::unix::fs::MetadataExt as _;
    let agent = Agent::new().await;
    agent.put("query.sh", "answer");
    agent.put("numbers.datum", "pub fn t() -> Length { return 5mm; }\n");
    // What the real child says it has read.
    let reads = || {
        let file = |path: PathBuf| {
            let on_disk = std::fs::metadata(&path).unwrap();
            let modified = on_disk.modified().unwrap();
            let modified = modified.duration_since(std::time::UNIX_EPOCH).unwrap();
            let modified = modified.as_nanos() as u64;
            let stamp = json!({
                "size": on_disk.len(),
                "modified": modified,
                "number": on_disk.ino(),
                "noted": [on_disk.ctime(), on_disk.ctime_nsec()],
            });
            json!({"path": path, "stamp": stamp})
        };
        let numbers = agent.dir.path().join("numbers.datum");
        let sources = json!({"files": [file(agent.design()), file(numbers)], "folders": []});
        format!("echo '{sources}' > \"$out/sources.json\"")
    };
    agent.build(&format!("{}; good", reads()));
    let (mut tab, _) = agent.open().await;
    assert!(!agent.stale().await.0);

    // The user pressed Reload, then the agent edits.
    tab.say(&ClientMsg::Reload).await;
    tab.built(2).await;
    assert!(!agent.stale().await.0);
    agent.put("plate.datum", "fn main() { }\n");
    let (_, said) = agent.stale().await;
    assert!(
        said.starts_with("STALE: plate.datum was changed after build 2"),
        "{said}"
    );

    // An import that only holds numbers makes no shape, so no shape names it.
    agent.build(&format!("{}; good", reads()));
    tab.say(&ClientMsg::Reload).await;
    tab.built(3).await;
    assert!(!agent.stale().await.0);
    agent.put("numbers.datum", "pub fn t() -> Length { return 9mm; }\n");
    let (_, said) = agent.stale().await;
    assert!(
        said.starts_with("STALE: numbers.datum was changed after build 3"),
        "{said}"
    );

    // A build fails, the source is repaired, and the next build runs: all that time the scene
    // is from before the mistake.
    agent.build(&format!(
        "{}; echo '[]' > \"$out/diagnostics.json\"; exit 1",
        reads()
    ));
    agent.refused("show", json!({})).await;
    let (_, said) = agent.stale().await;
    assert!(said.contains("Fix the errors and call show"), "{said}");
    agent.put("plate.datum", "fn main() {}\n");
    let (_, said) = agent.stale().await;
    assert!(said.contains("plate.datum was changed since"), "{said}");
    agent.build("sleep 1000");
    tab.say(&ClientMsg::Reload).await;
    tab.until(|m| match m {
        ServerMsg::Build(b) => (b.generation == 5).then_some(()),
        _ => None,
    })
    .await;
    let (_, said) = agent.stale().await;
    assert!(
        said.starts_with("STALE: the last build failed") && said.contains("build is running"),
        "{said}"
    );
    agent.close().await;
}

/// A backup put back has an older time than the build, and a new file in the folder was never
/// read: both make another design than the one on screen.
#[cfg(feature = "occt")]
#[tokio::test(flavor = "multi_thread")]
async fn an_answer_is_old_after_a_backup_is_put_back_or_a_file_is_added() {
    let agent = Agent::with(false, false).await;
    let source = |width: &str| {
        format!(
            "fn main() {{ process fdm; emit plate(); }}\n\
             fn plate(w: Length = {width}) -> Solid {{ return box(w, w, w); }}\n"
        )
    };
    agent.put("plate.datum.bak", source("10mm"));
    agent.put("plate.datum", source("77mm"));
    let there = |name: &str| agent.dir.path().join(name);
    agent.ok("open", json!({"design": agent.design()})).await;
    assert!(!agent.stale().await.0);
    std::fs::rename(there("plate.datum.bak"), agent.design()).unwrap();
    let (_, said) = agent.stale().await;
    assert!(said.starts_with("STALE: plate.datum was changed"), "{said}");

    agent.ok("show", json!({})).await;
    assert!(!agent.stale().await.0);
    // A design of its own is loaded alone, and so is this one then, as before.
    agent.put("own.datum", source("5mm"));
    assert!(!agent.stale().await.0);
    // Without its `fn main` it belongs to this one.
    agent.put("own.datum", "fn own() {}\n");
    let (_, said) = agent.stale().await;
    assert!(said.starts_with("STALE: own.datum was changed"), "{said}");
    std::fs::remove_file(there("own.datum")).unwrap();
    assert!(!agent.stale().await.0);
    agent.put("more.datum", "fn more() {}\n");
    let (_, said) = agent.stale().await;
    assert!(said.starts_with("STALE: more.datum was changed"), "{said}");
    agent.ok("show", json!({})).await;
    assert!(!agent.stale().await.0);

    // The panel's own file is no part of the design.
    let open = json!({"design": agent.design(), "function": "plate"});
    let (_, data) = agent.ok("open", open).await;
    let mut tab = Tab::connect(data["url"].as_str().unwrap()).await;
    tab.say(&ClientMsg::SaveParams).await;
    tab.until(|m| match m {
        ServerMsg::ParamsSaved { .. } => Some(()),
        ServerMsg::Failed { why, .. } => panic!("{why}"),
        _ => None,
    })
    .await;
    assert!(!agent.stale().await.0);

    // A folder of designs that have nothing to do with each other: one more changes none.
    agent.put("other.datum", source("5mm"));
    agent.ok("open", json!({"design": agent.design()})).await;
    agent.put("third.datum", source("6mm"));
    assert!(!agent.stale().await.0);
    // Until this is the only one left: then the file without a `fn main` is a part of it.
    for gone in ["other.datum", "third.datum"] {
        std::fs::remove_file(there(gone)).unwrap();
    }
    let (_, said) = agent.stale().await;
    assert!(said.starts_with("STALE: more.datum was changed"), "{said}");

    // And one that was read with it is not any more, once a second design is there.
    agent.ok("show", json!({})).await;
    assert!(!agent.stale().await.0);
    agent.put("other.datum", source("5mm"));
    let (_, said) = agent.stale().await;
    assert!(said.starts_with("STALE: other.datum was changed"), "{said}");
    agent.close().await;
}

/// Ids are numbers of one build. Asked while the user keeps rebuilding, an answer is about one
/// build from its first word to its last, or it is refused.
#[tokio::test(flavor = "multi_thread")]
async fn an_answer_never_mixes_the_ids_of_two_builds() {
    let agent = Agent::new().await;
    let curve = json!({"kind": "line", "direction": [1, 0, 0]});
    let cut = json!({"Ok": {"answer": "section", "curves":
        [{"part": 1, "points": [[0, 0, 0], [1, 0, 0]], "curve": curve}]}});
    agent.put("cut", format!("{cut}\n"));
    agent.put(
        "query.sh",
        r#"result=$(cat "$here/cut"); n=0
        while read -r line; do
            n=$((n + 1)); echo "{\"request\":$n,\"missing\":[],\"result\":$result}"
        done"#,
    );
    let (mut tab, _) = agent.open().await;
    let cut = json!({"plane": "z=1"});
    let done = Arc::new(std::sync::atomic::AtomicBool::new(false));
    let callers: Vec<_> = (0..8)
        .map(|_| {
            let (peer, cut, done) = (agent.service.peer().clone(), cut.clone(), done.clone());
            tokio::spawn(async move {
                let mut answered = 0;
                while !done.load(std::sync::atomic::Ordering::Relaxed) {
                    let result = call(peer.clone(), "section", cut.clone()).await;
                    let Some(data) = result.structured_content else {
                        let why = text(&result);
                        assert!(why.contains("Call section again"), "{why}");
                        continue;
                    };
                    let id = format!("node:1@{}", data["build"]);
                    assert_eq!(data["parts"][0]["id"], id);
                    answered += 1;
                }
                answered
            })
        })
        .collect();
    for _ in 0..150 {
        tab.say(&ClientMsg::Reload).await;
        tokio::time::sleep(Duration::from_millis(20)).await;
    }
    done.store(true, std::sync::atomic::Ordering::Relaxed);
    for caller in callers {
        assert!(soon(caller).await.unwrap() > 0);
    }

    // The scene goes while the kernel works on the question, which had no id to blame.
    tab.say(&ClientMsg::Reload).await;
    tab.built(152).await;
    agent.put("query.sh", "read -r line; : > \"$here/asked\"; sleep 1000");
    agent.ok("show", json!({})).await;
    let question = tokio::spawn(call(agent.service.peer().clone(), "section", cut));
    soon(async {
        while !agent.dir.path().join("asked").exists() {
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
    })
    .await;
    agent.ok("show", json!({})).await;
    let said = text(&soon(question).await.unwrap());
    assert!(
        said.contains("rebuilt") && !said.contains("that id"),
        "{said}"
    );
    agent.close().await;
}

#[tokio::test(flavor = "multi_thread")]
async fn a_client_with_channels_gets_every_message_pushed_and_nothing_twice() {
    let mut agent = Agent::with(true, true).await;
    let (mut tab, data) = agent.open().await;
    assert_eq!(data["messages_arrive"], "push");
    tab.send("a", "rounder", vec![pick(1)]).await;
    let event = agent.event().await;
    assert_eq!(event["meta"], json!({"kind": "message", "message_id": "1"}));
    let content = event["content"].as_str().unwrap();
    assert!(
        content.contains("\"rounder\"") && content.contains("plate.datum:42"),
        "{content}"
    );
    tab.message(MessageState::Delivered).await;
    // Waiting makes no sense now, so it does not.
    let (said, data) = agent.ok("inbox", json!({"wait_seconds": 100})).await;
    assert_eq!(data["messages"], json!([]));
    assert!(said.contains("Do not wait in inbox"), "{said}");
    agent.close().await;
}

/// Claude Code without channels drops a push silently, so the message itself is not pushed
/// before the agent has shown that pushes arrive.
#[tokio::test(flavor = "multi_thread")]
async fn a_message_is_pushed_only_after_the_agent_proved_that_pushes_arrive() {
    let mut agent = Agent::new().await;
    let (mut tab, _) = agent.open().await;

    // Nobody waits in the inbox: a notice goes out, without the message.
    tab.send("a", "first words", vec![]).await;
    let notice = agent.event().await;
    assert_eq!(notice["meta"]["kind"], "notice");
    assert!(!notice.to_string().contains("first words"), "{notice}");

    // An agent that never saw the notice loses nothing.
    let (said, _) = agent.ok("inbox", json!({"wait_seconds": 0})).await;
    assert!(said.contains("first words"), "{said}");

    tab.send("b", "second words", vec![]).await;
    let notice = agent.event().await;
    let code = notice["meta"]["push_code"].clone();
    let (said, data) = agent
        .ok("inbox", json!({"push_code": "nope", "wait_seconds": 0}))
        .await;
    assert!(said.contains("second words"), "{said}");
    assert_eq!(data["messages_arrive"], "inbox");

    // The code brings the messages that wait and turns pushing on.
    tab.send("c", "third words", vec![]).await;
    agent.event().await;
    let (said, data) = agent.ok("inbox", json!({"push_code": code})).await;
    assert!(said.contains("third words"), "{said}");
    assert_eq!(data["messages_arrive"], "push");
    tab.link(AgentLink::Push).await;
    tab.send("d", "fourth words", vec![]).await;
    let event = agent.event().await;
    assert_eq!(event["meta"]["message_id"], "4");
    let (_, data) = agent.ok("inbox", json!({})).await;
    assert_eq!(data["messages"], json!([]));
    agent.close().await;
}

/// An agent that stops waiting (the user pressed Esc) must not take a message with it.
#[tokio::test(flavor = "multi_thread")]
async fn a_cancelled_or_replaced_wait_swallows_no_message() {
    let agent = Agent::new().await;
    let (mut tab, _) = agent.open().await;
    let wait = |seconds: u64| {
        ClientRequest::CallToolRequest(CallToolRequest::new(params(
            "inbox",
            json!({"wait_seconds": seconds}),
        )))
    };
    let peer = agent.service.peer();
    let cancelled = peer
        .send_cancellable_request(wait(1000), PeerRequestOptions::no_options())
        .await
        .unwrap();
    tab.link(AgentLink::Polling).await;
    cancelled.cancel(None).await.unwrap();
    tab.link(AgentLink::NotListening).await;

    // Two waits: the older one comes back empty at once.
    let older = tokio::spawn(call(peer.clone(), "inbox", json!({"wait_seconds": 1000})));
    tab.link(AgentLink::Polling).await;
    let newer = tokio::spawn(call(peer.clone(), "inbox", json!({"wait_seconds": 1000})));
    let said = text(&soon(older).await.unwrap());
    assert!(said.contains("took over"), "{said}");
    tab.send("a", "still there?", vec![]).await;
    let said = text(&soon(newer).await.unwrap());
    assert!(said.contains("still there?"), "{said}");
    agent.close().await;
}

/// The same in the moment the message arrives: it is in an answer that is being written, or
/// already on its way, and the client ignores an answer it has cancelled the call of.
#[tokio::test(flavor = "multi_thread")]
async fn a_message_in_an_answer_that_was_cancelled_comes_again() {
    let agent = Agent::new().await;
    let (mut tab, _) = agent.open().await;
    let peer = agent.service.peer();
    for n in 0..60u64 {
        let wait = params("inbox", json!({"wait_seconds": 1000}));
        let cancelled = peer
            .send_cancellable_request(
                ClientRequest::CallToolRequest(CallToolRequest::new(wait)),
                PeerRequestOptions::no_options(),
            )
            .await
            .unwrap();
        tab.link(AgentLink::Polling).await;
        tab.send(&format!("c{n}"), &format!("words {n}."), vec![])
            .await;
        // From long before the answer to just after it.
        let until = std::time::Instant::now() + Duration::from_micros(n * 25);
        while std::time::Instant::now() < until {
            std::hint::spin_loop();
        }
        cancelled.cancel(None).await.unwrap();
        // The cancelled call may still be told that this one takes over, or the other way round.
        let got = async {
            loop {
                let (said, data) = agent.ok("inbox", json!({"wait_seconds": 1})).await;
                if data["messages"] != json!([]) {
                    break (said, data);
                }
            }
        };
        let got = tokio::time::timeout(Duration::from_secs(10), got).await;
        let (said, data) = got.unwrap_or_else(|_| panic!("message {n} is lost"));
        assert!(said.contains(&format!("words {n}.")), "{said}");
        assert_eq!(data["messages"].as_array().unwrap().len(), 1, "{said}");
    }
    agent.close().await;
}

/// `reply` without `inbox` ended a message that nobody had read.
#[tokio::test(flavor = "multi_thread")]
async fn a_message_is_read_before_it_is_answered() {
    let agent = Agent::new().await;
    let (mut tab, _) = agent.open().await;
    tab.send("a", "rounder", vec![]).await;
    tab.message(MessageState::Queued).await;
    let answer = json!({"message_id": 1, "text": "done"});
    let why = agent.refused("reply", answer.clone()).await;
    assert!(why.contains("call inbox first"), "{why}");
    let (said, _) = agent.ok("inbox", json!({"wait_seconds": 0})).await;
    assert!(said.contains("rounder"), "{said}");
    agent.ok("reply", answer).await;
    agent.close().await;
}

/// The session ends with the client, also in the middle of a wait: nothing stays behind.
#[tokio::test(flavor = "multi_thread")]
async fn a_client_that_leaves_during_a_call_ends_the_server_at_once() {
    let mut agent = Agent::new().await;
    let (mut tab, data) = agent.open().await;
    let peer = agent.service.peer().clone();
    let waiting = tokio::spawn(async move {
        peer.call_tool(params("inbox", json!({"wait_seconds": 1000})))
            .await
    });
    tab.link(AgentLink::Polling).await;
    agent.service.cancel().await.unwrap();
    assert!(soon(agent.server.wait()).await.unwrap().success());
    // The protocol library alone waits 5 s for the call, and says so when they are over. Told by
    // the order in the log and not by a clock: the end itself takes as long as the machine needs.
    let log = log(agent.dir.path());
    let (before, _) = log.split_once("session ends").expect("the end");
    assert!(!before.contains("timed out draining"), "{log}");
    assert!(soon(waiting).await.unwrap().is_err());
    let address = data["url"].as_str().unwrap().replace("http://", "");
    let address = address.trim_end_matches('/');
    assert!(tokio::net::TcpStream::connect(address).await.is_err());
}

/// The terminal window is closed in the middle of a build.
#[tokio::test(flavor = "multi_thread")]
async fn a_hangup_ends_the_server_with_everything_it_started() {
    let mut agent = Agent::new().await;
    agent.build("sleep 1000 & echo \"$!\" > \"$here/started\"; wait");
    let peer = agent.service.peer().clone();
    let design = agent.design();
    let opening = tokio::spawn(async move {
        peer.call_tool(params("open", json!({"design": design})))
            .await
    });
    let started = agent.dir.path().join("started");
    let grandchild = soon(async {
        loop {
            let text = std::fs::read_to_string(&started).unwrap_or_default();
            if let Ok(pid) = text.trim().parse::<i32>() {
                break pid;
            }
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
    })
    .await;
    assert_eq!(agent.files_left(), 1);
    let server = i32::try_from(agent.server.id().unwrap()).unwrap();
    // SAFETY: plain system calls on processes of this test; signal 0 only asks.
    unsafe { libc::kill(server, libc::SIGHUP) };
    assert!(soon(agent.server.wait()).await.unwrap().success());
    assert_eq!(agent.files_left(), 0);
    soon(async {
        while unsafe { libc::kill(grandchild, 0) } == 0 {
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
    })
    .await;
    let _ = soon(opening).await.unwrap();
}

#[tokio::test(flavor = "multi_thread")]
async fn a_viewer_that_cannot_start_says_what_is_missing() {
    let agent = Agent::new().await;
    std::fs::remove_dir(agent.dir.path().join("tmp")).unwrap();
    let open = json!({"design": agent.design()});
    let why = agent.refused("open", open.clone()).await;
    assert!(why.contains("TMPDIR") && !why.contains("port"), "{why}");
    std::fs::create_dir(agent.dir.path().join("tmp")).unwrap();
    agent.ok("open", open).await;
    agent.close().await;

    let taken = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
    let address = taken.local_addr().unwrap().to_string();
    let agent = Agent::started(true, false, &["--bind", &address]).await;
    let open = json!({"design": agent.design()});
    let why = agent.refused("open", open.clone()).await;
    for needed in [
        &format!("cannot listen on {address}"),
        "another --bind address",
    ] {
        assert!(why.contains(needed), "`{needed}` is missing in:\n{why}");
    }
    // Free again, it is that address and no other.
    drop(taken);
    let (_, data) = agent.ok("open", open).await;
    assert_eq!(data["url"], format!("http://{address}/"));
    agent.close().await;
}

/// A build that prints, and a print in this process, must not reach the protocol.
#[tokio::test(flavor = "multi_thread")]
async fn stdout_carries_the_protocol_and_nothing_else() {
    let agent = Agent::new().await;
    agent.build("echo noise; echo more noise >&2; good");
    agent.open().await;
    agent.ok("show", json!({})).await;
    #[cfg(target_os = "linux")]
    {
        // What a `println!` or the kernel's `cout` writes to is stderr.
        let pid = agent.server.id().unwrap();
        let fd = |n: u32| std::fs::read_link(format!("/proc/{pid}/fd/{n}")).unwrap();
        assert_eq!(fd(1), fd(2));
        assert_eq!(fd(0), Path::new("/dev/null"));
    }
    agent.close().await;
}

/// The same with the real child on an example of the repository: what the user clicks, what the
/// agent looks up and what it changes are one and the same bore.
#[cfg(feature = "occt")]
#[tokio::test(flavor = "multi_thread")]
async fn with_the_real_kernel_a_click_leads_to_the_source_and_back() {
    let agent = Agent::with(false, false).await;
    let example = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/sub_assembly.datum");
    let source = std::fs::read_to_string(example).unwrap();
    agent.put("sub_assembly.datum", &source);
    let design = agent.dir.path().join("sub_assembly.datum");
    let bore = 1 + source
        .lines()
        .position(|l| l.contains("bore_hole("))
        .unwrap();
    let (_, data) = agent.ok("open", json!({"design": design})).await;
    assert!(data["parts"]
        .as_array()
        .unwrap()
        .iter()
        .any(|p| p["name"] == "br/a"));

    let mut tab = Tab::connect(data["url"].as_str().unwrap()).await;
    let scene = tab.scene().await;
    let on_bore = [4.0, 0.0, 3.0];
    let face = (0u32..)
        .zip(&scene.faces)
        .find(|(_, f)| {
            matches!(f.surface, Surface::Cylinder { internal: true, .. })
                && (0..3).all(|i| (f.bbox.min[i]..=f.bbox.max[i]).contains(&on_bore[i]))
        })
        .expect("the bore of the base plate")
        .0;
    let seen = ViewState {
        generation: 1,
        ..ViewState::default()
    };
    let click = PickContext {
        scope: PickScope::Face,
        ..click_on(&scene, face, on_bore, &seen)
    };
    tab.send("a", "this hole must be 10 mm", vec![click]).await;
    let (said, _) = agent.ok("inbox", json!({"wait_seconds": 100})).await;
    println!("{said}");
    assert!(
        said.contains(&format!("source: sub_assembly.datum:{bore}:")),
        "{said}"
    );
    assert!(
        said.contains("plate, called from sub_assembly.datum:"),
        "{said}"
    );
    assert!(said.contains("the face: bore wall Ø8 mm"), "{said}");

    // The kernel names the same face, and its id measures it.
    let (said, data) = agent.ok("lookup", json!({"point": on_bore})).await;
    assert_eq!(data["face_id"], format!("face:{face}@1"), "{said}");
    let measure = json!({"a": data["face_id"]});
    let (_, data) = agent.ok("measure", measure.clone()).await;
    assert_eq!(data["measured"]["diameter"], 8.0);
    let (said, _) = agent.ok("section", json!({"plane": "z=3"})).await;
    assert!(said.contains("circle Ø8 mm, centre (0, 0, 3)"), "{said}");

    let result = agent
        .call(
            "render",
            json!({"view": "iso", "parts": ["br/a"], "color_by": "part"}),
        )
        .await;
    let said = text(&result);
    assert_ne!(result.is_error, Some(true), "{said}");
    assert!(said.contains("br/a") && said.contains("100 %"), "{said}");
    // "iVBOR…" is how a PNG starts.
    assert!(result.content[1]
        .as_image()
        .unwrap()
        .data
        .starts_with("iVBORw0KGgo"));

    agent.put(
        "sub_assembly.datum",
        source.replacen("axis), 8.0mm, axis)", "axis), 10.0mm, axis)", 1),
    );
    agent.ok("show", json!({})).await;
    let why = agent.refused("measure", measure).await;
    assert!(
        why.contains("from build 1, the scene is now build 2"),
        "{why}"
    );
    let (_, data) = agent.ok("lookup", json!({"point": [5, 0, 3]})).await;
    assert_eq!(data["face"]["surface"]["radius"], 5.0);
    agent
        .ok("reply", json!({"message_id": 1, "text": "Done: 10 mm."}))
        .await;
    let answered = tab.message(MessageState::Answered).await;
    assert_eq!(answered.replies, ["Done: 10 mm."]);
    agent.close().await;
}

// Value: protects=a value from the panel changes the real geometry of a whole design, and every
// tool that speaks of it says so first; fails_when=one tool answers about tried geometry without a
// word, or the value does not reach the kernel; why_new=whole designs had no parameters;
// seam=none; no_claim=speed
#[cfg(feature = "occt")]
#[tokio::test(flavor = "multi_thread")]
async fn with_the_real_kernel_every_answer_about_tried_values_says_so() {
    let agent = Agent::with(false, false).await;
    agent.put("plate.datum", MACHINE);
    let (mut tab, data) = agent.open().await;
    let measured = async || {
        let (said, data) = agent.ok("measure", json!({"a": "plate"})).await;
        let z = |end: &str| data["measured"]["bbox"][end][2].as_f64().unwrap();
        (said, z("max") - z("min"))
    };
    let height = measured().await.1;
    assert!((height - 18.0).abs() < 1e-3, "{height}");
    let status = tab.tries(&[("c.tb", "4mm"), ("plate.w", "40mm")]).await;
    let (said, height) = measured().await;
    assert!(said.starts_with("TRIED VALUES: build 2"), "{said}");
    assert!((height - 24.0).abs() < 1e-3, "{height}");
    // One that connects now gets the build with those values.
    let scene = Tab::connect(data["url"].as_str().unwrap())
        .await
        .scene()
        .await;
    let view = seen_from(&scene, [1.0, -1.0, 0.8], [800.0, 600.0], false);
    let click = click_on(&scene, 0, scene.faces[0].centroid, &view);
    assert_eq!(click.generation, status.generation);
    tab.send("a", "what is this?", vec![click]).await;
    agent.ok("inbox", json!({"wait_seconds": 100})).await;
    for (tool, args) in [
        ("lookup", json!({"point": [15, 0, 3]})),
        ("section", json!({"plane": "z=3"})),
        ("render", json!({"view": "iso"})),
        ("user_view", json!({"message_id": 1})),
    ] {
        let result = agent.call(tool, args).await;
        let said = text(&result);
        assert_ne!(result.is_error, Some(true), "{tool}: {said}");
        assert!(said.starts_with("TRIED VALUES: build 2"), "{tool}: {said}");
        assert!(
            said.contains("plate.w = 40mm (30mm in the source"),
            "{tool}: {said}"
        );
    }
    agent.close().await;
}

// Value: protects=the agent is never sent to fix a source that has no error: when the values the user
// tries fail, every answer names them, says what is on screen, and that nothing is to be done; and
// when the source is another one too, neither is blamed; fails_when=a failed build alone makes an
// answer say "fix the errors", in any tool; why_new=seen in a review; seam=none; no_claim=crashes
#[cfg(feature = "occt")]
#[tokio::test(flavor = "multi_thread")]
async fn values_that_fail_are_not_for_the_agent_to_fix() {
    let agent = Agent::with(false, false).await;
    let source = MACHINE.replace(
        "{\n    return",
        "{\n    require(c.wall <= 10mm);\n    return",
    );
    agent.put("plate.datum", &source);
    let (mut tab, _) = agent.open().await;
    let tools = [
        ("measure", json!({"a": "plate"})),
        ("lookup", json!({"point": [15, 0, 3]})),
        ("section", json!({"plane": "z=3"})),
        ("render", json!({"view": "iso"})),
        ("inbox", json!({"wait_seconds": 100})),
    ];
    let fails = |build: u64| format!("TRIED VALUES FAIL: build {build} failed with values");
    let named = "c.tb = 12mm (3mm in the source, plate.datum:3)";
    let mut sent = 0;
    for (with, shown) in [
        (None, "Build 1, which is still on screen, was made from the source as it is now, and without any such value."),
        (Some("5mm"), "Build 3, which is still on screen, was made from the source as it is now, with c.tb = 5mm."),
    ] {
        if let Some(value) = with {
            tab.tries(&[("c.tb", value)]).await;
        }
        tab.tries_in_vain("c.tb", "12mm").await;
        sent += 1;
        tab.send(&sent.to_string(), "hm", vec![]).await;
        tab.message(MessageState::Queued).await;
        let build = if with.is_some() { 4 } else { 2 };
        for (tool, args) in tools.clone() {
            let result = agent.call(tool, args).await;
            let said = text(&result);
            assert_ne!(result.is_error, Some(true), "{tool}: {said}");
            assert!(
                tool == "inbox" || said.starts_with(&fails(build)),
                "{tool}: {said}"
            );
            for needed in [
                &*fails(build),
                named,
                shown,
                "there is nothing to fix in the source",
            ] {
                assert!(
                    said.contains(needed),
                    "{tool}: `{needed}` is missing in:\n{said}"
                );
            }
            assert!(
                !said.contains("STALE") && !said.contains("Fix the"),
                "{tool}: {said}"
            );
            // With a picture there is no data.
            if let Some(data) = result.structured_content.filter(|_| tool != "inbox") {
                assert_eq!(data["stale"], false);
                assert_eq!(data["tried_and_failed"][0]["to"], "12mm");
                let tried = data["tried"].as_array().unwrap().len();
                assert_eq!(tried, usize::from(with.is_some()));
            }
        }
    }
    let said = agent.refused("show", json!({})).await;
    assert!(
        said.starts_with(&fails(5)) && said.contains("REJECTED: build 5 has 1 error."),
        "{said}"
    );
    assert!(
        said.contains(named) && said.contains("still shows build 3"),
        "{said}"
    );
    assert!(!said.contains("Fix the source"), "{said}");

    // Now it can be either.
    let both = |said: &str| {
        assert!(
            said.contains(named)
                && said.contains("may be these values that fail and not your source"),
            "{said}"
        );
        assert!(
            !said.contains("nothing to fix") && !said.contains("Fix the"),
            "{said}"
        );
    };
    agent.put(
        "plate.datum",
        source.replace("5mm, datum_z", "6mm, datum_z"),
    );
    let (first, said) = agent.stale().await;
    assert!(
        first && said.contains("older than the source: plate.datum was changed after it"),
        "{said}"
    );
    both(&said);
    let said = agent.refused("show", json!({})).await;
    both(&said);
    assert!(
        said.contains("If it is the source, fix it and call show again."),
        "{said}"
    );
    // Without a value it is the source.
    tab.say(&ClientMsg::ResetParams).await;
    tab.scene().await;
    agent.put("plate.datum", source.replace("= 3mm", "= 13mm"));
    let said = agent.refused("show", json!({})).await;
    assert!(
        said.starts_with("REJECTED") && said.contains("Fix the source and call show again."),
        "{said}"
    );
    let (_, said) = agent.stale().await;
    assert!(said.ends_with("Fix the errors and call show."), "{said}");
    agent.close().await;
}

/// Known points of a real part are in the picture where the viewer's camera had them: the corners
/// of the plate, the rim of its bore, the click. From the side, in perspective, wide, tall, cut.
#[cfg(feature = "occt")]
#[tokio::test(flavor = "multi_thread")]
async fn the_picture_has_everything_where_the_user_saw_it() {
    let agent = Agent::with(false, false).await;
    agent.put(
        "plate.datum",
        "fn main() { process fdm; emit plate(); }\n\
         fn plate() -> Solid {\n\
             let body = box(40mm, 30mm, 8mm);\n\
             let bore = move(cylinder(12mm, 12mm, datum_z()), 25mm, 12mm, -2mm);\n\
             return cut(body, bore);\n\
         }\n",
    );
    let (mut tab, scene) = {
        let (_, data) = agent.ok("open", json!({"design": agent.design()})).await;
        let mut tab = Tab::connect(data["url"].as_str().unwrap()).await;
        let scene = tab.scene().await;
        (tab, scene)
    };
    let bore = |f: &datum_view_proto::Face| matches!(f.surface, Surface::Cylinder { .. });
    let wall = (0u32..).zip(&scene.faces).find(|(_, f)| bore(f)).unwrap().0;
    // Through the middle of the bore, the front half gone.
    let cut = SectionPlane {
        normal: [0.0, -1.0, 0.0],
        offset: -12.0,
    };
    let mut id = 0;
    for perspective in [false, true] {
        for size in [[1100.0, 620.0], [480.0, 830.0]] {
            for section in [None, Some(cut)] {
                let view = ViewState {
                    section,
                    ..seen_from(&scene, [0.5, -1.0, 1.1], size, perspective)
                };
                // On the far side of the wall, which is the one that can be seen.
                let a: f64 = 100f64.to_radians();
                let on_wall = [25.0 + 6.0 * a.cos(), 12.0 + 6.0 * a.sin(), 6.0];
                let pick = click_on(&scene, wall, on_wall, &view);
                tab.send_from(&format!("{id}"), "wider", vec![pick], view.clone())
                    .await;
                id += 1;
                agent.ok("inbox", json!({"wait_seconds": 100})).await;
                let result = agent.call("user_view", json!({"message_id": id})).await;
                let seen = pictures(&result).remove(0);
                let what = format!("perspective {perspective}, {size:?}, {section:?}");
                let at = |p: [f64; 3]| seen.at_point(&view, p);
                assert_eq!(at(on_wall), "red", "{what}:\n{}", seen.said);

                // Three pixels to each side of a border, in mm.
                let hair =
                    3.0 / 1500.0 * view.camera.unwrap().height * (size[0] / size[1]).max(1.0);
                // Corners on the outline, each with a point just inside and one just outside.
                let front = if section.is_some() { 12.0 } else { 0.0 };
                let (h, k) = (2.0 * hair, 4.0 * hair);
                for (inside, outside) in [
                    ([h, front + k, 8.0], [-h, front + k, 8.0]),
                    ([h, 30.0 - k, 8.0], [-h, 30.0 - k, 8.0]),
                    ([h, 30.0 - k, 8.0], [h, 30.0 + k, 8.0]),
                    ([40.0 - h, 30.0 - k, 8.0], [40.0 - h, 30.0 + k, 8.0]),
                    // The side is seen at a low angle.
                    ([40.0, 30.0 - 2.0 * k, k], [40.0, 30.0 + k, k]),
                    ([40.0, 30.0 - 2.0 * k, k], [40.0, 30.0 - 2.0 * k, -h]),
                    ([h, front, h], [-h, front, h]),
                    ([h, front, h], [h, front, -h]),
                ] {
                    let colors = [at(inside), at(outside)];
                    let plate = colors[0].starts_with("light") || colors[0] == "dark gray";
                    assert!(
                        plate && colors[1] == "white",
                        "{what}: {inside:?} {colors:?}"
                    );
                }
                // The rim of the bore on the top face.
                for k in 0..24 {
                    let a = (f64::from(k) * 15.0 + 4.0).to_radians();
                    let on = |r: f64| [25.0 + r * a.cos(), 12.0 + r * a.sin(), 8.0];
                    let cut_away = section.is_some() && on(6.0)[1] < 12.0 + 4.0 * hair;
                    if !cut_away {
                        assert!(at(on(6.0 + 3.0 * hair)).starts_with("light"), "{what}: {k}");
                        assert!(
                            !at(on(6.0 - 3.0 * hair)).starts_with("light"),
                            "{what}: {k}"
                        );
                    }
                }
                // The cut surface left and right of the bore, between top and bottom.
                if section.is_some() {
                    for (x, z) in [(1.0, 1.0), (18.5, 7.0), (31.5, 1.0), (39.0, 7.0)] {
                        assert_eq!(at([x, 12.0, z]), "dark gray", "{what}: {x} {z}");
                    }
                    assert_eq!(at([25.0, 12.0, 8.5]), "red", "{what}");
                    assert!(
                        seen.said
                            .contains("cut material, where the cut plane goes through: plate"),
                        "{}",
                        seen.said
                    );
                } else {
                    assert!(!seen.said.contains("dark gray"), "{}", seen.said);
                }
            }
        }
    }
    agent.close().await;
}

/// The agent puts another cut around the first step between two clicks. The steps that were there
/// before are the same things, further down in the tree and on other lines.
#[cfg(feature = "occt")]
#[tokio::test(flavor = "multi_thread")]
async fn things_keep_their_colour_when_the_source_around_them_changes() {
    let agent = Agent::with(false, false).await;
    let plate = |slot: &str, slotted: &str, result: &str| {
        format!(
            "fn main() {{ process fdm; emit plate(); }}\n\
             fn plate() -> Solid {{\n{slot}\
                 let body = box(40mm, 30mm, 8mm);\n\
                 let bore = move(cylinder(12mm, 12mm, datum_z()), 25mm, 12mm, -2mm);\n{slotted}\
                 return cut({result}, bore);\n\
             }}\n"
        )
    };
    agent.put("plate.datum", plate("", "", "body"));
    let (mut tab, _) = {
        let (_, data) = agent.ok("open", json!({"design": agent.design()})).await;
        (Tab::connect(data["url"].as_str().unwrap()).await, data)
    };
    let before = tab.scene().await;
    let slot = "let slot = move(box(4mm, 40mm, 4mm), 5mm, -5mm, 6mm);\n";
    let slotted = "let slotted = cut(body, slot);\n";
    agent.put("plate.datum", plate(slot, slotted, "slotted"));
    agent.ok("show", json!({})).await;
    let after = tab.scene().await;

    let on = |scene: &Scene, name: &str, at: [f64; 3]| {
        let view = seen_from(scene, [0.5, -1.0, 1.1], [1000.0, 700.0], false);
        let there = |f: &datum_view_proto::Face| {
            scene.nodes[f.node as usize].name == name
                && (0..3).all(|k| (f.bbox.min[k] - 1e-3..=f.bbox.max[k] + 1e-3).contains(&at[k]))
        };
        let face = (0u32..).zip(&scene.faces).find(|(_, f)| there(f));
        click_on(scene, face.unwrap().0, at, &view)
    };
    // Its other end is cut off, so even the face is not quite the same.
    let top = PickContext {
        scope: PickScope::Face,
        ..on(&before, "body", [35.0, 25.0, 8.0])
    };
    let a = 100f64.to_radians();
    let wall = [25.0 + 6.0 * a.cos(), 12.0 + 6.0 * a.sin(), 6.0];
    let picks = vec![
        on(&before, "bore", wall),
        top,
        on(&after, "slot", [7.0, 10.0, 6.0]),
    ];
    let view = picks[2].view.clone().unwrap();
    let two = vec![picks[0].clone(), on(&after, "body", [35.0, 25.0, 8.0])];
    tab.send_from("a", "as deep as this", picks, view.clone())
        .await;
    agent.ok("inbox", json!({"wait_seconds": 100})).await;
    let result = agent.call("user_view", json!({"message_id": 1})).await;
    let seen = pictures(&result);
    let colour = |i: usize, what: &str| {
        let line = seen[i].said.lines().find(|l| l.contains(what));
        let line = line.unwrap_or_else(|| panic!("no {what} in:\n{}", seen[i].said));
        line.split(" (").next().unwrap().trim().to_string()
    };
    for i in [1, 2] {
        assert_eq!(colour(i, "FIRST PICK: bore in plate"), "red");
        assert_eq!(colour(i, "SECOND PICK: the picked face of body"), "blue");
        assert_eq!(colour(i, ")  body in plate"), colour(0, ")  body in plate"));
    }
    assert_eq!(colour(2, "THIRD PICK: slot"), "green");
    let said = text(&result);
    assert!(
        said.contains(
            "The same thing has the same colour in every picture, in builds 1 and 2 as far as it \
             could be recognised; what made"
        ),
        "{said}"
    );

    // What is in one build only is named, as its colour promises nothing.
    tab.send_from("b", "further from that", two, view).await;
    agent.ok("inbox", json!({"wait_seconds": 100})).await;
    let said = text(&agent.call("user_view", json!({"message_id": 2})).await);
    assert!(
        said.contains("as far as it could be recognised (not found in the other: slot in plate of build 2); what made"),
        "{said}"
    );
    agent.close().await;
}

/// Ordinary edits of the source while one part is shown alone: errors of the source, with their
/// place, and not a crash of datum.
#[cfg(feature = "occt")]
#[tokio::test(flavor = "multi_thread")]
async fn a_part_function_that_changed_is_a_rejected_source() {
    let agent = Agent::with(false, false).await;
    let source = "fn main() { process fdm; emit plate(); }\n\
                  fn plate(w: Length = 20mm) -> Solid { return box(w, w, w); }\n";
    agent.put("plate.datum", source);
    let open = json!({"design": agent.design(), "function": "plate"});
    agent.ok("open", open).await;
    for (from, to, code) in [
        ("plate(", "base(", "E0473"),
        ("= 20mm", "= 20mm, on: Solid", "E0475"),
    ] {
        agent.put("plate.datum", source.replace(from, to));
        let why = agent.refused("show", json!({})).await;
        assert!(
            why.starts_with("REJECTED") && why.contains(code) && !why.contains("bug in datum"),
            "{why}"
        );
    }
    agent.put("plate.datum", source);
    agent.ok("show", json!({})).await;
    agent.close().await;
}

// Value: protects=the answer to an agent names what an imported assembly left out; fails_when=the warning is lost between the build and the answer; why_new=the surface went without a word; seam=none; no_claim=the other commands (cli_written_files.rs).
/// A supplier's assembly with a surface left over beside its solid.
#[cfg(feature = "occt")]
#[tokio::test(flavor = "multi_thread")]
async fn a_surface_an_assembly_leaves_out_is_named_in_the_answer() {
    let agent = Agent::with(false, false).await;
    let file = "../datum-occt/tests/fixtures/solid_and_sheet.step";
    let file = Path::new(env!("CARGO_MANIFEST_DIR")).join(file);
    std::fs::copy(file, agent.dir.path().join("a.step")).unwrap();
    agent.put(
        "plate.datum",
        "import_assembly a \"a.step\";\nfn main() { process fdm; emit a; }\n",
    );
    let (said, data) = agent.ok("open", json!({"design": agent.design()})).await;
    assert!(
        said.contains("W0448") && said.contains("in `Open CASCADE STEP translator 7.9 1.2`"),
        "{said}"
    );
    assert_eq!(data["warnings"][0]["code"], "W0448", "{data}");
    agent.close().await;
}

/// A bought part from a STEP file: no operation lost its history, there never was one.
#[cfg(feature = "occt")]
#[tokio::test(flavor = "multi_thread")]
async fn an_imported_body_is_said_to_come_from_a_file() {
    let agent = Agent::with(false, false).await;
    let cube = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/vendor/cube.step");
    std::fs::copy(cube, agent.dir.path().join("cube.step")).unwrap();
    agent.put(
        "plate.datum",
        "import_geometry cube \"cube.step\";\nfn main() { process fdm; emit cube; }\n",
    );
    let (said, data) = agent.ok("open", json!({"design": agent.design()})).await;
    let url = data["url"].as_str().unwrap().to_string();
    assert!(said.contains("6 are of bodies read from a file"), "{said}");
    let (said, data) = agent.ok("lookup", json!({"point": [10, 10, 20]})).await;
    assert!(
        said.contains("datum did not build this body") && !said.contains("approximate"),
        "{said}"
    );
    assert_eq!(data["stale"], false);

    // The picture tells its faces apart all the same.
    let mut tab = Tab::connect(&url).await;
    let scene = tab.scene().await;
    let view = seen_from(&scene, [1.0, -1.0, 1.0], [800.0, 600.0], false);
    let on_top =
        |f: &datum_view_proto::Face| f.centroid[2] > f.bbox.max[2] - 1e-6 && f.bbox.min[2] > 19.0;
    let top = (0u32..)
        .zip(&scene.faces)
        .find(|(_, f)| on_top(f))
        .unwrap()
        .0;
    let click = PickContext {
        scope: PickScope::Face,
        ..click_on(&scene, top, scene.faces[top as usize].centroid, &view)
    };
    tab.send_from("a", "a hole here", vec![click], view).await;
    agent.ok("inbox", json!({"wait_seconds": 100})).await;
    let seen = pictures(&agent.call("user_view", json!({"message_id": 1})).await).remove(0);
    assert!(
        seen.said
            .contains("when they clicked a face of cube (red, first pick)")
            && seen.said.contains(&format!(
                "FIRST PICK: the picked face of cube  face:{top}@1"
            ))
            && seen.said.contains("light yellow"),
        "{}",
        seen.said
    );

    // The file is a source like any other: the same bytes again are no change, others are.
    let step = agent.dir.path().join("cube.step");
    let mut text = std::fs::read(&step).unwrap();
    std::fs::write(&step, &text).unwrap();
    let (_, data) = agent.ok("lookup", json!({"point": [10, 10, 20]})).await;
    assert_eq!(data["stale"], false);
    text.push(b'\n');
    std::fs::write(&step, text).unwrap();
    let (said, _) = agent.ok("lookup", json!({"point": [10, 10, 20]})).await;
    assert!(said.starts_with("STALE: cube.step was changed"), "{said}");
    agent.close().await;
}

/// The letters of a font are read when the design is loaded: another file under the same name
/// makes the picture old, the same file written again does not.
#[cfg(feature = "occt")]
#[tokio::test(flavor = "multi_thread")]
async fn a_replaced_font_makes_the_picture_old() {
    let agent = Agent::with(false, false).await;
    let fonts = Path::new(env!("CARGO_MANIFEST_DIR")).join("../datum-core/tests/fixtures/fonts");
    let font = |name: &str| agent.put("brand.ttf", std::fs::read(fonts.join(name)).unwrap());
    font("NotoSans-subset.ttf");
    agent.put(
        "plate.datum",
        "import_font brand \"brand.ttf\";\n\
         fn main() { process fdm; emit box(20mm, 20mm, 20mm); }\n",
    );
    agent.ok("open", json!({"design": agent.design()})).await;
    let at = json!({"point": [10, 10, 20]});
    font("NotoSans-subset.ttf");
    let (_, data) = agent.ok("lookup", at.clone()).await;
    assert_eq!(data["stale"], false);
    font("NotoSans-subset.otf");
    let (said, _) = agent.ok("lookup", at).await;
    assert!(said.starts_with("STALE: brand.ttf was changed"), "{said}");
    agent.close().await;
}

// Value: protects=the picture is old when a link of an import leads to another file, though the
// file it was made from is as it was; fails_when=only that file is watched; why_new=the loader
// keeps the real path alone; seam=LoadedModule::asset_paths, Sources::links; no_claim=links on the
// way to a module
#[cfg(all(feature = "occt", unix))]
#[tokio::test(flavor = "multi_thread")]
async fn a_link_to_another_file_makes_the_picture_old() {
    let agent = Agent::with(false, false).await;
    let fixtures = Path::new(env!("CARGO_MANIFEST_DIR")).join("..");
    let put = |name: &str, from: &str| {
        agent.put(name, std::fs::read(fixtures.join(from)).unwrap());
    };
    let fonts = "datum-core/tests/fixtures/fonts";
    put("a.ttf", &format!("{fonts}/NotoSans-subset.ttf"));
    put("b.ttf", &format!("{fonts}/NotoSans-subset.otf"));
    put("a.step", "../examples/vendor/cube.step");
    put("b.step", "../examples/vendor/plug.step");
    let link = |name: &str, to: &str| {
        let link = agent.dir.path().join(name);
        let _ = std::fs::remove_file(&link);
        std::os::unix::fs::symlink(to, link).unwrap();
    };
    agent.put(
        "plate.datum",
        "import_font brand \"brand.ttf\";\nimport_geometry cube \"cube.step\";\n\
         fn main() { process fdm; emit cube; }\n",
    );
    let at = json!({"point": [10, 10, 20]});
    for (name, one, other) in [
        ("brand.ttf", "a.ttf", "b.ttf"),
        ("cube.step", "a.step", "b.step"),
    ] {
        link("brand.ttf", "a.ttf");
        link("cube.step", "a.step");
        agent.ok("open", json!({"design": agent.design()})).await;
        link(name, one);
        let (_, data) = agent.ok("lookup", at.clone()).await;
        assert_eq!(data["stale"], false, "{name}");
        link(name, other);
        let (said, _) = agent.ok("lookup", at.clone()).await;
        assert!(
            said.starts_with(&format!("STALE: {name} was changed")),
            "{said}"
        );
    }
    // And when a link takes the place of the file itself, to one with the same in it.
    std::fs::remove_file(agent.dir.path().join("brand.ttf")).unwrap();
    put("brand.ttf", &format!("{fonts}/NotoSans-subset.ttf"));
    link("cube.step", "a.step");
    agent.ok("open", json!({"design": agent.design()})).await;
    let (_, data) = agent.ok("lookup", at.clone()).await;
    assert_eq!(data["stale"], false);
    link("brand.ttf", "a.ttf");
    let (said, _) = agent.ok("lookup", at).await;
    assert!(said.starts_with("STALE: brand.ttf was changed"), "{said}");
    agent.close().await;
}

/// What could not be meshed may lie right where the question points, so the answer says that it
/// was not looked at.
#[cfg(feature = "occt")]
#[tokio::test(flavor = "multi_thread")]
async fn an_answer_says_which_part_it_could_not_look_at() {
    let agent = Agent::with(false, false).await;
    let source = |bad: &str| {
        format!(
            "fn pair() -> Solid {{\n    let post = box(9mm, 9mm, 9mm);\n    \
             let bad = move({bad}, 30mm, 0mm, 0mm);\n    return union(post, bad);\n}}\n\
             fn main() {{ process fdm; emit pair(); }}\n"
        )
    };
    // Built, but no mesh can follow it: so far from the origin there is one number every 0.125 mm.
    let far = "move(cylinder(20mm, 5mm, datum_z()), 1000000000000000mm, 0mm, 0mm)";
    agent.put("plate.datum", source(far));
    agent.ok("open", json!({"design": agent.design()})).await;
    let questions = [
        ("section", json!({"plane": "x=40"}), "cuts nothing"),
        ("section", json!({"plane": "z=2"}), "cuts 1 part"),
        (
            "lookup",
            json!({"point": [40, 10, 5]}),
            "mm away from the nearest face",
        ),
    ];
    let without = "Without `bad`, which was built but could not be meshed";
    for (tool, args, says) in &questions {
        let (said, data) = agent.ok(tool, args.clone()).await;
        assert!(said.starts_with(without) && said.contains(says), "{said}");
        assert_eq!(data["without"].as_array().unwrap().len(), 1, "{data}");
    }
    agent.put("plate.datum", source("box(20mm, 20mm, 5mm)"));
    agent.ok("show", json!({})).await;
    for (tool, args, _) in &questions {
        let (said, data) = agent.ok(tool, args.clone()).await;
        assert!(!said.contains("Without"), "{said}");
        assert_eq!(data["without"], json!([]));
    }
    agent.close().await;
}

/// Claude Code asks every stdio server for protocol 2026-07-28 first, and does not register a
/// server that takes it as a channel. Ours must refuse it and still offer the handshake.
#[tokio::test(flavor = "multi_thread")]
async fn the_protocol_revision_without_channels_is_refused() {
    let dir = folder();
    let mut server = spawn(dir.path(), true, &[]);
    let mut lines = BufReader::new(server.stdout.take().unwrap()).lines();
    let mut input = server.stdin.take().unwrap();
    async fn ask(input: &mut ChildStdin, frame: Value) {
        soon(input.write_all(format!("{frame}\n").as_bytes()))
            .await
            .unwrap();
    }
    let meta = json!({
        "io.modelcontextprotocol/protocolVersion": "2026-07-28",
        "io.modelcontextprotocol/clientCapabilities": {},
        "io.modelcontextprotocol/clientInfo": {"name": "claude-code", "version": "2"},
    });
    ask(
        &mut input,
        json!({"jsonrpc": "2.0", "id": 0, "method": "server/discover", "params": {"_meta": meta}}),
    )
    .await;
    let answer: Value =
        serde_json::from_str(&soon(lines.next_line()).await.unwrap().unwrap()).unwrap();
    assert_eq!(answer["error"]["code"], -32022, "{answer}");
    let supported = answer["error"]["data"]["supported"].as_array().unwrap();
    assert!(!supported.is_empty() && !supported.contains(&json!("2026-07-28")));

    ask(
        &mut input,
        json!({"jsonrpc": "2.0", "id": 1, "method": "initialize", "params": {
            "protocolVersion": "2025-11-25", "capabilities": {},
            "clientInfo": {"name": "claude-code", "version": "2"}}}),
    )
    .await;
    let answer: Value =
        serde_json::from_str(&soon(lines.next_line()).await.unwrap().unwrap()).unwrap();
    assert_eq!(answer["result"]["protocolVersion"], "2025-11-25");
    assert_eq!(
        answer["result"]["capabilities"]["experimental"][CHANNEL],
        json!({})
    );
    drop(input);
    assert!(soon(server.wait()).await.unwrap().success());
}
