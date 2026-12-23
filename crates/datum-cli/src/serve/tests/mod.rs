//! The server against a child that does what each test tells it
//! (`tests/fixtures/fake_datum.sh`). Tests meet the child at pause points (named pipes) and
//! wait for events, never for time.

mod builds;
mod messages;
mod mounting;
mod params;
mod queries;
mod render;
mod scenes;
mod tabs;

use std::collections::BTreeMap;
use std::fs::File;
use std::future::Future;
use std::io::Write;
use std::path::{Path, PathBuf};
use std::time::Duration;

use datum_view_proto::{
    encode_scene, BuildState, MessageRecord, Node, NodeRole, PickContext, PickScope, Query, Scene,
    SourceRef, Target, ViewState, ViewerMessage,
};

use super::handle::{Shown, Unread};
use super::*;
use crate::display::protocol::Summary;

/// Fail instead of hanging when something never comes.
async fn soon<T>(what: impl Future<Output = T>) -> T {
    tokio::time::timeout(Duration::from_secs(60), what)
        .await
        .expect("it never came")
}

/// A design folder, its fake child and a session that has it open.
struct Bench {
    dir: tempfile::TempDir,
    session: SessionHandle,
}

impl Bench {
    async fn new() -> Self {
        Self::with(|_| {}).await
    }

    async fn with(change: impl FnOnce(&mut SessionConfig)) -> Self {
        let dir = tempfile::tempdir().unwrap();
        // Its own project file, so one further up is not looked for.
        std::fs::write(dir.path().join("datum.toml"), "").unwrap();
        std::fs::write(dir.path().join("design.datum"), DESIGN).unwrap();
        let mut cfg = SessionConfig::new().unwrap();
        cfg.datum_exe = fake_datum();
        change(&mut cfg);
        let bench = Bench {
            session: start(cfg).await.unwrap(),
            dir,
        };
        bench.scene("first", &Summary::default());
        bench.build("good");
        bench.query("answer");
        bench.session.open(bench.plain()).await.unwrap();
        bench
    }

    fn path(&self, name: &str) -> PathBuf {
        self.dir.path().join(name)
    }

    fn plain(&self) -> Open {
        Open {
            design: self.path("design.datum"),
            panel: None,
        }
    }

    /// What the next build child does.
    fn build(&self, script: &str) {
        self.put("build.sh", script.as_bytes());
    }

    /// What the next query child does.
    fn query(&self, script: &str) {
        self.put("query.sh", script.as_bytes());
    }

    /// What the next `good` build produces: a scene with this title and one part.
    fn scene(&self, title: &str, summary: &Summary) {
        self.put("scene.bin", &encode_scene(&scene(title)).unwrap());
        self.put("summary.json", &serde_json::to_vec(summary).unwrap());
    }

    /// Replaced in one step: a child may still be reading the old one.
    fn put(&self, name: &str, bytes: &[u8]) {
        let new = self.path("new");
        std::fs::write(&new, bytes).unwrap();
        std::fs::rename(new, self.path(name)).unwrap();
    }

    /// A pause point for `meet <name>`.
    fn pause_point(&self, name: &str) -> PausePoint {
        let path = self.path(name);
        let status = std::process::Command::new("mkfifo").arg(&path).status();
        assert!(status.unwrap().success());
        PausePoint(path)
    }

    fn read(&self, name: &str) -> String {
        std::fs::read_to_string(self.path(name)).unwrap()
    }

    fn build_pid(&self) -> i32 {
        self.read("build.pid").trim().parse().unwrap()
    }

    /// `show`, and it must be a good build.
    async fn show(&self) -> Shown {
        let shown = soon(self.session.show()).await.unwrap();
        assert!(
            matches!(shown.status.state, BuildState::Done { .. }),
            "{:?}",
            shown.status.state
        );
        shown
    }

    async fn state(&self) -> BuildState {
        soon(self.session.show()).await.unwrap().status.state
    }

    async fn send(&self, id: &str, generation: u64) -> MessageRecord {
        self.session
            .send_message(message(id, generation))
            .await
            .unwrap()
    }
}

struct PausePoint(PathBuf);

/// The child, held at a pause point.
struct Held(File);

impl PausePoint {
    /// Wait until the child is there. Asked again and again: a plain open could not be given up.
    async fn reached(&self) -> Held {
        let mut pipe = File::options();
        std::os::unix::fs::OpenOptionsExt::custom_flags(&mut pipe, libc::O_NONBLOCK);
        pipe.write(true);
        soon(async {
            loop {
                match pipe.open(&self.0) {
                    Ok(there) => return Held(there),
                    Err(e) => assert_eq!(e.raw_os_error(), Some(libc::ENXIO), "{e}"),
                }
                tokio::time::sleep(Duration::from_millis(1)).await;
            }
        })
        .await
    }
}

impl Held {
    fn release(mut self) {
        self.0.write_all(b"\n").unwrap();
    }
}

fn fake_datum() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/fake_datum.sh")
}

/// Whether a process with this id is there, as a zombie too.
fn alive(pid: i32) -> bool {
    // SAFETY: signal 0 only asks.
    unsafe { libc::kill(pid, 0) == 0 }
}

const DESIGN: &str = "\
fn main() { process fdm; emit plate(); }
fn plate(w: Length = 20mm, turn: Angle = 90deg, h: Length = w / 2) -> Solid {
    return box(w, w, h);
}
";

fn scene(title: &str) -> Scene {
    Scene {
        title: title.into(),
        nodes: vec![node(None, NodeRole::Part, "plate", 3)],
        ..Scene::default()
    }
}

fn node(parent: Option<u32>, role: NodeRole, name: &str, line: u32) -> Node {
    Node {
        parent,
        role,
        name: name.into(),
        kind: "box".into(),
        source: Some(SourceRef {
            file: "design.datum".into(),
            line,
            end_line: line,
            ..SourceRef::default()
        }),
        chain: Vec::new(),
        copy: None,
        bbox: None,
    }
}

fn message(id: &str, generation: u64) -> ViewerMessage {
    ViewerMessage {
        client_id: id.into(),
        text: format!("move this ({id})"),
        picks: vec![PickContext {
            generation,
            scope: PickScope::Part,
            path: Vec::new(),
            face: None,
            point: Some([1.0, 2.0, 3.0]),
            node: 0,
            face_index: None,
            view: None,
        }],
        measurements: vec![],
        parameters: vec![],
        view: ViewState::default(),
    }
}

fn measure() -> Query {
    Query::Measure {
        a: Target::Face { face: 0 },
        b: None,
    }
}

fn pins(pins: &[(&str, &str)]) -> BTreeMap<String, String> {
    pins.iter()
        .map(|(name, value)| (name.to_string(), value.to_string()))
        .collect()
}
