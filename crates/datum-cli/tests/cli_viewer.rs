//! The viewer end to end: the real `datum configure`, its real build and query children, and
//! a browser's end of the socket.
#![cfg(unix)]

use std::io::{BufRead, BufReader};
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::time::Duration;

use datum_view_proto::{
    AgentLink, Answer, Arrived, Assembler, BuildState, BuildStatus, ClientMsg, Measurement, Query,
    Scene, ServerMsg, Surface, Target, PROTO_VERSION,
};
use futures_util::{SinkExt, StreamExt};
use tokio_tungstenite::tungstenite::Message;

const DESIGN: &str = "\
fn main() { process fdm; emit plate(); }
fn plate(w: Length = 20mm, bore: Length = w / 4) -> Solid {
    return bore_hole(cylinder(w, 5mm, datum_z()), bore, datum_z());
}
";

/// A running `datum configure` in a folder of its own.
struct Viewer {
    dir: tempfile::TempDir,
    child: Child,
    url: String,
}

impl Viewer {
    fn start() -> Self {
        // Its own project file, so one further up is not looked for.
        Self::of(&[("datum.toml", ""), ("plate.datum", DESIGN)], &[])
    }

    /// Of `plate.datum` among `files`, with `more` options.
    fn of(files: &[(&str, &str)], more: &[&str]) -> Self {
        let dir = tempfile::tempdir().unwrap();
        for folder in ["design", "tmp", "state"] {
            std::fs::create_dir(dir.path().join(folder)).unwrap();
        }
        for (name, text) in files {
            std::fs::write(dir.path().join("design").join(name), text).unwrap();
        }
        let mut child = datum(dir.path())
            .arg("configure")
            .args(more)
            .arg(dir.path().join("design/plate.datum"))
            .arg("-o")
            .arg(dir.path().join("design/tuned.gen.datum"))
            .stdout(Stdio::piped())
            .spawn()
            .unwrap();
        let mut line = String::new();
        let mut stdout = BufReader::new(child.stdout.take().unwrap());
        stdout.read_line(&mut line).unwrap();
        let url = line.split_whitespace().last().unwrap().to_string();
        assert!(url.starts_with("http://127.0.0.1:"), "{line}");
        Viewer { dir, child, url }
    }

    fn path(&self, name: &str) -> PathBuf {
        self.dir.path().join(name)
    }

    fn signal(&self, signal: i32) {
        // SAFETY: a plain system call on this test's own child.
        unsafe { libc::kill(self.child.id() as i32, signal) };
    }

    /// The viewer's child processes: each names the session's temporary folder.
    #[cfg(target_os = "linux")]
    fn children(&self) -> Vec<String> {
        let tmp = self.path("tmp").display().to_string();
        std::fs::read_dir("/proc")
            .unwrap()
            .flatten()
            .filter_map(|p| std::fs::read(p.path().join("cmdline")).ok())
            .map(|line| String::from_utf8_lossy(&line).replace('\0', " "))
            .filter(|line| line.contains(&tmp))
            .collect()
    }
}

impl Drop for Viewer {
    fn drop(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

/// `datum` with every folder it writes to below `dir`, and without a browser to open.
fn datum(dir: &Path) -> Command {
    let mut c = Command::new(env!("CARGO_BIN_EXE_datum"));
    c.env("TMPDIR", dir.join("tmp"))
        .env("XDG_STATE_HOME", dir.join("state"))
        .env("XDG_CACHE_HOME", dir.join("cache"))
        .env("PATH", "/nowhere");
    c
}

enum Got {
    Msg(Box<ServerMsg>),
    Scene(Box<Scene>),
}

struct Tab {
    socket: tokio_tungstenite::WebSocketStream<
        tokio_tungstenite::MaybeTlsStream<tokio::net::TcpStream>,
    >,
    scenes: Assembler,
}

impl Tab {
    async fn connect(url: &str) -> Self {
        let url = format!("{}ws", url.replace("http", "ws"));
        let mut tab = Tab {
            socket: tokio_tungstenite::connect_async(url).await.unwrap().0,
            scenes: Assembler::default(),
        };
        tab.say(ClientMsg::Hello {
            proto: PROTO_VERSION,
            holds: vec![],
        })
        .await;
        tab
    }

    async fn say(&mut self, msg: ClientMsg) {
        let text = serde_json::to_string(&msg).unwrap();
        self.socket.send(Message::text(text)).await.unwrap();
    }

    /// The next message or scene.
    async fn next(&mut self) -> Got {
        let limit = Duration::from_secs(120);
        loop {
            let next = tokio::time::timeout(limit, self.socket.next()).await;
            let text = match next.expect("nothing came").expect("hung up").unwrap() {
                Message::Binary(bytes) => match self.scenes.take(bytes.to_vec()).unwrap() {
                    Some(Arrived::Scene(scene)) => return Got::Scene(Box::new((*scene).clone())),
                    _ => continue,
                },
                Message::Text(text) => text,
                _ => continue,
            };
            let msg: ServerMsg = serde_json::from_str(&text).unwrap();
            return Got::Msg(Box::new(msg));
        }
    }

    async fn until<T>(&mut self, mut wanted: impl FnMut(ServerMsg) -> Option<T>) -> T {
        loop {
            if let Got::Msg(msg) = self.next().await {
                if let Some(found) = wanted(*msg) {
                    return found;
                }
            }
        }
    }

    /// The next scene. A failed build fails the test at once.
    async fn scene(&mut self) -> Scene {
        loop {
            match self.next().await {
                Got::Scene(scene) => return *scene,
                Got::Msg(msg) => {
                    if let ServerMsg::Build(BuildStatus { state, .. }) = *msg {
                        use BuildState::{Done, Idle, Running};
                        let good = matches!(state, Idle | Running { .. } | Done { .. });
                        assert!(good, "{state:?}");
                    }
                }
            }
        }
    }

    /// The next scene, whatever became of the builds before it.
    async fn until_scene(&mut self) -> Scene {
        loop {
            if let Got::Scene(scene) = self.next().await {
                return *scene;
            }
        }
    }

    /// The bore's diameter, from the scene and as the kernel measures it.
    async fn bore(&mut self, scene: &Scene) -> (f64, f64) {
        let (face, radius) = scene
            .faces
            .iter()
            .enumerate()
            .find_map(|(i, f)| match f.surface {
                Surface::Cylinder {
                    radius,
                    internal: true,
                    ..
                } => Some((i as u32, radius)),
                _ => None,
            })
            .expect("the bore");
        let m = self.size(scene, Target::Face { face }).await;
        (2.0 * radius, m.diameter.unwrap())
    }

    async fn ask(&mut self, scene: &Scene, query: Query) -> Answer {
        self.say(ClientMsg::Query {
            request: 1,
            generation: scene.generation,
            query,
        })
        .await;
        let answer = self
            .until(|msg| match msg {
                ServerMsg::Answer { result, .. } => Some(result),
                _ => None,
            })
            .await;
        answer.unwrap()
    }

    async fn size(&mut self, scene: &Scene, a: Target) -> Measurement {
        match self.ask(scene, Query::Measure { a, b: None }).await {
            Answer::Measure(m) => m,
            other => panic!("{other:?}"),
        }
    }
}

/// Open the part, tune it, measure the result, save, end with Ctrl+C.
#[tokio::test]
async fn a_part_is_tuned_in_the_viewer() {
    let viewer = Viewer::start();
    let mut tab = Tab::connect(&viewer.url).await;
    let scene = tab.scene().await;
    assert_eq!(tab.bore(&scene).await, (5.0, 5.0));

    let pins = [("w".to_string(), "30mm".to_string())].into();
    tab.say(ClientMsg::SetParams {
        pins,
        live: false,
        edited: None,
    })
    .await;
    let tuned = tab.scene().await;
    assert!(tuned.generation > scene.generation);
    assert_eq!(tab.bore(&tuned).await, (7.5, 7.5));

    tab.say(ClientMsg::SaveParams).await;
    tab.until(|msg| match msg {
        ServerMsg::ParamsSaved { path } => Some(path),
        ServerMsg::Failed { what, why } => panic!("{what}: {why}"),
        _ => None,
    })
    .await;
    let wrapper = viewer.path("design/tuned.gen.datum");
    let saved = std::fs::read_to_string(&wrapper).unwrap();
    std::fs::remove_file(&wrapper).unwrap();
    let headless = datum(viewer.dir.path())
        .args(["configure", "--headless", "--set", "w=30mm", "-o"])
        .args([&wrapper, &viewer.path("design/plate.datum")])
        .output()
        .unwrap();
    assert!(headless.status.success(), "{headless:?}");
    assert_eq!(saved, std::fs::read_to_string(&wrapper).unwrap());
}

/// Two printers that print an M10 hole 0.2 mm apart, and a part with one on a plate.
const PRINTERS: [(&str, &str); 3] = [
    (
        "datum-printer.toml",
        "[printer.alt]\n[[printer.alt.thread]]\nsize = \"M10\"\nhole = { standing = \"0.1mm\" }\n\
         [printer.neu]\n[[printer.neu.thread]]\nsize = \"M10\"\nhole = { standing = \"-0.1mm\" }\n",
    ),
    ("datum.toml", "[printer]\ndefault = \"neu\"\n"),
    (
        "plate.datum",
        "struct Bond { w: Length }\n\
         fn main() { process fdm; emit stand(); }\n\
         fn stand(w: Length = 20mm) -> Part {\n\
             let hole = move(printed_thread_hole(10mm, 1.5mm, 14mm), w / 2, w / 2, -1mm);\n\
             let nut = cut(box(w, w, 12mm), hole);\n\
             let plate = box(w, w, 5mm);\n\
             let on = provide(plate.top, Bond { w: 5mm }, move(box(1mm, 1mm, 1mm), 0mm, 0mm, 5mm));\n\
             glue(on, provide(nut.foot, Bond { w: 5mm }, box(1mm, 1mm, 1mm)));\n\
             return assembly(nut, plate);\n\
         }\n",
    ),
];

/// The volume of the nut as `datum export --printer` writes it, and as the viewer measures it.
async fn nut_volumes(printer: &str) -> (f64, f64) {
    let viewer = Viewer::of(&PRINTERS, &["--printer", printer]);
    let run = |args: &[&str]| {
        let mut datum = datum(viewer.dir.path());
        let out = datum.current_dir(viewer.path("design")).args(args).output();
        let out = out.unwrap();
        assert!(out.status.success(), "{out:?}");
        String::from_utf8(out.stdout).unwrap()
    };
    let printed = ["--printer", printer, "--printed-threads"];
    run(&[&["export", "plate.datum", "-o", "../out"][..], &printed].concat());
    let said = run(&["inspect", "../out/nut.step"]);
    let volume = said.split("volume ").nth(1).unwrap();
    let exported = volume.split(' ').next().unwrap().parse().unwrap();

    let mut tab = Tab::connect(&viewer.url).await;
    let scene = tab.scene().await;
    let node = scene.nodes.iter().position(|n| n.name == "nut").unwrap() as u32;
    let shown = tab.size(&scene, Target::Node { node }).await;
    // The search for the order compiles the design once more, and answers only for the same one.
    let Answer::Mounting(mounted) = tab.ask(&scene, Query::Mounting).await else {
        panic!("not a mounting");
    };
    assert_eq!(mounted.assemblies.len(), 1);
    (exported, shown.volume.unwrap())
}

// Value: protects=the threads on screen are those of the printer the viewer was started for, as
// `datum export --printer` prints them, and the search for the mounting order works on the same
// ones; fails_when=a child of the viewer compiles without `--printer` and shows those of the
// project's default printer (issue #78), or only one of the two children gets it; why_new=no test
// started a viewer with a printer; seam=the real server and children; no_claim=pictures, which are
// drawn from the shapes of the build
#[tokio::test]
async fn the_viewer_shows_the_threads_of_its_printer() {
    let (exported, shown) = nut_volumes("alt").await;
    assert!((exported - shown).abs() < 1e-3, "{exported} {shown}");
    let (default, shown_default) = nut_volumes("neu").await;
    assert!((default - shown_default).abs() < 1e-3);
    assert!((default - exported).abs() > 100.0, "{default} {exported}");
}

// Value: protects=a viewer started for a printer that the project loses says so as an error of the
// design, and goes on when the printer is back; fails_when=the server ends itself with exit 2 like
// a command does (its panel reads the calibration beside every build), the build is shown as a crash of
// datum, or the default printer steps in silently; why_new=the children did not get the printer;
// seam=as above; no_claim=none
#[tokio::test]
async fn a_viewer_outlives_its_printer() {
    let viewer = Viewer::of(&PRINTERS, &["--printer", "alt"]);
    let mut tab = Tab::connect(&viewer.url).await;
    let first = tab.scene().await;
    let file = viewer.path("design/datum-printer.toml");
    std::fs::write(&file, PRINTERS[0].1.replace("alt", "weg")).unwrap();
    tab.say(ClientMsg::Reload).await;
    let ended = |msg| match msg {
        ServerMsg::Build(BuildStatus { state, .. }) => match state {
            BuildState::Idle | BuildState::Running { .. } | BuildState::Done { .. } => None,
            other => Some(other),
        },
        _ => None,
    };
    let state = tab.until(ended).await;
    let BuildState::Rejected { diagnostics } = state else {
        panic!("{state:?}");
    };
    assert_eq!(diagnostics.len(), 1, "{diagnostics:?}");
    let why = &diagnostics[0].message;
    assert!(
        why.contains("has no printer `alt` (it has `neu`, `weg`)"),
        "{why}"
    );

    std::fs::write(&file, PRINTERS[0].1).unwrap();
    tab.say(ClientMsg::Reload).await;
    assert!(tab.until_scene().await.generation > first.generation);
}

// Value: protects=a drag against the real compiler and kernel ends at the value they let go at, with
// every picture on the way true to a value that was sent; fails_when=an older build overtakes a newer
// one or the last value is never built; why_new=live values wait for builds; seam=none;
// no_claim=how many pictures there are on the way
#[tokio::test]
async fn a_drag_ends_at_the_last_value() {
    let viewer = Viewer::start();
    let mut tab = Tab::connect(&viewer.url).await;
    let first = tab.scene().await.generation;
    let widths = [21, 24, 27, 30, 33, 36];
    for w in widths {
        let pins = [("w".to_string(), format!("{w}mm"))].into();
        let live = w != 36;
        tab.say(ClientMsg::SetParams {
            pins,
            live,
            edited: None,
        })
        .await;
    }
    loop {
        let scene = tab.scene().await;
        let bore = scene.faces.iter().find_map(|f| match f.surface {
            Surface::Cylinder {
                radius,
                internal: true,
                ..
            } => Some(2.0 * radius),
            _ => None,
        });
        let w = 4.0 * bore.unwrap();
        assert!(scene.generation > first);
        assert!(
            widths
                .iter()
                .any(|sent| (f64::from(*sent) - w).abs() < 1e-6),
            "{w}"
        );
        if (w - 36.0).abs() < 1e-6 {
            break;
        }
    }
}

/// `--bind` on a port that something else has.
#[test]
fn a_taken_address_ends_configure_with_exit_2() {
    let dir = tempfile::tempdir().unwrap();
    std::fs::create_dir(dir.path().join("tmp")).unwrap();
    let design = dir.path().join("plate.datum");
    std::fs::write(&design, DESIGN).unwrap();
    let taken = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
    let address = taken.local_addr().unwrap().to_string();
    let ended = datum(dir.path())
        .args(["configure", "--bind", &address, "-o"])
        .args([&dir.path().join("tuned.gen.datum"), &design])
        .output()
        .unwrap();
    let said = String::from_utf8_lossy(&ended.stderr);
    assert_eq!(ended.status.code(), Some(2), "{said}");
    assert!(
        said.contains(&format!("cannot listen on {address}")),
        "{said}"
    );
    assert!(ended.stdout.is_empty());
}

/// Ctrl+C in the terminal: a clean exit, the tab knows, no file is left but the log.
#[tokio::test]
async fn ctrl_c_ends_the_viewer() {
    let mut viewer = Viewer::start();
    let mut tab = Tab::connect(&viewer.url).await;
    let link = |msg| match msg {
        ServerMsg::Agent { link } => Some(link),
        _ => None,
    };
    assert_eq!(tab.until(link).await, AgentLink::Absent);
    viewer.signal(libc::SIGINT);
    assert_eq!(tab.until(link).await, AgentLink::Ended);
    assert!(viewer.child.wait().unwrap().success());
    let left = std::fs::read_dir(viewer.path("tmp")).unwrap().count();
    assert_eq!(left, 0);
    let log = std::fs::read_dir(viewer.path("state/datum")).unwrap();
    let log = std::fs::read_to_string(log.flatten().next().unwrap().path()).unwrap();
    assert!(log.contains("build started"), "{log}");
    assert!(log.contains("session ends"), "{log}");
}

/// Killed without a chance to clean up, the server still takes its children with it.
#[cfg(target_os = "linux")]
#[tokio::test]
async fn a_killed_viewer_leaves_no_process() {
    let mut viewer = Viewer::start();
    let mut tab = Tab::connect(&viewer.url).await;
    let scene = tab.scene().await;
    tab.bore(&scene).await;
    assert_eq!(viewer.children().len(), 1, "the query child");
    viewer.signal(libc::SIGKILL);
    viewer.child.wait().unwrap();
    let gone = tokio::time::timeout(Duration::from_secs(60), async {
        while !viewer.children().is_empty() {
            tokio::task::yield_now().await;
        }
    });
    gone.await.expect("a child outlived the server");
}
