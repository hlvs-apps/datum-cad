//! One display build: a child process, watched from its start to one [`Outcome`].

use std::collections::BTreeMap;
use std::io;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::sync::Arc;
use std::time::{Duration, Instant};

use axum::body::Bytes;
use datum_view_proto::{decode_scene, ChunkId, Diagnostic, Scene};
use tokio::io::{AsyncBufReadExt, BufReader};
use tokio::process::ChildStdout;
use tokio::sync::oneshot;

use super::child::{self, End, Spawner};
use super::parcel::{Before, EarlyBody, Parcel};
use super::sources::Sources;
use super::workdir::GenDir;
use crate::display::protocol::{Summary, DIAGNOSTICS_FILE, SCENE_FILE, SOURCES_FILE, SUMMARY_FILE};

/// What to build and how.
pub(super) struct Job {
    pub exe: PathBuf,
    pub design: PathBuf,
    pub deflection: Option<f64>,
    /// The part alone, instead of all the design.
    pub part: Option<Part>,
    /// The values the user tries, as typed.
    pub pins: BTreeMap<String, String>,
    /// When it was asked for, and how long it may take from then on.
    pub begun: Instant,
    pub timeout: Duration,
    pub generation: u64,
    /// The design before anything of it was read, until the child has said what it read.
    pub sources: Sources,
    pub dir: GenDir,
    /// What the tabs show meanwhile: finished bodies take its place one by one.
    pub before: Option<Before>,
}

impl Job {
    /// The time it still has.
    pub fn left(&self) -> Duration {
        self.timeout.saturating_sub(self.begun.elapsed())
    }
}

/// A part function.
pub(super) struct Part {
    pub function: String,
    /// Where the panel saves; an earlier wrapper there is no part of the design.
    pub wrapper: PathBuf,
}

/// A build that came to an end.
pub(super) struct Finished {
    pub outcome: Outcome,
    pub sources: Sources,
}

/// How a build ended. Matched once, in the session.
pub(super) enum Outcome {
    Done(Box<Built>),
    Rejected(Vec<Diagnostic>),
    Crashed { status: String, stderr_tail: String },
    TimedOut,
}

/// A good build.
pub(super) struct Built {
    pub scene: Arc<Scene>,
    /// The scene as the tabs get it.
    pub parcel: Arc<Parcel>,
    pub summary: Summary,
    pub seconds: f64,
    /// The query child reads the shapes here.
    pub dir: Arc<GenDir>,
}

/// Build. `None` when cancelled; the child is killed and reaped by then. `early` gets the bodies
/// that are finished before the scene is.
pub(super) async fn run(
    spawner: &Spawner,
    mut job: Job,
    cancel: &mut oneshot::Receiver<()>,
    early: impl Fn(Arc<EarlyBody>),
) -> Option<Finished> {
    let begun = job.begun;
    let of_design = job.sources.clone();
    let failed = |outcome, sources| Some(Finished { outcome, sources });
    let command = match command(&job) {
        Ok(command) => command,
        Err(e) => return failed(not_started(&job.exe, &e), of_design),
    };
    // Not cancellable: it takes no time, and a child nobody holds could not be waited for.
    let mut child = match spawner.spawn(command).await {
        Ok(child) => child,
        Err(e) => return failed(not_started(&job.exe, &e), of_design),
    };
    let stdout = child.take_stdout();
    let mut known = BTreeMap::new();
    let before = job.before.take();
    let listen = async {
        if let (Some(stdout), Some(before)) = (stdout, &before) {
            listen(stdout, &job, before, |body| {
                known.insert(body.chunk.0, body.chunk.1.clone());
                early(Arc::new(body));
            })
            .await;
        }
        // Only the end of the child ends the build, whatever becomes of its stdout.
        std::future::pending().await
    };
    let cancelled = async {
        let _ = (&mut *cancel).await;
    };
    let ended = tokio::select! {
        biased;
        ended = child::watch(child, job.left(), cancelled) => ended,
        never = listen => never,
    };
    let ended = match ended {
        End::Ended(status) => Some(status),
        End::TimedOut => None,
        End::Cancelled => return None,
    };
    let mut sources = of_design.clone();
    known.extend(before.map(|b| b.chunks).unwrap_or_default());
    // The files are big: read them off the async threads.
    let read = tokio::task::spawn_blocking(move || {
        match read_json::<Sources>(&job.dir.out().join(SOURCES_FILE)) {
            // Nothing could be read, the design itself included.
            Ok(read) if read.files.is_empty() => {}
            Ok(read) => sources = read,
            Err(why) => tracing::warn!(why, "the build did not say what it read"),
        }
        let outcome = match ended {
            None => Outcome::TimedOut,
            Some(Ok(status)) => read(job, status, begun, &known),
            Some(Err(e)) => Outcome::Crashed {
                status: format!("it cannot be watched: {e}"),
                stderr_tail: child::stderr_tail(&job.dir.build_log()),
            },
        };
        Finished { outcome, sources }
    });
    tokio::select! {
        biased;
        _ = &mut *cancel => None,
        finished = read => Some(finished.unwrap_or_else(|e| Finished {
            outcome: Outcome::Crashed {
                status: format!("reading its result failed: {e}"),
                stderr_tail: String::new(),
            },
            sources: of_design,
        })),
    }
}

/// Hear from the build child which bodies are finished, and pass on what is new.
async fn listen(stdout: ChildStdout, job: &Job, before: &Before, mut news: impl FnMut(EarlyBody)) {
    let out = job.dir.out();
    let mut lines = BufReader::new(stdout).lines();
    // The scene has them all in the end, so nothing that goes wrong here is a failure.
    while let Ok(Some(line)) = lines.next_line().await {
        match before.news(&line, &out, job.generation).await {
            Ok(body) => body.into_iter().for_each(&mut news),
            Err(why) => tracing::warn!(line, why, "a finished body cannot be shown early"),
        }
    }
}

fn command(job: &Job) -> io::Result<Command> {
    std::fs::create_dir(job.dir.out())?;
    let mut c = Command::new(&job.exe);
    c.arg("__display-build")
        .arg(&job.design)
        .arg("--out")
        .arg(job.dir.out());
    if job.before.is_some() {
        c.arg("--early");
    }
    if let Some(mm) = job.deflection {
        c.arg("--deflection").arg(mm.to_string());
    }
    if let Some(part) = &job.part {
        c.arg("--wrapper").arg(&part.wrapper);
        c.arg("--fn").arg(&part.function);
    }
    for (name, value) in &job.pins {
        c.arg("--set").arg(format!("{name}={value}"));
    }
    c.stdin(Stdio::null())
        .stdout(match job.before {
            Some(_) => Stdio::piped(),
            None => Stdio::null(),
        })
        .stderr(std::fs::File::create(job.dir.build_log())?);
    Ok(c)
}

fn not_started(exe: &Path, e: &io::Error) -> Outcome {
    Outcome::Crashed {
        status: format!("`{}` could not be started: {e}", exe.display()),
        stderr_tail: String::new(),
    }
}

/// What the ended child left behind (`display/protocol.rs` has the table).
fn read(
    job: Job,
    status: std::process::ExitStatus,
    begun: Instant,
    known: &BTreeMap<ChunkId, Bytes>,
) -> Outcome {
    let out = job.dir.out();
    let crashed = |what: String| Outcome::Crashed {
        status: what,
        stderr_tail: child::stderr_tail(&job.dir.build_log()),
    };
    match status.code() {
        Some(0) => match read_good(&out, job.generation, known) {
            Ok((scene, parcel, summary)) => Outcome::Done(Box::new(Built {
                scene: Arc::new(scene),
                parcel: Arc::new(parcel),
                summary,
                seconds: begun.elapsed().as_secs_f64(),
                dir: Arc::new(job.dir),
            })),
            Err(why) => crashed(format!("it ended well but its result is unreadable: {why}")),
        },
        Some(1) => match read_json::<Vec<Diagnostic>>(&out.join(DIAGNOSTICS_FILE)) {
            Ok(diagnostics) => Outcome::Rejected(diagnostics),
            Err(why) => crashed(format!("exit code 1 without diagnostics: {why}")),
        },
        _ => crashed(child::describe(status)),
    }
}

fn read_good(
    out: &Path,
    generation: u64,
    known: &BTreeMap<ChunkId, Bytes>,
) -> Result<(Scene, Parcel, Summary), String> {
    let file = std::fs::read(out.join(SCENE_FILE)).map_err(|e| format!("{SCENE_FILE}: {e}"))?;
    let opened = Parcel::open(&file, generation, known);
    let (scene, parcel) = opened.map_err(|e| format!("{SCENE_FILE}: {e}"))?;
    let summary = read_json(&out.join(SUMMARY_FILE))?;
    Ok((scene, parcel, summary))
}

/// The scene the build child wrote into `out`.
pub(super) fn read_scene(out: &Path, generation: u64) -> Result<Scene, String> {
    let file = std::fs::read(out.join(SCENE_FILE)).map_err(|e| format!("{SCENE_FILE}: {e}"))?;
    let mut scene = decode_scene(&file).map_err(|e| format!("{SCENE_FILE}: {e}"))?;
    // The child counts nothing: only the session knows which build this is.
    scene.generation = generation;
    Ok(scene)
}

fn read_json<T: serde::de::DeserializeOwned>(file: &Path) -> Result<T, String> {
    let name = || file.file_name().unwrap_or_default().to_string_lossy();
    let bytes = std::fs::read(file).map_err(|e| format!("{}: {e}", name()))?;
    serde_json::from_slice(&bytes).map_err(|e| format!("{}: {e}", name()))
}
