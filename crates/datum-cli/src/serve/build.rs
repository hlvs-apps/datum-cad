//! One display build: a child process, watched from its start to one [`Outcome`].

use std::io;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::sync::Arc;
use std::time::{Duration, Instant};

use axum::body::Bytes;
use datum_view_proto::{decode_scene, encode_scene, Diagnostic, Scene};
use tokio::sync::oneshot;

use super::child::{self, Spawner};
use super::workdir::GenDir;
use crate::display::protocol::{Summary, DIAGNOSTICS_FILE, SCENE_FILE, SUMMARY_FILE};

/// What to build and how.
pub(super) struct Job {
    pub exe: PathBuf,
    pub design: PathBuf,
    pub deflection: Option<f64>,
    /// The part function and its pins, with a parameter panel.
    pub function: Option<(String, Vec<(String, String)>)>,
    pub timeout: Duration,
    pub generation: u64,
    pub dir: GenDir,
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
    pub frame: Bytes,
    pub summary: Summary,
    pub seconds: f64,
    /// The query child reads the shapes here.
    pub dir: Arc<GenDir>,
}

/// Build. `None` when cancelled; the child is killed and reaped by then.
pub(super) async fn run(
    spawner: &Spawner,
    job: Job,
    cancel: &mut oneshot::Receiver<()>,
) -> Option<Outcome> {
    let started = Instant::now();
    let command = match command(&job) {
        Ok(command) => command,
        Err(e) => return Some(not_started(&job.exe, &e)),
    };
    // Not cancellable: it takes no time, and a child nobody holds could not be waited for.
    let mut child = match spawner.spawn(command).await {
        Ok(child) => child,
        Err(e) => return Some(not_started(&job.exe, &e)),
    };
    let ended = tokio::select! {
        biased;
        _ = &mut *cancel => {
            let _ = child.kill().await;
            return None;
        }
        ended = tokio::time::timeout(job.timeout, child.wait()) => ended,
    };
    let Ok(status) = ended else {
        let _ = child.kill().await;
        return Some(Outcome::TimedOut);
    };
    // The files are big: read them off the async threads.
    let read = tokio::task::spawn_blocking(move || match status {
        Ok(status) => read(job, status, started),
        Err(e) => Outcome::Crashed {
            status: format!("it cannot be watched: {e}"),
            stderr_tail: child::stderr_tail(&job.dir.build_log()),
        },
    });
    tokio::select! {
        biased;
        _ = &mut *cancel => None,
        outcome = read => Some(outcome.unwrap_or_else(|e| Outcome::Crashed {
            status: format!("reading its result failed: {e}"),
            stderr_tail: String::new(),
        })),
    }
}

fn command(job: &Job) -> io::Result<Command> {
    std::fs::create_dir(job.dir.out())?;
    let mut c = Command::new(&job.exe);
    c.arg("__display-build")
        .arg(&job.design)
        .arg("--out")
        .arg(job.dir.out());
    if let Some(mm) = job.deflection {
        c.arg("--deflection").arg(mm.to_string());
    }
    if let Some((function, pins)) = &job.function {
        c.arg("--fn").arg(function);
        for (name, value) in pins {
            c.arg("--set").arg(format!("{name}={value}"));
        }
    }
    c.stdin(Stdio::null())
        .stdout(Stdio::null())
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
fn read(job: Job, status: std::process::ExitStatus, started: Instant) -> Outcome {
    let out = job.dir.out();
    let crashed = |what: String| Outcome::Crashed {
        status: what,
        stderr_tail: child::stderr_tail(&job.dir.build_log()),
    };
    match status.code() {
        Some(0) => match read_scene(&out, job.generation) {
            Ok((scene, frame, summary)) => Outcome::Done(Box::new(Built {
                scene: Arc::new(scene),
                frame,
                summary,
                seconds: started.elapsed().as_secs_f64(),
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

fn read_scene(out: &Path, generation: u64) -> Result<(Scene, Bytes, Summary), String> {
    let bytes = std::fs::read(out.join(SCENE_FILE)).map_err(|e| format!("{SCENE_FILE}: {e}"))?;
    let mut scene = decode_scene(&bytes).map_err(|e| format!("{SCENE_FILE}: {e}"))?;
    let summary = read_json(&out.join(SUMMARY_FILE))?;
    // The child counts nothing: only the session knows which build this is.
    scene.generation = generation;
    let frame = encode_scene(&scene).map_err(|e| format!("{SCENE_FILE}: {e}"))?;
    Ok((scene, frame.into(), summary))
}

fn read_json<T: serde::de::DeserializeOwned>(file: &Path) -> Result<T, String> {
    let name = || file.file_name().unwrap_or_default().to_string_lossy();
    let bytes = std::fs::read(file).map_err(|e| format!("{}: {e}", name()))?;
    serde_json::from_slice(&bytes).map_err(|e| format!("{}: {e}", name()))
}
