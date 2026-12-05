//! Bounded subprocess execution: every external run has a wall-clock limit
//! (A4) and its stdout/stderr go to files (no pipe deadlock on chatty tools).

use std::fs::File;
use std::io;
use std::path::Path;
use std::process::{Command, Stdio};
use std::time::Duration;

use wait_timeout::ChildExt;

use crate::error::{FemError, Stage};

/// What a finished subprocess left behind.
#[derive(Debug, Clone)]
pub(crate) struct RunOutput {
    /// Exit code (`None` when killed by a signal).
    pub code: Option<i32>,
    /// Captured stdout (lossy UTF-8).
    pub stdout: String,
    /// Captured stderr (lossy UTF-8).
    pub stderr: String,
}

/// Threading environment pinned on every tool run (determinism invariant:
/// one thread, fixed options).
pub(crate) const SINGLE_THREAD_ENV: [(&str, &str); 3] = [
    ("OMP_NUM_THREADS", "1"),
    ("OPENBLAS_NUM_THREADS", "1"),
    ("MKL_NUM_THREADS", "1"),
];

pub(crate) enum RunError {
    Spawn {
        program: String,
        stage: Stage,
        source: io::Error,
    },
    Other(FemError),
}

impl From<FemError> for RunError {
    fn from(error: FemError) -> Self {
        Self::Other(error)
    }
}

impl From<RunError> for FemError {
    fn from(error: RunError) -> Self {
        match error {
            RunError::Spawn {
                program,
                stage,
                source,
            } => FemError::io(format!("start `{program}` for the {stage}"), source),
            RunError::Other(error) => error,
        }
    }
}

/// Run `cmd` in `dir`, killing it after `limit`. `log_stem` names the
/// `<stem>.stdout` / `<stem>.stderr` capture files inside `dir`.
pub(crate) fn run_bounded(
    mut cmd: Command,
    dir: &Path,
    log_stem: &str,
    stage: Stage,
    limit: Duration,
) -> Result<RunOutput, RunError> {
    let out_path = dir.join(format!("{log_stem}.stdout"));
    let err_path = dir.join(format!("{log_stem}.stderr"));
    let out_file = File::create(&out_path)
        .map_err(|e| FemError::io(format!("create {}", out_path.display()), e))?;
    let err_file = File::create(&err_path)
        .map_err(|e| FemError::io(format!("create {}", err_path.display()), e))?;
    cmd.current_dir(dir)
        .stdin(Stdio::null())
        .stdout(Stdio::from(out_file))
        .stderr(Stdio::from(err_file));
    for (k, v) in SINGLE_THREAD_ENV {
        cmd.env(k, v);
    }
    let program = cmd.get_program().to_string_lossy().into_owned();
    let mut child = cmd.spawn().map_err(|source| RunError::Spawn {
        program: program.clone(),
        stage,
        source,
    })?;
    let status = match child
        .wait_timeout(limit)
        .map_err(|e| FemError::io(format!("wait for `{program}`"), e))?
    {
        Some(status) => status,
        None => {
            // Over the limit: kill and reap so no zombie / runaway remains.
            let _ = child.kill();
            let _ = child.wait();
            return Err(FemError::Timeout { stage, limit }.into());
        }
    };
    let stdout = read_lossy(&out_path)?;
    let stderr = read_lossy(&err_path)?;
    Ok(RunOutput {
        code: status.code(),
        stdout,
        stderr,
    })
}

fn read_lossy(path: &Path) -> Result<String, FemError> {
    let bytes =
        std::fs::read(path).map_err(|e| FemError::io(format!("read {}", path.display()), e))?;
    Ok(String::from_utf8_lossy(&bytes).into_owned())
}
