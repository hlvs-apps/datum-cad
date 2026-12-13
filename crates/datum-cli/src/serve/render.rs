//! Pictures of the scene with a legend, for the agent: one child per picture.

use std::path::PathBuf;
use std::process::{Command, Stdio};
use std::sync::Arc;
use std::time::Duration;

use datum_view_proto::QueryError;
use tokio::sync::oneshot;

use super::child::{self, End, Spawner};
use super::handle::Rendered;
use super::workdir::GenDir;
use crate::display::protocol::RenderSpec;

pub(super) struct Job {
    pub exe: PathBuf,
    pub generation: u64,
    pub stale: bool,
    /// Kept until the child is done with it.
    pub dir: Arc<GenDir>,
    pub timeout: Duration,
    pub spec: RenderSpec,
}

/// Draw and answer. Stops when the session ends or nobody waits for the answer any more.
pub(super) async fn run(
    spawner: Spawner,
    job: Job,
    ended: oneshot::Receiver<()>,
    mut reply: oneshot::Sender<Result<Rendered, QueryError>>,
) {
    let result = {
        let cancelled = async {
            tokio::select! {
                _ = ended => {}
                () = reply.closed() => {}
            }
        };
        draw(&spawner, &job, cancelled).await
    };
    tracing::info!(
        generation = job.generation,
        error = result.as_ref().err(),
        "picture"
    );
    let _ = reply.send(result.map_err(|why| QueryError::Kernel { why }));
}

async fn draw(
    spawner: &Spawner,
    job: &Job,
    cancelled: impl std::future::Future<Output = ()>,
) -> Result<Rendered, String> {
    let files = |e: std::io::Error| format!("the picture's files: {e}");
    let folder = job.dir.picture().map_err(files)?;
    let [spec, png, legend, log] =
        ["spec.json", "picture.png", "legend.json", "log"].map(|name| folder.path().join(name));
    let text = serde_json::to_vec(&job.spec).map_err(|e| format!("the request: {e}"))?;
    std::fs::write(&spec, text).map_err(files)?;

    let mut command = Command::new(&job.exe);
    command
        .arg("__display-render")
        .arg(job.dir.out())
        .arg("--out")
        .arg(&png)
        .arg("--legend")
        .arg(&legend)
        .stdin(std::fs::File::open(&spec).map_err(files)?)
        .stdout(Stdio::null())
        .stderr(std::fs::File::create(&log).map_err(files)?);
    let child = spawner
        .spawn(command)
        .await
        .map_err(|e| format!("the drawing process could not be started: {e}"))?;
    let failed = |how: String| {
        let said = child::stderr_tail(&log);
        format!("the picture could not be drawn ({how}): {said}")
    };
    match child::watch(child, job.timeout, cancelled).await {
        End::Ended(Ok(status)) if status.success() => {}
        End::Ended(Ok(status)) => return Err(failed(child::describe(status))),
        End::Ended(Err(e)) => return Err(failed(e.to_string())),
        End::TimedOut => {
            return Err(failed(format!(
                "stopped after {} s",
                job.timeout.as_secs_f64()
            )))
        }
        End::Cancelled => return Err("the viewer session has ended".into()),
    }
    let legend = std::fs::read(&legend).map_err(files)?;
    Ok(Rendered {
        generation: job.generation,
        stale: job.stale,
        png: std::fs::read(&png).map_err(files)?,
        legend: serde_json::from_slice(&legend).map_err(|e| format!("the legend: {e}"))?,
    })
}
