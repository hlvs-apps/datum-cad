//! The exact queries about one scene: one long-lived child that has its shapes loaded,
//! started by the first question and again after it died.

use std::io;
use std::path::PathBuf;
use std::process::{Command, Stdio};
use std::sync::Arc;
use std::time::Duration;

use datum_view_proto::{Answer, Query, QueryError};
use tokio::io::{AsyncBufReadExt, AsyncWriteExt, BufReader};
use tokio::process::{ChildStdin, ChildStdout};
use tokio::sync::{mpsc, oneshot};
use tokio::task::JoinHandle;

use super::child::{self, Child, Spawner};
use super::handle::Answered;
use super::workdir::GenDir;
use crate::display::protocol::{Ask, Missing, Reply};

pub(super) struct Question {
    pub query: Query,
    pub reply: oneshot::Sender<Result<Answered, QueryError>>,
}

pub(super) struct Setup {
    pub exe: PathBuf,
    pub generation: u64,
    pub dir: Arc<GenDir>,
    /// A question that takes longer kills the child: nothing else ends a hang in the kernel.
    pub timeout: Duration,
}

/// Answers the questions about one generation, one after another.
pub(super) struct Desk {
    questions: mpsc::UnboundedSender<Question>,
    retire: oneshot::Sender<QueryError>,
    task: JoinHandle<()>,
}

impl Desk {
    pub fn open(spawner: Spawner, setup: Setup) -> Self {
        let (questions, queue) = mpsc::unbounded_channel();
        let (retire, retired) = oneshot::channel();
        let task = tokio::spawn(serve(spawner, setup, queue, retired));
        Desk {
            questions,
            retire,
            task,
        }
    }

    pub fn ask(&self, question: Question) {
        if let Err(mpsc::error::SendError(q)) = self.questions.send(question) {
            let _ = q.reply.send(Err(QueryError::Kernel {
                why: "the query process is not watched any more".into(),
            }));
        }
    }

    /// Stop for good: the question being worked on and all waiting ones are answered `why`.
    /// The returned task ends once the child is reaped.
    pub fn retire(self, why: QueryError) -> JoinHandle<()> {
        let _ = self.retire.send(why);
        self.task
    }
}

async fn serve(
    spawner: Spawner,
    setup: Setup,
    mut queue: mpsc::UnboundedReceiver<Question>,
    mut retired: oneshot::Receiver<QueryError>,
) {
    let mut line: Option<Line> = None;
    let why = loop {
        let question = tokio::select! {
            biased;
            why = &mut retired => break why,
            question = queue.recv() => question,
        };
        let Some(Question { query, mut reply }) = question else {
            // The session is gone without retiring this: nobody is left to answer.
            return;
        };
        // Whoever asked has given up while it waited (a cancelled call).
        if reply.is_closed() {
            continue;
        }
        let result = tokio::select! {
            biased;
            why = &mut retired => {
                if let Ok(why) = &why {
                    let _ = reply.send(Err(why.clone()));
                }
                break why;
            }
            () = reply.closed() => None,
            result = answer(&spawner, &setup, &mut line, query) => Some(result),
        };
        let Some(result) = result else {
            tracing::info!(
                generation = setup.generation,
                "query given up by whoever asked"
            );
            // Nothing interrupts the kernel, and the next question must not wait for this one:
            // it gets a new child.
            if let Some(mut line) = line.take() {
                let _ = line.child.kill().await;
            }
            continue;
        };
        tracing::info!(generation = setup.generation, ok = result.is_ok(),
            error = ?result.as_ref().err(), "query");
        let _ = reply.send(result.map(|(mut answer, missing)| {
            // The child does not know which build it answers for.
            if let Answer::Lookup(found) = &mut answer {
                found.pick.generation = setup.generation;
            }
            Answered {
                generation: setup.generation,
                answer,
                missing,
            }
        }));
    };
    if let Some(mut line) = line {
        let _ = line.child.kill().await;
    }
    queue.close();
    if let Ok(why) = why {
        while let Ok(question) = queue.try_recv() {
            let _ = question.reply.send(Err(why.clone()));
        }
    }
}

/// The running child and its two pipes.
struct Line {
    child: Child,
    to: ChildStdin,
    from: BufReader<ChildStdout>,
    asked: u64,
}

async fn answer(
    spawner: &Spawner,
    setup: &Setup,
    slot: &mut Option<Line>,
    query: Query,
) -> Result<(Answer, Vec<Missing>), QueryError> {
    // One that died while idle is not this question's fault: replace it first.
    if let Some(status) = slot.as_mut().and_then(|line| line.child.ended()) {
        tracing::warn!(
            generation = setup.generation,
            status = child::describe(status),
            "the idle query process died"
        );
        *slot = None;
    }
    let line = match slot {
        Some(line) => line,
        None => slot.insert(
            start(spawner, setup)
                .await
                .map_err(|e| QueryError::Kernel {
                    why: format!("the query process could not be started: {e}"),
                })?,
        ),
    };
    let answered = tokio::time::timeout(setup.timeout, exchange(line, query)).await;
    let why = match answered {
        Ok(Ok(result)) => return result,
        Ok(Err(e)) => {
            let status = line.child.kill().await;
            let status = status.map_or_else(|e| e.to_string(), child::describe);
            let said = child::stderr_tail(&setup.dir.query_log());
            let said = said.lines().last().unwrap_or("nothing");
            format!("the query process died ({e}; {status}); it said: {said}")
        }
        Err(_) => {
            let _ = line.child.kill().await;
            format!(
                "no answer within {} s, the query process was stopped",
                setup.timeout.as_secs_f64()
            )
        }
    };
    *slot = None;
    Err(QueryError::Kernel { why })
}

async fn start(spawner: &Spawner, setup: &Setup) -> io::Result<Line> {
    let mut command = Command::new(&setup.exe);
    command
        .arg("__display-query")
        .arg(setup.dir.out())
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(std::fs::File::create(setup.dir.query_log())?);
    let mut child = spawner.spawn(command).await?;
    let (to, from) = child
        .take_pipes()
        .ok_or_else(|| io::Error::other("it has no pipes"))?;
    Ok(Line {
        child,
        to,
        from: BufReader::new(from),
        asked: 0,
    })
}

/// One question, one answer, with what it is without. `Err`: the child is no longer usable.
async fn exchange(
    line: &mut Line,
    query: Query,
) -> io::Result<Result<(Answer, Vec<Missing>), QueryError>> {
    line.asked += 1;
    let ask = Ask {
        request: line.asked,
        query,
    };
    let mut text = serde_json::to_vec(&ask)?;
    text.push(b'\n');
    line.to.write_all(&text).await?;
    line.to.flush().await?;
    let mut text = Vec::new();
    if line.from.read_until(b'\n', &mut text).await? == 0 {
        return Err(io::Error::other("it answered nothing"));
    }
    let reply: Reply = serde_json::from_slice(&text)?;
    if reply.request != ask.request {
        return Err(io::Error::other("it answered another question"));
    }
    Ok(reply.result.map(|answer| (answer, reply.missing)))
}
