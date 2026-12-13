//! The session actor: the only place that reads or changes the state of a session.

use std::collections::BTreeMap;
use std::path::PathBuf;
use std::sync::Arc;

use datum_view_proto::{MessageRecord, Query, QueryError, Scene};
use tokio::sync::{mpsc, oneshot};

use super::handle::{
    Answered, LayoutRequest, LayoutResult, Open, SessionError, SessionStatus, Shown,
};
use super::SessionConfig;

type Reply<T> = oneshot::Sender<T>;

/// Everything that can happen to a session.
pub(super) enum Cmd {
    Open {
        open: Open,
        reply: Reply<Result<(), SessionError>>,
    },
    Show {
        reply: Reply<Result<Shown, SessionError>>,
    },
    Reload {
        reply: Reply<Result<u64, SessionError>>,
    },
    SetLayout {
        request: LayoutRequest,
        reply: Reply<LayoutResult>,
    },
    /// Claim every queued message; with none there and `wait`, the next one.
    Inbox {
        wait: bool,
        reply: Reply<Claim>,
    },
    NextPush {
        reply: Reply<Claim>,
    },
    /// An `Inbox` or `NextPush` caller is gone.
    WaiterGone,
    /// The claimed messages arrived.
    Delivered {
        ids: Vec<u64>,
    },
    /// The claimed messages did not arrive: queue them again.
    Unclaim {
        ids: Vec<u64>,
    },
    SetAgentPush {
        on: bool,
        reply: Reply<()>,
    },
    Reply {
        id: u64,
        text: String,
        reply: Reply<Result<MessageRecord, SessionError>>,
    },
    Query {
        generation: Option<u64>,
        query: Query,
        reply: Reply<Result<Answered, QueryError>>,
    },
    Scene {
        reply: Reply<Option<Arc<Scene>>>,
    },
    Status {
        reply: Reply<SessionStatus>,
    },
    Messages {
        reply: Reply<Vec<MessageRecord>>,
    },
    SetParams {
        pins: BTreeMap<String, String>,
        reply: Reply<Result<u64, SessionError>>,
    },
    SaveParams {
        reply: Reply<Result<PathBuf, SessionError>>,
    },
    Shutdown {
        reply: Reply<()>,
    },
}

/// Messages on their way to the agent. They count as delivered only once [`Claim::confirm`]
/// is called; dropped before that, they go back into the queue. So a caller that vanishes
/// between asking and receiving loses nothing, and nobody else can get them meanwhile.
pub(super) struct Claim {
    pub records: Vec<MessageRecord>,
    cmds: mpsc::UnboundedSender<Cmd>,
    open: bool,
}

impl Claim {
    pub fn confirm(mut self) -> Vec<MessageRecord> {
        self.open = false;
        let records = std::mem::take(&mut self.records);
        let _ = self.cmds.send(Cmd::Delivered {
            ids: records.iter().map(|r| r.id).collect(),
        });
        records
    }
}

impl Drop for Claim {
    fn drop(&mut self) {
        if self.open {
            let _ = self.cmds.send(Cmd::Unclaim {
                ids: self.records.iter().map(|r| r.id).collect(),
            });
        }
    }
}

/// Start the actor.
pub(super) fn spawn(_cfg: SessionConfig) -> mpsc::UnboundedSender<Cmd> {
    let (tx, mut rx) = mpsc::unbounded_channel();
    // Replaced by the real actor in the next commit: an unanswered command reads as "ended".
    tokio::spawn(async move { while rx.recv().await.is_some() {} });
    tx
}
