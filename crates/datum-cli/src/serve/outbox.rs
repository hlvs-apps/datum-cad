//! What one browser tab still has to be sent.
//!
//! The session only drops things in here and never waits for a tab. What a newer one makes
//! worthless (the scene above all) replaces what is still waiting, so a slow tab skips builds
//! instead of falling behind; messages, answers and failures are all kept.

use std::collections::VecDeque;
use std::sync::{Mutex, MutexGuard, PoisonError};

use axum::body::Bytes;
use datum_view_proto::{AgentLink, BuildStatus, Layout, Params, ServerMsg};
use tokio::sync::Notify;

#[derive(Default)]
pub(super) struct Outbox {
    waiting: Mutex<Waiting>,
    wake: Notify,
}

#[derive(Debug, PartialEq)]
pub(super) enum Frame {
    Text(Box<ServerMsg>),
    Scene(Bytes),
}

/// In the order they are sent: a layout always follows the scene it is about.
#[derive(Default)]
pub(super) struct Waiting {
    pub hello: Option<ServerMsg>,
    pub build: Option<BuildStatus>,
    pub scene: Option<Bytes>,
    pub layout: Option<Layout>,
    /// `Messages`, `Message`, `Answer`, `ParamsSaved`, `Failed`, `Refused`.
    pub events: VecDeque<ServerMsg>,
    pub params: Option<Option<Params>>,
    pub link: Option<AgentLink>,
    /// Nothing more will come.
    pub closed: bool,
}

impl Waiting {
    fn pop(&mut self) -> Option<Frame> {
        let text = |msg| Some(Frame::Text(Box::new(msg)));
        if let Some(hello) = self.hello.take() {
            return text(hello);
        }
        if let Some(build) = self.build.take() {
            return text(ServerMsg::Build(build));
        }
        if let Some(scene) = self.scene.take() {
            return Some(Frame::Scene(scene));
        }
        if let Some(layout) = self.layout.take() {
            return text(ServerMsg::Layout(layout));
        }
        if let Some(event) = self.events.pop_front() {
            return text(event);
        }
        if let Some(params) = self.params.take() {
            return text(ServerMsg::Params { params });
        }
        let link = self.link.take()?;
        text(ServerMsg::Agent { link })
    }
}

impl Outbox {
    pub fn put(&self, change: impl FnOnce(&mut Waiting)) {
        change(&mut self.lock());
        self.wake.notify_one();
    }

    pub fn event(&self, msg: ServerMsg) {
        self.put(|w| w.events.push_back(msg));
    }

    pub fn failed(&self, what: &str, why: String) {
        tracing::warn!(what, why, "refused");
        self.event(ServerMsg::Failed {
            what: what.into(),
            why,
        });
    }

    /// The next frame to send; `None` once closed and empty. For one reader.
    pub async fn next(&self) -> Option<Frame> {
        loop {
            {
                let mut waiting = self.lock();
                if let Some(frame) = waiting.pop() {
                    return Some(frame);
                }
                if waiting.closed {
                    return None;
                }
            }
            self.wake.notified().await;
        }
    }

    fn lock(&self) -> MutexGuard<'_, Waiting> {
        self.waiting.lock().unwrap_or_else(PoisonError::into_inner)
    }
}
