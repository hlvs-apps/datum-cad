//! What one browser tab still has to be sent.
//!
//! The session only drops things in here and never waits for a tab. What a newer one makes
//! worthless (the scene above all) replaces what is still waiting, so a slow tab skips builds
//! instead of falling behind; messages, answers and failures are all kept.
//!
//! Of a scene a tab gets only the chunks it does not hold. What it holds is known here: what it
//! said when it connected and what was sent since, less what it was told to forget and what it
//! could not use. It is told to forget a chunk as soon as neither the scene it shows nor a body of
//! the running build needs it any more, so it never holds more than that.

use std::collections::{BTreeSet, VecDeque};
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};

use axum::body::Bytes;
use datum_view_proto::{AgentLink, BuildStatus, ChunkId, Layout, Params, ServerMsg};
use tokio::sync::Notify;

use super::parcel::{self, Chunk, EarlyBody, Parcel};

#[derive(Default)]
pub(super) struct Outbox {
    waiting: Mutex<Waiting>,
    wake: Notify,
}

#[derive(Debug, PartialEq)]
pub(super) enum Frame {
    Text(Box<ServerMsg>),
    /// Of a scene.
    Binary(Bytes),
}

/// In the order they are sent: a layout always follows the scene it is about.
#[derive(Default)]
pub(super) struct Waiting {
    pub hello: Option<ServerMsg>,
    pub build: Option<BuildStatus>,
    pub scene: Option<Arc<Parcel>>,
    pub layout: Option<Layout>,
    /// `Messages`, `Message`, `Answer`, `ParamsSaved`, `Failed`, `Refused`.
    pub events: VecDeque<ServerMsg>,
    pub params: Option<Option<Params>>,
    pub link: Option<AgentLink>,
    /// Bodies of the build that runs.
    pub early: VecDeque<Arc<EarlyBody>>,
    /// Nothing more will come.
    pub closed: bool,
    tab: Holdings,
}

/// What the tab has of scenes.
#[derive(Default)]
struct Holdings {
    chunks: BTreeSet<ChunkId>,
    /// The scene it is just getting, and how many of its chunks are done with.
    comes: Option<(Arc<Parcel>, usize)>,
    /// What the scene it shows is made of.
    shown: BTreeSet<ChunkId>,
    /// And the bodies of the running build it shows.
    early: BTreeSet<ChunkId>,
    /// It may hold more than these.
    tidy: bool,
}

impl Holdings {
    /// The next chunk of the scene that comes.
    fn next(&mut self) -> Option<Bytes> {
        let (parcel, done) = self.comes.as_mut()?;
        while let Some((id, frame)) = parcel.chunks.get(*done) {
            *done += 1;
            if self.chunks.insert(*id) {
                return Some(frame.clone());
            }
        }
        self.shown = parcel.chunks.iter().map(|(id, _)| *id).collect();
        self.comes = None;
        self.tidy = true;
        None
    }

    /// The word to forget what is not needed any more.
    fn tidy(&mut self) -> Option<Bytes> {
        if !std::mem::take(&mut self.tidy) || self.comes.is_some() {
            return None;
        }
        let needed = |id: &ChunkId| self.shown.contains(id) || self.early.contains(id);
        let gone: Vec<ChunkId> = (self.chunks.iter().copied())
            .filter(|id| !needed(id))
            .collect();
        gone.iter().for_each(|id| {
            self.chunks.remove(id);
        });
        (!gone.is_empty()).then(|| parcel::forget(gone))?
    }
}

impl Waiting {
    /// The build that ran has this scene. Its bodies are needed for that, so there may be no moment
    /// in which neither they nor the scene are here: the tab would be told to forget them.
    pub fn finished(&mut self, scene: Arc<Parcel>) {
        self.end_early();
        self.scene = Some(scene);
    }

    /// The tab does not hold these, whatever was sent.
    pub fn unusable(&mut self, chunks: &[ChunkId]) {
        for id in chunks {
            self.tab.chunks.remove(id);
        }
    }

    /// The build that ran is over, or another one runs. What the tab shows of it, it takes away
    /// itself: the status says it is over, or the scene comes.
    pub fn end_early(&mut self) {
        self.early.clear();
        self.tab.early.clear();
        self.tab.tidy = true;
    }

    /// Another design: nothing of a scene is shown any more, nor completed.
    pub fn end_scene(&mut self) {
        self.scene = None;
        self.layout = None;
        self.tab.comes = None;
        self.tab.shown.clear();
        self.end_early();
    }

    fn pop(&mut self) -> Option<Frame> {
        let text = |msg| Some(Frame::Text(Box::new(msg)));
        if let Some(hello) = self.hello.take() {
            return text(hello);
        }
        if let Some(build) = self.build.take() {
            return text(ServerMsg::Build(build));
        }
        if let Some(scene) = self.scene.take() {
            let word = scene.word.clone();
            // What the tab has got of an older one that is not complete is not lost: it holds it.
            self.tab.comes = Some((scene, 0));
            return Some(Frame::Binary(word));
        }
        if let Some(chunk) = self.tab.next() {
            return Some(Frame::Binary(chunk));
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
        if let Some(link) = self.link.take() {
            return text(ServerMsg::Agent { link });
        }
        if let Some(body) = self.early.front() {
            let (id, frame): &Chunk = &body.chunk;
            self.tab.early.insert(*id);
            if self.tab.chunks.insert(*id) {
                return Some(Frame::Binary(frame.clone()));
            }
            let word = body.word.clone();
            self.early.pop_front();
            return Some(Frame::Binary(word));
        }
        self.tab.tidy().map(Frame::Binary)
    }
}

impl Outbox {
    /// For a tab that has these chunks from an earlier connection.
    pub fn new(holds: Vec<ChunkId>) -> Self {
        let outbox = Outbox::default();
        outbox.put(|w| {
            w.tab.chunks = holds.into_iter().collect();
            w.tab.tidy = true;
        });
        outbox
    }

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
