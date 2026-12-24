//! The session actor: the only place that reads or changes the state of a session.
//!
//! ```text
//!  IDLE ──show / Reload / pins──► BUILDING(gen N) ──ended──► IDLE (scene := N, or kept, stale)
//!                                   │
//!                                   └─show / Reload / pins─► kill the child ─► BUILDING(gen N+1)
//! ```
//!
//! The newer build waits until the older child is reaped, so there are never two. An end that
//! was already on its way when a newer build started carries an older generation and is
//! dropped.
//!
//! Only pins that the user is still dragging end no build. They wait for its end, and of several
//! only the newest are built, so there is a picture as often as the design allows:
//!
//! ```text
//!  live pins ──► BUILDING(gen N) ──ended──► scene := N ──► BUILDING(gen N+1, the newest pins)
//! ```

use std::collections::{BTreeMap, BTreeSet};
use std::path::PathBuf;
use std::sync::Arc;
use std::time::{Duration, Instant, SystemTime};

use datum_view_proto::{
    AgentLink, BuildState, BuildStatus, ChunkId, Layout, MessageRecord, ParamChange, Query,
    QueryError, Scene, ServerMsg, Trigger, ViewerMessage, PROTO_VERSION,
};
use tokio::sync::{mpsc, oneshot, watch};
use tokio::task::JoinHandle;

use super::build::{self, Finished, Outcome};
use super::child::Spawner;
use super::handle::{
    Answered, ApartRequest, LayoutRequest, LayoutResult, Rendered, SessionError, SessionStatus,
    Shown, Unread,
};
use super::http::HttpServer;
use super::layout::{self, Wanted};
use super::messages::{Accepted, Messages};
use super::numbers::{self, Counts};
use super::outbox::{Outbox, Waiting};
use super::panel::{Compiler, Of, PanelState, Pins, Reading};
use super::parcel::{Before, EarlyBody, Parcel};
use super::query::{Desk, Question, Setup, Work};
use super::render;
use super::sources::Sources;
use super::workdir::{GenDir, Workdir};
use super::{SessionConfig, StartError};
use crate::display::protocol::RenderSpec;

type Reply<T> = oneshot::Sender<T>;

/// How long the end of a session waits for tabs to take their last frames.
const GOODBYE: Duration = Duration::from_secs(2);

/// Everything that can happen to a session.
pub(super) enum Cmd {
    Open {
        design: PathBuf,
        panel: Box<PanelState>,
        reply: Reply<Result<(), SessionError>>,
    },
    Show {
        reply: Reply<Result<Shown, SessionError>>,
    },
    Reload {
        reply: Reply<Result<u64, SessionError>>,
    },
    SetLayout {
        /// The build it was worked out for, when it is good for no other.
        of: Option<u64>,
        request: LayoutRequest,
        reply: Reply<Result<LayoutResult, SessionError>>,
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
    /// Delivered messages whose answer nobody read: queue them again.
    Requeue {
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
    Render {
        spec: RenderSpec,
        reply: Reply<Result<Rendered, QueryError>>,
    },
    Scene {
        reply: Reply<Option<Arc<Scene>>>,
    },
    /// The scene of that build, if it is still there.
    SceneOf {
        generation: u64,
        reply: Reply<Option<Kept>>,
    },
    Status {
        reply: Reply<SessionStatus>,
    },
    Messages {
        reply: Reply<Vec<MessageRecord>>,
    },
    SetParams {
        /// The tab they are from.
        by: Option<u64>,
        pins: Pins,
        live: bool,
        edited: Option<BTreeMap<String, u64>>,
        reply: Reply<Result<u64, SessionError>>,
    },
    /// What these builds were made with instead of the source's values.
    Tried {
        builds: Vec<u64>,
        reply: Reply<BTreeMap<u64, Vec<ParamChange>>>,
    },
    SaveParams {
        reply: Reply<Result<PathBuf, SessionError>>,
    },
    /// A tab connected. It has these chunks from an earlier connection.
    Attach {
        holds: Vec<ChunkId>,
        reply: Reply<Tab>,
    },
    Detach {
        id: u64,
    },
    /// A tab needs these builds, and no longer those it named before.
    RefersTo {
        tab: u64,
        builds: BTreeSet<u64>,
    },
    /// A tab does not hold these chunks, and wants what is on screen `again`.
    Unusable {
        tab: u64,
        chunks: Vec<ChunkId>,
        again: bool,
    },
    /// A tab sent a message.
    Send {
        message: ViewerMessage,
        reply: Reply<Result<MessageRecord, SessionError>>,
    },
    /// From the build task, as is what follows: a body of build `generation` is finished.
    Early {
        generation: u64,
        body: Arc<EarlyBody>,
    },
    Ended(Box<Ended>),
    Saved {
        path: PathBuf,
    },
    Shutdown {
        reply: Reply<()>,
    },
}

/// A build's result.
pub(super) struct Ended {
    pub generation: u64,
    pub finished: Finished,
    /// The parameters the build was made with.
    pub reading: Option<Reading>,
}

/// A connected tab; dropping it disconnects.
pub(super) struct Tab {
    pub outbox: Arc<Outbox>,
    id: u64,
    cmds: mpsc::UnboundedSender<Cmd>,
}

impl Tab {
    pub fn refers_to(&self, builds: Vec<u64>) {
        let (tab, builds) = (self.id, builds.into_iter().collect());
        let _ = self.cmds.send(Cmd::RefersTo { tab, builds });
    }

    pub fn unusable(&self, chunks: Vec<ChunkId>, again: bool) {
        let tab = self.id;
        let _ = self.cmds.send(Cmd::Unusable { tab, chunks, again });
    }

    /// As [`super::SessionHandle::set_params`]; the rows this tab gets then say that they have
    /// this change.
    pub async fn set_params(
        &self,
        pins: Pins,
        live: bool,
        edited: Option<BTreeMap<String, u64>>,
    ) -> Result<u64, SessionError> {
        let (reply, result) = oneshot::channel();
        let by = Some(self.id);
        let _ = self.cmds.send(Cmd::SetParams {
            by,
            pins,
            live,
            edited,
            reply,
        });
        result.await.unwrap_or(Err(SessionError::Ended))
    }
}

impl Drop for Tab {
    fn drop(&mut self) {
        let _ = self.cmds.send(Cmd::Detach { id: self.id });
    }
}

/// Messages on their way to the agent. They count as delivered only once [`Claim::confirm`]
/// is called, which belongs at the last step before they go out; dropped before that, they go
/// back into the queue. So a caller that vanishes between asking and receiving loses nothing,
/// and nobody else can get them meanwhile.
pub struct Claim {
    pub records: Vec<MessageRecord>,
    cmds: mpsc::UnboundedSender<Cmd>,
    open: bool,
}

impl Claim {
    pub(super) fn new(records: Vec<MessageRecord>, cmds: mpsc::UnboundedSender<Cmd>) -> Self {
        Claim {
            // Nothing to give back from an empty one.
            open: !records.is_empty(),
            records,
            cmds,
        }
    }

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

/// The scene on screen.
struct Shows {
    generation: u64,
    scene: Arc<Scene>,
    parcel: Arc<Parcel>,
    sources: Arc<Sources>,
    dir: Arc<GenDir>,
    /// Who measures, who measures volumes, and who looks for the mounting order; each once somebody
    /// asked.
    measuring: Option<Desk>,
    volumes: Option<Desk>,
    mounting: Option<Desk>,
}

impl Shows {
    fn counts(&self) -> Counts {
        Counts {
            nodes: self.scene.nodes.len(),
            faces: self.scene.faces.len(),
        }
    }
}

/// The geometry of a build.
pub(super) enum Kept {
    /// It is on screen.
    Scene(Arc<Scene>),
    /// Its files.
    Files(Arc<GenDir>),
}

struct Running {
    cancel: oneshot::Sender<()>,
    task: JoinHandle<()>,
}

pub(super) struct Session {
    /// Told to the tabs, so that one from before knows that another server answers.
    id: u64,
    cfg: SessionConfig,
    cmds: mpsc::UnboundedSender<Cmd>,
    spawner: Spawner,
    compiler: Compiler,
    workdir: Workdir,

    design: Option<PathBuf>,
    /// There is one as soon as a design is open.
    panel: Option<Box<PanelState>>,
    /// What its rows were read from; `None` when that is not the source any more.
    panel_from: Option<Arc<Sources>>,
    /// The messages up to this one are about an earlier panel.
    panel_after: u64,
    status: BuildStatus,
    /// The pins of the last build that was started.
    built_with: Pins,
    /// Newer ones wait for its end.
    again: bool,
    /// What the last finished build was made from, good or not.
    finished_from: Option<Arc<Sources>>,
    /// The values the user tried that it was made with.
    finished_with: Vec<ParamChange>,
    shows: Option<Shows>,
    /// The files of builds that are not on screen any more, but what the user saw of them may
    /// still be asked for ([`Session::forget`]).
    kept: BTreeMap<u64, (Arc<GenDir>, Counts)>,
    /// Of the build on screen, of those that are kept and of those a message without an answer was
    /// sent from: the values the user tried that they were made with, where there are any.
    tried: BTreeMap<u64, Vec<ParamChange>>,
    running: Option<Running>,
    /// What the tabs were told is finished of it.
    early: Vec<Arc<EarlyBody>>,
    /// `show` calls waiting for the running build, with the generation each asked for.
    waiting: Vec<(u64, Reply<Result<Shown, SessionError>>)>,
    /// Pictures being drawn.
    drawing: Vec<Running>,
    /// Tasks that still have to reap a child.
    reaping: Vec<JoinHandle<()>>,
    layout: Option<Wanted>,
    /// How many layouts the agent asked for.
    layouts: u64,

    messages: Messages,
    push: bool,
    inbox: Vec<Reply<Claim>>,
    pushers: Vec<Reply<Claim>>,
    link: AgentLink,
    unread: watch::Sender<Unread>,

    tabs: BTreeMap<u64, Arc<Outbox>>,
    /// The builds each tab said it needs.
    referred: BTreeMap<u64, BTreeSet<u64>>,
    /// How many changes of the parameters came from each tab.
    heard: BTreeMap<u64, u64>,
    next_tab: u64,
    /// One save at a time.
    saving: Arc<tokio::sync::Mutex<()>>,
}

impl Session {
    pub fn new(cfg: SessionConfig, cmds: mpsc::UnboundedSender<Cmd>) -> Result<Self, StartError> {
        let started = SystemTime::now().duration_since(SystemTime::UNIX_EPOCH);
        Ok(Session {
            id: started.map_or(0, |t| t.as_micros() as u64),
            link: if cfg.agent {
                AgentLink::NotListening
            } else {
                AgentLink::Absent
            },
            unread: watch::Sender::default(),
            cfg,
            cmds,
            spawner: Spawner::start().map_err(StartError::Other)?,
            compiler: Compiler::default(),
            workdir: Workdir::create().map_err(StartError::Files)?,
            design: None,
            panel: None,
            panel_from: None,
            panel_after: 0,
            status: BuildStatus {
                generation: 0,
                state: BuildState::Idle,
                shown: None,
                finished: None,
                tried: Vec::new(),
            },
            built_with: Pins::new(),
            again: false,
            finished_from: None,
            finished_with: Vec::new(),
            shows: None,
            kept: BTreeMap::new(),
            tried: BTreeMap::new(),
            running: None,
            early: Vec::new(),
            waiting: Vec::new(),
            drawing: Vec::new(),
            reaping: Vec::new(),
            layout: None,
            layouts: 0,
            messages: Messages::default(),
            push: false,
            inbox: Vec::new(),
            pushers: Vec::new(),
            tabs: BTreeMap::new(),
            referred: BTreeMap::new(),
            heard: BTreeMap::new(),
            next_tab: 0,
            saving: Arc::default(),
        })
    }

    pub fn unread(&self) -> watch::Receiver<Unread> {
        self.unread.subscribe()
    }

    pub fn compiler(&self) -> Compiler {
        self.compiler.clone()
    }

    pub async fn run(mut self, mut queue: mpsc::UnboundedReceiver<Cmd>, http: HttpServer) {
        while let Some(cmd) = queue.recv().await {
            if let Cmd::Shutdown { reply } = cmd {
                // Whoever asks from here on is told that the session has ended.
                queue.close();
                self.end(http).await;
                let _ = reply.send(());
                return;
            }
            self.handle(cmd);
        }
    }

    /// One command. Never waits: what takes time runs in a task and comes back as a command.
    pub fn handle(&mut self, cmd: Cmd) {
        match cmd {
            Cmd::Open {
                design,
                panel,
                reply,
            } => {
                self.open(design, panel);
                let _ = reply.send(Ok(()));
            }
            Cmd::Show { reply } => {
                if let Some(panel) = &mut self.panel {
                    panel.agent_shows();
                }
                match self.build(Trigger::Agent) {
                    Ok(asked) => {
                        self.waiting.push((asked, reply));
                        if self.running.is_none() {
                            self.answer_shows(Vec::new());
                        }
                    }
                    Err(e) => {
                        let _ = reply.send(Err(e));
                    }
                }
                self.send_params();
            }
            Cmd::Reload { reply } => {
                let _ = reply.send(self.build(Trigger::Reload));
            }
            Cmd::SetLayout { of, request, reply } => {
                let _ = reply.send(self.set_layout(of, request));
            }
            Cmd::Inbox { wait, reply } => {
                self.inbox.push(reply);
                self.deliver();
                if !wait {
                    // Not served, so nothing is there.
                    if let Some(reply) = self.inbox.pop() {
                        let _ = reply.send(self.claim(0));
                    }
                }
                self.refresh_link();
            }
            Cmd::NextPush { reply } => {
                self.pushers.push(reply);
                self.deliver();
            }
            Cmd::WaiterGone => self.refresh_link(),
            Cmd::Delivered { ids } => {
                for record in self.messages.settle(&ids) {
                    tracing::info!(message = record.id, "delivered");
                    self.received(&record, true);
                    self.tell(&ServerMsg::Message(record));
                }
            }
            Cmd::Unclaim { ids } => {
                if !ids.is_empty() {
                    tracing::info!(messages = ?ids, "not delivered, queued again");
                }
                self.messages.unclaim(&ids);
                self.deliver();
                self.refresh_link();
            }
            Cmd::Requeue { ids } => {
                for record in self.messages.requeue(&ids) {
                    tracing::info!(message = record.id, "its answer was ignored, queued again");
                    self.received(&record, false);
                    self.tell(&ServerMsg::Message(record));
                }
                self.deliver();
                self.refresh_link();
            }
            Cmd::SetAgentPush { on, reply } => {
                self.push = on;
                self.deliver();
                self.refresh_link();
                let _ = reply.send(());
            }
            Cmd::Reply { id, text, reply } => {
                let record = self.messages.reply(id, text);
                if let Ok(record) = &record {
                    tracing::info!(message = id, "answered");
                    self.tell(&ServerMsg::Message(record.clone()));
                    self.forget();
                }
                let _ = reply.send(record);
            }
            Cmd::Query {
                generation,
                query,
                reply,
            } => self.query(generation, query, reply),
            Cmd::Render { spec, reply } => self.render(spec, reply),
            Cmd::Scene { reply } => {
                let _ = reply.send(self.shows.as_ref().map(|s| s.scene.clone()));
            }
            Cmd::SceneOf { generation, reply } => {
                let shown = self.shows.as_ref().filter(|s| s.generation == generation);
                let kept = match shown {
                    Some(shows) => Some(Kept::Scene(shows.scene.clone())),
                    None => (self.kept.get(&generation)).map(|(dir, _)| Kept::Files(dir.clone())),
                };
                let _ = reply.send(kept);
            }
            Cmd::Status { reply } => {
                let _ = reply.send(SessionStatus {
                    build: self.status.clone(),
                    shown_from: self.shows.as_ref().map(|s| s.sources.clone()),
                    finished_from: self.finished_from.clone(),
                    finished_with: self.finished_with.clone(),
                    link: self.link,
                    viewers: self.tabs.len(),
                    queued: self.messages.queued(),
                    params: self.panel.as_ref().and_then(|p| p.wire(0)),
                });
            }
            Cmd::Messages { reply } => {
                let _ = reply.send(self.messages.all());
            }
            Cmd::SetParams {
                by,
                pins,
                live,
                edited,
                reply,
            } => {
                let tab = by.and_then(|tab| self.tabs.get(&tab));
                if let (Some(panel), Some(edited), Some(tab)) = (&self.panel, &edited, tab) {
                    for why in panel.late(edited) {
                        tab.failed("parameter", why);
                    }
                }
                let result = self.set_params(pins, live, edited.as_ref());
                if let Some(heard) = by.and_then(|tab| self.heard.get_mut(&tab)) {
                    *heard += 1;
                }
                // After the build has started: a tab that hears of its change here knows that no
                // picture from before is the one for it.
                self.send_params();
                let _ = reply.send(result);
            }
            Cmd::Tried { builds, reply } => {
                let tried = builds.into_iter();
                let tried = tried.filter_map(|b| Some((b, self.tried.get(&b)?.clone())));
                let _ = reply.send(tried.collect());
            }
            Cmd::SaveParams { reply } => self.save(reply),
            Cmd::Saved { path } => self.tell(&ServerMsg::ParamsSaved {
                path: path.display().to_string(),
            }),
            Cmd::Attach { holds, reply } => {
                let _ = reply.send(self.attach(holds));
            }
            // Until the next build the files stay: a tab that only lost its connection comes
            // back and names them again.
            Cmd::Detach { id } => {
                self.tabs.remove(&id);
                self.referred.remove(&id);
                self.heard.remove(&id);
                tracing::info!(tab = id, tabs = self.tabs.len(), "disconnected");
            }
            Cmd::RefersTo { tab, builds } => {
                if self.tabs.contains_key(&tab) {
                    self.referred.insert(tab, builds);
                    self.forget();
                }
            }
            Cmd::Unusable { tab, chunks, again } => {
                if let Some(outbox) = self.tabs.get(&tab) {
                    tracing::warn!(tab, ?chunks, again, "a tab cannot use what it was sent");
                    outbox.put(|w| {
                        w.unusable(&chunks);
                        if again {
                            self.put_model(w);
                        }
                    });
                }
            }
            Cmd::Send { message, reply } => self.take_in(message, reply),
            Cmd::Early { generation, body } => self.finished_early(generation, body),
            Cmd::Ended(ended) => self.ended(*ended),
            // `run` handles it; here only to have every case.
            Cmd::Shutdown { reply } => drop(reply),
        }
        let unread = self.messages.unread();
        self.unread
            .send_if_modified(|old| std::mem::replace(old, unread) != unread);
    }

    // -----------------------------------------------------------------------
    // Builds
    // -----------------------------------------------------------------------

    fn open(&mut self, design: PathBuf, panel: Box<PanelState>) {
        let function = |p: &PanelState| match &p.of {
            Of::Design => None,
            Of::Function { name, .. } => Some(name.clone()),
        };
        let shown = self.panel.as_deref().map(function);
        let same = self.design.as_ref() == Some(&design) && shown == Some(function(&panel));
        tracing::info!(design = %design.display(), function = ?function(&panel), same, "open");
        self.design = Some(design);
        // The same design again: what the user tries in it stays, as over a `show`. The values of
        // a part function are read from its wrapper again.
        if !same || panel.of != Of::Design {
            self.panel = Some(panel);
            self.panel_from = None;
            self.panel_after = self.messages.newest();
        }
        if !same {
            self.stop_build();
            for (_, reply) in self.waiting.drain(..) {
                let _ = reply.send(Err(SessionError::Refused(
                    "another design was opened meanwhile".into(),
                )));
            }
            self.drop_scene(QueryError::NoScene);
            self.layout = None;
            self.again = false;
            self.status.state = BuildState::Idle;
            self.status.finished = None;
            self.finished_from = None;
            self.finished_with.clear();
        }
        let hello = self.hello();
        let status = self.status.clone();
        for tab in self.tabs.values() {
            tab.put(|w| {
                w.hello = Some(hello.clone());
                w.build = Some(status.clone());
                if !same {
                    w.end_scene();
                }
            });
        }
        self.send_params();
        if let Some(why) = self.panel.as_ref().and_then(|p| p.lost.clone()) {
            let what = "wrapper".into();
            self.tell(&ServerMsg::Failed { what, why });
        }
    }

    /// Start building the design as it is now; whatever was building is replaced.
    fn build(&mut self, trigger: Trigger) -> Result<u64, SessionError> {
        let design = self.design.clone().ok_or(SessionError::NoDesign)?;
        // Before anything of it is read, so no edit from here on is missed.
        let sources = Sources::of_design(&design);
        let replaced = self.stop_build();
        // This one has the newest pins.
        self.again = false;
        self.status.generation += 1;
        let generation = self.status.generation;
        let panel = self.panel.as_ref().map(|p| p.job(&design));
        self.built_with = panel.as_ref().map(|p| p.pins.clone()).unwrap_or_default();
        let pins = self.built_with.len();
        tracing::info!(generation, ?trigger, replaced, pins, "build started");
        if !design.exists() {
            let path = design.display().to_string();
            self.finish(
                BuildState::SourceMissing { path },
                sources.into(),
                Vec::new(),
            );
            return Ok(generation);
        }
        let dir = match self.workdir.generation(generation) {
            Ok(dir) => dir,
            Err(e) => {
                let folder = self.workdir.path().display();
                let status = format!("it has no folder to write to in `{folder}`: {e}");
                let state = BuildState::Crashed {
                    status,
                    stderr_tail: String::new(),
                };
                self.finish(state, sources.into(), Vec::new());
                return Ok(generation);
            }
        };

        let mut job = build::Job {
            exe: self.cfg.datum_exe.clone(),
            design: design.clone(),
            deflection: self.cfg.deflection,
            part: match panel.as_ref().map(|p| p.of.clone()) {
                Some(Of::Function { name, output }) => Some(build::Part {
                    function: name,
                    wrapper: output,
                }),
                _ => None,
            },
            pins: self.built_with.clone(),
            begun: Instant::now(),
            timeout: self.cfg.build_timeout,
            generation,
            sources,
            dir,
            before: (self.shows.as_ref()).map(|s| Before::of(&s.scene, &s.parcel)),
        };
        let spawner = self.spawner.clone();
        let compiler = self.compiler.clone();
        let cmds = self.cmds.clone();
        let known = self.panel_from.clone();
        let before = std::mem::take(&mut self.reaping);
        let (cancel, mut cancelled) = oneshot::channel();
        let task = tokio::spawn(async move {
            for task in before {
                let _ = task.await;
            }
            let ended = |finished, reading| {
                let _ = cmds.send(Cmd::Ended(Box::new(Ended {
                    generation,
                    finished,
                    reading,
                })));
            };
            // Given up with this task, and then it does not start any more.
            let mut reading = AbortOnDrop(tokio::spawn({
                let left = job.left();
                async move {
                    let read = async { panel?.read(&compiler).await };
                    tokio::time::timeout(left, read).await.map_err(|_| ())
                }
            }));
            let mut read = None;
            // Pins are looked at before the build when the source may be another one by now: some
            // may have no parameter any more. Else it is read beside the build, so neither
            // opening a design nor dragging a slider takes longer for it.
            let unchanged = move || known.is_some_and(|sources| sources.changed().is_none());
            let first = !job.pins.is_empty()
                && !tokio::task::spawn_blocking(unchanged)
                    .await
                    .unwrap_or(false);
            if first {
                read = tokio::select! {
                    biased;
                    _ = &mut cancelled => return,
                    read = &mut reading.0 => Some(read),
                };
                match &read {
                    Some(Ok(Ok(Some(reading)))) => job.pins = reading.pins.clone(),
                    Some(Ok(Err(()))) => {
                        let outcome = Outcome::TimedOut;
                        let sources = job.sources;
                        return ended(Finished { outcome, sources }, None);
                    }
                    _ => {}
                }
            }
            let early = |body| {
                let _ = cmds.send(Cmd::Early { generation, body });
            };
            let Some(mut finished) = build::run(&spawner, job, &mut cancelled, early).await else {
                return;
            };
            let read = match read {
                Some(read) => read,
                None => tokio::select! {
                    biased;
                    _ = &mut cancelled => return,
                    read = &mut reading.0 => read,
                },
            };
            if let Ok(Err(())) = read {
                finished.outcome = Outcome::TimedOut;
            }
            ended(finished, read.ok().and_then(Result::ok).flatten());
        });
        self.running = Some(Running { cancel, task });
        self.status.state = BuildState::Running { trigger };
        self.send_status();
        Ok(generation)
    }

    /// Kill the running build, if any.
    fn stop_build(&mut self) -> bool {
        let Some(running) = self.running.take() else {
            return false;
        };
        let _ = running.cancel.send(());
        self.reaping.push(running.task);
        self.end_early();
        true
    }

    fn finished_early(&mut self, generation: u64, body: Arc<EarlyBody>) {
        // One of a build that was replaced may still be on its way.
        if self.running.is_none() || generation != self.status.generation {
            return;
        }
        if self.early.is_empty() {
            tracing::info!(generation, "first new body");
        }
        for tab in self.tabs.values() {
            tab.put(|w| w.early.push_back(body.clone()));
        }
        self.early.push(body);
    }

    fn end_early(&mut self) {
        self.early.clear();
        for tab in self.tabs.values() {
            tab.put(|w| w.end_early());
        }
    }

    fn ended(&mut self, ended: Ended) {
        if self.running.is_none() || ended.generation != self.status.generation {
            tracing::info!(
                generation = ended.generation,
                "result dropped, a newer build runs"
            );
            return;
        }
        self.running = None;
        let sources = Arc::new(ended.finished.sources);
        // A pin that does not fit the source would fail again.
        let fits = |reading: &Reading| reading.pins == self.built_with;
        if !ended.reading.as_ref().is_some_and(fits) {
            self.panel_from = None;
        }
        let made_with = match (&ended.reading, &self.panel) {
            (Some(reading), _) => reading.changes(),
            (None, Some(panel)) => panel.changes(&self.built_with),
            (None, None) => Vec::new(),
        };
        let state = match ended.finished.outcome {
            Outcome::Done(built) => {
                self.drop_scene(QueryError::StaleRef {
                    built: self.status.shown.unwrap_or_default(),
                    current: ended.generation,
                });
                self.shows = Some(Shows {
                    generation: ended.generation,
                    scene: built.scene,
                    parcel: built.parcel,
                    sources: sources.clone(),
                    dir: built.dir,
                    measuring: None,
                    volumes: None,
                    mounting: None,
                });
                self.status.shown = Some(ended.generation);
                self.status.tried = made_with.clone();
                if !made_with.is_empty() {
                    (self.tried).insert(ended.generation, made_with.clone());
                }
                if let (Some(panel), Some(reading)) = (&mut self.panel, ended.reading) {
                    self.panel_from = Some(sources.clone());
                    for why in panel.built(reading, ended.generation) {
                        self.tell(&ServerMsg::Failed {
                            what: "parameter".into(),
                            why,
                        });
                    }
                    self.send_params();
                }
                BuildState::Done {
                    seconds: built.seconds,
                    triangles: built.summary.triangles,
                    faces_exact: built.summary.faces_exact,
                    faces: built.summary.faces,
                    empty: built.summary.empty,
                    warnings: built.summary.warnings,
                }
            }
            Outcome::Rejected(diagnostics) => BuildState::Rejected { diagnostics },
            Outcome::Crashed {
                status,
                stderr_tail,
            } => BuildState::Crashed {
                status,
                stderr_tail,
            },
            Outcome::TimedOut => BuildState::TimedOut {
                seconds: self.cfg.build_timeout.as_secs_f64(),
            },
        };
        self.finish(state, sources, made_with);
        // The scene was unpacked on all cores, and what it and the last one took stays with each of
        // their threads otherwise: after 36 builds of a big machine 850 MB instead of 380.
        tokio::task::spawn_blocking(crate::memory::give_back_freed);
    }

    /// The build of the current generation, made from `sources` and with these values, ended like
    /// this.
    fn finish(&mut self, state: BuildState, sources: Arc<Sources>, made_with: Vec<ParamChange>) {
        let generation = self.status.generation;
        self.status.finished = Some(generation);
        self.finished_from = Some(sources);
        self.finished_with = made_with;
        match &state {
            BuildState::Done {
                seconds,
                triangles,
                faces_exact,
                faces,
                empty,
                warnings,
            } => {
                tracing::info!(
                    generation,
                    seconds,
                    triangles,
                    faces,
                    faces_exact,
                    empty,
                    faces_by_op = faces.saturating_sub(*faces_exact),
                    warnings = warnings.len(),
                    "build done"
                );
            }
            BuildState::Rejected { diagnostics } => {
                let codes: Vec<_> = diagnostics
                    .iter()
                    .filter_map(|d| d.code.as_deref())
                    .collect();
                tracing::info!(generation, ?codes, "build rejected");
            }
            failed => tracing::warn!(generation, outcome = ?failed, "build failed"),
        }
        let good = matches!(state, BuildState::Done { .. });
        self.status.state = state;
        let mut unknown = Vec::new();
        if let Some(shows) = self.shows.as_ref().filter(|_| good) {
            self.early.clear();
            for tab in self.tabs.values() {
                tab.put(|w| w.finished(shows.parcel.clone()));
            }
            unknown = self.send_layout().1;
        } else {
            self.end_early();
        }
        self.answer_shows(unknown);
        // Of values that wait the tabs hear in one breath with this end: to them the picture for
        // the newest ones is still to come.
        if !std::mem::take(&mut self.again) || self.build(Trigger::Params).is_err() {
            self.send_status();
        }
    }

    fn answer_shows(&mut self, unknown: Vec<String>) {
        if self.waiting.is_empty() {
            return;
        }
        // Only a good build has read the source.
        let good = matches!(self.status.state, BuildState::Done { .. });
        let panel = self.panel.as_mut().filter(|_| good);
        let not_taken = panel.map(|p| p.not_taken()).unwrap_or_default();
        for (asked, reply) in self.waiting.drain(..) {
            let _ = reply.send(Ok(Shown {
                status: self.status.clone(),
                asked,
                unknown: unknown.clone(),
                made_with: self.finished_with.clone(),
                shown_from: self.shows.as_ref().map(|s| s.sources.clone()),
                not_taken: not_taken.clone(),
            }));
        }
    }

    /// Take the scene off the screen; questions still open about it are answered `why`.
    fn drop_scene(&mut self, why: QueryError) {
        self.status.shown = None;
        self.status.tried.clear();
        let Some(shows) = self.shows.take() else {
            return;
        };
        // A step is one of this build, the rest of the layout is for every one.
        if let Some(wanted) = &mut self.layout {
            (wanted.request.apart).take_if(|apart| matches!(apart, ApartRequest::Step { .. }));
        }
        let counts = shows.counts();
        self.kept.insert(shows.generation, (shows.dir, counts));
        self.forget();
        let desks = [shows.measuring, shows.volumes, shows.mounting];
        let desks = desks.into_iter().flatten();
        self.reaping
            .extend(desks.map(|desk| desk.retire(why.clone())));
    }

    /// Delete the files of builds that nothing points to any more: no message without an answer
    /// and no tab. The one that was on screen last stays: a tab that is just getting it has not
    /// named it yet.
    fn forget(&mut self) {
        let last = self.kept.keys().next_back().copied();
        let (messages, referred) = (&self.messages, &self.referred);
        self.kept.retain(|generation, _| {
            Some(*generation) == last
                || messages.need(*generation)
                || referred.values().any(|builds| builds.contains(generation))
        });
        let shown = self.shows.as_ref().map(|s| s.generation);
        let kept = &self.kept;
        (self.tried).retain(|build, _| {
            Some(*build) == shown || kept.contains_key(build) || messages.looked_at(*build)
        });
    }

    // -----------------------------------------------------------------------
    // Questions and layouts
    // -----------------------------------------------------------------------

    fn query(
        &mut self,
        generation: Option<u64>,
        query: Query,
        reply: Reply<Result<Answered, QueryError>>,
    ) {
        let Some(shows) = &mut self.shows else {
            let _ = reply.send(Err(QueryError::NoScene));
            return;
        };
        if let Some(built) = generation.filter(|g| *g != shows.generation) {
            let _ = reply.send(Err(QueryError::StaleRef {
                built,
                current: shows.generation,
            }));
            return;
        }
        let work = Work::on(&query);
        if work == Work::Mounting && shows.scene.assemblies.is_empty() {
            let _ = reply.send(Err(QueryError::OnePart));
            return;
        }
        let desk = match work {
            Work::Measure => &mut shows.measuring,
            Work::Volume => &mut shows.volumes,
            Work::Mounting => &mut shows.mounting,
        };
        let desk = desk.get_or_insert_with(|| {
            Desk::open(
                self.spawner.clone(),
                Setup {
                    work,
                    exe: self.cfg.datum_exe.clone(),
                    generation: shows.generation,
                    dir: shows.dir.clone(),
                    timeout: work.limit(self.cfg.build_timeout),
                },
            )
        });
        desk.ask(Question { query, reply });
    }

    /// Several may be drawn at once. One goes on when the scene is replaced: it holds that
    /// build's files, and its result says which build it shows.
    fn render(&mut self, spec: RenderSpec, reply: Reply<Result<Rendered, QueryError>>) {
        let Some(shows) = &self.shows else {
            let _ = reply.send(Err(QueryError::NoScene));
            return;
        };
        self.drawing.retain(|running| !running.task.is_finished());
        let job = render::Job {
            exe: self.cfg.datum_exe.clone(),
            generation: shows.generation,
            dir: shows.dir.clone(),
            timeout: self.cfg.build_timeout,
            spec,
        };
        let (cancel, cancelled) = oneshot::channel();
        let task = tokio::spawn(render::run(self.spawner.clone(), job, cancelled, reply));
        self.drawing.push(Running { cancel, task });
    }

    fn set_layout(
        &mut self,
        of: Option<u64>,
        request: LayoutRequest,
    ) -> Result<LayoutResult, SessionError> {
        let shown = self.shows.as_ref().map(|s| &*s.scene);
        if of.is_some() && of != shown.map(|s| s.generation) {
            return Err(SessionError::Rebuilt);
        }
        self.layouts += 1;
        self.layout = Some(Wanted {
            number: self.layouts,
            ids: shown.map_or_else(Default::default, |s| layout::ids(&request, s)),
            request,
            camera_due: true,
        });
        let (layout, unknown) = self.send_layout();
        Ok(LayoutResult { layout, unknown })
    }

    /// The remembered layout for the scene on screen, sent to the tabs. Its camera goes out
    /// only once: after a rebuild the user keeps the view they turned to.
    fn send_layout(&mut self) -> (Option<Layout>, Vec<String>) {
        let (Some(wanted), Some(shows)) = (&mut self.layout, &self.shows) else {
            return (None, Vec::new());
        };
        let (layout, unknown) = layout::resolve(wanted, &shows.scene);
        tracing::info!(generation = layout.generation, ?unknown, "layout");
        let mut sent = layout.clone();
        if !std::mem::take(&mut wanted.camera_due) {
            sent.camera = None;
        }
        for tab in self.tabs.values() {
            tab.put(|w| {
                // One that still waits has a camera nobody saw.
                let unseen = w.layout.take().and_then(|l| l.camera);
                let mut sent = sent.clone();
                if sent.camera.is_none() && unseen.is_some() {
                    sent.camera = layout.camera.clone();
                }
                w.layout = Some(sent);
            });
        }
        (Some(layout), unknown)
    }

    // -----------------------------------------------------------------------
    // Messages
    // -----------------------------------------------------------------------

    fn take_in(
        &mut self,
        message: ViewerMessage,
        reply: Reply<Result<MessageRecord, SessionError>>,
    ) {
        if !self.cfg.agent {
            let why = "no agent belongs to this viewer, so nobody would read it";
            let _ = reply.send(Err(SessionError::Refused(why.into())));
            return;
        }
        let counts = |generation| match &self.shows {
            Some(shows) if shows.generation == generation => Some(shows.counts()),
            _ => self.kept.get(&generation).map(|(_, counts)| *counts),
        };
        if let Err(why) = numbers::check(&message, self.status.generation, counts) {
            let _ = reply.send(Err(SessionError::Refused(why)));
            return;
        }
        let record = match self.messages.accept(message, self.status.shown) {
            Ok(Accepted::New(record)) => {
                tracing::info!(message = record.id, generation = ?self.status.shown,
                    older_picks = record.sent_at_generation.is_some(), "queued");
                self.tell(&ServerMsg::Message(record.clone()));
                self.deliver();
                self.refresh_link();
                Ok(record)
            }
            Ok(Accepted::Repeat(record)) => {
                tracing::info!(message = record.id, "sent again, ignored");
                // The only sign for the sender that it had arrived.
                self.tell(&ServerMsg::Message(record.clone()));
                Ok(record)
            }
            Err(why) => Err(SessionError::Refused(why)),
        };
        let _ = reply.send(record);
    }

    /// Hand waiting messages to whoever waits. The inbox goes first: an agent that sits in an
    /// `inbox` call sees a pushed message only after the call returns.
    fn deliver(&mut self) {
        self.inbox.retain(|waiter| !waiter.is_closed());
        self.pushers.retain(|waiter| !waiter.is_closed());
        if !self.inbox.is_empty() {
            let claim = self.claim(usize::MAX);
            if !claim.records.is_empty() {
                // A waiter gone in this moment drops the claim, which queues it again.
                let _ = self.inbox.remove(0).send(claim);
            }
        }
        while self.push && !self.pushers.is_empty() {
            let claim = self.claim(1);
            if claim.records.is_empty() {
                break;
            }
            let _ = self.pushers.remove(0).send(claim);
        }
    }

    fn claim(&mut self, most: usize) -> Claim {
        Claim::new(self.messages.claim(most), self.cmds.clone())
    }

    fn refresh_link(&mut self) {
        self.inbox.retain(|waiter| !waiter.is_closed());
        let link = if !self.cfg.agent {
            AgentLink::Absent
        } else if self.push {
            AgentLink::Push
        } else if self.inbox.is_empty() {
            AgentLink::NotListening
        } else {
            AgentLink::Polling
        };
        if link != self.link {
            self.link = link;
            tracing::info!(?link, "agent");
            for tab in self.tabs.values() {
                tab.put(|w| w.link = Some(link));
            }
        }
    }

    // -----------------------------------------------------------------------
    // Parameters
    // -----------------------------------------------------------------------

    fn set_params(
        &mut self,
        pins: Pins,
        live: bool,
        edited: Option<&BTreeMap<String, u64>>,
    ) -> Result<u64, SessionError> {
        let panel = self.panel.as_mut().filter(|p| !p.is_empty());
        let panel = panel.ok_or_else(|| SessionError::Refused(NO_PANEL.into()))?;
        panel.set(pins, edited).map_err(SessionError::Refused)?;
        let built = *panel.pins() == self.built_with;
        let done = matches!(self.status.state, BuildState::Done { .. });
        if built && (self.running.is_some() || done) {
            // They let go of a slider that stands where it stood: the build for it is there, or on
            // its way.
            self.again = false;
            return Ok(self.status.generation);
        }
        if live && self.running.is_some() {
            self.again = true;
            return Ok(self.status.generation + 1);
        }
        self.build(Trigger::Params)
    }

    /// The agent has got a message, or not after all.
    fn received(&mut self, record: &MessageRecord, arrived: bool) {
        let of_this = record.id > self.panel_after;
        if let Some(panel) = self.panel.as_mut().filter(|_| of_this) {
            panel.received(&record.message.parameters, arrived);
        }
    }

    fn save(&mut self, reply: Reply<Result<PathBuf, SessionError>>) {
        let refuse = |why: String| Err(SessionError::Refused(why));
        let (Some(panel), Some(design)) = (&self.panel, &self.design) else {
            let _ = reply.send(refuse(NO_PANEL.into()));
            return;
        };
        if let Some(why) = panel.unsaveable() {
            let _ = reply.send(refuse(why));
            return;
        }
        let job = panel.job(design);
        let compiler = self.compiler.clone();
        let cmds = self.cmds.clone();
        let saving = self.saving.clone();
        tokio::spawn(async move {
            let _one_at_a_time = saving.lock().await;
            let saved = job.save(&compiler).await;
            match &saved {
                Ok(path) => {
                    tracing::info!(path = %path.display(), "wrapper saved");
                    let _ = cmds.send(Cmd::Saved { path: path.clone() });
                }
                Err(why) => tracing::warn!(why, "wrapper not saved"),
            }
            let _ = reply.send(saved.map_err(SessionError::Refused));
        });
    }

    // -----------------------------------------------------------------------
    // Tabs
    // -----------------------------------------------------------------------

    /// A new tab gets the whole current state, in the order the outbox sends it.
    fn attach(&mut self, holds: Vec<ChunkId>) -> Tab {
        self.next_tab += 1;
        let id = self.next_tab;
        let outbox = Arc::new(Outbox::new(holds));
        let layout = match (&self.layout, &self.shows) {
            (Some(wanted), Some(shows)) => Some(layout::resolve(wanted, &shows.scene).0),
            _ => None,
        };
        outbox.put(|w| {
            w.hello = Some(self.hello());
            w.build = Some(self.status.clone());
            self.put_model(w);
            w.layout = layout;
            w.events.push_back(ServerMsg::Messages {
                all: self.messages.all(),
            });
            w.params = Some(self.panel.as_ref().and_then(|p| p.wire(0)));
            w.link = Some(self.link);
        });
        self.tabs.insert(id, outbox.clone());
        self.heard.insert(id, 0);
        tracing::info!(tab = id, tabs = self.tabs.len(), "connected");
        Tab {
            outbox,
            id,
            cmds: self.cmds.clone(),
        }
    }

    /// The scene on screen, and what is finished of the build that runs.
    fn put_model(&self, w: &mut Waiting) {
        w.scene = self.shows.as_ref().map(|s| s.parcel.clone());
        w.early = self.early.iter().cloned().collect();
    }

    fn hello(&self) -> ServerMsg {
        let name = |p: &PathBuf| p.file_name().map(|n| n.to_string_lossy().into_owned());
        let title = self.design.as_ref().and_then(name).unwrap_or_default();
        hello(title, self.id)
    }

    fn tell(&self, msg: &ServerMsg) {
        for tab in self.tabs.values() {
            tab.event(msg.clone());
        }
    }

    fn send_status(&self) {
        for tab in self.tabs.values() {
            tab.put(|w| w.build = Some(self.status.clone()));
        }
    }

    fn send_params(&self) {
        for (id, tab) in &self.tabs {
            let heard = self.heard.get(id).copied().unwrap_or_default();
            let params = self.panel.as_ref().and_then(|p| p.wire(heard));
            tab.put(|w| w.params = Some(params));
        }
    }

    // -----------------------------------------------------------------------
    // The end
    // -----------------------------------------------------------------------

    async fn end(mut self, http: HttpServer) {
        tracing::info!("session ends");
        self.stop_build();
        self.drop_scene(QueryError::Kernel {
            why: SessionError::Ended.to_string(),
        });
        for drawing in self.drawing.drain(..) {
            let _ = drawing.cancel.send(());
            self.reaping.push(drawing.task);
        }
        for (_, reply) in self.waiting.drain(..) {
            let _ = reply.send(Err(SessionError::Ended));
        }
        for tab in self.tabs.values() {
            tab.put(|w| {
                w.link = Some(AgentLink::Ended);
                w.closed = true;
            });
        }
        http.stop(GOODBYE).await;
        // After the last child is reaped nothing writes into the folder any more.
        for task in self.reaping.drain(..) {
            let _ = task.await;
        }
        // A save under way finishes: half a wrapper helps nobody.
        let _ = self.saving.lock().await;
    }
}

const NO_PANEL: &str = "the design has no parameters to try";

/// A task that does not outlive whoever waits for it.
struct AbortOnDrop<T>(JoinHandle<T>);

impl<T> Drop for AbortOnDrop<T> {
    fn drop(&mut self) {
        self.0.abort();
    }
}

/// The server's greeting; also what a tab of another protocol version gets, and only that.
pub(super) fn hello(title: String, session: u64) -> ServerMsg {
    ServerMsg::Hello {
        proto: PROTO_VERSION,
        datum: env!("CARGO_PKG_VERSION").into(),
        title,
        session,
    }
}
