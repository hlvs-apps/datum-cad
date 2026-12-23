//! [`SessionHandle`]: what the agent's tools, `datum configure` and the browser connections
//! hold of a session.

use std::collections::BTreeMap;
use std::future::Future;
use std::net::{IpAddr, Ipv4Addr, Ipv6Addr, SocketAddr};
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::Duration;

use datum_view_proto::{
    AgentLink, Answer, BuildStatus, Camera, ChunkId, ColorBy, Explode, Layout, MessageRecord,
    NamedView, ParamChange, Params, Query, QueryError, Scene, SectionPlane, SourceRef,
    ViewerMessage,
};
use tokio::sync::{mpsc, oneshot, watch};

use crate::configure;
use crate::display::protocol::{Legend, Missing, RenderSpec};

use super::build;
use super::panel::{Compiler, PanelState};
use super::session::{Claim, Cmd, Kept, Tab};
use super::sources::Sources;

/// What to show.
#[derive(Clone, Debug)]
pub struct Open {
    /// A `.datum` file or a module folder.
    pub design: PathBuf,
    /// Show one part function with its parameters instead of what `fn main` emits. `None`: all
    /// of the design, with the parameters it has.
    pub panel: Option<Panel>,
}

/// The parameter panel of one part function.
#[derive(Clone, Debug)]
pub struct Panel {
    /// `part` or `alias::part`; `None`: what `fn main` emits first.
    pub function: Option<String>,
    /// The wrapper file Save writes. Pins it already holds are taken over.
    pub output: PathBuf,
    /// First pins, name to value as typed (`62.5mm`); they win over the wrapper's.
    pub pins: BTreeMap<String, String>,
}

/// How a `show` ended.
#[derive(Clone, Debug)]
pub struct Shown {
    /// The build that ended. Its generation is higher than `asked` when a Reload, a parameter
    /// change or another `show` replaced the one asked for: the newer one has read the source
    /// later, so it answers the question too.
    pub status: BuildStatus,
    #[cfg_attr(not(test), allow(dead_code))] // The status says it all; here only tests look.
    pub asked: u64,
    /// Names of the remembered layout that the new scene does not have.
    pub unknown: Vec<String>,
    /// The values the user tries that it was built with, instead of the source's. Of a good build
    /// the same as `status.tried`.
    pub made_with: Vec<ParamChange>,
    /// As in [`SessionStatus`].
    pub shown_from: Option<Arc<Sources>>,
    /// Values the user had sent to the agent that the source does not have now.
    pub not_taken: Vec<NotTaken>,
}

/// A value the user asked for and did not get.
#[derive(Clone, Debug, PartialEq)]
pub struct NotTaken {
    /// [`ParamChange::name`].
    pub name: String,
    pub wanted: String,
    /// What the source gives instead; `None`: nothing, or it cannot be told.
    pub has: Option<String>,
    /// Where it does.
    pub source: Option<SourceRef>,
    /// The source has no parameter of that name any more.
    pub gone: bool,
}

/// The view the agent wants. Things are named `2101_kopf` (a part or a group), `bore_hole` (a
/// construction step), `kopf.datum:42` (what that line makes) or by an id of the scene on
/// screen (`node:7@3`). The session remembers the request and resolves it again for every new
/// scene; an id then means what stands in the same place of the tree.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct LayoutRequest {
    /// `None` leaves the user's camera alone. Applied once, not again after every build.
    pub camera: Option<CameraRequest>,
    pub hide: Vec<String>,
    pub highlight: Vec<String>,
    pub color_by: ColorBy,
    pub section: Option<SectionPlane>,
    pub apart: Option<ApartRequest>,
}

#[derive(Clone, Debug, PartialEq)]
pub enum ApartRequest {
    Explode(Explode),
    /// Step `step`, from 0, of the mounting of the assembly `of`; without a name of the first.
    Step {
        of: Option<String>,
        step: u32,
    },
}

#[derive(Clone, Debug, PartialEq)]
pub enum CameraRequest {
    /// Framed on `fit`; empty: on everything visible.
    Named {
        view: NamedView,
        fit: Vec<String>,
    },
    Exact(Camera),
}

#[derive(Clone, Debug)]
pub struct LayoutResult {
    /// What the tabs got; `None` while there is no scene: it applies with the first one.
    pub layout: Option<Layout>,
    /// Names that match nothing in the scene.
    pub unknown: Vec<String>,
}

/// An exact answer and which build it is about. Whether that is still the source's, only
/// [`SessionHandle::status`] knows: it may change while the kernel works.
#[derive(Clone, Debug)]
pub struct Answered {
    pub generation: u64,
    pub answer: Answer,
    /// What the design has and the answer does not know of.
    pub missing: Vec<Missing>,
}

/// A picture of the scene on screen.
#[derive(Clone, Debug)]
pub struct Rendered {
    /// As in [`Answered`].
    pub generation: u64,
    pub png: Vec<u8>,
    pub legend: Legend,
}

#[derive(Clone, Debug)]
pub struct SessionStatus {
    pub build: BuildStatus,
    /// What the scene on screen was made from.
    pub shown_from: Option<Arc<Sources>>,
    /// What the last finished build was made from; another one when that build failed.
    pub finished_from: Option<Arc<Sources>>,
    /// The values the user tried that it was made with; likewise.
    pub finished_with: Vec<ParamChange>,
    #[cfg_attr(not(test), allow(dead_code))] // The tabs show it; here only the tests look.
    pub link: AgentLink,
    /// Open browser tabs.
    pub viewers: usize,
    /// Messages no agent has yet.
    pub queued: usize,
    pub params: Option<Params>,
}

/// The messages nobody has taken: no `inbox` call was waiting and nothing is pushed.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Unread {
    pub count: usize,
    /// The id of the newest one, 0 without any.
    pub newest: u64,
}

/// Why a session refused something. `Display` is the sentence for the user or the agent.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum SessionError {
    NoDesign,
    /// `reply` to an id that was never given out.
    NoSuchMessage(u64),
    /// `reply` to a message the agent never got.
    Unread(u64),
    /// A layout for a build that is not on screen any more.
    Rebuilt,
    Refused(String),
    Ended,
}

impl std::fmt::Display for SessionError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            SessionError::NoDesign => write!(f, "no design is open: call open first"),
            SessionError::NoSuchMessage(id) => write!(f, "there is no message {id}"),
            SessionError::Unread(id) => {
                write!(f, "message {id} has not been read yet: call inbox first")
            }
            SessionError::Rebuilt => {
                write!(f, "the design was rebuilt meanwhile. Call layout again")
            }
            SessionError::Refused(why) => write!(f, "{why}"),
            SessionError::Ended => write!(f, "the viewer session has ended"),
        }
    }
}

impl std::error::Error for SessionError {}

/// A message taken from the queue to be pushed. Call [`Push::delivered`] once it is written
/// out; dropped without that, the message goes back into the queue, so a broken transport
/// loses nothing. While this lives, `inbox` does not return the message.
pub struct Push {
    pub record: MessageRecord,
    claim: Claim,
}

impl Push {
    pub fn delivered(self) {
        self.claim.confirm();
    }
}

/// A call that waits for messages. Dropped early (the caller was cancelled), it tells the
/// actor, so nobody is shown as listening who is gone.
struct Waiting {
    claim: oneshot::Receiver<Claim>,
    cmds: mpsc::UnboundedSender<Cmd>,
}

impl Waiting {
    fn start(
        handle: &SessionHandle,
        cmd: impl FnOnce(oneshot::Sender<Claim>) -> Cmd,
    ) -> Result<Self, SessionError> {
        let (tx, claim) = oneshot::channel();
        let cmds = handle.cmds.clone();
        cmds.send(cmd(tx)).map_err(|_| SessionError::Ended)?;
        Ok(Waiting { claim, cmds })
    }
}

impl Drop for Waiting {
    fn drop(&mut self) {
        self.claim.close();
        let _ = self.cmds.send(Cmd::WaiterGone);
    }
}

/// A running session. Clones are the same session. Every call is a command to the actor;
/// dropping a call's future never loses a message or leaves a build unwatched.
#[derive(Clone)]
pub struct SessionHandle {
    address: SocketAddr,
    cmds: mpsc::UnboundedSender<Cmd>,
    unread: watch::Receiver<Unread>,
    compiler: Compiler,
}

impl SessionHandle {
    pub(super) fn new(
        address: SocketAddr,
        cmds: mpsc::UnboundedSender<Cmd>,
        unread: watch::Receiver<Unread>,
        compiler: Compiler,
    ) -> Self {
        SessionHandle {
            address,
            cmds,
            unread,
            compiler,
        }
    }

    /// The address really bound (the port is never 0).
    pub fn address(&self) -> SocketAddr {
        self.address
    }

    /// What to open in a browser on this machine.
    pub fn url(&self) -> String {
        let ip = match self.address.ip() {
            IpAddr::V4(ip) if ip.is_unspecified() => IpAddr::V4(Ipv4Addr::LOCALHOST),
            IpAddr::V6(ip) if ip.is_unspecified() => IpAddr::V6(Ipv6Addr::LOCALHOST),
            ip => ip,
        };
        format!("http://{}/", SocketAddr::new(ip, self.address.port()))
    }

    /// Choose the design. Builds nothing: call [`Self::show`] next. Opening ANOTHER design
    /// drops the scene and the layout of the one before; the messages stay. Of a part function the
    /// name and the pins are checked here, so a wrong one is an error at once. Returns what its
    /// panel could not take over from an earlier wrapper, if anything.
    pub async fn open(&self, open: Open) -> Result<Option<String>, SessionError> {
        let design = std::path::absolute(&open.design)
            .map_err(|e| SessionError::Refused(format!("`{}`: {e}", open.design.display())))?;
        if !design.exists() {
            return Err(SessionError::Refused(format!(
                "`{}` does not exist",
                design.display()
            )));
        }
        let panel = Box::new(match open.panel {
            None => PanelState::of_design(),
            Some(panel) => PanelState::open(&self.compiler, &design, panel)
                .await
                .map_err(SessionError::Refused)?,
        });
        let lost = panel.lost.clone();
        self.ask(|reply| Cmd::Open {
            design,
            panel,
            reply,
        })
        .await??;
        Ok(lost)
    }

    /// The wrapper file for a panel of `function` when nobody names one: an earlier one of this
    /// part of this design, else a new one next to it.
    pub async fn wrapper_path(
        &self,
        design: &Path,
        function: &str,
    ) -> Result<PathBuf, SessionError> {
        let (design, function) = (design.to_path_buf(), function.to_string());
        let find = move || configure::default_output(&design, &function);
        let found = self.compiler.run(find).await;
        found.map_err(SessionError::Refused)
    }

    /// Build the design as it is on disk now and wait for the end. Whatever was building is
    /// killed. A failed build is not an `Err`: its state says what happened.
    pub async fn show(&self) -> Result<Shown, SessionError> {
        self.ask(|reply| Cmd::Show { reply }).await?
    }

    /// The Reload button: like `show`, without waiting. Returns the new generation.
    pub async fn reload(&self) -> Result<u64, SessionError> {
        self.ask(|reply| Cmd::Reload { reply }).await?
    }

    /// Set up the users' view. Replaces the whole earlier layout.
    pub async fn set_layout(&self, request: LayoutRequest) -> Result<LayoutResult, SessionError> {
        let of = None;
        self.ask(move |reply| Cmd::SetLayout { of, request, reply })
            .await?
    }

    /// [`Self::set_layout`] with something that was found out about build `generation`: nothing
    /// changes when that one is not on screen any more.
    pub async fn set_layout_of(
        &self,
        generation: u64,
        request: LayoutRequest,
    ) -> Result<LayoutResult, SessionError> {
        let of = Some(generation);
        self.ask(move |reply| Cmd::SetLayout { of, request, reply })
            .await?
    }

    /// The messages no agent has seen. With none there, waits up to `wait` for one; an empty
    /// list is the normal end of a wait. They are only claimed: call [`Claim::confirm`] when
    /// they go out, so that a call given up in between loses none.
    pub async fn inbox(&self, wait: Duration) -> Result<Claim, SessionError> {
        let mut waiting = Waiting::start(self, |reply| Cmd::Inbox {
            wait: !wait.is_zero(),
            reply,
        })?;
        if wait.is_zero() {
            return (&mut waiting.claim).await.map_err(|_| SessionError::Ended);
        }
        match tokio::time::timeout(wait, &mut waiting.claim).await {
            Ok(claim) => claim.map_err(|_| SessionError::Ended),
            Err(_) => {
                waiting.claim.close();
                // Handed over in the moment the time ran out: still ours.
                let late = waiting.claim.try_recv();
                Ok(late.unwrap_or_else(|_| Claim::new(Vec::new(), self.cmds.clone())))
            }
        }
    }

    /// These messages were delivered with an answer that nobody reads: the caller cancelled
    /// before it had arrived. They are queued again, in their old place.
    pub fn requeue(&self, ids: Vec<u64>) {
        let _ = self.cmds.send(Cmd::Requeue { ids });
    }

    /// For the side that pushes: wait for the next message, take it out of the queue. Gives
    /// nothing while pushing is off ([`Self::set_agent_push`]); `None` when the session ended.
    pub async fn next_push(&self) -> Option<Push> {
        let mut waiting = Waiting::start(self, |reply| Cmd::NextPush { reply }).ok()?;
        let claim = (&mut waiting.claim).await.ok()?;
        let record = claim.records.first()?.clone();
        Some(Push { record, claim })
    }

    /// Watch for messages that lie around, to tell the agent some other way. Takes none of
    /// them. The channel closes with the session.
    pub fn unread(&self) -> watch::Receiver<Unread> {
        self.unread.clone()
    }

    /// Whether messages are pushed to the agent. Only then does [`Self::next_push`] give any,
    /// and only then do the tabs say so. Off at the start.
    pub async fn set_agent_push(&self, on: bool) -> Result<(), SessionError> {
        self.ask(move |reply| Cmd::SetAgentPush { on, reply }).await
    }

    /// Answer message `id`; several answers are kept in order.
    pub async fn reply(&self, id: u64, text: String) -> Result<MessageRecord, SessionError> {
        self.ask(move |reply| Cmd::Reply { id, text, reply })
            .await?
    }

    /// Ask the kernel about the scene on screen. `generation`: the build the ids in `query`
    /// come from; an older one is refused as [`QueryError::StaleRef`]. `None` for questions
    /// without ids (a point, a section).
    /// The question is asked at the call, not at the first poll, so questions stay in order.
    pub fn query(
        &self,
        generation: Option<u64>,
        query: Query,
    ) -> impl Future<Output = Result<Answered, QueryError>> + Send + 'static {
        let answer = self.ask(move |reply| Cmd::Query {
            generation,
            query,
            reply,
        });
        async {
            answer
                .await
                .unwrap_or_else(|e| Err(QueryError::Kernel { why: e.to_string() }))
        }
    }

    /// Draw the scene on screen. Node numbers in `spec` are the current scene's; the result
    /// names the generation it was drawn from. Dropping the future stops the drawing.
    pub async fn render(&self, spec: RenderSpec) -> Result<Rendered, QueryError> {
        self.ask(|reply| Cmd::Render { spec, reply })
            .await
            .unwrap_or_else(|e| Err(QueryError::Kernel { why: e.to_string() }))
    }

    /// The scene on screen: the last good build of the open design.
    pub async fn scene(&self) -> Option<Arc<Scene>> {
        self.ask(|reply| Cmd::Scene { reply }).await.ok().flatten()
    }

    /// The scene of build `generation`. The one on screen, the one before it and those that a tab
    /// or a message without an answer refers to are there; `None` for any other.
    pub async fn scene_of(&self, generation: u64) -> Option<Arc<Scene>> {
        let kept = self.ask(move |reply| Cmd::SceneOf { generation, reply });
        match kept.await.ok().flatten()? {
            Kept::Scene(scene) => Some(scene),
            Kept::Files(dir) => {
                // A big machine has 100 MB of them.
                let read = move || build::read_scene(&dir.out(), generation);
                let read = tokio::task::spawn_blocking(read).await;
                read.map_err(|e| e.to_string())
                    .flatten()
                    .inspect_err(|why| tracing::warn!(generation, why, "an old scene is lost"))
                    .ok()
                    .map(Arc::new)
            }
        }
    }

    pub async fn status(&self) -> Result<SessionStatus, SessionError> {
        self.ask(|reply| Cmd::Status { reply }).await
    }

    /// Every message of the session, oldest first. Delivers nothing.
    pub async fn messages(&self) -> Result<Vec<MessageRecord>, SessionError> {
        self.ask(|reply| Cmd::Messages { reply }).await
    }

    /// Parameter panel: these pins replace all earlier ones; rebuilds. A pin with a bad value
    /// refuses the whole set, shows the reason in its row and builds nothing. `live`: the user is
    /// still dragging, so the build that runs goes on, and of the pins that wait for its end only
    /// the newest are built. Returns the generation that has them.
    #[cfg_attr(not(test), allow(dead_code))] // The tabs have their own ([`Tab::set_params`]).
    pub async fn set_params(
        &self,
        pins: BTreeMap<String, String>,
        live: bool,
    ) -> Result<u64, SessionError> {
        let by = None;
        self.ask(move |reply| Cmd::SetParams {
            by,
            pins,
            live,
            edited: None,
            reply,
        })
        .await?
    }

    /// The values the user tried that these builds were made with, instead of the source's. A
    /// build without any is left out, and so is one whose files are gone.
    pub async fn tried(&self, builds: Vec<u64>) -> BTreeMap<u64, Vec<ParamChange>> {
        let tried = self.ask(|reply| Cmd::Tried { builds, reply }).await;
        tried.unwrap_or_default()
    }

    /// Write the wrapper file for the current pins, exactly as `datum configure --headless`
    /// with the same `--set`s. Returns its path.
    /// Asked at the call: it saves the pins of that moment.
    pub fn save_params(
        &self,
    ) -> impl Future<Output = Result<PathBuf, SessionError>> + Send + 'static {
        let saved = self.ask(|reply| Cmd::SaveParams { reply });
        async { saved.await? }
    }

    /// End the session: tell the tabs, kill the children, remove the temporary files. Returns
    /// when all that is done.
    pub async fn shutdown(&self) {
        let _ = self.ask(|reply| Cmd::Shutdown { reply }).await;
    }

    /// A browser tab connected, which holds these chunks of scenes.
    pub(super) async fn attach(&self, holds: Vec<ChunkId>) -> Result<Tab, SessionError> {
        self.ask(|reply| Cmd::Attach { holds, reply }).await
    }

    /// The user pressed Send. A message sent before is returned as it is now.
    pub(super) async fn send_message(
        &self,
        message: ViewerMessage,
    ) -> Result<MessageRecord, SessionError> {
        self.ask(|reply| Cmd::Send { message, reply }).await?
    }

    /// Send a command now; the future is its answer.
    fn ask<T: Send + 'static>(
        &self,
        cmd: impl FnOnce(oneshot::Sender<T>) -> Cmd + Send + 'static,
    ) -> impl Future<Output = Result<T, SessionError>> + Send + 'static {
        let (tx, rx) = oneshot::channel();
        let sent = self.cmds.send(cmd(tx));
        async move {
            sent.map_err(|_| SessionError::Ended)?;
            rx.await.map_err(|_| SessionError::Ended)
        }
    }
}
