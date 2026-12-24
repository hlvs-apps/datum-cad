//! What each tool does. Every answer is a short text the agent can act on without a picture,
//! and the same facts as data.

use std::collections::btree_map::{BTreeMap, Entry};
use std::collections::BTreeSet;
use std::net::SocketAddr;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex as StdMutex, OnceLock, PoisonError};
use std::time::Duration;

use datum_view_proto::{
    Answer, BuildState, BuildStatus, CameraSpec, ColorBy, Curve, Diagnostic, Mesh, MessageRecord,
    MessageState, NodeRole, ParamChange, Query, QueryError, Scene, SectionCurve, SectionPlane,
    Target,
};
use rmcp::model::{ClientCapabilities, RequestId};
use rmcp::service::{Peer, RoleServer};
use serde_json::{json, Value};
use tokio::sync::{watch, Mutex};

use super::apart;
use super::args::*;
use super::names::{self, face_id, node_id, stale_id, Resolved};
use super::push::{self, Push};
use super::text::{self, indented, num, vec3};
use super::user_view;
use crate::display::protocol::{Legend, Missing, RenderSpec};
use crate::serve::{
    self, Answered, ApartRequest, CameraRequest, Claim, Id, IdKind, LayoutRequest, Open, Panel,
    SessionConfig, SessionError, SessionHandle, Sources, StartError,
};

/// `inbox` without `wait_seconds`. Below the 60 s after which some clients give up on a call.
const INBOX_WAIT: f64 = 50.0;
/// Below the 30 min of silence after which Claude Code gives up on a call.
const INBOX_MAX_WAIT: f64 = 1500.0;

/// What a tool hands back.
pub struct Reply {
    pub text: String,
    pub data: Value,
    /// What was asked for did not happen; `text` says why and what to do.
    pub failed: bool,
    pub pictures: Vec<Picture>,
    /// The messages it carries: delivered only when it goes out ([`Tools::hand_over`]).
    messages: Option<Claim>,
}

impl Reply {
    pub fn ok(text: String, data: Value) -> Self {
        Reply {
            text,
            data,
            failed: false,
            pictures: Vec::new(),
            messages: None,
        }
    }
}

/// One of the pictures of an answer.
pub struct Picture {
    /// What stands right before it; nothing when the answer's text says it all.
    pub text: String,
    /// `None`: there is none, and the text says why.
    pub png: Option<Vec<u8>>,
}

/// A refused call: the sentence for the agent.
type Refused = String;

/// How the server was started.
pub struct Setup {
    pub bind: SocketAddr,
    pub build_timeout: Duration,
    /// Builds and measures instead of this binary.
    pub datum_exe: Option<PathBuf>,
}

pub struct Tools {
    setup: Setup,
    /// The client's name from the handshake.
    client: OnceLock<String>,
    session: Mutex<Option<Session>>,
    push: Arc<Push>,
    /// Counts the calls of `inbox`: a newer one ends an older one that still waits.
    inbox_calls: watch::Sender<u64>,
    calls: StdMutex<Calls>,
    /// One `user_view` at a time: its scenes and pictures take hundreds of megabytes.
    drawing: Arc<Mutex<()>>,
}

/// What became of the calls that can carry messages. Grows with the messages and with what the
/// user cancels, so by hand.
#[derive(Default)]
struct Calls {
    /// The messages an answered call took with it.
    answered: Vec<(RequestId, Vec<u64>)>,
    /// Cancelled before they were answered.
    cancelled: Vec<RequestId>,
}

#[derive(Clone)]
struct Session {
    handle: SessionHandle,
    design: PathBuf,
}

impl Tools {
    pub fn new(setup: Setup) -> Self {
        Tools {
            setup,
            client: OnceLock::new(),
            session: Mutex::new(None),
            push: Arc::new(Push::new()),
            inbox_calls: watch::Sender::new(0),
            calls: StdMutex::default(),
            drawing: Arc::default(),
        }
    }

    /// A client has connected.
    pub fn connected(&self, name: &str, capabilities: &ClientCapabilities) {
        let _ = self.client.set(name.to_string());
        self.push.declared(capabilities);
    }

    pub async fn shutdown(&self) {
        if let Some(session) = self.session.lock().await.take() {
            session.handle.shutdown().await;
        }
    }

    /// The answer of `call` goes out now, and its messages count as delivered from here on.
    /// `None` when the client has cancelled the call: it would ignore the answer, so they stay
    /// in the queue.
    ///
    /// A cancellation and an answer can cross at any point, on the wire too. Whichever comes
    /// second finds the other one here, so no message is lost between them.
    pub fn hand_over(
        &self,
        call: &RequestId,
        reply: Result<Reply, Refused>,
    ) -> Option<Result<Reply, Refused>> {
        let mut calls = self.calls.lock().unwrap_or_else(PoisonError::into_inner);
        if let Some(i) = calls.cancelled.iter().position(|id| id == call) {
            calls.cancelled.swap_remove(i);
            return None;
        }
        Some(reply.map(|mut reply| {
            if let Some(claim) = reply.messages.take() {
                let ids: Vec<u64> = claim.confirm().iter().map(|r| r.id).collect();
                if !ids.is_empty() {
                    calls.answered.push((call.clone(), ids));
                }
            }
            reply
        }))
    }

    /// The client has cancelled `call`. If its answer is out already, the messages in it are
    /// queued again.
    pub async fn call_cancelled(&self, call: &RequestId) {
        let ids = {
            let mut calls = self.calls.lock().unwrap_or_else(PoisonError::into_inner);
            match calls.answered.iter().position(|(id, _)| id == call) {
                Some(i) => calls.answered.swap_remove(i).1,
                None => {
                    calls.cancelled.push(call.clone());
                    return;
                }
            }
        };
        if let Ok(session) = self.session().await {
            session.handle.requeue(ids);
        }
    }

    async fn session(&self) -> Result<Session, Refused> {
        self.session.lock().await.clone().ok_or_else(|| {
            "no design is open yet. Call open(design = \"/path/to/design.datum\") first".to_string()
        })
    }

    // -----------------------------------------------------------------------
    // open, show
    // -----------------------------------------------------------------------

    pub async fn open(&self, peer: &Peer<RoleServer>, args: OpenArgs) -> Result<Reply, Refused> {
        let design = find_design(&args.design)?;
        // A layout that makes no sense is refused before anything is built.
        if let Some(layout) = &args.layout {
            check_layout(layout)?;
        }
        let handle = self.start(peer, &design).await?;
        let not_opened = |e: SessionError| refused(&e, "The design was not opened");
        let panel = match &args.function {
            None => None,
            Some(function) => Some(Panel {
                output: handle
                    .wrapper_path(&design, function)
                    .await
                    .map_err(not_opened)?,
                function: Some(function.clone()),
                pins: Default::default(),
            }),
        };
        let wrapper = panel.as_ref().map(|p| p.output.clone());
        let lost = handle
            .open(Open {
                design: design.clone(),
                panel,
            })
            .await
            .map_err(not_opened)?;
        if let Some(session) = self.session.lock().await.as_mut() {
            session.design = design.clone();
        }
        let mut reply = self.build(&handle, &design).await?;
        let mut notes = Vec::new();
        if let Some(layout) = &args.layout {
            // The design is open and the user needs the link, whatever became of the layout.
            let now = on_screen(&handle).await;
            match apply_layout(&handle, layout, now.as_ref(), false).await {
                Ok(set) => {
                    let said = set.text;
                    notes.push(match set.all_found {
                        true => said,
                        false => format!("About the layout: {said}"),
                    });
                    reply.data["layout"] = set.data;
                }
                Err(NotSet::Refused(why) | NotSet::OfThisBuild(why)) => {
                    notes.push(format!("The layout was not applied: {why}."));
                    reply.data["layout"] = json!({"applied": false, "why": why});
                }
            }
        }
        if let Some(lost) = lost {
            notes.push(format!("About the earlier values: {lost}."));
            reply.data["wrapper_lost"] = json!(lost);
        }
        if let Some(path) = wrapper {
            notes.push(format!(
                "The user can try the part's parameters in the panel. Those they want arrive as a \
                 message; Save writes {}. The values are in that file afterwards, use them in the \
                 source.",
                path.display()
            ));
            reply.data["wrapper"] = json!(path);
        }
        let url = handle.url();
        let status = handle.status().await.map_err(|e| ended(&e))?;
        let parameters = status.params.as_ref().map_or(0, |p| p.rows.len());
        if parameters > 0 && args.function.is_none() {
            notes.push(format!(
                "The user can try other values for {} in the panel. Those they want in the source \
                 arrive as a message.",
                count(parameters, "parameter", "parameters")
            ));
        }
        reply.data["parameters"] = json!(parameters);
        let mut link = format!("Give the user this link: {url}");
        if self.setup.bind.ip().is_unspecified() {
            link.push_str(&format!(
                " (from another machine: this machine's address, port {})",
                handle.address().port()
            ));
        }
        notes.push(link);
        let (how, mode) = self.arrival();
        notes.push(how);
        reply.text = format!("{}\n\n{}", reply.text, notes.join("\n"));
        reply.data["url"] = json!(url);
        reply.data["messages_arrive"] = json!(mode);
        reply.data["viewers"] = json!(status.viewers);
        Ok(reply)
    }

    /// The running session, or a new one. The port is opened only now: most agent sessions
    /// never look at a design.
    async fn start(
        &self,
        peer: &Peer<RoleServer>,
        design: &Path,
    ) -> Result<SessionHandle, Refused> {
        let mut slot = self.session.lock().await;
        if let Some(session) = slot.as_ref() {
            return Ok(session.handle.clone());
        }
        let mut cfg = SessionConfig::new().map_err(|e| {
            format!(
                "cannot find the datum binary that builds for the viewer: {e}. Restart this server"
            )
        })?;
        cfg.bind = self.setup.bind;
        cfg.build_timeout = self.setup.build_timeout;
        if let Some(exe) = &self.setup.datum_exe {
            cfg.datum_exe = exe.clone();
        }
        let handle = serve::start(cfg).await.map_err(|e| {
            let what_to_do = match &e {
                StartError::Listen { why, .. } => {
                    let taken = why.kind() == std::io::ErrorKind::AddrInUse;
                    let probably = if taken {
                        "Probably another datum viewer uses that port. "
                    } else {
                        ""
                    };
                    format!(
                        "{probably}Ask the user to start this server with another --bind address, \
                         or without --bind, which takes a free port"
                    )
                }
                StartError::Files(_) => "Make room there, or ask the user to start this server \
                                         with TMPDIR set to a folder it can write to"
                    .to_string(),
                StartError::Other(_) => "Call open again; if that fails too, tell the user to \
                                         restart this server"
                    .to_string(),
            };
            format!("the viewer did not start: {e}. {what_to_do}")
        })?;
        tokio::spawn(push::run(handle.clone(), peer.clone(), self.push.clone()));
        *slot = Some(Session {
            handle: handle.clone(),
            design: design.to_path_buf(),
        });
        Ok(handle)
    }

    /// How the user's messages reach this agent.
    fn arrival(&self) -> (String, &'static str) {
        if self.push.proven() {
            (
                "Messages of the user arrive by themselves as <channel> events with a \
                 message_id. Do not wait in inbox; when you have nothing left to do, end your turn."
                    .to_string(),
                "push",
            )
        } else {
            // Claude Code moves a call that runs longer than two minutes to the background and
            // wakes the agent with its result.
            let wait = if self.client.get().is_some_and(|c| c == "claude-code") {
                "call inbox(wait_seconds = 1500) when you would otherwise end your turn. It may \
                 move to the background; its result then comes to you as soon as the user writes, \
                 so one call at a time is enough."
            } else {
                "call it whenever you would otherwise end your turn, and again when it comes back \
                 empty."
            };
            (
                format!(
                    "Messages of the user wait in inbox: {wait} Should a <channel> event of this \
                     server say that a message is waiting, do what it says: messages then arrive \
                     by themselves."
                ),
                "inbox",
            )
        }
    }

    pub async fn show(&self) -> Result<Reply, Refused> {
        let Session { handle, design } = self.session().await?;
        let mut reply = self.build(&handle, &design).await?;
        let status = handle.status().await.map_err(|e| ended(&e))?;
        let mut notes = Vec::new();
        if status.viewers == 0 {
            notes.push(format!(
                "Nobody has the viewer open. The link is {}",
                handle.url()
            ));
        }
        if status.queued > 0 && !self.push.proven() {
            notes.push(format!(
                "{} from the user waiting: call inbox.",
                count(status.queued, "message is", "messages are")
            ));
        }
        if !notes.is_empty() {
            reply.text = format!("{}\n\n{}", reply.text, notes.join("\n"));
        }
        reply.data["url"] = json!(handle.url());
        reply.data["viewers"] = json!(status.viewers);
        reply.data["messages_waiting"] = json!(status.queued);
        Ok(reply)
    }

    /// Build and wait, and say how it went.
    async fn build(&self, handle: &SessionHandle, design: &Path) -> Result<Reply, Refused> {
        let shown = handle
            .show()
            .await
            .map_err(|e| refused(&e, "Nothing was built"))?;
        let scene = handle.scene().await;
        let (status, made_with) = (&shown.status, &shown.made_with);
        let same = same_source(shown.shown_from, design).await;
        let blame = blame(status, made_with, same);
        let mut reply = build_reply(status, blame, scene.as_deref(), design);
        let build = status.generation;
        let mut first: Vec<String> = text::not_taken(&shown.not_taken).into_iter().collect();
        if !reply.failed {
            first.extend(text::tried(build, made_with));
        } else {
            let still = status.shown.unwrap_or_default();
            first.extend(blamed(blame, status, made_with));
            // Said already where the values are to blame.
            if blame != Blame::Values {
                let tried = text::tried(still, &status.tried);
                reply.text.extend(tried.map(|tried| format!("\n{tried}")));
            }
        }
        first.push(reply.text);
        reply.text = first.join("\n");
        reply.data["tried"] = text::values_json(&shown.made_with);
        reply.data["not_in_the_source"] = text::not_taken_json(&shown.not_taken);
        if !shown.unknown.is_empty() {
            if let Some(scene) = &scene {
                reply
                    .text
                    .push_str("\nThe layout names things this build does not have:\n");
                reply
                    .text
                    .push_str(&indented(&unknown_text(scene, &shown.unknown), "  "));
            }
            reply.data["unknown_in_layout"] = json!(shown.unknown);
        }
        Ok(reply)
    }

    /// What an answer about build `generation` begins with when that is older than the source, or
    /// when the last build failed. Asked after the answer, since all of this can change meanwhile.
    async fn staleness(&self, session: &Session, generation: u64) -> Option<Staleness> {
        let status = session.handle.status().await.ok()?;
        let stale = |said: String| {
            Some(Staleness {
                stale: true,
                said: format!("STALE: {said}"),
                failing: Vec::new(),
            })
        };
        let build = &status.build;
        if build.shown != Some(generation) {
            return stale(format!(
                "this is about build {generation}, which was replaced meanwhile. Ask again."
            ));
        }
        let edited = changed(status.shown_from, &session.design).await;
        if !build.stale() {
            let edited = edited?;
            return stale(format!(
                "{edited} was changed after build {generation}, so this is about the older \
                 source. Call show first if your change matters here."
            ));
        }
        let since = changed(status.finished_from, &session.design).await;
        let failing = status.finished_with;
        // What failed was the source as it is now, too.
        let blame = blame(build, &failing, edited.is_none() && since.is_none());
        let next = match (&since, blame) {
            (_, Blame::Values) => {
                let build = build.finished.unwrap_or_default();
                let said = text::values_fail(build, &failing, generation, &status.build.tried);
                return Some(Staleness {
                    stale: false,
                    said,
                    failing,
                });
            }
            _ if matches!(build.state, BuildState::Running { .. }) => {
                "Another build is running: call show to wait for the newest source.".to_string()
            }
            (Some(since), _) => format!("{since} was changed since the failed build: call show."),
            (None, Blame::Source) => "Fix the errors and call show.".to_string(),
            (None, _) => "If it is the source, fix it and call show.".to_string(),
        };
        let of = match (&edited, build.tried.is_empty()) {
            (Some(edited), _) => format!("older than the source: {edited} was changed after it"),
            (None, true) => "of the same source".to_string(),
            (None, false) => "of the same source, with values the user tries".to_string(),
        };
        let mut said = format!(
            "STALE: the last build failed, so this is about build {generation}, which is {of}."
        );
        if blame == Blame::Either {
            let tried = text::values_may_fail(build.finished.unwrap_or_default(), &failing);
            said.extend(tried.map(|tried| format!(" {tried}")));
        }
        Some(Staleness {
            stale: true,
            said: format!("{said} {next}"),
            failing,
        })
    }

    // -----------------------------------------------------------------------
    // layout
    // -----------------------------------------------------------------------

    pub async fn layout(&self, args: LayoutArgs) -> Result<Reply, Refused> {
        check_layout(&args)?;
        let session = self.session().await?;
        let now = on_screen(&session.handle).await;
        let set = apply_layout(&session.handle, &args, now.as_ref(), true).await;
        // How the parts come apart follows from the values, and so does whether they do.
        let (build, text, data, failed) = match set {
            Ok(set) => {
                let Some(build) = set.build.filter(|_| set.apart) else {
                    let failed = !set.all_found;
                    let reply = Reply::ok(set.text, set.data);
                    return Ok(Reply { failed, ..reply });
                };
                let tried = tried_with(&session.handle, build).await;
                ((build, tried), set.text, set.data, !set.all_found)
            }
            Err(NotSet::Refused(why)) => return Err(why),
            Err(NotSet::OfThisBuild(why)) => {
                let Some(Current { scene, tried }) = now else {
                    return Err(why);
                };
                let data = json!({"applied": false, "why": why});
                ((scene.generation, tried), why, data, true)
            }
        };
        let reply = self.answer(&session, build, text, data).await;
        Ok(Reply { failed, ..reply })
    }

    // -----------------------------------------------------------------------
    // inbox, reply
    // -----------------------------------------------------------------------

    pub async fn inbox(&self, args: InboxArgs) -> Result<Reply, Refused> {
        let wait = args.wait_seconds.unwrap_or(INBOX_WAIT);
        if !wait.is_finite() || wait < 0.0 {
            return Err("wait_seconds must be 0 or more".to_string());
        }
        let wait = wait.min(INBOX_MAX_WAIT);
        let session = self.session().await?;
        let handle = &session.handle;

        // A caller that gave up without telling would swallow the next message, so only the
        // newest call waits.
        let mut mine = 0;
        self.inbox_calls.send_modify(|n| {
            *n += 1;
            mine = *n;
        });
        let mut calls = self.inbox_calls.subscribe();

        let mut notes = Vec::new();
        let proves = match args.push_code.as_deref() {
            None => false,
            Some(_) if self.push.proven() => true,
            Some(code) => {
                let right = self.push.matches(code);
                if !right {
                    notes.push(
                        "That push_code is not the one this server sent, so messages still wait \
                         in inbox."
                            .to_string(),
                    );
                }
                right
            }
        };
        // What waits is handed over here, before the pusher may take it.
        let wait = if proves || self.push.proven() {
            Duration::ZERO
        } else {
            Duration::from_secs_f64(wait)
        };
        let claim = tokio::select! {
            got = handle.inbox(wait) => got.map_err(|e| ended(&e))?,
            _ = calls.wait_for(|n| *n != mine) => {
                return Ok(Reply::ok(
                    "Another inbox call took over; this one got no message.".to_string(),
                    json!({"messages": []}),
                ));
            }
        };
        if proves {
            self.push.prove();
        }
        let status = handle.status().await.map_err(|e| ended(&e))?;
        let scene = handle.scene().await;
        let now = scene.as_ref().map(|s| s.generation);

        let records = &claim.records;
        let tried = tried_in(handle, records).await;
        let mut said = Vec::new();
        if records.is_empty() {
            said.push(if wait.is_zero() {
                "No new message.".to_string()
            } else {
                format!("No message in {} s.", num(wait.as_secs_f64()))
            });
            if status.viewers == 0 {
                said.push(format!(
                    "Nobody has the viewer open. The link is {}",
                    handle.url()
                ));
            }
            if !self.push.proven() {
                said.push(
                    "Call inbox again to go on waiting, or carry on with your work: messages \
                     stay here until you read them."
                        .to_string(),
                );
            }
        } else {
            if records.len() > 1 {
                said.push(format!(
                    "{} messages from the user, oldest first.",
                    records.len()
                ));
            }
            for record in records {
                said.push(message_text(record, now, &tried));
            }
            if let Some(built) = now {
                said.extend(self.staleness(&session, built).await.map(|s| s.said));
            }
        }
        if self.push.proven() {
            notes.push(self.arrival().0);
        }
        said.append(&mut notes);
        let data = json!({
            "messages": records.iter().map(|r| message_json(r, now, &tried)).collect::<Vec<_>>(),
            "messages_arrive": self.arrival().1,
            "viewers": status.viewers,
        });
        // Not delivered before the answer goes out: the call can still be cancelled.
        Ok(Reply {
            messages: Some(claim),
            ..Reply::ok(said.join("\n\n"), data)
        })
    }

    pub async fn reply(&self, args: ReplyArgs) -> Result<Reply, Refused> {
        let Session { handle, .. } = self.session().await?;
        let text = args.text.trim();
        if text.is_empty() {
            return Err("the text is empty: say what you changed, or what you want to know".into());
        }
        match handle.reply(args.message_id, text.to_string()).await {
            Ok(record) => {
                let status = handle.status().await.map_err(|e| ended(&e))?;
                let seen = if status.viewers == 0 {
                    "The viewer is not open right now; the user sees it when it is."
                } else {
                    "The user sees it under the message."
                };
                Ok(Reply::ok(
                    format!("Sent as an answer to message {}. {seen}", record.id),
                    json!({"message_id": record.id, "answers": record.replies.len()}),
                ))
            }
            Err(SessionError::NoSuchMessage(id)) => {
                let all = handle.messages().await.map_err(|e| ended(&e))?;
                Err(no_such_message(id, &all))
            }
            Err(e) => Err(refused(&e, "The answer was not sent")),
        }
    }

    pub async fn user_view(&self, args: UserViewArgs) -> Result<Reply, Refused> {
        let Session { handle, .. } = self.session().await?;
        let all = handle.messages().await.map_err(|e| ended(&e))?;
        let Some(record) = all.iter().find(|r| r.id == args.message_id) else {
            return Err(no_such_message(args.message_id, &all));
        };
        let which = user_view::which(record, args.first)?;
        let drawn = user_view::builds(&record.message, which.clone());
        // A call that was given up goes on drawing, so the turn is over when that is.
        let my_turn = self.drawing.clone().lock_owned().await;
        let mut scenes = BTreeMap::new();
        for build in record.message.builds() {
            if let Entry::Vacant(free) = scenes.entry(build) {
                if let Some(mut scene) = handle.scene_of(build).await {
                    // Most of a scene are its triangles. To find a pick again takes none.
                    let own = Arc::get_mut(&mut scene).filter(|_| !drawn.contains(&build));
                    if let Some(scene) = own {
                        scene.mesh = Mesh::default();
                    }
                    free.insert(scene);
                }
            }
        }
        let now = handle.scene().await.map(|s| s.generation);
        let tried = handle.tried(drawn).await;
        let record = record.clone();
        let draw = move || {
            let _until_drawn = my_turn;
            user_view::reply(&record, &scenes, args.others, which, now, &tried)
        };
        tokio::task::spawn_blocking(draw)
            .await
            .map_err(|e| format!("the pictures could not be drawn: {e}"))?
    }

    // -----------------------------------------------------------------------
    // lookup, measure, section
    // -----------------------------------------------------------------------

    pub async fn lookup(&self, args: LookupArgs) -> Result<Reply, Refused> {
        let point = args.point.point()?;
        let session = self.session().await?;
        let Current { scene, tried } = current_scene(&session).await?;
        let answered = ask(&session, "lookup", &scene, Query::Lookup { point }).await?;
        let Answer::Lookup(found) = &answered.answer else {
            return Err(wrong_answer());
        };
        let generation = answered.generation;
        let (mut lines, without) = without(&scene, &answered.missing);
        lines.push(if found.distance < 1e-6 {
            format!("{} lies on:", vec3(point))
        } else {
            format!(
                "{} is {} mm away from the nearest face, which belongs to:",
                vec3(point),
                num(found.distance)
            )
        });
        lines.push(indented(&text::found(&found.pick), "  "));
        let mut data = text::pick_json(&found.pick, Some(generation));
        data["distance_mm"] = json!(found.distance);
        data["without"] = without;
        data["face_id"] = json!(face_id(found.face, generation));
        let (said, around) = text::face_and_edges(&scene, found.face);
        lines.push(format!("For measure, {said}"));
        data["edges"] = around["edges"].clone();
        data["edge_count"] = around["edge_count"].clone();
        if let Some(face) = scene.faces.get(found.face as usize) {
            let id = node_id(face.node, generation);
            lines.push(format!("the whole step: {id}"));
            data["step_id"] = json!(id);
        }
        let about = (generation, tried);
        Ok(self.answer(&session, about, lines.join("\n"), data).await)
    }

    pub async fn measure(&self, args: MeasureArgs) -> Result<Reply, Refused> {
        let session = self.session().await?;
        let Current { scene, tried } = current_scene(&session).await?;
        let a = resolve_in(&scene, &args.a)?;
        let b = match &args.b {
            Some(b) => Some(resolve_in(&scene, b)?),
            None => None,
        };
        let query = Query::Measure {
            a: a.target,
            b: b.map(|b| b.target),
        };
        let answered = ask(&session, "measure", &scene, query).await?;
        let Answer::Measure(m) = &answered.answer else {
            return Err(wrong_answer());
        };
        let mut head = format!("a: {}", target_text(&scene, &a.target));
        if let Some(b) = &b {
            head.push_str(&format!("\nb: {}", target_text(&scene, &b.target)));
        }
        let (mut m, mut unknown) = (m.clone(), String::new());
        if let (true, Target::Node { node }) = (m.volume_open, a.target) {
            // What solids share. A client that gives up waiting ends this call and not the measuring,
            // whose result the next call gets at once.
            let query = Query::Volume { node };
            let asked = session.handle.query(Some(scene.generation), query);
            let known = tokio::spawn(asked).await;
            match known.map(|known| known.map(|a| a.answer)) {
                Ok(Ok(Answer::Measure(whole))) => m = whole,
                Ok(Ok(_)) => return Err(wrong_answer()),
                Ok(Err(QueryError::StaleRef { .. })) => return Err(rebuilt("measure")),
                Ok(Err(e)) => unknown = format!("\nThe volume could not be measured: {e}"),
                Err(e) => unknown = format!("\nThe volume could not be measured: internal: {e}"),
            }
        }
        let m = &m;
        let text = format!("{head}\n{}{unknown}", text::measurement(m));
        // Absent means "has no meaning here", so it is left out instead of sent as null.
        let mut data = serde_json::to_value(m).unwrap_or(Value::Null);
        if let Some(fields) = data.as_object_mut() {
            fields.retain(|_, v| !v.is_null());
        }
        let data = json!({"measured": data});
        let about = (answered.generation, tried);
        Ok(self.answer(&session, about, text, data).await)
    }

    pub async fn section(&self, args: SectionArgs) -> Result<Reply, Refused> {
        // The outline is the same from both sides.
        let plane = args.plane.plane([1.0; 3])?;
        let session = self.session().await?;
        let Current { scene, tried } = current_scene(&session).await?;
        let answered = ask(&session, "section", &scene, Query::Section { plane }).await?;
        let Answer::Section(outline) = &answered.answer else {
            return Err(wrong_answer());
        };
        let (mut lines, without) = without(&scene, &answered.missing);
        let (text, mut data) = section_text(&scene, &plane, &outline.curves);
        lines.push(text);
        data["without"] = without;
        let about = (answered.generation, tried);
        Ok(self.answer(&session, about, lines.join("\n"), data).await)
    }

    pub async fn render(&self, args: RenderArgs) -> Result<Reply, Refused> {
        let section = args.cut()?;
        let session = self.session().await?;
        let Current { scene, tried } = current_scene(&session).await?;
        let mut hidden = Vec::new();
        if !args.parts.is_empty() {
            let (others, unknown) = names::others(&scene, &args.parts);
            if !unknown.is_empty() {
                return Err(format!(
                    "nothing was drawn, because of names that do not exist:\n{}",
                    unknown_text(&scene, &unknown)
                ));
            }
            hidden = others;
        }
        // Four views share the larger one; a vision model takes both sizes whole.
        let (width, height, cameras) = match args.view {
            None => (1600, 1200, Vec::new()),
            Some(view) => {
                let name = view.into();
                let fit = Vec::new();
                (1200, 900, vec![CameraSpec::Named { name, fit }])
            }
        };
        let spec = RenderSpec {
            width,
            height,
            cameras,
            color_by: match args.color_by {
                RenderColor::Part => ColorBy::Part,
                RenderColor::Feature => ColorBy::Feature,
            },
            section,
            hidden,
        };
        let drawn = match session.handle.render(spec).await {
            Ok(drawn) => drawn,
            Err(e) => return Err(unanswered(&session, e).await),
        };
        if drawn.generation != scene.generation {
            return Err(rebuilt("render"));
        }
        let (mut text, data) = legend_text(&drawn.legend, drawn.generation);
        if let Some(p) = &section {
            text = format!("Cut open at {}. {text}", text::cut(p));
        }
        let about = (drawn.generation, tried);
        let mut reply = self.answer(&session, about, text, data).await;
        reply.pictures.push(Picture {
            text: String::new(),
            png: Some(drawn.png),
        });
        Ok(reply)
    }

    /// An exact answer with the build it is about, and the values the user tries in that.
    async fn answer(
        &self,
        session: &Session,
        (generation, tried): (u64, Vec<ParamChange>),
        text: String,
        mut data: Value,
    ) -> Reply {
        let state = self.staleness(session, generation).await;
        data["build"] = json!(generation);
        data["stale"] = json!(state.as_ref().is_some_and(|s| s.stale));
        data["tried"] = text::values_json(&tried);
        let failing = state.as_ref().map_or(&[][..], |s| &s.failing);
        data["tried_and_failed"] = text::values_json(failing);
        let notes = state.map(|s| s.said).into_iter();
        let notes = notes.chain(text::tried(generation, &tried));
        let lines: Vec<String> = notes.chain([text]).collect();
        Reply::ok(lines.join("\n"), data)
    }
}

/// How an answer about the build on screen stands to the source and to the last build.
struct Staleness {
    /// It is about older source, or that cannot be excluded.
    stale: bool,
    said: String,
    /// The values the user tries that the last build failed with.
    failing: Vec<ParamChange>,
}

/// Why the last build can have failed.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Blame {
    /// It was made from the source alone.
    Source,
    /// The same source is on screen, with other values or none.
    Values,
    /// It had values, and the source is another one too, or was never seen without an error.
    Either,
}

/// Of the last build, which was made `with` these values. `same`: from the source that is also on
/// screen.
fn blame(status: &BuildStatus, with: &[ParamChange], same: bool) -> Blame {
    match with.is_empty() {
        true => Blame::Source,
        false if same && status.shown.is_some() && status.tried != with => Blame::Values,
        false => Blame::Either,
    }
}

/// The line before the report of a build that failed with values.
fn blamed(blame: Blame, status: &BuildStatus, with: &[ParamChange]) -> Option<String> {
    let (build, shown) = (status.generation, status.shown.unwrap_or_default());
    match blame {
        Blame::Source => None,
        Blame::Values => Some(text::values_fail(build, with, shown, &status.tried)),
        Blame::Either => text::values_may_fail(build, with),
    }
}

/// Whether the source is still what a build was made from.
async fn same_source(from: Option<Arc<Sources>>, design: &Path) -> bool {
    from.is_some() && changed(from, design).await.is_none()
}

// ---------------------------------------------------------------------------
// Refusals
// ---------------------------------------------------------------------------

fn ended(e: &SessionError) -> Refused {
    format!("{e}. Call open again to start a new one")
}

fn refused(e: &SessionError, what: &str) -> Refused {
    match e {
        SessionError::Ended => ended(e),
        _ => format!("{what}: {e}"),
    }
}

fn no_such_message(id: u64, all: &[MessageRecord]) -> Refused {
    let open: Vec<String> = all
        .iter()
        .filter(|m| m.state == MessageState::Delivered)
        .map(|m| m.id.to_string())
        .collect();
    if open.is_empty() {
        format!("there is no message {id}, and no message waits for an answer")
    } else {
        format!(
            "there is no message {id}. Still without an answer: {}",
            open.join(", ")
        )
    }
}

fn wrong_answer() -> Refused {
    "internal: the query process answered another question. Call show and try again".to_string()
}

/// Ask the kernel about `scene`, and only about that: the answer is full of its numbers.
async fn ask(
    session: &Session,
    tool: &str,
    scene: &Scene,
    query: Query,
) -> Result<Answered, Refused> {
    match session.handle.query(Some(scene.generation), query).await {
        Ok(answered) => Ok(answered),
        Err(QueryError::StaleRef { .. }) => Err(rebuilt(tool)),
        Err(e) => Err(unanswered(session, e).await),
    }
}

/// The first line of an answer that looked at everything but what is `missing`, and that as data.
fn without(scene: &Scene, missing: &[Missing]) -> (Vec<String>, Value) {
    let all: Vec<String> = missing.iter().map(|m| m.said(scene)).collect();
    let line = format!(
        "Without {}, so this is only about the rest:",
        all.join("; ")
    );
    let lines = if all.is_empty() { vec![] } else { vec![line] };
    (lines, json!(all))
}

/// The scene changed under a call.
fn rebuilt(tool: &str) -> Refused {
    format!(
        "the design was rebuilt while this was worked out, so nothing was answered. Call {tool} \
         again, with new ids if you gave any"
    )
}

async fn unanswered(session: &Session, e: QueryError) -> Refused {
    match e {
        QueryError::NoScene => no_scene(session).await,
        QueryError::StaleRef { built, current } => stale_id(built, current),
        QueryError::Kernel { why } => {
            format!("the geometry kernel could not answer: {why}. Try it with another target")
        }
        other => format!("{other}"),
    }
}

async fn no_scene(session: &Session) -> Refused {
    let Ok(status) = session.handle.status().await else {
        return "the viewer session has ended. Call open again".to_string();
    };
    let (build, with) = (&status.build, &status.finished_with);
    let blame = blame(build, with, false);
    let last = build_reply(build, blame, None, &session.design).text;
    let first = blamed(blame, build, with).filter(|_| build.finished == Some(build.generation));
    let lines = first.into_iter().chain([last]).collect::<Vec<_>>();
    format!(
        "there is no geometry yet, because no build has succeeded.\n{}",
        lines.join("\n")
    )
}

/// What is on screen, and the values the user tries in it.
struct Current {
    scene: Arc<Scene>,
    tried: Vec<ParamChange>,
}

async fn current_scene(session: &Session) -> Result<Current, Refused> {
    match on_screen(&session.handle).await {
        Some(current) => Ok(current),
        None => Err(no_scene(session).await),
    }
}

async fn on_screen(handle: &SessionHandle) -> Option<Current> {
    let scene = handle.scene().await?;
    // Now, not after the answer: a user who drags a slider makes many builds meanwhile.
    let tried = tried_with(handle, scene.generation).await;
    Some(Current { scene, tried })
}

/// The values the user tries that this build was made with.
async fn tried_with(handle: &SessionHandle, build: u64) -> Vec<ParamChange> {
    let tried = handle.tried(vec![build]).await.remove(&build);
    tried.unwrap_or_default()
}

/// Resolve a target and check that an id is of this build and exists.
fn resolve_in(scene: &Scene, arg: &TargetArg) -> Result<Resolved, Refused> {
    let found = names::resolve(scene, arg)?;
    if let Some(built) = found.generation.filter(|g| *g != scene.generation) {
        return Err(stale_id(built, scene.generation));
    }
    let (kind, number) = match found.target {
        Target::Face { face } => (IdKind::Face, face),
        Target::Edge { edge } => (IdKind::Edge, edge),
        Target::Node { node } => (IdKind::Node, node),
        Target::Point { .. } => return Ok(found),
    };
    let id = Id {
        kind,
        number,
        generation: found.generation,
    };
    match names::no_such_id(scene, id) {
        Some(why) => Err(why),
        None => Ok(found),
    }
}

fn target_text(scene: &Scene, target: &Target) -> String {
    match *target {
        Target::Face { face } => format!(
            "{}  {}",
            face_id(face, scene.generation),
            text::face(&scene.faces[face as usize])
        ),
        Target::Edge { edge } => format!(
            "{}  {}",
            names::edge_id(edge, scene.generation),
            text::edge(&scene.edges[edge as usize])
        ),
        Target::Node { node } => text::node_line(scene, node),
        Target::Point { at } => format!("the point {}", vec3(at)),
    }
}

// ---------------------------------------------------------------------------
// Builds
// ---------------------------------------------------------------------------

fn find_design(given: &str) -> Result<PathBuf, Refused> {
    let path = Path::new(given.trim());
    let absolute =
        std::path::absolute(path).map_err(|e| format!("`{given}` is not a path: {e}"))?;
    if absolute.exists() {
        return Ok(absolute);
    }
    Err(format!(
        "there is no {}. Give the .datum file or the module folder, best as an absolute path",
        absolute.display()
    ))
}

fn folder(design: &Path) -> &Path {
    if design.is_dir() {
        design
    } else {
        design.parent().unwrap_or(Path::new("."))
    }
}

/// The first of a build's files that was changed since, as the agent would name it.
async fn changed(sources: Option<Arc<Sources>>, design: &Path) -> Option<String> {
    let (sources, design) = (sources?, design.to_path_buf());
    tokio::task::spawn_blocking(move || {
        let file = sources.changed()?;
        let shown = file.strip_prefix(folder(&design)).unwrap_or(&file);
        Some(shown.display().to_string())
    })
    .await
    .ok()?
}

fn count(n: usize, one: &str, many: &str) -> String {
    format!("{n} {}", if n == 1 { one } else { many })
}

fn diagnostics_text(all: &[Diagnostic]) -> String {
    const LISTED: usize = 20;
    let mut said: Vec<&str> = all
        .iter()
        .take(LISTED)
        .map(|d| {
            if d.rendered.trim().is_empty() {
                d.message.as_str()
            } else {
                d.rendered.trim_end()
            }
        })
        .collect();
    let more = format!(
        "… and {} more: run `datum check`",
        all.len().saturating_sub(LISTED)
    );
    if all.len() > LISTED {
        said.push(&more);
    }
    said.join("\n")
}

fn diagnostics_json(all: &[Diagnostic]) -> Vec<Value> {
    all.iter()
        .map(|d| {
            json!({
                "code": d.code,
                "error": d.error,
                "message": d.message,
                "source": d.source.as_ref().map(text::source_json),
            })
        })
        .collect()
}

/// How a build ended, as the agent needs it. `blame`: if it failed. `scene`: what is on screen.
fn build_reply(status: &BuildStatus, blame: Blame, scene: Option<&Scene>, design: &Path) -> Reply {
    let n = status.generation;
    let still = match status.shown {
        Some(shown) => format!("The viewer still shows build {shown}, marked as out of date."),
        None => "The viewer has nothing to show yet.".to_string(),
    };
    // What to do about it, unless it is the values: then there is nothing to do.
    let advised = |said: String, advice: &str| match blame {
        Blame::Values => said,
        _ => format!("{said}{advice}"),
    };
    let failed = |state: &str, text: String| Reply {
        text: format!("{text}\n{still}"),
        data: json!({"build": n, "state": state, "on_screen": status.shown}),
        failed: true,
        pictures: Vec::new(),
        messages: None,
    };
    match &status.state {
        BuildState::Done {
            seconds,
            triangles,
            faces_exact,
            faces,
            empty,
            warnings,
        } => {
            let title = scene.map_or_else(|| design.display().to_string(), |s| s.title.clone());
            let mut data = json!({
                "build": n,
                "state": "ok",
                "seconds": seconds,
                "triangles": triangles,
                "faces": faces,
                "faces_exact": faces_exact,
                "empty": empty,
                "warnings": diagnostics_json(warnings),
            });
            let mut lines = Vec::new();
            if *empty {
                lines.push(format!(
                    "OK, but EMPTY: build {n} of {title} made nothing, because `fn main` emits no \
                     part. Add `emit your_part();` to it and call show."
                ));
            } else {
                lines.push(format!(
                    "OK: build {n} of {title} in {} s.",
                    num((seconds * 10.0).round().max(1.0) / 10.0)
                ));
                if let Some(scene) = scene {
                    let (said, parts) = parts_text(scene);
                    lines.push(said);
                    data["parts"] = parts;
                }
                let imported = scene.map_or(0, |s| s.vague_faces().0);
                lines.push(coverage(*faces_exact, imported, *faces));
            }
            if !warnings.is_empty() {
                lines.push(format!(
                    "{}:\n{}",
                    count(warnings.len(), "warning", "warnings"),
                    diagnostics_text(warnings)
                ));
            }
            Reply::ok(lines.join("\n"), data)
        }
        BuildState::Rejected { diagnostics } => {
            let errors = diagnostics.iter().filter(|d| d.error).count();
            let said = format!(
                "REJECTED: build {n} has {}.\n{}",
                count(errors, "error", "errors"),
                diagnostics_text(diagnostics)
            );
            let advice = match blame {
                Blame::Either => "\nIf it is the source, fix it and call show again.",
                _ => "\nFix the source and call show again.",
            };
            let mut reply = failed("rejected", advised(said, advice));
            reply.data["diagnostics"] = json!(diagnostics_json(diagnostics));
            reply
        }
        BuildState::Crashed {
            status,
            stderr_tail,
        } => {
            let mut said = format!(
                "CRASHED: the process of build {n} failed ({status}). This is a bug in datum or \
                 its geometry kernel, not an error the compiler found in your source."
            );
            if !stderr_tail.trim().is_empty() {
                said.push_str(&format!(
                    " Its last words:\n{}",
                    indented(stderr_tail.trim_end(), "  ")
                ));
            }
            let advice = format!(
                "\nRun `datum build {}` to see whether it fails there too; if it does, undo or \
                 simplify the last change.",
                design.display()
            );
            let mut reply = failed("crashed", advised(said, &advice));
            reply.data["exit"] = json!(status);
            reply.data["stderr_tail"] = json!(stderr_tail);
            reply
        }
        BuildState::TimedOut { seconds } => {
            let seconds = num(*seconds);
            let said =
                format!("TIMED OUT: build {n} took longer than {seconds} s and was stopped.");
            let advice = " Show a single part with open(design, function), make the design \
                          simpler, or ask the user to start this server with a larger \
                          --build-timeout.";
            failed("timed_out", advised(said, advice))
        }
        BuildState::SourceMissing { path } => failed(
            "source_missing",
            format!("SOURCE MISSING: {path} is gone. Put it back, or open another design."),
        ),
        BuildState::Running { .. } => failed("running", format!("Build {n} is still running.")),
        BuildState::Idle => failed("idle", "Nothing was built yet: call show.".to_string()),
    }
}

/// How far a click can be trusted to name the step that made the face. `imported`: how many of
/// the others belong to bodies read from a file.
fn coverage(exact: u64, imported: u64, all: u64) -> String {
    if exact >= all {
        return format!("Every face ({all}) knows the source line that made it.");
    }
    let mut said = format!(
        "{exact} of {all} faces ({}%) know the source line that made them.",
        (exact * 100) / all.max(1)
    );
    if imported > 0 {
        said.push_str(&format!(
            " {imported} are of bodies read from a file: datum did not build those, so no source \
             line belongs to a single face."
        ));
    }
    let rest = all.saturating_sub(exact).saturating_sub(imported);
    if rest > 0 {
        said.push_str(&format!(
            " For {rest} a click names only the operation they came through."
        ));
    }
    said
}

/// The parts, one line per name.
fn parts_text(scene: &Scene) -> (String, Value) {
    struct Row<'a> {
        node: &'a datum_view_proto::Node,
        id: u32,
        copies: usize,
    }
    let mut rows: Vec<Row> = Vec::new();
    for (id, node) in (0u32..).zip(&scene.nodes) {
        if node.role != NodeRole::Part {
            continue;
        }
        match rows.iter_mut().find(|r| r.node.name == node.name) {
            Some(row) => row.copies += 1,
            None => rows.push(Row {
                node,
                id,
                copies: 1,
            }),
        }
    }
    const LISTED: usize = 60;
    let total: usize = rows.iter().map(|r| r.copies).sum();
    let mut lines = vec![format!("{}:", count(total, "part", "parts"))];
    for r in rows.iter().take(LISTED) {
        let mut line = format!("  {}", r.node.name);
        if r.copies > 1 {
            line.push_str(&format!(" ({} times, the first)", r.copies));
        }
        if let Some(b) = &r.node.bbox {
            line.push_str(&format!("  {}", text::bbox(b)));
        }
        if let Some(s) = &r.node.source {
            line.push_str(&format!("  {}", text::place(s)));
        }
        lines.push(line);
    }
    if rows.len() > LISTED {
        lines.push(format!("  … and {} more names", rows.len() - LISTED));
    }
    let data = rows
        .iter()
        .map(|r| {
            json!({
                "name": r.node.name,
                "id": node_id(r.id, scene.generation),
                "copies": r.copies,
                "bbox": r.node.bbox,
                "source": r.node.source.as_ref().map(text::place),
            })
        })
        .collect::<Vec<_>>();
    (lines.join("\n"), json!(data))
}

// ---------------------------------------------------------------------------
// Layout
// ---------------------------------------------------------------------------

fn check_layout(args: &LayoutArgs) -> Result<(), Refused> {
    if !args.hide.is_empty() && !args.only.is_empty() {
        return Err("give `hide` or `only`, not both".to_string());
    }
    if let Some(camera) = &args.camera {
        if args.view.is_some() || !args.frame.is_empty() {
            return Err("give `camera`, or `view` and `frame`, not both".to_string());
        }
        camera.camera()?;
    }
    args.cut()?;
    args.apart()?;
    Ok(())
}

/// A layout the session has.
struct Set {
    text: String,
    data: Value,
    /// Every name in it.
    all_found: bool,
    /// The build it was worked out for; none before the first good one.
    build: Option<u64>,
    /// It pulls the parts apart, or shows a step of the mounting.
    apart: bool,
}

/// Why a layout was not taken.
enum NotSet {
    Refused(Refused),
    /// The model on screen has nothing like that, which another one may have.
    OfThisBuild(String),
}

impl From<Refused> for NotSet {
    fn from(why: Refused) -> Self {
        NotSet::Refused(why)
    }
}

/// Hand the layout to the session. `now`: what is on screen. `patient`: a step of the mounting is
/// looked up first, however long the search for the order takes.
async fn apply_layout(
    handle: &SessionHandle,
    args: &LayoutArgs,
    now: Option<&Current>,
    patient: bool,
) -> Result<Set, NotSet> {
    let scene = now.map(|now| &*now.scene);
    let mut unknown = Vec::new();
    let apart = args.apart()?;
    let mut step = None;
    if let (Some(request), Some(now)) = (&apart, now) {
        apart::fits(request, &now.scene).map_err(NotSet::OfThisBuild)?;
        if let (ApartRequest::Step { of, step: nth }, true) = (request, patient) {
            let found = apart::step(
                handle,
                &now.scene,
                !now.tried.is_empty(),
                of.as_deref(),
                *nth,
            );
            step = Some(found.await.map_err(|why| match why {
                Some(why) => NotSet::OfThisBuild(why),
                None => rebuilt("layout").into(),
            })?);
        }
    }
    let lines = |names: &[String]| -> Vec<String> {
        names
            .iter()
            .map(|n| names::without_column(n).to_string())
            .collect()
    };
    let mut hide = lines(&args.hide);
    if !args.only.is_empty() {
        let Some(scene) = scene else {
            let why = "`only` needs a scene to know what the other parts are, and no build has \
                       succeeded yet. Call layout after a good show";
            return Err(why.to_string().into());
        };
        let (parts, missing) = names::others(scene, &args.only);
        (hide, unknown) = (names::names_of(scene, &parts), missing);
        if unknown.len() == args.only.len() {
            let why = format!(
                "nothing was changed, since none of the names in `only` exist:\n{}",
                unknown_text(scene, &unknown)
            );
            return Err(why.into());
        }
    }
    let camera = match (&args.camera, args.view, args.frame.is_empty()) {
        (Some(c), ..) => Some(CameraRequest::Exact(c.camera()?)),
        (None, None, true) => None,
        (None, view, _) => Some(CameraRequest::Named {
            view: view.unwrap_or(View::Iso).into(),
            fit: lines(&args.frame),
        }),
    };
    let section = args.cut()?;
    let request = LayoutRequest {
        camera,
        hide: hide.clone(),
        highlight: lines(&args.highlight),
        color_by: args.color_by.map(Into::into).unwrap_or_default(),
        section,
        apart: apart.clone(),
    };
    // The step is one of this build. The next one may have replaced it since the search ended.
    let set = match (&step, scene) {
        (Some(_), Some(scene)) => handle.set_layout_of(scene.generation, request).await,
        _ => handle.set_layout(request).await,
    };
    let result = set.map_err(|e| refused(&e, "The layout was not applied"))?;
    for name in result.unknown {
        if !unknown.contains(&name) {
            unknown.push(name);
        }
    }

    // Only what had an effect: an agent believes "marked: …" more than the line above it.
    let done = |names: &[String]| -> Option<String> {
        let found: Vec<String> = names
            .iter()
            .filter(|n| !unknown.contains(n))
            .map(|n| scene.map_or(n.clone(), |s| names::shown(s, n)))
            .collect();
        (!found.is_empty()).then(|| found.join(", "))
    };
    let mut said = Vec::new();
    if args.only.is_empty() {
        said.extend(done(&hide).map(|names| format!("hidden: {names}")));
    } else {
        said.extend(done(&args.only).map(|names| format!("only {names} visible")));
    }
    said.extend(done(&lines(&args.highlight)).map(|names| format!("marked: {names}")));
    if args.camera.is_some() || args.view.is_some() || !args.frame.is_empty() {
        said.push("camera moved".to_string());
    }
    if let Some(p) = &section {
        said.push(format!("cut open at {}", text::cut(p)));
    }
    said.extend((apart.as_ref()).map(|a| apart::applied(a, step.as_ref())));
    let said = if said.is_empty() {
        "everything visible, nothing marked".to_string()
    } else {
        said.join("; ")
    };
    let when = if result.layout.is_some() {
        "The user's view is set up"
    } else {
        "Kept for the first good build"
    };
    let mut text = format!("{when}: {said}.");
    if !unknown.is_empty() {
        let list = match scene {
            Some(scene) => unknown_text(scene, &unknown),
            None => unknown.join("\n"),
        };
        text = format!("NOT FOUND, so these had no effect:\n{list}\nThe rest is done. {text}");
    }
    let mut data = json!({"applied": result.layout.is_some(), "hidden": hide, "unknown": unknown});
    if let Some(s) = step {
        data["step"] = json!({"step": s.number, "of": s.of, "text": s.text});
    }
    Ok(Set {
        text,
        data,
        all_found: unknown.is_empty(),
        build: result.layout.map(|l| l.generation),
        apart: apart.is_some(),
    })
}

fn unknown_text(scene: &Scene, unknown: &[String]) -> String {
    unknown
        .iter()
        .map(|name| format!("`{name}`: {}", names::hint(scene, name)))
        .collect::<Vec<_>>()
        .join("\n")
}

// ---------------------------------------------------------------------------
// Messages
// ---------------------------------------------------------------------------

/// By build, the values the user tried in it instead of the source's.
pub type Tried = BTreeMap<u64, Vec<ParamChange>>;

/// Of all builds the messages are about.
pub async fn tried_in(handle: &SessionHandle, records: &[MessageRecord]) -> Tried {
    handle.tried(records.iter().flat_map(seen).collect()).await
}

/// A message as the agent reads it, pushed or pulled. `now`: the build on screen.
pub fn message_text(record: &MessageRecord, now: Option<u64>, tried: &Tried) -> String {
    let m = &record.message;
    let text = match m.text.trim() {
        "" => String::new(),
        text => format!("\"{text}\""),
    };
    let mut lines = vec![format!("MESSAGE {} from the user: {text}", record.id)];
    if !m.parameters.is_empty() {
        let ask = "They tried these values in the parameter panel and want them in the source:";
        lines = match text.is_empty() {
            true => vec![format!("{}{ask}", lines[0])],
            false => vec![lines.remove(0), ask.to_string()],
        };
        lines.push(indented(&text::wanted(&m.parameters), "  "));
        lines.push(format!(
            "The lines are those of build {}.",
            m.view.generation
        ));
    }
    let only_values = text.is_empty() && m.picks.is_empty() && m.measurements.is_empty();
    if only_values {
        lines.push(format!(
            "Write them there, call show, then reply(message_id = {}, text = what you did). From \
             that show on the viewer has the values of the source.",
            record.id
        ));
        return lines.join("\n");
    }
    match m.picks.len() {
        0 => lines.push("Nothing is selected.".to_string()),
        1 => {
            lines.push("Selected (\"this\"):".to_string());
            lines.push(indented(&text::pick(&m.picks[0], now), "  "));
        }
        n => {
            for (i, p) in m.picks.iter().enumerate() {
                lines.push(format!(
                    "Selected {} of {n}, in the order of the clicks:",
                    i + 1
                ));
                lines.push(indented(&text::pick(p, now), "  "));
            }
        }
    }
    for (i, d) in m.measurements.iter().enumerate() {
        let which = match m.measurements.len() {
            1 => "Measured".to_string(),
            n => format!("Measurement {} of {n}", i + 1),
        };
        let said = text::measured(d, now);
        let (first, rest) = said.split_once('\n').unwrap_or((&said, ""));
        lines.push(format!("{which}: {first}"));
        lines.push(indented(rest, "  "));
    }
    for build in seen(record) {
        lines.extend(tried.get(&build).and_then(|v| text::tried(build, v)));
    }
    lines.push(format!("The user's view: {}", text::view(&m.view)));
    lines.push(format!(
        "To see {}: user_view(message_id = {}).",
        match (m.picks.len(), user_view::count(m)) {
            (0, 1) => "it".to_string(),
            (0, n) => format!("it, and what they measured ({n} pictures)"),
            (1, 1) => "a picture of what they saw when they clicked".to_string(),
            (p, n) if p == n => format!("what they saw at each click ({n} pictures)"),
            (_, n) => format!("what they clicked, and what they measured ({n} pictures)"),
        },
        record.id
    ));
    lines.push(format!(
        "Change the source, call show, then reply(message_id = {}, text = what you did).",
        record.id
    ));
    lines.join("\n")
}

/// The builds of what the user clicked on and measured, each once.
fn clicked(record: &MessageRecord) -> BTreeSet<u64> {
    let m = &record.message;
    let measured = m.measurements.iter().map(|d| d.generation);
    let picked = m.picks.iter().map(|p| p.generation);
    picked.chain(measured).collect()
}

/// Those and the one they looked at when they sent it, which is what a message without a selection
/// is about.
fn seen(record: &MessageRecord) -> BTreeSet<u64> {
    let looked_at = record.message.view.generation;
    let mut all = clicked(record);
    all.extend((looked_at > 0).then_some(looked_at));
    all
}

/// What answers about several builds say of the values tried in them.
pub fn tried_json(tried: &Tried, builds: impl IntoIterator<Item = u64>) -> Value {
    let builds = builds.into_iter();
    let with = builds.filter_map(|b| Some((b, tried.get(&b)?)));
    with.map(|(b, values)| json!({"build": b, "values": text::values_json(values)}))
        .collect()
}

fn message_json(record: &MessageRecord, now: Option<u64>, tried: &Tried) -> Value {
    let m = &record.message;
    let builds = clicked(record);
    let stale = builds.iter().any(|b| now != Some(*b));
    json!({
        "message_id": record.id,
        "text": m.text,
        "picks": m.picks.iter().map(|p| text::pick_json(p, now)).collect::<Vec<_>>(),
        "measurements": m.measurements.iter().map(|d| text::measured_json(d, now)).collect::<Vec<_>>(),
        "parameters": text::values_json(&m.parameters),
        "view": text::view_json(&m.view),
        "stale": stale,
        "tried": tried_json(tried, seen(record)),
    })
}

// ---------------------------------------------------------------------------
// Pictures
// ---------------------------------------------------------------------------

/// What every colour of a picture stands for.
fn legend_text(legend: &Legend, generation: u64) -> (String, Value) {
    const LISTED: usize = 40;
    let all: u64 = legend.entries.iter().map(|e| e.pixels).sum();
    let views: Vec<&str> = legend.views.iter().map(|v| v.name.as_str()).collect();
    let what = match legend.color_by {
        ColorBy::Feature => "construction step",
        _ => "part",
    };
    let mut lines = vec![format!(
        "Views: {}. One flat colour per {what}, thin black lines between faces, {} background. \
         Biggest first:",
        views.join(", "),
        legend.background
    )];
    for e in legend.entries.iter().take(LISTED) {
        let mut line = format!("  {} ({})  {}", e.color, e.hex, e.name);
        if let Some(part) = e.part.as_ref().filter(|p| **p != e.name) {
            line.push_str(&format!(" in {part}"));
        }
        line.push_str(&format!("  {}", node_id(e.node, generation)));
        if let Some(s) = &e.source {
            line.push_str(&format!("  {}", text::place(s)));
        }
        if let Some(c) = text::chain(&e.chain) {
            line.push_str(&format!(", made by {c}"));
        }
        line.push_str(&format!("  {} %", num(share(e.pixels, all))));
        if !e.same_color_as.is_empty() {
            line.push_str(&format!("  SAME COLOUR AS {}", e.same_color_as.join(", ")));
        }
        lines.push(line);
    }
    if legend.entries.len() > LISTED {
        lines.push(format!("  … and {} more", legend.entries.len() - LISTED));
    }
    if legend.ambiguous {
        lines.push(
            "There are more things than colours. Name a few `parts` to tell them apart."
                .to_string(),
        );
    }
    if !legend.not_visible.is_empty() {
        lines.push(format!("Not to be seen: {}", legend.not_visible.join(", ")));
    }
    let entries: Vec<Value> = legend
        .entries
        .iter()
        .take(LISTED)
        .map(|e| {
            json!({
                "color": e.color,
                "hex": e.hex,
                "name": e.name,
                "part": e.part,
                "id": node_id(e.node, generation),
                "source": e.source.as_ref().map(text::place),
                "percent": share(e.pixels, all),
                "same_color_as": e.same_color_as,
            })
        })
        .collect();
    (
        lines.join("\n"),
        json!({"views": legend.views, "legend": entries, "not_visible": legend.not_visible}),
    )
}

/// Percent with one decimal.
pub fn share(pixels: u64, all: u64) -> f64 {
    (pixels as f64 * 1000.0 / all.max(1) as f64).round() / 10.0
}

// ---------------------------------------------------------------------------
// Sections
// ---------------------------------------------------------------------------

fn section_text(scene: &Scene, plane: &SectionPlane, curves: &[SectionCurve]) -> (String, Value) {
    let where_ = text::plane(plane);
    if curves.is_empty() {
        let mut said = format!("The plane {where_} cuts nothing.");
        if let Some([lo, hi]) = extent(scene, plane.normal) {
            said.push_str(&format!(
                " Along its normal the model reaches from {} to {} mm.",
                num(lo),
                num(hi)
            ));
        }
        return (said, json!({"parts": []}));
    }
    // Enough to rebuild the outline of a part; a thread or a gear has hundreds.
    const LISTED: usize = 24;
    let mut parts: Vec<(u32, Vec<&SectionCurve>)> = Vec::new();
    for c in curves {
        match parts.iter_mut().find(|(p, _)| *p == c.part) {
            Some((_, list)) => list.push(c),
            None => parts.push((c.part, vec![c])),
        }
    }
    let mut lines = vec![format!(
        "The plane {where_} cuts {}:",
        count(parts.len(), "part", "parts")
    )];
    let mut data = Vec::new();
    for (part, list) in &parts {
        let name = scene
            .nodes
            .get(*part as usize)
            .map_or("?", |n| n.name.as_str());
        lines.push(format!(
            "{name} ({}), {}",
            node_id(*part, scene.generation),
            count(list.len(), "curve", "curves")
        ));
        for c in list.iter().take(LISTED) {
            lines.push(format!("  {}", curve_text(c)));
        }
        if list.len() > LISTED {
            lines.push(format!("  … and {} more", list.len() - LISTED));
        }
        data.push(json!({
            "part": name,
            "id": node_id(*part, scene.generation),
            "curve_count": list.len(),
            "curves": list.iter().take(LISTED).map(|c| curve_json(c)).collect::<Vec<_>>(),
        }));
    }
    (lines.join("\n"), json!({"parts": data}))
}

fn curve_text(c: &SectionCurve) -> String {
    let ends = match (c.points.first(), c.points.last()) {
        (Some(a), Some(b)) => format!("from {} to {}", vec3(*a), vec3(*b)),
        _ => "without points".to_string(),
    };
    match &c.curve {
        Curve::Line { .. } => format!("line {ends}"),
        Curve::Circle {
            center,
            radius,
            full: true,
            ..
        } => format!("circle Ø{} mm, centre {}", num(2.0 * radius), vec3(*center)),
        Curve::Circle { center, radius, .. } => format!(
            "arc Ø{} mm, centre {}, {ends}",
            num(2.0 * radius),
            vec3(*center)
        ),
        Curve::Other { name } => format!("{name} {ends}"),
    }
}

fn curve_json(c: &SectionCurve) -> Value {
    json!({
        "curve": c.curve,
        "from": c.points.first(),
        "to": c.points.last(),
    })
}

/// How far the model reaches along `normal`.
fn extent(scene: &Scene, normal: [f64; 3]) -> Option<[f64; 2]> {
    let mut range: Option<[f64; 2]> = None;
    for b in scene.nodes.iter().filter_map(|n| n.bbox.as_ref()) {
        let side = |near: bool| -> f64 {
            (0..3)
                .map(|i| {
                    let (lo, hi) = (normal[i] * b.min[i], normal[i] * b.max[i]);
                    if near {
                        lo.min(hi)
                    } else {
                        lo.max(hi)
                    }
                })
                .sum()
        };
        let (lo, hi) = (side(true), side(false));
        range = Some(match range {
            Some([a, b]) => [a.min(lo), b.max(hi)],
            None => [lo, hi],
        });
    }
    range
}
