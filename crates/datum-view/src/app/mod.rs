//! The viewer's window: everything around the 3D view, and the connection to the server.
//!
//! ```text
//! link ── ServerMsg / Scene ──► ViewerApp ── Look ──► viewport
//!   ▲                              │  ▲                  │
//!   └──────── ClientMsg ───────────┘  └── ViewportOutput ┘
//! ```
//!
//! The panels (`tree`, `inspector`, `params`, `messages`, `overlay`, `status`) only draw
//! and report [`Action`]s; [`ViewerApp::act`] is the one place that carries them out, after
//! the whole window is drawn.

mod early;
mod geo;
mod icons;
mod inspector;
mod link;
mod measure;
mod messages;
mod model_only;
mod mounting;
mod overlay;
mod panels;
mod params;
mod problems;
mod remember;
mod screen;
mod section;
mod selection;
mod status;
mod theme;
mod toasts;
mod tree;
mod unsent;
mod view;
pub(crate) mod words;

#[cfg(test)]
mod tests;

use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use datum_view_proto::{
    AgentLink, BuildState, BuildStatus, CameraSpec, ClientMsg, ColorBy, Early, Layout,
    MeasureContext, MessageRecord, NamedView, ParamChange, Params, PickContext, Scene, ServerMsg,
    Shape, Target, Trigger, ViewState, ViewerMessage, MAX_CLIENT_FRAME,
};
use egui::{Key, Modifiers, Panel, Rect, Ui};

use self::early::EarlyParts;
use self::link::{Link, LinkEvent, LinkState};
use self::measure::card;
use self::measure::{Act, Entry, Measure};
use self::messages::{Attached, Draft, Refused};
use self::model_only::ModelOnly;
use self::mounting::{Stage, Tool};
use self::panels::{At, Side};
use self::params::ParamsPanel;
pub use self::screen::{Esc, ScreenNews};
use self::section::{Along, Section};
use self::selection::{Pick, Selection};
use self::toasts::{Toasts, Tone};
use self::tree::Tree;
use self::view::View3d;
use crate::scroll::Scrolling;
use crate::viewport::palette;
use crate::viewport::snap::Snaps;
use crate::viewport::{Hit, Look, Marked, Snap, Viewport, ViewportOutput};

/// Narrower than this, the side panels start closed.
const NARROW: f32 = 900.0;

/// Narrower than this there is no room beside the model at all, as on a phone held upright: the
/// bar keeps only what one needs all the time, and the panels lie under the model.
const SLIM: f32 = 600.0;

/// Narrower than this the bar has no room for all its buttons once they are as large as a finger.
const BRIEF: f32 = 720.0;

/// Lower than this, as on a phone held sideways or with its keyboard out, the conversation is
/// there only when it is asked for.
const LOW: f32 = 480.0;

/// A press and release longer than this, in seconds, is not a click any more.
const CLICK: f64 = 0.8;

/// How the note begins that says why a message stays here.
const TOO_LARGE: &str = "The message is too large";

/// How the note begins that says that a frame made no sense.
const UNREADABLE: &str = "The server sent something this page could not read";

/// How the note begins that says why a click picked nothing.
const NOT_YET: &str = "Not yet:";

/// What is remembered from one visit to the next, by name: what the user scrolls with, how wide
/// the panels are, which snaps are on, and whether the grid stays.
const HABITS: [&str; 4] = [
    "datum-scrolling",
    "datum-panels",
    "datum-snaps",
    "datum-grid",
];

/// The grid stays also while nothing is measured.
const KEPT: &str = "kept";

/// Seconds since some moment. Not egui's time: that stands still while the tab is hidden.
type Clock = Box<dyn Fn(&egui::Context) -> f64>;

/// The app, the same in the browser and natively.
pub struct ViewerApp {
    link: Link,
    view: Box<dyn View3d>,
    clock: Clock,

    // What the server says.
    session: Option<u64>,
    title: String,
    scene: Option<Arc<Scene>>,
    /// The scene is still the one of an earlier server, until this one has sent its own. This one
    /// may have a build of that number too.
    outlived: bool,
    /// What is here already of the build that runs.
    early: Option<EarlyParts>,
    build: Option<BuildStatus>,
    /// The last one that had come to an end.
    ended: Option<BuildStatus>,
    /// When the running build was first heard of.
    build_since: f64,
    /// When the server last said something of a build, or sent another scene.
    still_since: f64,
    /// The last build was for changed parameters.
    tuned: bool,
    /// All of the model was in the picture until the user dragged a part of it out. It is fitted
    /// when they let go: under a finger the camera stays.
    outgrown: bool,
    messages: Vec<MessageRecord>,
    agent: Option<AgentLink>,
    /// No agent belongs to this session: the window is for tuning parameters. Outlives a lost
    /// connection and the session's end, which do not bring an agent.
    alone: bool,
    params: Option<Params>,
    /// A view for a build that did not arrive yet.
    layout: Option<Layout>,
    /// The last view of the agent that was applied.
    arranged: Option<Arranged>,
    /// This connection is new: the server has not told the messages it has yet.
    reconnected: bool,
    /// This page has heard of the messages at least once.
    told: bool,
    /// Another design comes next: look at it afresh.
    reframe: bool,

    // What the user does.
    look: Look,
    /// Per node: visible, counting what is above it.
    shown: Vec<bool>,
    colors: Vec<[u8; 3]>,
    selection: Selection,
    measure: Measure,
    /// Which result each of the dimensions in the view is.
    drawn: Vec<usize>,
    /// The result whose number in the view the pointer is on.
    on_label: Option<usize>,
    section: Section,
    /// Pulled apart, or at a step of the mounting.
    stage: Stage,
    /// When a click in the view last moved the cut.
    recut: f64,
    scrolling: Scrolling,
    draft: Draft,
    /// Sent and not yet seen in the server's list; sent again after a reconnect, which the
    /// `client_id` makes harmless.
    outbox: Vec<ViewerMessage>,
    /// What the server did not take and the user has not taken back yet.
    refused: Vec<Refused>,
    /// What this connection was told by [`ClientMsg::RefersTo`].
    referred: BTreeSet<u64>,
    /// Makes `client_id`s unique among all tabs and page loads.
    instance: String,
    sent: u64,
    params_panel: ParamsPanel,

    // The window.
    tree: Tree,
    toasts: Toasts,
    left: Side,
    right: Side,
    /// Which of the two was under the model last, and how high the user pulled it.
    sheet: At,
    sheet_height: Option<f32>,
    /// The keyboard of a phone is out for a field in that panel: it has all the room there is.
    filling: bool,
    /// The conversation was folded away in the last frame.
    was_folded: bool,
    /// The panels do not have their heights yet, and this pass is not shown.
    unsettled: bool,
    only: ModelOnly,
    /// Where cards may lie over the 3D view: all of it, or what is between the panels over it.
    room: Rect,
    /// Of every message, how many replies were in sight.
    read: BTreeMap<u64, usize>,
    narrow: Option<bool>,
    /// The width that was found for, and whether for fingers.
    sided: Option<(f32, bool)>,
    /// The window is narrower than [`SLIM`], lower than [`LOW`].
    slim: bool,
    low: bool,
    /// The bar on top has no room for everything, so the rest is in its menu.
    brief: bool,
    /// The window is used with fingers, see [`theme::fingers`].
    fingers: bool,
    tab: Tab,
    /// Show the parameters as soon as there are any.
    open_params: bool,
    problems: bool,
    now: f64,
    view_rect: Rect,
    /// Over which node the pointer is, in words.
    readout: String,
    /// Whether the last frame had a text field or a menu that keys belong to.
    keys_taken: bool,
    /// The message box had the cursor in the last frame.
    writing: bool,
    /// When the message box last had the cursor.
    wrote: f64,
    /// The [`Self::habits`] that were last put away.
    remembered: [String; 4],
    /// They know which key goes one step back while the browser keeps Esc.
    told_back: bool,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Tab {
    Parts,
    Params,
}

/// The last view of the agent: which of its requests, and in names that hold across builds the
/// nodes it was about last.
struct Arranged {
    request: u64,
    hidden: BTreeSet<String>,
    highlight: BTreeSet<String>,
}

/// Something the user asked for.
#[derive(Debug)]
enum Action {
    /// Select a node by its name in the tree.
    Pick {
        node: u32,
        add: bool,
    },
    /// The breadcrumb: the last pick becomes this node above it.
    UpTo(u32),
    /// The last pick becomes the face that was clicked.
    OnlyFace,
    Unpick(usize),
    Hide(u32, bool),
    ToggleHide(u32),
    Only(u32),
    ShowAll,
    Zoom(u32),
    Fit,
    Look(NamedView),
    Perspective(bool),
    Colors(ColorBy),
    Scrolling(Scrolling),
    Measure(bool),
    ClearMeasures,
    Unmeasure(usize),
    /// Something about the measuring tool alone.
    Measuring(Act),
    Section(bool),
    /// Something about how the parts stand.
    Stage(mounting::Act),
    CutAcross(Along),
    CutFace,
    Unmark,
    Copy(String),
    Send,
    /// Write this refused message again.
    Correct(usize),
    Reload,
    SetParams {
        pins: BTreeMap<String, String>,
        live: bool,
        edited: BTreeMap<String, u64>,
    },
    /// "Send to agent" in the panel.
    SendParams(Vec<ParamChange>),
    ResetParams,
    SaveParams,
    ShowProblems(bool),
    ModelOnly(bool),
    /// Open or close the line to write in, over the model.
    Write(bool),
    Show(At),
}

impl ViewerApp {
    /// `server` is the WebSocket address (`ws://host:port/ws`).
    pub fn new(cc: &eframe::CreationContext<'_>, server: String) -> Self {
        theme::install(&cc.egui_ctx);
        let mut view = Viewport::new();
        if let Some(gpu) = &cc.wgpu_render_state {
            view.attach_gpu(gpu.clone());
        }
        let link = Link::new(server, link::dial());
        let mut app = Self::with(link, Box::new(view), clock(), instance());
        let [scrolling, panels, snaps, grid] = HABITS.map(|name| remember::get(cc, name));
        for (how, name, _) in overlay::SCROLLING {
            if scrolling.as_deref() == Some(name) {
                app.scroll_with(how);
            }
        }
        if let Some(word) = panels {
            panels::from_word([&mut app.left, &mut app.right], &word);
        }
        if let Some(snaps) = snaps.and_then(|word| Snaps::from_word(&word)) {
            app.measure.snaps = snaps;
        }
        app.measure.board.always = grid.as_deref() == Some(KEPT);
        app.remembered = app.habits();
        app
    }

    /// The values that belong to [`HABITS`].
    fn habits(&self) -> [String; 4] {
        let chosen = overlay::SCROLLING
            .iter()
            .find(|(how, ..)| *how == self.scrolling);
        [
            chosen.map_or("", |(_, name, _)| name).to_owned(),
            panels::as_word([&self.left, &self.right]),
            self.measure.snaps.word(),
            if self.measure.board.always { KEPT } else { "" }.to_owned(),
        ]
    }

    fn scroll_with(&mut self, how: Scrolling) {
        self.scrolling = how;
        self.view.set_scrolling(how);
    }

    fn with(link: Link, view: Box<dyn View3d>, clock: Clock, instance: String) -> Self {
        ViewerApp {
            link,
            view,
            clock,
            session: None,
            title: String::new(),
            scene: None,
            outlived: false,
            early: None,
            build: None,
            ended: None,
            build_since: 0.0,
            still_since: 0.0,
            tuned: false,
            outgrown: false,
            messages: Vec::new(),
            agent: None,
            alone: false,
            params: None,
            layout: None,
            arranged: None,
            reconnected: false,
            told: false,
            reframe: false,
            look: Look::default(),
            shown: Vec::new(),
            colors: Vec::new(),
            selection: Selection::default(),
            measure: Measure::default(),
            drawn: Vec::new(),
            on_label: None,
            section: Section::default(),
            stage: Stage::default(),
            recut: f64::NEG_INFINITY,
            scrolling: Scrolling::Auto,
            draft: Draft::default(),
            outbox: Vec::new(),
            refused: Vec::new(),
            referred: BTreeSet::new(),
            instance,
            sent: 0,
            params_panel: ParamsPanel::default(),
            tree: Tree::default(),
            toasts: Toasts::default(),
            left: Side::new(At::Left),
            right: Side::new(At::Right),
            sheet: At::Left,
            sheet_height: None,
            filling: false,
            was_folded: false,
            unsettled: false,
            only: ModelOnly::default(),
            room: Rect::NOTHING,
            read: BTreeMap::new(),
            narrow: None,
            sided: None,
            slim: false,
            low: false,
            brief: false,
            fingers: false,
            tab: Tab::Parts,
            open_params: false,
            problems: false,
            now: 0.0,
            view_rect: Rect::NOTHING,
            readout: String::new(),
            keys_taken: false,
            writing: false,
            wrote: f64::NEG_INFINITY,
            remembered: Default::default(),
            told_back: false,
        }
    }

    /// Whether what the user points with is a finger. It can change: a tablet gets a mouse.
    pub fn use_fingers(&mut self, ctx: &egui::Context, on: bool) {
        self.fingers = on;
        theme::set_fingers(ctx, on);
    }

    /// The browser refused the clipboard after all.
    #[cfg(target_arch = "wasm32")]
    pub fn not_copied(&mut self, text: &str) {
        self.toasts.forget("Copied.");
        let text = format!("The browser did not allow copying this: {text}");
        self.toasts.add(self.now, Tone::Bad, text);
    }

    // ---- what the server says ------------------------------------------------------------

    fn listen(&mut self, ctx: &egui::Context) {
        self.now = (self.clock)(ctx);
        for event in self.link.poll(ctx, self.now) {
            match event {
                LinkEvent::Online => {
                    self.toasts.forget(UNREADABLE);
                    self.resync();
                }
                LinkEvent::Msg(m) => self.heard(*m),
                LinkEvent::Scene(s) => {
                    // What it lacked has come.
                    self.toasts.forget(UNREADABLE);
                    self.new_scene(s);
                }
                LinkEvent::Early {
                    generation,
                    body,
                    shape,
                } => self.early_body(generation, body, *shape),
                LinkEvent::Lost => {
                    self.measure.forget_asked();
                    self.stage.search.forget_asked();
                }
                LinkEvent::Garbage(why) => {
                    // One of them is enough to see.
                    self.toasts.forget(UNREADABLE);
                    let text = format!("{UNREADABLE}: {why}");
                    self.toasts.add(self.now, Tone::Bad, text);
                }
            }
        }
        let shown = self.scene.as_ref().filter(|_| !self.outlived);
        if let Some(b) = self.build.as_ref().filter(|b| {
            let runs = matches!(b.state, BuildState::Running { .. } | BuildState::Idle);
            !runs && shown.map(|s| s.generation) == b.shown
        }) {
            let seconds = match b.state {
                BuildState::Done { seconds, .. } => Some(seconds),
                _ => None,
            };
            (self.params_panel).pictured(b.generation, seconds, self.now);
        }
        self.show_early(ctx);
    }

    fn early_body(&mut self, generation: u64, body: Early, shape: Shape) {
        let build = self.build.as_ref().filter(|b| b.generation == generation);
        let runs = build.is_some_and(|b| matches!(b.state, BuildState::Running { .. }));
        if !runs || self.scene.is_none() {
            return;
        }
        let early = self.early.take().filter(|e| e.generation == generation);
        let early = self
            .early
            .insert(early.unwrap_or_else(|| EarlyParts::new(generation)));
        early.put(body, shape);
    }

    fn show_early(&mut self, ctx: &egui::Context) {
        // Where a new part belongs when they are pulled apart is known with the whole build.
        if self.stage.is_apart() {
            if self.early.take().is_some() {
                self.view.set_early(None);
            }
            return;
        }
        let (Some(early), Some(scene)) = (&mut self.early, &self.scene) else {
            return;
        };
        match early.due(self.now) {
            Some(wait) if wait > 0.0 => ctx.request_repaint_after_secs(wait as f32),
            Some(_) => {
                let bodies = early.take(scene, self.now);
                self.view.set_early(Some(bodies));
            }
            None => {}
        }
    }

    /// A new connection. The server now tells everything from the start; what it does not
    /// mention is gone.
    fn resync(&mut self) {
        self.reconnected = true;
        self.referred.clear();
        self.messages.clear();
        self.agent = None;
        self.params = None;
        self.params_panel.reset();
    }

    /// The first message of a connection; a later one only has another title.
    fn greeted(&mut self, title: String, session: u64) {
        self.title = title;
        let before = self.session.replace(session);
        if before.is_some_and(|old| old != session) {
            self.read.clear();
            // It counts its agent's requests from the start again.
            self.arranged = None;
            self.outlived = self.scene.is_some();
            // Its builds have the same numbers.
            self.early = None;
            self.view.set_early(None);
            self.draft.keep(&self.selection);
            self.selection.picks.clear();
            self.draft.kept.iter_mut().for_each(of_earlier_session);
            let measured = self.draft.measured.iter_mut().map(|a| &mut a.context);
            measured.for_each(measured_earlier);
            let refused = self.refused.iter_mut().map(|r| &mut r.message);
            for m in self.outbox.iter_mut().chain(refused) {
                m.picks.iter_mut().for_each(of_earlier_session);
                m.measurements.iter_mut().for_each(measured_earlier);
                m.view = ViewState::default();
            }
        }
        if self.reconnected {
            for m in &self.outbox {
                self.link.send(&ClientMsg::Send(m.clone()));
            }
        }
    }

    /// What is in the message says what its result says now.
    fn measured_better(&mut self) {
        let Some(scene) = self.scene.as_ref().filter(|_| !self.outlived) else {
            return;
        };
        for a in &mut self.draft.measured {
            let is_it = |e: &Entry| a.entry == Some(e.id());
            let i = self.measure.entries.iter().position(is_it);
            if let Some(m) = i.and_then(|i| self.measure.context(scene, i)) {
                let view = a.context.view.take();
                a.context = MeasureContext { view, ..m };
            }
        }
    }

    /// Say of what was picked and measured on a scene of an earlier server that it is of one.
    fn date_back(&mut self) {
        if self.outlived {
            let picked = self.selection.picks.iter_mut().map(|p| &mut p.context);
            let kept = self.draft.kept.iter_mut();
            picked.chain(kept).for_each(of_earlier_session);
            let measured = self.draft.measured.iter_mut().map(|a| &mut a.context);
            measured.for_each(measured_earlier);
        }
    }

    fn heard(&mut self, msg: ServerMsg) {
        match msg {
            ServerMsg::Hello { title, session, .. } => self.greeted(title, session),
            ServerMsg::Build(b) => self.new_build(b),
            ServerMsg::Layout(l) => self.new_layout(l),
            ServerMsg::Messages { all } => {
                self.reconnected = false;
                if !std::mem::replace(&mut self.told, true) {
                    // The page was just opened. What was said before is no news.
                    let old = all.iter().map(|m| (m.id, m.replies.len()));
                    self.read.extend(old);
                }
                for m in &all {
                    self.replied(m, 0);
                }
                self.messages = all;
                self.confirm();
            }
            ServerMsg::Message(m) => {
                let old = self.messages.iter().position(|old| old.id == m.id);
                self.replied(&m, old.map_or(0, |i| self.messages[i].replies.len()));
                match old {
                    Some(i) => self.messages[i] = m,
                    None => self.messages.push(m),
                }
                self.confirm();
            }
            ServerMsg::Agent { link } => {
                let before = self.alone;
                self.alone = match link {
                    AgentLink::Absent => true,
                    AgentLink::Ended => before,
                    _ => false,
                };
                self.open_params |= self.alone && !before;
                self.agent = Some(link);
            }
            ServerMsg::Answer { request, result } => {
                if let Some(scene) = self.scene.clone() {
                    if self.stage.search.answer(&scene, request, &result) {
                        self.order_known(&scene);
                        return;
                    }
                    self.measure.answer(&scene, request, result);
                    self.measured_better();
                }
            }
            ServerMsg::Params { params } => {
                self.params_panel.received(params.as_ref());
                if params.is_none() {
                    self.tab = Tab::Parts;
                }
                self.params = params;
            }
            ServerMsg::ParamsSaved { path } => {
                self.toasts
                    .add(self.now, Tone::Good, format!("Saved to {path}"));
            }
            ServerMsg::Failed { what, why } => self.failed(&what, &why),
            ServerMsg::Refused { client_id, why } => self.refused(&client_id, why),
        }
    }

    /// A message was not taken. Its words go back where they can be corrected, or, when the next
    /// ones are there already, into the conversation.
    fn refused(&mut self, client_id: &str, why: String) {
        self.toasts.add(
            self.now,
            Tone::Bad,
            format!("The message was not taken: {why}"),
        );
        let Some(i) = self.outbox.iter().position(|m| m.client_id == client_id) else {
            return;
        };
        let message = self.outbox.remove(i);
        if message.text.is_empty() {
            // Values: they are still in the panel, and can be sent again from there.
            return;
        }
        if self.draft.is_free() {
            self.take_back(message);
        } else {
            self.refused.push(Refused { message, why });
            self.only.line = self.only.on;
            self.only.talk = self.only.on || self.folded();
        }
    }

    /// What was sent is the draft again.
    fn take_back(&mut self, message: ViewerMessage) {
        self.draft.text = message.text;
        self.draft.kept = message.picks;
        let measured = message.measurements.into_iter();
        self.draft.measured = measured.map(Attached::alone).collect();
        self.selection.picks.clear();
        self.only.line = self.only.on;
    }

    fn failed(&mut self, what: &str, why: &str) {
        let what = match what {
            "save" => "The parameters were not saved",
            "parameters" => "The parameters were not changed",
            "parameter" => "A value was dropped",
            "wrapper" => "The saved values",
            "reload" => "The design was not built again",
            "frame" | "connection" => "The server did not understand this page",
            other => other,
        };
        self.toasts
            .add(self.now, Tone::Bad, format!("{what}: {why}"));
    }

    /// What the server lists has arrived there.
    fn confirm(&mut self) {
        let known = &self.messages;
        self.outbox
            .retain(|o| !known.iter().any(|m| m.message.client_id == o.client_id));
    }

    fn new_build(&mut self, b: BuildStatus) {
        let running = matches!(b.state, BuildState::Running { .. });
        // A build that replaces a running one starts from zero; the same one, told again after
        // the connection came back, does not.
        let known = |old: &BuildStatus| {
            old.generation == b.generation && matches!(old.state, BuildState::Running { .. })
        };
        if running && !self.build.as_ref().is_some_and(known) {
            self.build_since = self.now;
        }
        if let BuildState::Running { trigger } = b.state {
            self.tuned = trigger == Trigger::Params;
        }
        self.still_since = self.now;
        self.look.stale = b.stale();
        if self.early.take_if(|e| !e.belongs_to(&b)).is_some() {
            self.view.set_early(None);
        }
        if b.shown.is_none() {
            self.drop_scene();
        }
        // Errors come forward by themselves; warnings wait to be looked at.
        let bad = problems::trouble(&b, &self.who()).is_some_and(|t| !t.mild);
        // Over a model they wait too, unless one is looking at them.
        if !running {
            let over = self.only.on && b.shown.is_some();
            self.problems = bad && (self.problems || !over);
            self.ended = Some(b.clone());
        }
        self.build = Some(b);
    }

    fn who(&self) -> problems::Who {
        let held = self.params.as_ref().map(|p| self.params_panel.pinned(p));
        problems::Who {
            alone: self.alone,
            trying: held.is_some_and(|n| n > 0),
        }
    }

    /// The build that runs is for the values under the finger, or any others of the panel, and has
    /// not run long enough yet to be worth a word: at every step of a slider something would
    /// blink.
    fn calm(&self) -> bool {
        let running = matches!(
            self.build.as_ref().map(|b| &b.state),
            Some(BuildState::Running {
                trigger: Trigger::Params
            })
        );
        running && self.scene.is_some() && self.now - self.build_since < params::CALM
    }

    fn drop_scene(&mut self) {
        if self.scene.is_some() {
            self.date_back();
            self.outlived = false;
            self.draft.keep(&self.selection);
            self.selection.picks.clear();
            // A cut or a measurement of the old design says nothing about the next one.
            self.measure.leave();
            self.measure.clear();
            self.measure.board.home();
            self.section.forget();
            self.clear_stage();
            self.stage.forget();
            self.scene = None;
            self.look.hidden.clear();
            self.look.highlight.clear();
            self.arranged = None;
            self.params_panel.forget();
            self.outgrown = false;
            self.reframe = true;
            self.early = None;
            self.view.set_scene(Arc::new(Scene::default()));
        }
    }

    fn new_scene(&mut self, scene: Arc<Scene>) {
        // The same build again, after the connection came back: nothing changed.
        if self.scene.as_ref().is_some_and(|s| Arc::ptr_eq(s, &scene)) {
            self.outlived = false;
            self.measured_better();
            return;
        }
        if self.scene.as_ref().is_some_and(|s| s.title != scene.title) {
            self.drop_scene();
        }
        self.date_back();
        self.still_since = self.now;
        // Another server may have another design of the same name.
        let outlived = std::mem::take(&mut self.outlived);
        let old = self.scene.take();
        self.draft.keep(&self.selection);
        let cleared = !self.selection.picks.is_empty();
        let measured = !self.measure.is_empty();
        self.selection.picks.clear();
        self.measure.clear();
        self.look.hovered = None;
        self.readout.clear();
        if let Some(old) = &old {
            self.look.hidden = tree::carried(&self.look.hidden, old, &scene);
            self.look.highlight = tree::carried(&self.look.highlight, old, &scene);
            self.section.rebuilt(old, &scene);
            self.measure.board.rebuilt(old, &scene);
            let before = (!outlived).then_some(&**old);
            let mounted = self.stage.rebuilt(before, &scene);
            let what = match (cleared, measured, self.draft.kept.is_empty()) {
                (true, _, false) => " Your message still refers to what you picked before.",
                (true, _, true) => " The selection was cleared.",
                (false, true, _) => " The measurements were cleared.",
                _ => "",
            };
            self.toasts.forget("Build ");
            let back = match mounted {
                true => " The mounting starts again, all parts are in place.",
                false => "",
            };
            // Who drags a slider sees that it is here, and would get one note after the other.
            if !self.tuned || mounted {
                let text = format!("Build {} is here.{what}{back}", scene.generation);
                self.toasts.add(self.now, Tone::Info, text);
            }
        }
        self.tree.set_scene(old.as_deref(), &scene);
        self.colors = palette::node_colors(&scene, self.look.color_by);
        if !scene.title.is_empty() {
            self.title = scene.title.clone();
        }
        self.early = None;
        let whole = self.view.shows_all(&self.look);
        self.view.set_scene(scene.clone());
        self.scene = Some(scene);
        self.visibility();
        self.put_in_place();
        // The camera is the user's. But who makes a part longer wants to see its end.
        self.outgrown |= self.tuned && whole;
        self.stage.tuned |= self.tuned;
        self.fit_outgrown();
        if std::mem::take(&mut self.reframe) {
            self.view.look_from(NamedView::Iso, &[], &self.look);
        }
        if let Some(l) = self.layout.take() {
            self.new_layout(l);
        }
    }

    fn fit_outgrown(&mut self) {
        if self.outgrown && !self.params_panel.dragging() {
            self.outgrown = false;
            if !self.view.shows_all(&self.look) {
                self.view.fit(&[], &self.look);
            }
        }
    }

    /// Hidden nodes changed: hide what is below them, and look where the model now ends.
    fn visibility(&mut self) {
        let Some(scene) = &self.scene else {
            return;
        };
        self.shown = Vec::with_capacity(scene.nodes.len());
        for (i, n) in scene.nodes.iter().enumerate() {
            let above = n.parent.is_none_or(|p| self.shown[p as usize]);
            self.shown
                .push(above && !self.look.hidden.contains(&(i as u32)));
        }
        self.section.measure(scene, &self.shown);
        self.stage.sort_anew();
    }

    /// The agent arranged the view.
    fn new_layout(&mut self, l: Layout) {
        let arrived = |s: &Arc<Scene>| s.generation >= l.generation && !self.outlived;
        let Some(scene) = self.scene.clone().filter(arrived) else {
            self.layout = Some(l);
            return;
        };
        // Node numbers of an older build mean nothing in this one.
        let current = l.generation == scene.generation;
        if self.known_layout(&scene, &l) {
            return;
        }
        if current {
            let known = |v: &[u32]| -> BTreeSet<u32> {
                v.iter()
                    .copied()
                    .filter(|n| (*n as usize) < scene.nodes.len())
                    .collect()
            };
            self.look.hidden = known(&l.hidden);
            self.look.highlight = known(&l.highlight);
        }
        self.look.color_by = l.color_by;
        self.colors = palette::node_colors(&scene, l.color_by);
        self.visibility();
        self.section.set(l.section, &scene, &self.shown);
        self.arranged_apart(&scene, &l, current);
        self.look.section = self.section.plane();
        match l.camera {
            Some(CameraSpec::Exact { camera }) => self.view.set_camera(camera),
            Some(CameraSpec::Named { name, fit }) => {
                let fit = if current { fit } else { vec![] };
                self.view.look_from(name, &fit, &self.look);
            }
            None => {}
        }
        self.toasts
            .add(self.now, Tone::Info, "The agent set the view.");
    }

    /// The server sends the agent's layout again with every build and every connection, for the
    /// nodes its names mean by then. What the user changed since it was new must survive that. So
    /// only what is hidden or marked follows the names, and that only as long as the user has not
    /// taken back any of it.
    fn known_layout(&mut self, scene: &Scene, l: &Layout) -> bool {
        let is_it = |old: &Arranged| old.request == l.request;
        if l.generation != scene.generation {
            return self.arranged.as_ref().is_some_and(is_it);
        }
        let keys = scene.keys();
        let named = |v: &[u32]| -> BTreeSet<String> {
            v.iter()
                .filter_map(|n| keys.get(*n as usize).cloned())
                .collect()
        };
        let new = Arranged {
            request: l.request,
            hidden: named(&l.hidden),
            highlight: named(&l.highlight),
        };
        let Some(old) = self.arranged.replace(new).filter(is_it) else {
            return false;
        };
        for (was, nodes, now) in [
            (&old.hidden, &l.hidden, &mut self.look.hidden),
            (&old.highlight, &l.highlight, &mut self.look.highlight),
        ] {
            let mut left = (0u32..).zip(&keys).filter(|(_, key)| was.contains(*key));
            if left.all(|(n, _)| now.contains(&n)) {
                now.extend(nodes.iter().filter(|n| (**n as usize) < keys.len()));
            }
        }
        self.visibility();
        true
    }

    // ---- the window ----------------------------------------------------------------------

    fn window(&mut self, ui: &mut Ui) {
        if self.link.state == LinkState::Outdated {
            self.outdated(ui);
            return;
        }
        let mut out = Vec::new();
        let window = ui.ctx().content_rect();
        self.slim = window.width() < SLIM;
        self.low = window.height() < LOW;
        self.brief = self.slim || self.fingers && window.width() < BRIEF;
        self.filling &= self.slim && !self.only.on;
        // This frame is laid out for it, whatever turns out to be true of the next one.
        let filled = self.filling;
        self.unsettled = false;
        screen::backspace_is_esc(ui.ctx());
        self.keyboard(ui, &mut out);
        self.sides(ui);
        if self.open_params && self.params.is_some() {
            self.open_params = false;
            self.show_params();
        }
        self.measure.hovered = self.on_label;
        let hovered = if self.only.on {
            self.over_the_model(ui, &mut out)
        } else {
            self.beside_the_model(ui, &mut out)
        };

        // A value that fails on the way to another one must not push the model aside.
        let listed = self.problems && !self.params_panel.dragging();
        let who = self.who();
        let trouble = self
            .build
            .as_ref()
            .filter(|_| listed)
            .and_then(|b| problems::trouble(b, &who));
        let middle = ui.available_rect_before_wrap();
        let t = theme::tokens(ui);
        let list = egui::Frame::new()
            .fill(t.panel)
            .inner_margin(egui::Margin::symmetric(12, 8));
        if self.only.on {
            egui::CentralPanel::default()
                .frame(egui::Frame::new().fill(t.well))
                .show(ui, |ui| self.center(ui, hovered, &mut out));
        } else if filled || self.unsettled {
            // Nothing is left for the model. Not drawn at all it is as it was when it comes back.
        } else if let (Some(p), None) = (&trouble, &self.scene) {
            // Without a model the list is all there is.
            egui::CentralPanel::default()
                .frame(list)
                .show(ui, |ui| problems::show(ui, p, &mut out));
        } else {
            if let Some(p) = &trouble {
                let height = ui.available_height();
                Panel::bottom("problems")
                    .resizable(true)
                    .frame(list)
                    .default_size(height * 0.42)
                    .size_range(90.0..=(height * 0.9).max(91.0))
                    .show(ui, |ui| {
                        ui.set_min_height(ui.available_height());
                        problems::show(ui, p, &mut out);
                    });
            }
            egui::CentralPanel::default()
                .frame(egui::Frame::new().fill(t.well))
                .show(ui, |ui| self.center(ui, hovered, &mut out));
        }
        let (only, room) = (self.only.on, self.room);
        let room = match only {
            true => self.beside_the_steps(ui, room),
            false if filled || self.unsettled => ui.ctx().content_rect(),
            false => self.beside_the_steps(ui, middle),
        };
        if let Some(done) = self.toasts.show(ui, room, self.now, only) {
            self.note_done(done);
        }

        for a in out {
            self.act(ui.ctx(), a);
        }
        self.fit_outgrown();
        for (request, query) in self.measure_queries() {
            let generation = self.scene.as_ref().map_or(0, |s| s.generation);
            self.link.send(&ClientMsg::Query {
                request,
                generation,
                query,
            });
        }
        self.ask_for_the_order(ui.ctx());
        self.refer();
        if ui.memory(|m| m.has_focus(messages::box_id())) {
            self.wrote = self.now;
        }
        self.keys_taken = ui.ctx().text_edit_focused() || ui.ctx().any_popup_open();
    }

    /// The bars and panels around the 3D view; returns the node the pointer is on in the tree.
    fn beside_the_model(&mut self, ui: &mut Ui, out: &mut Vec<Action>) -> Option<u32> {
        let t = theme::tokens(ui);
        Panel::top("status")
            .frame(
                egui::Frame::new()
                    .fill(t.panel)
                    .inner_margin(egui::Margin::symmetric(8, 3)),
            )
            .show(ui, |ui| self.status_bar(ui, out));
        self.banner(ui);
        if self.filling && !self.alone {
            // It keeps its place in egui's count, or the field would be another one and lose the
            // cursor.
            ui.skip_ahead_auto_ids(1);
        } else if !self.alone {
            let folded = self.folded();
            let reshaped = std::mem::replace(&mut self.was_folded, folded) != folded;
            if reshaped {
                // egui gives a panel the height it had. Drawn like that the view would first be
                // too high and then lose a line, and with every message that was written on a
                // phone the model would come a little nearer. So this pass is for the panel alone.
                ui.ctx().request_discard("the conversation comes or goes");
                self.unsettled = ui.ctx().will_discard();
            }
            Panel::bottom("messages")
                .frame(
                    egui::Frame::new()
                        .fill(t.panel)
                        .inner_margin(egui::Margin::symmetric(8, 6)),
                )
                .show(ui, |ui| {
                    let unread = self.unread();
                    self.with_messages(|draft, around, only| match folded {
                        true => {
                            let talk = (&mut only.talk, unread);
                            messages::line(ui, draft, around, talk, false, out);
                        }
                        false => messages::show(ui, draft, around, out),
                    });
                });
            if self.only.talk && !self.low {
                // It comes back in the place of the panel under the model.
                self.only.talk = false;
                self.left.open &= !self.slim;
                self.right.open &= !self.slim;
            }
            if self.talk_in_sight() {
                self.read_all();
            }
        }
        self.look.covered = Default::default();
        if self.slim {
            // With the keyboard of a phone out there is room for the model or for the panel, and
            // who writes about something wants to see it.
            let writing = ui.memory(|m| m.has_focus(messages::box_id()));
            // One frame longer: the tap that ends it is meant for the picture as it was.
            let wrote = std::mem::replace(&mut self.writing, writing);
            if self.low && (writing || wrote) {
                if !writing {
                    ui.ctx().request_repaint();
                }
                // egui counts what is drawn, a panel that is away too. If one were missing, the
                // view would be another one in the frame that ends the writing, and the very tap
                // that ends it would be lost.
                ui.skip_ahead_auto_ids(1);
                return None;
            }
            return self.sheet(ui, out);
        }
        let most = panels::most(ui.available_width());
        let hovered = self.side(At::Left, ui, most, out);
        self.side(At::Right, ui, most, out);
        hovered
    }

    /// Whether there is no room for the conversation unless one asks for it.
    fn folded(&self) -> bool {
        self.low || self.slim && (self.left.open || self.right.open)
    }

    /// The one of the panels that is open, under the model.
    fn sheet(&mut self, ui: &mut Ui, out: &mut Vec<Action>) -> Option<u32> {
        let mut open = self.left.open || self.right.open;
        if open {
            self.sheet = if self.left.open { At::Left } else { At::Right };
        }
        // While it goes away it still shows what it did.
        let at = self.sheet;
        let mut height = self.sheet_height;
        let fill = self.filling;
        let hovered = panels::sheet(ui, &mut open, fill, &mut height, |ui| {
            self.panel(at, ui, out)
        });
        self.sheet_height = height;
        if !open {
            self.left.open = false;
            self.right.open = false;
        }
        // From the next frame on, so that a tap meets what it was meant for. The cards over the
        // model have fields as well, on layers of their own; and one that is scrolled out of sight
        // is still written in.
        let field = ui
            .memory(|m| m.focused())
            .filter(|_| ui.ctx().text_edit_focused());
        let field = field.filter(|id| *id != messages::box_id());
        let field = field.and_then(|id| ui.ctx().read_response(id));
        let here = field.is_some_and(|f| f.layer_id == ui.layer_id());
        let filling = self.low && open && here;
        if filling != self.filling {
            self.filling = filling;
            ui.ctx().request_repaint();
        }
        hovered.flatten()
    }

    /// Say which builds the server must keep, when they are others than before.
    fn refer(&mut self) {
        if self.outlived {
            return;
        }
        let shown = self.scene.iter().map(|s| s.generation);
        let kept = self.draft.kept.iter().map(|p| p.generation);
        let measured = self.draft.measured.iter().map(|a| a.context.generation);
        let refused = self.refused.iter().map(|r| &r.message);
        let sent = self.outbox.iter().chain(refused);
        let sent = sent.flat_map(ViewerMessage::builds);
        // What is selected is of the build on screen.
        let all = shown.chain(kept).chain(measured).chain(sent);
        let builds: BTreeSet<u64> = all.filter(|b| *b > 0).collect();
        let msg = ClientMsg::RefersTo {
            builds: builds.iter().copied().collect(),
        };
        if builds != self.referred && self.link.send(&msg) {
            self.referred = builds;
        }
    }

    fn trouble(&self) -> Option<problems::Trouble<'_>> {
        problems::trouble(self.build.as_ref()?, &self.who())
    }

    fn measure_queries(&mut self) -> Vec<(u64, datum_view_proto::Query)> {
        if self.link.online() && !self.outlived {
            self.measure.queries()
        } else {
            vec![]
        }
    }

    /// Close the side panels when the window gets narrow, open them when it gets wide.
    fn sides(&mut self, ui: &Ui) {
        if self.only.on {
            return;
        }
        // A large phone held sideways is wide enough, but so low that the model would be a
        // stamp between them. Only when the width changes: the keyboard makes a window low too.
        let width = ui.available_width();
        if self.sided == Some((width, self.fingers)) {
            return;
        }
        self.sided = Some((width, self.fingers));
        let narrow = width < NARROW || self.fingers && self.low;
        if self.narrow != Some(narrow) {
            self.narrow = Some(narrow);
            self.left.open = !narrow;
            self.right.open = !narrow;
        }
    }

    fn toggle_left(&mut self) {
        self.left.open = !self.left.open;
        if self.left.open && self.narrow == Some(true) {
            self.right.open = false;
        }
    }

    fn toggle_right(&mut self) {
        self.right.open = !self.right.open;
        if self.right.open && self.narrow == Some(true) {
            self.left.open = false;
        }
    }

    /// By its key: there if it is not, away if it is.
    fn toggle(&mut self, at: At) {
        match at {
            _ if self.only.on => {
                let side = self.at(at);
                side.slide(!side.is_out());
            }
            At::Left => self.toggle_left(),
            At::Right => self.toggle_right(),
        }
    }

    /// Whether the panel can be seen, beside the model or over it.
    fn in_sight(&self, at: At) -> bool {
        let side = match at {
            At::Left => &self.left,
            At::Right => &self.right,
        };
        if self.only.on {
            side.is_out()
        } else {
            side.open
        }
    }

    fn show_params(&mut self) {
        self.tab = Tab::Params;
        if !self.in_sight(At::Left) {
            self.toggle(At::Left);
        }
    }

    /// The panel at one side; returns the node the pointer is on in the tree.
    fn side(&mut self, at: At, ui: &mut Ui, most: f32, out: &mut Vec<Action>) -> Option<u32> {
        // Out of `self` while what is in it is drawn.
        let mut side = std::mem::replace(self.at(at), Side::new(at));
        let hovered = side.show(ui, most, self.only.on, |ui| self.panel(at, ui, out));
        *self.at(at) = side;
        hovered.flatten()
    }

    /// What is in the panel, wherever that lies.
    fn panel(&mut self, at: At, ui: &mut Ui, out: &mut Vec<Action>) -> Option<u32> {
        match at {
            At::Left => {
                ui.take_available_space();
                self.left_panel(ui, out)
            }
            At::Right => {
                let area = egui::ScrollArea::vertical().auto_shrink([false, false]);
                area.show(ui, |ui| self.right_panel(ui, out));
                None
            }
        }
    }

    fn at(&mut self, at: At) -> &mut Side {
        match at {
            At::Left => &mut self.left,
            At::Right => &mut self.right,
        }
    }

    /// What is measured, or everything about what is selected.
    fn right_panel(&mut self, ui: &mut Ui, out: &mut Vec<Action>) {
        match self.scene.as_ref().filter(|s| !s.faces.is_empty()) {
            Some(_) if self.measure.on => {
                let around = self.around_measuring();
                card::title(ui, &self.measure, &around, out);
                let hovered = card::results(ui, &self.measure, &around, out);
                self.measure.hovered = hovered.or(self.measure.hovered);
            }
            Some(s) => {
                let hints = inspector::Hints {
                    alone: self.alone,
                    scrolling: self.scrolling,
                };
                inspector::show(ui, s, &self.selection, &hints, out);
            }
            None => {
                ui.weak(words::keys(ui, "Details of what you click appear here."));
            }
        }
    }

    /// The tree or the parameters; returns the node the pointer is on.
    fn left_panel(&mut self, ui: &mut Ui, out: &mut Vec<Action>) -> Option<u32> {
        if let Some(p) = &self.params {
            let held = self.params_panel.pinned(p);
            ui.horizontal(|ui| {
                ui.selectable_value(&mut self.tab, Tab::Parts, "Parts");
                let name = match held {
                    0 => "Parameters".to_owned(),
                    n => format!("Parameters ({n} set)"),
                };
                ui.selectable_value(&mut self.tab, Tab::Params, name);
            });
            ui.add_space(2.0);
            if self.tab == Tab::Params {
                let build = self.build.as_ref();
                let trigger = build.map(|b| &b.state).and_then(|state| match state {
                    BuildState::Running { trigger } => Some(*trigger),
                    _ => None,
                });
                let ended = self.agent == Some(AgentLink::Ended);
                let around = params::Around {
                    online: self.link.online() && !ended,
                    alone: self.alone,
                    ended,
                    building: (trigger == Some(Trigger::Params)).then_some(self.build_since),
                    failed: held > 0 && self.tuned && build.is_some_and(|b| b.stale()),
                    asked: asked(&self.outbox, &self.messages, self.agent, self.link.online()),
                    now: self.now,
                };
                params::show(ui, &mut self.params_panel, p, &around, out);
                return None;
            }
        }
        let Some(scene) = &self.scene else {
            ui.weak("Parts and the steps that make them appear here.");
            return None;
        };
        let selected: Vec<Marked> = self.selection.picks.iter().map(|p| p.marked()).collect();
        let seen = tree::Seen {
            scene,
            colors: &self.colors,
            color_by: self.look.color_by,
            hidden: &self.look.hidden,
            shown: &self.shown,
            selected: &selected,
            highlight: &self.look.highlight,
        };
        tree::show(ui, &mut self.tree, &seen, out)
    }

    /// Draw what the user writes and what was said.
    fn with_messages(&mut self, show: impl FnOnce(&mut Draft, &messages::Around, &mut ModelOnly)) {
        let around = messages::Around {
            messages: &self.messages,
            outbox: &self.outbox,
            refused: &self.refused,
            selection: &self.selection,
            link: self.agent,
            online: self.link.online(),
            generation: self.scene.as_ref().map(|s| s.generation),
        };
        show(&mut self.draft, &around, &mut self.only);
    }

    fn center(&mut self, ui: &mut Ui, in_tree: Option<u32>, out: &mut Vec<Action>) {
        let rect = ui.max_rect();
        self.view_rect = rect;
        if !self.only.on {
            self.room = rect;
        }
        let before = self.look.hovered;
        if let Some(n) = in_tree {
            self.look.hovered = Some(Marked::Node(n));
        }
        self.look.section = self.section.plane();
        self.look.arrow = self.section.arrow();
        self.look.covered.top = self.covered(ui, self.room.width());
        self.clear_of_the_steps(ui, rect);
        self.arrange(ui);
        (self.look.cube_down, self.look.no_cube) = self.cube(ui);
        self.look.quiet = self.only.on && self.only.quiet;
        self.look_measured();
        if self.scene.as_ref().is_some_and(|s| !s.faces.is_empty()) {
            // Under the view, so that the pointer is the view's alone.
            self.name_view(ui, rect);
            let output = ui
                .scope_builder(egui::UiBuilder::new().max_rect(rect), |ui| {
                    self.view.ui(ui, &self.look)
                })
                .inner;
            self.section.pull(output.pull);
            if output.camera_moved || output.side.is_some() {
                self.camera_is_theirs();
            }
            if let Some(side) = output.side {
                self.measure.board.look_from(side);
            }
            self.on_label = output.label.and_then(|i| self.drawn.get(i).copied());
            self.measure.sees(output.spot);
            self.pointer(ui, in_tree, &output, out);
            if self.look.hovered != before {
                ui.ctx().request_repaint();
            }
            self.floating(ui, self.room, out);
            // The tools may be elsewhere now, and the cube was put where they were.
            if self.cube(ui) != (self.look.cube_down, self.look.no_cube) {
                ui.ctx().request_repaint();
            }
            if self.only.on {
                self.floating_alone(ui, out);
            }
        } else {
            self.section.pull(None);
            if let Some(on_model) = self.on_model() {
                overlay::window_toolbar(ui, self.room, &on_model, out);
            }
        }
        self.notice(ui, rect);
    }

    /// How far down from the upper edge of a view so wide the tools and what hangs below them
    /// reach.
    fn covered(&self, ui: &Ui, view: f32) -> f32 {
        overlay::covered(ui, view, &self.section) + mounting::cards::covered(ui, &self.stage)
    }

    /// Where the steps of the mounting lie over the model: at the side of it if that leaves it half
    /// of the view, else below it. Not by their height, which is another one at every step.
    fn clear_of_the_steps(&mut self, ui: &Ui, view: Rect) {
        self.look.below = 0.0;
        let shown = self.stage.tool == Some(Tool::Mounting);
        let card = overlay::place(ui, mounting::cards::MOUNTING).filter(|_| shown);
        let Some(card) = card.filter(|c| c.intersects(view)) else {
            return;
        };
        if view.right() - card.right() > 0.5 * view.width() {
            let left = &mut self.look.covered.left;
            *left = left.max(card.right() - view.left());
        } else {
            self.look.below = view.bottom() - card.top();
        }
    }

    /// What of `room` the steps of the mounting leave for notes.
    fn beside_the_steps(&self, ui: &Ui, mut room: Rect) -> Rect {
        let shown = self.stage.tool == Some(Tool::Mounting);
        let card = overlay::place(ui, mounting::cards::MOUNTING).filter(|_| shown);
        match card.filter(|c| c.intersects(room)) {
            Some(c) if room.right() - c.right() > 360.0 => room.min.x = c.right(),
            Some(c) => room.max.y = c.top() + 28.0,
            None => {}
        }
        room
    }

    /// How far down the view cube is, to be clear of the tools, and whether there is no room for it.
    fn cube(&self, ui: &Ui) -> (f32, bool) {
        let explode = self.stage.tool == Some(Tool::Explode);
        let down = match overlay::under_the_cube(ui, self.room, &self.section, explode) {
            true => self.look.covered.top,
            false => 0.0,
        };
        let card = match self.stage.tool {
            Some(Tool::Mounting) => Some(mounting::cards::MOUNTING),
            _ => (self.measure.on && !self.in_sight(At::Right)).then_some("measure"),
        };
        (
            down,
            card.is_some_and(|id| overlay::on_the_cube(ui, self.room, down, id)),
        )
    }

    /// What of measuring is in the view: the results, also when the tool is closed, the grid, and
    /// what the pointer looks for.
    fn look_measured(&mut self) {
        let towards = self.view.camera().map(|c| geo::sub(c.eye, c.target));
        let by_hand = self.section.by_hand;
        self.measure.follow(towards, self.look.section, by_hand);
        // A length from place to place says nothing of parts that are elsewhere now.
        let (drawn, dimensions) = match self.scene.as_ref().filter(|_| !self.stage.is_apart()) {
            Some(s) => self.measure.dimensions(s).into_iter().unzip(),
            None => Default::default(),
        };
        self.drawn = drawn;
        self.look.dimensions = dimensions;
        self.look.pointing = self.measure.pointing();
        let grid = self.look.pointing.is_some() || self.measure.board.always;
        self.look.grid = grid.then(|| self.measure.board.grid());
        self.look.selected = match self.measure.on {
            true => self.measure.marked(),
            false => self.selection.picks.iter().map(|p| p.marked()).collect(),
        };
    }

    fn around_measuring(&self) -> card::Around {
        card::Around {
            online: self.link.online(),
            alone: self.alone,
            cut: self.look.section.is_some(),
        }
    }

    /// Tab is the browser's and egui's key for the next control. While a direction can be kept it
    /// is the measuring tool's; called before egui sees it.
    fn take_tab(&mut self, raw: &mut egui::RawInput, writing: bool) {
        let tab = |e: &egui::Event| {
            let plain = |m: &egui::Modifiers| !m.ctrl && !m.command && !m.alt;
            matches!(e, egui::Event::Key { key: Key::Tab, pressed: true, repeat: false, modifiers, .. }
                if plain(modifiers))
        };
        if writing || !raw.events.iter().any(tab) {
            return;
        }
        let Some(scene) = &self.scene else {
            return;
        };
        if self.measure.keep_direction(scene) {
            raw.events
                .retain(|e| !matches!(e, egui::Event::Key { key: Key::Tab, .. }));
        }
    }

    /// The view is a picture; say at least what it shows.
    fn name_view(&self, ui: &Ui, rect: Rect) {
        let Some(scene) = &self.scene else {
            return;
        };
        let r = ui.interact(rect, egui::Id::unique("3D view name"), egui::Sense::hover());
        r.widget_info(|| {
            let parts = scene
                .nodes
                .iter()
                .filter(|n| n.role == datum_view_proto::NodeRole::Part)
                .count();
            egui::WidgetInfo::labeled(
                egui::Role::Image,
                true,
                format!(
                    "3D view of {}, build {}, {}",
                    self.title,
                    scene.generation,
                    words::some(parts, "part")
                ),
            )
        });
    }

    fn pointer(
        &mut self,
        ui: &Ui,
        in_tree: Option<u32>,
        output: &ViewportOutput,
        out: &mut Vec<Action>,
    ) {
        let Some(scene) = self.scene.clone() else {
            return;
        };
        let name = |n: u32| scene.nodes.get(n as usize).map(|n| n.name.as_str());
        if in_tree.is_none() {
            let alt = ui.input(|i| i.modifiers.alt);
            self.look.hovered = output.hover.map(|h| match (self.measure.on, h.snap) {
                (true, Snap::Corner(at)) => Marked::PointOn { node: h.node, at },
                (true, Snap::Edge(e)) => Marked::Edge(e),
                (true, Snap::Face(f)) => Marked::Face(f),
                (false, _) if alt => Marked::Face(h.face),
                (false, _) => Marked::Node(h.node),
            });
        }
        let spot = output.spot.filter(|_| in_tree.is_none());
        self.readout = match output.hover {
            Some(h) => overlay::hover_text(
                name(h.node).unwrap_or("?"),
                scene.part_of(h.node).and_then(name),
                h.point,
            ),
            None => spot.map_or(String::new(), |s| words::point(s.at)),
        };
        if let Some((node, clicked)) = output.early {
            let part = self.early.as_ref().and_then(|e| e.part(node));
            let part = part.unwrap_or("?").to_owned();
            self.readout = format!("{part}    new, can be picked when the build is done");
            if clicked {
                self.toasts.forget(NOT_YET);
                let text = format!(
                    "{NOT_YET} “{part}” is from the build that still runs. It can be picked when \
                     that is done."
                );
                self.toasts.add(self.now, Tone::Info, text);
            }
        }
        let Some(click) = output.click else {
            return;
        };
        if self.measure.on && !self.measure.things {
            let label = click.label.and_then(|i| self.drawn.get(i).copied());
            if let Some(i) = label {
                out.push(Action::Measuring(Act::Select(i)));
                return;
            }
            // "Click a flat face or a bore", says the section: then that is what it is for.
            let cuts = self.section.ask.is_some() && self.measure.board.ask.is_none();
            if cuts && click.hit.is_some_and(|h| self.recut(&scene, &h)) {
                return;
            }
            if let Some(spot) = &click.spot {
                self.measure
                    .point(&scene, spot, click.command, click.double);
            }
            return;
        }
        if self.measure.on {
            if let Some(h) = &click.hit {
                // "Click a flat face or a bore", it says: then that is what the click is for.
                if self.section.ask.is_none() || !self.recut(&scene, h) {
                    self.measure.pick(&scene, measure::target_of(h), h.node);
                }
            }
            return;
        }
        if click.double && self.now - self.recut < CLICK {
            // The first click took away what was under the pointer. It is still meant.
            out.extend(self.selection.picks.last().map(|p| Action::Zoom(p.node)));
            return;
        }
        // The second thing may be clicked from another side: each pick keeps its own view.
        let view = self.view_state();
        self.selection.click(&scene, &click, view);
        // "Move this", click, "so it aligns with that", click: the sentence goes on.
        // Not with a keyboard that covers what one is about to look at.
        if self.now - self.wrote < CLICK && !self.fingers {
            self.draft.focus = true;
        }
        if let Some(h) = &click.hit {
            self.new_subject(click.shift);
            self.recut(&scene, h);
        }
        if let Some(p) = self.selection.picks.last() {
            self.tree.show_node(&scene, p.node);
        }
        if let (true, Some(h)) = (click.double, &click.hit) {
            out.push(Action::Zoom(h.node));
        }
    }

    /// With "Face" chosen a click on another face takes the cut there. Not one on a cut surface:
    /// its part was only just opened there. Whether it did.
    fn recut(&mut self, scene: &Scene, hit: &Hit) -> bool {
        let s = &mut self.section;
        if !s.on || !s.follows || hit.cut || s.is_along(hit.face) {
            return false;
        }
        let camera = self.view.camera();
        let point = Some(hit.point);
        let moved = s.along_face(hit.face, point, camera.as_ref(), scene, &self.shown);
        if moved {
            self.recut = self.now;
        }
        moved
    }

    fn floating(&mut self, ui: &Ui, rect: Rect, out: &mut Vec<Action>) {
        let Some(scene) = self.scene.clone() else {
            return;
        };
        let alone = self.on_model();
        let mut tools = overlay::Tools {
            measuring: self.measure.on,
            grid: self.measure.board.always,
            section: &mut self.section,
            scene: &scene,
            stage: &self.stage,
            color_by: self.look.color_by,
            camera: self.view.camera(),
            scrolling: self.scrolling,
            alone,
        };
        let under = overlay::toolbar(ui, rect, &mut tools, out);
        let around = mounting::cards::Around {
            scene: &scene,
            online: self.link.online(),
            waits: self.order_waits(),
            alone: self.alone,
            now: self.now,
        };
        match self.stage.tool {
            Some(Tool::Explode) => {
                mounting::cards::explode(ui, rect, under, &self.stage, &around, out);
            }
            Some(Tool::Mounting) => {
                let top = self.covered(ui, rect.width());
                mounting::cards::mounting(ui, rect, top, &self.stage, &around, out);
            }
            None => {}
        }
        // The numbers are in the panel on the right; over the model they would hide it.
        if self.measure.on && !self.in_sight(At::Right) {
            let around = self.around_measuring();
            let top = self.covered(ui, rect.width());
            let hovered = card::floating(ui, rect, top, &self.measure, &around, out);
            self.measure.hovered = hovered.or(self.measure.hovered);
        }
        if !self.measure.on && !self.measure.entries.is_empty() && self.stage.tool.is_none() {
            card::kept(ui, rect, &self.measure, out);
        }
        let names: Vec<&str> = self
            .look
            .highlight
            .iter()
            .filter_map(|n| scene.nodes.get(*n as usize))
            .map(|n| n.name.as_str())
            .collect();
        let steps = self.stage.tool == Some(Tool::Mounting);
        if !steps || rect.width() >= SLIM {
            overlay::marks(ui, rect, &names, out);
        }
        let corner = !steps && (!self.measure.on || self.in_sight(At::Right));
        if !self.readout.is_empty() && corner {
            overlay::readout(ui, rect, &self.readout);
        }
    }

    fn keyboard(&mut self, ui: &Ui, out: &mut Vec<Action>) {
        // egui has taken the cursor out of the line. Over the model the line goes with it.
        if self.only.typing && ui.input(|i| i.key_pressed(Key::Escape)) {
            self.write_to_agent(false);
        }
        // While the arrow of the cut is held, Esc is the arrow's and no key may move the view.
        if self.keys_taken || ui.ctx().text_edit_focused() || self.section.held() {
            return;
        }
        // By the character, not the key: on many keyboards "/" is Shift and 7.
        let slash = ui.input_mut(|i| {
            let n = i.events.len();
            i.events
                .retain(|e| !matches!(e, egui::Event::Text(t) if t == "/"));
            i.events.len() != n
        });
        if slash && !self.alone {
            self.write_to_agent(true);
            return;
        }
        let pressed_with = |keys, k| ui.input(|i| i.modifiers == keys && i.key_pressed(k));
        let pressed = |k| pressed_with(Modifiers::NONE, k);
        if pressed(Key::Escape) {
            self.step_back();
        }
        if pressed_with(Modifiers::SHIFT, Key::F) {
            screen::toggle(ui.ctx());
        }
        if pressed(Key::O) {
            out.push(Action::ModelOnly(!self.only.on));
        }
        for (key, at) in [(Key::P, At::Left), (Key::D, At::Right)] {
            if pressed(key) {
                self.toggle(at);
            }
        }
        if self.scene.is_none() {
            return;
        }
        if pressed(Key::M) {
            out.push(Action::Measure(!self.measure.on));
        }
        if self.measure.on && !self.measure.things {
            if pressed(Key::C) {
                out.push(Action::Measuring(Act::Path));
            }
            if pressed(Key::A) {
                out.push(Action::Measuring(Act::Angle));
            }
            let path = self.measure.shape == crate::viewport::Shape::Path;
            if path && pressed(Key::Enter) && ui.memory(|m| m.focused().is_none()) {
                out.push(Action::Measuring(Act::Path));
            }
        }
        if pressed(Key::S) {
            out.push(Action::Section(!self.section.on));
        }
        for (key, tool) in [(Key::E, Tool::Explode), (Key::B, Tool::Mounting)] {
            if pressed(key) {
                out.push(self.stage.press(tool).1);
            }
        }
        // Who walks through the controls with the keyboard presses and moves them with these.
        if ui.memory(|m| m.focused().is_none()) {
            let keys = [Key::Space, Key::ArrowLeft, Key::ArrowRight];
            let key = keys.into_iter().find(|k| pressed(*k));
            let act = key.and_then(|k| self.stage.key(self.scene.as_ref()?, k));
            out.extend(act.map(Action::Stage));
        }
        if pressed(Key::F) {
            out.push(Action::Fit);
        }
        let digits = [
            Key::Num1,
            Key::Num2,
            Key::Num3,
            Key::Num4,
            Key::Num5,
            Key::Num6,
            Key::Num7,
        ];
        for (key, (view, _)) in digits.into_iter().zip(overlay::VIEWS) {
            if pressed(key) {
                out.push(Action::Look(view));
            }
        }
    }

    /// Undo the latest small thing: what Esc and Backspace do.
    fn step_back(&mut self) {
        if self.measure.on {
            self.measure.act(&Act::Back);
        } else if let Some(s) = self
            .scene
            .as_ref()
            .filter(|_| !self.selection.picks.is_empty())
        {
            self.selection.up(s);
        } else if self.only.on {
            // What lies over the model, but for what is pinned there.
            self.write_to_agent(false);
            for side in [&mut self.left, &mut self.right] {
                if !side.pinned {
                    side.slide(false);
                }
            }
        }
    }

    // ---- carrying it out -----------------------------------------------------------------

    fn act(&mut self, ctx: &egui::Context, action: Action) {
        ctx.request_repaint();
        let Some(scene) = self.scene.clone() else {
            self.act_on_session(ctx, action);
            return;
        };
        let theirs = matches!(
            action,
            Action::Zoom(_) | Action::Fit | Action::Look(_) | Action::Perspective(_)
        );
        if theirs {
            self.camera_is_theirs();
        }
        match action {
            // By key: the buttons are off then.
            Action::Measure(true) | Action::Section(true) if self.stage.blocks().is_some() => {
                let why = self.stage.blocks().unwrap_or_default();
                self.toasts.add(self.now, Tone::Info, format!("{why}."));
            }
            Action::Stage(act) => self.act_on_stage(&scene, act),
            Action::Pick { node, .. } if self.measure.on && self.measure.things => {
                self.measure.pick(&scene, Target::Node { node }, node);
            }
            Action::Pick { node, add } => {
                let view = Some(self.view_state());
                if let Some(p) = Pick::node(&scene, node, None, view) {
                    self.selection.put(p, add);
                    self.new_subject(add);
                }
            }
            Action::UpTo(node) => {
                self.selection.up_to(&scene, node);
                self.tree.show_node(&scene, node);
            }
            Action::OnlyFace => self.selection.only_face(&scene),
            Action::Unpick(i) => {
                if i < self.selection.picks.len() {
                    self.selection.picks.remove(i);
                }
            }
            Action::Hide(node, hide) => self.hide(node, hide),
            Action::ToggleHide(node) => self.hide(node, !self.look.hidden.contains(&node)),
            Action::Only(node) => self.only(&scene, node),
            Action::ShowAll => {
                self.look.hidden.clear();
                self.visibility();
            }
            Action::Zoom(node) => self.view.fit(&[node], &self.look),
            Action::Fit => self.view.fit(&[], &self.look),
            Action::Look(view) => {
                self.measure.board.look_from(view);
                self.view.look_from(view, &[], &self.look);
            }
            Action::Perspective(on) => {
                if let Some(c) = self.view.camera() {
                    let whole = self.view.shows_all(&self.look);
                    self.view.set_camera(datum_view_proto::Camera {
                        perspective: on,
                        ..c
                    });
                    // What is near gets larger, and may grow out of the picture.
                    if whole && !self.view.shows_all(&self.look) {
                        self.view.fit(&[], &self.look);
                    }
                }
            }
            Action::Colors(by) => {
                self.look.color_by = by;
                self.colors = palette::node_colors(&scene, by);
            }
            Action::Measure(true) => {
                self.clear_stage();
                self.measure.enter();
                self.look.hovered = None;
            }
            Action::Measure(false) => self.measure.leave(),
            Action::ClearMeasures => self.measure.clear(),
            Action::Unmeasure(i) => self.measure.remove(i),
            Action::Measuring(Act::Attach(i)) => {
                let entry = self.measure.entries.get(i).map(Entry::id);
                if let Some(m) = self.measure.context(&scene, i) {
                    // Seen from somewhere else it is still the same.
                    let is_it = |old: &Attached| {
                        let same = MeasureContext {
                            view: None,
                            ..old.context.clone()
                        };
                        old.entry == entry || same == m
                    };
                    if !self.draft.measured.iter().any(is_it) {
                        let view = Some(self.view_state());
                        let context = MeasureContext { view, ..m };
                        self.draft.measured.push(Attached { context, entry });
                    }
                    // The words that belong to it come next.
                    match self.only.on {
                        true => self.write_to_agent(true),
                        false => self.draft.focus = true,
                    }
                }
            }
            Action::Measuring(act) => self.measure.act(&act),
            Action::Section(true) => {
                self.clear_stage();
                self.section.open();
                if self.section.plane().is_none() {
                    self.cut_across(self.section.along, &scene);
                }
                self.section.measure(&scene, &self.shown);
            }
            Action::Section(false) => self.section.close(),
            Action::CutAcross(along) => self.cut_across(along, &scene),
            Action::CutFace => {
                let face = (self.selection.picks.last()).and_then(|p| Some((p.face?, p.point)));
                let camera = self.view.camera();
                self.section
                    .choose_face(face, camera.as_ref(), &scene, &self.shown);
            }
            Action::Unmark => self.look.highlight.clear(),
            other => self.act_on_session(ctx, other),
        }
    }

    /// What needs no model.
    fn act_on_session(&mut self, ctx: &egui::Context, action: Action) {
        match action {
            Action::Copy(text) => {
                ctx.copy_text(text);
                self.toasts.add(self.now, Tone::Good, "Copied.");
            }
            Action::Send => self.send_message(),
            Action::Correct(i) => {
                if i < self.refused.len() && self.draft.is_free() {
                    let refused = self.refused.remove(i);
                    self.take_back(refused.message);
                    self.draft.focus = true;
                }
            }
            Action::Reload => {
                self.link.send(&ClientMsg::Reload);
            }
            Action::SetParams { pins, live, edited } => {
                let edited = Some(edited);
                self.link.send(&ClientMsg::SetParams { pins, live, edited });
            }
            Action::SendParams(values) => {
                let note = self.sent_note();
                if self.send(String::new(), vec![], vec![], values) && self.only.on {
                    self.toasts.add(self.now, Tone::Good, note);
                }
            }
            Action::ResetParams => {
                self.link.send(&ClientMsg::ResetParams);
            }
            Action::SaveParams => {
                self.link.send(&ClientMsg::SaveParams);
            }
            Action::ShowProblems(on) => self.problems = on,
            Action::ModelOnly(on) => self.model_only(on),
            Action::Write(on) => self.write_to_agent(on),
            Action::Show(at) => {
                if !self.in_sight(at) {
                    self.toggle(at);
                }
            }
            Action::Scrolling(how) => self.scroll_with(how),
            _ => {}
        }
    }

    fn cut_across(&mut self, along: Along, scene: &Scene) {
        let selected = self.selection.picks.last().map(|p| p.node);
        let about = selected.and_then(|n| Some((n, scene.nodes.get(n as usize)?.bbox.as_ref()?)));
        self.section.across_axis(along, about, scene, &self.shown);
        self.open_cut();
    }

    /// The user just chose a cut: let them see into it.
    fn open_cut(&mut self) {
        if let Some(c) = self.view.camera() {
            self.section.open_towards(geo::sub(c.eye, c.target));
        }
    }

    /// Something was selected afresh: what an older build had to do with the message is over.
    fn new_subject(&mut self, add: bool) {
        if !add {
            self.draft.kept.clear();
        }
    }

    fn hide(&mut self, node: u32, hide: bool) {
        if hide {
            self.look.hidden.insert(node);
        } else {
            self.look.hidden.remove(&node);
        }
        self.visibility();
    }

    /// Hide everything that is not `node`, above it or below it.
    fn only(&mut self, scene: &Scene, node: u32) {
        let path: BTreeSet<u32> = scene.path(node).into_iter().collect();
        self.look.hidden = scene
            .nodes
            .iter()
            .enumerate()
            .filter(|(i, n)| {
                let beside = n.parent.is_none_or(|p| path.contains(&p) && p != node);
                beside && !path.contains(&(*i as u32))
            })
            .map(|(i, _)| i as u32)
            .collect();
        self.visibility();
    }

    fn view_state(&self) -> ViewState {
        let name = |n: &u32| {
            let s = self.scene.as_ref()?;
            Some(s.nodes.get(*n as usize)?.name.clone())
        };
        // Without a model the view was never laid out.
        let size = match self.view_rect.is_positive() {
            true => self.view_rect.size(),
            false => egui::Vec2::ZERO,
        };
        ViewState {
            generation: self.scene.as_ref().map_or(0, |s| s.generation),
            camera: self.view.camera(),
            size: [size.x.into(), size.y.into()],
            hidden: self.look.hidden.iter().filter_map(name).collect(),
            hidden_nodes: self.look.hidden.iter().copied().collect(),
            section: self.section.plane(),
            color_by: self.look.color_by,
            apart: self.stage.seen(),
        }
    }

    fn send_message(&mut self) {
        let text = self.draft.text.trim().to_owned();
        if text.is_empty() {
            return;
        }
        self.date_back();
        let picks = self.draft.picks(&self.selection);
        let measured = self.draft.measured.iter().map(|a| a.context.clone());
        if self.send(text, picks, measured.collect(), Vec::new()) {
            self.draft.text.clear();
            self.draft.kept.clear();
            self.draft.measured.clear();
            self.draft.focus = !self.only.on && !self.fingers;
            if self.only.on {
                self.only.line = false;
                self.toasts.add(self.now, Tone::Good, self.sent_note());
            }
        }
    }

    /// Whether it went out.
    fn send(
        &mut self,
        text: String,
        picks: Vec<PickContext>,
        measurements: Vec<MeasureContext>,
        parameters: Vec<ParamChange>,
    ) -> bool {
        self.sent += 1;
        let msg = ViewerMessage {
            client_id: format!("{}-{}", self.instance, self.sent),
            text,
            picks,
            measurements,
            parameters,
            view: match self.outlived {
                true => ViewState::default(),
                false => self.view_state(),
            },
        };
        // The server would not say which message it was that it could not read.
        self.toasts.forget(TOO_LARGE);
        let frame = ClientMsg::Send(msg.clone());
        let size = serde_json::to_string(&frame).map_or(0, |text| text.len());
        if size > MAX_CLIENT_FRAME {
            let [size, most] = [size, MAX_CLIENT_FRAME].map(|n| words::count(n as u64));
            let text = format!(
                "{TOO_LARGE}: with all it is about it has {size} bytes, at most {most} can be \
                 sent. Take some of the selected things or measurements out of it."
            );
            self.toasts.add(self.now, Tone::Bad, text);
            return false;
        }
        let gone = self.link.send(&frame);
        if gone {
            self.outbox.push(msg);
        }
        gone
    }
}

/// The last message with values from the parameter panel, on its way or there.
fn asked<'a>(
    outbox: &'a [ViewerMessage],
    messages: &'a [MessageRecord],
    link: Option<AgentLink>,
    online: bool,
) -> Option<params::Asked<'a>> {
    let on_its_way = outbox.iter().rev().map(|m| params::Asked {
        values: &m.parameters,
        state: messages::outbox_state(online),
        answered: false,
    });
    let there = messages.iter().rev().map(|m| params::Asked {
        values: &m.message.parameters,
        state: words::message_state(m.state, link),
        answered: m.state == datum_view_proto::MessageState::Answered,
    });
    on_its_way.chain(there).find(|a| !a.values.is_empty())
}

/// The server whose build this was clicked on is gone. What the user saw stays true, the numbers
/// would be taken for those of the new server's builds.
fn of_earlier_session(p: &mut PickContext) {
    p.generation = 0;
    p.node = 0;
    p.face_index = None;
    p.view = None;
}

fn measured_earlier(m: &mut MeasureContext) {
    m.generation = 0;
    m.view = None;
    let on = m.ends.iter_mut().filter_map(|e| e.on.as_mut());
    on.for_each(of_earlier_session);
}

#[cfg(target_arch = "wasm32")]
fn clock() -> Clock {
    Box::new(|_| eframe::web::now_sec())
}

#[cfg(not(target_arch = "wasm32"))]
fn clock() -> Clock {
    let start = std::time::Instant::now();
    Box::new(move |_| start.elapsed().as_secs_f64())
}

/// Different for every page load, or the server would take a new message for a repeat.
#[cfg(target_arch = "wasm32")]
fn instance() -> String {
    format!(
        "{:x}{:x}",
        js_sys::Date::now() as u64,
        (js_sys::Math::random() * 1e15) as u64
    )
}

#[cfg(not(target_arch = "wasm32"))]
fn instance() -> String {
    let t = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .unwrap_or_default();
    format!("{:x}{:x}", t.as_nanos(), std::process::id())
}

impl eframe::App for ViewerApp {
    // Also runs while the window is hidden, so messages do not pile up.
    fn logic(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        self.listen(ctx);
    }

    fn raw_input_hook(&mut self, ctx: &egui::Context, raw: &mut egui::RawInput) {
        // Whoever walks through the controls with the keyboard goes on doing so.
        let writing = ctx.memory(|m| m.focused().is_some());
        self.take_tab(raw, writing);
    }

    fn ui(&mut self, ui: &mut Ui, frame: &mut eframe::Frame) {
        self.window(ui);
        // At once: a tab can be closed at any time. But a panel is pulled through many widths.
        let now = self.habits();
        if now == self.remembered || ui.input(|i| i.pointer.any_down()) {
            return;
        }
        for ((name, new), old) in HABITS.iter().zip(&now).zip(&self.remembered) {
            if new != old {
                remember::set(frame, name, new);
            }
        }
        self.remembered = now;
    }
}
