//! How the parts stand: pulled apart, or put together step by step.
//!
//! ```text
//! Scene::assemblies ─► Explosion ◄─ Mountings ◄─ Search ◄── Query::Mounting ──► server
//!                          │            │
//!            amount ─► Explode      Mounting ◄─ Player
//!                          └─────┬──────┘
//!                           Arrangement ──► 3D view, and `ViewState::apart`
//! ```
//!
//! Where everything goes is worked out in `datum_view_proto::mounting`. Here is only which of it is
//! shown: what the user or the agent asked for, the glide from there to there, and the time.

pub mod cards;
mod player;
mod search;

use datum_view_proto::{
    pose_at, ApartSpec, ApartWhy, Arrangement, BuildState, Camera, CameraSpec, Explode, Explosion,
    Layout, Mounting, Scene, Standing, Trigger, Units,
};
use egui::{Key, Ui};

use self::player::{eased, Player};
use self::search::Search;
use super::toasts::Tone;
use super::{overlay, Action, ViewerApp};

/// So many seconds the parts take to where they belong, when that is suddenly elsewhere.
const GLIDE: f64 = 0.6;

/// A frame counts for no more seconds than that, unless it was ordered for later: a tab that comes
/// back after minutes goes on where it was.
const FRAME: f64 = 0.25;

/// A build with values that somebody tries, on this page or on another one, is mostly on the way to
/// the next. After so many seconds it is not.
const STANDS: f64 = 1.0;

/// The cards about how the parts stand. One at a time, and none while something is measured or
/// cut.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Tool {
    Explode,
    Mounting,
}

/// What the question for the mounting order waits for. The search takes longer than a build, so it is
/// not for one that is about to be replaced.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Waits {
    Connection,
    Build,
    /// Somebody is trying values.
    Values,
}

/// Something the user asked for.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Act {
    Open(Tool),
    Close,
    /// So far apart, from 0 to 1.
    Amount(f64),
    By(Units),
    /// Show the steps of this one of the scene's assemblies.
    Assembly(usize),
    Play,
    Pause,
    Back,
    /// Show this step, and wait.
    Show(usize),
    /// Show the list of all steps, or put it away.
    List(bool),
}

#[derive(Default)]
pub struct Stage {
    pub tool: Option<Tool>,
    pub search: Search,
    pub explode: Explode,
    /// Kept while the slider moves: only finding the places is work, not moving there.
    explosion: Option<Explosion>,
    /// Which of the scene's assemblies is mounted.
    pub assembly: usize,
    pub player: Player,
    /// The step the agent wants to show as soon as there is one.
    wanted: Option<usize>,
    /// The list of all steps, as the user wants it. Else it is there where there is room.
    pub list: Option<bool>,

    /// As everything stands in the 3D view.
    now: Arrangement,
    /// And what that shows. It outlives the card until the parts are back in their places.
    why: Option<ApartWhy>,
    /// From where the parts glide, and for how long they do already.
    glide: Option<(Arrangement, f64)>,
    /// They may belong elsewhere than they are.
    moved: bool,
    /// They were just sent somewhere, and before that all of them were in the picture.
    whole: Option<bool>,
    /// The picture was made to hold the ways of all steps.
    roomy: bool,
    /// Where the camera was before it made room for them, as long as the user has not moved it.
    camera: Option<Camera>,
    /// Values were tried since then, and the model may be larger now.
    pub tuned: bool,
    /// egui's time in the last frame, and for how much later the next one was ordered.
    time: f64,
    ordered: f64,
}

/// Why a scene has nothing to take apart.
pub fn single(scene: &Scene) -> Option<&'static str> {
    if !scene.assemblies.is_empty() {
        return None;
    }
    Some(match scene.bodies().nth(1) {
        None => "There is one part only, nothing to take apart",
        Some(_) => {
            "The parts are not put together to an assembly, so there is nothing to take apart"
        }
    })
}

/// Whether the source makes groups that can be moved apart.
fn grouped(scene: &Scene) -> bool {
    scene.assemblies.iter().any(|a| !a.groups.is_empty())
}

impl Stage {
    /// What is known of the mounting of the chosen assembly.
    pub fn mounting(&self, scene: &Scene) -> Option<&Mounting> {
        let own = scene.assemblies.get(self.assembly)?;
        self.search.known()?.of(own.node)
    }

    /// Parts are away from their places, or not there yet.
    pub fn is_apart(&self) -> bool {
        self.now.displaces() || !self.now.hidden.is_empty()
    }

    /// Why nothing can be measured or cut now.
    pub fn blocks(&self) -> Option<&'static str> {
        // While the steps play all parts are in place only for a moment.
        let apart = self.now.displaces() || self.player.runs();
        let tool = self.tool.filter(|_| apart)?;
        Some(match tool {
            Tool::Explode => "Not while the parts are pulled apart. Close Explode first",
            Tool::Mounting => "Not while parts are on their way in. Wait for the end of the step, or close Mounting",
        })
    }

    /// What the button of a card is: whether it is pressed, and what pressing it does.
    pub fn press(&self, tool: Tool) -> (bool, Action) {
        let on = self.tool == Some(tool);
        let act = if on { Act::Close } else { Act::Open(tool) };
        (on, Action::Stage(act))
    }

    /// What a key does while the steps are there.
    pub fn key(&self, scene: &Scene, key: Key) -> Option<Act> {
        let steps = &self.mounting(scene)?.steps;
        if self.tool != Some(Tool::Mounting) || steps.is_empty() {
            return None;
        }
        use Key::{ArrowLeft, ArrowRight, Space};
        match key {
            Space if self.player.runs() => Some(Act::Pause),
            Space => Some(Act::Play),
            ArrowLeft => Some(Act::Back),
            ArrowRight => self.player.next(steps).map(Act::Show),
            _ => None,
        }
    }

    /// What a message says of the way the user sees the parts.
    pub fn seen(&self) -> Option<Box<datum_view_proto::Apart>> {
        Some(Box::new(datum_view_proto::Apart {
            why: self.why.clone()?,
            arrangement: self.now.clone(),
        }))
    }

    /// The parts belong elsewhere from now on, and glide there.
    fn send(&mut self) {
        self.glide = Some((self.now.clone(), 0.0));
        self.moved = true;
    }

    /// The parts belong elsewhere from now on, and are there at once.
    fn put(&mut self) {
        self.glide = None;
        self.moved = true;
    }

    /// Other parts are shown, or other ways are known.
    pub fn sort_anew(&mut self) {
        self.explosion = None;
        if self.tool == Some(Tool::Explode) {
            self.send();
        }
    }

    /// Another build is here, whose nodes have other numbers; `before` it was this one, if both are
    /// of one design. Whether a mounting was being shown, which is over with that.
    pub fn rebuilt(&mut self, before: Option<&Scene>, scene: &Scene) -> bool {
        let shown = self.player.begun();
        self.search.renew(before, scene);
        self.explosion = None;
        self.player = Player::default();
        self.roomy = false;
        self.wanted = None;
        self.now = Arrangement::default();
        self.why = None;
        self.put();
        if self.assembly >= scene.assemblies.len() {
            self.assembly = 0;
        }
        if single(scene).is_some() {
            self.tool = None;
        }
        self.by_what_there_is(scene);
        shown
    }

    /// Another design comes, which may have neither this assembly nor groups.
    pub fn forget(&mut self) {
        self.search.forget();
        self.assembly = 0;
        self.explode = Explode::default();
    }

    fn by_what_there_is(&mut self, scene: &Scene) {
        if !grouped(scene) {
            self.explode.by = Units::Parts;
        }
    }

    /// Where everything belongs, and what one sees then.
    fn target(&mut self, scene: &Scene, shown: &[bool]) -> (Arrangement, Option<ApartWhy>) {
        let nothing = (Arrangement::default(), None);
        match self.tool {
            Some(Tool::Explode) => {
                let explode = self.explode;
                let e = self.explosion(scene, shown);
                let why = ApartWhy::Explode {
                    explode,
                    standing: e.standing,
                };
                (e.at(explode.amount), Some(why))
            }
            Some(Tool::Mounting) => {
                let Some(m) = self.mounting(scene) else {
                    return nothing;
                };
                let Some((step, done)) = self.player.at(&m.steps) else {
                    return nothing;
                };
                let why = ApartWhy::Step {
                    assembly: m.assembly,
                    step: step as u32,
                    of: m.steps.len() as u32,
                    done,
                    text: m.steps[step].text.clone(),
                };
                (pose_at(scene, m, step, done), Some(why))
            }
            None => nothing,
        }
    }

    fn explosion(&mut self, scene: &Scene, shown: &[bool]) -> &Explosion {
        self.explosion.get_or_insert_with(|| {
            let shown = |n: u32| shown.get(n as usize) == Some(&true);
            let ways = self.search.ways();
            let mut all = Explosion::new(scene, ways, self.explode.by, 1.0, &shown);
            if self.search.is_earlier() {
                all.standing = Standing::Earlier;
            }
            all
        })
    }

    /// How everything stands now, on its way to where it belongs.
    fn arrange(&mut self, scene: &Scene, shown: &[bool]) -> &Arrangement {
        self.moved = false;
        let (mut next, why) = self.target(scene, shown);
        if let Some((from, t)) = &self.glide {
            next = from.toward(&next, eased(t / GLIDE));
            if *t >= GLIDE {
                self.glide = None;
            }
        }
        let old = self.why.take().filter(|_| self.glide.is_some());
        let shows = |w: &ApartWhy| matches!(w, ApartWhy::Step { .. }) || next != Default::default();
        self.why = why.or(old).filter(shows);
        self.now = next;
        &self.now
    }

    /// How many seconds have passed since the last frame.
    fn passed(&mut self, time: f64) -> f64 {
        let since = time - std::mem::replace(&mut self.time, time);
        since.clamp(0.0, FRAME.max(self.ordered + FRAME))
    }

    /// The time goes on. In how many seconds something is elsewhere again, if ever.
    fn go_on(&mut self, scene: &Scene, time: f64) -> Option<f64> {
        let seconds = self.passed(time);
        if let Some((_, t)) = &mut self.glide {
            *t += seconds;
            self.moved = true;
        }
        let mut player = std::mem::take(&mut self.player);
        let steps = self.mounting(scene).map_or(&[][..], |m| &m.steps);
        let goes = !steps.is_empty() && player.go_on(seconds, steps);
        let due = player.due(steps);
        self.player = player;
        self.moved |= goes;
        let gliding = self.glide.as_ref().is_some_and(|(_, t)| *t < GLIDE);
        let next = if gliding { Some(0.0) } else { due };
        self.ordered = next.unwrap_or(0.0);
        next
    }

    /// Carry out what is about the steps alone.
    fn play(&mut self, scene: &Scene, act: Act) {
        let mut player = std::mem::take(&mut self.player);
        let begun = player.begun();
        if let Some(m) = self.mounting(scene).filter(|m| !m.steps.is_empty()) {
            match act {
                Act::Play => player.play(&m.steps),
                Act::Pause => player.pause(),
                Act::Back => player.back(&m.steps),
                Act::Show(step) => player.show(step, &m.steps),
                _ => {}
            }
        }
        // The first step takes nearly everything away: that is nothing to glide to.
        if begun != player.begun() {
            self.put();
        }
        self.moved = true;
        self.wanted = None;
        self.player = player;
    }

    /// The steps are known: go to the one the agent wants to show.
    fn show_wanted(&mut self, scene: &Scene) {
        let Some(step) = self.wanted else {
            return;
        };
        let mut player = std::mem::take(&mut self.player);
        if let Some(m) = self.mounting(scene) {
            player.end_of(step, &m.steps);
            self.wanted = None;
            self.put();
        }
        self.player = player;
    }
}

impl ViewerApp {
    /// Once in every frame, before the 3D view is drawn: everything goes where it belongs by now.
    pub(super) fn arrange(&mut self, ui: &Ui) {
        let Some(scene) = self.scene.clone() else {
            return;
        };
        let time = ui.input(|i| i.time);
        match self.stage.go_on(&scene, time) {
            Some(0.0) => ui.ctx().request_repaint(),
            Some(later) => ui.ctx().request_repaint_after_secs(later as f32),
            None => {}
        }
        // Until the step is known, and what the card covers.
        let waits = self.stage.tool == Some(Tool::Mounting)
            && (self.stage.wanted.is_some() || overlay::place(ui, cards::MOUNTING).is_none());
        if !waits && self.stage.whole.take() == Some(true) {
            self.make_room(&scene);
        }
        if self.stage.moved {
            self.view
                .set_arrangement(self.stage.arrange(&scene, &self.shown));
        }
    }

    /// Everything was in the picture. See to it that it still is where it goes now.
    fn make_room(&mut self, scene: &Scene) {
        let stage = &mut self.stage;
        let all = match stage.tool {
            // Nothing goes anywhere yet.
            Some(Tool::Mounting) if !stage.player.begun() => return,
            // The ways of all steps, and not only of this one. A single one the agent shows.
            Some(Tool::Mounting) if stage.roomy => match stage.mounting(scene) {
                Some(m) => m.beginnings(),
                None => return,
            },
            Some(_) => stage.target(scene, &self.shown).0,
            None => return,
        };
        self.view.set_arrangement(&all);
        if !self.view.shows_clear(&self.look) {
            if self.stage.camera.is_none() {
                self.stage.camera = self.view.heads_for();
                self.stage.tuned = false;
            }
            self.view.fit(&[], &self.look);
        }
        self.view.set_arrangement(&self.stage.now);
    }

    /// The parts are about to go somewhere.
    fn before_they_go(&mut self) {
        let whole = self.view.shows_all(&self.look);
        self.stage.whole.get_or_insert(whole);
    }

    pub(super) fn act_on_stage(&mut self, scene: &Scene, act: Act) {
        match act {
            Act::Open(tool) => self.open_stage(scene, tool),
            Act::Close => self.close_stage(),
            Act::Amount(amount) => {
                self.stage.explode.amount = share(amount);
                self.stage.moved = true;
            }
            Act::By(by) => {
                self.before_they_go();
                self.stage.explode.by = by;
                self.stage.by_what_there_is(scene);
                self.stage.sort_anew();
            }
            Act::Assembly(i) => {
                self.stage.assembly = i.min(scene.assemblies.len().saturating_sub(1));
                self.stage.player = Player::default();
                self.stage.roomy = false;
                self.stage.wanted = None;
                self.stage.put();
            }
            Act::List(on) => self.stage.list = Some(on),
            Act::Play | Act::Pause | Act::Back | Act::Show(_) => {
                if !std::mem::replace(&mut self.stage.roomy, true) {
                    self.before_they_go();
                }
                self.stage.play(scene, act);
            }
        }
    }

    fn open_stage(&mut self, scene: &Scene, tool: Tool) {
        // By key: the buttons are off then.
        if let Some(why) = single(scene) {
            self.toasts.add(self.now, Tone::Info, format!("{why}."));
            return;
        }
        if self.stage.tool == Some(tool) {
            return;
        }
        // As it is with the room that was made for the other card, which goes with that one.
        self.before_they_go();
        if self.stage.camera.is_some() {
            self.camera_back();
            self.stage.camera = self.view.heads_for();
        }
        self.measure.leave();
        self.section.close();
        let stage = &mut self.stage;
        stage.tool = Some(tool);
        stage.player = Player::default();
        stage.roomy = false;
        stage.wanted = None;
        stage.explosion = None;
        stage.explode.amount = 1.0;
        stage.send();
    }

    /// Everything goes back to its place, and so does the camera if it was only out of the way.
    pub(super) fn close_stage(&mut self) {
        let stage = &mut self.stage;
        if stage.tool.take().is_none() {
            return;
        }
        stage.player = Player::default();
        stage.wanted = None;
        stage.whole = None;
        stage.explosion = None;
        stage.send();
        self.camera_back();
    }

    /// The camera goes back to where it was before it made room for the parts. What has outgrown
    /// that since is fitted, as it is without a card.
    fn camera_back(&mut self) {
        let Some(camera) = self.stage.camera.take() else {
            return;
        };
        self.view.set_camera(camera);
        if std::mem::take(&mut self.stage.tuned) {
            self.outgrown = true;
            self.view.set_arrangement(&Arrangement::default());
            self.fit_outgrown();
            self.view.set_arrangement(&self.stage.now);
        }
    }

    /// The same, but at once: somebody is about to measure or to cut.
    pub(super) fn clear_stage(&mut self) {
        self.close_stage();
        self.stage.put();
        self.put_in_place();
    }

    /// Everything is where it belongs, without a glide.
    pub(super) fn put_in_place(&mut self) {
        if let Some(scene) = &self.scene {
            self.stage.glide = None;
            self.view
                .set_arrangement(self.stage.arrange(scene, &self.shown));
        }
    }

    /// The user looks from somewhere else now, and wants to stay there.
    pub(super) fn camera_is_theirs(&mut self) {
        self.stage.camera = None;
        self.stage.whole = None;
    }

    /// The agent arranged the view. `current`: its node numbers are those of this scene.
    pub(super) fn arranged_apart(&mut self, scene: &Scene, layout: &Layout, current: bool) {
        self.apart_as(scene, layout.apart, current);
        match &layout.camera {
            None => {}
            // All that is shown is to be in the picture. The card was not there when that was
            // framed.
            Some(CameraSpec::Named { fit, .. }) if fit.is_empty() && self.stage.tool.is_some() => {
                self.stage.camera = None;
                self.stage.whole = Some(true);
            }
            // Where the agent looks from is not to be corrected.
            Some(_) => self.camera_is_theirs(),
        }
    }

    fn apart_as(&mut self, scene: &Scene, spec: Option<ApartSpec>, current: bool) {
        match spec.filter(|_| single(scene).is_none()) {
            Some(ApartSpec::Explode(Explode { amount, by })) if share(amount) > 0.0 => {
                self.open_stage(scene, Tool::Explode);
                self.stage.explode = Explode {
                    amount: share(amount),
                    by,
                };
                self.stage.by_what_there_is(scene);
                self.stage.explosion = None;
            }
            Some(ApartSpec::Step { assembly, step }) if current => {
                let Some(i) = scene.assemblies.iter().position(|a| a.node == assembly) else {
                    return self.clear_stage();
                };
                self.open_stage(scene, Tool::Mounting);
                self.stage.assembly = i;
                self.stage.wanted = Some(step as usize);
                self.stage.show_wanted(scene);
            }
            _ => return self.clear_stage(),
        }
        self.put_in_place();
    }

    /// The mounting order is known, or why there is none.
    pub(super) fn order_known(&mut self, scene: &Scene) {
        if self.stage.wanted.is_none() {
            self.before_they_go();
        }
        self.stage.sort_anew();
        self.stage.show_wanted(scene);
    }

    /// What the question for the mounting order waits for, if anything.
    pub(super) fn order_waits(&self) -> Option<Waits> {
        let build = self.build.as_ref()?;
        let held = self.params_panel.dragging() || self.params_panel.waiting().is_some();
        match build.state {
            _ if !self.link.online() => Some(Waits::Connection),
            BuildState::Running {
                trigger: Trigger::Params,
            } => Some(Waits::Values),
            BuildState::Running { .. } => Some(Waits::Build),
            _ if self.outlived => Some(Waits::Build),
            _ if held || self.stands_in() > 0.0 => Some(Waits::Values),
            _ => None,
        }
    }

    /// In how many seconds the build with the values that are tried has stood long enough.
    fn stands_in(&self) -> f64 {
        let tried = self.build.as_ref().is_some_and(|b| !b.tried.is_empty());
        match tried || self.tuned {
            true => self.still_since + STANDS - self.now,
            false => 0.0,
        }
    }

    /// Ask for the mounting order as long as one of the cards needs it, and take it back at once
    /// when none does.
    pub(super) fn ask_for_the_order(&mut self, ctx: &egui::Context) {
        if !self.link.online() || self.outlived {
            return;
        }
        let build = self.scene.as_ref().filter(|_| self.stage.tool.is_some());
        let build = build.map(|s| s.generation);
        let waits = self.order_waits();
        let left = self.stands_in();
        if build.is_some() && waits == Some(Waits::Values) && left > 0.0 {
            ctx.request_repaint_after_secs(left as f32);
        }
        let number = || self.measure.next_request();
        let said = (self.stage.search).say(build, waits.is_none(), self.now, number);
        for msg in &said {
            self.link.send(msg);
        }
        if !said.is_empty() {
            // The card says since when it is asked.
            ctx.request_repaint();
        }
    }
}

/// From 0 to 1, whatever it was.
fn share(amount: f64) -> f64 {
    if amount.is_nan() {
        0.0
    } else {
        amount.clamp(0.0, 1.0)
    }
}
