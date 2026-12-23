//! The bar on top, the strip under it when something about the connection matters, and the
//! middle of the window while there is no model to show.

use std::sync::Arc;

use datum_view_proto::{AgentLink, BuildState, BuildStatus, Scene, Trigger};
use egui::{Color32, RichText, Ui};

use super::icons::{self, Icon};
use super::link::LinkState;
use super::theme::{self, tokens};
use super::{overlay, screen, words, Action, ViewerApp};

/// More than this and turning the model may stutter.
const MANY_TRIANGLES: u64 = 5_000_000;

impl ViewerApp {
    pub(super) fn status_bar(&mut self, ui: &mut Ui, out: &mut Vec<Action>) {
        // What stands at the right end, and the build, took so much of the bar when they were
        // drawn last. The title gets the rest: it is the only thing one can guess from its
        // beginning.
        let id = egui::Id::unique("widths in the bar");
        let known: Option<[f32; 2]> = ui.data(|d| d.get_temp(id));
        let [end, build] = known.unwrap_or_default();
        let gap = ui.spacing().item_spacing.x;
        ui.horizontal(|ui| {
            let label = if self.left.open {
                "Hide the parts"
            } else {
                "Show the parts"
            };
            if icons::button(ui, Icon::Panel, label, "", self.left.open).clicked() {
                self.toggle_left();
            }
            let title = if self.title.is_empty() {
                "datum"
            } else {
                &self.title
            };
            let line = if self.brief { 0.0 } else { 6.0 + gap };
            // A point to spare, or rounding would cut the end off what stands beside it.
            let room = ui.available_width() - end - build - line - 2.0 * gap - 1.0;
            if room > 24.0 {
                let title = RichText::new(title).color(tokens(ui).strong);
                ui.scope(|ui| {
                    ui.set_max_width(room);
                    ui.add(egui::Label::new(title).truncate());
                });
                if !self.brief {
                    ui.separator();
                }
            }
            // Beside the badge there is no room for more than how the build stands.
            let brief = self.brief || self.overridden() && ui.ctx().content_rect().width() < 900.0;
            let most = (ui.available_width() - end - gap).max(40.0);
            let build = ui.scope(|ui| {
                if self.brief {
                    ui.set_max_width(most);
                }
                self.build_chip(ui, brief, out)
            });
            // As wide as it wants to be: next time the title makes room for that.
            let build = build.response.rect.width() + build.inner;

            let right = egui::Layout::right_to_left(egui::Align::Center);
            let end = ui.with_layout(right, |ui| {
                self.end_of_the_bar(ui, out);
                ui.min_rect().width()
            });
            let now = [end.inner, build];
            let as_known =
                known.is_some_and(|known| (0..2).all(|k| (known[k] - now[k]).abs() < 0.5));
            if !as_known {
                ui.data_mut(|d| d.insert_temp(id, now));
                ui.ctx().request_discard("the bar has other things in it");
            }
        });
    }

    /// From the right to the left.
    fn end_of_the_bar(&mut self, ui: &mut Ui, out: &mut Vec<Action>) {
        let label = if self.right.open {
            "Hide the details"
        } else {
            "Show the details"
        };
        if icons::button(ui, Icon::PanelRight, label, "", self.right.open).clicked() {
            self.toggle_right();
        }
        if self.brief {
            let label = "More";
            let open = egui::Popup::is_id_open(ui.ctx(), state_menu_id());
            let r = icons::button(ui, Icon::More, label, "", open);
            self.state_popup(&r, out);
            self.agent_chip(ui, false);
            return;
        }
        let width = ui.ctx().content_rect().width();
        overlay::model_only_button(ui, false, out);
        screen::button(ui, false);
        theme_button(ui, false);
        self.reload_button(ui, out);
        ui.separator();
        // The words of the agent are the first to go when there is little room.
        let mut need = if self.fingers { 916.0 } else { 776.0 };
        if self.overridden() {
            need += 150.0;
        }
        self.agent_chip(ui, width > need);
        if width > 1076.0 {
            self.coverage(ui);
        }
        self.override_badge(ui);
    }

    /// The picture has other values than the source, or the user holds some, and the bar says so.
    fn overridden(&self) -> bool {
        let held = self.params.as_ref().map(|p| self.params_panel.pinned(p));
        let shown = self.build.as_ref().is_some_and(|b| !b.tried.is_empty());
        shown || held.is_some_and(|n| n > 0)
    }

    /// The build and the agent as one dot, for over the model. Only what is wrong says so in
    /// words; the rest is in the menu the dot opens, and so is what the bar has besides.
    pub(super) fn dot(&mut self, ui: &Ui, view: egui::Rect, out: &mut Vec<Action>) {
        const ID: &str = "state";
        let t = tokens(ui);
        let lost = self.banner_text().filter(|(lost, _)| *lost);
        let bad = self.trouble().is_some_and(|p| !p.mild);
        let running = matches!(
            self.build.as_ref().map(|b| &b.state),
            Some(BuildState::Running { .. })
        );
        let running = running && !self.calm();
        let ended = self.agent == Some(AgentLink::Ended);
        let warns = self.trouble().is_some() || self.agent == Some(AgentLink::NotListening);
        let color = if bad || ended || !self.toasts.missed.is_empty() {
            t.error
        } else if warns || !self.link.online() {
            t.warn
        } else {
            t.ok
        };
        let loud = lost.is_some() || bad || ended;
        let menu = egui::Popup::is_id_open(ui.ctx(), state_menu_id());
        // Beside the tools while there is room.
        let room = view.width() > 1000.0 || !(self.slim || loud || running);
        let down = if room {
            8.0
        } else {
            overlay::covered(ui, view.width(), &self.section) + if self.slim { 0.0 } else { 8.0 }
        };
        let at = view.left_top() + egui::vec2(8.0, down);
        let wanted = !self.only.quiet || loud || running || menu || !self.toasts.missed.is_empty();
        let opacity = overlay::presence(ui, ID, overlay::place(ui, ID), wanted);
        let (pivot, name) = (egui::Align2::LEFT_TOP, (ID, "State"));
        overlay::faint_card(ui, view, opacity, name, pivot, at, |ui| {
            ui.horizontal(|ui| {
                let side = egui::Vec2::splat(ui.spacing().interact_size.y);
                let (rect, r) = ui.allocate_exact_size(side, egui::Sense::click());
                let label = "The build and the agent";
                r.widget_info(|| egui::WidgetInfo::labeled(egui::Role::Button, true, label));
                ui.painter().circle_filled(rect.center(), 5.0, color);
                if menu || r.hovered() {
                    ui.painter()
                        .circle_stroke(rect.center(), 9.0, egui::Stroke::new(1.5, t.weak));
                }
                self.state_popup(&r, out);
                r.on_hover_text(self.in_words());
                if let Some((_, text)) = lost {
                    ui.label(RichText::new(text).color(t.strong));
                    if theme::small_button(ui, "Try now").clicked() {
                        self.link.retry_now();
                    }
                } else if ended {
                    ui.label(RichText::new(self.ended()).color(t.strong));
                }
                if bad || running {
                    self.build_chip(ui, self.slim, out);
                }
            });
        });
    }

    fn ended(&self) -> &'static str {
        if self.alone {
            "datum configure has ended"
        } else {
            "The agent session has ended"
        }
    }

    /// What the dot stands for.
    fn in_words(&self) -> String {
        let mut lines = Vec::new();
        if let Some(BuildStatus {
            generation,
            state: BuildState::Done { seconds, .. },
            ..
        }) = &self.build
        {
            lines.push(format!("Build {generation}, {}", words::seconds(*seconds)));
        }
        if let Some(p) = self.trouble() {
            lines.push(p.title);
        }
        let agent = self.agent.filter(|_| self.link.online() && !self.alone);
        lines.extend(
            agent
                .and_then(words::agent_link)
                .map(|(text, _)| text.to_owned()),
        );
        lines.join("\n")
    }

    fn state_popup(&mut self, button: &egui::Response, out: &mut Vec<Action>) {
        egui::Popup::menu(button)
            .id(state_menu_id())
            .close_behavior(egui::PopupCloseBehavior::CloseOnClickOutside)
            .show(|ui| {
                ui.set_width(300.0);
                overlay::menu(ui, |ui| self.state_menu(ui, out));
            });
    }

    /// All that the bar says and does.
    fn state_menu(&mut self, ui: &mut Ui, out: &mut Vec<Action>) {
        ui.horizontal_wrapped(|ui| {
            ui.label(RichText::new(&self.title).color(tokens(ui).strong));
            self.build_chip(ui, false, out);
        });
        self.agent_chip(ui, true);
        self.coverage(ui);
        self.override_badge(ui);
        if self.brief {
            // One below the other and with words: nothing says what an icon means when a finger
            // cannot rest on it.
            let before = out.len();
            self.reload_button(ui, out);
            theme_button(ui, true);
            let screen = screen::button(ui, true);
            if !self.only.on {
                overlay::model_only_words(ui, out);
            }
            if screen || out.len() != before {
                ui.close();
            }
        } else {
            ui.horizontal(|ui| {
                self.reload_button(ui, out);
                theme_button(ui, false);
            });
        }
        if !self.toasts.is_empty() {
            ui.separator();
            egui::ScrollArea::vertical()
                .max_height(240.0)
                .show(ui, |ui| self.toasts.earlier(ui, self.now));
        }
    }

    fn reload_button(&self, ui: &mut Ui, out: &mut Vec<Action>) {
        let opened = self
            .build
            .as_ref()
            .is_some_and(|b| b.state != BuildState::Idle || b.shown.is_some());
        let (on, tip) = if !self.link.online() {
            (false, "Not connected")
        } else if self.agent == Some(AgentLink::Ended) {
            (false, "The session has ended")
        } else if !opened {
            (false, "There is no design yet")
        } else {
            (true, "Build again from the source as it is now")
        };
        let r = ui.add_enabled_ui(on, |ui| {
            icons::text_button(ui, Icon::Reload, "Reload", tip, false)
        });
        if r.inner.clicked() {
            out.push(Action::Reload);
        }
    }

    /// How the build stands. `brief`: only that, there is little room. How much of it was cut off.
    fn build_chip(&self, ui: &mut Ui, brief: bool, out: &mut Vec<Action>) -> f32 {
        let t = tokens(ui);
        let calm = self.calm();
        let build = match calm {
            true => self.ended.as_ref().or(self.build.as_ref()),
            false => self.build.as_ref(),
        };
        if calm {
            let left = self.build_since + super::params::CALM - self.now;
            ui.ctx().request_repaint_after_secs(left.max(0.0) as f32);
        }
        let Some(build) = build else {
            let text = match self.link.state {
                LinkState::Connecting { .. } => "Connecting",
                LinkState::Online => "Connected",
                LinkState::Waiting { .. } | LinkState::Outdated => "Not connected",
            };
            ui.weak(text);
            return 0.0;
        };
        let mut cut = 0.0;
        let showing = match build.shown {
            Some(n) if n != build.generation && !brief => format!(", showing build {n}"),
            _ => String::new(),
        };
        let mut problem = |ui: &mut Ui, color: Color32, text: String, out: &mut Vec<Action>| {
            let font = egui::TextStyle::Button.resolve(ui.style());
            let words = (ui.painter()).layout_no_wrap(text.clone(), font, color);
            let wide = words.size().x + 2.0 * ui.spacing().button_padding.x;
            let mut b = egui::Button::selectable(self.problems, RichText::new(text).color(color));
            if brief {
                b = b.truncate();
            }
            let r = ui.add(b);
            cut += (wide - r.rect.width()).max(0.0);
            if r.on_hover_text("Show or hide the details").clicked() {
                out.push(Action::ShowProblems(!self.problems));
            }
        };
        let n = build.generation;
        match &build.state {
            BuildState::Idle => {
                ui.weak("No design yet");
            }
            // Whether it still runs, nobody here knows.
            BuildState::Running { .. } if !self.link.online() => {
                ui.weak("Not connected");
            }
            BuildState::Running { trigger } => {
                ui.add(egui::Spinner::new().size(13.0).color(t.accent));
                let time = words::seconds((self.now - self.build_since).floor());
                let why = match trigger {
                    Trigger::Agent if self.alone => "datum configure started this build",
                    Trigger::Agent => "The agent asked for this build",
                    Trigger::Reload => "You asked for this build",
                    Trigger::Params => "Built because a parameter changed",
                };
                let r = ui.label(format!("Building… {}", time.replace(".0", "")));
                let new = self.early.as_ref().map_or(0, |e| e.count());
                r.on_hover_text(format!(
                    "{why}.{}",
                    match (build.shown, new) {
                        (Some(n), 0) => format!(" You see build {n} meanwhile."),
                        (Some(n), new) => format!(
                            " You see build {n} meanwhile, but for {} of this one. What is new \
                             can be picked when the build is done.",
                            words::some(new, "part")
                        ),
                        (None, _) => String::new(),
                    }
                ));
                if new > 0 && !brief {
                    ui.weak(format!("{} here", words::some(new, "new part")));
                }
                ui.ctx().request_repaint_after_secs(1.0);
            }
            BuildState::Done {
                seconds,
                triangles,
                warnings,
                ..
            } => {
                let r = ui.colored_label(t.ok, format!("Build {n}"));
                r.on_hover_text(format!("{} triangles", words::count(*triangles)));
                if !brief {
                    ui.weak(words::seconds(*seconds));
                }
                let here = |s: &Arc<Scene>| Some(s.generation) == build.shown && !self.outlived;
                let missing = !calm && !self.scene.as_ref().is_some_and(here);
                // One for a slider comes at once, and then the next.
                let left = self.build_since + super::params::CALM - self.now;
                if missing && self.tuned && left > 0.0 {
                    ui.ctx().request_repaint_after_secs(left as f32);
                } else if missing {
                    ui.add(egui::Spinner::new().size(13.0));
                    ui.weak(if brief {
                        "receiving"
                    } else {
                        "receiving the model"
                    });
                }
                if *triangles > MANY_TRIANGLES && !brief {
                    ui.colored_label(t.warn, "very detailed")
                        .on_hover_text(format!(
                            "{} triangles. Turning the model may be slow; hiding parts helps.",
                            words::count(*triangles)
                        ));
                }
                if !warnings.is_empty() {
                    problem(ui, t.warn, words::some(warnings.len(), "warning"), out);
                }
            }
            BuildState::Rejected { diagnostics } => {
                let errors = diagnostics.iter().filter(|d| d.error).count();
                let text = format!("{}{showing}", words::some(errors, "error"));
                problem(ui, t.error, text, out);
            }
            BuildState::Crashed { .. } => {
                problem(ui, t.error, format!("Build crashed{showing}"), out);
            }
            BuildState::TimedOut { .. } => {
                problem(ui, t.error, format!("Build took too long{showing}"), out);
            }
            BuildState::SourceMissing { .. } => {
                problem(ui, t.error, format!("Source file is gone{showing}"), out);
            }
        }
        cut
    }

    fn agent_chip(&self, ui: &mut Ui, words_fit: bool) {
        let Some(link) = self.agent.filter(|_| self.link.online() && !self.alone) else {
            return;
        };
        let t = tokens(ui);
        let Some((text, tip)) = words::agent_link(link) else {
            return;
        };
        let color = match link {
            AgentLink::Push | AgentLink::Polling => t.ok,
            AgentLink::NotListening | AgentLink::Absent => t.warn,
            AgentLink::Ended => t.error,
        };
        let dot = |ui: &mut Ui| {
            ui.colored_label(color, "●")
                .on_hover_text(format!("{text}. {tip}"));
        };
        // In the bar it is right to left: the words first, then the dot before them.
        if !ui.layout().prefer_right_to_left() {
            ui.horizontal(|ui| {
                dot(ui);
                ui.label(text).on_hover_text(tip);
            });
            return;
        }
        if words_fit {
            ui.label(text).on_hover_text(tip);
        }
        dot(ui);
        ui.add_space(6.0);
    }

    /// Where a click cannot be trusted fully; silent when all of them can.
    fn coverage(&self, ui: &mut Ui) {
        let Some(BuildState::Done {
            faces_exact, faces, ..
        }) = self.build.as_ref().map(|b| &b.state)
        else {
            return;
        };
        let vague = faces.saturating_sub(*faces_exact);
        if vague == 0 {
            return;
        }
        let read = self.scene.as_ref().map_or(0, |s| s.vague_faces().0);
        let read = read.min(vague);
        let made = vague - read;
        let share = match vague * 100 / faces {
            0 => "Under 1 %".to_owned(),
            p => format!("{p} %"),
        };
        let all = words::count(*faces);
        let mut tip = Vec::new();
        if read > 0 {
            tip.push(format!(
                "{} of {all} faces belong to bodies read from a file. datum did not build them, \
                 so no source line belongs to a single face; a click names the line that reads \
                 the file.",
                words::count(read),
            ));
        }
        if made > 0 {
            tip.push(format!(
                "For {} of {all} faces datum knows only the operation they came out of, not the \
                 exact step inside it. A click on such a face selects that operation, and the \
                 details say “approximate”.",
                words::count(made),
            ));
        }
        tip.push("Clicks on all other faces are exact.".to_owned());
        let what = if made == 0 {
            "read from a file"
        } else {
            "origin approximate"
        };
        ui.weak(format!("{share} of faces: {what}"))
            .on_hover_text(tip.join("\n\n"));
        ui.add_space(6.0);
    }

    /// What the picture has and the source has not, or is about to have.
    fn override_badge(&mut self, ui: &mut Ui) {
        if !self.overridden() {
            return;
        }
        let t = tokens(ui);
        let shown = self.build.iter().flat_map(|b| &b.tried);
        let list: Vec<String> = shown
            .map(|c| {
                let from = c.from.as_deref().map(words::value);
                let from = from.map_or(String::new(), |v| format!(" instead of {v}"));
                format!("{} = {}{from}", c.name, words::value(&c.to))
            })
            .collect();
        let tip = match list.is_empty() {
            true => "The picture with your values is still to come.".to_owned(),
            false => format!(
                "The picture shows values you try, not the source's:\n{}",
                list.join("\n")
            ),
        };
        let words = RichText::new("values not in the source")
            .small()
            .color(t.warn);
        if ui
            .add(egui::Button::new(words))
            .on_hover_text(tip)
            .clicked()
        {
            self.show_params();
        }
    }

    /// The strip under the bar; `None` when all is well.
    pub(super) fn banner_text(&self) -> Option<(bool, String)> {
        if self.agent == Some(AgentLink::Ended) {
            let rest = if self.alone {
                "You can still look at the model; to change and save parameters, start it again."
            } else {
                "You can still look at the model, but messages reach nobody."
            };
            return Some((false, format!("{}. {rest}", self.ended())));
        }
        if !self.link.ever_online || self.link.online() {
            return None;
        }
        let next = match self.link.state {
            LinkState::Waiting { until } => {
                let s = (until - self.now).ceil().max(0.0);
                format!("Trying again in {s:.0} s.")
            }
            _ => "Trying again now.".into(),
        };
        let why = if self.link.tries > 5 {
            format!(" {} has probably ended.", self.opener())
        } else {
            String::new()
        };
        Some((true, format!("Connection lost.{why} {next}")))
    }

    /// What has to run for this page to work.
    fn opener(&self) -> &'static str {
        if self.alone {
            "The datum configure that opened this page"
        } else {
            "The agent session that opened this page"
        }
    }

    pub(super) fn banner(&mut self, ui: &mut Ui) {
        let Some((lost, text)) = self.banner_text() else {
            return;
        };
        let t = tokens(ui);
        let color = if lost { t.warn } else { t.accent };
        egui::Panel::top("banner")
            .frame(
                egui::Frame::new()
                    .fill(t.card)
                    .inner_margin(egui::Margin::symmetric(12, 5)),
            )
            .show(ui, |ui| {
                ui.horizontal_wrapped(|ui| {
                    ui.colored_label(color, "●");
                    let r = ui.label(RichText::new(text).color(t.strong));
                    ui.ctx().accesskit_node_builder(r.id, |b| {
                        b.set_live(egui::accesskit::Live::Polite);
                    });
                    if lost && theme::small_button(ui, "Try now").clicked() {
                        self.link.retry_now();
                        ui.ctx().request_repaint();
                    }
                });
            });
    }

    /// What stands in the middle when there is no model (or an empty one).
    pub(super) fn notice(&mut self, ui: &mut Ui, view: egui::Rect) {
        let has_model = self.scene.as_ref().is_some_and(|s| !s.faces.is_empty());
        if has_model {
            return;
        }
        let none = |_: &mut Ui| {};
        let state = self.build.as_ref().map(|b| &b.state);
        let name = if self.title.is_empty() {
            "the design".to_owned()
        } else {
            self.title.clone()
        };
        if self.build.is_none() || !self.link.online() {
            self.no_server(ui, view);
        } else if matches!(state, Some(BuildState::Idle)) {
            overlay::notice(
                ui,
                view,
                false,
                "No design yet",
                if self.alone {
                    "The model appears here as soon as it is built."
                } else {
                    "The agent opens one with its open tool. The model appears here as soon as \
                     it is built."
                },
                none,
            );
        } else if matches!(state, Some(BuildState::Running { .. })) {
            let time = (self.now - self.build_since).floor();
            overlay::notice(
                ui,
                view,
                true,
                &format!("Building {name}"),
                &format!(
                    "{time:.0} s so far. Big assemblies can take a minute the first time; later \
                     builds reuse what did not change."
                ),
                none,
            );
        } else if matches!(state, Some(BuildState::Done { empty: true, .. })) {
            overlay::notice(
                ui,
                view,
                false,
                "This design makes nothing",
                "It builds without errors, but emits no part. Add a line like \
                 emit\u{a0}bracket(); to main, then press Reload.",
                none,
            );
        } else if matches!(state, Some(BuildState::Done { .. })) {
            overlay::notice(ui, view, true, "Receiving the model", "", none);
        } else if self.trouble().is_some() && !self.problems {
            overlay::notice(ui, view, false, "There is no model to show", "", |ui| {
                if ui.button("Show what went wrong").clicked() {
                    self.problems = true;
                }
            });
        }
    }

    fn no_server(&mut self, ui: &mut Ui, view: egui::Rect) {
        match self.link.state {
            LinkState::Waiting { until } => {
                let s = (until - self.now).ceil().max(0.0);
                let text = format!(
                    "Nothing answers at this address. Is the agent session or the datum \
                     configure that opened this page still running? Trying again in {s:.0} s."
                );
                overlay::notice(ui, view, false, "datum does not answer", &text, |ui| {
                    if !self.link.why.is_empty() {
                        ui.weak(RichText::new(&self.link.why).small());
                    }
                    if ui.button("Try now").clicked() {
                        self.link.retry_now();
                    }
                });
            }
            LinkState::Connecting { since } if self.now - since > 8.0 => overlay::notice(
                ui,
                view,
                true,
                "Connecting to datum",
                "This takes longer than usual. Is the agent session or the datum configure that \
                 opened this page still running?",
                |_| {},
            ),
            _ => overlay::notice(ui, view, true, "Connecting to datum", "", |_| {}),
        }
    }

    /// The whole window, when this page and the server do not understand each other.
    pub(super) fn outdated(&self, ui: &mut Ui) {
        let rect = ui.max_rect();
        overlay::notice(
            ui,
            rect,
            false,
            "This page is out of date",
            "It was loaded from another version of datum than the one that is running now, so \
             they do not understand each other. Reloading the page fixes it.",
            |ui| {
                if ui.button("Reload the page").clicked() {
                    reload_page();
                }
            },
        );
    }
}

fn state_menu_id() -> egui::Id {
    egui::Id::unique("state menu")
}

fn theme_button(ui: &mut Ui, words: bool) {
    let dark = ui.visuals().dark_mode;
    let (icon, label) = if dark {
        (Icon::Sun, "Light colours")
    } else {
        (Icon::Moon, "Dark colours")
    };
    let r = match words {
        true => icons::text_button(ui, icon, label, label, false),
        false => icons::button(ui, icon, label, "", false),
    };
    if r.clicked() {
        ui.ctx().set_theme(if dark {
            egui::Theme::Light
        } else {
            egui::Theme::Dark
        });
    }
}

#[cfg(target_arch = "wasm32")]
fn reload_page() {
    if let Some(w) = web_sys::window() {
        // A refused reload leaves the page as it is, with the advice still on it.
        let _ = w.location().reload();
    }
}

/// Natively there is no page; the advice then means starting the viewer again.
#[cfg(not(target_arch = "wasm32"))]
fn reload_page() {}
