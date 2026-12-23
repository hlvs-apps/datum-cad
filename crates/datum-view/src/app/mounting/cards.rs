//! The two cards: how far the parts are apart, under the tools, and the steps of the mounting, in
//! the corner where the results of measuring are too.

use datum_view_proto::{Mounting, NoOrder, QueryError, Scene, Standing, Units};
use egui::{Align, Align2, Layout, Pos2, Rect, RichText, ScrollArea, Ui};

use super::{grouped, Act, Stage, Tool, Waits};
use crate::app::icons::{self, Icon};
use crate::app::overlay::{self, card};
use crate::app::theme::{self, small_button, tokens};
use crate::app::{words, Action, LOW, SLIM};

pub const EXPLODE: &str = "explode";
pub const MOUNTING: &str = "mounting";

/// With less room than this the card would say nothing.
const LEAST: f32 = 90.0;

/// So many steps of the list are in sight.
const STEPS: f32 = 8.0;

/// What the cards have to know besides the stage.
pub struct Around<'a> {
    pub scene: &'a Scene,
    pub online: bool,
    /// Why nobody is asked for the mounting order yet.
    pub waits: Option<Waits>,
    /// Without an agent: `datum configure` has a fixed time limit.
    pub alone: bool,
    /// The app's clock.
    pub now: f64,
}

/// How much farther down than the tools the card for the explosion reaches.
pub fn covered(ui: &Ui, stage: &Stage) -> f32 {
    if stage.tool != Some(Tool::Explode) {
        return 0.0;
    }
    let (line, gap) = (ui.spacing().interact_size.y, ui.spacing().item_spacing.y);
    let note = ui.text_style_height(&egui::TextStyle::Body);
    18.0 + line + gap + note
}

// ---------------------------------------------------------------------------
// Explode
// ---------------------------------------------------------------------------

/// `under`: where it hangs, below the tools.
pub fn explode(
    ui: &Ui,
    view: Rect,
    under: (Align2, Pos2),
    stage: &Stage,
    around: &Around,
    out: &mut Vec<Action>,
) {
    card(ui, view, EXPLODE, "Explode", under.0, under.1, |ui| {
        // Always as wide, or the card would dance when the note changes.
        ui.set_width((view.width() - 30.0).min(360.0));
        ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = 4.0;
            if grouped(around.scene) {
                units(ui, stage, out);
                ui.separator();
            }
            let close = ui.spacing().interact_size.y + ui.spacing().item_spacing.x;
            amount(ui, stage, ui.available_width() - close, out);
            let tip = "Put the parts back together (E)";
            if icons::button(ui, Icon::Close, "Close Explode", tip, false).clicked() {
                out.push(Action::Stage(Act::Close));
            }
        });
        standing(ui, stage, around, out);
    });
}

/// A slider so wide.
fn amount(ui: &mut Ui, stage: &Stage, width: f32, out: &mut Vec<Action>) {
    let mut amount = stage.explode.amount;
    ui.spacing_mut().slider_width = width.max(60.0);
    let slider = egui::Slider::new(&mut amount, 0.0..=1.0).show_value(false);
    let r = ui.add(slider).accessible_name("How far apart");
    if r.changed() {
        out.push(Action::Stage(Act::Amount(amount)));
    }
}

fn units(ui: &mut Ui, stage: &Stage, out: &mut Vec<Action>) {
    for (by, name, tip) in [
        (Units::Parts, "Parts", "All parts move apart at once"),
        (
            Units::Groups,
            "Groups",
            "First the groups of the source move apart, then they open",
        ),
    ] {
        let r = ui.selectable_label(stage.explode.by == by, name);
        if r.on_hover_text(tip).clicked() && stage.explode.by != by {
            out.push(Action::Stage(Act::By(by)));
        }
    }
}

/// How far the ways can be trusted; nothing where they are all checked.
fn standing(ui: &mut Ui, stage: &Stage, around: &Around, out: &mut Vec<Action>) {
    let t = tokens(ui);
    if let Some(why) = stage.search.failed() {
        failed(ui, "Not checked", why, around, out);
        return;
    }
    let Some(known) = stage.search.known() else {
        let so_far = match stage.search.is_earlier() {
            true => "As before the change, not checked for it yet.",
            false => "Not checked yet.",
        };
        let text = format!("{so_far} {}", working(ui, stage, around));
        ui.add(egui::Label::new(RichText::new(text).color(t.weak)).wrap());
        return;
    };
    // Before the first frame with the new ways nobody has looked at them.
    let known_as = stage.explosion.as_ref().map(|e| e.standing);
    if known_as != Some(Standing::NotProven) {
        return;
    }
    let missing = known.assemblies.iter().find_map(|m| m.no_order.as_ref());
    let (text, why) = match missing {
        Some(none) => {
            let why = none.why.replace('`', "");
            ("Not proven: no mounting order found", why)
        }
        None if stage.explode.by == Units::Parts => (
            "Not proven: not every part goes in this way",
            "There is a mounting order, but a part goes in along another way than it leaves here. \
             Mounting shows how."
                .to_owned(),
        ),
        None => (
            "Not proven: not every group goes in as one",
            "Each part has a checked way in, but the mounting does not put this group in as a \
             whole. Parts shows the checked ways."
                .to_owned(),
        ),
    };
    let r = ui.add(egui::Label::new(RichText::new(text).color(t.warn)).wrap());
    if !why.is_empty() {
        r.on_hover_text(why);
    }
}

/// What the search for the order is doing, or waits for.
fn working(ui: &Ui, stage: &Stage, around: &Around) -> String {
    match (stage.search.since(), around.waits) {
        (None, Some(waits)) => {
            let when = match waits {
                Waits::Connection => "the connection is back",
                Waits::Build => "the build is done",
                Waits::Values => "the values are settled",
            };
            format!("The mounting order follows when {when}.")
        }
        (since, _) => {
            ui.ctx().request_repaint_after_secs(1.0);
            let time = words::so_far(since.map_or(0.0, |s| around.now - s));
            format!("Working out the mounting order… {time}")
        }
    }
}

/// There will be no answer, and why.
fn failed(ui: &mut Ui, what: &str, why: &QueryError, around: &Around, out: &mut Vec<Action>) {
    let t = tokens(ui);
    let more = match why {
        QueryError::TimeLimit { .. } if !around.alone => ". datum allows more with --build-timeout",
        _ => "",
    };
    let why_text = why.to_string();
    let text = format!("{what}: {}{more}.", why_text.trim_end_matches('.'));
    ui.add(egui::Label::new(RichText::new(text).color(t.warn)).wrap());
    if *why == QueryError::SourceChanged && around.online {
        let r = small_button(ui, "Show it again");
        if r.on_hover_text("Build the source as it is now").clicked() {
            out.push(Action::Reload);
        }
    }
}

// ---------------------------------------------------------------------------
// Mounting
// ---------------------------------------------------------------------------

/// The buttons are at the lower end of the card: the words above them have now one line and now
/// three, and whoever goes from step to step presses the same button again and again.
///
/// `top`: so much of `view` has the tools.
pub fn mounting(
    ui: &Ui,
    view: Rect,
    top: f32,
    stage: &Stage,
    around: &Around,
    out: &mut Vec<Action>,
) {
    let slim = view.width() < SLIM;
    let low = ui.ctx().content_rect().height() < LOW;
    // Between the tools and the edge, with what is around the card itself. In a slim view it lies
    // on the model and not beside it.
    let list = stage.list.unwrap_or(!slim && !low);
    let share = match (slim, list) {
        (false, _) => 1.0,
        (true, true) => 0.6,
        (true, false) => 0.45,
    };
    let room = (view.height() - top - 36.0).min(view.height() * share);
    if room < LEAST {
        return;
    }
    let (at, pivot) = (
        view.left_bottom() + egui::vec2(8.0, -8.0),
        Align2::LEFT_BOTTOM,
    );
    let before = overlay::place(ui, MOUNTING);
    let shown = card(ui, view, MOUNTING, "Mounting", pivot, at, |ui| {
        ui.set_width(if slim { view.width() - 30.0 } else { 320.0 });
        let scroll = ScrollArea::vertical().id_salt("all of the card");
        // As high as it wants to be; see the card for measuring.
        let scroll = scroll.max_height(room).min_scrolled_height(room);
        scroll.auto_shrink([false, true]).show(ui, |ui| {
            let shown = Shown {
                stage,
                around,
                bare: slim || low,
                list,
                bottom: ui.min_rect().top() + room,
            };
            shown.show(ui, out);
        });
    });
    // It is hung up by its lower end, at the height it had. With other words it would be too low
    // for one frame, at every other step.
    let high = shown.response.rect.height();
    if before.is_some_and(|b| (b.height() - high).abs() > 0.5) {
        ui.ctx()
            .request_discard("the card of the steps has another height");
    }
}

struct Shown<'a> {
    stage: &'a Stage,
    around: &'a Around<'a>,
    /// There is no room for a title.
    bare: bool,
    list: bool,
    /// So far down the card may reach.
    bottom: f32,
}

impl Shown<'_> {
    fn show(&self, ui: &mut Ui, out: &mut Vec<Action>) {
        let steps = self.stage.mounting(self.around.scene);
        let steps = steps.filter(|m| m.no_order.is_none() && !m.steps.is_empty());
        // Without a title the way out is beside the buttons, if there are any.
        if !self.bare || steps.is_none() || self.around.scene.assemblies.len() > 1 {
            self.head(ui, steps.is_none() || !self.bare, out);
        }
        match steps {
            Some(m) => self.steps(ui, m, out),
            None => self.none(ui, out),
        }
    }

    fn head(&self, ui: &mut Ui, close: bool, out: &mut Vec<Action>) {
        let t = tokens(ui);
        ui.horizontal(|ui| {
            if !self.bare {
                ui.label(RichText::new("Mounting").heading().color(t.strong));
                ui.add_space(4.0);
            }
            if self.around.scene.assemblies.len() > 1 {
                self.assemblies(ui, out);
            } else if self.bare {
                ui.label(RichText::new("Mounting").color(t.strong));
            }
            if close {
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    close_button(ui, out);
                });
            }
        });
    }

    /// Which of several assemblies.
    fn assemblies(&self, ui: &mut Ui, out: &mut Vec<Action>) {
        let scene = self.around.scene;
        let names = assembly_names(scene);
        let Some(name) = names.get(self.stage.assembly) else {
            return;
        };
        let choose = |ui: &mut Ui| {
            for (i, name) in names.iter().enumerate() {
                if ui.radio(i == self.stage.assembly, name).clicked() {
                    out.push(Action::Stage(Act::Assembly(i)));
                    ui.close();
                }
            }
        };
        ui.scope(|ui| {
            // What stands at the right end needs its place too.
            let most = ui.available_width() - ui.spacing().interact_size.y - 12.0;
            ui.set_max_width(most.max(60.0));
            let button = egui::Button::new(format!("{name} ▾")).truncate();
            let menu = egui::containers::menu::MenuButton::from_button(button);
            let (r, _) = menu.ui(ui, |ui| overlay::menu(ui, choose));
            r.on_hover_text("Which assembly is mounted");
        });
    }

    /// There are no steps, or not yet.
    fn none(&self, ui: &mut Ui, out: &mut Vec<Action>) {
        let t = tokens(ui);
        let (stage, around) = (self.stage, self.around);
        if let Some(why) = stage.search.failed() {
            failed(ui, "There are no steps to show", why, around, out);
            return;
        }
        let known = stage.mounting(around.scene);
        let Some(m) = known else {
            let text = working(ui, stage, around);
            ui.add(egui::Label::new(RichText::new(text).color(t.weak)).wrap());
            return;
        };
        let text = "No mounting order found, so there are no steps to show.";
        ui.add(egui::Label::new(RichText::new(text).color(t.warn)).wrap());
        if let Some(NoOrder { why, stuck }) = &m.no_order {
            if !stuck.is_empty() {
                let text = format!("Stuck: {}", names(around.scene, stuck));
                ui.add(egui::Label::new(RichText::new(text).color(t.strong)).wrap());
            }
            if !why.is_empty() {
                ui.add(egui::Label::new(named(ui, why)).wrap());
            }
        }
    }

    fn steps(&self, ui: &mut Ui, m: &Mounting, out: &mut Vec<Action>) {
        let player = &self.stage.player;
        self.caption(ui, m);
        ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = 4.0;
            self.controls(ui, m, out);
            if self.bare {
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    close_button(ui, out);
                });
            }
        });
        if self.list {
            self.all(ui, m, out);
        }
        // Where there is little room it does not stand between the steps.
        if self.list || !player.begun() || player.finished(&m.steps) {
            proven(ui, m);
        }
    }

    /// What to do in this step.
    fn caption(&self, ui: &mut Ui, m: &Mounting) {
        let shown = self.stage.player.step().and_then(|i| m.steps.get(i));
        let text = match shown {
            Some(step) => named(ui, step.text.trim()),
            None => {
                let steps = words::some(m.steps.len(), "step");
                named(ui, &format!("{steps}. Press play, or choose one."))
            }
        };
        let most = 5.0 * ui.text_style_height(&egui::TextStyle::Body);
        let area = ScrollArea::vertical().id_salt("the words of a step");
        area.max_height(most)
            .min_scrolled_height(most)
            .show(ui, |ui| {
                let r = ui.add(egui::Label::new(text).wrap());
                ui.ctx().accesskit_node_builder(r.id, |b| {
                    b.set_live(egui::accesskit::Live::Polite);
                });
            });
    }

    fn controls(&self, ui: &mut Ui, m: &Mounting, out: &mut Vec<Action>) {
        let player = &self.stage.player;
        // Each has its own name also for egui: a step may end under the finger that presses Pause,
        // and to let go of it is not to press Play.
        let mut button = |ui: &mut Ui, on: bool, icon, label, tip, act| {
            let r = ui.push_id(label, |ui| {
                ui.add_enabled_ui(on, |ui| icons::button(ui, icon, label, tip, false))
            });
            if r.inner.inner.clicked() {
                out.push(Action::Stage(act));
            }
        };
        let tip = "Take this step back (←)";
        let back = Icon::StepBack;
        button(ui, player.begun(), back, "Step back", tip, Act::Back);
        if player.runs() {
            let tip = "Pause (Space)";
            button(ui, true, Icon::Pause, "Pause", tip, Act::Pause);
        } else {
            let again = player.finished(&m.steps);
            let tip = match again {
                true => "Play it again (Space)",
                false => "Play all steps from here (Space)",
            };
            button(ui, true, Icon::Play, "Play", tip, Act::Play);
        }
        let next = player.next(&m.steps);
        let (tip, act) = ("The next step (→)", Act::Show(next.unwrap_or(0)));
        button(ui, next.is_some(), Icon::StepOn, "Step on", tip, act);

        let all = m.steps.len();
        let text = match player.step() {
            Some(i) => format!("Step {} of {all}", i + 1),
            None => words::some(all, "step"),
        };
        let r = ui.selectable_label(self.list, format!("{text} ▾"));
        let tip = match self.list {
            true => "Hide the list of steps",
            false => "Show the list of steps",
        };
        let r = r.accessible_name(format!("{text}. {tip}"));
        if r.on_hover_text(tip).clicked() {
            out.push(Action::Stage(Act::List(!self.list)));
        }
    }

    /// The list of all steps, to jump to one.
    fn all(&self, ui: &mut Ui, m: &Mounting, out: &mut Vec<Action>) {
        let each = theme::in_line(ui, ui.spacing().interact_size.y);
        let count = m.steps.len();
        // What is below it needs its place too.
        let left = self.bottom - ui.min_rect().bottom() - 3.0 * ui.spacing().interact_size.y;
        let high = left.min(each * STEPS).max(each * 2.0);
        ui.separator();
        let shown = self.stage.player.step();
        // Only when the step changes: whoever scrolls the list wants to stay there.
        let id = ui.scope_id().with("the step in sight");
        let before: Option<Option<usize>> = ui.data(|d| d.get_temp(id));
        ui.data_mut(|d| d.insert_temp(id, shown));
        ui.scope(|ui| {
            ui.spacing_mut().item_spacing.y = 0.0;
            let area = ScrollArea::vertical().id_salt("all steps").max_height(high);
            let area = area.min_scrolled_height(high).auto_shrink([false, true]);
            area.show_rows(ui, each, count, |ui, range| {
                if let Some(i) = shown.filter(|_| before != Some(shown)) {
                    let first = ui.max_rect().top() - range.start as f32 * each;
                    let top = egui::pos2(ui.max_rect().left(), first + i as f32 * each);
                    let row = Rect::from_min_size(top, egui::vec2(1.0, each));
                    ui.scroll_to_rect(row, None);
                }
                for i in range {
                    let text = m.steps[i].text.trim().lines().next().unwrap_or_default();
                    let text = format!("{}  {}", i + 1, text.replace('`', ""));
                    let size = egui::vec2(ui.available_width(), each);
                    let row = egui::Button::selectable(shown == Some(i), &text).truncate();
                    // Words begin at the left, however wide the row is.
                    let row = row.right_text(());
                    if ui.add_sized(size, row).accessible_name(&text).clicked() {
                        out.push(Action::Stage(Act::Show(i)));
                        if self.bare {
                            // It lies on what one wants to see now.
                            out.push(Action::Stage(Act::List(false)));
                        }
                    }
                }
            });
        });
    }
}

/// What the compiler says, with the names in it, which stand between backticks, brighter.
fn named(ui: &Ui, text: &str) -> egui::text::LayoutJob {
    let t = tokens(ui);
    let font = egui::TextStyle::Body.resolve(ui.style());
    let mut job = egui::text::LayoutJob::default();
    for (i, part) in text.split('`').enumerate() {
        let color = if i % 2 == 1 { t.strong } else { t.text };
        let format = egui::TextFormat::simple(font.clone(), color);
        job.append(part, 0.0, format);
    }
    job
}

fn close_button(ui: &mut Ui, out: &mut Vec<Action>) {
    let tip = "Close the mounting, everything is back in place (B)";
    if icons::button(ui, Icon::Close, "Close Mounting", tip, false).clicked() {
        out.push(Action::Stage(Act::Close));
    }
}

/// What datum has looked at, and what it has not.
fn proven(ui: &mut Ui, m: &Mounting) {
    let t = tokens(ui);
    let mut text = Vec::new();
    if !m.checked.is_empty() {
        text.push(format!("Checked: {}.", m.checked.join(", ")));
    }
    if !m.not_checked.is_empty() {
        let these = m.not_checked.join(", ");
        text.push(format!(
            "Not checked here: {these}. datum assembly checks them."
        ));
    }
    if !text.is_empty() {
        let text = RichText::new(text.join(" ")).small().color(t.weak);
        ui.add(egui::Label::new(text).wrap());
    }
}

/// `2102_leg, 2 x M6x20_ISO4762`.
fn names(scene: &Scene, nodes: &[u32]) -> String {
    let mut each: Vec<(&str, usize)> = Vec::new();
    for n in nodes {
        let name = scene.nodes.get(*n as usize).map_or("?", |n| &n.name);
        match each.iter_mut().find(|(known, _)| *known == name) {
            Some((_, count)) => *count += 1,
            None => each.push((name, 1)),
        }
    }
    let each = each.iter().map(|(name, count)| match count {
        1 => (*name).to_owned(),
        n => format!("{n} x {name}"),
    });
    each.collect::<Vec<_>>().join(", ")
}

/// What the assemblies are called; of several with one name each has its number too.
fn assembly_names(scene: &Scene) -> Vec<String> {
    let name = |i: usize| {
        let node = scene.assemblies[i].node as usize;
        scene.nodes.get(node).map_or("?", |n| n.name.as_str())
    };
    let all = 0..scene.assemblies.len();
    all.clone()
        .map(|i| {
            let same = |j: &usize| name(*j) == name(i);
            let before = (0..i).filter(same).count();
            match all.clone().filter(same).count() {
                1 => name(i).to_owned(),
                _ => format!("{} ({})", name(i), before + 1),
            }
        })
        .collect()
}
