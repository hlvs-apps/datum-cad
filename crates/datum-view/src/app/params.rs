//! The parameter panel: one row per number of the design, or of the part being tuned.
//!
//! The server owns the pins. What the user changes is kept here as an [`Edit`] until the server
//! says that it has it, so an answer to an earlier change never undoes a newer one.
//!
//! ```text
//!  drag ──► edit ──► SetParams (live) ──► build ──► picture ──► the next edit goes out
//!                         ▲                                              │
//!                         └────────── if builds are quick ───────────────┘
//! ```

use std::cell::RefCell;
use std::collections::BTreeMap;

use datum_view_proto::{ParamChange, ParamRow, Params, ParamsOf, MAX_PARAMETERS};
use egui::{RichText, Ui};

use super::icons::{self, Icon};
use super::theme::{self, tokens};
use super::{words, Action};

/// Typing or scrubbing pauses this long before it counts as done.
const IDLE: f64 = 0.3;

/// While the user drags, the next values are built as soon as the picture of the last ones is
/// there, if the faster of the last two builds took no longer than this, and else when they hold
/// still or let go. (The faster one: a build that is slow for once changes nothing.)
const QUICK: f64 = 2.0;

/// A build that runs longer than this is worth a word; before that it would only flicker.
pub const CALM: f64 = 0.7;

/// With more rows than this one can search in them.
const MANY: usize = 8;

/// With more rows than this the headings are folded at first.
const FOLDED: usize = 30;

type Pins = BTreeMap<String, String>;

/// What the user changed.
struct Edit {
    /// `None`: back to what the source says.
    pin: Option<String>,
    /// The number of the change it went out with.
    sent: Option<u64>,
    /// [`ParamRow::since`] of the row it was done in.
    since: u64,
}

/// Values whose picture is still to come.
struct Flight {
    change: u64,
    since: f64,
    live: bool,
}

/// What is under the finger, and the ends its slider had when it came down: with others the same
/// place would be another value.
struct Drag {
    name: String,
    ends: Option<[f64; 2]>,
}

#[derive(Default)]
pub struct ParamsPanel {
    edits: BTreeMap<String, Edit>,
    /// The last edit came at this time and was not sent yet.
    unsent: Option<f64>,
    /// How many changes went out on this connection, and how many of them the rows have.
    sent: u64,
    heard: u64,
    flight: Option<Flight>,
    drag: Option<Drag>,
    /// How long the last two builds took until their picture was there.
    took: [Option<f64>; 2],
    /// The last build that counts there.
    counted: u64,
    /// These buttons were clicked in the last frame.
    saving: bool,
    asking: bool,
    filter: String,
    /// The headings the user has folded (`true`) or opened.
    folds: BTreeMap<String, bool>,
}

fn with_unit(v: f64, row: &ParamRow) -> String {
    format!("{v}{}", row.unit)
}

impl ParamsPanel {
    /// The server sent the rows again.
    pub fn received(&mut self, params: Option<&Params>) {
        let Some(p) = params else {
            return self.forget();
        };
        self.heard = p.heard;
        let to_come = |e: &Edit| e.sent.is_none_or(|n| n > p.heard);
        // A parameter the source no longer has cannot be held, nor one that has the name of it now.
        let row =
            |name: &str, e: &Edit| p.rows.iter().any(|r| r.name == name && r.since == e.since);
        self.edits.retain(|name, e| to_come(e) && row(name, e));
        if self.edits.values().all(|e| e.sent.is_some()) {
            self.unsent = None;
        }
    }

    /// A new connection: the server's state counts, and both count the changes from the start.
    pub fn reset(&mut self) {
        *self = ParamsPanel {
            took: self.took,
            counted: self.counted,
            filter: std::mem::take(&mut self.filter),
            folds: std::mem::take(&mut self.folds),
            ..Self::default()
        };
    }

    /// Another design comes, or this one has no parameters any more: nothing said about the old
    /// ones means anything to the next. The changes are counted on.
    pub fn forget(&mut self) {
        *self = Self {
            sent: self.sent,
            heard: self.heard,
            ..Self::default()
        };
    }

    /// Build `generation` has ended and the picture is up to date. `seconds`: how long it took, if
    /// it gave one; one that failed says nothing about the time a good one takes.
    pub fn pictured(&mut self, generation: u64, seconds: Option<f64>, now: f64) {
        // That was one from before.
        if self.flight.as_ref().is_some_and(|f| f.change > self.heard) {
            return;
        }
        let flight = self.flight.take();
        if self.counted == generation {
            return;
        }
        self.counted = generation;
        if let Some(seconds) = seconds {
            // With the way to the screen, which can be the longer part.
            let took = flight.map_or(seconds, |f| now - f.since);
            self.took = [self.took[1], Some(took)];
        }
    }

    /// Whether builds are quick enough to follow the finger.
    fn quick(&self) -> bool {
        self.took.iter().flatten().any(|took| *took <= QUICK)
    }

    /// Something is under the finger.
    pub fn dragging(&self) -> bool {
        self.drag.is_some()
    }

    /// Since when the picture of the last values has been awaited.
    pub fn waiting(&self) -> Option<f64> {
        self.flight.as_ref().map(|f| f.since)
    }

    /// How many parameters the user holds.
    pub fn pinned(&self, p: &Params) -> usize {
        p.rows.iter().filter(|r| self.pin(r).is_some()).count()
    }

    fn pin<'a>(&'a self, row: &'a ParamRow) -> Option<&'a str> {
        match self.edits.get(&row.name) {
            Some(edit) => edit.pin.as_deref(),
            None => row.pin.as_deref(),
        }
    }

    /// What the user holds, in the order of the rows.
    fn pins(&self, p: &Params) -> Pins {
        let pin = |r: &ParamRow| Some((r.name.clone(), self.pin(r)?.to_owned()));
        p.rows.iter().filter_map(pin).collect()
    }

    /// The number a pin is, when it is in the row's unit.
    fn number(&self, row: &ParamRow) -> Option<f64> {
        let number = self.pin(row)?.trim().strip_suffix(row.unit.as_str())?;
        number.trim().parse().ok().filter(|v: &f64| v.is_finite())
    }

    /// The number to show: the pin, else the built value.
    fn value(&self, row: &ParamRow) -> Option<f64> {
        self.number(row).or(row.value)
    }

    /// Whether the user holds something else than the source says.
    fn changed(&self, row: &ParamRow) -> bool {
        let same = row.own.is_some() && self.number(row) == row.own;
        self.pin(row).is_some() && !(same && row.formula.is_none())
    }

    /// What the agent is to write into the source.
    fn changes(&self, p: &Params) -> Vec<ParamChange> {
        let changed = p.rows.iter().filter(|r| self.changed(r));
        let change = |r: &ParamRow| {
            Some(ParamChange {
                name: r.name.clone(),
                source: r.source.clone(),
                from: r.own.map(|v| with_unit(v, r)),
                to: self.pin(r)?.to_owned(),
                formula: r.formula.clone(),
            })
        };
        changed.filter_map(change).collect()
    }

    fn edit(&mut self, row: &ParamRow, pin: Option<String>, now: f64) {
        let edit = Edit {
            pin,
            sent: None,
            since: row.since,
        };
        self.edits.insert(row.name.clone(), edit);
        self.unsent = Some(now);
    }

    /// What to send now. `done`: the user let go, so there is nothing to wait for, and the build
    /// that runs is of no use any more.
    fn due(&mut self, p: &Params, now: f64, done: bool) -> Option<Action> {
        // The values under the finger may still wait behind a build of older ones.
        let behind = self.flight.as_ref().is_some_and(|f| f.live);
        let live = match self.unsent {
            None if done && behind => false,
            None => return None,
            Some(_) if done => false,
            // One build at a time, and none is ended before its picture is there: that is also
            // how it comes out that they are quick, when the first one of all was not.
            Some(_) if self.dragging() && self.flight.is_some() => return None,
            Some(_) if self.dragging() && self.quick() => true,
            Some(since) if now - since < IDLE => return None,
            Some(_) => self.dragging(),
        };
        let pins = self.pins(p);
        let new = self.edits.iter().filter(|(_, e)| e.sent.is_none());
        let edited = new.map(|(name, e)| (name.clone(), e.since)).collect();
        self.went_out(now, live);
        Some(Action::SetParams { pins, live, edited })
    }

    fn went_out(&mut self, now: f64, live: bool) {
        self.unsent = None;
        self.sent += 1;
        let change = self.sent;
        for edit in self.edits.values_mut().filter(|e| e.sent.is_none()) {
            edit.sent = Some(change);
        }
        self.flight = Some(Flight {
            change,
            since: now,
            live,
        });
    }

    /// Drop every pin.
    fn reset_all(&mut self, p: &Params, now: f64) -> Action {
        for r in &p.rows {
            self.edit(r, None, now);
        }
        self.went_out(now, false);
        Action::ResetParams
    }
}

/// Rounded to what a drawing shows, so scrubbing does not leave `57.49978027343751`.
fn snapped(v: f64, dimension: &str) -> f64 {
    let grid = match dimension {
        "Length" => 1000.0,
        "Angle" => 100.0,
        "Count" => 1.0,
        _ => {
            if v == 0.0 || !v.is_finite() {
                return v;
            }
            // Six digits that count.
            let s = 10f64.powi(5 - v.abs().log10().floor() as i32);
            return if s.is_finite() {
                (v * s).round() / s
            } else {
                v
            };
        }
    };
    (v * grid).round() / grid
}

/// The number typed into a field: with or without the unit, with a point or a comma.
pub fn typed(text: &str, unit: &str) -> Option<f64> {
    let text: String = text.chars().filter(|c| !c.is_whitespace()).collect();
    let number = text.strip_suffix(unit).unwrap_or(&text);
    let number = number.strip_suffix('°').unwrap_or(number);
    let number = number.replace('−', "-").replace(',', ".").parse().ok();
    // Rust reads `nan` and `inf` as numbers.
    number.filter(|v: &f64| v.is_finite())
}

/// Draws a number field; with it what the user typed there, once, when they leave the field.
///
/// The field shows fewer digits than the value has, so it must not be read after a mere visit.
/// Whether one typed cannot be seen from the text: the number it showed already is an answer too.
pub fn number_field(
    ui: &mut Ui,
    field: egui::DragValue<'_>,
    add: impl FnOnce(&mut Ui, egui::DragValue<'_>) -> egui::Response,
) -> (egui::Response, Option<String>) {
    let focused = ui.memory(|m| m.focused());
    // The field asks what its text means after every key, and once more when it is left, unless
    // that was by Esc. It gets no answer, so its number stays as it is until then.
    let asked = RefCell::new(None);
    let field = field.update_while_editing(true).custom_parser(|text| {
        asked.replace(Some(text.to_owned()));
        None
    });
    let r = add(ui, field);
    let asked = asked.into_inner();
    let id = r.id.with("typed");
    if focused == Some(r.id) {
        if let Some(text) = asked {
            ui.data_mut(|d| d.insert_temp(id, text));
        }
        if r.lost_focus() {
            // The text comes in the next frame.
            ui.ctx().request_repaint();
        }
        return (r, None);
    }
    // When the number changed meanwhile, by an arrow key or a build, the text is another one.
    let typed = ui.data_mut(|d| d.remove_temp::<String>(id));
    (r, typed.filter(|text| asked.as_ref() == Some(text)))
}

/// The change per pixel of dragging.
fn speed(dimension: &str) -> f64 {
    match dimension {
        "Length" => 0.1,
        "Angle" => 0.5,
        "Dimensionless" | "Density" | "Mass" | "Time" => 0.01,
        _ => 1.0,
    }
}

/// No default and no value yet: the part cannot be built without it.
fn required(row: &ParamRow, pin: Option<&str>) -> bool {
    pin.is_none() && row.value.is_none() && row.formula.is_none()
}

/// The last message of the user that carried values.
pub struct Asked<'a> {
    pub values: &'a [ParamChange],
    /// `the agent has it`.
    pub state: &'static str,
    pub answered: bool,
}

pub struct Around<'a> {
    pub online: bool,
    /// No agent belongs to this session.
    pub alone: bool,
    /// The agent session is over.
    pub ended: bool,
    /// Since when a build for other values has been running, whoever chose them.
    pub building: Option<f64>,
    /// The last build failed, and it was made with the user's values.
    pub failed: bool,
    pub asked: Option<Asked<'a>>,
    pub now: f64,
}

pub fn show(
    ui: &mut Ui,
    panel: &mut ParamsPanel,
    p: &Params,
    around: &Around,
    out: &mut Vec<Action>,
) {
    let t = tokens(ui);
    title(ui, panel, p, around);
    if p.rows.is_empty() {
        ui.add_space(6.0);
        ui.weak("This part has no arguments to tune.");
        return;
    }
    if p.rows.len() > MANY || !panel.filter.is_empty() {
        let hint = "Find a parameter, a file or a line";
        super::tree::filter_box(ui, &mut panel.filter, hint);
    }
    let mut done = false;
    let mut held: Option<Drag> = None;
    // When the keyboard comes out the list gets another height, and the field stays in sight.
    let room = ui.available_height();
    let known = egui::Id::unique("room for the parameters");
    let before = ui.data_mut(|d| d.get_temp_mut_or(known, room).to_owned());
    ui.data_mut(|d| d.insert_temp(known, room));
    let reveal = (before - room).abs() > 1.0;
    ui.add_enabled_ui(around.online, |ui| {
        let buttons = 14.0 + ui.spacing().interact_size.y;
        // In a low panel only the buttons stay below the list, and in one with next to no room
        // they are at its end too.
        let (words_below, buttons_below) = (room >= buttons + 180.0, room >= buttons + 110.0);
        let below = match (words_below, buttons_below) {
            (true, _) => buttons + 46.0,
            (_, true) => buttons,
            _ => 0.0,
        };
        let most = room - below;
        egui::ScrollArea::vertical()
            .id_salt("params")
            .max_height(most.max(40.0))
            .auto_shrink([false, true])
            .show(ui, |ui| {
                let now = around.now;
                rows(ui, panel, p, &mut |ui, panel, r| {
                    let used = row(ui, panel, r, now, reveal);
                    done |= used.done;
                    if used.held {
                        held = Some(Drag {
                            name: r.name.clone(),
                            ends: r.range,
                        });
                    }
                });
                ui.separator();
                if !words_below {
                    footnote(ui, panel, p, around);
                }
                if !buttons_below {
                    buttons_ui(ui, panel, p, around, out);
                }
            });
        if buttons_below {
            buttons_ui(ui, panel, p, around, out);
        }
        if words_below {
            footnote(ui, panel, p, around);
        }
    });
    if !around.online {
        ui.colored_label(
            t.warn,
            "Not connected, so nothing can be changed right now.",
        );
    }
    // Also when the row itself is gone: then nobody says that the finger was lifted.
    done |= panel.dragging() && held.is_none();
    panel.drag = match (panel.drag.take(), held) {
        (Some(before), Some(now)) if before.name == now.name => Some(before),
        (_, now) => now,
    };
    match panel.due(p, around.now, done) {
        Some(action) => out.push(action),
        None if panel.unsent.is_some() => {
            ui.ctx().request_repaint_after_secs(IDLE as f32);
        }
        None => {}
    }
}

/// Whose parameters they are, or, while there is something to say about it, whether the picture has
/// these values. One line for both, so that nothing moves under the finger.
fn title(ui: &mut Ui, panel: &ParamsPanel, p: &Params, around: &Around) {
    let t = tokens(ui);
    let high = theme::in_line(ui, 20.0);
    let line = egui::Layout::left_to_right(egui::Align::Center);
    ui.allocate_ui_with_layout(egui::vec2(ui.available_width(), high), line, |ui| {
        ui.set_min_height(high);
        // Cut off rather than wider than the panel, which would grow with it.
        let say = |ui: &mut Ui, text: RichText| ui.add(egui::Label::new(text).truncate());
        let since = panel.waiting().or(around.building);
        let left = since.map(|since| CALM - (around.now - since));
        if let Some(left) = left.filter(|left| *left > 0.0) {
            ui.ctx().request_repaint_after_secs(left as f32);
        }
        if left.is_some_and(|left| left <= 0.0) {
            ui.add(egui::Spinner::new().size(12.0));
            say(ui, RichText::new("Still showing the earlier values"));
        } else if around.failed {
            let text = RichText::new("These values do not build").color(t.error);
            say(ui, text);
        } else {
            match &p.of {
                ParamsOf::Design => say(ui, RichText::new("The whole design").strong()),
                ParamsOf::Function { function, .. } => {
                    let text = RichText::new(format!("{function}()"));
                    say(ui, text.monospace().strong())
                }
            };
        }
    });
}

fn heading(r: &ParamRow) -> Option<&str> {
    r.group.as_ref().map(|(group, _)| group.as_str())
}

/// The rows below their headings, as far as they are open and have what is looked for.
fn rows(
    ui: &mut Ui,
    panel: &mut ParamsPanel,
    p: &Params,
    draw: &mut impl FnMut(&mut Ui, &mut ParamsPanel, &ParamRow),
) {
    let filter = panel.filter.to_lowercase();
    let wanted: Vec<&str> = filter.split_whitespace().collect();
    let hit = |r: &ParamRow| {
        if wanted.is_empty() {
            return true;
        }
        let place = r.source.as_ref().map(words::place).unwrap_or_default();
        let group = r.group.as_ref().map_or("", |(group, _)| group);
        let doc = r.doc.as_deref().unwrap_or_default();
        let text = format!("{} {group} {place} {doc}", r.name).to_lowercase();
        wanted.iter().all(|w| text.contains(w))
    };
    let mut groups: Vec<(Option<&str>, Vec<&ParamRow>)> = Vec::new();
    for r in p.rows.iter().filter(|r| hit(r)) {
        match groups.iter_mut().find(|(group, _)| *group == heading(r)) {
            Some((_, rows)) => rows.push(r),
            None => groups.push((heading(r), vec![r])),
        }
    }
    if groups.is_empty() {
        ui.add_space(8.0);
        ui.weak("Nothing has that name.");
    }
    let several = p.rows.iter().any(|r| heading(r) != heading(&p.rows[0]));
    let foldable = several && p.rows.len() > FOLDED;
    for (group, rows) in groups {
        let open = match group {
            None => true,
            Some(group) => {
                let changed = rows.iter().filter(|r| panel.changed(r)).count();
                let at_first = foldable && changed == 0;
                let folded = panel.folds.get(group).copied().unwrap_or(at_first);
                let open = !folded || !wanted.is_empty();
                ui.separator();
                if fold(ui, group, open, rows.len(), changed) {
                    panel.folds.insert(group.to_owned(), open);
                }
                open
            }
        };
        for r in rows.into_iter().filter(|_| open) {
            ui.separator();
            // When another number has the name now, a finger or the cursor that was on the old one
            // is on nothing any more.
            ui.push_id((&r.name, r.since), |ui| draw(ui, panel, r));
        }
    }
}

/// A heading; whether it was clicked.
fn fold(ui: &mut Ui, group: &str, open: bool, rows: usize, changed: usize) -> bool {
    let t = tokens(ui);
    let high = ui.spacing().interact_size.y;
    let (id, rect) = ui.allocate_space(egui::vec2(ui.available_width(), high));
    let r = ui.interact(rect, id.with(group), egui::Sense::click());
    r.widget_info(|| {
        let label = format!("{group}, {}", words::some(rows, "parameter"));
        egui::WidgetInfo::labeled(egui::Role::Button, true, label)
    });
    (ui.ctx()).accesskit_node_builder(r.id, |b| b.set_expanded(open));
    let p = ui.painter();
    if r.hovered() || r.has_focus() {
        p.rect_filled(rect, 4.0, t.text.gamma_multiply(0.08));
    }
    let arrow = egui::Rect::from_min_size(rect.min, egui::vec2(14.0, high));
    let icon = if open { Icon::Down } else { Icon::Right };
    icons::paint(p, arrow.shrink2(egui::vec2(1.0, 0.0)), icon, t.weak);
    let count = match changed {
        0 => rows.to_string(),
        n => format!("{n} of {rows} changed"),
    };
    let color = if changed > 0 { t.accent } else { t.weak };
    let font = egui::TextStyle::Small.resolve(ui.style());
    let right = rect.right_center() - egui::vec2(4.0, 0.0);
    let end = p.text(right, egui::Align2::RIGHT_CENTER, count, font, color);
    let room = (end.min.x - arrow.max.x - 14.0).max(20.0);
    let text = RichText::new(group).strong().color(t.strong);
    let text = egui::WidgetText::from(text).into_galley(
        ui,
        Some(egui::TextWrapMode::Truncate),
        room,
        egui::TextStyle::Body,
    );
    let at = egui::pos2(arrow.max.x + 6.0, rect.center().y - text.size().y / 2.0);
    ui.painter().galley(at, text, t.strong);
    r.on_hover_text(group).clicked()
}

/// What the user does with a row.
struct Used {
    /// They just finished changing it.
    done: bool,
    /// It is under the finger.
    held: bool,
}

/// One number. `reveal`: scroll to it if it is written in.
fn row(ui: &mut Ui, panel: &mut ParamsPanel, r: &ParamRow, now: f64, reveal: bool) -> Used {
    let t = tokens(ui);
    let pin = panel.pin(r).map(str::to_owned);
    let held = pin.is_some();
    let changed = panel.changed(r);
    let follows = r.formula.is_some() && !held;
    let needs = required(r, pin.as_deref());
    let mut v = panel.value(r).unwrap_or(0.0);
    let before = v;
    let mut used = Used {
        done: false,
        held: false,
    };
    let mut entered = None;
    let mut dragged = false;
    // Below a heading it needs no more than its own name.
    let name = r.group.as_ref().map_or(&r.name, |(_, name)| name);
    ui.horizontal(|ui| {
        let text = RichText::new(name).color(if changed { t.accent } else { t.strong });
        ui.label(text);
        if needs {
            ui.colored_label(t.error, RichText::new("needs a value").small());
        }
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            let reset = ui
                .add_enabled_ui(held, |ui| {
                    let tip = if r.formula.is_some() {
                        "Let it follow its formula again"
                    } else {
                        "Back to what the source says"
                    };
                    icons::button(ui, Icon::Reset, &format!("Reset {}", r.name), tip, false)
                })
                .inner;
            let suffix = match r.unit.as_str() {
                "" => String::new(),
                "deg" => "°".into(),
                u => format!(" {u}"),
            };
            let format = ui.style().number_formatter.clone();
            // Half a piece was typed and refused: show that.
            let whole = r.dimension == "Count" && v.fract() == 0.0;
            let field = egui::DragValue::new(&mut v)
                .speed(speed(&r.dimension))
                .suffix(suffix)
                .custom_formatter(|v, decimals| match needs {
                    // A 0 would look like a value.
                    true => String::new(),
                    false => format.format(v, decimals),
                })
                .max_decimals(if whole { 0 } else { 6 });
            let (resp, text) = ui
                .scope(|ui| {
                    if follows {
                        ui.visuals_mut().override_text_color = Some(t.weak);
                    }
                    number_field(ui, field, |ui, field| ui.add(field))
                })
                .inner;
            entered = text.filter(|text| !text.trim().is_empty());
            let resp = resp
                .accessible_name(&r.name)
                .on_hover_text("Drag to change, click to type");
            if reveal && resp.has_focus() {
                resp.scroll_to_me(Some(egui::Align::Center));
            }
            dragged = resp.dragged();
            used.held |= dragged;
            used.done |= resp.drag_stopped() || resp.lost_focus();
            if reset.clicked() {
                panel.edit(r, None, now);
                used.done = true;
            }
        });
    });
    let ends = match &panel.drag {
        Some(drag) if drag.name == r.name => drag.ends,
        _ => r.range,
    };
    if let Some([lo, hi]) = ends {
        // The ends are a suggestion; the field takes what lies beyond them.
        let mut slider = egui::Slider::new(&mut v, lo..=hi)
            .show_value(false)
            .clamping(egui::SliderClamping::Never);
        if r.dimension == "Count" {
            slider = slider.step_by(1.0);
        }
        ui.spacing_mut().slider_width = ui.available_width() - 8.0;
        let s = ui.add(slider).accessible_name(format!("{} slider", r.name));
        dragged |= s.changed();
        used.held |= s.dragged();
        used.done |= s.drag_stopped();
    }
    if let Some(text) = entered {
        let text = match typed(&text, &r.unit) {
            Some(v) => with_unit(v, r),
            // Not a number in this unit. The server says what is wrong with it; dropped silently
            // it would look as if the field were broken.
            None => text.trim().to_owned(),
        };
        // Held at that already.
        if pin.as_ref() != Some(&text) {
            panel.edit(r, Some(text), now);
            used.done = true;
        }
    } else if v != before {
        let v = if dragged { snapped(v, &r.dimension) } else { v };
        panel.edit(r, Some(with_unit(v, r)), now);
    }
    if let Some(doc) = &r.doc {
        ui.label(RichText::new(doc.trim()).small().color(t.weak));
    }
    source(ui, r, changed, follows);
    if let Some(e) = &r.error {
        ui.colored_label(t.error, RichText::new(e).small());
    }
    used
}

/// Where the number is set, and what it is there.
fn source(ui: &mut Ui, r: &ParamRow, changed: bool, follows: bool) {
    let t = tokens(ui);
    let small = |text: String| RichText::new(text).small().color(t.weak);
    let formula = r.formula.as_ref().map(|f| match follows {
        true => format!("follows  {f}"),
        false => format!("set by you instead of  {f}"),
    });
    let own = r.own.filter(|_| changed && r.formula.is_none());
    let own = own.map(|v| format!("{} in the source", words::value(&with_unit(v, r))));
    let said = formula.or(own);
    if said.is_none() && r.source.is_none() {
        return;
    }
    ui.horizontal_wrapped(|ui| {
        if let Some(at) = &r.source {
            ui.label(small(words::place(at)).monospace())
                .on_hover_text(&at.excerpt);
        }
        if let Some(said) = said {
            // A formula can be long; the rest stays in one piece.
            let mode = match r.formula {
                Some(_) => egui::TextWrapMode::Wrap,
                None => egui::TextWrapMode::Extend,
            };
            ui.add(egui::Label::new(small(said)).wrap_mode(mode));
        }
    });
}

/// Why the values cannot go to the agent; `None`: they can.
fn unsendable(p: &Params, around: &Around, changes: &[ParamChange]) -> Option<&'static str> {
    if around.ended {
        Some("The agent session has ended, nobody would read it")
    } else if refused(p) {
        Some("First correct the value marked red")
    } else if changes.is_empty() {
        Some("Change a value first")
    } else if changes.len() > MAX_PARAMETERS {
        Some("These are too many values for one message")
    } else if sent(around, changes).is_some_and(|a| !a.answered) {
        Some(SENT)
    } else {
        None
    }
}

const SENT: &str = "You have sent these values already";

/// The message that asked for just these values, wherever they are set by now.
fn sent<'a>(around: &'a Around, changes: &[ParamChange]) -> Option<&'a Asked<'a>> {
    let asks = |c: &ParamChange| (c.name.clone(), c.to.clone());
    let same = |a: &&Asked| a.values.iter().map(asks).eq(changes.iter().map(asks));
    around.asked.as_ref().filter(same)
}

/// The arguments without a value that the part cannot be built without.
fn missing<'a>(panel: &ParamsPanel, p: &'a Params) -> Vec<&'a str> {
    let missing = p.rows.iter().filter(|r| required(r, panel.pin(r)));
    missing.map(|r| r.name.as_str()).collect()
}

fn refused(p: &Params) -> bool {
    p.rows.iter().any(|r| r.error.is_some())
}

fn buttons_ui(
    ui: &mut Ui,
    panel: &mut ParamsPanel,
    p: &Params,
    around: &Around,
    out: &mut Vec<Action>,
) {
    let t = tokens(ui);
    let changes = panel.changes(p);
    let stop = unsendable(p, around, &changes);
    let accent = |text: &str| {
        let text = RichText::new(text).color(t.on_accent);
        egui::Button::new(text).fill(t.accent)
    };
    // A button does its work a frame later: a click straight from a field ends the writing there,
    // and what was typed is known only then.
    let (saving, asking) = (panel.saving, panel.asking);
    (panel.saving, panel.asking) = (false, false);
    if saving || asking {
        out.extend(panel.due(p, around.now, true));
    }
    // The agent gets nothing the server has not looked at.
    let taken = panel.edits.is_empty();
    ui.horizontal(|ui| {
        if !around.alone {
            let tip = "The agent gets the values you changed, and where to write them";
            // On a phone there is no room for more words, and no pointer to rest on it.
            let name = match stop {
                Some(SENT) => "Sent to agent",
                _ => "Send to agent",
            };
            let ask = ui
                .add_enabled(stop.is_none(), accent(name))
                .on_hover_text(tip)
                .on_disabled_hover_text(stop.unwrap_or_default());
            panel.asking = ask.clicked() || asking && !taken;
            if asking && taken && stop.is_none() {
                out.push(Action::SendParams(changes));
            }
        }
        if let ParamsOf::Function { .. } = &p.of {
            let button = match around.alone {
                true => accent("Save"),
                false => egui::Button::new("Save"),
            };
            let can = missing(panel, p).is_empty() && !refused(p);
            panel.saving = ui.add_enabled(can, button).clicked();
            if saving {
                out.push(Action::SaveParams);
            }
        }
        if panel.saving || panel.asking {
            ui.ctx().request_repaint();
        }
        let any = panel.pinned(p) > 0;
        if ui
            .add_enabled(any, egui::Button::new("Reset all"))
            .clicked()
        {
            out.push(panel.reset_all(p, around.now));
        }
    });
}

/// What the buttons do, or why they do not.
fn footnote(ui: &mut Ui, panel: &ParamsPanel, p: &Params, around: &Around) {
    let t = tokens(ui);
    let missing = missing(panel, p);
    let sent = sent(around, &panel.changes(p));
    let (text, color) = if !missing.is_empty() {
        let text = format!("Before saving, set {}", missing.join(", "));
        (text, t.error)
    } else if refused(p) {
        let text = "Nothing is built, saved or sent until the value marked red is corrected";
        (text.into(), t.error)
    } else if let Some(sent) = sent {
        (format!("Sent: {}", sent.state), t.weak)
    } else {
        let text = match &p.of {
            ParamsOf::Function { output, .. } => format!("Save writes {output}"),
            ParamsOf::Design => {
                "The source changes only when you send the values and the agent writes them".into()
            }
        };
        (text, t.weak)
    };
    ui.add(egui::Label::new(RichText::new(text).small().color(color)).wrap());
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_number_may_come_with_its_unit_and_a_comma() {
        for (text, unit, v) in [
            ("5", "mm", Some(5.0)),
            ("5 mm", "mm", Some(5.0)),
            (" 5,25mm", "mm", Some(5.25)),
            ("−3", "mm", Some(-3.0)),
            ("45°", "deg", Some(45.0)),
            ("45deg", "deg", Some(45.0)),
            ("7", "", Some(7.0)),
            // What to say about these the server knows.
            ("1cm", "mm", None),
            ("five", "mm", None),
            ("nan", "mm", None),
            ("-inf", "", None),
        ] {
            assert_eq!(typed(text, unit), v, "{text}");
        }
    }

    // Value: protects=on one connection the changes are counted through, also over a design without
    // parameters, as the server does it; fails_when=the count starts again with the next design, so
    // that rows from before a change are taken for the answer to it; why_new=new numbers;
    // seam=none; no_claim=a new connection (tests/parameters.rs)
    #[test]
    fn a_change_waits_for_its_own_answer_after_another_design_was_open() {
        let mut p = crate::app::tests::parameters::params();
        let mut panel = ParamsPanel::default();
        panel.edit(&p.rows[0], Some("130mm".into()), 0.0);
        assert!(panel.due(&p, 0.0, true).is_some());
        p.heard = 1;
        panel.received(Some(&p));
        assert_eq!(panel.pin(&p.rows[0]), Some("120mm"));
        panel.received(None);
        panel.received(Some(&p));
        panel.edit(&p.rows[0], Some("140mm".into()), 1.0);
        assert!(panel.due(&p, 1.0, true).is_some());
        panel.received(Some(&p));
        assert_eq!(panel.pin(&p.rows[0]), Some("140mm"));
    }

    #[test]
    fn scrubbed_values_are_short_and_small_ratios_survive() {
        for (v, dim, text) in [
            (57.49978027343751, "Length", "57.5"),
            (25.1 + 0.4, "Length", "25.5"),
            (2.015, "Length", "2.015"),
            (4.4, "Count", "4"),
            (0.1 + 0.2, "Dimensionless", "0.3"),
            (1234.5678901, "Force", "1234.57"),
            (0.0, "Force", "0"),
        ] {
            assert_eq!(snapped(v, dim).to_string(), text);
        }
    }
}
