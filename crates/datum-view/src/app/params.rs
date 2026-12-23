//! The parameter panel: one row per argument of the part being tuned.
//!
//! The server owns the pins. What the user changes is kept here as `wanted` until the server
//! sends the same pins back, so an answer to an earlier change never undoes a newer one.

use std::cell::RefCell;
use std::collections::BTreeMap;

use datum_view_proto::{ParamRow, Params, ParamsOf};
use egui::{RichText, Ui};

use super::icons::{self, Icon};
use super::theme::tokens;
use super::Action;

/// Typing or scrubbing pauses this long before it counts as done.
const IDLE: f64 = 0.3;

type Pins = BTreeMap<String, String>;

#[derive(Default)]
pub struct ParamsPanel {
    wanted: Option<Pins>,
    /// `wanted` changed at this time and was not sent yet.
    unsent: Option<f64>,
    /// Save was clicked in the last frame.
    saving: bool,
}

fn server_pins(p: &Params) -> Pins {
    let pin = |r: &ParamRow| Some((r.name.clone(), r.pin.clone()?));
    p.rows.iter().filter_map(pin).collect()
}

impl ParamsPanel {
    /// The server sent the rows again.
    pub fn received(&mut self, params: Option<&Params>) {
        let confirmed = match (&self.wanted, params) {
            (Some(w), Some(p)) => {
                // A parameter the source no longer has cannot be held.
                let exists = |name: &str| p.rows.iter().any(|r| r.name == name);
                w.iter().filter(|(k, _)| exists(k)).eq(&server_pins(p))
            }
            _ => true,
        };
        if confirmed {
            *self = Self::default();
        }
    }

    /// A new connection: the server's state counts.
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    /// How many parameters the user holds.
    pub fn pinned(&self, p: &Params) -> usize {
        match &self.wanted {
            Some(w) => w.len(),
            None => p.rows.iter().filter(|r| r.pin.is_some()).count(),
        }
    }

    fn pin<'a>(&'a self, row: &'a ParamRow) -> Option<&'a str> {
        match &self.wanted {
            Some(w) => w.get(&row.name).map(|s| s.as_str()),
            None => row.pin.as_deref(),
        }
    }

    /// The number to show: the pin when it is in the row's unit, else the built value.
    fn value(&self, row: &ParamRow) -> Option<f64> {
        self.pin(row)
            .and_then(|p| {
                p.trim()
                    .strip_suffix(row.unit.as_str())?
                    .trim()
                    .parse()
                    .ok()
            })
            .filter(|v: &f64| v.is_finite())
            .or(row.value)
    }

    fn edit(&mut self, p: &Params, name: &str, pin: Option<String>, now: f64) {
        let w = self.wanted.get_or_insert_with(|| server_pins(p));
        match pin {
            Some(pin) => w.insert(name.to_owned(), pin),
            None => w.remove(name),
        };
        self.unsent = Some(now);
    }

    /// The pins to send now; `done`: the user let go, so there is nothing to wait for.
    fn due(&mut self, now: f64, done: bool) -> Option<Pins> {
        let since = self.unsent?;
        if !done && now - since < IDLE {
            return None;
        }
        self.unsent = None;
        self.wanted.clone()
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

pub struct Around {
    pub online: bool,
    /// A build for new parameters is running.
    pub building: bool,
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
    ui.horizontal(|ui| {
        ui.label(
            RichText::new(match &p.of {
                ParamsOf::Design => "Design".to_owned(),
                ParamsOf::Function { function, .. } => format!("{function}()"),
            })
            .monospace()
            .strong(),
        );
        if around.building {
            ui.add(egui::Spinner::new().size(13.0));
            ui.weak("building");
        }
    });
    if p.rows.is_empty() {
        ui.add_space(6.0);
        ui.weak("This part has no arguments to tune.");
        return;
    }
    let mut done = false;
    // When the keyboard comes out the list gets another height, and the field stays in sight.
    let room = ui.available_height();
    let known = egui::Id::unique("room for the parameters");
    let before = ui.data_mut(|d| d.get_temp_mut_or(known, room).to_owned());
    ui.data_mut(|d| d.insert_temp(known, room));
    let reveal = (before - room).abs() > 1.0;
    ui.add_enabled_ui(around.online, |ui| {
        let footer = 60.0 + ui.spacing().interact_size.y;
        // In a low panel it is at the end of the list instead of below it.
        let inside = room < footer + 130.0;
        let most = if inside { room } else { room - footer };
        egui::ScrollArea::vertical()
            .id_salt("params")
            .max_height(most.max(40.0))
            .auto_shrink([false, true])
            .show(ui, |ui| {
                for r in &p.rows {
                    ui.separator();
                    ui.push_id(&r.name, |ui| {
                        done |= row(ui, panel, p, r, around.now, reveal);
                    });
                }
                ui.separator();
                if inside {
                    footer_ui(ui, panel, p, out);
                }
            });
        if !inside {
            footer_ui(ui, panel, p, out);
        }
    });
    if !around.online {
        ui.colored_label(
            t.warn,
            "Not connected, so nothing can be changed right now.",
        );
    }
    if let Some(pins) = panel.due(around.now, done) {
        out.push(Action::SetParams(pins));
    } else if panel.unsent.is_some() {
        ui.ctx().request_repaint_after_secs(IDLE as f32);
    }
}

/// One argument; whether the user just finished changing it. `reveal`: scroll to it if it is
/// written in.
fn row(
    ui: &mut Ui,
    panel: &mut ParamsPanel,
    p: &Params,
    r: &ParamRow,
    now: f64,
    reveal: bool,
) -> bool {
    let t = tokens(ui);
    let pin = panel.pin(r).map(str::to_owned);
    let held = pin.is_some();
    let follows = r.formula.is_some() && !held;
    let needs = required(r, pin.as_deref());
    let mut v = panel.value(r).unwrap_or(0.0);
    let before = v;
    let mut done = false;
    let mut entered = None;
    let mut dragged = false;
    ui.horizontal(|ui| {
        ui.label(RichText::new(&r.name).color(t.strong));
        if needs {
            ui.colored_label(t.error, RichText::new("needs a value").small());
        }
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            let reset = ui
                .add_enabled_ui(held, |ui| {
                    let tip = if r.formula.is_some() {
                        "Let it follow its formula again"
                    } else {
                        "Back to the default"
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
            done |= resp.drag_stopped() || resp.lost_focus();
            if reset.clicked() {
                panel.edit(p, &r.name, None, now);
                done = true;
            }
        });
    });
    if let Some([lo, hi]) = r.range {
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
        done |= s.drag_stopped();
    }
    if let Some(text) = entered {
        let text = match typed(&text, &r.unit) {
            Some(v) => format!("{v}{}", r.unit),
            // Not a number in this unit. The server says what is wrong with it; dropped silently
            // it would look as if the field were broken.
            None => text.trim().to_owned(),
        };
        // Held at that already.
        if pin.as_ref() != Some(&text) {
            panel.edit(p, &r.name, Some(text), now);
            done = true;
        }
    } else if v != before {
        let v = if dragged { snapped(v, &r.dimension) } else { v };
        panel.edit(p, &r.name, Some(format!("{v}{}", r.unit)), now);
    }
    if let Some(doc) = &r.doc {
        ui.label(RichText::new(doc.trim()).small().color(t.weak));
    }
    if let Some(f) = &r.formula {
        let text = if follows {
            format!("follows  {f}")
        } else {
            format!("set by you instead of  {f}")
        };
        ui.label(RichText::new(text).small().color(t.weak));
    }
    if let Some(e) = &r.error {
        ui.colored_label(t.error, RichText::new(e).small());
    }
    done
}

fn footer_ui(ui: &mut Ui, panel: &mut ParamsPanel, p: &Params, out: &mut Vec<Action>) {
    let t = tokens(ui);
    let missing: Vec<&str> = p
        .rows
        .iter()
        .filter(|r| required(r, panel.pin(r)))
        .map(|r| r.name.as_str())
        .collect();
    let refused = p.rows.iter().any(|r| r.error.is_some());
    ui.horizontal(|ui| {
        let save = ui.add_enabled(
            missing.is_empty() && !refused,
            egui::Button::new(RichText::new("Save").color(t.on_accent)).fill(t.accent),
        );
        // A frame later: a click straight from a field ends the writing there, and what was typed
        // is known only then.
        if std::mem::replace(&mut panel.saving, save.clicked()) {
            if let Some(pins) = panel.due(f64::INFINITY, true) {
                out.push(Action::SetParams(pins));
            }
            out.push(Action::SaveParams);
        }
        if panel.saving {
            ui.ctx().request_repaint();
        }
        let any = panel.pinned(p) > 0;
        if ui
            .add_enabled(any, egui::Button::new("Reset all"))
            .clicked()
        {
            panel.wanted = Some(Pins::new());
            panel.unsent = None;
            out.push(Action::ResetParams);
        }
    });
    let (text, color) = if !missing.is_empty() {
        (
            format!("Before saving, set {}", missing.join(", ")),
            t.error,
        )
    } else if refused {
        (
            "Nothing is built or saved until the value marked red is corrected".into(),
            t.error,
        )
    } else {
        let writes = match &p.of {
            ParamsOf::Design => String::new(),
            ParamsOf::Function { output, .. } => format!("Save writes {output}"),
        };
        (writes, t.weak)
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
