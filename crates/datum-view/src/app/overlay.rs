//! What floats over the 3D view: the tools, the section and measuring cards, notes.

use datum_view_proto::{Camera, ColorBy, NamedView};
use egui::{Align2, Rect, RichText, Ui};

use super::icons::{self, Icon};
use super::measure::Measure;
use super::section::{Along, Ask, Section};
use super::theme::{tokens, tokens_of};
use super::{words, Action};
use crate::scroll::Scrolling;

pub const VIEWS: [(NamedView, &str); 7] = [
    (NamedView::Iso, "From the corner"),
    (NamedView::Front, "Front"),
    (NamedView::Back, "Back"),
    (NamedView::Left, "Left"),
    (NamedView::Right, "Right"),
    (NamedView::Top, "Top"),
    (NamedView::Bottom, "Bottom"),
];

/// What to take scrolling for: the name it is also remembered by, and what it means.
pub const SCROLLING: [(Scrolling, &str, &str); 3] = [
    (
        Scrolling::Auto,
        "Automatic",
        "Finds out by itself what you scroll with",
    ),
    (
        Scrolling::Touchpad,
        "Touchpad",
        "Two fingers move the model, a pinch zooms",
    ),
    (Scrolling::Mouse, "Mouse", "The wheel zooms"),
];

/// A card over the view, hanging at `at` by its `pivot`.
fn card<R>(
    ui: &Ui,
    view: Rect,
    id: &str,
    name: &str,
    pivot: Align2,
    at: egui::Pos2,
    add: impl FnOnce(&mut Ui) -> R,
) -> egui::InnerResponse<R> {
    let t = tokens(ui);
    egui::Area::new(egui::Id::unique(id))
        .order(egui::Order::Middle)
        .pivot(pivot)
        .fixed_pos(at)
        .constrain_to(view)
        .accessible_name(name)
        .show(ui.ctx(), |ui| {
            egui::Frame::new()
                .fill(t.card)
                .stroke(egui::Stroke::new(1.0, t.line))
                .corner_radius(8)
                .inner_margin(egui::Margin::same(6))
                .shadow(egui::Shadow {
                    offset: [0, 2],
                    blur: 10,
                    spread: 0,
                    color: egui::Color32::from_black_alpha(50),
                })
                .show(ui, add)
                .inner
        })
}

/// How far down from the upper edge the tools reach.
pub fn covered(section: &Section) -> f32 {
    if section.on {
        90.0
    } else {
        48.0
    }
}

pub struct Tools<'a> {
    pub measure: &'a Measure,
    pub section: &'a mut Section,
    pub color_by: ColorBy,
    pub camera: Option<Camera>,
    pub scrolling: Scrolling,
}

pub fn toolbar(ui: &Ui, view: Rect, tools: &mut Tools, out: &mut Vec<Action>) {
    let wide = view.width() > 640.0;
    // The view cube has the right corner; where the middle is too near to it, go left.
    let (pivot, at) = if view.width() > 760.0 {
        (Align2::CENTER_TOP, view.center_top() + egui::vec2(0.0, 8.0))
    } else {
        (Align2::LEFT_TOP, view.left_top() + egui::vec2(8.0, 8.0))
    };
    let bar = card(ui, view, "toolbar", "View tools", pivot, at, |ui| {
        ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = 4.0;
            let tool = |ui: &mut Ui, icon, label, tip, on| {
                if wide {
                    icons::text_button(ui, icon, label, tip, on)
                } else {
                    icons::button(ui, icon, label, tip, on)
                }
            };
            let tip = "Measure between two things (M)";
            if tool(ui, Icon::Ruler, "Measure", tip, tools.measure.on).clicked() {
                out.push(Action::Measure(!tools.measure.on));
            }
            let tip = "Cut the model open (S)";
            if tool(ui, Icon::Cut, "Section", tip, tools.section.on).clicked() {
                out.push(Action::Section(!tools.section.on));
            }
            ui.separator();
            if tool(ui, Icon::Fit, "Fit", "Show everything (F)", false).clicked() {
                out.push(Action::Fit);
            }
            let quiet = &mut ui.visuals_mut().widgets.inactive;
            quiet.weak_bg_fill = egui::Color32::TRANSPARENT;
            ui.menu_button("View ▾", |ui| {
                for (i, (view, name)) in VIEWS.iter().enumerate() {
                    let b = egui::Button::new(*name).shortcut_text((i + 1).to_string());
                    if ui.add(b).accessible_name(*name).clicked() {
                        out.push(Action::Look(*view));
                        ui.close();
                    }
                }
                ui.separator();
                let mut on = tools.camera.is_some_and(|c| c.perspective);
                let r = ui.add_enabled(
                    tools.camera.is_some(),
                    egui::Checkbox::new(&mut on, "Perspective"),
                );
                if r.changed() {
                    out.push(Action::Perspective(on));
                }
                ui.separator();
                ui.weak("Scrolling");
                for (how, name, tip) in SCROLLING {
                    let r = ui.radio(tools.scrolling == how, name);
                    if r.on_hover_text(tip).clicked() {
                        out.push(Action::Scrolling(how));
                        ui.close();
                    }
                }
            });
            ui.menu_button("Colours ▾", |ui| {
                for (by, name) in [
                    (ColorBy::Part, "One per part"),
                    (ColorBy::Feature, "One per step"),
                    (ColorBy::Plain, "All the same"),
                ] {
                    if ui.radio(tools.color_by == by, name).clicked() {
                        out.push(Action::Colors(by));
                        ui.close();
                    }
                }
            });
        });
    });
    if tools.section.on {
        let at = egui::pos2(at.x, bar.response.rect.max.y + 6.0);
        card(ui, view, "section", "Section", pivot, at, |ui| {
            section(ui, tools, (view.width() - 450.0).clamp(60.0, 180.0), out);
        });
    }
}

fn section(ui: &mut Ui, tools: &mut Tools, slider: f32, out: &mut Vec<Action>) {
    let t = tokens(ui);
    let s = &mut *tools.section;
    ui.horizontal(|ui| {
        ui.spacing_mut().item_spacing.x = 4.0;
        for (along, name) in [(Along::X, "X"), (Along::Y, "Y"), (Along::Z, "Z")] {
            let r = ui.selectable_label(s.along == along && !s.follows, name);
            if r.accessible_name(format!("Cut across {name}"))
                .on_hover_text(format!("Cut across the {name} axis"))
                .clicked()
            {
                out.push(Action::CutAcross(along));
            }
        }
        let tip = "Cut into the part below the flat face you click, or through the axis of a bore";
        let r = ui.selectable_label(s.along == Along::Face || s.follows, "Face");
        if r.accessible_name("Cut along a face")
            .on_hover_text(tip)
            .clicked()
        {
            out.push(Action::CutFace);
        }
        ui.separator();
        let (lo, hi) = s.range();
        let before = s.value();
        let mut value = before;
        ui.spacing_mut().slider_width = slider;
        ui.add(
            egui::Slider::new(&mut value, lo..=hi)
                .show_value(false)
                .clamping(egui::SliderClamping::Never),
        )
        .accessible_name("Where the section is");
        // As wide for `0.00` as for `-173.72`: the card is centred and would dance while one
        // drags the slider.
        let size = egui::vec2(84.0, ui.spacing().interact_size.y);
        let number = egui::DragValue::new(&mut value)
            .speed(((hi - lo) / 400.0).max(0.001))
            .fixed_decimals(2)
            .suffix(" mm");
        ui.add_sized(size, number)
            .accessible_name("Section position");
        if value != before {
            s.move_to(value);
        }
        if icons::button(ui, Icon::Flip, "Keep the other side", "", false).clicked() {
            s.flipped = !s.flipped;
        }
        if icons::button(
            ui,
            Icon::Close,
            "Close the section",
            "Close the section (S)",
            false,
        )
        .clicked()
        {
            out.push(Action::Section(false));
        }
    });
    if let Some(ask) = s.ask {
        let why = match ask {
            Ask::Click => "",
            Ask::Sphere => "A sphere has no flat side to cut along. ",
            Ask::FreeForm => "This face is curved freely, no plane goes along it. ",
        };
        ui.colored_label(t.accent, format!("{why}Click a flat face or a bore."));
    }
    if s.misses() {
        ui.colored_label(
            t.warn,
            "The plane misses the model, so nothing is cut. Move the slider.",
        );
    }
}

/// The measurements over the view, for when the panel on the right is closed.
pub fn measuring(ui: &Ui, view: Rect, m: &Measure, online: bool, out: &mut Vec<Action>) {
    let at = view.left_bottom() + egui::vec2(8.0, -8.0);
    let pivot = Align2::LEFT_BOTTOM;
    card(ui, view, "measure", "Measure", pivot, at, |ui| {
        ui.set_width(264.0);
        measure_title(ui, m, out);
        if !m.entries.is_empty() {
            egui::ScrollArea::vertical()
                .max_height((view.height() - 160.0).max(80.0))
                .auto_shrink([false, true])
                .show(ui, |ui| measurements(ui, m, online, out));
        }
    });
}

/// What is being measured, how to go on and how to stop.
pub fn measure_title(ui: &mut Ui, m: &Measure, out: &mut Vec<Action>) {
    let t = tokens(ui);
    ui.horizontal(|ui| {
        ui.label(RichText::new("Measure").heading().color(t.strong));
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            let tip = words::keys(ui, "Stop measuring (Esc)");
            if icons::button(ui, Icon::Close, "Stop measuring", &tip, false).clicked() {
                out.push(Action::Measure(false));
            }
            if m.entries.len() > 1 && ui.small_button("Clear").clicked() {
                out.push(Action::ClearMeasures);
            }
        });
    });
    let hint = if m.open {
        "Click a second thing for the distance to it."
    } else if m.entries.is_empty() {
        "Click a corner, an edge, a face, or a name in the tree."
    } else {
        "Click again to measure something else."
    };
    ui.add(egui::Label::new(RichText::new(hint).color(t.weak)).wrap());
}

/// All of them, the newest on top, where one looks for it.
pub fn measurements(ui: &mut Ui, m: &Measure, online: bool, out: &mut Vec<Action>) {
    for (i, e) in m.entries.iter().enumerate().rev() {
        ui.separator();
        ui.push_id(i, |ui| entry(ui, e, i, online, out));
    }
}

fn entry(ui: &mut Ui, e: &super::measure::Entry, i: usize, online: bool, out: &mut Vec<Action>) {
    let t = tokens(ui);
    let from = match &e.names.1 {
        Some(to) => format!("{} → {to}", e.names.0),
        None => e.names.0.clone(),
    };
    ui.horizontal_top(|ui| {
        let size = egui::vec2(ui.available_width() - 32.0, 0.0);
        let down = egui::Layout::top_down(egui::Align::Min);
        ui.allocate_ui_with_layout(size, down, |ui| {
            ui.set_min_width(size.x);
            ui.add(egui::Label::new(RichText::new(from).small().color(t.weak)).wrap());
        });
        if icons::button(ui, Icon::Close, "Remove this measurement", "", false).clicked() {
            out.push(Action::Unmeasure(i));
        }
    });
    ui.horizontal(|ui| {
        if let Some((label, value)) = e.headline() {
            ui.label(RichText::new(value).heading().color(t.strong));
            ui.label(RichText::new(label.to_lowercase()).color(t.weak));
        }
        match &e.exact {
            Some(Ok(_)) => {
                ui.colored_label(t.ok, "exact")
                    .on_hover_text("Measured by the geometry kernel on the real surfaces");
            }
            Some(Err(_)) => {
                ui.colored_label(t.warn, "estimate");
            }
            None => {
                ui.colored_label(t.warn, "estimate")
                    .on_hover_text("From the triangles on screen; the exact number follows");
                if e.waiting() {
                    ui.add(egui::Spinner::new().size(12.0));
                }
            }
        }
    });
    if let Some(Err(why)) = &e.exact {
        ui.colored_label(t.error, format!("No exact value: {why}."));
    } else if e.exact.is_none() && !online {
        ui.weak("The exact value follows when the connection is back.");
    }
    ui.spacing_mut().interact_size.y = 0.0;
    egui::Grid::new("details")
        .num_columns(2)
        .spacing([12.0, 2.0])
        .show(ui, |ui| {
            for (label, value) in e.details() {
                ui.label(RichText::new(label).color(t.weak));
                ui.label(value);
                ui.end_row();
            }
        });
}

/// The agent's marks, and how to get rid of them.
pub fn marks(ui: &Ui, view: Rect, names: &[&str], out: &mut Vec<Action>) {
    if names.is_empty() {
        return;
    }
    let t = tokens(ui);
    let text = match names {
        [a] => format!("The agent marked {a}"),
        [a, b] => format!("The agent marked {a} and {b}"),
        [a, rest @ ..] => format!("The agent marked {a} and {} more", rest.len()),
        [] => return,
    };
    let at = view.right_bottom() + egui::vec2(-8.0, -8.0);
    card(
        ui,
        view,
        "marks",
        "Marks of the agent",
        Align2::RIGHT_BOTTOM,
        at,
        |ui| {
            ui.horizontal(|ui| {
                ui.colored_label(t.warn, "●");
                ui.label(text).on_hover_text(names.join(", "));
                if icons::button(ui, Icon::Close, "Take the marks away", "", false).clicked() {
                    out.push(Action::Unmark);
                }
            });
        },
    );
}

/// A message in the middle of an empty view.
pub fn notice(
    ui: &mut Ui,
    view: Rect,
    busy: bool,
    title: &str,
    text: &str,
    add: impl FnOnce(&mut Ui),
) {
    let t = tokens(ui);
    let width = (view.width() - 40.0).min(440.0);
    let rect = Rect::from_center_size(view.center(), egui::vec2(width, 190.0));
    ui.scope_builder(egui::UiBuilder::new().max_rect(rect), |ui| {
        ui.vertical_centered(|ui| {
            if busy {
                ui.add(egui::Spinner::new().size(26.0).color(t.accent));
                ui.add_space(6.0);
            }
            ui.label(RichText::new(title).heading().color(t.strong));
            ui.label(RichText::new(text).color(t.weak));
            ui.add_space(6.0);
            add(ui);
        });
    });
}

/// The quiet line at the bottom left: what the pointer is on.
pub fn readout(ui: &Ui, view: Rect, text: &str) {
    let t = tokens(ui);
    let font = egui::TextStyle::Small.resolve(ui.style());
    let galley = ui.painter().layout_no_wrap(text.to_owned(), font, t.text);
    let at = view.left_bottom() + egui::vec2(12.0, -12.0 - galley.size().y);
    let back = Rect::from_min_size(at, galley.size()).expand2(egui::vec2(6.0, 3.0));
    let p = ui.painter().with_clip_rect(view);
    p.rect_filled(back, 5.0, t.panel.gamma_multiply(0.85));
    p.galley(at, galley, t.text);
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Tone {
    Info,
    Good,
    Bad,
}

#[derive(Debug)]
pub struct Toast {
    pub text: String,
    pub tone: Tone,
    /// `None`: stays until it is closed, so that no failure goes by unseen.
    until: Option<f64>,
}

#[derive(Debug, Default)]
pub struct Toasts(pub Vec<Toast>);

impl Toasts {
    pub fn add(&mut self, now: f64, tone: Tone, text: impl Into<String>) {
        let text = text.into();
        self.0.retain(|t| t.text != text);
        self.0.push(Toast {
            text,
            tone,
            until: (tone != Tone::Bad).then_some(now + 6.0),
        });
        if self.0.len() > 4 {
            self.0.remove(0);
        }
    }

    /// Take away the notes that begin like this: a newer one says what matters now.
    pub fn forget(&mut self, start: &str) {
        self.0.retain(|t| !t.text.starts_with(start));
    }

    pub fn show(&mut self, ui: &Ui, view: Rect, now: f64) {
        let before = self.0.len();
        self.0.retain(|t| t.until.is_none_or(|u| u > now));
        if self.0.len() != before {
            // The notes are centred by the width they had in the last frame.
            ui.ctx().request_repaint();
        }
        if let Some(next) = self.0.iter().filter_map(|t| t.until).reduce(f64::min) {
            ui.ctx()
                .request_repaint_after_secs((next - now).max(0.05) as f32);
        }
        if self.0.is_empty() {
            return;
        }
        let theme = ui.ctx().theme();
        let mut closed = None;
        // Above the line that names what the pointer is on.
        let at = view.center_bottom() + egui::vec2(0.0, -36.0);
        let area = egui::Area::new(egui::Id::unique("toasts"))
            .order(egui::Order::Foreground)
            .pivot(Align2::CENTER_BOTTOM)
            .fixed_pos(at)
            .constrain_to(view)
            .accessible_name("Notes");
        area.show(ui.ctx(), |ui| {
            let t = tokens_of(theme);
            for (i, toast) in self.0.iter().enumerate() {
                let edge = match toast.tone {
                    Tone::Info => t.accent,
                    Tone::Good => t.ok,
                    Tone::Bad => t.error,
                };
                egui::Frame::new()
                    .fill(t.card)
                    .stroke(egui::Stroke::new(1.0, edge))
                    .corner_radius(8)
                    .inner_margin(egui::Margin::symmetric(10, 5))
                    .show(ui, |ui| {
                        ui.horizontal(|ui| {
                            let r = ui.label(RichText::new(&toast.text).color(t.strong));
                            ui.ctx().accesskit_node_builder(r.id, |b| {
                                b.set_live(egui::accesskit::Live::Polite);
                            });
                            if icons::button(ui, Icon::Close, "Close this note", "", false)
                                .clicked()
                            {
                                closed = Some(i);
                            }
                        });
                    });
            }
        });
        if let Some(i) = closed {
            self.0.remove(i);
        }
    }
}

/// `bore_hole in kopf   12.00, 4.00, 8.00`.
pub fn hover_text(name: &str, part: Option<&str>, at: [f64; 3]) -> String {
    match part {
        Some(p) if p != name => format!("{name} in {p}    {}", words::point(at)),
        _ => format!("{name}    {}", words::point(at)),
    }
}
