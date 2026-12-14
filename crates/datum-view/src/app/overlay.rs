//! What floats over the 3D view: the tools, the section and measuring cards, notes.

use datum_view_proto::{Camera, ColorBy, NamedView};
use egui::{Align2, Rect, RichText, Ui};

use super::icons::{self, Icon};
use super::measure::Measure;
use super::section::{Along, Ask, Section};
use super::theme::tokens;
use super::{screen, words, Action};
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
pub fn card<R>(
    ui: &Ui,
    view: Rect,
    id: &str,
    name: &str,
    pivot: Align2,
    at: egui::Pos2,
    add: impl FnOnce(&mut Ui) -> R,
) -> egui::InnerResponse<R> {
    faint_card(ui, view, 1.0, (id, name), pivot, at, add)
}

/// A card that the model shines through.
pub fn faint_card<R>(
    ui: &Ui,
    view: Rect,
    opacity: f32,
    (id, name): (&str, &str),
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
            ui.multiply_opacity(opacity);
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

/// How clearly something over the model is drawn that was last at `rect`: faint while the pointer
/// is elsewhere, unless it is `wanted`.
pub fn presence(ui: &Ui, id: &str, rect: Option<Rect>, wanted: bool) -> f32 {
    let at = ui.ctx().pointer_hover_pos();
    let near = rect
        .zip(at)
        .is_some_and(|(r, p)| r.expand(60.0).contains(p));
    let clear = ui
        .ctx()
        .animate_bool(egui::Id::unique((id, "is clear")), wanted || near);
    egui::lerp(0.5..=1.0, clear)
}

/// Where the area called `id` was in the last frame.
pub fn place(ui: &Ui, id: &str) -> Option<Rect> {
    ui.memory(|m| m.area_rect(egui::Id::unique(id)))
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
    /// There are no bars, so what is needed of them is here too.
    pub alone: Option<OnModel>,
}

/// What the tools say and do in addition when there is nothing else.
pub struct OnModel {
    /// There is an agent, and these many replies of it were not read.
    pub unread: Option<usize>,
    pub writing: bool,
    pub quiet: bool,
}

pub fn toolbar(ui: &Ui, view: Rect, tools: &mut Tools, out: &mut Vec<Action>) {
    let wide = view.width() > 640.0 && tools.alone.is_none();
    // The view cube has the right corner; where the middle is too near to it, go left. Without
    // bars the state of the build is in the left one.
    let (pivot, at) = if view.width() > 760.0 {
        (Align2::CENTER_TOP, view.center_top() + egui::vec2(0.0, 8.0))
    } else {
        let left = if tools.alone.is_some() { 48.0 } else { 8.0 };
        (Align2::LEFT_TOP, view.left_top() + egui::vec2(left, 8.0))
    };
    let opacity = match &tools.alone {
        Some(on_model) => {
            let tell = on_model.unread.is_some_and(|n| n > 0);
            let busy = tools.measure.on || tools.section.on;
            let used = !on_model.quiet || busy || tell || ui.ctx().any_popup_open();
            presence(ui, "toolbar", place(ui, "toolbar"), used)
        }
        None => 1.0,
    };
    let name = ("toolbar", "View tools");
    let bar = faint_card(ui, view, opacity, name, pivot, at, |ui| {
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
            if let Some(on_model) = &tools.alone {
                ui.separator();
                if let Some(unread) = on_model.unread {
                    message_button(ui, unread, on_model.writing, out);
                }
                screen::button(ui);
                model_only_button(ui, true, out);
            }
        });
    });
    if tools.section.on {
        let at = egui::pos2(at.x, bar.response.rect.max.y + 6.0);
        card(ui, view, "section", "Section", pivot, at, |ui| {
            section(ui, tools, (view.width() - 450.0).clamp(60.0, 180.0), out);
        });
    }
}

pub fn model_only_button(ui: &mut Ui, on: bool, out: &mut Vec<Action>) {
    let label = if on { "Leave model only" } else { "Model only" };
    let tip = if on {
        "Bring the panels and bars back (O)"
    } else {
        "The model only, without panels and bars (O)"
    };
    if icons::button(ui, Icon::ModelOnly, label, tip, on).clicked() {
        out.push(Action::ModelOnly(!on));
    }
}

/// Opens the line to write in. It also says that there is something to read.
fn message_button(ui: &mut Ui, unread: usize, on: bool, out: &mut Vec<Action>) {
    let tip = match unread {
        0 => "Write to the agent (/)".to_owned(),
        n => format!("{} of the agent not read yet (/)", words::replies(n)),
    };
    let r = icons::button(ui, Icon::Message, "Message", &tip, on);
    if unread > 0 {
        let t = tokens(ui);
        let at = r.rect.right_top() + egui::vec2(-5.0, 6.0);
        ui.painter().circle_filled(at, 6.5, t.accent);
        let font = egui::FontId::proportional(10.0);
        let n = unread.min(9).to_string();
        (ui.painter()).text(at, Align2::CENTER_CENTER, n, font, t.on_accent);
    }
    if r.clicked() {
        out.push(Action::Write(!on));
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

/// `bore_hole in kopf   12.00, 4.00, 8.00`.
pub fn hover_text(name: &str, part: Option<&str>, at: [f64; 3]) -> String {
    match part {
        Some(p) if p != name => format!("{name} in {p}    {}", words::point(at)),
        _ => format!("{name}    {}", words::point(at)),
    }
}
