//! What floats over the 3D view: the tools, the section card, notes.

use datum_view_proto::{Camera, ColorBy, NamedView, Scene};
use egui::{Align2, Rect, RichText, Ui};

use super::icons::{self, Icon};
use super::measure::Act;
use super::mounting::{self, Stage, Tool};
use super::params::{number_field, typed};
use super::section::{Along, Ask, Section};
use super::theme::tokens;
use super::{screen, theme, words, Action, LOW, SLIM};
use crate::scroll::Scrolling;

/// How wide the number is that says where the cut is.
const NUMBER: f32 = 84.0;

/// So much of the view's corner has the view cube.
const CUBE: f32 = 134.0;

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

/// The two tools that move the parts: beside each other, or in one menu where there is no room.
const APART: [(Tool, Icon, &str, &str); 2] = [
    (
        Tool::Explode,
        Icon::Explode,
        "Explode",
        "Pull the parts apart (E)",
    ),
    (
        Tool::Mounting,
        Icon::Brick,
        "Mounting",
        "How it is put together, step by step (B)",
    ),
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
    place_of(ui.ctx(), id)
}

pub fn place_of(ctx: &egui::Context, id: &str) -> Option<Rect> {
    ctx.memory(|m| m.area_rect(egui::Id::unique(id)))
}

/// Whether the window is as narrow as a phone's.
pub fn slim(ui: &Ui) -> bool {
    ui.ctx().content_rect().width() < SLIM
}

/// Whether the tools have to do with less room in a view so wide: the colours are in the menu of
/// the view, and the section card has its slider in a line of its own.
fn tight(ui: &Ui, view: f32) -> bool {
    slim(ui) || theme::fingers(ui.ctx()) && view < 440.0
}

/// How far down from the upper edge of a view so wide the tools reach.
pub fn covered(ui: &Ui, view: f32, section: &Section) -> f32 {
    let line = ui.spacing().interact_size.y;
    let tools = 24.0 + line;
    if !section.on {
        return tools;
    }
    let lines = if tight(ui, view) { 2.0 } else { 1.0 };
    tools + 18.0 + line * lines + ui.spacing().item_spacing.y * (lines - 1.0)
}

/// Whether the tools were under the corner of the view in the last frame that the view cube is in.
pub fn under_the_cube(ui: &Ui, view: Rect, section: &Section, explode: bool) -> bool {
    let reach = |id| place(ui, id).is_some_and(|r| r.right() > view.right() - CUBE);
    reach("toolbar") || section.on && reach("section") || explode && reach(mounting::cards::EXPLODE)
}

/// Whether the card called `id`, as it was in the last frame, reaches up to the view cube that is
/// so far down.
pub fn on_the_cube(ui: &Ui, view: Rect, down: f32, id: &str) -> bool {
    let at = view.right_top() + egui::vec2(-CUBE, down);
    let cube = Rect::from_min_size(at, egui::Vec2::splat(CUBE));
    place(ui, id).is_some_and(|card| card.intersects(cube))
}

/// The items of a menu. In a low window they do not all fit, and egui would let the last ones
/// hang out of it.
pub fn menu<R>(ui: &mut Ui, add: impl FnOnce(&mut Ui) -> R) -> R {
    let window = ui.ctx().content_rect().height();
    if window >= LOW {
        return add(ui);
    }
    let area = egui::ScrollArea::vertical().max_height((window - 90.0).max(100.0));
    area.show(ui, add).inner
}

pub struct Tools<'a> {
    pub measuring: bool,
    /// The grid stays while nothing is measured.
    pub grid: bool,
    pub section: &'a mut Section,
    pub scene: &'a Scene,
    pub stage: &'a Stage,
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

/// Where the tools hang. The view cube has the right corner; where the middle is too near to it, go
/// left. Without bars the state of the build is in the left one.
fn hook(ui: &Ui, view: Rect, alone: bool) -> (Align2, egui::Pos2) {
    let own = place(ui, "toolbar").map_or(0.0, |r| r.width());
    if view.width() > (own + 2.0 * CUBE + 8.0).max(760.0) {
        (Align2::CENTER_TOP, view.center_top() + egui::vec2(0.0, 8.0))
    } else {
        // In a slim one the dot is under the tools.
        let beside = alone && !slim(ui);
        let dot = 24.0 + ui.spacing().interact_size.y;
        let left = if beside { dot } else { 8.0 };
        (Align2::LEFT_TOP, view.left_top() + egui::vec2(left, 8.0))
    }
}

/// There are no bars, and no model either: what is left of the tools.
pub fn window_toolbar(ui: &Ui, view: Rect, on_model: &OnModel, out: &mut Vec<Action>) {
    let (pivot, at) = hook(ui, view, true);
    card(ui, view, "toolbar", "View tools", pivot, at, |ui| {
        ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = 4.0;
            window_tools(ui, on_model, out);
        });
    });
}

fn window_tools(ui: &mut Ui, on_model: &OnModel, out: &mut Vec<Action>) {
    if let Some(unread) = on_model.unread {
        message_button(ui, unread, on_model.writing, out);
    }
    // Else it is in the menu of the dot.
    if !slim(ui) {
        screen::button(ui, false);
    }
    model_only_button(ui, true, out);
}

/// How wide the tools are, as icons and with their words.
fn widths(ui: &Ui, tight: bool, alone: Option<&OnModel>) -> [f32; 2] {
    let font = egui::TextStyle::Button.resolve(ui.style());
    let long = |text: &str| {
        let text = text.to_owned();
        let galley = ui
            .painter()
            .layout_no_wrap(text, font.clone(), tokens(ui).text);
        galley.size().x
    };
    let (square, pad) = (ui.spacing().interact_size.y, ui.spacing().button_padding.x);
    let menus: &[&str] = if tight {
        &["View ▾"]
    } else {
        &["View ▾", "Colours ▾"]
    };
    let window = alone.map_or(0, |a| {
        1 + usize::from(a.unread.is_some()) + usize::from(!slim(ui))
    });
    let squares = TOOLS.len() + window;
    let lines = 1 + usize::from(alone.is_some());
    let menus_wide: f32 = menus.iter().map(|m| long(m) + 2.0 * pad).sum();
    let gaps = squares + menus.len() + lines - 1;
    let icons =
        14.0 + squares as f32 * square + menus_wide + lines as f32 * 6.0 + gaps as f32 * GAP;
    let words: f32 = TOOLS.iter().map(|name| long(name) + 8.0).sum();
    [icons, icons + words]
}

/// Between two tools.
const GAP: f32 = 4.0;

const TOOLS: [&str; 5] = ["Measure", "Section", "Explode", "Mounting", "Fit"];

/// Returns where a card hangs below the tools.
pub fn toolbar(
    ui: &Ui,
    view: Rect,
    tools: &mut Tools,
    out: &mut Vec<Action>,
) -> (Align2, egui::Pos2) {
    let tight = tight(ui, view.width());
    let [icons_wide, words_wide] = widths(ui, tight, tools.alone.as_ref());
    // Beside the cube, but on a phone without bars, where they never were.
    let beside = if tools.alone.is_some() { 8.0 } else { CUBE };
    let fits = |wide: f32| 8.0 + wide + beside <= view.width();
    let wide = tools.alone.is_none() && fits(words_wide);
    let few = !fits(icons_wide);
    let (pivot, at) = hook(ui, view, tools.alone.is_some());
    let opacity = match &tools.alone {
        Some(on_model) => {
            let tell = on_model.unread.is_some_and(|n| n > 0);
            let busy = tools.measuring || tools.section.on || tools.stage.tool.is_some();
            let used = !on_model.quiet || busy || tell || ui.ctx().any_popup_open();
            presence(ui, "toolbar", place(ui, "toolbar"), used)
        }
        None => 1.0,
    };
    let name = ("toolbar", "View tools");
    let bar = faint_card(ui, view, opacity, name, pivot, at, |ui| {
        ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = if few { 1.0 } else { GAP };
            if few {
                ui.spacing_mut().button_padding.x = 4.0;
            }
            let tool = |ui: &mut Ui, icon, label: &str, tip: &str, on| {
                if wide {
                    icons::text_button(ui, icon, label, tip, on)
                } else {
                    icons::button(ui, icon, label, tip, on)
                }
            };
            // Off, and why, or what it does.
            let maybe = |ui: &mut Ui, off: Option<&str>, icon, label, tip, on| {
                let tip = off.unwrap_or(tip);
                ui.add_enabled_ui(off.is_none(), |ui| tool(ui, icon, label, tip, on))
                    .inner
            };
            let off = tools.stage.blocks();
            let tip = "Measure from point to point, or between two things (M)";
            if maybe(ui, off, Icon::Ruler, "Measure", tip, tools.measuring).clicked() {
                out.push(Action::Measure(!tools.measuring));
            }
            let tip = "Cut the model open (S)";
            if maybe(ui, off, Icon::Cut, "Section", tip, tools.section.on).clicked() {
                out.push(Action::Section(!tools.section.on));
            }
            let off = mounting::single(tools.scene);
            if few {
                let (label, on) = ("Explode or mounting", tools.stage.tool.is_some());
                let icon = match tools.stage.tool {
                    Some(Tool::Mounting) => Icon::Brick,
                    _ => Icon::Explode,
                };
                let r = maybe(ui, off, icon, label, label, on);
                egui::Popup::menu(&r).show(|ui| {
                    for (which, icon, label, tip) in APART {
                        let (on, act) = tools.stage.press(which);
                        if icons::text_button(ui, icon, label, tip, on).clicked() {
                            out.push(act);
                            ui.close();
                        }
                    }
                });
            } else {
                for (which, icon, label, tip) in APART {
                    let (on, act) = tools.stage.press(which);
                    if maybe(ui, off, icon, label, tip, on).clicked() {
                        out.push(act);
                    }
                }
                ui.separator();
            }
            if tool(ui, Icon::Fit, "Fit", "Show everything (F)", false).clicked() {
                out.push(Action::Fit);
            }
            let quiet = &mut ui.visuals_mut().widgets.inactive;
            quiet.weak_bg_fill = egui::Color32::TRANSPARENT;
            ui.menu_button("View ▾", |ui| {
                menu(ui, |ui| {
                    view_menu(ui, tools, out);
                    if tight {
                        ui.separator();
                        ui.weak("Colours");
                        colors_menu(ui, tools.color_by, out);
                    }
                });
            });
            if !tight {
                ui.menu_button("Colours ▾", |ui| colors_menu(ui, tools.color_by, out));
            }
            if let Some(on_model) = &tools.alone {
                if !few {
                    ui.separator();
                }
                window_tools(ui, on_model, out);
            }
        });
    });
    let under = egui::pos2(at.x, bar.response.rect.max.y + 6.0);
    if tools.section.on {
        card(ui, view, "section", "Section", pivot, under, |ui| {
            if tight {
                ui.set_width((view.width() - 30.0).min(360.0));
            }
            section(ui, tools, view.width(), out);
        });
    }
    (pivot, under)
}

fn view_menu(ui: &mut Ui, tools: &Tools, out: &mut Vec<Action>) {
    // Seven lines as high as a finger are too many, and there are no keys to name.
    let fingers = theme::fingers(ui.ctx());
    let mut one = |ui: &mut Ui, i: usize| {
        let (view, name) = VIEWS[i];
        let mut b = egui::Button::new(name);
        if !fingers {
            b = b.shortcut_text((i + 1).to_string());
        }
        if ui.add(b).accessible_name(name).clicked() {
            out.push(Action::Look(view));
            ui.close();
        }
    };
    if fingers {
        ui.set_max_width(230.0);
        one(ui, 0);
        for pair in [1, 3, 5] {
            ui.columns(2, |half| {
                for (k, ui) in half.iter_mut().enumerate() {
                    one(ui, pair + k);
                }
            });
        }
    } else {
        (0..VIEWS.len()).for_each(|i| one(ui, i));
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
    let mut grid = tools.grid;
    let r = ui.checkbox(&mut grid, "Grid");
    let tip = "Shown while you measure points. Tick this to keep it on";
    if r.on_hover_text(tip).changed() {
        out.push(Action::Measuring(Act::KeepGrid(grid)));
    }
    if fingers {
        // They do not scroll the model.
        return;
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
}

fn colors_menu(ui: &mut Ui, color_by: ColorBy, out: &mut Vec<Action>) {
    for (by, name) in [
        (ColorBy::Part, "One per part"),
        (ColorBy::Feature, "One per step"),
        (ColorBy::Plain, "All the same"),
    ] {
        if ui.radio(color_by == by, name).clicked() {
            out.push(Action::Colors(by));
            ui.close();
        }
    }
}

/// The button that takes the panels away, in words.
pub fn model_only_words(ui: &mut Ui, out: &mut Vec<Action>) {
    let label = "Model only";
    if icons::text_button(ui, Icon::ModelOnly, label, label, false).clicked() {
        out.push(Action::ModelOnly(true));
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
    count(ui, r.rect, unread);
    if r.clicked() {
        out.push(Action::Write(!on));
    }
}

/// So many things nobody has read, at the corner of a button.
pub fn count(ui: &Ui, button: Rect, unread: usize) {
    if unread == 0 {
        return;
    }
    let t = tokens(ui);
    let at = button.right_top() + egui::vec2(-5.0, 6.0);
    ui.painter().circle_filled(at, 6.5, t.accent);
    let font = egui::FontId::proportional(10.0);
    let n = unread.min(9).to_string();
    (ui.painter()).text(at, Align2::CENTER_CENTER, n, font, t.on_accent);
}

fn section(ui: &mut Ui, tools: &mut Tools, view: f32, out: &mut Vec<Action>) {
    let t = tokens(ui);
    let s = &mut *tools.section;
    let tight = tight(ui, view);
    ui.horizontal(|ui| {
        ui.spacing_mut().item_spacing.x = 4.0;
        across(ui, s, out);
        if tight {
            let end = egui::Layout::right_to_left(egui::Align::Center);
            ui.with_layout(end, |ui| {
                close_section(ui, out);
                flip(ui, s);
            });
        } else {
            ui.separator();
            position(ui, s, (view - 450.0).clamp(60.0, 180.0));
            flip(ui, s);
            close_section(ui, out);
        }
    });
    if tight {
        ui.horizontal(|ui| {
            let rest = NUMBER + 2.0 * ui.spacing().item_spacing.x;
            position(ui, s, (ui.available_width() - rest).max(60.0));
        });
    }
    if let Some(ask) = s.ask {
        let why = match ask {
            Ask::Click => "",
            Ask::Sphere => "A sphere has no flat side to cut along. ",
            Ask::FreeForm => "This face is curved freely, no plane goes along it. ",
        };
        let ask = words::keys(ui, "Click a flat face or a bore.");
        ui.colored_label(t.accent, format!("{why}{ask}"));
    }
    if s.misses() {
        ui.colored_label(
            t.warn,
            "The plane misses the model, so nothing is cut. Move the slider.",
        );
    }
}

/// Which way the cut goes.
fn across(ui: &mut Ui, s: &Section, out: &mut Vec<Action>) {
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
}

/// Where the cut is: a slider so wide, and the number.
fn position(ui: &mut Ui, s: &mut Section, slider: f32) {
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
    let size = egui::vec2(NUMBER, ui.spacing().interact_size.y);
    let number = egui::DragValue::new(&mut value)
        .speed(((hi - lo) / 400.0).max(0.001))
        .fixed_decimals(2)
        .custom_formatter(|v, _| format!("{v:.2}"))
        .suffix(" mm");
    let (r, text) = number_field(ui, number, |ui, number| ui.add_sized(size, number));
    r.accessible_name("Section position");
    if let Some(number) = text.and_then(|text| typed(&text, "mm")) {
        s.move_to(number, false);
    } else if value != before {
        s.move_to(value, true);
    }
}

fn flip(ui: &mut Ui, s: &mut Section) {
    if icons::button(ui, Icon::Flip, "Keep the other side", "", false).clicked() {
        s.flipped = !s.flipped;
    }
}

fn close_section(ui: &mut Ui, out: &mut Vec<Action>) {
    let (label, tip) = ("Close the section", "Close the section (S)");
    if icons::button(ui, Icon::Close, label, tip, false).clicked() {
        out.push(Action::Section(false));
    }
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
