//! The panel of the measuring tool: how it works at the moment, and its results.

use datum_view_proto::{NamedView, SnapKind};
use egui::{Align2, Rect, RichText, Ui};

use super::board::{view_name, Ask, Choice};
use super::{waits, Act, Entry, Measure, Run, Things, Trust, SNAPS};
use crate::app::icons::{self, Icon};
use crate::app::overlay::{self, card};
use crate::app::theme::{self, small_button, tokens};
use crate::app::{words, Action, SLIM};
use crate::viewport::Shape;

/// What the panel has to know besides the tool.
pub struct Around {
    pub online: bool,
    /// Nobody reads messages here.
    pub alone: bool,
    /// The model is cut open.
    pub cut: bool,
}

/// With less room than this the card would lie over the tools or say nothing. That is so on a small
/// phone with the parts open and the model cut; what it says is one tap away.
const LEAST: f32 = 64.0;

/// Over the view, for when the panel on the right is not there. It hides some of the model, so the
/// settings are put away until somebody wants them. `top`: so much of `view` has the tools. The
/// result the pointer is on.
pub fn floating(
    ui: &Ui,
    view: Rect,
    top: f32,
    m: &Measure,
    around: &Around,
    out: &mut Vec<Action>,
) -> Option<usize> {
    // Between the tools and the edge, with what is around the card itself.
    let room = view.height() - top - 36.0;
    if room < LEAST {
        return None;
    }
    let at = view.left_bottom() + egui::vec2(8.0, -8.0);
    let pivot = Align2::LEFT_BOTTOM;
    card(ui, view, "measure", "Measure", pivot, at, |ui| {
        ui.set_width(278.0);
        // In a slim view it lies on the model and not beside it.
        let share = if view.width() < SLIM { 0.42 } else { 1.0 };
        let room = room.min(view.height() * share);
        egui::ScrollArea::vertical()
            .max_height(room)
            // The card is as high as what was in it. Left to itself the list takes what it finds,
            // and so never grows.
            .min_scrolled_height(room)
            .auto_shrink([false, true])
            .show(ui, |ui| {
                head(ui, m, out);
                if !m.things {
                    ui.horizontal(|ui| {
                        ways(ui, m, out);
                        let r = ui.selectable_label(m.settings, "Snaps and grid");
                        if r.clicked() {
                            out.push(Action::Measuring(Act::Settings(!m.settings)));
                        }
                    });
                    if m.settings {
                        snaps(ui, m, out);
                        grid(ui, m, around, out);
                    }
                }
                results(ui, m, around, out)
            })
            .inner
    })
    .inner
}

/// The results stay in the view when the tool is closed: how to get back to them, and rid of
/// them.
pub fn kept(ui: &Ui, view: Rect, m: &Measure, out: &mut Vec<Action>) {
    let at = view.left_bottom() + egui::vec2(8.0, -36.0);
    let pivot = Align2::LEFT_BOTTOM;
    card(ui, view, "kept", "Results of measuring", pivot, at, |ui| {
        ui.horizontal(|ui| {
            ui.label(words::some(m.entries.len(), "measurement"));
            if small_button(ui, "Show").clicked() {
                out.push(Action::Measure(true));
            }
            let label = "Remove all measurements";
            if icons::button(ui, Icon::Close, label, "", false).clicked() {
                out.push(Action::ClearMeasures);
            }
        });
    });
}

/// How to go on, how to stop, and the settings.
pub fn title(ui: &mut Ui, m: &Measure, around: &Around, out: &mut Vec<Action>) {
    head(ui, m, out);
    if !m.things {
        ui.horizontal(|ui| ways(ui, m, out));
        snaps(ui, m, out);
        grid(ui, m, around, out);
    }
}

fn head(ui: &mut Ui, m: &Measure, out: &mut Vec<Action>) {
    let t = tokens(ui);
    ui.horizontal(|ui| {
        ui.label(RichText::new("Measure").heading().color(t.strong));
        ui.add_space(4.0);
        for (things, name, tip) in [
            (false, "Points", "From any point to any other"),
            (
                true,
                "Things",
                "Between whole faces, edges or parts: the smallest distance, the distance of \
                 axes, an angle; or the size of one",
            ),
        ] {
            let r = ui.selectable_label(m.things == things, name);
            if r.on_hover_text(tip).clicked() && m.things != things {
                out.push(Action::Measuring(Act::Things(things)));
            }
        }
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            let tip = words::keys(ui, "Stop measuring (Esc). The results stay in the view");
            if icons::button(ui, Icon::Close, "Stop measuring", &tip, false).clicked() {
                out.push(Action::Measure(false));
            }
        });
    });
    let mut hint = words::keys(ui, hint(m));
    if theme::fingers(ui.ctx()) {
        hint = hint.replace("Enter ends the path", "Path again ends it");
    }
    let hint = egui::Label::new(RichText::new(hint).color(t.strong)).wrap();
    let begun = m.busy() || m.things && m.half;
    if !theme::fingers(ui.ctx()) || !begun {
        ui.add(hint);
        return;
    }
    // Without a keyboard there is no Esc.
    ui.horizontal(|ui| {
        let button = ui.spacing().interact_size.y + ui.spacing().item_spacing.x;
        let room = ui.available_width() - button;
        ui.scope(|ui| {
            ui.set_width(room);
            ui.add(hint);
        });
        if icons::button(ui, Icon::Reset, "One step back", "", false).clicked() {
            out.push(Action::Measuring(Act::Back));
        }
    });
}

fn hint(m: &Measure) -> &'static str {
    if m.things {
        return if m.half {
            "Click a second thing for the distance to it."
        } else if m.entries.is_empty() {
            "Click a corner, an edge, a face, or a name in the tree."
        } else {
            "Click again to measure something else."
        };
    }
    match m.board.ask {
        Some(Ask::Point) => return "Click the point the grid is to go through.",
        Some(Ask::Face) => return "Click a flat face to put the grid on it.",
        Some(Ask::FlatFace) => return "That face is not flat. Click a flat one.",
        None => {}
    }
    if m.lift.is_some() {
        return "Move straight up or down and click the height.";
    }
    let clicked = m.open.as_ref().map_or(0, |r| r.points.len());
    match (m.shape, clicked) {
        (Shape::Line, 0) => "Click a point, on the model or beside it.",
        (Shape::Line, _) => "Click the second point.",
        (Shape::Path, 0) => "Click the first point of the path.",
        (Shape::Path, _) => "Click the next point. Enter ends the path.",
        (Shape::Angle, 0) => "Click a point on one side of the angle.",
        (Shape::Angle, 1) => "Click the corner of the angle.",
        (Shape::Angle, _) => "Click a point on the other side.",
    }
}

/// The two other things points can be put together to.
fn ways(ui: &mut Ui, m: &Measure, out: &mut Vec<Action>) {
    ui.spacing_mut().item_spacing.x = 4.0;
    let on = m.shape == Shape::Path;
    let goes_on = m.open.is_some() || matches!(m.entries.last(), Some(Entry::Points(_)));
    let name = if goes_on && !on { "Go on" } else { "Path" };
    let tip = "From the last point to the next, the lengths added up (C)";
    if ui.selectable_label(on, name).on_hover_text(tip).clicked() {
        out.push(Action::Measuring(Act::Path));
    }
    let tip = "Between two directions from a corner: three clicks (A)";
    let r = ui.selectable_label(m.shape == Shape::Angle, "Angle");
    if r.on_hover_text(tip).clicked() {
        out.push(Action::Measuring(Act::Angle));
    }
}

/// Short for the row of switches, in full for whoever cannot see it, and what it means.
fn snap_words(kind: SnapKind) -> [&'static str; 3] {
    match kind {
        SnapKind::End => ["End", "Snap to ends", "Corners and ends of edges"],
        SnapKind::Mid => ["Mid", "Snap to middles", "The middle of an edge"],
        SnapKind::Center => [
            "Center",
            "Snap to centers",
            "The middle of a circle or arc, also with the pointer on its rim or in the bore",
        ],
        SnapKind::Quad => [
            "Quad",
            "Snap to quadrants",
            "The outermost points of a circle along X, Y and Z",
        ],
        SnapKind::Intersection => [
            "Int",
            "Snap to intersections",
            "Where edges cross each other or the cut",
        ],
        SnapKind::Perpendicular => [
            "Perp",
            "Snap to perpendiculars",
            "Square from the point before onto an edge or face",
        ],
        SnapKind::Tangent => [
            "Tan",
            "Snap to tangents",
            "Where a line from the point before touches a circle",
        ],
        SnapKind::Edge => [
            "Edge",
            "Snap to edges",
            "Any point on an edge or on the outline of a cut",
        ],
        SnapKind::Grid => [
            "Grid",
            "Snap to the grid",
            "In empty space only the crossings of the grid",
        ],
        SnapKind::Face | SnapKind::Cut | SnapKind::Free => ["", "", ""],
    }
}

fn snaps(ui: &mut Ui, m: &Measure, out: &mut Vec<Action>) {
    let t = tokens(ui);
    ui.horizontal_wrapped(|ui| {
        ui.spacing_mut().item_spacing = egui::vec2(2.0, 2.0);
        ui.label(RichText::new("Snap ").color(t.weak));
        for kind in SNAPS {
            let [name, label, tip] = snap_words(kind);
            let on = m.snaps.has(kind);
            let r = ui.selectable_label(on, RichText::new(name).small());
            let r = r.accessible_name(label).on_hover_text(tip);
            if r.clicked() {
                out.push(Action::Measuring(Act::Snap(kind, !on)));
            }
        }
    });
    if theme::fingers(ui.ctx()) {
        return;
    }
    let up = match ui.ctx().os().is_mac() {
        true => "⌘",
        false => "Ctrl",
    };
    let keys = words::keys(
        ui,
        "Hold Alt: no snapping. Shift: along an axis. Tab: keep the direction. ",
    );
    let keys = format!("{keys}{up} + click: up from the grid.");
    ui.add(egui::Label::new(RichText::new(keys).small().color(t.weak)).wrap());
}

fn grid(ui: &mut Ui, m: &Measure, around: &Around, out: &mut Vec<Action>) {
    let t = tokens(ui);
    let b = &m.board;
    let mut push = |act| out.push(Action::Measuring(act));
    ui.horizontal(|ui| {
        ui.label(RichText::new("Grid").color(t.weak))
            .on_hover_text("Where nothing is under the pointer, a point lies on this plane");
        let shown = match b.choice {
            Choice::Auto => format!("{}, auto", b.name()),
            _ => b.name(),
        };
        let planes = |ui: &mut Ui| {
            let r = ui.radio(b.choice == Choice::Auto, "Automatic");
            if r.on_hover_text("The one that faces you best").clicked() {
                push(Act::Plane(Choice::Auto));
                ui.close();
            }
            for view in [
                NamedView::Top,
                NamedView::Bottom,
                NamedView::Front,
                NamedView::Back,
                NamedView::Right,
                NamedView::Left,
            ] {
                let across = match view {
                    NamedView::Top | NamedView::Bottom => "XY",
                    NamedView::Front | NamedView::Back => "XZ",
                    _ => "YZ",
                };
                let choice = Choice::View(view);
                let name = format!("{} ({across})", view_name(view));
                if ui.radio(b.choice == choice, name).clicked() {
                    push(Act::Plane(choice));
                    ui.close();
                }
            }
        };
        let choose = ui.menu_button(format!("{shown} ▾"), |ui| overlay::menu(ui, planes));
        choose.response.on_hover_text("Which way the grid lies");
        let place = ui.menu_button("Place ▾", |ui| {
            if ui.button("Through a point…").clicked() {
                push(Act::AskPlane(Ask::Point));
                ui.close();
            }
            if ui.button("On a flat face…").clicked() {
                push(Act::AskPlane(Ask::Face));
                ui.close();
            }
            if around.cut && ui.button("On the cut").clicked() {
                push(Act::Plane(Choice::Cut));
                ui.close();
            }
            let home = egui::Button::new("Back to the world's origin");
            if ui.add_enabled(!b.is_home(), home).clicked() {
                push(Act::PlaneHome);
                ui.close();
            }
        });
        place.response.on_hover_text("Where the grid lies");
    });
}

/// All of them, the newest on top, where one looks for it. The one the pointer is on.
pub fn results(ui: &mut Ui, m: &Measure, around: &Around, out: &mut Vec<Action>) -> Option<usize> {
    if let Some(run) = m.open.as_ref().filter(|r| r.shape == Shape::Path) {
        if run.points.len() > 1 {
            ui.separator();
            ui.horizontal(|ui| number(ui, &run.shown().unwrap_or_default(), run.label()));
            rows(ui, &run.rows());
        }
    }
    let mut hovered = None;
    for (i, e) in m.entries.iter().enumerate().rev() {
        ui.separator();
        let newest = i + 1 == m.entries.len();
        let chosen = m.selected == Some(i);
        let sense = egui::UiBuilder::new()
            .id_salt(("result", i))
            .sense(egui::Sense::click());
        let r = ui.scope_builder(sense, |ui| {
            ui.set_min_width(ui.available_width());
            // A click on its words is a click on the result. To copy there are buttons.
            ui.style_mut().interaction.selectable_labels = false;
            let at_hand = chosen || m.hovered == Some(i);
            if at_hand {
                let t = tokens(ui);
                let place = ui.max_rect().intersect(ui.clip_rect());
                let bar = Rect::from_min_size(place.min, egui::vec2(2.0, 18.0));
                ui.painter()
                    .rect_filled(bar.translate(egui::vec2(-6.0, 1.0)), 1.0, t.accent);
            }
            match e {
                Entry::Things(e) => things(ui, e, i, around, out),
                Entry::Points(r) => points(ui, r, i, around, out),
            }
            if newest || chosen {
                tools(ui, e, i, around, out);
            }
        });
        let name = format!("Measurement {}", i + 1);
        let tip = "Click to keep it marked in the view";
        r.response
            .widget_info(|| egui::WidgetInfo::selected(egui::Role::Button, true, chosen, &name));
        // Not `hovered`: the pointer may be on a button of it.
        if r.response.contains_pointer() {
            hovered = Some(i);
        }
        if r.response.on_hover_text_at_pointer(tip).clicked() {
            out.push(Action::Measuring(Act::Select(i)));
        }
    }
    if m.entries.len() > 1 {
        ui.separator();
        if small_button(ui, "Remove all").clicked() {
            out.push(Action::ClearMeasures);
        }
    }
    hovered
}

/// What to do with a result.
fn tools(ui: &mut Ui, e: &Entry, i: usize, around: &Around, out: &mut Vec<Action>) {
    let Some(number) = e.number() else {
        return;
    };
    ui.horizontal_wrapped(|ui| {
        ui.spacing_mut().item_spacing.x = 4.0;
        let r = small_button(ui, "Copy").accessible_name("Copy number");
        if r.on_hover_text(&number).clicked() {
            out.push(Action::Copy(number));
        }
        let line = e.line();
        if small_button(ui, "Copy all").on_hover_text(&line).clicked() {
            out.push(Action::Copy(line));
        }
        if !around.alone {
            let r = small_button(ui, "Add to message");
            let tip = "The agent gets the number, both places and what they lie on";
            if r.on_hover_text(tip).clicked() {
                out.push(Action::Measuring(Act::Attach(i)));
            }
        }
    });
}

fn heading(ui: &mut Ui, what: &str, i: usize, out: &mut Vec<Action>) {
    let t = tokens(ui);
    ui.horizontal_top(|ui| {
        let size = egui::vec2(ui.available_width() - 32.0, 0.0);
        let down = egui::Layout::top_down(egui::Align::Min);
        ui.allocate_ui_with_layout(size, down, |ui| {
            ui.set_min_width(size.x);
            ui.add(egui::Label::new(RichText::new(what).small().color(t.weak)).wrap());
        });
        if icons::button(ui, Icon::Close, "Remove this measurement", "", false).clicked() {
            out.push(Action::Unmeasure(i));
        }
    });
}

fn number(ui: &mut Ui, value: &str, label: &str) {
    let t = tokens(ui);
    ui.label(RichText::new(value).heading().color(t.strong));
    ui.label(RichText::new(label).color(t.weak));
}

fn rows(ui: &mut Ui, rows: &[(&'static str, String)]) {
    let t = tokens(ui);
    ui.spacing_mut().interact_size.y = 0.0;
    egui::Grid::new("details")
        .num_columns(2)
        .spacing([12.0, 2.0])
        .show(ui, |ui| {
            for (label, value) in rows {
                ui.label(RichText::new(*label).color(t.weak));
                ui.add(egui::Label::new(value).wrap());
                ui.end_row();
            }
        });
}

/// The number is exact, or will be soon.
fn trust(ui: &mut Ui, trust: &Trust, waiting: bool) {
    let t = tokens(ui);
    match trust {
        Trust::Exact => {
            ui.colored_label(t.ok, "exact").on_hover_text(
                "From the exact curves and surfaces, not from the triangles on screen",
            );
        }
        Trust::ByEye => {
            ui.colored_label(t.weak, "by eye").on_hover_text(
                "You chose a place yourself, on a face, an edge, a cut or in empty space, or put \
                     the cut there by hand. \
                     Between the two places the number is exact",
            );
        }
        Trust::Rough(_) => {
            ui.colored_label(t.warn, "estimate");
        }
        Trust::Estimate => {
            ui.colored_label(t.warn, "estimate")
                .on_hover_text("From the triangles on screen; the exact number follows");
            if waiting {
                ui.add(egui::Spinner::new().size(12.0));
            }
        }
    }
}

fn not_exact(ui: &mut Ui, known: &Trust, online: bool) {
    let t = tokens(ui);
    if let Trust::Rough(why) = known {
        let why = why.trim_end_matches('.');
        ui.colored_label(t.error, format!("No exact value: {why}."));
    } else if *known == Trust::Estimate && !online {
        ui.weak("The exact value follows when the connection is back.");
    }
}

fn points(ui: &mut Ui, r: &Run, i: usize, around: &Around, out: &mut Vec<Action>) {
    let names: Vec<String> = r.points.iter().map(|p| p.name()).collect();
    heading(ui, &names.join(" → "), i, out);
    let known = r.trust();
    ui.horizontal(|ui| {
        number(ui, &r.shown().unwrap_or_default(), r.label());
        trust(ui, &known, waits(r));
    });
    not_exact(ui, &known, around.online);
    rows(ui, &r.rows());
}

fn things(ui: &mut Ui, e: &Things, i: usize, around: &Around, out: &mut Vec<Action>) {
    let from = match &e.names.1 {
        Some(to) => format!("{} → {to}", e.names.0),
        None => e.names.0.clone(),
    };
    heading(ui, &from, i, out);
    let known = match &e.exact {
        Some(Ok(_)) => Trust::Exact,
        Some(Err(why)) => Trust::Rough(why.clone()),
        None => Trust::Estimate,
    };
    ui.horizontal(|ui| {
        if let Some((label, value)) = e.headline() {
            number(ui, &value, &label.to_lowercase());
        }
        trust(ui, &known, e.waiting());
    });
    not_exact(ui, &known, around.online);
    rows(ui, &e.details());
}
