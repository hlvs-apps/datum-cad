//! The panel on the right: everything known about what is selected.

use datum_view_proto::{read_from_file, ChainStep, Node, PickScope, Scene, SourceRef, Surface};
use egui::{RichText, Ui};

use super::icons::{self, Icon};
use super::selection::{Pick, Selection};
use super::theme::{self, tokens};
use super::{words, Action};
use crate::scroll::Scrolling;

/// What the list of keys and gestures depends on.
pub struct Hints {
    /// There is no agent to write to.
    pub alone: bool,
    pub scrolling: Scrolling,
}

pub fn show(
    ui: &mut Ui,
    scene: &Scene,
    selection: &Selection,
    hints: &Hints,
    out: &mut Vec<Action>,
) {
    let Some(pick) = selection.picks.last() else {
        nothing(ui, hints);
        return;
    };
    let Some(node) = scene.nodes.get(pick.node as usize) else {
        return;
    };
    let t = tokens(ui);
    if selection.picks.len() > 1 {
        ui.weak(format!(
            "{} things are selected. This is the last one.",
            selection.picks.len()
        ));
    }
    breadcrumb(ui, scene, pick, out);
    ui.add_space(4.0);

    let of_face = pick.scope == PickScope::Face;
    let face = pick.face.and_then(|f| scene.faces.get(f as usize));
    let title = title(scene, pick, node);
    ui.add(egui::Label::new(RichText::new(title).heading().color(t.strong)).wrap());
    ui.label(RichText::new(what_it_is(scene, pick, node)).color(t.weak));
    if let (Some(f), true) = (
        face,
        of_face || node.role == datum_view_proto::NodeRole::Feature,
    ) {
        if !f.exact {
            no_exact_line(ui, node);
        }
    }
    ui.horizontal_wrapped(|ui| {
        if icons::text_button(
            ui,
            Icon::Copy,
            "Copy reference",
            "Copy the line and the name, to paste anywhere",
            false,
        )
        .clicked()
        {
            out.push(Action::Copy(words::reference(
                &node.name,
                node.source.as_ref(),
                &node.chain,
            )));
        }
        if icons::text_button(
            ui,
            Icon::Zoom,
            "Zoom",
            "Zoom to it (double-click does the same)",
            false,
        )
        .clicked()
        {
            out.push(Action::Zoom(pick.node));
        }
    });

    section(ui, "Source");
    match &node.source {
        Some(at) => source(ui, at),
        None => {
            ui.weak(
                "No line of the source makes this directly: a bought part or a generated body.",
            );
        }
    }
    if !node.chain.is_empty() {
        section(ui, "How it got there");
        for step in node.chain.iter().rev() {
            chain_row(ui, step);
        }
    }

    if let Some(f) = face {
        let title = if of_face { "Face" } else { "Face you clicked" };
        section(ui, title);
        facts(ui, title, FACT, |row| {
            if !of_face {
                row("Kind", words::surface_name(&f.surface));
            }
            for (label, value) in words::surface_facts(&f.surface) {
                row(label, value);
            }
            row("Area", format!("{} mm²", words::num(f.area)));
        });
        if !of_face {
            let tip = "Talk about this one face instead of the whole (Alt + click)";
            let tip = words::keys(ui, tip);
            if theme::small_button(ui, "Select only this face")
                .on_hover_text(tip)
                .clicked()
            {
                out.push(Action::OnlyFace);
            }
        }
    }
    if let Some(p) = pick.point {
        facts(ui, "point", FACT, |row| row("Clicked at", words::point(p)));
    }
    if let Some(b) = node.bbox {
        section(ui, "Outer box");
        facts(ui, "box", FACT, |row| {
            row("Size", words::size(&b));
            row("From", words::point(b.min));
            row("To", words::point(b.max));
        });
    }
}

/// The same in short, for a card over the model: what it is, where it is made, and the numbers
/// one asks for first.
pub fn brief(ui: &mut Ui, scene: &Scene, selection: &Selection) {
    let Some(pick) = selection.picks.last() else {
        return;
    };
    let Some(node) = scene.nodes.get(pick.node as usize) else {
        return;
    };
    let t = tokens(ui);
    let title = title(scene, pick, node);
    ui.add(egui::Label::new(RichText::new(title).color(t.strong).size(15.0)).wrap());
    let mut what = what_it_is(scene, pick, node);
    if selection.picks.len() > 1 {
        what += &format!(". The last of {}", selection.picks.len());
    }
    ui.add(egui::Label::new(RichText::new(what).small().color(t.weak)).wrap());
    if let Some(at) = &node.source {
        ui.label(RichText::new(words::place(at)).monospace().color(t.accent));
    }
    facts(ui, "brief", 56.0, |row| {
        let face = pick.face.and_then(|f| scene.faces.get(f as usize));
        let flat = face.is_some_and(|f| matches!(f.surface, Surface::Plane { .. }));
        // Of a face how it lies, of a bore its diameter. A flat side of a part says little.
        let most = match (pick.scope, flat) {
            (PickScope::Face, _) => 2,
            (_, false) => 1,
            (_, true) => 0,
        };
        let all = face.map(|f| words::surface_facts(&f.surface));
        for (label, value) in all.into_iter().flatten().take(most) {
            row(label, value);
        }
        match (pick.scope, face, &node.bbox) {
            (PickScope::Face, Some(f), _) => row("Area", format!("{} mm²", words::num(f.area))),
            (_, _, Some(b)) => row("Size", words::size(b)),
            _ => {}
        }
    });
}

fn title(scene: &Scene, pick: &Pick, node: &Node) -> String {
    let face = pick.face.and_then(|f| scene.faces.get(f as usize));
    match (pick.scope, face) {
        (PickScope::Face, Some(f)) => words::surface_name(&f.surface),
        _ => node.name.clone(),
    }
}

fn nothing(ui: &mut Ui, hints: &Hints) {
    let t = tokens(ui);
    ui.add_space(6.0);
    ui.label(RichText::new("Nothing selected").heading().color(t.strong));
    ui.add_space(2.0);
    let what = "Click anything in the 3D view to see which line of the source made it.";
    ui.label(words::keys(ui, what));
    ui.add_space(10.0);
    let agent = !hints.alone;
    if theme::fingers(ui.ctx()) {
        let gestures = [
            ("Tap", true, "the step under the finger"),
            ("Hold", agent, "one more, for “align this with that”"),
            ("Tap beside it", true, "nothing selected"),
            ("Tap twice", true, "zoom to it"),
            ("One finger", true, "turn"),
            ("Two fingers", true, "move and zoom"),
            ("Hold a part's name", true, "hide it, show only it"),
        ];
        key_list(ui, &gestures);
        return;
    }
    let touchpad = hints.scrolling != Scrolling::Mouse;
    let pressed = touchpad && ui.ctx().os().is_mac();
    let keys = [
        ("Click", true, "the step under the pointer"),
        ("Alt + click", true, "just that face"),
        (
            "Shift + click",
            agent,
            "one more, for “align this with that”",
        ),
        ("Esc", true, "one step back"),
        ("Double-click", true, "zoom to it"),
        ("Two fingers pressed, drag", pressed, "turn, as in Rhino"),
        ("Right button, drag", !pressed, "turn, as in Rhino"),
        ("Shift + drag", true, "move"),
        ("Two fingers", touchpad, "move"),
        (
            "Shift + two fingers",
            touchpad,
            "turn around what is under the pointer",
        ),
        ("Pinch or wheel", true, "zoom"),
        ("M", true, "measure"),
        ("S", true, "section"),
        ("E, B", true, "pull apart, mounting steps"),
        ("Drag its arrow", true, "move the cut, with Shift finely"),
        ("F", true, "fit everything"),
        ("1 to 7", true, "standard views"),
        ("/", agent, "write to the agent"),
        ("P, D", true, "the parts, the details"),
        ("Shift + F", true, "full screen"),
        ("O", true, "the model only"),
    ];
    key_list(ui, &keys);
}

/// What does what; only the lines that are true here.
fn key_list(ui: &mut Ui, keys: &[(&str, bool, &str)]) {
    let t = tokens(ui);
    ui.spacing_mut().interact_size.y = 0.0;
    egui::Grid::new("keys")
        .num_columns(2)
        .spacing([12.0, 5.0])
        .show(ui, |ui| {
            for (key, _, what) in keys.iter().filter(|k| k.1) {
                let key = words::keys(ui, key);
                ui.label(RichText::new(key).color(t.strong));
                ui.add(egui::Label::new(RichText::new(*what).color(t.weak)).wrap());
                ui.end_row();
            }
        });
}

/// What the selection is inside of, outermost first; every entry selects that level.
fn breadcrumb(ui: &mut Ui, scene: &Scene, pick: &Pick, out: &mut Vec<Action>) {
    let t = tokens(ui);
    let mut path = scene.path(pick.node);
    // The title under it names the selection itself; a face is inside its step.
    if pick.scope != PickScope::Face {
        path.pop();
    }
    if path.is_empty() {
        return;
    }
    ui.horizontal_wrapped(|ui| {
        ui.spacing_mut().item_spacing = egui::vec2(3.0, 0.0);
        ui.spacing_mut().button_padding = egui::vec2(3.0, 1.0);
        ui.spacing_mut().interact_size.y = theme::in_line(ui, 20.0);
        // A part made of twenty cuts has twenty levels. The near ones matter, and the tree has
        // them all.
        let left_out = if path.len() > 6 { path.len() - 5 } else { 0 };
        for (i, n) in path.iter().copied().enumerate() {
            if i == 1 && left_out > 0 {
                let name = |n: &u32| scene.nodes[*n as usize].name.as_str();
                let names: Vec<_> = path[1..=left_out].iter().map(name).collect();
                ui.label(RichText::new("… ›").color(t.weak))
                    .on_hover_text(names.join(" › "));
            }
            if (1..=left_out).contains(&i) {
                continue;
            }
            let name = &scene.nodes[n as usize].name;
            let label = format!("Go up to {name}");
            let b = egui::Button::new(RichText::new(name).color(t.accent)).frame(false);
            let r = ui.add(b).accessible_name(&label).on_hover_text(label);
            if r.clicked() {
                out.push(Action::UpTo(n));
            }
            ui.label(RichText::new("›").color(t.weak));
        }
    });
}

fn what_it_is(scene: &Scene, pick: &Pick, node: &Node) -> String {
    use datum_view_proto::NodeRole::*;
    if pick.scope == PickScope::Face {
        return format!("A face made by {}", node.name);
    }
    let mut text = match node.role {
        Group => "A group of parts".to_owned(),
        Part => "A part".to_owned(),
        Feature => match scene.part_of(pick.node) {
            Some(p) => format!("A step of {}", scene.nodes[p as usize].name),
            None => "A step".to_owned(),
        },
    };
    if node.kind != node.name && !node.kind.is_empty() {
        text += &format!(", made with {}", node.kind);
    }
    if let Some(c) = node.copy {
        text += &format!(", copy {} of a pattern", c + 1);
    }
    text
}

/// Why the line named here is not the one that drew this face.
fn no_exact_line(ui: &mut Ui, node: &Node) {
    let t = tokens(ui);
    let (what, why) = if read_from_file(&node.kind) {
        (
            "from a file",
            "This body comes from a file, datum did not build it. So no source line belongs to a \
             single face; the line named here is the one that reads the file.",
        )
    } else {
        (
            "approximate",
            "The operation that made this face does not record which of its inputs it came from. \
             So this names the operation itself, and the exact line may be one of those inside it.",
        )
    };
    egui::Frame::new()
        .stroke(egui::Stroke::new(1.0, t.warn))
        .corner_radius(6)
        .inner_margin(egui::Margin::symmetric(8, 4))
        .show(ui, |ui| {
            ui.label(RichText::new(what).color(t.warn));
            ui.label(RichText::new(why).small().color(t.weak));
        });
}

fn section(ui: &mut Ui, title: &str) {
    ui.add_space(8.0);
    let t = tokens(ui);
    ui.label(RichText::new(title).small().color(t.weak));
    ui.add_space(-2.0);
}

/// How wide the labels of the facts are, so that those of one section stand under the others'.
const FACT: f32 = 76.0;

/// Label and value rows that line up.
fn facts(ui: &mut Ui, id: &str, label: f32, add: impl FnOnce(&mut dyn FnMut(&str, String))) {
    let t = tokens(ui);
    ui.spacing_mut().interact_size.y = 0.0;
    egui::Grid::new(("facts", id))
        .num_columns(2)
        .spacing([12.0, 3.0])
        .min_col_width(label)
        .show(ui, |ui| {
            add(&mut |label, value| {
                ui.label(RichText::new(label).color(t.weak));
                ui.add(egui::Label::new(RichText::new(value).color(t.text)).wrap());
                ui.end_row();
            });
        });
}

fn source(ui: &mut Ui, at: &SourceRef) {
    let t = tokens(ui);
    ui.label(RichText::new(words::place(at)).monospace().color(t.accent));
    if !at.excerpt.is_empty() {
        egui::Frame::new()
            .fill(t.well)
            .corner_radius(5)
            .inner_margin(egui::Margin::symmetric(8, 5))
            .show(ui, |ui| {
                ui.set_width(ui.available_width());
                ui.add(
                    egui::Label::new(RichText::new(&at.excerpt).monospace().color(t.text)).wrap(),
                );
            });
    }
}

fn chain_row(ui: &mut Ui, step: &ChainStep) {
    let at = match step {
        ChainStep::Call { at, .. } | ChainStep::Loop { at, .. } => at,
    };
    ui.add(egui::Label::new(words::chain_step(step)).wrap())
        .on_hover_text(RichText::new(&at.excerpt).monospace());
}
