//! The construction tree: parts, and inside them the steps that made them.

use std::collections::BTreeSet;

use datum_view_proto::{ColorBy, NodeRole, Scene};
use egui::{vec2, Align2, Key, Rect, Sense, Ui};

use super::icons::{self, Icon};
use super::theme::{self, tokens};
use super::{words, Action};
use crate::viewport::{palette, Marked};

const STEP: f32 = 14.0;

/// What is open, filtered and where the list stands. The scene itself stays outside.
#[derive(Default)]
pub struct Tree {
    open: BTreeSet<u32>,
    pub filter: String,
    /// The visible rows, top to bottom; rebuilt when something they depend on changes.
    rows: Vec<Row>,
    fresh: bool,
    children: Vec<Vec<u32>>,
    /// Scroll here at the next chance.
    reveal: Option<u32>,
    /// The keyboard goes to this row once all are drawn; sooner, that row would take the
    /// same key press for itself.
    walk_to: Option<u32>,
    scroll: f32,
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct Row {
    node: u32,
    depth: u16,
    /// `None`: nothing below it.
    open: Option<bool>,
    /// Shown only because something below it matches the filter.
    passing: bool,
}

/// The nodes of `new` that stand where `set` stood in `old`.
pub fn carried(set: &BTreeSet<u32>, old: &Scene, new: &Scene) -> BTreeSet<u32> {
    if set.is_empty() {
        return BTreeSet::new();
    }
    let old = old.keys();
    let wanted: BTreeSet<&str> = set
        .iter()
        .filter_map(|i| old.get(*i as usize))
        .map(|s| s.as_str())
        .collect();
    new.keys()
        .iter()
        .enumerate()
        .filter(|(_, k)| wanted.contains(k.as_str()))
        .map(|(i, _)| i as u32)
        .collect()
}

impl Tree {
    pub fn set_scene(&mut self, old: Option<&Scene>, new: &Scene) {
        self.children = vec![Vec::new(); new.nodes.len()];
        for (i, n) in new.nodes.iter().enumerate() {
            if let Some(c) = n.parent.and_then(|p| self.children.get_mut(p as usize)) {
                c.push(i as u32);
            }
        }
        self.open = match old {
            Some(old) => carried(&self.open, old, new),
            // Parts side by side; a single part shows its steps.
            None => {
                let parts = new.nodes.iter().filter(|n| n.role == NodeRole::Part);
                let single = parts.count() <= 1;
                (0..new.nodes.len() as u32)
                    .filter(|i| {
                        let role = new.nodes[*i as usize].role;
                        role == NodeRole::Group || (single && role == NodeRole::Part)
                    })
                    .collect()
            }
        };
        self.fresh = false;
    }

    /// Open everything above `node` and scroll to it.
    pub fn show_node(&mut self, scene: &Scene, node: u32) {
        let mut path = scene.path(node);
        path.pop();
        self.open.extend(path);
        self.reveal = Some(node);
        self.fresh = false;
    }

    fn set_open(&mut self, node: u32, open: bool) {
        if open {
            self.open.insert(node);
        } else {
            self.open.remove(&node);
        }
        self.fresh = false;
    }

    fn layout(&mut self, scene: &Scene) {
        if self.fresh {
            return;
        }
        self.fresh = true;
        let words: Vec<String> = self
            .filter
            .to_lowercase()
            .split_whitespace()
            .map(str::to_owned)
            .collect();
        let hit: Vec<bool> = scene
            .nodes
            .iter()
            .map(|n| {
                let place = n.source.as_ref().map(words::place).unwrap_or_default();
                let text = format!("{} {} {place}", n.name, n.kind).to_lowercase();
                words.iter().all(|w| text.contains(w.as_str()))
            })
            .collect();
        // Whether a match is at or below the node; children come after their parents.
        let mut holds = hit.clone();
        for (i, n) in scene.nodes.iter().enumerate().rev() {
            if let (true, Some(p)) = (holds[i], n.parent) {
                holds[p as usize] = true;
            }
        }
        let filtered = !words.is_empty();
        self.rows.clear();
        let mut stack: Vec<(u32, u16)> = (0..scene.nodes.len() as u32)
            .filter(|i| scene.nodes[*i as usize].parent.is_none())
            .rev()
            .map(|i| (i, 0))
            .collect();
        while let Some((node, depth)) = stack.pop() {
            let i = node as usize;
            if filtered && !holds[i] {
                continue;
            }
            let below = &self.children[i];
            let matching = filtered && below.iter().any(|c| holds[*c as usize]);
            let open = matching || self.open.contains(&node);
            self.rows.push(Row {
                node,
                depth,
                open: (!below.is_empty()).then_some(open),
                passing: filtered && !hit[i],
            });
            if open {
                stack.extend(below.iter().rev().map(|c| (*c, depth + 1)));
            }
        }
    }
}

/// How high a row is.
fn high(ui: &Ui) -> f32 {
    ui.spacing().interact_size.y
}

/// What the rows are painted with.
pub struct Seen<'a> {
    pub scene: &'a Scene,
    pub colors: &'a [[u8; 3]],
    pub color_by: ColorBy,
    /// Hidden itself.
    pub hidden: &'a BTreeSet<u32>,
    /// Visible, counting what is above.
    pub shown: &'a [bool],
    pub selected: &'a [Marked],
    pub highlight: &'a BTreeSet<u32>,
}

/// Draw the tree; returns the node under the pointer.
pub fn show(ui: &mut Ui, tree: &mut Tree, seen: &Seen, out: &mut Vec<Action>) -> Option<u32> {
    if filter_box(ui, &mut tree.filter, "Find a part, a step or a line") {
        tree.fresh = false;
    }
    // Under the rows, and its room is always kept: above them it pushed every row down at the
    // first click on an eye, and the second click met the eye of another part.
    let foot = egui::Layout::bottom_up(egui::Align::Min);
    ui.with_layout(foot, |ui| {
        // Rows as high as a finger are few, and one more of them is worth more than that room.
        let kept = !theme::fingers(ui.ctx()) || !seen.hidden.is_empty();
        let foot = if kept { high(ui) } else { 0.0 };
        ui.allocate_ui(vec2(ui.available_width(), foot), |ui| {
            ui.horizontal_centered(|ui| {
                if !seen.hidden.is_empty() {
                    ui.weak(format!("{} hidden", seen.hidden.len()));
                    if theme::small_button(ui, "Show all").clicked() {
                        out.push(Action::ShowAll);
                    }
                }
            });
        });
        ui.with_layout(egui::Layout::top_down(egui::Align::Min), |ui| {
            list(ui, tree, seen, out)
        })
        .inner
    })
    .inner
}

fn list(ui: &mut Ui, tree: &mut Tree, seen: &Seen, out: &mut Vec<Action>) -> Option<u32> {
    tree.layout(seen.scene);
    if tree.rows.is_empty() {
        ui.add_space(8.0);
        ui.weak(if seen.scene.nodes.is_empty() {
            "There are no parts in this design."
        } else {
            "Nothing has that name."
        });
        return None;
    }
    let each = high(ui);
    let mut area = egui::ScrollArea::vertical()
        .id_salt("tree")
        .auto_shrink([false, false]);
    if let Some(i) = tree
        .reveal
        .take()
        .and_then(|node| tree.rows.iter().position(|r| r.node == node))
    {
        // Only when it is out of sight: a list that jumps on every click is a nuisance.
        let (top, height) = (i as f32 * each, ui.available_height());
        if top < tree.scroll || top + each > tree.scroll + height {
            area = area.vertical_scroll_offset((top - height / 2.0).max(0.0));
        }
    }
    let mut hovered = None;
    ui.spacing_mut().item_spacing.y = 0.0;
    let rows = std::mem::take(&mut tree.rows);
    let shown = area.show_rows(ui, each, rows.len(), |ui, range| {
        for i in range {
            if row(ui, tree, &rows, i, seen, out) {
                hovered = Some(rows[i].node);
            }
        }
    });
    tree.scroll = shown.state.clamped_offset().y;
    tree.rows = rows;
    if let Some(node) = tree.walk_to.take() {
        ui.memory_mut(|m| m.request_focus(row_id(node)));
        tree.reveal = Some(node);
        ui.ctx().request_repaint();
    }
    hovered
}

/// What to look for in a list; whether it changed.
pub fn filter_box(ui: &mut Ui, filter: &mut String, hint: &str) -> bool {
    ui.horizontal(|ui| {
        let clear = !filter.is_empty();
        let width = ui.available_width() - if clear { 32.0 } else { 0.0 };
        let r = ui.add(
            egui::TextEdit::singleline(filter)
                .hint_text(hint)
                .align(Align2::LEFT_CENTER)
                .desired_width(width),
        );
        let r = r.accessible_name(hint);
        let emptied =
            clear && icons::button(ui, Icon::Close, "Clear the search", "", false).clicked();
        if emptied {
            filter.clear();
        }
        r.changed() || emptied
    })
    .inner
}

fn row_id(node: u32) -> egui::Id {
    egui::Id::unique(("tree row", node))
}

/// One row; whether the pointer is on it.
fn row(
    ui: &mut Ui,
    tree: &mut Tree,
    rows: &[Row],
    i: usize,
    seen: &Seen,
    out: &mut Vec<Action>,
) -> bool {
    let Row {
        node,
        depth,
        open,
        passing,
    } = rows[i];
    let n = &seen.scene.nodes[node as usize];
    let t = tokens(ui);
    let selected = seen.selected.contains(&Marked::Node(node));
    // A single selected face has no row of its own; show at least which step it is from.
    let has_face = seen.selected.iter().any(|m| match m {
        Marked::Face(f) => seen.scene.faces.get(*f as usize).map(|f| f.node) == Some(node),
        _ => false,
    });
    let high = high(ui);
    let (_, rect) = ui.allocate_space(vec2(ui.available_width(), high));
    let r = ui.interact(rect, row_id(node), Sense::click());
    let role = words::role(n.role);
    r.widget_info(|| {
        let label = format!("{}, {role}", n.name);
        egui::WidgetInfo::labeled(egui::Role::TreeItem, true, label)
    });
    ui.ctx().accesskit_node_builder(r.id, |b| {
        b.set_level(usize::from(depth) + 1);
        b.set_selected(selected);
        if let Some(open) = open {
            b.set_expanded(open);
        }
    });

    let hovered = r.hovered();
    let p = ui.painter();
    if selected {
        p.rect_filled(rect, 4.0, ui.visuals().selection.bg_fill);
    } else if has_face {
        p.rect_filled(
            rect,
            4.0,
            ui.visuals().selection.bg_fill.gamma_multiply(0.4),
        );
    } else if hovered {
        p.rect_filled(rect, 4.0, t.text.gamma_multiply(0.08));
    }
    if r.has_focus() {
        p.rect_stroke(
            rect,
            4.0,
            egui::Stroke::new(1.0, t.accent),
            egui::StrokeKind::Inside,
        );
    }

    let shown = seen.shown.get(node as usize).copied().unwrap_or(true);
    let dim = |c: egui::Color32| {
        if shown && !passing {
            c
        } else {
            c.gamma_multiply(0.55)
        }
    };
    let mut x = rect.min.x + 2.0 + f32::from(depth.min(12)) * STEP;
    let cell = |x: f32, w: f32| Rect::from_min_size(egui::pos2(x, rect.min.y), vec2(w, high));
    // Under a finger the arrow is as wide as there is room before the name.
    let arrow = cell(x, if theme::fingers(ui.ctx()) { 30.0 } else { 18.0 });
    if let Some(open) = open {
        let icon = if open { Icon::Down } else { Icon::Right };
        let at = Rect::from_center_size(arrow.center(), vec2(8.0, 14.0));
        icons::paint(p, at, icon, dim(t.weak));
    }
    x = arrow.max.x + 2.0;
    let c = seen
        .colors
        .get(node as usize)
        .copied()
        .unwrap_or(palette::PLAIN);
    // Next to everything that has a colour of its own in the view.
    let own_color = match seen.color_by {
        ColorBy::Feature => c != palette::PLAIN,
        ColorBy::Part | ColorBy::Plain => n.role == NodeRole::Part,
    };
    if own_color {
        let swatch = Rect::from_center_size(cell(x, 12.0).center(), vec2(10.0, 10.0));
        p.rect_filled(swatch, 3.0, dim(egui::Color32::from_rgb(c[0], c[1], c[2])));
        x += 18.0;
    }

    // The eye: quiet until something is hidden or one points at it.
    let can_hide = n.role != NodeRole::Feature || seen.hidden.contains(&node);
    let eye = cell(rect.max.x - high - 2.0, high);
    let mut text_end = rect.max.x - 4.0;
    if can_hide {
        text_end = eye.min.x;
        let hidden = seen.hidden.contains(&node);
        let er = ui.interact(eye, row_id(node).with("eye"), Sense::CLICK);
        let label = format!("{} {}", if hidden { "Show" } else { "Hide" }, n.name);
        er.widget_info(|| egui::WidgetInfo::labeled(egui::Role::Button, true, &label));
        let icon = if hidden { Icon::EyeOff } else { Icon::Eye };
        let c = if er.hovered() {
            t.strong
        } else if hidden || hovered || r.has_focus() {
            t.weak
        } else {
            t.weak.gamma_multiply(0.45)
        };
        let at = Rect::from_center_size(eye.center(), egui::Vec2::splat(14.0));
        icons::paint(ui.painter(), at, icon, c);
        if er.on_hover_text(label).clicked() {
            out.push(Action::Hide(node, !hidden));
        }
    }

    let font = egui::TextStyle::Body.resolve(ui.style());
    let small = egui::TextStyle::Small.resolve(ui.style());
    let p = ui
        .painter()
        .with_clip_rect(rect.with_max_x(text_end).intersect(ui.clip_rect()));
    let color = match (selected, n.role) {
        (true, _) | (_, NodeRole::Part | NodeRole::Group) => t.strong,
        _ => t.text,
    };
    let name = p.text(
        egui::pos2(x, rect.center().y),
        Align2::LEFT_CENTER,
        &n.name,
        font,
        dim(color),
    );
    let mut after = name.max.x + 6.0;
    let mut note = |text: String, c| {
        let at = egui::pos2(after, rect.center().y);
        after = p
            .text(at, Align2::LEFT_CENTER, text, small.clone(), c)
            .max
            .x
            + 6.0;
    };
    if let Some(copy) = n.copy {
        note(format!("#{}", copy + 1), dim(t.weak));
    }
    // Four bores from one line differ only in their pass.
    if let Some(pass) = words::pass(&n.chain) {
        note(pass, dim(t.accent));
    }
    if n.kind != n.name && !n.kind.is_empty() {
        note(n.kind.clone(), dim(t.weak));
    }
    if seen.highlight.contains(&node) {
        note("● marked".into(), t.warn);
    }
    let cut_off = after - 6.0 > text_end;

    let toggle = r.clicked()
        && open.is_some()
        && r.interact_pointer_pos().is_some_and(|q| q.x < arrow.max.x);
    if toggle {
        tree.set_open(node, open == Some(false));
    } else if r.double_clicked() {
        out.push(Action::Zoom(node));
    } else if r.clicked() {
        let add = ui.input(|i| i.modifiers.shift || i.modifiers.command);
        out.push(Action::Pick { node, add });
    }
    if r.has_focus() {
        keys_on_row(ui, tree, rows, i, out);
    }
    let r = if cut_off {
        r.on_hover_text(format!("{}\n{}", n.name, n.kind))
    } else {
        r
    };
    r.context_menu(|ui| menu(ui, seen, node, out));
    hovered
}

/// Up and down walk, right opens or goes in, left closes or goes out.
fn keys_on_row(ui: &Ui, tree: &mut Tree, rows: &[Row], i: usize, out: &mut Vec<Action>) {
    let Row {
        node, depth, open, ..
    } = rows[i];
    ui.memory_mut(|m| {
        m.set_focus_lock_filter(
            row_id(node),
            egui::EventFilter {
                horizontal_arrows: true,
                vertical_arrows: true,
                ..Default::default()
            },
        );
    });
    let pressed = |k| ui.input(|i| i.key_pressed(k));
    let mut go = None;
    if pressed(Key::ArrowDown) {
        go = rows.get(i + 1);
    } else if pressed(Key::ArrowUp) {
        go = i.checked_sub(1).and_then(|i| rows.get(i));
    } else if pressed(Key::ArrowRight) {
        match open {
            Some(false) => tree.set_open(node, true),
            Some(true) => go = rows.get(i + 1),
            None => {}
        }
    } else if pressed(Key::ArrowLeft) {
        if open == Some(true) && tree.filter.is_empty() {
            tree.set_open(node, false);
        } else {
            go = rows[..i].iter().rev().find(|r| r.depth < depth);
        }
    } else if pressed(Key::H) {
        out.push(Action::ToggleHide(node));
    }
    if let Some(to) = go {
        tree.walk_to = Some(to.node);
    }
}

fn menu(ui: &mut Ui, seen: &Seen, node: u32, out: &mut Vec<Action>) {
    let n = &seen.scene.nodes[node as usize];
    // Without a keyboard there is no Shift to hold.
    if theme::fingers(ui.ctx()) && ui.button("Select as well").clicked() {
        out.push(Action::Pick { node, add: true });
        ui.close();
    }
    if ui.button("Zoom to it").clicked() {
        out.push(Action::Zoom(node));
        ui.close();
    }
    let hidden = seen.hidden.contains(&node);
    if ui.button(if hidden { "Show" } else { "Hide" }).clicked() {
        out.push(Action::Hide(node, !hidden));
        ui.close();
    }
    if ui.button("Show only this").clicked() {
        out.push(Action::Only(node));
        ui.close();
    }
    if ui.button("Copy reference").clicked() {
        let text = words::reference(&n.name, n.source.as_ref(), &n.chain);
        out.push(Action::Copy(text));
        ui.close();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use datum_view_proto::Node;

    fn scene(names: &[(Option<u32>, &str)]) -> Scene {
        Scene {
            nodes: names
                .iter()
                .map(|(parent, name)| Node {
                    parent: *parent,
                    role: NodeRole::Part,
                    name: (*name).into(),
                    kind: String::new(),
                    source: None,
                    chain: vec![],
                    copy: None,
                    bbox: None,
                })
                .collect(),
            ..Default::default()
        }
    }

    #[test]
    fn what_is_hidden_follows_its_name_into_the_next_build() {
        let old = scene(&[
            (None, "rig"),
            (Some(0), "leg"),
            (Some(0), "leg"),
            (Some(0), "lid"),
        ]);
        // A new part in front shifts every index.
        let new = scene(&[
            (None, "rig"),
            (Some(0), "foot"),
            (Some(0), "leg"),
            (Some(0), "leg"),
        ]);
        // The second leg is still the second leg; the lid is gone.
        assert_eq!(
            carried(&BTreeSet::from([2, 3]), &old, &new),
            BTreeSet::from([3])
        );
    }

    #[test]
    fn the_filter_shows_matches_and_what_holds_them() {
        let s = scene(&[
            (None, "rig"),
            (Some(0), "leg"),
            (Some(1), "bore"),
            (Some(0), "lid"),
        ]);
        let mut t = Tree::default();
        t.set_scene(None, &s);
        t.open.clear();
        t.fresh = false;
        t.layout(&s);
        assert_eq!(t.rows.len(), 1);
        t.filter = "BO".into();
        t.fresh = false;
        t.layout(&s);
        let nodes: Vec<_> = t.rows.iter().map(|r| (r.node, r.passing)).collect();
        assert_eq!(nodes, [(0, true), (1, true), (2, false)]);
    }
}
