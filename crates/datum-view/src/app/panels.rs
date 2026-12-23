//! The panels at the sides of the window: open or not, how wide, and how they come and go when
//! they lie over the model.
//!
//! Beside the model a panel is open or closed. Over the model ("model only") it is away, and
//! slides in when the pointer rests at its edge of the window, by its key, or by the handle at the
//! edge. It slides out when the pointer has been on it and goes, unless it is pinned.

use egui::containers::panel::PanelState;
use egui::{Align, IdSalt, InnerResponse, Layout, Panel, Pos2, Rect, RichText, Ui};

use super::icons::{self, Icon};
use super::overlay;
use super::theme::{fingers, tokens};

/// Which side of the window a panel is at.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum At {
    Left,
    Right,
}

/// One of them.
pub struct Side {
    at: At,
    /// Beside the model.
    pub open: bool,
    /// As the user pulled it, maybe in a larger window. See [`Side::drawn`].
    width: f32,
    /// Over the model: it stays.
    pub pinned: bool,
    /// Over the model: it is there for now.
    out: bool,
    /// Over the model: it is away as long as the other panel is there, see [`one_at_a_time`].
    yields: bool,
    /// Which of the two came last: the one with the larger number.
    came: u64,
    /// Its edge is being pulled.
    pulled: bool,
    /// The pointer was on it since it came.
    visited: bool,
    /// Since when the pointer rests at the edge, or is gone from the panel.
    since: Option<f64>,
}

/// This near to an edge of the window the pointer means the panel there. Wide enough to be met
/// before the very edge, where a Mac may show its Dock.
const EDGE: f32 = 14.0;
/// And not in the corners: the menu bar and the Dock come from above and below, and a Mac's
/// corners can have a meaning of their own.
const CORNER: f32 = 90.0;
/// How long it has to rest there. Who passes by on the way to another window is faster.
const REST: f64 = 0.28;
/// How long a panel waits for a pointer that has left it.
const PATIENCE: f64 = 0.4;

/// How wide a panel may get at most in a window as wide as that.
pub fn most(window: f32) -> f32 {
    if window < super::SLIM {
        // Over the model. Some of it stays in sight, to touch when the panel is to go.
        return window - 64.0;
    }
    window * if window < super::NARROW { 0.6 } else { 0.4 }
}

/// How high the strip is that the panel under the model is pulled by.
const GRIP: f32 = 14.0;

/// Draw `add` under the model, over the whole width: a panel beside it would leave neither
/// enough room. It goes when it is pulled shut, and `open` says so. `height` is what the user
/// pulled it to: there may be less room while the keyboard is out, and more again afterwards.
/// `fill`: it gets all there is.
pub fn sheet<R>(
    ui: &mut Ui,
    open: &mut bool,
    fill: bool,
    height: &mut Option<f32>,
    add: impl FnOnce(&mut Ui) -> R,
) -> Option<R> {
    // What is in it needs that much, or egui would put its upper edge too low.
    let least = if fingers(ui.ctx()) { 170.0 } else { 130.0 };
    let all = ui.available_height();
    let most = if fill { all } else { all * 0.7 }.max(least + 20.0);
    let first = ui.ctx().content_rect().height() * 0.42;
    // As with the panels at the sides: egui's own memory of it would keep the smaller one.
    let id = ui.scope_id().with_salt(IdSalt::new("sheet"));
    let edge = ui.read_response(id.with("__resize"));
    let pulled = edge.is_some_and(|r| r.dragged() || r.drag_stopped());
    if !pulled {
        let high = if fill { most } else { height.unwrap_or(first) };
        let size = [100.0, high.clamp(least, most)];
        let outer_rect = Rect::from_min_size(ui.min_rect().min, size.into());
        ui.data_mut(|d| d.insert_persisted(id, PanelState { outer_rect }));
    }
    // The grip and what is around it, for a finger; what is in the panel begins below.
    let usual = ui.style().interaction.resize_grab_radius_side;
    ui.style_mut().interaction.resize_grab_radius_side = usual.max(GRIP + 8.0);
    let shown = Panel::bottom("sheet")
        .frame(
            egui::Frame::new()
                .fill(tokens(ui).panel)
                .inner_margin(egui::Margin::symmetric(8, 6)),
        )
        .resizable(true)
        .drag_to_open(false)
        .size_range(least..=most)
        .show_collapsible(ui, open, |ui| {
            // It can be pulled.
            let (rect, _) = ui
                .allocate_exact_size(egui::vec2(ui.available_width(), GRIP), egui::Sense::hover());
            let grip = Rect::from_center_size(rect.center(), egui::vec2(40.0, 4.0));
            ui.painter().rect_filled(grip, 2.0, tokens(ui).line);
            add(ui)
        });
    ui.style_mut().interaction.resize_grab_radius_side = usual;
    let shown = shown?;
    if pulled && *open {
        *height = Some(shown.response.rect.height());
    }
    Some(shown.inner)
}

impl Side {
    const LEAST: f32 = 200.0;

    pub fn new(at: At) -> Self {
        // Room for a name three levels deep, and for the list of keys.
        let width = match at {
            At::Left => 248.0,
            At::Right => 288.0,
        };
        Side {
            at,
            open: false,
            width,
            pinned: false,
            out: false,
            yields: false,
            came: 0,
            pulled: false,
            visited: false,
            since: None,
        }
    }

    /// It is there, over the model.
    pub fn is_out(&self) -> bool {
        (self.out || self.pinned) && !self.yields
    }

    /// How wide it is where it may have so much at `most`.
    fn drawn(&self, most: f32) -> f32 {
        self.width.clamp(Self::LEAST, most.max(Self::LEAST + 20.0))
    }

    /// How much of the window it takes for good when it lies over the model.
    pub fn taken(&self, most: f32) -> f32 {
        if self.pinned && self.is_out() {
            self.drawn(most)
        } else {
            0.0
        }
    }

    /// Show it over the model, or take it away.
    pub fn slide(&mut self, out: bool) {
        self.out = out;
        self.yields = false;
        self.pinned &= out;
        self.visited = false;
        self.since = None;
    }

    /// Let it come and go with the pointer. `at` is `None` while that means nothing: something is
    /// dragged, a gesture runs, or the pointer is not over the window.
    pub fn follow(&mut self, ctx: &egui::Context, view: Rect, at: Option<Pos2>, now: f64) {
        let Some(at) = at else {
            self.since = None;
            return;
        };
        let from_edge = match self.at {
            At::Left => at.x - view.left(),
            At::Right => view.right() - at.x,
        };
        let reach = if self.is_out() {
            self.drawn(most(view.width())) + 12.0
        } else {
            EDGE
        };
        let aside = self.is_out() || view.shrink2([0.0, CORNER].into()).y_range().contains(at.y);
        let here = from_edge <= reach && aside;
        self.visited |= here && self.is_out();
        // What it waits for before it changes.
        let wait = match (self.is_out(), here) {
            (false, true) => REST,
            (true, false) if self.visited && !self.pinned => PATIENCE,
            _ => {
                self.since = None;
                return;
            }
        };
        let left = wait - (now - *self.since.get_or_insert(now));
        if left > 0.0 {
            ctx.request_repaint_after_secs(left as f32);
            return;
        }
        let came = !self.is_out();
        self.slide(came);
        self.visited = came;
        ctx.request_repaint();
    }

    /// A finger does not rest beside a panel as a pointer does: it touches something else, and
    /// then the panel goes.
    pub fn touched(&mut self, view: Rect, at: Pos2) {
        let from_edge = match self.at {
            At::Left => at.x - view.left(),
            At::Right => view.right() - at.x,
        };
        if self.is_out() && !self.pinned && from_edge > self.drawn(most(view.width())) + 12.0 {
            self.slide(false);
        }
    }

    /// Draw `add` in a panel at this side of `ui`, not wider than `most`. `over`: the model lies
    /// under `ui`, which is that of [`over`].
    pub fn show<R>(
        &mut self,
        ui: &mut Ui,
        most: f32,
        over: bool,
        add: impl FnOnce(&mut Ui) -> R,
    ) -> Option<R> {
        let (panel, name) = match self.at {
            At::Left => (Panel::left("parts"), "parts"),
            At::Right => (Panel::right("details"), "details"),
        };
        // egui has its own memory of it, which knows nothing of the last visit. While its edge is
        // being pulled, egui is right.
        let id = ui.scope_id().with_salt(IdSalt::new(name));
        let edge = ui.read_response(id.with("__resize"));
        let pulled = edge.is_some_and(|r| r.dragged() || r.drag_stopped());
        self.pulled = pulled;
        if !pulled {
            let size = [self.drawn(most), 100.0];
            let outer_rect = Rect::from_min_size(ui.min_rect().min, size.into());
            ui.data_mut(|d| d.insert_persisted(id, PanelState { outer_rect }));
        }
        let mut open = if over { self.is_out() } else { self.open };
        let mut pinned = self.pinned;
        let shown = panel
            .frame(
                egui::Frame::new()
                    .fill(tokens(ui).panel)
                    .inner_margin(egui::Margin::symmetric(8, 6)),
            )
            .drag_to_open(!over)
            .size_range(Self::LEAST..=most.max(Self::LEAST + 20.0))
            .show_collapsible(ui, &mut open, |ui| {
                if over {
                    head(ui, self.at, &mut pinned);
                }
                add(ui)
            });
        if !over {
            self.open = open;
        } else if !open && self.is_out() {
            // Pulled shut.
            self.slide(false);
        } else if pinned != self.pinned {
            // No longer pinned it stays until the pointer goes.
            (self.out, self.visited, self.pinned) = (true, true, pinned);
        }
        let InnerResponse { inner, response } = shown?;
        if pulled && open {
            self.width = response.rect.width();
        }
        Some(inner)
    }
}

/// Where less than `least` of the model would be free between both panels, the one that comes takes
/// the place of the other. That one comes back when it goes, if it is pinned.
pub fn one_at_a_time(sides: [&mut Side; 2], window: f32, least: f32) {
    let most = most(window);
    let [a, b] = sides;
    // One that is there alone was there first, whenever the other one comes.
    if a.is_out() != b.is_out() {
        let (there, away) = if a.is_out() {
            (&mut *a, &mut *b)
        } else {
            (&mut *b, &mut *a)
        };
        (there.came, away.came) = (0, 1);
    }
    let both = (a.out || a.pinned) && (b.out || b.pinned);
    if !both || window - a.drawn(most) - b.drawn(most) >= least {
        (a.yields, b.yields) = (false, false);
        return;
    }
    // Not the one that somebody has hold of, and nothing changes until they let go.
    if a.pulled || b.pulled {
        (a.came, b.came) = (a.pulled.into(), b.pulled.into());
        return;
    }
    if a.yields == b.yields {
        // Both are there: the one that came last stays, and of two that were there from the
        // beginning the left one.
        let (gone, stays) = if a.came < b.came { (a, b) } else { (b, a) };
        gone.yields = true;
        gone.out = false;
        stays.yields = false;
    }
}

/// The line over a panel that lies over the model.
fn head(ui: &mut Ui, at: At, pinned: &mut bool) {
    let (name, label) = match at {
        At::Left => ("Parts", "Keep the parts here"),
        At::Right => ("Details", "Keep the details here"),
    };
    ui.horizontal(|ui| {
        ui.label(RichText::new(name).small().color(tokens(ui).weak));
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            if icons::button(ui, Icon::Pin, label, "", *pinned).clicked() {
                *pinned = !*pinned;
            }
        });
    });
}

/// Room over the model, of which `add` uses the part at one side. Only what it uses keeps the
/// pointer from the model.
pub fn over<R>(ui: &Ui, view: Rect, at: At, add: impl FnOnce(&mut Ui) -> R) -> R {
    let (id, pivot, corner, layout) = match at {
        At::Left => (
            "parts over the model",
            egui::Align2::LEFT_TOP,
            view.left_top(),
            Layout::left_to_right(Align::Min),
        ),
        At::Right => (
            "details over the model",
            egui::Align2::RIGHT_TOP,
            view.right_top(),
            Layout::right_to_left(Align::Min),
        ),
    };
    let area = egui::Area::new(egui::Id::unique(id))
        .order(egui::Order::Middle)
        .pivot(pivot)
        .fixed_pos(corner)
        .layout(layout)
        .fade_in(false)
        .constrain_to(view)
        .default_size(view.size());
    // Nothing lies over a panel.
    ui.ctx().move_to_top(area.layer());
    let shown = area.show(ui.ctx(), |ui| {
        let room = egui::UiBuilder::new().max_rect(view).layout(layout);
        ui.scope_builder(room, add).inner
    });
    shown.inner
}

/// The grip at an edge of the window that says: there is something. Whether it was clicked.
pub fn handle(ui: &Ui, view: Rect, at: At, quiet: bool) -> bool {
    let (id, label, tip, pivot, place) = match at {
        At::Left => (
            "parts handle",
            "Show the parts",
            "Parts (P). Or rest the pointer at this edge",
            egui::Align2::LEFT_CENTER,
            view.left_center(),
        ),
        At::Right => (
            "details handle",
            "Show the details",
            "Details (D). Or rest the pointer at this edge",
            egui::Align2::RIGHT_CENTER,
            view.right_center(),
        ),
    };
    let opacity = overlay::presence(ui, id, overlay::place(ui, id), !quiet);
    let area = egui::Area::new(egui::Id::unique(id))
        .order(egui::Order::Middle)
        .pivot(pivot)
        .fixed_pos(place)
        .constrain_to(view);
    let shown = area.show(ui.ctx(), |ui| {
        ui.multiply_opacity(opacity);
        let wide = if fingers(ui.ctx()) { 30.0 } else { EDGE };
        let (rect, r) = ui.allocate_exact_size(egui::vec2(wide, 72.0), egui::Sense::click());
        r.widget_info(|| egui::WidgetInfo::labeled(egui::Role::Button, true, label));
        let bar = Rect::from_center_size(rect.center(), egui::vec2(4.0, 48.0));
        let color = if r.hovered() || r.has_focus() {
            tokens(ui).accent
        } else {
            tokens(ui).weak
        };
        ui.painter().rect_filled(bar, 2.0, color);
        r.on_hover_text(tip).clicked()
    });
    shown.inner
}

/// Both as one plain word, to be remembered for the next visit: the widths, and which are pinned.
pub fn as_word([left, right]: [&Side; 2]) -> String {
    let pin = |side: &Side, letter| if side.pinned { letter } else { "" };
    format!(
        "{:.0}-{:.0}-{}{}",
        left.width,
        right.width,
        pin(left, "l"),
        pin(right, "r")
    )
}

/// The other way. Nonsense changes nothing.
pub fn from_word([left, right]: [&mut Side; 2], word: &str) {
    let mut parts = word.split('-');
    let mut width = || parts.next()?.parse().ok().filter(|w: &f32| w.is_finite());
    let (Some(l), Some(r)) = (width(), width()) else {
        return;
    };
    let pins = parts.next().unwrap_or_default();
    for (side, width, letter) in [(left, l, 'l'), (right, r, 'r')] {
        side.width = width.clamp(Side::LEAST, 2000.0);
        side.pinned = pins.contains(letter);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn widths_are_remembered_and_nonsense_is_not() {
        let mut a = [Side::new(At::Left), Side::new(At::Right)];
        let [l, r] = &mut a;
        for nonsense in ["", "300", "a-b", "NaN-300", "-"] {
            from_word([&mut *l, &mut *r], nonsense);
            assert_eq!((l.width, r.width), (248.0, 288.0), "{nonsense:?}");
        }
        from_word([&mut *l, &mut *r], "312-5-r");
        assert!(r.pinned && !l.pinned);
        assert_eq!(as_word([&*l, &*r]), "312-200-r");
    }
}
