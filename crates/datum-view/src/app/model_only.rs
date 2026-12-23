//! "Model only": the model has the whole window, and everything else lies over it, out of the way
//! while nobody needs it. Nothing here changes the size of the 3D view.
//!
//! ```text
//! ● state            [tools]             cube
//! ┃                                   selection
//! ┃ parts              model           details ┃    slide in from the edges, see `panels`
//!   what is measured                     marks
//!                [write to the agent]
//! ```
//!
//! What each of them shows is drawn by the same code as beside the model.

use datum_view_proto::{AgentLink, MessageRecord};
use egui::{vec2, Align2, Rect, Ui};

use super::messages;
use super::overlay::{self, OnModel};
use super::panels::{self, At};
use super::problems;
use super::theme;
use super::toasts::{Done, Tone};
use super::{inspector, Action, ViewerApp};

/// Nothing slides in or out for so long after a gesture, in seconds. Between two events of one
/// the pointer rests too.
const AFTER_GESTURE: f64 = 0.3;

/// So much of the model stays free between two panels, or one of them goes; and so much where the
/// tools between them are as large as a finger.
const LEAST: f32 = 120.0;
const TOOLS: f32 = 240.0;

/// The tools are drawn clearly for so long at first: one has to see once what there is, and how
/// to get back.
const INTRODUCTION: f64 = 2.5;

#[derive(Default)]
pub struct ModelOnly {
    pub on: bool,
    /// The line to write to the agent is there, and the conversation above it.
    pub line: bool,
    pub talk: bool,
    /// The cursor was in that line in the last frame.
    pub typing: bool,
    /// When something was last scrolled, pinched or touched.
    gesture: f64,
    since: f64,
    /// What is not needed is faint.
    pub quiet: bool,
}

impl ViewerApp {
    pub(super) fn model_only(&mut self, on: bool) {
        self.only = ModelOnly {
            on,
            // Who is in the middle of a sentence goes on with it.
            line: on && !self.draft.text.trim().is_empty(),
            gesture: f64::NEG_INFINITY,
            since: self.now,
            ..Default::default()
        };
        self.left.slide(self.left.pinned);
        self.right.slide(self.right.pinned);
        self.problems &= self.scene.is_none();
    }

    /// Open or close the line to write in. Whoever opens it wants to write, and to see what they
    /// have not read.
    pub(super) fn write_to_agent(&mut self, open: bool) {
        self.only.line = open;
        self.only.talk = open && self.unread() > 0;
        self.draft.focus = open;
    }

    /// Everything but the 3D view; returns the node the pointer is on in the tree.
    pub(super) fn over_the_model(&mut self, ui: &mut Ui, out: &mut Vec<Action>) -> Option<u32> {
        let view = ui.available_rect_before_wrap();
        let most = panels::most(view.width());
        self.slide_panels(ui, view);
        // On a phone there is never room for both, and what is left beside a pinned one is too
        // little for the tools: they stay where they are, under it.
        let least = match (self.slim, self.fingers) {
            (true, _) => f32::INFINITY,
            (false, true) => TOOLS,
            (false, false) => LEAST,
        };
        panels::one_at_a_time([&mut self.left, &mut self.right], view.width(), least);
        let left = self.only.since + INTRODUCTION - self.now;
        // Nobody's pointer comes near a tool on a touch screen, to make it clear.
        self.only.quiet = left <= 0.0 && !theme::fingers(ui.ctx());
        if left > 0.0 {
            ui.ctx().request_repaint_after_secs(left as f32);
        }
        let quiet = self.only.quiet;
        let hovered = panels::over(ui, view, At::Left, |ui| self.side(At::Left, ui, most, out));
        panels::over(ui, view, At::Right, |ui| {
            self.side(At::Right, ui, most, out)
        });
        let taken = |side: &panels::Side| if self.slim { 0.0 } else { side.taken(most) };
        (self.look.covered.left, self.look.covered.right) = (taken(&self.left), taken(&self.right));
        let mut room = Rect::from_x_y_ranges(
            view.left() + self.look.covered.left..=view.right() - self.look.covered.right,
            view.y_range(),
        );

        self.dot(ui, room, out);
        for at in [At::Left, At::Right] {
            if !self.at(at).is_out() && panels::handle(ui, view, at, quiet) {
                self.at(at).slide(true);
            }
        }
        if self.only.line && !self.alone {
            room.max.y = self.message_line(ui, room, out);
        }
        self.only.typing = ui.memory(|m| m.has_focus(messages::box_id()));
        if let Some(trouble) = self.trouble().filter(|_| self.problems) {
            let at = room.center_bottom() - vec2(0.0, 8.0);
            // Without a model there is nothing it could hide.
            let share = if self.scene.is_some() { 0.42 } else { 0.8 };
            let size = vec2(
                (room.width() - 16.0).clamp(100.0, 900.0),
                room.height() * share,
            );
            let (pivot, id) = (Align2::CENTER_BOTTOM, "problems");
            let card = overlay::card(ui, room, id, "Problems", pivot, at, |ui| {
                ui.set_width(size.x - 12.0);
                ui.set_max_height(size.y);
                problems::show(ui, &trouble, out);
            });
            room.max.y = card.response.rect.top();
        }
        self.room = room;
        hovered
    }

    /// Let the panels come and go with the pointer, unless it does something else.
    fn slide_panels(&mut self, ui: &Ui, view: Rect) {
        use egui::Event::{MouseWheel, Touch, Zoom};
        let gesture = |e: &egui::Event| matches!(e, MouseWheel { .. } | Touch { .. } | Zoom(_));
        let (at, held, gestures) = ui.input(|i| {
            let held = i.pointer.any_down() || i.pointer.any_released();
            (
                i.pointer.hover_pos(),
                held,
                i.raw.events.iter().any(gesture),
            )
        });
        if gestures {
            self.only.gesture = self.now;
        }
        let gesture = self.now - self.only.gesture < AFTER_GESTURE;
        // Who writes in a panel, or has a menu of it open, needs it.
        let used = self.keys_taken && !self.only.typing;
        // Who is on the way to the next point may well rest near an edge.
        let placing = self.measure.on && self.measure.busy();
        let at = at.filter(|_| !held && !gesture && !used && !placing);
        if theme::fingers(ui.ctx()) {
            let touched = ui.input(|i| match i.pointer.any_pressed() {
                true => i.pointer.interact_pos(),
                false => None,
            });
            if let Some(at) = touched.filter(|_| !used) {
                self.left.touched(view, at);
                self.right.touched(view, at);
            }
            return;
        }
        for side in [&mut self.left, &mut self.right] {
            side.follow(ui.ctx(), view, at, self.now);
        }
        if gesture {
            ui.ctx().request_repaint_after_secs(AFTER_GESTURE as f32);
        }
    }

    /// The line to write in, at the lower edge; returns where it begins.
    fn message_line(&mut self, ui: &Ui, room: Rect, out: &mut Vec<Action>) -> f32 {
        let at = room.center_bottom() - vec2(0.0, 8.0);
        let width = (room.width() - 16.0).clamp(100.0, 820.0);
        let (pivot, id) = (Align2::CENTER_BOTTOM, "message line");
        let card = overlay::card(ui, room, id, "Message line", pivot, at, |ui| {
            ui.set_width(width - 12.0);
            let unread = self.unread();
            self.with_messages(|draft, around, only| {
                messages::line(ui, draft, around, (&mut only.talk, unread), true, out);
            });
        });
        if self.only.talk {
            self.read_all();
        }
        card.response.rect.top()
    }

    /// What lies over the model only when there is nothing beside it.
    pub(super) fn floating_alone(&mut self, ui: &Ui, out: &mut Vec<Action>) {
        let Some(scene) = &self.scene else {
            return;
        };
        if self.selection.picks.is_empty() || self.measure.on || self.right.is_out() {
            return;
        }
        // Under the view cube, and what it says of the grid.
        let down = self.look.cube_down
            + if self.look.grid.is_some() {
                164.0
            } else {
                142.0
            };
        let at = self.room.right_top() + vec2(-8.0, down);
        let (pivot, id) = (Align2::RIGHT_TOP, "selected");
        overlay::card(ui, self.room, id, "Selected", pivot, at, |ui| {
            ui.set_max_width(290.0);
            inspector::brief(ui, scene, &self.selection);
            let tip = "Everything about it (D)";
            if theme::small_button(ui, "Details")
                .on_hover_text(tip)
                .clicked()
            {
                out.push(Action::Show(At::Right));
            }
        });
    }

    pub(super) fn on_model(&self) -> Option<OnModel> {
        self.only.on.then(|| OnModel {
            unread: (!self.alone).then(|| self.unread()),
            writing: self.only.line,
            quiet: self.only.quiet,
        })
    }

    // ---- what the agent answered -----------------------------------------------------------

    /// How many replies were not in sight yet.
    pub(super) fn unread(&self) -> usize {
        let read = |id| self.read.get(id).copied().unwrap_or(0);
        self.messages
            .iter()
            .map(|m| m.replies.len().saturating_sub(read(&m.id)))
            .sum()
    }

    /// Whether one sees what was said.
    pub(super) fn talk_in_sight(&self) -> bool {
        match self.only.on {
            true => self.only.line && self.only.talk,
            false => !self.folded() || self.only.talk,
        }
    }

    /// The conversation is in sight.
    pub(super) fn read_all(&mut self) {
        if self.unread() > 0 {
            let all = self.messages.iter().map(|m| (m.id, m.replies.len()));
            self.read.extend(all);
            self.toasts.forget_replies();
        }
    }

    /// There are replies to a message, all but the first `known` of them new. When the
    /// conversation is not in sight they are shown by themselves for a while, and after that the
    /// tools say that there is something to read.
    pub(super) fn replied(&mut self, m: &MessageRecord, known: usize) {
        if self.talk_in_sight() {
            return;
        }
        let read = self.read.get(&m.id).copied().unwrap_or(0);
        for (i, text) in m.replies.iter().enumerate().skip(known.max(read)) {
            let (message, count) = (m.id, i + 1);
            let tone = Tone::Reply { message, count };
            self.toasts.forget("Sent");
            self.toasts.add(self.now, tone, text);
        }
    }

    pub(super) fn note_done(&mut self, done: Done) {
        match done {
            Done::Opened => {
                self.write_to_agent(true);
                self.only.talk = true;
                // Whoever wants to read has no use for a keyboard over half of the window.
                self.draft.focus &= !self.fingers;
            }
            Done::Closed(Tone::Reply { message, count }) => {
                let read = self.read.entry(message).or_default();
                *read = count.max(*read);
            }
            Done::Closed(_) => {}
        }
    }

    /// In a word or two what becomes of a message that was just sent.
    pub(super) fn sent_note(&self) -> &'static str {
        match self.agent {
            Some(AgentLink::NotListening) => "Sent. It waits until the agent asks for messages.",
            _ => "Sent to the agent.",
        }
    }
}
