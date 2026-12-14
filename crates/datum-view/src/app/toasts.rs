//! Short notes over the model: they come by themselves, go by themselves, and can be read again.

use egui::{Align2, Rect, RichText, Ui};

use super::icons::{self, Icon};
use super::theme::{tokens, tokens_of, Tokens};
use super::words;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Tone {
    Info,
    Good,
    Bad,
    /// The agent said it: the answer to this message, and how many there are with it.
    Reply {
        message: u64,
        count: usize,
    },
}

#[derive(Clone, Debug)]
pub struct Toast {
    pub text: String,
    pub tone: Tone,
    came: f64,
    /// When it was drawn first: it may have come while the tab was hidden.
    drawn: Option<f64>,
    /// How long it stays after that. The pointer on it holds it.
    stays: f64,
}

impl Toast {
    fn edge(&self, t: &Tokens) -> egui::Color32 {
        match self.tone {
            Tone::Info | Tone::Reply { .. } => t.accent,
            Tone::Good => t.ok,
            Tone::Bad => t.error,
        }
    }
}

/// What was done with a note.
#[derive(Debug, PartialEq, Eq)]
pub enum Done {
    /// Closed by hand, so it was read.
    Closed(Tone),
    /// They want all of it.
    Opened,
}

#[derive(Debug, Default)]
pub struct Toasts {
    pub shown: Vec<Toast>,
    /// Failures that went by themselves.
    pub missed: Vec<Toast>,
    /// What was said by the app, the newest last.
    log: Vec<Toast>,
}

impl Toasts {
    pub fn add(&mut self, now: f64, tone: Tone, text: impl Into<String>) {
        let text = text.into();
        // Six seconds for a line, more for what takes longer to read.
        let least = if tone == Tone::Info || tone == Tone::Good {
            6.0
        } else {
            12.0
        };
        let note = Toast {
            stays: (text.chars().count() as f64 * 0.06).clamp(least, 30.0),
            text,
            tone,
            came: now,
            drawn: None,
        };
        self.shown.retain(|t| t.text != note.text);
        // What the agent said is in the conversation.
        if !matches!(tone, Tone::Reply { .. }) {
            self.log.push(note.clone());
        }
        self.shown.push(note);
        // Four at a time, but for the failures: those stay until they are closed.
        let mut going = (0..self.shown.len()).filter(|i| self.shown[*i].tone != Tone::Bad);
        let (oldest, others) = (going.next(), going.count());
        if let Some(i) = oldest.filter(|_| others >= 4) {
            self.shown.remove(i);
        }
        if self.log.len() > 20 {
            self.log.remove(0);
        }
    }

    /// Take away the notes that begin like this: a newer one says what matters now.
    pub fn forget(&mut self, start: &str) {
        self.shown.retain(|t| !t.text.starts_with(start));
    }

    /// The conversation is in sight, with all that the agent said.
    pub fn forget_replies(&mut self) {
        self.shown.retain(|t| !matches!(t.tone, Tone::Reply { .. }));
    }

    /// `all_go`: also a failure goes by itself, and is one of [`Self::missed`] then. Otherwise it
    /// stays until it is closed, so that none goes by unseen.
    pub fn show(&mut self, ui: &Ui, view: Rect, now: f64, all_go: bool) -> Option<Done> {
        if !all_go {
            self.shown.splice(0..0, self.missed.drain(..));
        }
        for note in &mut self.shown {
            note.drawn.get_or_insert(now);
        }
        let left = |n: &Toast| match n.tone {
            Tone::Bad if !all_go => f64::INFINITY,
            _ => n.drawn.unwrap_or(now) + n.stays - now,
        };
        let before = self.shown.len();
        let gone = self.shown.extract_if(.., |n| left(n) <= 0.0);
        self.missed.extend(gone.filter(|n| n.tone == Tone::Bad));
        if self.shown.len() != before {
            // The notes are centred by the width they had in the last frame.
            ui.ctx().request_repaint();
        }
        let next = self.shown.iter().map(left).fold(f64::INFINITY, f64::min);
        if next.is_finite() {
            ui.ctx().request_repaint_after_secs(next.max(0.05) as f32);
        }
        if self.shown.is_empty() {
            return None;
        }
        let theme = ui.ctx().theme();
        let mut done = None;
        // Above the line that names what the pointer is on.
        let at = view.center_bottom() + egui::vec2(0.0, -36.0);
        let area = egui::Area::new(egui::Id::unique("toasts"))
            .order(egui::Order::Foreground)
            .pivot(Align2::CENTER_BOTTOM)
            .fixed_pos(at)
            .constrain_to(view)
            .accessible_name("Notes");
        let area = area.show(ui.ctx(), |ui| {
            let t = tokens_of(theme);
            for (i, note) in self.shown.iter().enumerate() {
                egui::Frame::new()
                    .fill(t.card)
                    .stroke(egui::Stroke::new(1.0, note.edge(t)))
                    .corner_radius(8)
                    .inner_margin(egui::Margin::symmetric(10, 5))
                    .show(ui, |ui| {
                        if let Some(what) = one(ui, note) {
                            done = Some((i, what));
                        }
                    });
            }
        });
        if area.response.contains_pointer() {
            // Who reads it must not have it taken away.
            for n in &mut self.shown {
                n.stays = n.stays.max(now - n.drawn.unwrap_or(now) + 2.0);
            }
        }
        let (i, what) = done?;
        self.shown.remove(i);
        Some(what)
    }

    /// What was said before, the newest on top.
    pub fn earlier(&mut self, ui: &mut Ui, now: f64) {
        self.missed.clear();
        let t = tokens(ui);
        for note in self.log.iter().rev() {
            ui.horizontal_top(|ui| {
                ui.colored_label(note.edge(t), "●");
                ui.vertical(|ui| {
                    ui.add(egui::Label::new(&note.text).wrap());
                    let ago = format!("{} ago", words::seconds((now - note.came).floor()));
                    ui.label(RichText::new(ago.replace(".0", "")).small().color(t.weak));
                });
            });
        }
    }

    pub fn is_empty(&self) -> bool {
        self.log.is_empty()
    }
}

fn one(ui: &mut Ui, note: &Toast) -> Option<Done> {
    let t = tokens(ui);
    let mut done = None;
    let say = |ui: &mut Ui, label: egui::Label| {
        let r = ui.add(label);
        ui.ctx().accesskit_node_builder(r.id, |b| {
            b.set_live(egui::accesskit::Live::Polite);
        });
        r
    };
    ui.horizontal(|ui| {
        let words = RichText::new(&note.text).color(t.strong);
        if let Tone::Reply { .. } = note.tone {
            ui.label(RichText::new("Agent").small().color(t.accent));
            // As wide as one reads well. What is longer is read in the conversation.
            let few: String = note.text.chars().take(220).collect();
            let more = few.len() < note.text.len();
            let few = if more {
                format!("{}…", few.trim_end())
            } else {
                few
            };
            ui.scope(|ui| {
                ui.set_max_width(420.0);
                say(
                    ui,
                    egui::Label::new(RichText::new(few).color(t.strong)).wrap(),
                );
            });
            let label = if more { "Read all" } else { "Answer" };
            if ui.small_button(label).clicked() {
                done = Some(Done::Opened);
            }
        } else {
            say(ui, egui::Label::new(words));
        }
        if icons::button(ui, Icon::Close, "Close this note", "", false).clicked() {
            done = Some(Done::Closed(note.tone));
        }
    });
    done
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn newer_notes_push_out_the_oldest_but_never_a_failure() {
        let mut t = Toasts::default();
        t.add(0.0, Tone::Info, "0");
        t.add(0.0, Tone::Bad, "bad");
        for n in 1..=5 {
            t.add(0.0, Tone::Info, n.to_string());
        }
        let texts: Vec<&str> = t.shown.iter().map(|n| n.text.as_str()).collect();
        assert_eq!(texts, ["bad", "2", "3", "4", "5"]);
    }
}
