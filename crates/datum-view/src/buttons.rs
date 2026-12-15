//! Buttons whose release egui never hears of.
//!
//! Shift and the right button open Firefox's own menu, and the release goes to that. A finger's
//! touch can be cancelled, and another window can take the mouse. egui would take the button for
//! held from then on: nothing scrolls, and no click is one. But every pointer event says which
//! buttons are down, so the next one tells.

use std::collections::BTreeSet;

use egui::{Event, PointerButton, Pos2};

const ALL: [PointerButton; 5] = [
    PointerButton::Primary,
    PointerButton::Secondary,
    PointerButton::Middle,
    PointerButton::Extra1,
    PointerButton::Extra2,
];

/// What the browser says is pressed.
#[derive(Debug, Default)]
pub struct Buttons {
    /// The pointers with a button down, and the fingers that touch.
    down: BTreeSet<i32>,
    back: Option<Pos2>,
}

impl Buttons {
    /// An event of this pointer says whether any of its buttons is down.
    pub fn heard(&mut self, pointer: i32, down: bool) {
        if down {
            self.down.insert(pointer);
        } else {
            self.down.remove(&pointer);
        }
    }

    /// Whatever is held is let go without this page hearing of it.
    pub fn lost(&mut self) {
        self.down.clear();
    }

    /// The pointer had left, and now something is scrolled at this place with no button down: it
    /// came back without a movement.
    pub fn back(&mut self, at: Pos2) {
        self.lost();
        self.back = Some(at);
    }

    /// Add what is missing in `events`, which egui gets next.
    pub fn complete(&mut self, ctx: &egui::Context, events: &mut Vec<Event>) {
        if self.down.is_empty() {
            let_go(ctx, events);
        }
        if let Some(at) = self.back.take() {
            let scrolls = |e: &Event| matches!(e, Event::MouseWheel { .. } | Event::Zoom(_));
            let first = events.iter().position(scrolls).unwrap_or(events.len());
            events.insert(first, Event::PointerMoved(at));
        }
    }
}

/// Add the release of every button that is still held after `events`.
fn let_go(ctx: &egui::Context, events: &mut Vec<Event>) {
    let (before, pointer, held_at) = ctx.input(|i| {
        let p = &i.pointer;
        let down = |b: &PointerButton| p.button_down(*b);
        let down: Vec<_> = ALL.into_iter().filter(down).collect();
        (down, p.latest_pos(), p.press_origin())
    });
    let (mut held, mut at) = (before, 0);
    let mut pos = pointer.or(held_at);
    for (i, event) in events.iter().enumerate() {
        if let Event::PointerButton {
            pos: here,
            button,
            pressed,
            ..
        } = event
        {
            held.retain(|b| b != button);
            if *pressed {
                held.push(*button);
                (at, pos) = (i + 1, Some(*here));
            }
        }
    }
    let Some(pos) = pos.filter(|_| !held.is_empty()) else {
        return;
    };
    // After the last press, and before whatever scrolls with nothing held. It is no click, so
    // the pointer goes away in between.
    let away = Event::PointerMoved(pos + egui::vec2(1e4, 0.0));
    let up = held.into_iter().map(|button| Event::PointerButton {
        pos,
        button,
        pressed: false,
        modifiers: egui::Modifiers::NONE,
    });
    // One that had left the window has not come back.
    let gone = (at == 0 && pointer.is_none()).then_some(Event::PointerGone);
    events.splice(at..at, [away].into_iter().chain(up).chain(gone));
}
