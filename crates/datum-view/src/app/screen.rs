//! Full screen: the bars of the browser and the system go away, the window of the app stays as
//! it is, only larger. And which key goes one step back meanwhile.

use egui::{Event, Key, Modifiers, Ui, ViewportCommand};

use super::icons::{self, Icon};
use super::toasts::Tone;
use super::ViewerApp;

/// What Esc does. Backspace always goes one step back.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Esc {
    #[default]
    Back,
    /// The browser keeps the key for itself.
    EndsFullScreen,
}

/// Why full screen is not as the user asked.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ScreenNews {
    /// The browser does not do it, or not now.
    Refused,
    /// The page did not begin it, so it cannot end it.
    NotOurs,
}

fn esc_id() -> egui::Id {
    egui::Id::unique("what Esc does")
}

impl Esc {
    /// Kept with egui, so that whatever names the key finds it.
    pub fn now(ctx: &egui::Context) -> Esc {
        ctx.data(|d| d.get_temp(esc_id())).unwrap_or_default()
    }
}

/// Make Backspace an Esc for everything in the window. One key less to know about for whoever
/// goes a step back: the app, the arrow of the cut, the menus.
pub fn backspace_is_esc(ctx: &egui::Context) {
    if ctx.text_edit_focused() {
        return;
    }
    ctx.input_mut(|i| {
        for e in &mut i.events {
            if let Event::Key {
                key: key @ Key::Backspace,
                modifiers: Modifiers::NONE,
                ..
            } = e
            {
                *key = Key::Escape;
            }
        }
    });
}

pub fn on(ctx: &egui::Context) -> bool {
    ctx.input(|i| i.viewport().fullscreen) == Some(true)
}

pub fn toggle(ctx: &egui::Context) {
    ctx.send_viewport_cmd(ViewportCommand::Fullscreen(!on(ctx)));
}

/// With `words` where the icon alone would have to be guessed. Whether it was clicked.
pub fn button(ui: &mut Ui, words: bool) -> bool {
    let on = on(ui.ctx());
    let (icon, label) = match on {
        true => (Icon::LeaveFullScreen, "Leave full screen"),
        false => (Icon::FullScreen, "Full screen"),
    };
    let tip = format!("{label} (Shift + F)");
    let r = match words {
        true => icons::text_button(ui, icon, label, &tip, on),
        false => icons::button(ui, icon, label, &tip, on),
    };
    if r.clicked() {
        toggle(ui.ctx());
    }
    r.clicked()
}

impl ViewerApp {
    /// How things stand with full screen, for every frame that a page draws.
    pub fn screen(&mut self, ctx: &egui::Context, esc: Esc, news: Vec<ScreenNews>) {
        let mac = ctx.os().is_mac();
        if esc == Esc::EndsFullScreen && !std::mem::replace(&mut self.told_back, true) {
            let key = if mac { "Backspace ⌫" } else { "Backspace" };
            let text = format!("Esc ends full screen here. To go one step back, press {key}.");
            self.toasts.add(self.now, Tone::Info, text);
        }
        ctx.data_mut(|d| d.insert_temp(esc_id(), esc));

        for what in news {
            let text = match what {
                ScreenNews::Refused if ctx.os() == egui::os::OperatingSystem::IOS => {
                    "This browser does not go full screen. Put the page on the home screen \
                     instead: Share, Add to Home Screen."
                }
                ScreenNews::Refused if mac => {
                    "This browser did not go full screen. Open the page in a window of its own: \
                     in Safari with File, Add to Dock."
                }
                ScreenNews::Refused => "This browser did not go full screen. F11 may do it.",
                ScreenNews::NotOurs if mac => {
                    "The window is in the Mac's own full screen. Its green button ends that."
                }
                ScreenNews::NotOurs => "This full screen began with F11 and ends with F11.",
            };
            self.toasts.add(self.now, Tone::Info, text);
        }
    }
}
