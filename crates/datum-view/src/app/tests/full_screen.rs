//! Full screen, and the two keys that go one step back.

use egui::{Key, Modifiers, ViewportCommand, ViewportId};

use super::super::{Esc, ScreenNews};
use super::*;

impl Rig {
    /// The browser is, or is not, in full screen, whoever did it.
    pub fn full_screen(&mut self, on: bool) {
        let viewports = &mut self.h.input_mut().viewports;
        viewports.entry(ViewportId::ROOT).or_default().fullscreen = Some(on);
        self.settle();
    }

    /// What the page says before every frame.
    pub fn page_says(&mut self, esc: Esc, news: &[ScreenNews]) {
        let ctx = self.h.ctx.clone();
        self.h.state_mut().screen(&ctx, esc, news.to_vec());
        self.settle();
    }

    /// In one frame, so that what it makes the app ask for is in that one's output.
    pub fn shift_f(&mut self) -> Vec<bool> {
        let keys = |m| egui::Event::ModifiersChanged(m);
        let key = |pressed| egui::Event::Key {
            key: Key::F,
            physical_key: None,
            pressed,
            repeat: false,
            modifiers: Modifiers::SHIFT,
        };
        let all = [keys(Modifiers::SHIFT), key(true), key(false)];
        self.h.input_mut().events.extend(all);
        let asked = self.wishes();
        self.h.input_mut().events.push(keys(Modifiers::NONE));
        asked
    }

    /// What the app asks of the browser after this.
    fn wishes(&mut self) -> Vec<bool> {
        let mut out = Vec::new();
        for _ in 0..4 {
            self.h.step();
            let asked = &self.h.output().viewport_output[&ViewportId::ROOT].commands;
            out.extend(asked.iter().filter_map(|c| match c {
                ViewportCommand::Fullscreen(on) => Some(*on),
                _ => None,
            }));
        }
        out
    }
}

#[test]
fn the_button_and_the_key_ask_for_the_opposite_of_what_is() {
    let mut rig = Rig::ready();
    rig.h.get_by_label("Full screen").click();
    assert_eq!(rig.wishes(), [true]);
    // The browser did not do it: the button still offers it.
    assert_eq!(rig.shift_f(), [true]);
    // Shift made it another key.
    assert!(rig.view.get().fits.is_empty());

    // However it came about.
    rig.full_screen(true);
    rig.h.get_by_label("Leave full screen").click();
    assert_eq!(rig.wishes(), [false]);
    rig.full_screen(false);
    rig.h.get_by_label("Full screen");
}

#[test]
fn full_screen_takes_nothing_out_of_the_window() {
    let mut rig = Rig::ready();
    rig.full_screen(true);
    for name in [
        "Hide the parts",
        "Hide the details",
        "Reload",
        "Message to the agent",
    ] {
        rig.h.get_by_label(name);
    }
}

#[test]
fn who_cannot_have_full_screen_or_cannot_end_it_here_is_told() {
    let mut rig = Rig::ready();
    rig.page_says(Esc::Back, &[ScreenNews::Refused]);
    rig.must_say("This browser did not go full screen");
    rig.page_says(Esc::Back, &[ScreenNews::NotOurs]);
    rig.must_say("ends with F11");
    // An iPhone has none for a page, and no F11 either.
    rig.h.ctx.set_os(egui::os::OperatingSystem::IOS);
    // It names the keys of a Mac, and none of our fonts has ⌥.
    (rig.h.ctx).set_missing_glyph_policy(egui::epaint::text::MissingGlyphPolicy::Tofu);
    rig.page_says(Esc::Back, &[ScreenNews::Refused]);
    rig.must_say("Add to Home Screen");
}

#[test]
fn the_key_that_is_named_is_the_one_that_works() {
    let mut rig = Rig::ready();
    rig.h.get_by_label("Esc");
    rig.page_says(Esc::EndsFullScreen, &[]);
    rig.h.get_by_label("Backspace");
    rig.must_say("To go one step back, press Backspace");
    rig.click("Close this note");
    rig.page_says(Esc::Back, &[]);
    rig.h.get_by_label("Esc");
    // Once is enough.
    rig.page_says(Esc::EndsFullScreen, &[]);
    assert!(!rig.says("To go one step back"));
}

#[test]
fn both_keys_go_one_step_back_at_a_time() {
    for key in [Key::Escape, Key::Backspace] {
        let mut rig = Rig::ready();
        rig.hit("bore_hole", 0, "alt");
        assert_eq!(rig.selected(), ["face of bore_hole"]);
        measuring::things(&mut rig);
        rig.hit("bore_hole", 1, "");
        assert_eq!(rig.app().measure.entries.len(), 1);
        rig.key(key);
        assert!(rig.app().measure.on, "{key:?} only drops the first point");
        assert!(rig.app().measure.entries.is_empty());
        rig.key(key);
        assert!(!rig.app().measure.on);
        assert_eq!(rig.selected(), ["face of bore_hole"]);
        rig.key(key);
        assert_eq!(rig.selected(), ["bore_hole"]);
        // The arrow of the cut is the view's, and hears the one as the other.
        let before = rig.view.get().escapes;
        rig.key(key);
        assert_eq!(rig.view.get().escapes, before + 1);
    }
}

#[test]
fn backspace_in_a_field_only_edits_what_is_in_it() {
    let mut server = FakeServer::with(demo::scene(12));
    server.params = Some(parameters::params());
    let mut rig = Rig::new(server);
    rig.hit("bore_hole", 0, "");
    rig.type_message("Hole");
    rig.key(Key::Backspace);
    assert_eq!(rig.app().draft.text, "Hol");
    assert_eq!(rig.selected(), ["bore_hole"]);

    // Out of the box, and only that.
    rig.key(Key::Escape);
    assert_eq!(rig.selected(), ["bore_hole"]);
    rig.key(Key::S);
    rig.h.get_by_label("Section position").click();
    rig.settle();
    rig.key(Key::Backspace);
    assert_eq!(rig.selected(), ["bore_hole"]);
}
