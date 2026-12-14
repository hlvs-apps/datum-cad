//! The room the panels take from the 3D view.

use egui::pos2;

use super::*;

impl Rig {
    /// Press, move and let go, as slowly as a hand.
    fn drag(&mut self, from: egui::Pos2, to: egui::Pos2) {
        self.h.hover_at(from);
        self.h.step();
        self.h.drag_at(from);
        self.h.step();
        for k in 1..=6 {
            self.h.hover_at(from.lerp(to, k as f32 / 6.0));
            self.h.step();
        }
        self.h.drop_at(to);
        self.settle();
    }
}

#[test]
fn a_panel_stays_as_wide_as_it_was_pulled() {
    let mut rig = Rig::ready();
    let view = rig.app().view_rect;
    rig.drag(
        pos2(view.min.x - 2.0, 300.0),
        pos2(view.min.x + 88.0, 300.0),
    );
    rig.drag(
        pos2(view.max.x + 2.0, 300.0),
        pos2(view.max.x - 58.0, 300.0),
    );
    let pulled = rig.app().view_rect;
    assert!((pulled.min.x - view.min.x - 90.0).abs() < 6.0, "{pulled}");
    assert!((view.max.x - pulled.max.x - 60.0).abs() < 6.0, "{pulled}");
    rig.click("Hide the parts");
    assert!(rig.app().view_rect.min.x < 10.0);
    rig.click("Show the parts");
    rig.settle();
    assert_eq!(rig.app().view_rect, pulled);

    // The next visit begins with what is remembered of this one.
    let [_, word, ..] = rig.app().habits();
    let mut next = Rig::ready();
    let app = next.h.state_mut();
    super::super::panels::from_word([&mut app.left, &mut app.right], &word);
    next.settle();
    let (a, b) = (next.app().view_rect, pulled);
    assert!((a.min - b.min).length() < 1.0 && (a.max - b.max).length() < 1.0);
}

/// Or the model would jump under the pointer.
#[test]
fn a_click_leaves_the_3d_view_as_large_as_it_was() {
    let mut rig = Rig::ready();
    let view = rig.app().view_rect;
    rig.hit("bore_hole", 2, "");
    assert_eq!(rig.app().view_rect, view);
    rig.hit("2102_leg", 1, "shift");
    assert_eq!(rig.app().view_rect, view);
    let words = |rig: &Rig| rig.h.get_by_label("Message to the agent").rect();
    let chip = |rig: &Rig| {
        let cross = "Remove 2102_leg from the message";
        rig.h.get_by_label(cross).rect()
    };
    assert!(chip(&rig).max.x < words(&rig).min.x);
    // More than there is room for go above, and there is always room to write.
    for name in ["bore_hole", "plate", "M6x20_ISO4762"] {
        rig.hit(name, 0, "shift");
    }
    assert!(chip(&rig).max.y < words(&rig).min.y);
    assert!(words(&rig).width() > 900.0);
}
