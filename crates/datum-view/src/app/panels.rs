//! The panels at the sides of the window: open or not, and how wide.

use egui::containers::panel::PanelState;
use egui::{IdSalt, InnerResponse, Panel, Rect, Ui};

/// Which side of the window a panel is at.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum At {
    Left,
    Right,
}

/// One of them.
pub struct Side {
    at: At,
    pub open: bool,
    /// As the user pulled it.
    width: f32,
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
        }
    }

    /// Draw `add` in a panel at this side of `ui`, not wider than `most`.
    pub fn show<R>(&mut self, ui: &mut Ui, most: f32, add: impl FnOnce(&mut Ui) -> R) -> Option<R> {
        let (panel, name) = match self.at {
            At::Left => (Panel::left("parts"), "parts"),
            At::Right => (Panel::right("details"), "details"),
        };
        // egui has its own memory of it, which knows nothing of the last visit. While it is being
        // pulled, egui is right.
        let pulled = ui.input(|i| i.pointer.any_down() || i.pointer.any_released());
        if !pulled {
            let id = ui.scope_id().with_salt(IdSalt::new(name));
            let outer_rect = Rect::from_min_size(ui.min_rect().min, [self.width, 100.0].into());
            ui.data_mut(|d| d.insert_persisted(id, PanelState { outer_rect }));
        }
        let shown = panel
            .frame(
                egui::Frame::new()
                    .fill(super::theme::tokens(ui).panel)
                    .inner_margin(egui::Margin::symmetric(8, 6)),
            )
            .size_range(Self::LEAST..=most.max(Self::LEAST + 20.0))
            .show_collapsible(ui, &mut self.open, add);
        let InnerResponse { inner, response } = shown?;
        if pulled && self.open {
            self.width = response.rect.width();
        }
        Some(inner)
    }
}

/// Both as one plain word, to be remembered for the next visit.
pub fn as_word([left, right]: [&Side; 2]) -> String {
    format!("{:.0}-{:.0}", left.width, right.width)
}

/// The other way. Nonsense changes nothing.
pub fn from_word([left, right]: [&mut Side; 2], word: &str) {
    let widths: Option<Vec<f32>> = word.split('-').map(|w| w.parse().ok()).collect();
    if let Some([l, r]) = widths.as_deref() {
        // As wide as a screen: that one may have been larger than this one, and `show` sees to it.
        let sane = |w: f32| w.clamp(Side::LEAST, 2000.0);
        (left.width, right.width) = (sane(*l), sane(*r));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn widths_are_remembered_and_nonsense_is_not() {
        let mut a = [Side::new(At::Left), Side::new(At::Right)];
        let [l, r] = &mut a;
        for nonsense in ["", "300", "a-b", "1-2-3", "NaN"] {
            from_word([&mut *l, &mut *r], nonsense);
            assert_eq!((l.width, r.width), (248.0, 288.0), "{nonsense:?}");
        }
        from_word([&mut *l, &mut *r], "312-5");
        assert_eq!(as_word([&*l, &*r]), "312-200");
    }
}
