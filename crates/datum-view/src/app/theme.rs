//! Colours and sizes, dark and light.

use egui::{Color32, CornerRadius, FontFamily, FontId, Margin, Stroke, TextStyle, Theme};

/// Colours egui has no name for.
#[derive(Clone, Copy, Debug)]
pub struct Tokens {
    pub panel: Color32,
    /// Raised things on a panel or on the 3D view.
    pub card: Color32,
    /// Sunken things: code, text fields.
    pub well: Color32,
    pub line: Color32,
    pub text: Color32,
    pub strong: Color32,
    pub weak: Color32,
    pub accent: Color32,
    /// Text on `accent`.
    pub on_accent: Color32,
    pub ok: Color32,
    pub warn: Color32,
    pub error: Color32,
}

const fn rgb(hex: u32) -> Color32 {
    Color32::from_rgb((hex >> 16) as u8, (hex >> 8) as u8, hex as u8)
}

const DARK: Tokens = Tokens {
    panel: rgb(0x1d2024),
    card: rgb(0x282c32),
    well: rgb(0x14161a),
    line: rgb(0x383d45),
    text: rgb(0xd2d6dc),
    strong: rgb(0xf4f6f8),
    weak: rgb(0x9aa2ad),
    accent: rgb(0x5aa2ff),
    on_accent: rgb(0x0b1524),
    ok: rgb(0x6cc488),
    warn: rgb(0xe8b04b),
    error: rgb(0xf08078),
};

const LIGHT: Tokens = Tokens {
    panel: rgb(0xf5f6f8),
    card: rgb(0xffffff),
    well: rgb(0xe9ecf0),
    line: rgb(0xcfd4db),
    text: rgb(0x2b3037),
    strong: rgb(0x0d1014),
    weak: rgb(0x59616c),
    accent: rgb(0x1a66cc),
    on_accent: rgb(0xffffff),
    ok: rgb(0x1f7a3d),
    warn: rgb(0x8a5a00),
    error: rgb(0xb3261e),
};

pub fn tokens_of(theme: Theme) -> &'static Tokens {
    match theme {
        Theme::Dark => &DARK,
        Theme::Light => &LIGHT,
    }
}

pub fn tokens(ui: &egui::Ui) -> &'static Tokens {
    tokens_of(if ui.visuals().dark_mode {
        Theme::Dark
    } else {
        Theme::Light
    })
}

fn fingers_id() -> egui::Id {
    egui::Id::unique("fingers use the window")
}

/// Whether the window is used with fingers. Kept with egui, so that whatever draws a control or
/// names a gesture finds it.
pub fn fingers(ctx: &egui::Context) -> bool {
    ctx.data(|d| d.get_temp(fingers_id())).unwrap_or(false)
}

/// Make everything one can touch as large as a fingertip, or as small as a pointer needs it.
pub fn set_fingers(ctx: &egui::Context, on: bool) {
    if fingers(ctx) == on {
        return;
    }
    ctx.data_mut(|d| d.insert_temp(fingers_id(), on));
    // A finger neither comes down twice in one place nor rests quite still.
    let usual = egui::Options::default().input_options.max_click_dist;
    ctx.options_mut(|o| o.input_options.max_click_dist = if on { 14.0 } else { usual });
    for theme in [Theme::Dark, Theme::Light] {
        ctx.style_mut_of(theme, |s| {
            // Also what `style` leaves as it is.
            s.spacing = Default::default();
            s.interaction = Default::default();
            style(s, tokens_of(theme));
            if on {
                for_fingers(s);
            }
        });
    }
}

/// Small beside a pointer, and as large as any other under a finger.
pub fn small_button(ui: &mut egui::Ui, text: &str) -> egui::Response {
    if fingers(ui.ctx()) {
        ui.button(text)
    } else {
        ui.small_button(text)
    }
}

/// As high as what stands in a line of text, and under a finger a little higher.
pub fn in_line(ui: &egui::Ui, high: f32) -> f32 {
    if fingers(ui.ctx()) {
        high.max(32.0)
    } else {
        high
    }
}

pub fn install(ctx: &egui::Context) {
    let mut fonts = egui::FontDefinitions::default();
    // Hack knows the arrows, dots and Greek letters the text font lacks.
    if let Some(prop) = fonts.families.get_mut(&FontFamily::Proportional) {
        prop.insert(prop.len().min(1), "Hack".to_owned());
    }
    ctx.set_fonts(fonts);
    for theme in [Theme::Dark, Theme::Light] {
        ctx.style_mut_of(theme, |s| style(s, tokens_of(theme)));
    }
}

fn style(s: &mut egui::Style, t: &Tokens) {
    let prop = |size| FontId::new(size, FontFamily::Proportional);
    s.text_styles = [
        (TextStyle::Small, prop(12.0)),
        (TextStyle::Body, prop(14.0)),
        (TextStyle::Button, prop(14.0)),
        (TextStyle::Heading, prop(18.0)),
        (
            TextStyle::Monospace,
            FontId::new(12.5, FontFamily::Monospace),
        ),
    ]
    .into();
    s.spacing.item_spacing = egui::vec2(8.0, 6.0);
    s.spacing.button_padding = egui::vec2(8.0, 3.0);
    s.spacing.interact_size.y = 24.0;
    s.spacing.menu_margin = Margin::same(6);
    s.spacing.window_margin = Margin::same(12);
    s.spacing.slider_width = 150.0;
    s.spacing.scroll = egui::style::ScrollStyle::thin();
    // To bounce at the end of a list, fingers and momentum must be told apart for sure. On the
    // web that is a guess.
    s.spacing.scroll.kinetic.rubber_band = false;

    let v = &mut s.visuals;
    v.panel_fill = t.panel;
    v.window_fill = t.card;
    v.window_stroke = Stroke::new(1.0, t.line);
    v.window_corner_radius = CornerRadius::same(8);
    v.menu_corner_radius = CornerRadius::same(8);
    v.extreme_bg_color = t.well;
    v.faint_bg_color = t.card;
    v.code.bg_color = t.well;
    v.weak_text_color = Some(t.weak);
    v.hyperlink_color = t.accent;
    v.warn_fg_color = t.warn;
    v.error_fg_color = t.error;
    v.selection.bg_fill = t
        .accent
        .gamma_multiply(if v.dark_mode { 0.35 } else { 0.22 });
    v.selection.stroke = Stroke::new(1.0, t.strong);
    v.popup_shadow.color = Color32::from_black_alpha(if v.dark_mode { 110 } else { 40 });
    v.window_shadow = v.popup_shadow;
    v.slider_trailing_fill = true;

    let round = CornerRadius::same(6);
    let w = &mut v.widgets;
    w.noninteractive.fg_stroke = Stroke::new(1.0, t.text);
    w.noninteractive.bg_stroke = Stroke::new(1.0, t.line);
    w.noninteractive.corner_radius = round;
    let face = |c: Color32, by: f32| {
        // Towards the text colour: lighter in the dark, darker in the light.
        c.lerp_to_gamma(t.text, by)
    };
    for (state, by, fg) in [
        (&mut w.inactive, 0.08, t.text),
        (&mut w.hovered, 0.16, t.strong),
        (&mut w.active, 0.24, t.strong),
        (&mut w.open, 0.14, t.strong),
    ] {
        state.weak_bg_fill = face(t.card, by);
        state.bg_fill = face(t.card, by + 0.04);
        state.fg_stroke = Stroke::new(1.0, fg);
        state.bg_stroke = Stroke::NONE;
        state.corner_radius = round;
        state.expansion = 0.0;
    }
    // Where the keyboard is must be visible.
    w.active.bg_stroke = Stroke::new(1.0, t.accent);
    w.hovered.bg_stroke = Stroke::new(1.0, face(t.card, 0.3));
}

fn for_fingers(s: &mut egui::Style) {
    for (what, size) in [
        (TextStyle::Small, 13.0),
        (TextStyle::Body, 15.0),
        (TextStyle::Button, 15.0),
    ] {
        s.text_styles
            .insert(what, FontId::new(size, FontFamily::Proportional));
    }
    s.spacing.interact_size.y = 40.0;
    s.spacing.button_padding = egui::vec2(10.0, 6.0);
    // The knob of a slider is as large as the line it is in, and this line is high.
    s.spacing.slider_rail_height = 6.0;
    s.interaction.resize_grab_radius_side = 14.0;
    s.interaction.interact_radius = 8.0;
}

#[cfg(test)]
mod tests {
    use super::*;

    /// WCAG contrast ratio.
    fn contrast(a: Color32, b: Color32) -> f32 {
        let lum = |c: Color32| {
            let [r, g, b, _] = egui::Rgba::from(c).to_array();
            0.2126 * r + 0.7152 * g + 0.0722 * b + 0.05
        };
        let (a, b) = (lum(a), lum(b));
        a.max(b) / a.min(b)
    }

    #[test]
    fn every_text_colour_is_readable_on_every_ground() {
        for t in [&DARK, &LIGHT] {
            for ground in [t.panel, t.card, t.well] {
                for (name, text) in [
                    ("text", t.text),
                    ("strong", t.strong),
                    ("weak", t.weak),
                    ("accent", t.accent),
                    ("ok", t.ok),
                    ("warn", t.warn),
                    ("error", t.error),
                ] {
                    let c = contrast(text, ground);
                    assert!(c >= 4.5, "{name} {text:?} on {ground:?}: {c:.2}");
                }
            }
            assert!(contrast(t.on_accent, t.accent) >= 4.5);
        }
    }
}
