//! What is painted over the picture: measurements, marked points, the orbit pivot.

use std::sync::Arc;

use egui::{
    vec2, Align2, Color32, CornerRadius, FontId, Galley, Painter, Pos2, Rect, Shape, Stroke, Vec2,
};

use super::Dimension;

/// Text, background and border of a label.
fn colors(dark: bool) -> (Color32, Color32, Color32) {
    if dark {
        (
            Color32::from_rgb(240, 244, 248),
            Color32::from_rgb(28, 32, 38),
            Color32::from_rgb(112, 124, 138),
        )
    } else {
        (
            Color32::from_rgb(17, 24, 32),
            Color32::from_rgb(255, 255, 255),
            Color32::from_rgb(150, 160, 172),
        )
    }
}

/// A few words in a box.
pub struct Label {
    text: Arc<Galley>,
    dark: bool,
}

impl Label {
    pub fn new(painter: &Painter, text: String, dark: bool) -> Label {
        let font = FontId::proportional(13.0);
        Label {
            text: painter.layout_no_wrap(text, font, colors(dark).0),
            dark,
        }
    }

    pub fn size(&self) -> Vec2 {
        self.text.size() + vec2(14.0, 6.0)
    }

    pub fn paint(self, painter: &Painter, place: Rect) {
        let (ink, paper, border) = colors(self.dark);
        painter.rect(
            place,
            CornerRadius::same(5),
            paper,
            Stroke::new(1.0, border),
            egui::StrokeKind::Inside,
        );
        let at = place.center() - 0.5 * self.text.size();
        painter.galley(at, self.text, ink);
    }
}

/// `place` moved as far as needed to be within `room`.
pub fn within(place: Rect, room: Rect) -> Rect {
    place.translate((room.min - place.min).max(Vec2::ZERO) + (room.max - place.max).min(Vec2::ZERO))
}

/// A measurement from `a` to `b` on the screen.
pub fn dimension(painter: &Painter, a: Pos2, b: Pos2, d: &Dimension, dark: bool) {
    let (ink, paper, _) = colors(dark);
    let halo = paper.gamma_multiply(0.75);
    let along = b - a;
    let length = along.length();
    let dir = if length > 1.0 {
        along / length
    } else {
        vec2(1.0, 0.0)
    };
    let side = dir.rot90();

    // Arrow heads inside, or from outside when the two ends are close.
    let (head, half) = (9.0, 3.2);
    let inside = length > 3.5 * head;
    let reach = if inside { 0.0 } else { 2.2 * head };
    let line = [a - dir * reach, b + dir * reach];
    painter.line_segment(line, Stroke::new(4.0, halo));
    painter.line_segment(line, Stroke::new(1.4, ink));
    for (tip, towards) in [(a, dir), (b, -dir)] {
        let back = if inside { towards } else { -towards };
        // The end itself, across the line.
        let tick = [tip - side * 6.0, tip + side * 6.0];
        painter.line_segment(tick, Stroke::new(3.6, halo));
        painter.line_segment(tick, Stroke::new(1.4, ink));
        painter.add(Shape::convex_polygon(
            vec![
                tip,
                tip + back * head + side * half,
                tip + back * head - side * half,
            ],
            ink,
            Stroke::NONE,
        ));
    }

    if d.text.is_empty() {
        return;
    }
    let text = Label::new(painter, d.text.clone(), dark);
    let size = text.size();
    let needed = (dir.x * size.x).abs() + (dir.y * size.y).abs();
    let center = if length > needed + 3.0 * head {
        a + along * 0.5
    } else {
        // Beside the line, upwards where there is a choice.
        let up = if side.y > 0.0 { -side } else { side };
        let off = 0.5 * ((up.x * size.x).abs() + (up.y * size.y).abs()) + 9.0;
        a + along * 0.5 + up * off
    };
    let pill = Align2::CENTER_CENTER.anchor_size(center, size);
    // Never out of the picture, as long as the line itself is in it.
    let clip = painter.clip_rect().shrink(4.0);
    let pill = if clip.intersects(Rect::from_two_pos(a, b)) {
        within(pill, clip)
    } else {
        pill
    };
    text.paint(painter, pill);
}

/// A marked point; `strong` for a selected one.
pub fn point(painter: &Painter, at: Pos2, color: [u8; 3], strong: bool) {
    let [r, g, b] = color;
    let color = Color32::from_rgb(r, g, b);
    let radius = if strong { 6.5 } else { 5.5 };
    painter.circle(
        at,
        radius,
        Color32::from_white_alpha(if strong { 235 } else { 150 }),
        Stroke::new(2.2, color),
    );
    painter.circle_filled(at, 2.2, color);
}

/// The point the model is being turned around.
pub fn pivot(painter: &Painter, at: Pos2, dark: bool) {
    let (ink, halo) = if dark {
        (
            Color32::from_white_alpha(220),
            Color32::from_black_alpha(140),
        )
    } else {
        (
            Color32::from_black_alpha(190),
            Color32::from_white_alpha(190),
        )
    };
    painter.circle_stroke(at, 5.0, Stroke::new(3.2, halo));
    painter.circle_stroke(at, 5.0, Stroke::new(1.4, ink));
    painter.circle_filled(at, 1.6, ink);
}
