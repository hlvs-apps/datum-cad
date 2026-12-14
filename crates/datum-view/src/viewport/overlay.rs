//! What is painted over the picture, in places of the screen: lines with their numbers, marked
//! points, what the pointer caught, the orbit pivot.

use std::sync::Arc;

use datum_view_proto::SnapKind;
use egui::{
    vec2, Align2, Color32, CornerRadius, FontId, Galley, Painter, Pos2, Rect, Shape, Stroke, Vec2,
};

/// Text, background and border of a label.
pub fn colors(dark: bool) -> (Color32, Color32, Color32) {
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

    pub fn paint(self, painter: &Painter, place: Rect, accent: Option<Color32>) {
        let (ink, paper, border) = colors(self.dark);
        let border = accent.unwrap_or(border);
        painter.rect(
            place,
            CornerRadius::same(5),
            paper,
            Stroke::new(if accent.is_some() { 1.8 } else { 1.0 }, border),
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

/// The line of a measurement from `a` to `b` on the screen, with arrow heads. `accent`: it is
/// the marked one.
pub fn dimension_line(painter: &Painter, a: Pos2, b: Pos2, accent: Option<Color32>, dark: bool) {
    let (ink, paper, _) = colors(dark);
    let ink = accent.unwrap_or(ink);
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
    let width = if accent.is_some() { 2.2 } else { 1.4 };
    painter.line_segment(line, Stroke::new(width + 2.6, halo));
    painter.line_segment(line, Stroke::new(width, ink));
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
}

/// The number of a line from `a` to `b`, on it or beside it. Where it was painted.
pub fn line_label(
    painter: &Painter,
    a: Pos2,
    b: Pos2,
    text: &str,
    accent: Option<Color32>,
    dark: bool,
) -> Rect {
    let along = b - a;
    let length = along.length();
    let dir = if length > 1.0 {
        along / length
    } else {
        vec2(1.0, 0.0)
    };
    let side = dir.rot90();
    let size = Label::new(painter, text.to_owned(), dark).size();
    let needed = (dir.x * size.x).abs() + (dir.y * size.y).abs();
    let center = if length > needed + 27.0 {
        a + along * 0.5
    } else {
        // Beside the line, upwards where there is a choice.
        let up = if side.y > 0.0 { -side } else { side };
        let off = 0.5 * ((up.x * size.x).abs() + (up.y * size.y).abs()) + 9.0;
        a + along * 0.5 + up * off
    };
    let near = Rect::from_two_pos(a, b);
    label_at(painter, center, text, near, accent, dark)
}

/// A text around `center`. Never out of the picture, as long as what it belongs to, `near`, is
/// in it.
pub fn label_at(
    painter: &Painter,
    center: Pos2,
    text: &str,
    near: Rect,
    accent: Option<Color32>,
    dark: bool,
) -> Rect {
    let label = Label::new(painter, text.to_owned(), dark);
    let pill = Align2::CENTER_CENTER.anchor_size(center, label.size());
    let clip = painter.clip_rect().shrink(4.0);
    let pill = if clip.intersects(near) {
        within(pill, clip)
    } else {
        pill
    };
    label.paint(painter, pill, accent);
    pill
}

/// What the pointer caught, each kind with a sign of its own.
pub fn caught(painter: &Painter, at: Pos2, kind: SnapKind, color: Color32, dark: bool) {
    let halo = colors(dark).1.gamma_multiply(0.85);
    let p = |x: f32, y: f32| at + vec2(x, y);
    let lines = |lines: &[&[Pos2]]| {
        for stroke in [Stroke::new(4.6, halo), Stroke::new(2.0, color)] {
            for l in lines {
                painter.add(Shape::line(l.to_vec(), stroke));
            }
        }
    };
    let ring = |r: f32| {
        painter.circle_stroke(at, r, Stroke::new(4.6, halo));
        painter.circle_stroke(at, r, Stroke::new(2.0, color));
    };
    let r = 6.0;
    match kind {
        SnapKind::End => lines(&[&[p(-r, -r), p(r, -r), p(r, r), p(-r, r), p(-r, -r)]]),
        SnapKind::Mid => lines(&[&[p(-r, r), p(0.0, -r), p(r, r), p(-r, r)]]),
        SnapKind::Quad => lines(&[&[p(-r, 0.0), p(0.0, -r), p(r, 0.0), p(0.0, r), p(-r, 0.0)]]),
        SnapKind::Center => {
            ring(r);
            lines(&[
                &[p(-r - 4.0, 0.0), p(r + 4.0, 0.0)],
                &[p(0.0, -r - 4.0), p(0.0, r + 4.0)],
            ]);
        }
        SnapKind::Intersection => lines(&[&[p(-r, -r), p(r, r)], &[p(r, -r), p(-r, r)]]),
        SnapKind::Perpendicular => lines(&[
            &[p(-r, -r), p(-r, r), p(r, r)],
            &[p(-r, 0.0), p(0.0, 0.0), p(0.0, r)],
        ]),
        SnapKind::Tangent => {
            ring(r - 1.0);
            lines(&[&[p(-r - 2.0, -r - 1.0), p(r + 2.0, -r - 1.0)]]);
        }
        SnapKind::Edge => lines(&[&[p(-r, -r), p(r, -r), p(-r, r), p(r, r), p(-r, -r)]]),
        SnapKind::Grid => lines(&[&[p(-r, 0.0), p(r, 0.0)], &[p(0.0, -r), p(0.0, r)]]),
        SnapKind::Face | SnapKind::Cut | SnapKind::Free => {
            painter.circle_filled(at, 4.6, halo);
            painter.circle_filled(at, 3.0, color);
        }
    }
}

/// A faint sign where a perpendicular would meet what the pointer is on.
pub fn foot(painter: &Painter, at: Pos2, color: Color32) {
    let faint = color.gamma_multiply(0.55);
    painter.circle_stroke(at, 4.0, Stroke::new(1.4, faint));
    painter.circle_filled(at, 1.4, faint);
}

/// What the pointer says, below it.
pub fn at_pointer(painter: &Painter, pointer: Pos2, text: &str, accent: Color32, dark: bool) {
    let label = Label::new(painter, text.to_owned(), dark);
    let size = label.size();
    let room = painter.clip_rect().shrink(4.0);
    let mut place = Rect::from_min_size(pointer + vec2(16.0, 18.0), size);
    // At the edge of the view on the other side, and never under the pointer itself.
    if place.right() > room.right() {
        place = place.translate(vec2(-size.x - 32.0, 0.0));
    }
    if place.bottom() > room.bottom() {
        place = place.translate(vec2(0.0, -size.y - 34.0));
    }
    label.paint(painter, within(place, room), Some(accent));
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
