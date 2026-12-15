//! The view cube in the corner: shows how the model is turned, and turns it when a face,
//! an edge or a corner of it is clicked. Painted with egui, so it stays sharp.

use egui::epaint::{PathShape, PathStroke};
use egui::{pos2, vec2, Align2, Color32, FontId, Painter, Pos2, Rect, Shape, Stroke, Vec2};

use super::camera::View;
use super::math::*;

/// Half the cube's side in points.
const HALF: f32 = 29.0;
/// The corner of the view it takes up.
const AREA: f32 = 130.0;
const MARGIN: f32 = 4.0;
/// Clicks this far from the middle of a face take the edge or corner there.
const RIM: f64 = 0.62;
const AXIS_LENGTH: f64 = 2.75;

/// A direction to look from: each component -1, 0 or 1.
pub type Zone = [i8; 3];

/// `None` when the view is too small to spare the room.
pub fn area(view: Rect) -> Option<Rect> {
    (view.width() > 2.2 * AREA && view.height() > 1.8 * AREA).then(|| {
        Rect::from_min_size(
            pos2(view.right() - AREA - MARGIN, view.top() + MARGIN),
            Vec2::splat(AREA),
        )
    })
}

pub fn direction(zone: Zone) -> Vec3 {
    zone.map(f64::from)
}

struct Face {
    normal: Zone,
    /// Reading direction and upright direction of the label.
    right: Zone,
    up: Zone,
    label: &'static str,
}

const FACES: [Face; 6] = [
    Face {
        normal: [0, -1, 0],
        right: [1, 0, 0],
        up: [0, 0, 1],
        label: "FRONT",
    },
    Face {
        normal: [0, 1, 0],
        right: [-1, 0, 0],
        up: [0, 0, 1],
        label: "BACK",
    },
    Face {
        normal: [-1, 0, 0],
        right: [0, -1, 0],
        up: [0, 0, 1],
        label: "LEFT",
    },
    Face {
        normal: [1, 0, 0],
        right: [0, 1, 0],
        up: [0, 0, 1],
        label: "RIGHT",
    },
    Face {
        normal: [0, 0, 1],
        right: [1, 0, 0],
        up: [0, 1, 0],
        label: "TOP",
    },
    Face {
        normal: [0, 0, -1],
        right: [1, 0, 0],
        up: [0, -1, 0],
        label: "BOTTOM",
    },
];

/// What of the cube is at a position of the screen.
pub fn zone_at(view: &View, area: Rect, pos: Pos2) -> Option<Zone> {
    let d = (pos - area.center()) / HALF;
    // Looking along -back: the first point of the cube on the line of sight.
    let on_screen = along(scale(view.right, f64::from(d.x)), view.up, -f64::from(d.y));
    let (mut near, mut far) = (f64::NEG_INFINITY, f64::INFINITY);
    for k in 0..3 {
        let (o, dir) = (on_screen[k], -view.back[k]);
        if dir.abs() < 1e-9 {
            if o.abs() > 1.0 {
                return None;
            }
            continue;
        }
        let (a, b) = ((-1.0 - o) / dir, (1.0 - o) / dir);
        near = near.max(a.min(b));
        far = far.min(a.max(b));
    }
    if near > far || !near.is_finite() {
        return None;
    }
    let p = along(on_screen, view.back, -near);
    Some(p.map(|c| if c.abs() > RIM { c.signum() as i8 } else { 0 }))
}

pub fn paint(painter: &Painter, view: &View, area: Rect, dark: bool, hovered: Option<Zone>) {
    let to_screen =
        |p: Vec3| area.center() + HALF * vec2(dot(p, view.right) as f32, -dot(p, view.up) as f32);
    let origin = [-1.0; 3];
    // The axes start at the cube's lowest corner, in front of the cube or behind it.
    let in_front = dot(origin, view.back) > 0.0;
    if !in_front {
        paint_axes(painter, view, dark, &to_screen, origin);
    }
    let tone = |t: f64| {
        let (lo, hi) = if dark { (62.0, 112.0) } else { (206.0, 252.0) };
        let g = lo + (hi - lo) * t.clamp(0.0, 1.0);
        Color32::from_rgb(g as u8, (g + 3.0) as u8, (g + 8.0).min(255.0) as u8)
    };
    let (line, ink, glow) = if dark {
        (
            Color32::from_rgb(24, 28, 33),
            Color32::from_rgb(232, 237, 243),
            Color32::from_rgb(36, 124, 214),
        )
    } else {
        (
            Color32::from_rgb(132, 143, 156),
            Color32::from_rgb(52, 62, 74),
            Color32::from_rgb(128, 190, 255),
        )
    };
    for face in &FACES {
        let n = direction(face.normal);
        let facing = dot(n, view.back);
        if facing <= 0.01 {
            continue;
        }
        let (r, u) = (direction(face.right), direction(face.up));
        let at = |x: f64, y: f64| to_screen(along(along(n, r, x), u, y));
        let square = |x0: f64, y0: f64, x1: f64, y1: f64| {
            vec![at(x0, y0), at(x1, y0), at(x1, y1), at(x0, y1)]
        };
        // Lit from above, like the model.
        let light = 0.35 + 0.35 * dot(n, view.up) + 0.45 * facing;
        painter.add(Shape::convex_polygon(
            square(-1.0, -1.0, 1.0, 1.0),
            tone(light),
            Stroke::NONE,
        ));
        if let Some(zone) = hovered {
            let part = |i: i8| match i {
                -1 => (-1.0, -RIM),
                0 => (-RIM, RIM),
                _ => (RIM, 1.0),
            };
            for i in -1..=1 {
                for j in -1..=1 {
                    let cell: Zone = std::array::from_fn(|k| {
                        face.normal[k] + i * face.right[k] + j * face.up[k]
                    });
                    if cell == zone {
                        let ((x0, x1), (y0, y1)) = (part(i), part(j));
                        painter.add(Shape::convex_polygon(
                            square(x0, y0, x1, y1),
                            glow,
                            Stroke::NONE,
                        ));
                    }
                }
            }
        }
        let mut outline = square(-1.0, -1.0, 1.0, 1.0);
        outline.push(outline[0]);
        painter.add(Shape::line(outline, Stroke::new(1.0, line)));
        // Lettering on a face seen almost from the side is only dirt.
        let strength = ((facing - 0.18) / 0.25).clamp(0.0, 1.0);
        if strength > 0.0 {
            let ink = ink.gamma_multiply(strength as f32);
            for stroke in lettering(face.label) {
                let points: Vec<Pos2> = stroke.iter().map(|p| at(p[0], p[1])).collect();
                painter.add(Shape::Path(PathShape {
                    points,
                    closed: false,
                    fill: Color32::TRANSPARENT,
                    stroke: PathStroke::new(1.15, ink),
                }));
            }
        }
    }
    if in_front {
        paint_axes(painter, view, dark, &to_screen, origin);
    }
}

/// The colours of X, Y and Z.
pub fn axis_colors(dark: bool) -> [Color32; 3] {
    if dark {
        [
            Color32::from_rgb(255, 99, 99),
            Color32::from_rgb(116, 208, 98),
            Color32::from_rgb(98, 160, 255),
        ]
    } else {
        [
            Color32::from_rgb(214, 48, 49),
            Color32::from_rgb(42, 148, 48),
            Color32::from_rgb(32, 98, 220),
        ]
    }
}

fn paint_axes(
    painter: &Painter,
    view: &View,
    dark: bool,
    to_screen: &impl Fn(Vec3) -> Pos2,
    origin: Vec3,
) {
    let colors = axis_colors(dark);
    // The one pointing away most is painted first.
    let mut order = [0usize, 1, 2];
    order.sort_by(|a, b| view.back[*a].total_cmp(&view.back[*b]));
    for k in order {
        let mut dir = [0.0; 3];
        dir[k] = 1.0;
        let a = to_screen(origin);
        let b = to_screen(along(origin, dir, AXIS_LENGTH));
        painter.line_segment([a, b], Stroke::new(1.8, colors[k]));
        let away = (b - a).normalized();
        // Seen end on there is no direction to put the letter in.
        if (b - a).length() > 6.0 {
            painter.text(
                b + away * 7.0,
                Align2::CENTER_CENTER,
                ["X", "Y", "Z"][k],
                FontId::proportional(11.0),
                colors[k],
            );
        }
    }
}

/// A word as strokes in the plane of a face, -1 to 1. A plain stroke lettering instead of
/// the UI font, because it has to lie in the slanted faces and stay sharp there.
fn lettering(word: &str) -> Vec<Vec<[f64; 2]>> {
    const WIDTH: f64 = 4.0;
    const GAP: f64 = 2.0;
    let wide = |c: char| if c == 'I' { 0.0 } else { WIDTH };
    let total: f64 =
        word.chars().map(wide).sum::<f64>() + GAP * (word.chars().count().saturating_sub(1)) as f64;
    // All words have the same letter height, the longest fills the face.
    let s = 1.5 / 34.0;
    let mut x = -0.5 * total;
    let mut out = Vec::new();
    for c in word.chars() {
        for stroke in letter(c) {
            out.push(
                stroke
                    .iter()
                    .map(|[lx, ly]| [(x + lx) * s, (3.0 - ly) * s * 1.15])
                    .collect(),
            );
        }
        x += wide(c) + GAP;
    }
    out
}

/// Strokes on a grid of 4 by 6, y down.
fn letter(c: char) -> &'static [&'static [[f64; 2]]] {
    match c {
        'A' => &[&[[0., 6.], [2., 0.], [4., 6.]], &[[0.7, 4.], [3.3, 4.]]],
        'B' => &[&[
            [0., 3.],
            [3., 3.],
            [4., 4.],
            [4., 5.],
            [3., 6.],
            [0., 6.],
            [0., 0.],
            [3., 0.],
            [4., 1.],
            [4., 2.],
            [3., 3.],
        ]],
        'C' => &[&[
            [4., 1.],
            [3., 0.],
            [1., 0.],
            [0., 1.],
            [0., 5.],
            [1., 6.],
            [3., 6.],
            [4., 5.],
        ]],
        'E' => &[
            &[[4., 0.], [0., 0.], [0., 6.], [4., 6.]],
            &[[0., 3.], [3., 3.]],
        ],
        'F' => &[&[[0., 6.], [0., 0.], [4., 0.]], &[[0., 3.], [3., 3.]]],
        'G' => &[&[
            [4., 1.],
            [3., 0.],
            [1., 0.],
            [0., 1.],
            [0., 5.],
            [1., 6.],
            [3., 6.],
            [4., 5.],
            [4., 3.],
            [2.4, 3.],
        ]],
        'H' => &[
            &[[0., 0.], [0., 6.]],
            &[[4., 0.], [4., 6.]],
            &[[0., 3.], [4., 3.]],
        ],
        'I' => &[&[[0., 0.], [0., 6.]]],
        'K' => &[
            &[[0., 0.], [0., 6.]],
            &[[4., 0.], [0., 4.]],
            &[[1.5, 2.5], [4., 6.]],
        ],
        'L' => &[&[[0., 0.], [0., 6.], [4., 6.]]],
        'M' => &[&[[0., 6.], [0., 0.], [2., 3.5], [4., 0.], [4., 6.]]],
        'N' => &[&[[0., 6.], [0., 0.], [4., 6.], [4., 0.]]],
        'O' => &[&[
            [1., 0.],
            [3., 0.],
            [4., 1.],
            [4., 5.],
            [3., 6.],
            [1., 6.],
            [0., 5.],
            [0., 1.],
            [1., 0.],
        ]],
        'P' => &[&[
            [0., 6.],
            [0., 0.],
            [3., 0.],
            [4., 1.],
            [4., 2.],
            [3., 3.],
            [0., 3.],
        ]],
        'R' => &[
            &[
                [0., 6.],
                [0., 0.],
                [3., 0.],
                [4., 1.],
                [4., 2.],
                [3., 3.],
                [0., 3.],
            ],
            &[[2., 3.], [4., 6.]],
        ],
        'T' => &[&[[0., 0.], [4., 0.]], &[[2., 0.], [2., 6.]]],
        _ => &[],
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_click_on_the_cube_names_the_side_it_shows() {
        let area = Rect::from_min_size(pos2(600.0, 10.0), Vec2::splat(AREA));
        let front = View::default().looking_from([0.0, -1.0, 0.0]);
        let c = area.center();
        assert_eq!(zone_at(&front, area, c), Some([0, -1, 0]));
        // Near the top edge: between front and top.
        let edge = c - vec2(0.0, HALF * 0.9);
        assert_eq!(zone_at(&front, area, edge), Some([0, -1, 1]));
        // The upper right corner.
        let corner = c + vec2(HALF * 0.9, -HALF * 0.9);
        assert_eq!(zone_at(&front, area, corner), Some([1, -1, 1]));
        assert_eq!(zone_at(&front, area, c + vec2(HALF * 1.2, 0.0)), None);

        // From the corner view the middle is the nearest corner of the cube, and every
        // zone, clicked, leads to a view that shows it in the middle.
        let iso = View::default();
        assert_eq!(zone_at(&iso, area, c), Some([1, -1, 1]));
        for x in -1..=1 {
            for y in -1..=1 {
                for z in -1..=1 {
                    let zone = [x, y, z];
                    if zone != [0; 3] {
                        let v = iso.looking_from(direction(zone));
                        assert_eq!(zone_at(&v, area, c), Some(zone));
                    }
                }
            }
        }
    }

    #[test]
    fn every_label_can_be_lettered() {
        for f in &FACES {
            for c in f.label.chars() {
                assert!(!letter(c).is_empty(), "{c} of {}", f.label);
            }
            let widest = lettering(f.label)
                .iter()
                .flatten()
                .fold(0.0_f64, |w, p| w.max(p[0].abs()));
            assert!(widest < 0.9, "{} runs over the face: {widest}", f.label);
        }
    }
}
