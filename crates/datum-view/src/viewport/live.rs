//! Measurements of points as they are drawn: finished ones, and the one whose line follows the
//! pointer. Everything here is in the space of the model and goes on the screen through
//! [`Sheet::at`].

use datum_view_proto::SnapKind;
use egui::{vec2, Color32, FontId, Painter, Pos2, Rect, Stroke};

use super::camera::View;
use super::math::*;
use super::overlay;
use super::plane::{spacing, Plane};
use super::render::Theme;
use super::snap::{Aimed, Blind, Line, Spot};
use super::{gizmo, Dimension, Grid, Pointing, Shape};
use crate::app::words;

/// The radius of the arc of an angle, points.
const ARC: f64 = 38.0;

/// The view, to draw on.
pub struct Sheet<'a> {
    pub painter: &'a Painter,
    pub rect: Rect,
    pub size: [f64; 2],
    pub view: View,
    pub dark: bool,
}

/// What a snap is called, as in Rhino.
pub fn snap_name(kind: SnapKind) -> &'static str {
    match kind {
        SnapKind::End => "End",
        SnapKind::Intersection => "Intersection",
        SnapKind::Mid => "Mid",
        SnapKind::Quad => "Quad",
        SnapKind::Center => "Center",
        SnapKind::Perpendicular => "Perpendicular",
        SnapKind::Tangent => "Tangent",
        SnapKind::Edge => "On edge",
        SnapKind::Face => "On face",
        SnapKind::Cut => "On cut",
        SnapKind::Grid => "Grid",
        SnapKind::Free => "In space",
    }
}

/// The angle at `c` between the directions to `a` and `b`, degrees.
pub fn angle_at(c: [f64; 3], a: [f64; 3], b: [f64; 3]) -> Option<f64> {
    let (u, v) = (unit(sub(a, c))?, unit(sub(b, c))?);
    Some(length(cross(u, v)).atan2(dot(u, v)).to_degrees())
}

/// The length along all `points`.
pub fn length_along(points: &[[f64; 3]]) -> f64 {
    points.windows(2).map(|w| length(sub(w[1], w[0]))).sum()
}

impl Sheet<'_> {
    pub fn at(&self, p: Vec3) -> Option<Pos2> {
        self.view
            .project(p, self.size)
            .filter(|p| p.iter().all(|x| x.abs() < 1e6))
            .map(|p| self.rect.min + vec2(p[0] as f32, p[1] as f32))
    }

    fn accent(&self) -> Color32 {
        let [r, g, b] = Theme::new(self.dark).selected;
        Color32::from_rgb(r, g, b)
    }

    /// A finished measurement. Where its number was painted.
    pub fn dimension(&self, d: &Dimension) -> Option<Rect> {
        let accent = d.marked.then(|| self.accent());
        match (d.shape, &d.points[..]) {
            (Shape::Angle, [a, c, b, ..]) => {
                let near = self.angle(*a, *c, *b, accent)?;
                let rect = Rect::from_center_size(near, vec2(1.0, 1.0));
                let label = overlay::label_at;
                Some(label(self.painter, near, &d.text, rect, accent, self.dark))
            }
            (Shape::Line, [a, b, ..]) => {
                let (p, q) = (self.at(*a)?, self.at(*b)?);
                if d.marked {
                    self.steps(*a, *b);
                }
                overlay::dimension_line(self.painter, p, q, accent, self.dark);
                if d.text.is_empty() {
                    return None;
                }
                let label = overlay::line_label;
                Some(label(self.painter, p, q, &d.text, accent, self.dark))
            }
            (_, [.., b, c]) => {
                self.path(&d.points, accent);
                if d.marked {
                    for w in d.points.windows(2) {
                        if let (Some(p), Some(q)) = (self.at(w[0]), self.at(w[1])) {
                            let text = words::mm(length(sub(w[1], w[0])));
                            self.small(p.lerp(q, 0.5), &text, overlay::colors(self.dark).0);
                        }
                    }
                }
                // Where the path ends, on the side away from where it comes from.
                let (p, q) = (self.at(*b)?, self.at(*c)?);
                let away = (q - p).normalized();
                let near = Rect::from_center_size(q, vec2(1.0, 1.0));
                let at = q + away * 34.0;
                let label = overlay::label_at;
                Some(label(self.painter, at, &d.text, near, accent, self.dark))
            }
            _ => None,
        }
    }

    fn path(&self, points: &[Vec3], accent: Option<Color32>) {
        let (ink, paper, _) = overlay::colors(self.dark);
        let ink = accent.unwrap_or(ink);
        let halo = paper.gamma_multiply(0.75);
        let points: Vec<Pos2> = points.iter().filter_map(|p| self.at(*p)).collect();
        for (stroke, dot) in [(Stroke::new(4.2, halo), 4.8), (Stroke::new(1.6, ink), 3.2)] {
            for w in points.windows(2) {
                self.painter.line_segment([w[0], w[1]], stroke);
            }
            for p in &points {
                self.painter.circle_filled(*p, dot, stroke.color);
            }
        }
    }

    /// The two legs and the arc between them; where its number goes.
    fn angle(&self, a: Vec3, c: Vec3, b: Vec3, accent: Option<Color32>) -> Option<Pos2> {
        self.path(&[a, c, b], accent);
        let (u, v) = (unit(sub(a, c))?, unit(sub(b, c))?);
        let legs = length(sub(a, c)).min(length(sub(b, c)));
        let r = (ARC * self.view.mm_per_point(c, self.size)).min(0.6 * legs);
        let turn = length(cross(u, v)).atan2(dot(u, v));
        // Straight on, any plane will do.
        let side = unit(along(v, u, -dot(u, v))).unwrap_or(plane_axes(u).0);
        let on = |t: f64, r: f64| {
            let (s, k) = (t * turn).sin_cos();
            along(along(c, u, r * k), side, r * s)
        };
        let arc: Vec<Pos2> = (0..=32)
            .filter_map(|i| self.at(on(f64::from(i) / 32.0, r)))
            .collect();
        let (ink, paper, _) = overlay::colors(self.dark);
        let ink = accent.unwrap_or(ink);
        for stroke in [
            Stroke::new(4.2, paper.gamma_multiply(0.75)),
            Stroke::new(1.6, ink),
        ] {
            self.painter.add(egui::Shape::line(arc.clone(), stroke));
        }
        let (middle, corner) = (self.at(on(0.5, r))?, self.at(c)?);
        Some(middle + (middle - corner).normalized() * 26.0)
    }

    /// From `a` along X, then Y, then Z to `b`, each in the colour of its axis.
    fn steps(&self, a: Vec3, b: Vec3) {
        let mut from = a;
        for k in 0..3 {
            let mut to = from;
            to[k] = b[k];
            // A line along one axis is its own step.
            let says = (b[k] - a[k]).abs() > 1e-6 && length(sub(b, a)) - (b[k] - a[k]).abs() > 1e-6;
            if says {
                if let (Some(p), Some(q)) = (self.at(from), self.at(to)) {
                    let color = gizmo::axis_colors(self.dark)[k];
                    self.painter.line_segment([p, q], Stroke::new(1.3, color));
                    if (q - p).length() > 30.0 {
                        let name = ["x", "y", "z"][k];
                        let text = format!("{name} {}", words::num(b[k] - a[k]));
                        self.small(p.lerp(q, 0.5), &text, color);
                    }
                }
            }
            from = to;
        }
    }

    /// A small text with a quiet ground.
    fn small(&self, at: Pos2, text: &str, color: Color32) {
        let font = FontId::proportional(11.5);
        let galley = self.painter.layout_no_wrap(text.to_owned(), font, color);
        let place = Rect::from_center_size(at, galley.size());
        let paper = overlay::colors(self.dark).1.gamma_multiply(0.82);
        self.painter
            .rect_filled(place.expand2(vec2(4.0, 1.0)), 4.0, paper);
        self.painter.galley(place.min, galley, color);
    }

    /// The measurement that is going on: its points so far, the line to the pointer, and what
    /// the pointer caught.
    pub fn pointing(&self, p: &Pointing, found: &Aimed, pointer: Option<Pos2>) {
        let accent = self.accent();
        let spot = found.spot.as_ref();
        if let Some(line) = spot.and_then(|s| s.line).or(p.aim.line) {
            self.guide(&line, &p.aim.plane, p.lifting);
        }
        if let (true, Some(line)) = (p.lifting, p.aim.line) {
            self.post(line.through, spot.map(|s| s.at));
        }
        let mut points = p.points.clone();
        points.extend(spot.map(|s| s.at));
        if let (Shape::Angle, [a, c, b]) = (p.shape, &points[..]) {
            self.angle(*a, *c, *b, Some(accent));
        } else {
            self.path(&points, Some(accent));
        }
        if let Some(at) = found.foot.and_then(|f| self.at(f)) {
            overlay::foot(self.painter, at, accent);
        }
        if let Some(s) = spot {
            self.caught(s, pointer, accent);
        }
        let Some(pointer) = pointer else {
            return;
        };
        if let Some(s) = spot {
            let text = label(p, s);
            overlay::at_pointer(self.painter, pointer, &text, accent, self.dark);
        } else if let Some(blind) = found.blind {
            let text = match blind {
                Blind::Line => "This direction is seen end on. Turn the view.",
                Blind::Plane => "The grid is seen edge on. Turn the view or choose another plane.",
            };
            let quiet = overlay::colors(self.dark).2;
            overlay::at_pointer(self.painter, pointer, text, quiet, self.dark);
        }
    }

    fn caught(&self, s: &Spot, pointer: Option<Pos2>, accent: Color32) {
        let Some(at) = self.at(s.at) else {
            return;
        };
        let thin = Stroke::new(1.2, accent.gamma_multiply(0.7));
        let dashed = |a: Pos2, b: Pos2| {
            for dash in egui::Shape::dashed_line(&[a, b], thin, 5.0, 4.0) {
                self.painter.add(dash);
            }
        };
        let there = self.at(s.caught.at);
        match (s.line, there) {
            // Level with something somewhere else: show with what.
            (Some(_), Some(there)) if (there - at).length() > 2.0 => {
                dashed(at, there);
                overlay::caught(self.painter, there, s.caught.snap, accent, self.dark);
                overlay::caught(self.painter, at, SnapKind::Free, accent, self.dark);
            }
            _ => {
                // The middle of a circle whose rim the pointer is on.
                if let Some(pointer) = pointer.filter(|p| (*p - at).length() > 24.0) {
                    dashed(pointer, at);
                }
                overlay::caught(self.painter, at, s.caught.snap, accent, self.dark);
            }
        }
    }

    /// The whole line a point has to stay on.
    fn guide(&self, line: &Line, plane: &Plane, post: bool) {
        let color = axis_color(line.dir, plane, self.dark).gamma_multiply(0.8);
        let reach = 4.0 * self.view.height;
        // In perspective one end may lie behind the eye: then less of it.
        let end = |way: f64| {
            (0..8).find_map(|k| {
                let far = way * reach / f64::from(1 << k);
                self.at(along(line.through, line.dir, far))
            })
        };
        if let (Some(a), Some(b)) = (end(-1.0), end(1.0)) {
            let width = if post { 0.8 } else { 1.2 };
            self.painter.line_segment([a, b], Stroke::new(width, color));
        }
    }

    /// The way from the construction plane up to a point.
    fn post(&self, foot: Vec3, top: Option<Vec3>) {
        let Some(a) = self.at(foot) else {
            return;
        };
        let accent = self.accent();
        self.painter.circle_stroke(a, 4.0, Stroke::new(1.6, accent));
        if let Some(b) = top.and_then(|t| self.at(t)) {
            self.painter.line_segment([a, b], Stroke::new(1.6, accent));
        }
    }
}

/// What the pointer says: what it caught, and the number a click would give.
pub fn label(p: &Pointing, s: &Spot) -> String {
    let mut name = snap_name(s.caught.snap).to_owned();
    if p.lifting {
        let height = words::mm(dot(sub(s.at, p.aim.plane.origin), p.aim.plane.normal()));
        name = match s.caught.snap {
            SnapKind::Free | SnapKind::Grid => format!("{height} above the plane"),
            _ => format!("{name}, {height} above the plane"),
        };
    } else if s.line.is_some() && matches!(s.caught.snap, SnapKind::Free | SnapKind::Grid) {
        name = "Along the line".into();
    }
    // Still where the last click was.
    if (p.points.last()).is_some_and(|last| length(sub(s.at, *last)) < 1e-9) {
        return name;
    }
    let about = if s.caught.asks || !p.sure { "≈ " } else { "" };
    let value = match (p.shape, &p.points[..]) {
        (_, []) => return name,
        (Shape::Angle, [_]) => return name,
        (Shape::Angle, [a, c, ..]) => match angle_at(*c, *a, s.at) {
            Some(deg) => words::deg(deg),
            None => return name,
        },
        (Shape::Path, [.., last]) if p.points.len() > 1 => {
            let step = length(sub(s.at, *last));
            let all = length_along(&p.points) + step;
            format!("{}, in all {}", words::mm(step), words::mm(all))
        }
        (_, [.., last]) => words::mm(length(sub(s.at, *last))),
    };
    format!("{about}{value}   {name}")
}

/// The colour of a direction: that of its axis, or of the place it has among those of a slanted
/// plane.
fn axis_color(dir: Vec3, plane: &Plane, dark: bool) -> Color32 {
    match plane.axis_of(dir) {
        Some(k) => gizmo::axis_colors(dark)[k],
        None if dark => Color32::from_gray(200),
        None => Color32::from_gray(90),
    }
}

/// Which plane the grid lies on and how far apart its lines are: small, below the view cube.
pub fn grid_name(
    painter: &Painter,
    rect: Rect,
    cube: Option<Rect>,
    grid: &Grid,
    view: &View,
    size: [f64; 2],
    dark: bool,
) {
    let step = spacing(view, size);
    let step = if step < 1.0 {
        format!("{step:.1}")
    } else {
        format!("{step:.0}")
    };
    let text = format!("{}, grid {step} mm", grid.name);
    let (ink, paper, _) = overlay::colors(dark);
    let galley = painter.layout_no_wrap(text, FontId::proportional(11.5), ink);
    let at = match cube {
        Some(c) => egui::pos2(c.center().x - 0.5 * galley.size().x, c.bottom() + 2.0),
        None => rect.right_top() + vec2(-galley.size().x - 10.0, 8.0),
    };
    let place = overlay::within(Rect::from_min_size(at, galley.size()), rect.shrink(8.0));
    painter.rect_filled(
        place.expand2(vec2(5.0, 2.0)),
        4.0,
        paper.gamma_multiply(0.6),
    );
    painter.galley(place.min, galley, ink);
}
