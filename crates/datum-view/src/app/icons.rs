//! Small line icons, drawn, so they look alike in every font and theme.

use egui::{pos2, vec2, Align2, Color32, Painter, Pos2, Rect, Response, Sense, Shape, Stroke, Ui};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Icon {
    Eye,
    EyeOff,
    Right,
    Down,
    Close,
    Reload,
    Reset,
    Ruler,
    Cut,
    Fit,
    Flip,
    Moon,
    Sun,
    Panel,
    PanelRight,
    Up,
    Copy,
    Zoom,
    FullScreen,
    LeaveFullScreen,
    ModelOnly,
    Pin,
    Message,
    More,
    Explode,
    Brick,
    Play,
    Pause,
    StepBack,
    StepOn,
}

/// Paint `icon` into the middle of `rect`.
pub fn paint(p: &Painter, rect: Rect, icon: Icon, color: Color32) {
    let side = rect.width().min(rect.height());
    let o = rect.center() - vec2(side, side) / 2.0;
    // Unit square, y down.
    let at = |x: f32, y: f32| pos2(o.x + x * side, o.y + y * side);
    let s = Stroke::new((side / 11.0).max(1.2), color);
    let line = |pts: &[(f32, f32)]| {
        p.add(Shape::line(pts.iter().map(|q| at(q.0, q.1)).collect(), s));
    };
    let fill = |pts: &[(f32, f32)]| {
        let pts = pts.iter().map(|q| at(q.0, q.1)).collect();
        p.add(Shape::convex_polygon(pts, color, Stroke::NONE));
    };
    let arc = |cx: f32, cy: f32, r: f32, from: f32, to: f32| {
        let pts = (0..=20)
            .map(|i| {
                let a = (from + (to - from) * i as f32 / 20.0).to_radians();
                at(cx + r * a.cos(), cy + r * a.sin())
            })
            .collect();
        p.add(Shape::line(pts, s));
    };
    let eye = || {
        arc(0.5, 0.82, 0.52, -140.0, -40.0);
        arc(0.5, 0.18, 0.52, 40.0, 140.0);
    };
    match icon {
        Icon::Eye => {
            eye();
            p.circle_filled(at(0.5, 0.5), side * 0.12, color);
        }
        Icon::EyeOff => {
            eye();
            line(&[(0.15, 0.85), (0.85, 0.15)]);
        }
        Icon::Right => line(&[(0.38, 0.25), (0.63, 0.5), (0.38, 0.75)]),
        Icon::Down => line(&[(0.25, 0.38), (0.5, 0.63), (0.75, 0.38)]),
        Icon::Up => line(&[(0.25, 0.62), (0.5, 0.37), (0.75, 0.62)]),
        Icon::Close => {
            line(&[(0.25, 0.25), (0.75, 0.75)]);
            line(&[(0.75, 0.25), (0.25, 0.75)]);
        }
        Icon::Reload => {
            arc(0.5, 0.52, 0.34, -60.0, 220.0);
            line(&[(0.48, 0.06), (0.69, 0.22), (0.5, 0.4)]);
        }
        Icon::Reset => {
            arc(0.52, 0.55, 0.32, -150.0, 120.0);
            line(&[(0.2, 0.12), (0.23, 0.42), (0.52, 0.38)]);
        }
        Icon::Ruler => {
            line(&[
                (0.05, 0.68),
                (0.68, 0.05),
                (0.95, 0.32),
                (0.32, 0.95),
                (0.05, 0.68),
            ]);
            for (x, y) in [(0.22, 0.51), (0.365, 0.365), (0.51, 0.22)] {
                line(&[(x, y), (x + 0.13, y + 0.13)]);
            }
        }
        Icon::Cut => {
            line(&[
                (0.12, 0.3),
                (0.5, 0.1),
                (0.88, 0.3),
                (0.88, 0.72),
                (0.5, 0.92),
                (0.12, 0.72),
                (0.12, 0.3),
            ]);
            p.add(Shape::convex_polygon(
                vec![
                    at(0.12, 0.5),
                    at(0.88, 0.5),
                    at(0.88, 0.72),
                    at(0.5, 0.92),
                    at(0.12, 0.72),
                ],
                color.gamma_multiply(0.45),
                Stroke::NONE,
            ));
            line(&[(0.02, 0.5), (0.98, 0.5)]);
        }
        Icon::Fit => {
            for (x, y, dx, dy) in [
                (0.1, 0.1, 1.0, 1.0),
                (0.9, 0.1, -1.0, 1.0),
                (0.1, 0.9, 1.0, -1.0),
                (0.9, 0.9, -1.0, -1.0),
            ] {
                line(&[(x + 0.25 * dx, y), (x, y), (x, y + 0.25 * dy)]);
            }
            p.circle_filled(at(0.5, 0.5), side * 0.1, color);
        }
        Icon::Flip => {
            line(&[(0.1, 0.35), (0.9, 0.35), (0.68, 0.13)]);
            line(&[(0.9, 0.65), (0.1, 0.65), (0.32, 0.87)]);
        }
        Icon::Moon => {
            arc(0.5, 0.5, 0.38, 30.0, 285.0);
            arc(0.72, 0.32, 0.36, 85.0, 200.0);
        }
        Icon::Sun => {
            p.circle_stroke(at(0.5, 0.5), side * 0.2, s);
            for k in 0..8 {
                let (sin, cos) = (k as f32 * std::f32::consts::FRAC_PI_4).sin_cos();
                line(&[
                    (0.5 + 0.34 * cos, 0.5 + 0.34 * sin),
                    (0.5 + 0.47 * cos, 0.5 + 0.47 * sin),
                ]);
            }
        }
        Icon::Panel | Icon::PanelRight => {
            p.rect_stroke(
                Rect::from_min_max(at(0.08, 0.15), at(0.92, 0.85)),
                side * 0.12,
                s,
                egui::StrokeKind::Middle,
            );
            let x = if icon == Icon::Panel { 0.36 } else { 0.64 };
            line(&[(x, 0.15), (x, 0.85)]);
        }
        Icon::Copy => {
            for (a, b) in [((0.32, 0.32), (0.9, 0.9)), ((0.1, 0.1), (0.68, 0.68))] {
                p.rect_stroke(
                    Rect::from_min_max(at(a.0, a.1), at(b.0, b.1)),
                    side * 0.1,
                    s,
                    egui::StrokeKind::Middle,
                );
            }
        }
        Icon::Zoom => {
            p.circle_stroke(at(0.42, 0.42), side * 0.3, s);
            line(&[(0.64, 0.64), (0.92, 0.92)]);
        }
        // A window with nothing but a body in it.
        Icon::ModelOnly => {
            p.rect_stroke(
                Rect::from_min_max(at(0.04, 0.1), at(0.96, 0.9)),
                side * 0.12,
                s,
                egui::StrokeKind::Middle,
            );
            let body = [
                (0.5, 0.24),
                (0.73, 0.37),
                (0.73, 0.63),
                (0.5, 0.76),
                (0.27, 0.63),
                (0.27, 0.37),
            ];
            let body = body.iter().map(|q| at(q.0, q.1)).collect();
            p.add(Shape::convex_polygon(body, color, Stroke::NONE));
        }
        Icon::Pin => {
            line(&[(0.32, 0.08), (0.68, 0.08)]);
            line(&[
                (0.38, 0.08),
                (0.36, 0.42),
                (0.2, 0.6),
                (0.8, 0.6),
                (0.64, 0.42),
                (0.62, 0.08),
            ]);
            line(&[(0.5, 0.6), (0.5, 0.96)]);
        }
        Icon::Message => {
            line(&[
                (0.08, 0.14),
                (0.92, 0.14),
                (0.92, 0.7),
                (0.5, 0.7),
                (0.28, 0.92),
                (0.28, 0.7),
                (0.08, 0.7),
                (0.08, 0.14),
            ]);
        }
        Icon::More => {
            for y in [0.18, 0.5, 0.82] {
                p.circle_filled(at(0.5, y), side * 0.1, color);
            }
        }
        // Three plates off each other.
        Icon::Explode => {
            for y in [0.17, 0.5, 0.83] {
                line(&[
                    (0.08, y),
                    (0.5, y - 0.14),
                    (0.92, y),
                    (0.5, y + 0.14),
                    (0.08, y),
                ]);
            }
        }
        // A toy brick: put together piece by piece.
        Icon::Brick => {
            line(&[
                (0.06, 0.4),
                (0.94, 0.4),
                (0.94, 0.86),
                (0.06, 0.86),
                (0.06, 0.4),
            ]);
            for x in [0.2, 0.58] {
                line(&[(x, 0.4), (x, 0.2), (x + 0.22, 0.2), (x + 0.22, 0.4)]);
            }
        }
        Icon::Play => fill(&[(0.24, 0.12), (0.88, 0.5), (0.24, 0.88)]),
        Icon::Pause => {
            for x in [0.2, 0.58] {
                fill(&[(x, 0.14), (x + 0.22, 0.14), (x + 0.22, 0.86), (x, 0.86)]);
            }
        }
        Icon::StepBack => {
            fill(&[(0.82, 0.16), (0.82, 0.84), (0.3, 0.5)]);
            line(&[(0.2, 0.16), (0.2, 0.84)]);
        }
        Icon::StepOn => {
            fill(&[(0.18, 0.16), (0.7, 0.5), (0.18, 0.84)]);
            line(&[(0.8, 0.16), (0.8, 0.84)]);
        }
        // Two arrows, apart and towards each other. The four corners are `Fit`.
        Icon::FullScreen | Icon::LeaveFullScreen => {
            for d in [-1.0, 1.0] {
                let to = |k: f32| (0.5 - d * k, 0.5 + d * k);
                let (tip, end) = match icon {
                    Icon::FullScreen => (0.42, 0.1),
                    _ => (0.1, 0.42),
                };
                let (x, y) = to(tip);
                let back = 0.28 * d * (end - tip).signum();
                line(&[to(tip), to(end)]);
                line(&[(x - back, y), (x, y), (x, y + back)]);
            }
        }
    }
}

/// Where in a square button the icon is: under a finger the button grows, the icon does not.
fn inside(square: Rect) -> Rect {
    square.shrink(((square.width() - 18.0) / 2.0).max(6.0))
}

/// A square icon button. `label` names it for screen readers and, with `tip`, on hover.
pub fn button(ui: &mut Ui, icon: Icon, label: &str, tip: &str, on: bool) -> Response {
    let side = ui.spacing().interact_size.y;
    let (rect, r) = ui.allocate_exact_size(vec2(side, side), Sense::click());
    r.widget_info(|| egui::WidgetInfo::selected(egui::Role::Button, ui.is_enabled(), on, label));
    if ui.is_rect_visible(rect) {
        paint_button(ui, rect, &r, icon, on);
    }
    let text = if tip.is_empty() { label } else { tip };
    r.on_hover_text(text).on_disabled_hover_text(text)
}

fn paint_button(ui: &Ui, rect: Rect, r: &Response, icon: Icon, on: bool) {
    let v = ui.style().interact_selectable(r, on);
    let lit = on || r.hovered() || r.has_focus();
    if lit {
        ui.painter().rect(
            rect,
            6.0,
            v.weak_bg_fill,
            v.bg_stroke,
            egui::StrokeKind::Inside,
        );
    }
    let color = if lit {
        v.text_color()
    } else {
        ui.visuals().weak_text_color()
    };
    paint(ui.painter(), inside(rect), icon, color);
}

/// A button with an icon and its words.
pub fn text_button(ui: &mut Ui, icon: Icon, label: &str, tip: &str, on: bool) -> Response {
    let font = egui::TextStyle::Button.resolve(ui.style());
    let galley = ui
        .painter()
        .layout_no_wrap(label.to_owned(), font, Color32::PLACEHOLDER);
    let h = ui.spacing().interact_size.y;
    let size = vec2(h + galley.size().x + 8.0, h);
    let (rect, r) = ui.allocate_exact_size(size, Sense::click());
    r.widget_info(|| egui::WidgetInfo::selected(egui::Role::Button, ui.is_enabled(), on, label));
    if ui.is_rect_visible(rect) {
        let v = ui.style().interact_selectable(&r, on);
        let lit = on || r.hovered() || r.has_focus();
        if lit {
            ui.painter().rect(
                rect,
                6.0,
                v.weak_bg_fill,
                v.bg_stroke,
                egui::StrokeKind::Inside,
            );
        }
        let square = Rect::from_min_size(rect.min, vec2(h, h));
        paint(ui.painter(), inside(square), icon, v.text_color());
        let pos: Pos2 = Align2::LEFT_CENTER
            .align_size_within_rect(galley.size(), rect.with_min_x(rect.min.x + h))
            .min;
        ui.painter().galley(pos, galley, v.text_color());
    }
    r.on_hover_text(tip).on_disabled_hover_text(tip)
}
