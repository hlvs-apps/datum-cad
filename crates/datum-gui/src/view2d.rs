//! Paint one 2D feature plan (HLR edges + the laddered, argument-named dimensions)
//! with egui's `Painter`. Shares [`crate::session::placed_dims`] with the headless
//! rasterizer, so the live view and a `--render` PNG lay dimensions out identically.

use crate::session::{placed_dims, ViewRender};
use datum_core::geom::EdgeKind;
use egui::{Align2, Color32, FontId, Painter, Pos2, Rect, Stroke};

/// A page→screen mapping that fits a plan (outline + dimension ladder) into `rect`.
struct Fit {
    ox: f64,
    oy: f64,
    scale: f64,
    cx: f64,
    cy: f64,
}

impl Fit {
    fn map(&self, p: (f64, f64)) -> Pos2 {
        Pos2::new(
            (self.cx + (p.0 - self.ox) * self.scale) as f32,
            // page +Y is up; screen +Y is down → flip.
            (self.cy - (p.1 - self.oy) * self.scale) as f32,
        )
    }
}

/// A technical-drawing arrowhead with tip at `tip`, pointing away from `from`.
fn arrow(painter: &Painter, tip: Pos2, from: Pos2, size: f32, stroke: Stroke) {
    let d = tip - from;
    let n = d.length().max(1e-6);
    let (ux, uy) = (d.x / n, d.y / n);
    let a = 0.40_f32;
    let (sa, ca) = (a.sin(), a.cos());
    let (bx, by) = (-ux, -uy);
    let b1 = egui::vec2(bx * ca - by * sa, bx * sa + by * ca);
    let b2 = egui::vec2(bx * ca + by * sa, -bx * sa + by * ca);
    painter.line_segment([tip, tip + b1 * size], stroke);
    painter.line_segment([tip, tip + b2 * size], stroke);
}

pub fn paint_plan(painter: &Painter, rect: Rect, vr: &ViewRender) {
    painter.rect_filled(rect, 4.0, Color32::from_gray(250));
    let placed = placed_dims(vr);

    // Fit over the outline edges AND the dimension ladder.
    let (mut lo, mut hi) = ((f64::MAX, f64::MAX), (f64::MIN, f64::MIN));
    let mut grow = |p: (f64, f64)| {
        lo.0 = lo.0.min(p.0);
        lo.1 = lo.1.min(p.1);
        hi.0 = hi.0.max(p.0);
        hi.1 = hi.1.max(p.1);
    };
    for s in &vr.edges {
        grow(s.a);
        grow(s.b);
    }
    for d in &placed {
        grow(d.la);
        grow(d.lb);
        grow(d.label);
    }
    if lo.0 > hi.0 {
        lo = (0.0, 0.0);
        hi = (1.0, 1.0);
    }
    // Reserve room for label text (extends left of the vertical-ladder anchors and
    // above/below the part) so wide labels are not clipped at the panel edge.
    let pad = (hi.0 - lo.0).max(hi.1 - lo.1) * 0.16;
    lo.0 -= pad;
    lo.1 -= pad * 0.4;
    hi.1 += pad * 0.4;
    let span_w = (hi.0 - lo.0).max(1e-6);
    let span_h = (hi.1 - lo.1).max(1e-6);
    let scale = ((rect.width() as f64) / span_w).min((rect.height() as f64) / span_h) * 0.92;
    let fit = Fit {
        ox: (lo.0 + hi.0) * 0.5,
        oy: (lo.1 + hi.1) * 0.5,
        scale,
        cx: rect.center().x as f64,
        cy: rect.center().y as f64,
    };

    // Edges.
    for s in &vr.edges {
        let stroke = match s.kind {
            EdgeKind::Visible => Stroke::new(1.4, Color32::from_gray(40)),
            EdgeKind::Hidden => Stroke::new(0.8, Color32::from_gray(175)),
        };
        painter.line_segment([fit.map(s.a), fit.map(s.b)], stroke);
    }

    // Laddered dimensions: witness lines, dimension line, argument-named label.
    let witness = Stroke::new(0.7, Color32::from_gray(165));
    for d in &placed {
        painter.line_segment([fit.map(d.fa), fit.map(d.la)], witness);
        painter.line_segment([fit.map(d.fb), fit.map(d.lb)], witness);
        let (line, text) = if d.editable {
            (
                Stroke::new(1.6, Color32::from_rgb(0, 110, 190)),
                Color32::from_rgb(0, 80, 150),
            )
        } else {
            (
                Stroke::new(1.0, Color32::from_gray(120)),
                Color32::from_gray(110),
            )
        };
        let (la, lb) = (fit.map(d.la), fit.map(d.lb));
        painter.line_segment([la, lb], line);
        arrow(painter, la, lb, 7.0, line);
        arrow(painter, lb, la, 7.0, line);
        painter.text(
            fit.map(d.label),
            Align2::CENTER_CENTER,
            &d.text,
            FontId::proportional(12.0),
            text,
        );
    }

    painter.text(
        rect.left_top() + egui::vec2(6.0, 4.0),
        Align2::LEFT_TOP,
        format!("{:?}", vr.view),
        FontId::proportional(11.0),
        Color32::from_gray(150),
    );
}
