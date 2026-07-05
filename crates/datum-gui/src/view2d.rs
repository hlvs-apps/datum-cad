//! Paint one 2D feature plan (HLR edges + the laddered, argument-named dimensions)
//! with egui's `Painter`. Shares [`crate::session::placed_dims`] with the headless
//! rasterizer, so the live view and a `--render` PNG lay dimensions out identically.

use crate::session::{fit_page, gap_points, PlacedDim, ViewRender};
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

/// Paint the plan and hit-test its editable dimension labels. Returns the argument a
/// label was clicked for (if any) — the caller opens the inline editor for it.
///
/// `placed` is the laddered dimension layout for this view, precomputed and cached by
/// the caller (`app`) keyed on `(generation, viewport_px)` — see `session::placed_dims`.
/// Consuming it here keeps the heavy layout off the per-frame paint path.
pub fn paint_plan(
    ui: &mut egui::Ui,
    rect: Rect,
    vr: &ViewRender,
    placed: &[PlacedDim],
) -> Option<String> {
    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, 4.0, Color32::from_gray(250));
    let viewport = (rect.width() as f64, rect.height() as f64);

    // Fit over the outline edges AND the placed dimension ladder (witness origins,
    // ladder lines, labels) — the SAME bbox `placed_dims` solved its step against, so
    // the live view and the headless raster map page mm to pixels identically.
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
    for d in placed {
        grow(d.fa);
        grow(d.fb);
        grow(d.la);
        grow(d.lb);
        grow(d.label);
    }
    if lo.0 > hi.0 {
        lo = (0.0, 0.0);
        hi = (1.0, 1.0);
    }
    let f = fit_page(lo, hi, viewport);
    let fit = Fit {
        ox: f.ox,
        oy: f.oy,
        scale: f.scale,
        // fit_page's cx/cy are the viewport center in LOCAL pixels; offset by the
        // sub-rectangle's origin to get absolute screen coordinates.
        cx: rect.min.x as f64 + f.cx,
        cy: rect.min.y as f64 + f.cy,
    };

    // Edges.
    for s in &vr.edges {
        let stroke = match s.kind {
            EdgeKind::Visible => Stroke::new(1.4, Color32::from_gray(40)),
            EdgeKind::Hidden => Stroke::new(0.8, Color32::from_gray(175)),
        };
        painter.line_segment([fit.map(s.a), fit.map(s.b)], stroke);
    }

    // Laddered dimensions: witness lines, a TWO-segment dimension line leaving a gap for
    // the label centered ON it, and a click target over each editable label so a
    // dimension can be edited right on the drawing. Degenerate dims render as note rows.
    let witness = Stroke::new(0.7, Color32::from_gray(165));
    let mut clicked: Option<String> = None;
    for (i, d) in placed.iter().enumerate() {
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
        let lc = fit.map(d.label);
        if d.is_note {
            // A note row: just the `name = value` text, left-anchored, no geometry.
            painter.text(lc, Align2::LEFT_CENTER, &d.text, FontId::proportional(12.0), text);
        } else {
            painter.line_segment([fit.map(d.fa), fit.map(d.la)], witness);
            painter.line_segment([fit.map(d.fb), fit.map(d.lb)], witness);
            let (la, lb) = (fit.map(d.la), fit.map(d.lb));
            // Two segments leaving a gap around the label (page-space dir · gap_half).
            let (g1, g2) = gap_points(d.la, d.lb, d.label, d.gap_half);
            painter.line_segment([la, fit.map(g1)], line);
            painter.line_segment([fit.map(g2), lb], line);
            arrow(&painter, la, lb, 7.0, line);
            arrow(&painter, lb, la, 7.0, line);
            painter.text(lc, Align2::CENTER_CENTER, &d.text, FontId::proportional(12.0), text);
        }

        if d.editable {
            if let Some(param) = &d.param {
                let w = (2.0 * d.half_w * fit.scale) as f32 + 10.0;
                let h = (2.0 * d.half_h * fit.scale) as f32 + 6.0;
                let anchor = if d.is_note {
                    lc + egui::vec2(w * 0.5 - 5.0, 0.0)
                } else {
                    lc
                };
                let hit = Rect::from_center_size(anchor, egui::vec2(w, h));
                let resp = ui.interact(
                    hit,
                    egui::Id::new(("dim-edit", format!("{:?}", vr.view), i)),
                    egui::Sense::click(),
                );
                if resp.hovered() {
                    ui.ctx().set_cursor_icon(egui::CursorIcon::PointingHand);
                    painter.rect_stroke(
                        hit,
                        2.0,
                        Stroke::new(1.0, Color32::from_rgb(0, 140, 220)),
                    );
                }
                if resp.clicked() {
                    clicked = Some(param.clone());
                }
            }
        }
    }

    painter.text(
        rect.left_top() + egui::vec2(6.0, 4.0),
        Align2::LEFT_TOP,
        format!("{:?}", vr.view),
        FontId::proportional(11.0),
        Color32::from_gray(150),
    );
    clicked
}
