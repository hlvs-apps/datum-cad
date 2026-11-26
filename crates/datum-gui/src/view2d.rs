//! Paint one 2D feature plan (HLR edges + the laddered, decluttered dimensions) with
//! egui's `Painter`. Shares [`crate::session::placed_dims`] / [`crate::session::plan_bbox`]
//! with the headless rasterizer, so the live view and a `--render` PNG lay dimensions
//! out identically. Editable dimensions are scrub-to-edit controls right on the drawing.

use crate::session::{dim_label_value, fit_plan, gap_points, PlacedDim, ViewRender};
use datum_core::geom::EdgeKind;
use datum_core::units::Quantity;
use egui::{Align2, Color32, FontId, Painter, Pos2, Rect, Stroke};
use std::collections::BTreeMap;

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

/// Paint the plan and turn its editable dimension labels into scrub-to-edit controls,
/// right on the drawing (like an [`egui::DragValue`], and like the 3D zoom). Returns
/// `(param, drag_delta_x_px)` for the label being dragged this frame — the caller
/// applies the scrub LIVE (pins the row, nudges its value, re-rebuilds on the debounce).
/// Only one label drags at a time (one pointer).
///
/// `placed` is the laddered dimension layout for this view, precomputed and cached by
/// the caller (`app`) keyed on `(generation, viewport_px)`. `live` is the caller's
/// current per-parameter display values — an editable label reads its number from here
/// so a scrub shows immediately, before the (slower) geometry rebuild lands.
pub fn paint_plan(
    ui: &mut egui::Ui,
    rect: Rect,
    vr: &ViewRender,
    placed: &[PlacedDim],
    live: &BTreeMap<String, Quantity>,
) -> Option<(String, f32)> {
    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, 4.0, Color32::from_gray(250));
    let viewport = (rect.width() as f64, rect.height() as f64);

    // Fit over the outline edges AND the placed dimension layout, keeping the part
    // prominent (the shared `fit_plan` floors the part on a narrow panel and clips the
    // far-left label column). The SAME fit `placed_dims` iterated its scale against and
    // the headless raster uses, so the live view and a `--render` PNG map page mm to
    // pixels identically.
    let f = fit_plan(&vr.edges, placed, viewport);
    let fit = Fit {
        ox: f.ox,
        oy: f.oy,
        scale: f.scale,
        // fit_plan's cx/cy are the viewport center in LOCAL pixels; offset by the
        // sub-rectangle's origin to get absolute screen coordinates.
        cx: rect.min.x as f64 + f.cx,
        cy: rect.min.y as f64 + f.cy,
    };

    // Edges.
    for s in &vr.edges {
        let stroke = match s.kind {
            EdgeKind::Visible => Stroke::new(1.4_f32, Color32::from_gray(40)),
            EdgeKind::Hidden => Stroke::new(0.8_f32, Color32::from_gray(175)),
        };
        painter.line_segment([fit.map(s.a), fit.map(s.b)], stroke);
    }

    // Laddered dimensions: witness lines, the dimension line + arrowheads, and the value
    // label — either ON the line (two-segment gap) or decluttered into the leader column
    // (full line + a thin leader). Each editable label is a drag-to-scrub control.
    let witness = Stroke::new(0.7_f32, Color32::from_gray(165));
    let leader_stroke = Stroke::new(0.7_f32, Color32::from_gray(150));
    let mut scrub: Option<(String, f32)> = None;
    for (i, d) in placed.iter().enumerate() {
        let (line, text_col) = if d.editable {
            (
                Stroke::new(1.6_f32, Color32::from_rgb(0, 110, 190)),
                Color32::from_rgb(0, 80, 150),
            )
        } else {
            (
                Stroke::new(1.0_f32, Color32::from_gray(120)),
                Color32::from_gray(110),
            )
        };
        // Editable labels read their number from the LIVE display values so a scrub shows
        // immediately; non-editable labels keep their built text.
        let label_text = match (d.editable, d.param.as_ref().and_then(|p| live.get(p))) {
            (true, Some(q)) => dim_label_value(d.kind, d.param.as_deref(), q),
            _ => d.text.clone(),
        };
        let lc = fit.map(d.label);
        if d.is_note {
            // A note row: just the `name = value` text, left-anchored, no geometry.
            painter.text(
                lc,
                Align2::LEFT_CENTER,
                &label_text,
                FontId::proportional(12.0),
                text_col,
            );
        } else {
            painter.line_segment([fit.map(d.fa), fit.map(d.la)], witness);
            painter.line_segment([fit.map(d.fb), fit.map(d.lb)], witness);
            let (la, lb) = (fit.map(d.la), fit.map(d.lb));
            match d.leader {
                Some(anchor) => {
                    // Decluttered: full dimension line + a thin leader from the label's
                    // edge out to the line midpoint, keeping the moved-off value tied.
                    painter.line_segment([la, lb], line);
                    let edge_x = lc.x + (d.half_w * fit.scale) as f32 + 3.0;
                    painter
                        .line_segment([egui::pos2(edge_x, lc.y), fit.map(anchor)], leader_stroke);
                }
                None => {
                    // On-line: two segments leaving a gap for the centered label.
                    let (g1, g2) = gap_points(d.la, d.lb, d.label, d.gap_half);
                    painter.line_segment([la, fit.map(g1)], line);
                    painter.line_segment([fit.map(g2), lb], line);
                }
            }
            arrow(&painter, la, lb, 7.0, line);
            arrow(&painter, lb, la, 7.0, line);
            painter.text(
                lc,
                Align2::CENTER_CENTER,
                &label_text,
                FontId::proportional(12.0),
                text_col,
            );
        }

        // Scrub-to-edit: an interactive area over an editable label. Dragging it left/
        // right nudges the value LIVE (the caller converts px → value with the dim's
        // DragValue speed), exactly like scrubbing the side-table field or the 3D zoom.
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
                    egui::Id::new(("dim-scrub", format!("{:?}", vr.view), i)),
                    egui::Sense::drag(),
                );
                if resp.hovered() || resp.dragged() {
                    ui.ctx().set_cursor_icon(egui::CursorIcon::ResizeHorizontal);
                    painter.rect_stroke(
                        hit,
                        2.0,
                        Stroke::new(1.0_f32, Color32::from_rgb(0, 140, 220)),
                    );
                }
                if resp.dragged() {
                    let dx = resp.drag_delta().x;
                    if dx != 0.0 {
                        scrub = Some((param.clone(), dx));
                    }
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
    scrub
}
