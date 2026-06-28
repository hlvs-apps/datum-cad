//! Paint one 2D feature plan (HLR edges + driven dimensions) with egui's `Painter`.
//! Dimensions carry the source-argument name: a `Direct` dim reads `name = value`,
//! a `Derived` one is dimmed to just its value (tune the underlying args in the table).

use crate::session::ViewRender;
use datum_core::dimension::{DimKind, ProjectedDim};
use datum_core::geom::EdgeKind;
use datum_core::ir::{format_quantity, Provenance};
use egui::{Align2, Color32, FontId, Painter, Pos2, Rect, Stroke};

/// A page→screen mapping that fits a plan's mm bbox into `rect` (Y-flipped).
struct Fit {
    ox: f64,
    oy: f64,
    scale: f64,
    cx: f64,
    cy: f64,
}

impl Fit {
    fn of(rect: Rect, vr: &ViewRender) -> Self {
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
        for d in &vr.dims {
            grow(d.a2);
            grow(d.b2);
            grow(d.mid);
        }
        if lo.0 > hi.0 {
            lo = (0.0, 0.0);
            hi = (1.0, 1.0);
        }
        let w = (hi.0 - lo.0).max(1e-6);
        let h = (hi.1 - lo.1).max(1e-6);
        let margin = 0.86; // leave room for dimension labels at the edges
        let scale = ((rect.width() as f64) / w).min((rect.height() as f64) / h) * margin;
        Fit {
            ox: (lo.0 + hi.0) * 0.5,
            oy: (lo.1 + hi.1) * 0.5,
            scale,
            cx: rect.center().x as f64,
            cy: rect.center().y as f64,
        }
    }

    fn map(&self, p: (f64, f64)) -> Pos2 {
        Pos2::new(
            (self.cx + (p.0 - self.ox) * self.scale) as f32,
            // page +Y is up; screen +Y is down → flip.
            (self.cy - (p.1 - self.oy) * self.scale) as f32,
        )
    }
}

fn dim_label(d: &ProjectedDim) -> String {
    let v = format_quantity(&d.value);
    let measure = match d.kind {
        DimKind::Diameter => format!("Ø{v}"),
        DimKind::Radius => format!("R{v}"),
        DimKind::Count => format!("×{v}"),
        DimKind::Linear | DimKind::Angular => v,
    };
    match &d.provenance {
        Provenance::Direct { param } => format!("{param} = {measure}"),
        _ => measure,
    }
}

/// Paint the plan into `rect`. Returns nothing — purely visual.
pub fn paint_plan(painter: &Painter, rect: Rect, vr: &ViewRender) {
    painter.rect_filled(rect, 4.0, Color32::from_gray(250));
    let fit = Fit::of(rect, vr);

    // Edges: visible solid + dark, hidden lighter (dash approximated by a faint line).
    for s in &vr.edges {
        let (a, b) = (fit.map(s.a), fit.map(s.b));
        let stroke = match s.kind {
            EdgeKind::Visible => Stroke::new(1.4, Color32::from_gray(40)),
            EdgeKind::Hidden => Stroke::new(0.8, Color32::from_gray(170)),
        };
        painter.line_segment([a, b], stroke);
    }

    // Dimensions: a dimension line offset from the feature, witness ticks, and the
    // (argument-named) label.
    for d in &vr.dims {
        if matches!(d.kind, DimKind::Count) {
            // A count badge: just a label near the feature centroid.
            let p = fit.map(d.mid);
            painter.text(
                p,
                Align2::CENTER_CENTER,
                dim_label(d),
                FontId::proportional(11.0),
                Color32::from_rgb(120, 90, 30),
            );
            continue;
        }
        let off = {
            let n = (d.offset_dir.0 * d.offset_dir.0 + d.offset_dir.1 * d.offset_dir.1).sqrt();
            if n < 1e-9 {
                (0.0, 0.0)
            } else {
                (d.offset_dir.0 / n, d.offset_dir.1 / n)
            }
        };
        // Offset the dimension line ~14px off the measured edge (in page mm).
        let off_mm = 14.0 / fit.scale;
        let pa = (d.a2.0 + off.0 * off_mm, d.a2.1 + off.1 * off_mm);
        let pb = (d.b2.0 + off.0 * off_mm, d.b2.1 + off.1 * off_mm);
        let (sa, sb) = (fit.map(pa), fit.map(pb));
        let line = if d.editable {
            Stroke::new(1.6, Color32::from_rgb(0, 110, 190)) // Direct: tunable, highlighted
        } else {
            Stroke::new(1.0, Color32::from_gray(120)) // Derived: read-only, dimmed
        };
        // Witness lines from the feature endpoints out to the dimension line.
        let wit = Stroke::new(0.7, Color32::from_gray(150));
        painter.line_segment([fit.map(d.a2), sa], wit);
        painter.line_segment([fit.map(d.b2), sb], wit);
        painter.line_segment([sa, sb], line);

        let label_pos = (
            d.mid.0 + off.0 * off_mm * 1.7,
            d.mid.1 + off.1 * off_mm * 1.7,
        );
        let color = if d.editable {
            Color32::from_rgb(0, 90, 160)
        } else {
            Color32::from_gray(110)
        };
        painter.text(
            fit.map(label_pos),
            Align2::CENTER_CENTER,
            dim_label(d),
            FontId::proportional(if d.editable { 12.0 } else { 11.0 }),
            color,
        );
    }

    // View label (front/top/right) in the corner.
    painter.text(
        rect.left_top() + egui::vec2(6.0, 4.0),
        Align2::LEFT_TOP,
        format!("{:?}", vr.view),
        FontId::proportional(11.0),
        Color32::from_gray(150),
    );
}
