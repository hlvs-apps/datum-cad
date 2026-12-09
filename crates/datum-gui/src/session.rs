//! The render-pipeline wiring for `datum configure`: from pinned argument values to
//! everything the window draws — the 3D mesh and, per view, the projected edges plus
//! the driven (provenance-tagged) dimensions.
//!
//! This module has NO egui dependency, so it is unit-testable headlessly: it is the
//! end-to-end proof that tuning an argument yields a fresh mesh + dimensioned plans.

use datum_core::ast::Program;
use datum_core::diag::{Diagnostic, Severity};
use datum_core::dimension::{driven_dimensions, project_dims, DimKind, ProjectedDim};
use datum_core::draw::ViewDir;
use datum_core::eval::evaluate_for_configure_calibrated;
use datum_core::geom::{lower_shape_to, GeometryBackend, Segment2D, TriMesh};
use datum_core::span::Span;
use datum_core::units::Quantity;
use datum_occt::OcctBackend;
use std::collections::BTreeMap;
use std::time::Instant;

/// Whether `DATUM_GUI_TIMING` is set to a truthy value (present, non-empty, not `0`/
/// `false`). Gates the per-stage timing line in [`build_render`]; zero output otherwise.
fn timing_enabled() -> bool {
    match std::env::var("DATUM_GUI_TIMING") {
        Ok(v) => !v.is_empty() && v != "0" && v != "false",
        Err(_) => false,
    }
}

/// The three orthographic plans the configure window shows. (Iso is omitted — its
/// dimensions foreshorten and it is not a measured feature plan.)
pub const PREVIEW_VIEWS: [ViewDir; 3] = [ViewDir::Front, ViewDir::Top, ViewDir::Right];

/// One 2D feature plan: the HLR-projected outline edges plus the driven dimensions
/// for that view.
pub struct ViewRender {
    pub view: ViewDir,
    pub edges: Vec<Segment2D>,
    pub dims: Vec<ProjectedDim>,
}

/// Everything the window renders for one set of pinned argument values.
pub struct RenderData {
    pub mesh: TriMesh,
    pub views: Vec<ViewRender>,
    /// The final resolved value of EVERY parameter after progressive default
    /// evaluation (a pinned param's pinned value; a derived one its live computed
    /// value). The GUI refreshes each UNPINNED row's display from this so a derived
    /// row shows the value its formula currently yields. Key-ordered for determinism.
    pub resolved_args: BTreeMap<String, Quantity>,
}

/// Declutter a view's dimensions down to the readable set: only `Direct` (tunable,
/// argument-named) dimensions, deduped by argument name, keeping the longest projected
/// segment per name. The construction tree emits a dimension for every internal
/// feature (every drill, cut tool, slot) — dozens, all overlapping — but only the
/// argument-named ones are meaningful to tune, and an argument reused across N features
/// (e.g. `screw_d` on eight holes) should label ONE clean dimension, not eight.
pub fn clean_dims(dims: &[ProjectedDim]) -> Vec<ProjectedDim> {
    use datum_core::ir::Provenance;
    use std::collections::BTreeMap;

    let seg_len = |d: &ProjectedDim| {
        let dx = d.b2.0 - d.a2.0;
        let dy = d.b2.1 - d.a2.1;
        (dx * dx + dy * dy).sqrt()
    };
    // Fully-deterministic preference so an argument reused across features (all ties)
    // resolves to ONE fixed dimension: prefer the LONGEST projected segment, then the
    // SMALLEST quantized anchor `(a2, b2)`, then the `DimKind`.
    let prefers = |d: &ProjectedDim, e: &ProjectedDim| -> bool {
        let (ld, le) = (q(seg_len(d)), q(seg_len(e)));
        if ld != le {
            return ld > le;
        }
        let ad = [q(d.a2.0), q(d.a2.1), q(d.b2.0), q(d.b2.1)];
        let ae = [q(e.a2.0), q(e.a2.1), q(e.b2.0), q(e.b2.1)];
        if ad != ae {
            return ad < ae;
        }
        kind_ord(d.kind) < kind_ord(e.kind)
    };
    let mut best: BTreeMap<String, ProjectedDim> = BTreeMap::new();
    for d in dims {
        if let Provenance::Direct { param } = &d.provenance {
            let replace = match best.get(param) {
                None => true,
                Some(existing) => prefers(d, existing),
            };
            if replace {
                best.insert(param.clone(), d.clone());
            }
        }
    }
    best.into_values().collect()
}

/// Quantize a page-mm coordinate into a stable integer key (1e-4 quantum) so float
/// comparisons in the deterministic sorts/tie-breaks never depend on rounding noise.
fn q(v: f64) -> i64 {
    (v * 1.0e4).round() as i64
}

/// A total order on `DimKind` for the deterministic tie-breaks (the enum is not `Ord`).
fn kind_ord(k: DimKind) -> u8 {
    match k {
        DimKind::Linear => 0,
        DimKind::Diameter => 1,
        DimKind::Radius => 2,
        DimKind::Angular => 3,
        DimKind::Count => 4,
    }
}

/// A dimension placed for drawing: the feature endpoints (witness origins), the
/// offset dimension-line endpoints, and the label, all in page mm. Both renderers
/// (live egui + headless raster) consume this identically.
///
/// A crowded view's vertical-dimension labels are DECLUTTERED off their lines into a
/// tidy column and connected back by a [leader](Self::leader); an uncrowded label
/// sits ON its line (a two-segment [gap](Self::gap_half), no leader). Either way no
/// two label boxes overlap — the guaranteed-readable layout.
#[derive(Clone, Debug, PartialEq)]
pub struct PlacedDim {
    pub fa: (f64, f64),
    pub fb: (f64, f64),
    pub la: (f64, f64),
    pub lb: (f64, f64),
    /// The label center. For an on-line dim it sits ON the segment `la→lb`; for a
    /// decluttered dim it is the column slot (with a [leader](Self::leader) back to the
    /// line); for a note row it is the row anchor.
    pub label: (f64, f64),
    /// Half the text gap reserved IN the dimension line, in page mm ALONG the line
    /// direction (text width for a horizontal line, height for a vertical one). The
    /// renderers draw `la → label − dir·gap_half` and `label + dir·gap_half → lb`,
    /// leaving the middle clear for the text. `0` ⇒ draw the line whole (a decluttered
    /// label carried off to a leader, or a line too short to host the gap).
    pub gap_half: f64,
    /// Half the label text box in page mm — for the click hit-target and layout tests.
    pub half_w: f64,
    pub half_h: f64,
    pub text: String,
    pub editable: bool,
    /// A degenerate (zero-length) dimension shown as a plain note row below the view:
    /// no witness lines / dimension line / arrows, just the `name = value` text.
    pub is_note: bool,
    /// The tunable argument this dimension drives (for scrub-to-edit on the plan).
    pub param: Option<String>,
    /// When the label was decluttered off its line, the anchor point ON the dimension
    /// line (its midpoint) to draw a thin leader line to; `None` ⇒ the label sits on
    /// its line (or is a note) and no leader is drawn.
    pub leader: Option<(f64, f64)>,
    /// What the dimension measures — so a renderer can reformat the label from a LIVE
    /// value (`D…`/`R…`/`name=…`) while it is being scrubbed, before the rebuild lands.
    pub kind: DimKind,
}

/// A page→viewport fit shared by [`placed_dims`] (for its scale-aware ladder step) and
/// both renderers, so the live view and a `--render` PNG map page mm to pixels
/// identically. Pure numbers (no egui type) — this module stays headlessly testable.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Fit {
    pub ox: f64,
    pub oy: f64,
    pub scale: f64,
    pub cx: f64,
    pub cy: f64,
}

/// Fit the page-space bbox `[lo, hi]` into a `viewport` of `(w_px, h_px)`, reserving a
/// label-text margin (the pad `0.16` / `0.4` and margin `0.92` both renderers used
/// inline). `cx`/`cy` are the viewport CENTER in LOCAL pixels — a renderer drawing into
/// a sub-rectangle adds its own origin.
pub fn fit_page(lo: (f64, f64), hi: (f64, f64), viewport: (f64, f64)) -> Fit {
    let pad = (hi.0 - lo.0).max(hi.1 - lo.1) * 0.16;
    let lo = (lo.0 - pad, lo.1 - pad * 0.4);
    let hi = (hi.0, hi.1 + pad * 0.4);
    let span_w = (hi.0 - lo.0).max(1e-6);
    let span_h = (hi.1 - lo.1).max(1e-6);
    let scale = ((viewport.0 / span_w).min(viewport.1 / span_h)) * 0.92;
    Fit {
        ox: (lo.0 + hi.0) * 0.5,
        oy: (lo.1 + hi.1) * 0.5,
        scale,
        cx: viewport.0 * 0.5,
        cy: viewport.1 * 0.5,
    }
}

/// The minimum on-screen gap (pixels) between adjacent ladder lines: `page_step ·
/// fit_scale ≥ MIN_STEP_PX`, so labels and lines do not crowd as levels are added.
const MIN_STEP_PX: f64 = 22.0;

/// Conservative label glyph metrics in PIXELS covering BOTH renderers: the raster 5×7
/// font at scale 2 is `(5+1)·2 = 12` px wide and `7·2 = 14` px tall per line; the egui
/// 12 pt proportional font is narrower, so these over-reserve for it (safe).
const LABEL_CW_PX: f64 = 12.0;
const LABEL_CH_PX: f64 = 14.0;

/// The pixel clearance between a decluttered vertical-label column and the outermost
/// vertical ladder line — the gap the leader lines cross.
const LEADER_GAP_PX: f64 = 12.0;

/// The fraction of the viewport the PART outline fills (in its tighter dimension) once
/// [`fit_plan`] switches to the floor regime — the size the part is pinned to on a narrow
/// panel, where the decluttered vertical labels (a FIXED-pixel-width left column) would
/// otherwise collapse it to a few pixels. Derived from the part edges alone (scale
/// INDEPENDENT), which pins the scale and keeps the [`layout`] fixed point stable (a
/// core-derived floor spirals).
const FLOOR_PART_FRAC: f64 = 0.45;

/// While the plain full fit (all labels shown) keeps the part filling at least this
/// fraction, [`fit_plan`] stays in the full-fit regime — so every label is fully drawn and
/// the plan is byte-identical to before. Only once the part would drop BELOW this do we
/// floor it (to [`FLOOR_PART_FRAC`]) and let the far-left labels clip.
///
/// Kept below the ~0.42 the hinge's thinnest views already reach at `--render` width, so
/// those `--render` plans keep their full, tidy leader columns; a ~305 px live panel (part
/// ~0.23 under the full fit) drops well below it and floors instead.
const FULL_FIT_KEEP_FRAC: f64 = 0.40;

/// The human-readable label for a dimension (`name=value` for a tunable arg).
pub fn dim_label(d: &ProjectedDim) -> String {
    let param = match &d.provenance {
        datum_core::ir::Provenance::Direct { param } => Some(param.as_str()),
        _ => None,
    };
    dim_label_value(d.kind, param, &d.value)
}

/// Format a dimension label from a `kind` + optional driving `param` + a `value`
/// Quantity — the single source of truth for `D…`/`R…`/`x…`/`name=…` formatting, so a
/// LIVE (mid-scrub) label reads identically to the built one. See [`dim_label`].
pub fn dim_label_value(kind: DimKind, param: Option<&str>, value: &Quantity) -> String {
    use datum_core::ir::format_quantity;
    let v = format_quantity(value);
    let m = match kind {
        DimKind::Diameter => format!("D{v}"),
        DimKind::Radius => format!("R{v}"),
        DimKind::Count => format!("x{v}"),
        DimKind::Linear | DimKind::Angular => v,
    };
    match param {
        Some(p) => format!("{p}={m}"),
        None => m,
    }
}

/// Lay out a view's decluttered dimensions so NO two labels overlap and each label is
/// unambiguously connected to what it measures. Horizontal dimensions stack BELOW the
/// part (labels ON their lines — distinct ladder levels are already a clear step apart);
/// vertical dimensions stack to the LEFT, but their (wide, horizontal) labels are
/// DECLUTTERED into a tidy column clear of the ladder, ordered spatially by line height
/// and set at a fixed non-colliding pitch, each tied back to its line's midpoint by a
/// thin leader. Degenerate (zero-length) dims become plain note rows below the view.
///
/// `viewport = (w_px, h_px)` is the pixel size the caller will map into. The step and
/// fit scale are solved together (a bounded fixed point) so the ladder meets
/// [`MIN_STEP_PX`] AND the full label boxes fit at the SAME scale both renderers
/// recompute via [`plan_bbox`] — page-mm disjointness then holds in pixels (a uniform
/// map preserves it). Coordinates are page mm; the renderer maps them via [`fit_page`].
pub fn placed_dims(vr: &ViewRender, viewport: (f64, f64)) -> Vec<PlacedDim> {
    layout(vr, viewport)
        .map(|(_, _, placed)| placed)
        .unwrap_or_default()
}

/// The solved ladder `step` + fit `scale` + placed dimensions for `vr`, or `None` when
/// the view has no decluttered dimensions. The step/scale fixed point folds in the
/// decluttered label boxes so the on-screen result is collision-free at the scale the
/// renderers reproduce; [`placed_dims`] and [`ladder_metrics`] both read it.
fn layout(vr: &ViewRender, viewport: (f64, f64)) -> Option<(f64, f64, Vec<PlacedDim>)> {
    let cleaned = clean_dims(&vr.dims);
    if cleaned.is_empty() {
        return None;
    }

    // Part bounding box in page mm (outline edges + dimension endpoints).
    let (lo, hi) = part_bbox(vr, &cleaned);

    // Partition: note rows (degenerate) + horizontal / vertical ladders.
    let notes: Vec<&ProjectedDim> = cleaned.iter().filter(|d| is_note(d)).collect();
    let mut horiz: Vec<&ProjectedDim> = cleaned.iter().filter(|d| is_horizontal(d)).collect();
    let mut vert: Vec<&ProjectedDim> = cleaned.iter().filter(|d| is_vertical(d)).collect();

    // Spatial nesting: shortest span innermost (smallest offset). Deterministic.
    sort_ladder(&mut horiz, true);
    sort_ladder(&mut vert, false);
    let (n_h, n_v, n_notes) = (horiz.len(), vert.len(), notes.len());

    // Fixed point: place the labels at the current scale, refit over the FULL result
    // (the leader column can push the bbox out past the ladder), and repeat until the
    // scale settles. Growing the bbox only shrinks the scale, so this contracts; the
    // cap keeps it total. `step` is regrown to hold MIN_STEP_PX at the settled scale.
    let mut step = solve_step(lo, hi, n_h, n_v, n_notes, viewport);
    let (elo, ehi) = extend_bbox(lo, hi, n_h, n_v, n_notes, step);
    let mut scale = fit_page(elo, ehi, viewport).scale.max(1e-9);
    let mut placed = Vec::new();
    for _ in 0..96 {
        // Keep adjacent ladder LINES at least MIN_STEP_PX apart at the current scale.
        let mut guard = 0;
        while step * scale < MIN_STEP_PX && guard < 64 {
            step *= 1.15;
            guard += 1;
        }
        placed = place_all(&horiz, &vert, &notes, lo, step, 1.0 / scale);
        let ns = fit_plan(&vr.edges, &placed, viewport).scale.max(1e-9);
        if (ns - scale).abs() <= scale * 1.0e-3 {
            break;
        }
        scale = ns;
    }
    Some((step, scale, placed))
}

/// Place every dimension in page mm at ladder `step` and `page_per_px` (= 1/scale):
/// horizontal labels ON their lines, vertical labels decluttered into a left column
/// with leaders, notes stacked below. The result's label boxes are pairwise disjoint.
fn place_all(
    horiz: &[&ProjectedDim],
    vert: &[&ProjectedDim],
    notes: &[&ProjectedDim],
    lo: (f64, f64),
    step: f64,
    page_per_px: f64,
) -> Vec<PlacedDim> {
    let n_h = horiz.len();
    let n_v = vert.len();
    let mut out = Vec::with_capacity(n_h + n_v + notes.len());

    // Horizontal ladder BELOW the part (page +Y is up ⇒ smaller Y is lower). Each dim
    // owns a distinct level a full `step` apart, so labels centered ON the lines never
    // collide (step · scale ≥ MIN_STEP_PX > a label's height).
    for (level, d) in horiz.iter().enumerate() {
        let y = lo.1 - (level as f64 + 1.0) * step;
        out.push(place_on_line(d, (d.a2.0, y), (d.b2.0, y), page_per_px));
    }

    // Vertical ladder to the LEFT: draw the witness/dimension lines nested by span, but
    // carry the wide horizontal labels off into a column clear of the outermost line.
    if n_v > 0 {
        // Column geometry: widest label sets the clearance; all labels share `col_x`.
        let mut max_half_w = 0.0f64;
        for d in vert.iter() {
            let (hw, _) = label_half_extents(&dim_label(d), page_per_px);
            max_half_w = max_half_w.max(hw);
        }
        let lead_gap = LEADER_GAP_PX * page_per_px;
        let col_x = lo.0 - (n_v as f64) * step - lead_gap - max_half_w;

        // Each vertical dim's ladder line (nested by span) + its leader anchor (the
        // line midpoint). `target` is where the label WANTS to sit (level with the line).
        struct Vline {
            la: (f64, f64),
            lb: (f64, f64),
            anchor: (f64, f64),
            target: f64,
        }
        let mut lines: Vec<Vline> = Vec::with_capacity(n_v);
        for (level, d) in vert.iter().enumerate() {
            let x = lo.0 - (level as f64 + 1.0) * step;
            let mid_y = (d.a2.1 + d.b2.1) * 0.5;
            lines.push(Vline {
                la: (x, d.a2.1),
                lb: (x, d.b2.1),
                anchor: (x, mid_y),
                target: mid_y,
            });
        }

        // Spread the labels down a column at a fixed pitch, ordered TOP→BOTTOM by their
        // target height (deterministic tie-break) so a crowded cluster fans out cleanly.
        let pitch = LABEL_CH_PX * 1.6 * page_per_px;
        let mut order: Vec<usize> = (0..n_v).collect();
        order.sort_by(|&i, &j| {
            q(lines[j].target)
                .cmp(&q(lines[i].target))
                .then_with(|| q(lines[i].anchor.0).cmp(&q(lines[j].anchor.0)))
                .then_with(|| dim_label(vert[i]).cmp(&dim_label(vert[j])))
        });
        let mut col_y = vec![0.0f64; n_v];
        let mut cursor = f64::INFINITY;
        for &i in &order {
            let y = lines[i].target.min(cursor - pitch);
            col_y[i] = y;
            cursor = y;
        }

        for (i, d) in vert.iter().enumerate() {
            let text = dim_label(d);
            let (half_w, half_h) = label_half_extents(&text, page_per_px);
            out.push(PlacedDim {
                fa: d.a2,
                fb: d.b2,
                la: lines[i].la,
                lb: lines[i].lb,
                label: (col_x, col_y[i]),
                gap_half: 0.0,
                half_w,
                half_h,
                text,
                editable: d.editable,
                is_note: false,
                param: param_of(d),
                leader: Some(lines[i].anchor),
                kind: d.kind,
            });
        }
    }

    // Note rows: plain `name = value` text stacked below the horizontal ladder.
    for (i, d) in notes.iter().enumerate() {
        let y = lo.1 - (n_h as f64 + i as f64 + 1.0) * step;
        let anchor = (lo.0, y);
        let text = dim_label(d);
        let (half_w, half_h) = label_half_extents(&text, page_per_px);
        out.push(PlacedDim {
            fa: anchor,
            fb: anchor,
            la: anchor,
            lb: anchor,
            label: anchor,
            gap_half: 0.0,
            half_w,
            half_h,
            text,
            editable: d.editable,
            is_note: true,
            param: param_of(d),
            leader: None,
            kind: d.kind,
        });
    }
    out
}

/// Place one horizontal dimension's label ON its line `la→lb`, centered, with the
/// text-gap reserved in the line. Distinct ladder levels are a full `step` apart, so
/// on-line horizontal labels never collide.
fn place_on_line(d: &ProjectedDim, la: (f64, f64), lb: (f64, f64), page_per_px: f64) -> PlacedDim {
    let text = dim_label(d);
    let (half_w, half_h) = label_half_extents(&text, page_per_px);
    let dv = (lb.0 - la.0, lb.1 - la.1);
    let len = (dv.0 * dv.0 + dv.1 * dv.1).sqrt().max(1e-9);
    let dir = (dv.0 / len, dv.1 / len);
    // Gap reserved in the line, along the line direction (width for a horizontal line).
    let want_gap = dir.0.abs() * half_w + dir.1.abs() * half_h;
    let gap_half = if len > 2.0 * want_gap { want_gap } else { 0.0 };
    let label = (la.0 + dir.0 * len * 0.5, la.1 + dir.1 * len * 0.5);
    PlacedDim {
        fa: d.a2,
        fb: d.b2,
        la,
        lb,
        label,
        gap_half,
        half_w,
        half_h,
        text,
        editable: d.editable,
        is_note: false,
        param: param_of(d),
        leader: None,
        kind: d.kind,
    }
}

/// The page-mm bbox both renderers fit a plan into (in the full-fit regime): the outline
/// edges, every witness/dimension-line endpoint, and every full label BOX (center ± half
/// extents, so a decluttered leader column is never clipped). The SAME computation `layout`
/// iterates against — so the live view and a `--render` PNG map page mm to pixels
/// identically. See [`frame_bbox`] for the narrow-panel (floor-regime) bbox.
pub fn plan_bbox(edges: &[Segment2D], placed: &[PlacedDim]) -> ((f64, f64), (f64, f64)) {
    let (mut lo, mut hi) = ((f64::MAX, f64::MAX), (f64::MIN, f64::MIN));
    let mut grow = |p: (f64, f64)| {
        lo.0 = lo.0.min(p.0);
        lo.1 = lo.1.min(p.1);
        hi.0 = hi.0.max(p.0);
        hi.1 = hi.1.max(p.1);
    };
    for s in edges {
        grow(s.a);
        grow(s.b);
    }
    for d in placed {
        grow(d.fa);
        grow(d.fb);
        grow(d.la);
        grow(d.lb);
        grow((d.label.0 - d.half_w, d.label.1 - d.half_h));
        grow((d.label.0 + d.half_w, d.label.1 + d.half_h));
    }
    if lo.0 > hi.0 {
        lo = (0.0, 0.0);
        hi = (1.0, 1.0);
    }
    (lo, hi)
}

/// The page-mm bbox of the plan's LINES — the part edges plus every witness / ladder /
/// dimension-line endpoint — but NONE of the label text boxes. This is the geometry that
/// must stay on-screen; in the floor regime [`fit_plan`] fits and centers on it so a wide
/// label (the far-left column, or an over-wide on-line label) clips at the margin instead
/// of shrinking the part.
fn frame_bbox(edges: &[Segment2D], placed: &[PlacedDim]) -> ((f64, f64), (f64, f64)) {
    let (mut lo, mut hi) = ((f64::MAX, f64::MAX), (f64::MIN, f64::MIN));
    let mut grow = |p: (f64, f64)| {
        lo.0 = lo.0.min(p.0);
        lo.1 = lo.1.min(p.1);
        hi.0 = hi.0.max(p.0);
        hi.1 = hi.1.max(p.1);
    };
    for s in edges {
        grow(s.a);
        grow(s.b);
    }
    for d in placed {
        grow(d.fa);
        grow(d.fb);
        grow(d.la);
        grow(d.lb);
    }
    if lo.0 > hi.0 {
        lo = (0.0, 0.0);
        hi = (1.0, 1.0);
    }
    (lo, hi)
}

/// The page-mm bbox of just the PART outline edges (the geometry that must stay
/// prominent), with a unit fallback for an edgeless view.
fn edges_bbox(edges: &[Segment2D]) -> ((f64, f64), (f64, f64)) {
    let (mut lo, mut hi) = ((f64::MAX, f64::MAX), (f64::MIN, f64::MIN));
    for s in edges {
        for p in [s.a, s.b] {
            lo.0 = lo.0.min(p.0);
            lo.1 = lo.1.min(p.1);
            hi.0 = hi.0.max(p.0);
            hi.1 = hi.1.max(p.1);
        }
    }
    if lo.0 > hi.0 {
        lo = (0.0, 0.0);
        hi = (1.0, 1.0);
    }
    (lo, hi)
}

/// Fit a plan into `viewport`, keeping the PART prominent. The single fit both renderers
/// and [`layout`]'s fixed point use, so the live view, a `--render` PNG, and the solved
/// scale agree pixel-for-pixel.
///
/// Normally this fits the FULL bbox (part outline plus every label box, incl. the
/// decluttered left column) exactly as before — on a wide panel there is room and nothing
/// clips. But that column is a FIXED-pixel-width band, so on a narrow panel fitting the
/// full bbox shrinks the part to nothing. So once the full fit would drop the part below
/// [`FULL_FIT_KEEP_FRAC`] of the viewport, we switch to the floor regime: pin the part to
/// [`FLOOR_PART_FRAC`] and fit/centre on the [`frame_bbox`] (part outline plus the
/// dimension/witness/ladder lines, no label text), so the geometry stays fully visible
/// while the far-left column and any over-wide labels extend into / clip at the margin.
///
/// The floor is derived from the part edges alone (scale-independent), which pins the
/// scale so the [`layout`] fixed point stays stable; the large seed scale disambiguates
/// the regime (full-fit on a wide panel, floor on a narrow one).
pub fn fit_plan(edges: &[Segment2D], placed: &[PlacedDim], viewport: (f64, f64)) -> Fit {
    let (flo, fhi) = plan_bbox(edges, placed);
    let fit_full = fit_page(flo, fhi, viewport);
    let (elo, ehi) = edges_bbox(edges);
    let pw = ehi.0 - elo.0;
    let ph = ehi.1 - elo.1;
    if edges.is_empty() || pw <= 1e-6 || ph <= 1e-6 {
        return fit_full; // no part outline to floor against
    }
    // The scale that fills the part to a given fraction of the viewport (tighter axis).
    let part_fit = (viewport.0 / pw).min(viewport.1 / ph);
    if fit_full.scale >= FULL_FIT_KEEP_FRAC * part_fit {
        return fit_full; // full labels still leave the part prominent — unchanged behavior
    }
    let floor = FLOOR_PART_FRAC * part_fit;
    // Floor regime: keep the part prominent. Fit and center on the FRAME (part + all
    // dimension/witness/ladder LINES, no label text) so the drawing's geometry stays fully
    // visible while wide labels (the far-left column, over-wide on-line labels) clip at the
    // margin. Cap the scale so the frame itself fits; otherwise take the part floor.
    let (glo, ghi) = frame_bbox(edges, placed);
    let scale = fit_page(glo, ghi, viewport).scale.min(floor).max(1e-9);
    Fit {
        ox: (glo.0 + ghi.0) * 0.5,
        oy: (glo.1 + ghi.1) * 0.5,
        scale,
        cx: viewport.0 * 0.5,
        cy: viewport.1 * 0.5,
    }
}

/// The two inner endpoints of the text gap in a dimension line, in page mm: the line
/// direction `la→lb` scaled by `gap_half` on each side of `label`. Both renderers draw
/// `la → g1` and `g2 → lb`, leaving the middle clear for the centered text. A zero
/// `gap_half` collapses the gap (the label sits over an unbroken line).
pub fn gap_points(
    la: (f64, f64),
    lb: (f64, f64),
    label: (f64, f64),
    gap_half: f64,
) -> ((f64, f64), (f64, f64)) {
    let dv = (lb.0 - la.0, lb.1 - la.1);
    let len = (dv.0 * dv.0 + dv.1 * dv.1).sqrt();
    if len <= 1e-9 || gap_half <= 0.0 {
        return (label, label);
    }
    let dir = (dv.0 / len, dv.1 / len);
    (
        (label.0 - dir.0 * gap_half, label.1 - dir.1 * gap_half),
        (label.0 + dir.0 * gap_half, label.1 + dir.1 * gap_half),
    )
}

/// Half the label text box in page mm (char-count width × [`LABEL_CW_PX`], one line of
/// [`LABEL_CH_PX`]), converted from pixels via `page_per_px`.
fn label_half_extents(text: &str, page_per_px: f64) -> (f64, f64) {
    let n = text.chars().count() as f64;
    (
        0.5 * n * LABEL_CW_PX * page_per_px,
        0.5 * LABEL_CH_PX * page_per_px,
    )
}

/// The tunable argument a dimension drives, if any (for click-to-edit).
fn param_of(d: &ProjectedDim) -> Option<String> {
    match &d.provenance {
        datum_core::ir::Provenance::Direct { param } => Some(param.clone()),
        _ => None,
    }
}

/// Sort a ladder's dims by projected span ASCENDING (shortest innermost), tie-broken
/// deterministically by quantized anchor then label — so the ladder order (hence each
/// dim's offset level) is fully reproducible.
fn sort_ladder(dims: &mut [&ProjectedDim], horizontal: bool) {
    let span = |d: &ProjectedDim| {
        if horizontal {
            (d.b2.0 - d.a2.0).abs()
        } else {
            (d.b2.1 - d.a2.1).abs()
        }
    };
    dims.sort_by(|a, b| {
        q(span(a))
            .cmp(&q(span(b)))
            .then_with(|| q(a.a2.0).cmp(&q(b.a2.0)))
            .then_with(|| q(a.a2.1).cmp(&q(b.a2.1)))
            .then_with(|| q(a.b2.0).cmp(&q(b.b2.0)))
            .then_with(|| q(a.b2.1).cmp(&q(b.b2.1)))
            .then_with(|| dim_label(a).cmp(&dim_label(b)))
    });
}

/// The page-space bbox extended by the ladder reservations at ladder step `step`: the
/// left ladder pushes `lo.0` out by `n_v·step`, the bottom ladder + note rows push
/// `lo.1` down by `(n_h + n_notes)·step`. This is EXACTLY the extent the placed
/// `la`/`lb`/note anchors reach, so a renderer recomputing its bbox from the placed
/// dims lands on the identical fit (pixel-consistent).
fn extend_bbox(
    lo: (f64, f64),
    hi: (f64, f64),
    n_h: usize,
    n_v: usize,
    n_notes: usize,
    step: f64,
) -> ((f64, f64), (f64, f64)) {
    let below = (n_h + n_notes) as f64 * step;
    let left = n_v as f64 * step;
    ((lo.0 - left, lo.1 - below), hi)
}

/// Solve the ladder step (page mm) so the on-screen spacing `step · fit_scale` meets
/// [`MIN_STEP_PX`]. The fit scale SHRINKS as the ladder extends the bbox, so a single
/// corrective pass undershoots; grow the step geometrically to a fixed point. Bounded
/// (a hard iteration cap) and deterministic — the same input always yields the same
/// step, so `placed_dims` and the renderers agree.
fn solve_step(
    lo: (f64, f64),
    hi: (f64, f64),
    n_h: usize,
    n_v: usize,
    n_notes: usize,
    viewport: (f64, f64),
) -> f64 {
    let part_span = (hi.0 - lo.0).max(hi.1 - lo.1).max(1.0);
    let mut step = (part_span * 0.06).max(1e-6);
    for _ in 0..64 {
        let (elo, ehi) = extend_bbox(lo, hi, n_h, n_v, n_notes, step);
        let scale = fit_page(elo, ehi, viewport).scale;
        if step * scale >= MIN_STEP_PX {
            break;
        }
        step *= 1.15;
    }
    step
}

/// The projected span length (page mm) of a dimension.
fn span_len(d: &ProjectedDim) -> f64 {
    let dx = d.b2.0 - d.a2.0;
    let dy = d.b2.1 - d.a2.1;
    (dx * dx + dy * dy).sqrt()
}

/// A degenerate (zero-length) dimension — a pure label (e.g. a pattern `Count`).
fn is_note(d: &ProjectedDim) -> bool {
    span_len(d) < 1e-9
}

/// A dimension that reads horizontally (stacks in the BELOW ladder).
fn is_horizontal(d: &ProjectedDim) -> bool {
    !is_note(d) && (d.b2.0 - d.a2.0).abs() >= (d.b2.1 - d.a2.1).abs()
}

/// A dimension that reads vertically (stacks in the LEFT ladder).
fn is_vertical(d: &ProjectedDim) -> bool {
    !is_note(d) && (d.b2.0 - d.a2.0).abs() < (d.b2.1 - d.a2.1).abs()
}

/// The part bounding box in page mm: outline edges plus every (decluttered) dimension
/// endpoint, with a unit fallback for an empty view.
fn part_bbox(vr: &ViewRender, cleaned: &[ProjectedDim]) -> ((f64, f64), (f64, f64)) {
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
    for d in cleaned {
        grow(d.a2);
        grow(d.b2);
    }
    if lo.0 > hi.0 {
        lo = (0.0, 0.0);
        hi = (1.0, 1.0);
    }
    (lo, hi)
}

/// The solved ladder step (page mm) and resulting fit scale for `vr` at `viewport`, or
/// `None` when the view has no decluttered dimensions. Exposed so callers (and the
/// layout tests) can assert the on-screen ladder spacing `step · scale ≥ MIN_STEP_PX`.
pub fn ladder_metrics(vr: &ViewRender, viewport: (f64, f64)) -> Option<(f64, f64)> {
    layout(vr, viewport).map(|(step, scale, _)| (step, scale))
}

/// Evaluate `fn_name` with `pinned` (its printed threads built with `calibration`,
/// LANGUAGE.md §11.4), lower the deliverable, and produce the 3D mesh plus each view's
/// (edges + driven dimensions). On a compile error, an absent deliverable, or an OCCT
/// failure, returns the diagnostics for the UI to show.
pub fn build_render(
    program: &Program,
    fn_name: &str,
    pinned: &BTreeMap<String, Quantity>,
    deflection: f64,
    calibration: &datum_core::calibration::Calibration,
) -> Result<RenderData, Vec<Diagnostic>> {
    let timing = timing_enabled();
    let t_start = Instant::now();

    let t_eval0 = Instant::now();
    let ev = evaluate_for_configure_calibrated(program, fn_name, pinned, calibration);
    let d_eval = t_eval0.elapsed();
    if ev.diagnostics.iter().any(|d| d.severity == Severity::Error) {
        return Err(ev.diagnostics);
    }
    let root = ev.root.ok_or_else(|| {
        vec![Diagnostic::error(
            "configure: the function produced no deliverable solid",
            Span::new(0, 0),
        )]
    })?;
    let design = ev.design;
    // The final resolved value of every parameter — threaded out so the GUI can
    // refresh each unpinned (derived) row to its live computed value.
    let resolved_args = ev.resolved_args;

    // Enforce the part's `require(...)` constraints (the evaluator records whether each
    // holds, but the configure path skips the check phase). An out-of-range value would
    // otherwise lower to broken geometry — reject it cleanly so the UI keeps the last
    // good view and shows why, instead of "bugging around".
    let failed: Vec<Diagnostic> = design
        .requirements
        .iter()
        .filter(|r| !r.holds)
        .map(|r| {
            Diagnostic::error(
                format!("requirement does not hold: {}", r.description),
                r.span,
            )
        })
        .collect();
    if !failed.is_empty() {
        return Err(failed);
    }

    let mut backend = OcctBackend::new();
    let t_lower0 = Instant::now();
    let (handle, _placements) = lower_shape_to(&design, &mut backend, root)?;
    let d_lower = t_lower0.elapsed();

    let t_tri0 = Instant::now();
    let mesh = backend
        .triangulate(handle, deflection)
        .map_err(|e| vec![e.into_diagnostic(Span::new(0, 0))])?;
    let d_tri = t_tri0.elapsed();

    let dims = driven_dimensions(&design, root);
    let mut views = Vec::with_capacity(PREVIEW_VIEWS.len());
    let t_hlr0 = Instant::now();
    for &view in &PREVIEW_VIEWS {
        let (dx, dy, dz) = view.dir();
        let (ux, uy, uz) = view.up();
        let edges = backend
            .project_hlr(handle, dx, dy, dz, ux, uy, uz)
            .map_err(|e| vec![e.into_diagnostic(Span::new(0, 0))])?;
        views.push(ViewRender {
            view,
            edges,
            dims: project_dims(&dims, view),
        });
    }
    let d_hlr = t_hlr0.elapsed();

    if timing {
        // One greppable line: edit→3D is eval+lower+triangulate; hlr is the 3× HLR loop.
        eprintln!(
            "DATUM_GUI_TIMING eval={d_eval:.3?} lower={d_lower:.3?} \
             triangulate={d_tri:.3?} hlr={d_hlr:.3?} total={:.3?}",
            t_start.elapsed()
        );
    }

    Ok(RenderData {
        mesh,
        views,
        resolved_args,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use datum_core::configure::discover_args;
    use datum_core::dimension::{DimKind, ProjectedDim};
    use datum_core::draw::ViewDir;
    use datum_core::geom::{EdgeKind, Segment2D};
    use datum_core::ir::Provenance;
    use datum_core::parser::parse_source;
    use datum_core::units::Quantity;

    /// Construct a synthetic `ProjectedDim` for `param` spanning `a2→b2` (OCCT-free).
    fn pd(param: &str, a2: (f64, f64), b2: (f64, f64)) -> ProjectedDim {
        let len = ((b2.0 - a2.0).powi(2) + (b2.1 - a2.1).powi(2)).sqrt();
        ProjectedDim {
            view: ViewDir::Top,
            a2,
            b2,
            mid: ((a2.0 + b2.0) / 2.0, (a2.1 + b2.1) / 2.0),
            offset_dir: (0.0, 1.0),
            value: Quantity::mm(len),
            kind: DimKind::Linear,
            provenance: Provenance::Direct {
                param: param.into(),
            },
            editable: true,
        }
    }

    /// A synthetic view with the given dims and a rectangular outline enclosing them.
    fn view_with(dims: Vec<ProjectedDim>) -> ViewRender {
        let (mut lo, mut hi) = ((f64::MAX, f64::MAX), (f64::MIN, f64::MIN));
        for d in &dims {
            for p in [d.a2, d.b2] {
                lo.0 = lo.0.min(p.0);
                lo.1 = lo.1.min(p.1);
                hi.0 = hi.0.max(p.0);
                hi.1 = hi.1.max(p.1);
            }
        }
        let seg = |a, b| Segment2D {
            a,
            b,
            kind: EdgeKind::Visible,
        };
        let edges = vec![
            seg((lo.0, lo.1), (hi.0, lo.1)),
            seg((hi.0, lo.1), (hi.0, hi.1)),
            seg((hi.0, hi.1), (lo.0, hi.1)),
            seg((lo.0, hi.1), (lo.0, lo.1)),
        ];
        ViewRender {
            view: ViewDir::Top,
            edges,
            dims,
        }
    }

    /// The real hinge's rendered views (needs OCCT — datum-gui's default backend).
    fn hinge_views() -> Vec<ViewRender> {
        let path = format!(
            "{}/../../examples/cabinet_hinge_mount.datum",
            env!("CARGO_MANIFEST_DIR")
        );
        let src = std::fs::read_to_string(path).expect("read hinge");
        let parsed = parse_source(&src);
        let model =
            discover_args(&parsed.program, "cabinet_hinge_mount").expect("hinge is configurable");
        let mut pinned = BTreeMap::new();
        for row in &model.rows {
            if let Some(d) = row.default {
                pinned.insert(row.name.clone(), d);
            }
        }
        build_render(&parsed.program, "cabinet_hinge_mount", &pinned, 0.5, &None)
            .expect("hinge renders")
            .views
    }

    fn find_param<'a>(placed: &'a [PlacedDim], param: &str) -> &'a PlacedDim {
        placed
            .iter()
            .find(|p| p.param.as_deref() == Some(param))
            .unwrap_or_else(|| panic!("no placed dim for param {param}"))
    }

    /// Two label boxes (center ± half-extents) are disjoint iff they separate on an axis.
    fn rects_disjoint(a: &PlacedDim, b: &PlacedDim) -> bool {
        (a.label.0 - b.label.0).abs() > a.half_w + b.half_w
            || (a.label.1 - b.label.1).abs() > a.half_h + b.half_h
    }

    /// A point lies on the segment `la→lb` (within it) — a label/leader is "attached".
    fn point_on_line(p: (f64, f64), la: (f64, f64), lb: (f64, f64)) -> bool {
        let ab = (lb.0 - la.0, lb.1 - la.1);
        let len = (ab.0 * ab.0 + ab.1 * ab.1).sqrt();
        if len < 1e-9 {
            return true;
        }
        let dir = (ab.0 / len, ab.1 / len);
        let ap = (p.0 - la.0, p.1 - la.1);
        let t = ap.0 * dir.0 + ap.1 * dir.1;
        let proj = (la.0 + dir.0 * t, la.1 + dir.1 * t);
        let off = ((p.0 - proj.0).powi(2) + (p.1 - proj.1).powi(2)).sqrt();
        off < 1e-6 && t >= -1e-6 && t <= len + 1e-6
    }

    #[test]
    fn labels_attach_to_their_dimension_line() {
        // A mix of horizontal + vertical dims (some concentric). Every non-note label is
        // attached: a horizontal one sits ON its line; a decluttered vertical one carries
        // a leader anchored ON its line — never a detached, unexplained number.
        let dims = vec![
            pd("plate_len", (0.0, 0.0), (60.0, 0.0)),
            pd("slot_w", (10.0, 20.0), (30.0, 20.0)),
            pd("plate_width", (0.0, 0.0), (0.0, 56.0)),
            pd("cav_w", (0.0, 15.0), (0.0, 40.0)),
            pd("mouth_width", (0.0, 18.0), (0.0, 38.0)),
        ];
        let placed = placed_dims(&view_with(dims), (760.0, 560.0));
        assert!(!placed.is_empty());
        for d in placed.iter().filter(|d| !d.is_note) {
            match d.leader {
                None => assert!(
                    point_on_line(d.label, d.la, d.lb),
                    "on-line label {:?} is not on its line {:?}->{:?}",
                    d.label,
                    d.la,
                    d.lb
                ),
                Some(anchor) => assert!(
                    point_on_line(anchor, d.la, d.lb),
                    "leader anchor {anchor:?} is not on its line {:?}->{:?}",
                    d.la,
                    d.lb
                ),
            }
        }
    }

    #[test]
    fn all_labels_disjoint_in_every_hinge_view() {
        // The user's core complaint: crowded views (Front/Right thin-Z stack, Top's
        // concentric widths) piled labels into unreadable clusters. The decluttered
        // layout must leave EVERY pair of labels — across all three plans — disjoint. This
        // is the regression guard for the overlap fix; it must hold at BOTH the wide
        // `--render` viewport and the ~305 px live plan panel (the label pitch is a fixed
        // pixel size, so a uniform page→pixel map preserves disjointness at either scale).
        for viewport in [(760.0, 560.0), (305.0, 330.0)] {
            for v in hinge_views() {
                let placed = placed_dims(&v, viewport);
                for i in 0..placed.len() {
                    for j in (i + 1)..placed.len() {
                        assert!(
                            rects_disjoint(&placed[i], &placed[j]),
                            "{viewport:?} {:?}: labels {:?} and {:?} overlap",
                            v.view,
                            placed[i].text,
                            placed[j].text
                        );
                    }
                }
            }
        }
    }

    #[test]
    fn part_stays_prominent_on_a_narrow_live_panel() {
        // The bug: in the live window each plan panel is only ~305 px wide, and the
        // decluttered vertical-label column (a fixed-pixel-width band) shrank the part
        // outline to a few pixels — the user saw only floating labels. `fit_plan` must
        // FLOOR the part: at the narrow live size every hinge view's part outline must
        // still fill a substantial fraction of the panel (never collapse).
        let viewport = (305.0, 330.0);
        for v in hinge_views() {
            let placed = placed_dims(&v, viewport);
            let f = fit_plan(&v.edges, &placed, viewport);
            let (elo, ehi) = edges_bbox(&v.edges);
            let (pw, ph) = (ehi.0 - elo.0, ehi.1 - elo.1);
            // The part fills this fraction of the viewport in its tighter axis.
            let frac = f.scale / (viewport.0 / pw).min(viewport.1 / ph);
            assert!(
                frac >= FLOOR_PART_FRAC - 0.02,
                "{:?}: part fills only {:.3} of the narrow panel (floor {:.2})",
                v.view,
                frac,
                FLOOR_PART_FRAC
            );
        }
    }

    #[test]
    fn wide_render_stays_in_the_full_fit_regime() {
        // The `--render` width is wide enough to show every label in full, so the fix must
        // NOT touch it: each hinge view must stay in the full-fit regime there (its fit is
        // exactly the full-bbox fit — byte-identical to before the floor was added).
        let viewport = (760.0, 560.0);
        for v in hinge_views() {
            let placed = placed_dims(&v, viewport);
            let f = fit_plan(&v.edges, &placed, viewport);
            let (flo, fhi) = plan_bbox(&v.edges, &placed);
            let full = fit_page(flo, fhi, viewport);
            assert!(
                (f.scale - full.scale).abs() <= full.scale * 1e-9,
                "{:?}: wide fit {} != full-bbox fit {} (floor regime leaked into --render)",
                v.view,
                f.scale,
                full.scale
            );
        }
    }

    #[test]
    fn concentric_dims_declutter_apart_on_the_hinge_top() {
        // plate_width / cav_w / mouth_width share a page-Y midpoint in TOP — the
        // constructed collision case. The decluttered column must pull their labels
        // apart and each must carry a leader back to its dimension line.
        let views = hinge_views();
        let top = views
            .iter()
            .find(|v| v.view == ViewDir::Top)
            .expect("a TOP view");
        let placed = placed_dims(top, (760.0, 560.0));
        let pw = find_param(&placed, "plate_width");
        let cw = find_param(&placed, "cav_w");
        let mw = find_param(&placed, "mouth_width");
        assert!(rects_disjoint(pw, cw), "plate_width vs cav_w overlap");
        assert!(rects_disjoint(pw, mw), "plate_width vs mouth_width overlap");
        assert!(rects_disjoint(cw, mw), "cav_w vs mouth_width overlap");
        for d in [pw, cw, mw] {
            assert!(
                d.leader.is_some(),
                "vertical dim {:?} should be decluttered with a leader",
                d.text
            );
        }
    }

    #[test]
    fn ladder_nests_shortest_span_innermost() {
        // Three vertical dims of different spans, supplied out of order. In the left
        // ladder the span must not decrease as the offset grows (innermost = shortest).
        let dims = vec![
            pd("b", (0.0, 0.0), (0.0, 30.0)),
            pd("a", (0.0, 0.0), (0.0, 10.0)),
            pd("c", (0.0, 0.0), (0.0, 20.0)),
        ];
        let placed = placed_dims(&view_with(dims), (760.0, 560.0));
        // Vertical placed dims share an x on their line; order by x DESC (innermost).
        let mut verts: Vec<&PlacedDim> = placed
            .iter()
            .filter(|d| !d.is_note && (d.lb.0 - d.la.0).abs() < (d.lb.1 - d.la.1).abs())
            .collect();
        assert_eq!(verts.len(), 3);
        verts.sort_by(|a, b| b.la.0.partial_cmp(&a.la.0).unwrap());
        let spans: Vec<f64> = verts.iter().map(|d| (d.lb.1 - d.la.1).abs()).collect();
        for w in spans.windows(2) {
            assert!(w[0] <= w[1] + 1e-9, "spans not nested: {spans:?}");
        }
    }

    #[test]
    fn on_screen_ladder_step_meets_the_minimum() {
        // For every hinge plan at the render viewport the on-screen ladder step must be
        // at least MIN_STEP_PX (the scale-aware step solve, not a single undershoot pass).
        for v in hinge_views() {
            if let Some((step, scale)) = ladder_metrics(&v, (760.0, 560.0)) {
                assert!(
                    step * scale >= MIN_STEP_PX - 1e-6,
                    "{:?}: step*scale = {} < {MIN_STEP_PX}",
                    v.view,
                    step * scale
                );
            }
        }
    }

    #[test]
    fn placed_dims_is_deterministic() {
        let top = hinge_views()
            .into_iter()
            .find(|v| v.view == ViewDir::Top)
            .expect("a TOP view");
        let a = placed_dims(&top, (760.0, 560.0));
        let b = placed_dims(&top, (760.0, 560.0));
        assert_eq!(a, b);
    }

    #[test]
    fn clean_dims_tie_break_is_deterministic() {
        // The SAME arg on two projections with equal segment length: the tie-break
        // (smallest quantized anchor) must pick the same one regardless of input order.
        let lo_anchor = pd("w", (0.0, 0.0), (0.0, 10.0));
        let hi_anchor = pd("w", (5.0, 0.0), (5.0, 10.0));
        let forward = clean_dims(&[lo_anchor.clone(), hi_anchor.clone()]);
        let reverse = clean_dims(&[hi_anchor.clone(), lo_anchor.clone()]);
        assert_eq!(forward.len(), 1);
        assert_eq!(reverse.len(), 1);
        // Same pick both ways, and it is the smaller-anchor one (a2.0 == 0.0).
        assert_eq!(forward[0].a2, reverse[0].a2);
        assert_eq!(forward[0].a2, (0.0, 0.0));
    }
}
