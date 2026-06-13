//! Deterministic 2D engineering-DRAWING export — Pillar 1 Phase 1 (`datum draw`).
//!
//! A drawing is metadata/derived output: this module projects a lowered solid into the
//! four standard views (front, top, right, iso) via the backend's
//! [`project_hlr`](crate::geom::GeometryBackend::project_hlr), measures the part's
//! overall extents, and renders a stable SVG sheet. It is the cheapest path to "the AI
//! must see what it built" — an orthographic vector projection a model can read back to
//! verify intent.
//!
//! Determinism is a hard invariant: same source ⇒ byte-identical SVG on a fixed
//! platform. Every coordinate is already QUANTIZED to 1e-4 mm and canonically ORDERED by
//! the backend wrapper ([`crate::geom::canonicalize_segments`]), every float prints via
//! [`crate::ir::format_value`], iteration runs over the fixed [`PHASE1_VIEWS`] array and
//! `Vec`s (never a `HashMap`), and there are NO timestamps, absolute paths, or RNG ids.
//! So [`Drawing::render`] is a pure function of the [`Drawing`] — byte-identical across
//! runs (regression-tested below, mirroring `bom.rs`).
//!
//! Like `bom.rs` the WRITER is PURE [`crate`] (no OCCT, no I/O): the projection runs in
//! the backend (the lower/build phase), so this module needs no geometry kernel and
//! builds with NO OCCT. [`project_drawing`] is generic over the backend trait, so the
//! real `OcctBackend` drives it in production and a mock drives it in tests.

use crate::geom::{
    EdgeKind, Face2D, GeometryBackend, GeometryError, GeometryResult, Handle, Segment2D,
};
use crate::ir::format_value;
use std::fmt::Write as _;

/// A standard orthographic / pictorial view direction. Fixed set for Phase 1.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ViewDir {
    /// Looking along `-Y` at the XZ face.
    Front,
    /// Looking along `-Z` at the XY face.
    Top,
    /// Looking along `-X` at the YZ face.
    Right,
    /// A pictorial isometric view (looking along `+X+Y+Z`).
    Iso,
}

impl ViewDir {
    /// The HLR projection direction (looking ALONG this vector toward the part).
    pub fn dir(self) -> (f64, f64, f64) {
        match self {
            ViewDir::Front => (0.0, -1.0, 0.0), // look along -Y (the XZ face)
            ViewDir::Top => (0.0, 0.0, -1.0),   // look along -Z (the XY face)
            ViewDir::Right => (-1.0, 0.0, 0.0), // look along -X (the YZ face)
            ViewDir::Iso => (1.0, 1.0, 1.0),    // pictorial
        }
    }

    /// The view's title-block label.
    pub fn label(self) -> &'static str {
        match self {
            ViewDir::Front => "FRONT",
            ViewDir::Top => "TOP",
            ViewDir::Right => "RIGHT",
            ViewDir::Iso => "ISO",
        }
    }
}

/// The fixed Phase-1 view set, in render order (the 2×2 grid + projection loop both
/// iterate this — a single source of truth, so the order is never iteration-dependent).
pub const PHASE1_VIEWS: [ViewDir; 4] = [ViewDir::Front, ViewDir::Top, ViewDir::Right, ViewDir::Iso];

/// One projected view: its direction + 2D segments (already quantized and
/// canonical-ordered by the backend), used with its own 2D bounding box for layout.
#[derive(Clone, Debug)]
pub struct ProjectedView {
    /// Which standard view this is.
    pub dir: ViewDir,
    /// The view's visible edges as 2D segments (canonical order, may be empty if the
    /// view failed to project — see [`project_drawing`]).
    pub segments: Vec<Segment2D>,
    /// The view's COLORED front faces in painter's order (M11 — `datum draw --color`).
    /// EMPTY unless faces were requested (`with_faces`) AND the view's face projection
    /// succeeded; an Err or the no-color path leaves it empty (so the wireframe-only
    /// output is unchanged). See [`project_drawing_with`].
    pub faces: Vec<Face2D>,
}

/// A full drawing: the projected views + measured overall extents + title-block fields.
#[derive(Clone, Debug)]
pub struct Drawing {
    /// The deliverable name(s) shown in the title block.
    pub title: String,
    /// The four projected views, in [`PHASE1_VIEWS`] order.
    pub views: Vec<ProjectedView>,
    /// The measured overall W×D×H (X, Y, Z mm); `None` when unmeasurable (the stub /
    /// no-kernel path) so the title block shows "—", never a fabricated number.
    pub overall: Option<(f64, f64, f64)>,
    /// The drawing units (always `"mm"` in Phase 1).
    pub units: &'static str,
    /// The crate VERSION string stamped into the title block.
    pub version: String,
}

/// Project the four Phase-1 views of `root` and measure its overall extents, returning
/// the [`Drawing`] plus a list of human-readable WARNINGS (one per view that could not
/// be projected — the CLI prints these as `note:` lines so a dropped view is never
/// silent).
///
/// Per-view RESILIENT: an `Err` from [`project_hlr`](GeometryBackend::project_hlr)
/// becomes an EMPTY view plus a warning, not a hard failure — a part can still draw if
/// at least one view projects. But all-views-empty is the hard error **E0470**
/// ("drawing projection produced no visible edges"), never a blank SVG.
///
/// Overall extents come from three `bounding_extent` measures (X, Y, Z); if ANY errors
/// (the stub / no-kernel path), `overall` is `None` and the title block shows "—" — the
/// discharge-engine Indeterminate policy, never a fabricated dimension.
pub fn project_drawing(
    backend: &mut impl GeometryBackend,
    root: Handle,
    title: String,
    version: String,
) -> GeometryResult<(Drawing, Vec<String>)> {
    // The wireframe-only path: no colored faces (so existing callers / the no-`--color`
    // CLI path are byte-for-byte unchanged).
    project_drawing_with(backend, root, title, version, false)
}

/// Project the four Phase-1 views of `root` like [`project_drawing`], OPTIONALLY also
/// projecting each view's COLORED front faces for surface fills (M11 — `datum draw
/// --color`).
///
/// When `with_faces` is true, each view ALSO calls
/// [`project_faces`](GeometryBackend::project_faces); the result is stored on
/// [`ProjectedView::faces`]. Like the edge projection it is PER-VIEW RESILIENT: an `Err`
/// (e.g. the stub / no-kernel path, or a single view that fails) becomes NO faces for that
/// view plus a `note:` warning — never a hard failure. When `with_faces` is false (the
/// default [`project_drawing`] path), no face projection runs and every view's `faces` is
/// empty, so the output is identical to the wireframe-only drawing.
pub fn project_drawing_with(
    backend: &mut impl GeometryBackend,
    root: Handle,
    title: String,
    version: String,
    with_faces: bool,
) -> GeometryResult<(Drawing, Vec<String>)> {
    let mut views: Vec<ProjectedView> = Vec::with_capacity(PHASE1_VIEWS.len());
    let mut warnings: Vec<String> = Vec::new();

    // Project each standard view in fixed order. A failed view degrades to empty + a
    // warning (resilient), so one bad projection never sinks the whole drawing.
    for &dir in &PHASE1_VIEWS {
        let (dx, dy, dz) = dir.dir();
        let segments = match backend.project_hlr(root, dx, dy, dz) {
            Ok(segments) => segments,
            Err(e) => {
                warnings.push(format!("view {} could not be projected: {}", dir.label(), e));
                Vec::new()
            }
        };
        // Colored faces, only when requested. Per-view resilient like the edges: an Err
        // (the stub path, or a single failed view) yields NO faces + a warning, never a
        // hard failure.
        let faces = if with_faces {
            match backend.project_faces(root, dx, dy, dz) {
                Ok(faces) => faces,
                Err(e) => {
                    warnings
                        .push(format!("view {} faces could not be projected: {}", dir.label(), e));
                    Vec::new()
                }
            }
        } else {
            Vec::new()
        };
        views.push(ProjectedView { dir, segments, faces });
    }

    // A drawing with ZERO visible edges anywhere is degenerate — a hard error, never a
    // blank sheet (the no-silent-failure invariant).
    if views.iter().all(|v| v.segments.is_empty()) {
        return Err(GeometryError::new(
            "drawing projection produced no visible edges (degenerate or empty solid)",
        )
        .with_code("E0470"));
    }

    // Overall extents along X/Y/Z. Any unmeasurable axis ⇒ no overall (the title block
    // shows "—"); never a fabricated number from a partial measure.
    let overall = match (
        backend.bounding_extent(root, 1.0, 0.0, 0.0),
        backend.bounding_extent(root, 0.0, 1.0, 0.0),
        backend.bounding_extent(root, 0.0, 0.0, 1.0),
    ) {
        // Quantize the measured extents (the same 1e-4 mm determinism knob the
        // segments use): a raw OCCT `bounding_extent` carries ~1e-7 kernel noise
        // (e.g. 60.0000002), which the title block must not show verbatim.
        (Ok(x), Ok(y), Ok(z)) => {
            Some((crate::geom::quantize(x), crate::geom::quantize(y), crate::geom::quantize(z)))
        }
        _ => None,
    };

    let drawing = Drawing {
        title,
        views,
        overall,
        units: "mm",
        version,
    };
    Ok((drawing, warnings))
}

// ---------------------------------------------------------------------------
// The shared sheet layout (format-agnostic placement) — M11 Phase 2a.
//
// The placement math lives ONCE in [`Drawing::layout`]: it folds the sheet scale,
// seats each view in its grid cell (flipping Y within the cell), and lays out the
// title-block rows, emitting format-agnostic [`LineP`] / [`RectP`] / [`TextP`]
// primitives into ordered [`LayoutSection`]s. Every serializer — SVG here, PDF in
// [`crate::draw_pdf`], PNG in `draw_png` — consumes that ONE layout, so the three
// formats can never disagree (the same-IR / DRY invariant). Coordinate frame:
// top-left origin, Y grows DOWN, millimetres (the PDF renderer flips Y itself).
// ---------------------------------------------------------------------------

/// A placed COLORED face fill on the sheet (mm, top-left origin, Y-down) — M11 `datum
/// draw --color`. `points` is the placed closed polygon (already scaled, Y-flipped, and
/// seated at the cell origin like the lines, so it registers EXACTLY with the wireframe);
/// `color` is packed `0xRRGGBB`. Fills are stored in painter's order (back-to-front) and
/// every serializer draws them BEFORE the section's lines, so the black edges read on top.
#[derive(Clone, Debug, PartialEq)]
pub struct FillP {
    /// The placed closed polygon ring `(x, y)` (mm, top-left origin, Y-down).
    pub points: Vec<(f64, f64)>,
    /// The fill color as packed `0xRRGGBB`.
    pub color: u32,
}

/// A placed line on the sheet (mm, top-left origin, Y-down). `width` is the stroke
/// width (mm); `kind` selects solid (Visible) vs dashed (Hidden) rendering.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LineP {
    /// First endpoint x (mm).
    pub x1: f64,
    /// First endpoint y (mm, Y-down).
    pub y1: f64,
    /// Second endpoint x (mm).
    pub x2: f64,
    /// Second endpoint y (mm, Y-down).
    pub y2: f64,
    /// The stroke width (mm).
    pub width: f64,
    /// Whether this line is solid (Visible) or dashed (Hidden). Title-block / rect-frame
    /// lines are always [`EdgeKind::Visible`]; only projected hidden edges are dashed.
    pub kind: EdgeKind,
}

/// A placed text item. `(x, y)` is the LEFT BASELINE anchor (mm) — the same anchor an
/// SVG `<text>` uses and the PDF text origin after the Y-flip; `size` is the font
/// (cap/em) height (mm).
#[derive(Clone, Debug, PartialEq)]
pub struct TextP {
    /// The left-baseline anchor x (mm).
    pub x: f64,
    /// The left-baseline anchor y (mm, Y-down).
    pub y: f64,
    /// The font size (mm).
    pub size: f64,
    /// The text content (arbitrary source text — may carry non-ASCII like `×`/`—`).
    pub content: String,
}

/// A placed rectangle frame (mm). Drawn as a frame (no fill); each serializer renders
/// it as its four edges (the PDF/PNG paths) or a native `<rect>` (SVG).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RectP {
    /// The frame's top-left x (mm).
    pub x: f64,
    /// The frame's top-left y (mm, Y-down).
    pub y: f64,
    /// The frame width (mm).
    pub w: f64,
    /// The frame height (mm).
    pub h: f64,
    /// The stroke width (mm).
    pub width: f64,
}

/// What a [`LayoutSection`] represents: one of the standard views, or the title block.
#[derive(Clone, Debug, PartialEq)]
pub enum SectionKind {
    /// A projected view (carries which one).
    View(ViewDir),
    /// The bottom-of-sheet title block.
    TitleBlock,
}

/// One section of the sheet: a `View` (its placed edges + label) or the `TitleBlock`
/// (its frame + text rows). Primitives are pre-placed in mm, top-left origin, Y-down.
#[derive(Clone, Debug, PartialEq)]
pub struct LayoutSection {
    /// What this section is.
    pub kind: SectionKind,
    /// Placed COLORED face fills (M11 — `datum draw --color`), in painter's order
    /// (back-to-front). EMPTY unless `--color` was set; every serializer draws these
    /// BEFORE [`lines`](LayoutSection::lines) so edges read on top. When empty the output
    /// is byte-for-byte the wireframe-only drawing.
    pub fills: Vec<FillP>,
    /// Placed lines (view edges, etc.).
    pub lines: Vec<LineP>,
    /// Placed rectangle frames (the title-block frame).
    pub rects: Vec<RectP>,
    /// Placed text items (view labels, title-block rows).
    pub texts: Vec<TextP>,
}

/// The fully-placed sheet: the format-agnostic primitives every renderer serializes.
/// Sections are in fixed order — one `View` per [`PHASE1_VIEWS`] entry (front, top,
/// right, iso) then one `TitleBlock` — so iteration is never order-dependent.
#[derive(Clone, Debug, PartialEq)]
pub struct SheetLayout {
    /// The sheet width (mm) — [`SHEET_W`].
    pub sheet_w: f64,
    /// The sheet height (mm) — [`SHEET_H`].
    pub sheet_h: f64,
    /// The chosen single view scale (for the title block).
    pub scale: f64,
    /// The placed sections, in fixed `[views…, title block]` order.
    pub sections: Vec<LayoutSection>,
}

/// The sheet dimensions (SVG user units = mm), an A4-ish landscape sheet.
const SHEET_W: f64 = 297.0;
const SHEET_H: f64 = 210.0;
/// Fixed margins / cell geometry (mm) — no iteration- or extent-derived layout, so the
/// grid is a deterministic function of the views.
const MARGIN: f64 = 12.0;
/// The height (mm) reserved at the bottom of the sheet for the title block.
const TITLE_H: f64 = 28.0;
/// The gap (mm) between the two grid columns / rows.
const GUTTER: f64 = 10.0;
/// The view-edge stroke width (mm), used by every serializer.
const EDGE_WIDTH: f64 = 0.25;
/// The title-block frame stroke width (mm).
const FRAME_WIDTH: f64 = 0.35;
/// The hidden-edge dash length (mm) — a FIXED on/off length (equal dash and gap) so the
/// dashed pattern is a deterministic constant, never derived from anything variable.
/// Shared by every serializer (SVG `stroke-dasharray`, PDF `d`, PNG dashed Bresenham).
pub const HIDDEN_DASH_MM: f64 = 1.2;

/// The axis-aligned 2D bounding box of a segment list: `(min_x, min_y, max_x, max_y)`,
/// or `None` for an empty list. NaN-SAFE: it folds with a strict `>` / `<` compare in a
/// fixed order, treating non-finite coordinates as no-ops — never `partial_cmp().unwrap()`.
fn view_bbox(segs: &[Segment2D]) -> Option<(f64, f64, f64, f64)> {
    let mut acc: Option<(f64, f64, f64, f64)> = None;
    for s in segs {
        for &(x, y) in &[s.a, s.b] {
            if !x.is_finite() || !y.is_finite() {
                continue;
            }
            acc = Some(match acc {
                None => (x, y, x, y),
                Some((min_x, min_y, max_x, max_y)) => (
                    if x < min_x { x } else { min_x },
                    if y < min_y { y } else { min_y },
                    if x > max_x { x } else { max_x },
                    if y > max_y { y } else { max_y },
                ),
            });
        }
    }
    acc
}

impl Drawing {
    /// Compute the deterministic sheet layout — the placement math, ONCE. The four views
    /// lay out in a fixed 2×2 grid (front top-left, top bottom-left, right top-right, iso
    /// bottom-right), a single sheet scale chosen from the largest view extent. Every
    /// coordinate is quantized via [`crate::geom::quantize`]; sections come back in fixed
    /// order ([`PHASE1_VIEWS`] then the title block). All placement here is moved VERBATIM
    /// from the former `render()` — same numbers, same NaN-safety, same quantize — only the
    /// SINK changed (format-agnostic [`LineP`] / [`RectP`] / [`TextP`] instead of SVG text),
    /// so every serializer shares one placement and they can never disagree.
    pub fn layout(&self) -> SheetLayout {
        // The drawing area above the title block, split into a 2×2 grid of cells.
        let area_w = SHEET_W - 2.0 * MARGIN;
        let area_h = SHEET_H - 2.0 * MARGIN - TITLE_H;
        let cell_w = (area_w - GUTTER) / 2.0;
        let cell_h = (area_h - GUTTER) / 2.0;

        // The largest view extent (width or height) across all views, NaN-safe: fold in
        // fixed PHASE1_VIEWS order with a strict `>` compare, treating empty/non-finite
        // as 0.0 — never partial_cmp().unwrap().
        let mut max_extent = 0.0_f64;
        for &dir in &PHASE1_VIEWS {
            if let Some(v) = self.views.iter().find(|v| v.dir == dir) {
                if let Some((min_x, min_y, max_x, max_y)) = view_bbox(&v.segments) {
                    let w = max_x - min_x;
                    let h = max_y - min_y;
                    if w.is_finite() && w > max_extent {
                        max_extent = w;
                    }
                    if h.is_finite() && h > max_extent {
                        max_extent = h;
                    }
                }
            }
        }

        // One sheet scale so every view fits its cell. The denominator is quantized so it
        // carries no trailing-bit noise (determinism). A degenerate (zero) extent falls
        // back to scale 1 — never a divide-by-zero / NaN.
        let cell_min = if cell_w < cell_h { cell_w } else { cell_h };
        let denom = crate::geom::quantize(max_extent);
        let scale = if denom > 0.0 && cell_min.is_finite() {
            // Leave a little padding inside the cell so labels and edges never touch the
            // cell border.
            (cell_min * 0.8) / denom
        } else {
            1.0
        };
        let scale = crate::geom::quantize(scale);

        // The top-left origin of each grid cell, in fixed grid order.
        let col0 = MARGIN;
        let col1 = MARGIN + cell_w + GUTTER;
        let row0 = MARGIN;
        let row1 = MARGIN + cell_h + GUTTER;
        let cell_origin = |dir: ViewDir| -> (f64, f64) {
            match dir {
                ViewDir::Front => (col0, row0), // top-left
                ViewDir::Top => (col0, row1),   // bottom-left
                ViewDir::Right => (col1, row0), // top-right
                ViewDir::Iso => (col1, row1),   // bottom-right
            }
        };

        let mut sections: Vec<LayoutSection> = Vec::with_capacity(PHASE1_VIEWS.len() + 1);

        // One View section per PHASE1_VIEWS entry, in fixed order; segments are already
        // canonical-ordered by the backend.
        for &dir in &PHASE1_VIEWS {
            let Some(view) = self.views.iter().find(|v| v.dir == dir) else {
                continue;
            };
            let (ox, oy) = cell_origin(dir);
            let mut lines: Vec<LineP> = Vec::with_capacity(view.segments.len());
            let mut fills: Vec<FillP> = Vec::with_capacity(view.faces.len());

            // Place the view's geometry: scale it, flip Y (sheet Y grows downward, drawing
            // Y grows upward), and seat its bbox at the cell origin. If the view is empty
            // there is no bbox — just the label. The face bbox MUST share the segment bbox
            // (so fills register exactly with the wireframe); the fills are placed with the
            // SAME `place` transform, NOT a face-only bbox.
            if let Some((min_x, _min_y, _max_x, max_y)) = view_bbox(&view.segments) {
                let place = |x: f64, y: f64| -> (f64, f64) {
                    let px = ox + (x - min_x) * scale;
                    // Flip Y about the view's own top so the part is upright (sheet Y grows
                    // downward, drawing Y grows upward).
                    let py = oy + (max_y - y) * scale;
                    (crate::geom::quantize(px), crate::geom::quantize(py))
                };
                // Place the colored faces FIRST so they precede the lines (painter's order
                // is already established by canonicalize_faces; placement preserves it).
                for f in &view.faces {
                    let points: Vec<(f64, f64)> =
                        f.points.iter().map(|&(x, y)| place(x, y)).collect();
                    fills.push(FillP { points, color: f.color });
                }
                for s in &view.segments {
                    let (x1, y1) = place(s.a.0, s.a.1);
                    let (x2, y2) = place(s.b.0, s.b.1);
                    // Carry the segment's visibility through to the line so the serializer
                    // draws hidden edges dashed; visible edges solid.
                    lines.push(LineP { x1, y1, x2, y2, width: EDGE_WIDTH, kind: s.kind });
                }
            }

            // The view label, seated at the cell's bottom-left corner (left-baseline).
            let lx = crate::geom::quantize(ox);
            let ly = crate::geom::quantize(oy + cell_h);
            let texts = vec![TextP { x: lx, y: ly, size: 3.0, content: dir.label().to_string() }];

            sections.push(LayoutSection {
                kind: SectionKind::View(dir),
                fills,
                lines,
                rects: Vec::new(),
                texts,
            });
        }

        // The title block: a framed strip across the bottom of the sheet.
        let tb_y = SHEET_H - MARGIN - TITLE_H;
        let tb_x = MARGIN;
        let tb_w = SHEET_W - 2.0 * MARGIN;
        let frame = RectP {
            x: crate::geom::quantize(tb_x),
            y: crate::geom::quantize(tb_y),
            w: crate::geom::quantize(tb_w),
            h: TITLE_H,
            width: FRAME_WIDTH,
        };

        // Overall dimensions: "W × D × H mm" via format_value, or "—" when unmeasurable
        // (never a fabricated number).
        let dims = match self.overall {
            Some((w, d, h)) => format!(
                "{} × {} × {} {}",
                format_value(w),
                format_value(d),
                format_value(h),
                self.units,
            ),
            None => format!("— {}", self.units),
        };
        // The title-block text rows, at fixed offsets inside the strip (deterministic).
        let row = |i: f64| -> f64 { crate::geom::quantize(tb_y + 5.0 + i * 5.0) };
        let tx = crate::geom::quantize(tb_x + 3.0);
        let texts = vec![
            TextP { x: tx, y: row(0.0), size: 3.5, content: self.title.clone() },
            TextP { x: tx, y: row(1.0), size: 3.0, content: format!("overall: {dims}") },
            TextP {
                x: tx,
                y: row(2.0),
                size: 3.0,
                content: format!("scale: {}:1   units: {}", format_value(scale), self.units),
            },
            TextP {
                x: tx,
                y: row(3.0),
                size: 3.0,
                content: format!("datum cad v{}   sheet 1/1", self.version),
            },
        ];

        sections.push(LayoutSection {
            kind: SectionKind::TitleBlock,
            fills: Vec::new(),
            lines: Vec::new(),
            rects: vec![frame],
            texts,
        });

        SheetLayout {
            sheet_w: SHEET_W,
            sheet_h: SHEET_H,
            scale,
            sections,
        }
    }

    /// Render the drawing as a deterministic, newline-terminated SVG sheet — over the
    /// shared [`Drawing::layout`].
    ///
    /// Emits a `<g data-view="LABEL">` per `View` section (its `<line>`s with the LineP
    /// stroke width + the label `<text>`) and a `<g data-title-block="1">` with the
    /// `<rect>` (from the RectP) + the text rows. Every number prints via
    /// [`format_value`]; sections and their Vecs iterate in fixed order (no `HashMap`), so
    /// the output is BYTE-IDENTICAL across runs.
    pub fn render_svg(&self) -> String {
        let layout = self.layout();

        let mut out = String::new();
        let _ = writeln!(out, r#"<?xml version="1.0" encoding="UTF-8"?>"#);
        let _ = writeln!(
            out,
            r#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {} {}" width="{}mm" height="{}mm">"#,
            format_value(layout.sheet_w),
            format_value(layout.sheet_h),
            format_value(layout.sheet_w),
            format_value(layout.sheet_h),
        );

        for section in &layout.sections {
            match &section.kind {
                SectionKind::View(dir) => {
                    let _ = writeln!(out, r#"  <g data-view="{}">"#, dir.label());
                    // Colored surface fills FIRST (painter's order, back-to-front) so the
                    // black edges below draw on top. Empty when `--color` is off, so the
                    // output is then byte-for-byte the wireframe-only SVG.
                    for f in &section.fills {
                        let mut pts = String::new();
                        for (i, &(x, y)) in f.points.iter().enumerate() {
                            if i > 0 {
                                pts.push(' ');
                            }
                            let _ = write!(pts, "{},{}", format_value(x), format_value(y));
                        }
                        let _ = writeln!(
                            out,
                            r##"    <polygon points="{}" fill="#{:06x}" stroke="none"/>"##,
                            pts, f.color,
                        );
                    }
                    for l in &section.lines {
                        // A hidden edge gets a fixed (deterministic) dash pattern in mm
                        // user units; a visible edge has no dash attribute.
                        let dash = match l.kind {
                            EdgeKind::Visible => String::new(),
                            EdgeKind::Hidden => format!(
                                r#" stroke-dasharray="{} {}""#,
                                format_value(HIDDEN_DASH_MM),
                                format_value(HIDDEN_DASH_MM),
                            ),
                        };
                        let _ = writeln!(
                            out,
                            r#"    <line x1="{}" y1="{}" x2="{}" y2="{}" stroke="black" stroke-width="{}"{}/>"#,
                            format_value(l.x1),
                            format_value(l.y1),
                            format_value(l.x2),
                            format_value(l.y2),
                            format_value(l.width),
                            dash,
                        );
                    }
                    for t in &section.texts {
                        let _ = writeln!(
                            out,
                            r#"    <text x="{}" y="{}" font-family="monospace" font-size="{}">{}</text>"#,
                            format_value(t.x),
                            format_value(t.y),
                            format_value(t.size),
                            t.content,
                        );
                    }
                    let _ = writeln!(out, "  </g>");
                }
                SectionKind::TitleBlock => {
                    let _ = writeln!(out, r#"  <g data-title-block="1">"#);
                    for r in &section.rects {
                        let _ = writeln!(
                            out,
                            r#"    <rect x="{}" y="{}" width="{}" height="{}" fill="none" stroke="black" stroke-width="{}"/>"#,
                            format_value(r.x),
                            format_value(r.y),
                            format_value(r.w),
                            format_value(r.h),
                            format_value(r.width),
                        );
                    }
                    for t in &section.texts {
                        let _ = writeln!(
                            out,
                            r#"    <text x="{}" y="{}" font-family="monospace" font-size="{}">{}</text>"#,
                            format_value(t.x),
                            format_value(t.y),
                            format_value(t.size),
                            t.content,
                        );
                    }
                    let _ = writeln!(out, "  </g>");
                }
            }
        }

        let _ = writeln!(out, "</svg>");
        out
    }

    /// A thin delegating shim kept so existing callers (the CLI) keep compiling while they
    /// migrate to [`Drawing::render_svg`]. Do NOT remove until every caller is updated.
    pub fn render(&self) -> String {
        self.render_svg()
    }

    /// Render the drawing as a deterministic, dependency-free vector PDF — over the same
    /// shared [`Drawing::layout`] (so it can never disagree with the SVG/PNG).
    pub fn render_pdf(&self) -> Vec<u8> {
        crate::draw_pdf::render(&self.layout())
    }

    /// Render the drawing as a deterministic, dependency-free 8-bit grayscale RASTER PNG —
    /// over the same shared [`Drawing::layout`] (so it can never disagree with the
    /// SVG/PDF). This is the "the AI must SEE what it built" format: vision models consume
    /// raster pixels, not vector markup.
    pub fn render_png(&self) -> Vec<u8> {
        crate::draw_png::render(&self.layout())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A minimal mock backend that implements EVERY abstract trait method (so it
    /// compiles) and OVERRIDES the defaulted `project_hlr` / `bounding_extent` to feed
    /// `project_drawing` controlled data. Per-view behaviour and extents are configured
    /// per construction so each test drives one path.
    struct MockBackend {
        /// What `project_hlr` returns for each successive call (one per PHASE1_VIEWS,
        /// front→top→right→iso). Each is `Ok(segments)` or an `Err` to simulate a failed
        /// view.
        per_view: Vec<GeometryResult<Vec<Segment2D>>>,
        /// The cursor into `per_view`.
        next: usize,
        /// `Some(ext)` ⇒ `bounding_extent` returns `Ok(ext)`; `None` ⇒ it errors (the
        /// overall=None path).
        extent: Option<f64>,
        /// `Some(faces)` ⇒ `project_faces` returns `Ok(faces.clone())` for EVERY view;
        /// `None` ⇒ it returns an `Err` (the no-faces path). Used by the `--color` tests.
        faces: Option<Vec<Face2D>>,
    }

    impl MockBackend {
        fn new(per_view: Vec<GeometryResult<Vec<Segment2D>>>, extent: Option<f64>) -> Self {
            MockBackend {
                per_view,
                next: 0,
                extent,
                faces: None,
            }
        }

        /// Build a mock that ALSO returns the given faces for every `project_faces` call.
        fn with_faces(
            per_view: Vec<GeometryResult<Vec<Segment2D>>>,
            extent: Option<f64>,
            faces: Vec<Face2D>,
        ) -> Self {
            MockBackend {
                per_view,
                next: 0,
                extent,
                faces: Some(faces),
            }
        }
    }

    impl GeometryBackend for MockBackend {
        fn cylinder(&mut self, _d: f64, _h: f64) -> GeometryResult<Handle> {
            Ok(Handle(0))
        }
        fn box3(&mut self, _dx: f64, _dy: f64, _dz: f64) -> GeometryResult<Handle> {
            Ok(Handle(0))
        }
        fn cut(&mut self, _a: Handle, _b: Handle) -> GeometryResult<Handle> {
            Ok(Handle(0))
        }
        fn fuse(&mut self, _a: Handle, _b: Handle) -> GeometryResult<Handle> {
            Ok(Handle(0))
        }
        fn translate(&mut self, h: Handle, _dx: f64, _dy: f64, _dz: f64) -> GeometryResult<Handle> {
            Ok(h)
        }
        fn compound(&mut self, _parts: &[Handle]) -> GeometryResult<Handle> {
            Ok(Handle(0))
        }
        fn distance(&mut self, _a: Handle, _b: Handle) -> GeometryResult<f64> {
            Ok(0.0)
        }
        fn common_volume(&mut self, _a: Handle, _b: Handle) -> GeometryResult<f64> {
            Ok(0.0)
        }
        fn volume(&mut self, _h: Handle) -> GeometryResult<f64> {
            Ok(0.0)
        }
        fn bounding_extent(
            &mut self,
            _h: Handle,
            _dx: f64,
            _dy: f64,
            _dz: f64,
        ) -> GeometryResult<f64> {
            match self.extent {
                Some(e) => Ok(e),
                None => Err(GeometryError::new("mock: unmeasurable")),
            }
        }
        fn write_step(&mut self, _h: Handle, _path: &std::path::Path) -> GeometryResult<()> {
            Ok(())
        }
        fn write_stl(
            &mut self,
            _h: Handle,
            _path: &std::path::Path,
            _linear_deflection: f64,
        ) -> GeometryResult<usize> {
            Ok(0)
        }
        // The drawing primitive under test: hand back the next pre-canned view result.
        fn project_hlr(
            &mut self,
            _h: Handle,
            _dx: f64,
            _dy: f64,
            _dz: f64,
        ) -> GeometryResult<Vec<Segment2D>> {
            let i = self.next;
            self.next += 1;
            self.per_view
                .get(i)
                .cloned()
                .unwrap_or_else(|| Ok(Vec::new()))
        }
        // The colored-faces primitive (M11 `--color`): return the configured faces for
        // every view, or an Err when none were configured (the no-faces path).
        fn project_faces(
            &mut self,
            _h: Handle,
            _dx: f64,
            _dy: f64,
            _dz: f64,
        ) -> GeometryResult<Vec<Face2D>> {
            match &self.faces {
                Some(faces) => Ok(faces.clone()),
                None => Err(GeometryError::new("mock: no faces configured")),
            }
        }
    }

    /// A simple closed square of VISIBLE edges — a few segments with a known 20mm extent
    /// so the rendered SVG / overall dims are checkable.
    fn square_segments(side: f64) -> Vec<Segment2D> {
        vec![
            Segment2D { a: (0.0, 0.0), b: (side, 0.0), kind: EdgeKind::Visible },
            Segment2D { a: (side, 0.0), b: (side, side), kind: EdgeKind::Visible },
            Segment2D { a: (side, side), b: (0.0, side), kind: EdgeKind::Visible },
            Segment2D { a: (0.0, side), b: (0.0, 0.0), kind: EdgeKind::Visible },
        ]
    }

    #[test]
    fn project_drawing_happy_path_builds_four_views_and_overall() {
        let segs = square_segments(20.0);
        let per_view = vec![
            Ok(segs.clone()),
            Ok(segs.clone()),
            Ok(segs.clone()),
            Ok(segs.clone()),
        ];
        let mut backend = MockBackend::new(per_view, Some(20.0));
        let (drawing, warnings) = project_drawing(
            &mut backend,
            Handle(0),
            "widget".to_string(),
            "0.7.0.0".to_string(),
        )
        .expect("a non-empty projection succeeds");

        assert_eq!(drawing.views.len(), 4, "four standard views");
        assert_eq!(drawing.overall, Some((20.0, 20.0, 20.0)));
        assert!(warnings.is_empty(), "no failed views ⇒ no warnings");

        let svg = drawing.render_svg();
        assert!(svg.starts_with("<?xml"), "well-formed SVG prologue");
        assert!(svg.contains("<svg"), "has an <svg> root");
        assert!(svg.contains("<line"), "has projected edges");
        assert!(svg.ends_with("</svg>\n"), "newline-terminated, closed");
        assert!(svg.contains("widget"), "title in the block");
        assert!(svg.contains("20"), "overall dims show the 20mm extent");
        for &dir in &PHASE1_VIEWS {
            assert!(svg.contains(dir.label()), "view label {} present", dir.label());
        }
    }

    #[test]
    fn render_is_byte_identical_across_runs() {
        // Determinism: rendering the SAME drawing twice yields byte-identical SVG (the
        // bom.rs render byte-identity discipline, applied to the drawing writer).
        let segs = square_segments(20.0);
        let per_view = vec![Ok(segs.clone()), Ok(segs.clone()), Ok(segs.clone()), Ok(segs)];
        let mut backend = MockBackend::new(per_view, Some(20.0));
        let (drawing, _w) = project_drawing(
            &mut backend,
            Handle(0),
            "widget".to_string(),
            "0.7.0.0".to_string(),
        )
        .expect("projection succeeds");
        let a = drawing.render_svg();
        let b = drawing.render_svg();
        assert_eq!(a, b, "the SVG must be byte-identical across runs");
    }

    #[test]
    fn all_empty_views_is_the_e0470_hard_error() {
        // Every view projects ZERO edges ⇒ degenerate ⇒ E0470, never a blank SVG.
        let per_view = vec![
            Ok(Vec::new()),
            Ok(Vec::new()),
            Ok(Vec::new()),
            Ok(Vec::new()),
        ];
        let mut backend = MockBackend::new(per_view, Some(20.0));
        let err = project_drawing(
            &mut backend,
            Handle(0),
            "empty".to_string(),
            "0.7.0.0".to_string(),
        )
        .expect_err("an all-empty projection is a hard error");
        assert_eq!(err.code.as_deref(), Some("E0470"));
    }

    #[test]
    fn one_nonempty_view_is_ok_with_a_warning_per_failed_view() {
        // Front projects edges; the other three fail (Err) or are empty. The drawing is
        // ALLOWED (partial), with NO E0470 and one warning per dropped view.
        let per_view = vec![
            Ok(square_segments(10.0)),
            Err(GeometryError::new("kernel hiccup")),
            Err(GeometryError::new("kernel hiccup")),
            Ok(Vec::new()),
        ];
        let mut backend = MockBackend::new(per_view, Some(10.0));
        let (drawing, warnings) = project_drawing(
            &mut backend,
            Handle(0),
            "partial".to_string(),
            "0.7.0.0".to_string(),
        )
        .expect("a partially-empty drawing is allowed");
        assert_eq!(drawing.views.len(), 4);
        // Two failed views ⇒ two warnings (empty-but-Ok views are not warned).
        assert_eq!(warnings.len(), 2, "one warning per FAILED view");
        assert!(warnings.iter().all(|w| w.contains("could not be projected")));
        // It still renders a valid sheet (no E0470).
        let svg = drawing.render_svg();
        assert!(svg.contains("<svg") && svg.contains("<line"));
    }

    #[test]
    fn overall_none_renders_an_em_dash_never_a_number() {
        // bounding_extent errors ⇒ overall=None ⇒ the title block shows "—".
        let per_view = vec![Ok(square_segments(5.0)), Ok(Vec::new()), Ok(Vec::new()), Ok(Vec::new())];
        let mut backend = MockBackend::new(per_view, None);
        let (drawing, _w) = project_drawing(
            &mut backend,
            Handle(0),
            "no-extent".to_string(),
            "0.7.0.0".to_string(),
        )
        .expect("projection succeeds even without a measurable extent");
        assert_eq!(drawing.overall, None);
        let svg = drawing.render_svg();
        assert!(svg.contains("overall: —"), "unmeasurable dims render an em-dash");
    }

    #[test]
    fn layout_has_four_view_sections_and_a_title_block_with_dims() {
        // A known mock Drawing yields the fixed-order layout: one section per
        // PHASE1_VIEWS view (4) then the title block (1), and the title block carries
        // the overall-dims text row.
        let segs = square_segments(20.0);
        let per_view = vec![Ok(segs.clone()), Ok(segs.clone()), Ok(segs.clone()), Ok(segs)];
        let mut backend = MockBackend::new(per_view, Some(20.0));
        let (drawing, _w) = project_drawing(
            &mut backend,
            Handle(0),
            "widget".to_string(),
            "0.7.0.0".to_string(),
        )
        .expect("projection succeeds");

        let layout = drawing.layout();
        assert_eq!(layout.sections.len(), 5, "4 views + 1 title block");
        // The first four sections are the views, in PHASE1_VIEWS order.
        for (sec, &dir) in layout.sections.iter().zip(PHASE1_VIEWS.iter()) {
            assert_eq!(sec.kind, SectionKind::View(dir));
            assert!(!sec.lines.is_empty(), "view {} has placed edges", dir.label());
        }
        // The last is the title block: a frame rect + the dims text row.
        let tb = &layout.sections[4];
        assert_eq!(tb.kind, SectionKind::TitleBlock);
        assert_eq!(tb.rects.len(), 1, "the title-block frame");
        assert!(
            tb.texts.iter().any(|t| t.content.contains("overall: 20")),
            "the title block carries the dims text",
        );
    }

    /// A square whose four edges are HIDDEN (an occluded feature) — to exercise the
    /// dashed render path end-to-end.
    fn hidden_square_segments(side: f64) -> Vec<Segment2D> {
        vec![
            Segment2D { a: (0.0, 0.0), b: (side, 0.0), kind: EdgeKind::Hidden },
            Segment2D { a: (side, 0.0), b: (side, side), kind: EdgeKind::Hidden },
            Segment2D { a: (side, side), b: (0.0, side), kind: EdgeKind::Hidden },
            Segment2D { a: (0.0, side), b: (0.0, 0.0), kind: EdgeKind::Hidden },
        ]
    }

    #[test]
    fn layout_carries_segment_kind_into_line_kind() {
        // A view whose first edge is Visible and whose second is Hidden must produce a
        // layout where the matching LineP carries the SAME kind — the layout is the single
        // source the three serializers read, so kind must round-trip through it.
        let segs = vec![
            Segment2D { a: (0.0, 0.0), b: (20.0, 0.0), kind: EdgeKind::Visible },
            Segment2D { a: (0.0, 5.0), b: (20.0, 5.0), kind: EdgeKind::Hidden },
        ];
        let per_view = vec![Ok(segs.clone()), Ok(Vec::new()), Ok(Vec::new()), Ok(Vec::new())];
        let mut backend = MockBackend::new(per_view, Some(20.0));
        let (drawing, _w) = project_drawing(
            &mut backend,
            Handle(0),
            "kinds".to_string(),
            "0.7.0.0".to_string(),
        )
        .expect("projection succeeds");

        let layout = drawing.layout();
        let front = &layout.sections[0];
        assert_eq!(front.kind, SectionKind::View(ViewDir::Front));
        // The canonical order sorts by geometry; both edges survive, one of each kind.
        assert_eq!(front.lines.len(), 2, "both edges placed");
        assert!(
            front.lines.iter().any(|l| l.kind == EdgeKind::Visible),
            "a visible line is present",
        );
        assert!(
            front.lines.iter().any(|l| l.kind == EdgeKind::Hidden),
            "a hidden line is present",
        );
    }

    #[test]
    fn render_svg_emits_dasharray_iff_a_hidden_line_is_present() {
        // All-visible: no `stroke-dasharray` anywhere.
        let vis = square_segments(20.0);
        let per_view = vec![Ok(vis.clone()), Ok(vis.clone()), Ok(vis.clone()), Ok(vis)];
        let mut backend = MockBackend::new(per_view, Some(20.0));
        let (drawing, _w) = project_drawing(
            &mut backend,
            Handle(0),
            "all-visible".to_string(),
            "0.7.0.0".to_string(),
        )
        .expect("projection succeeds");
        let svg = drawing.render_svg();
        assert!(
            !svg.contains("stroke-dasharray"),
            "an all-visible drawing has NO dashed lines",
        );

        // A view containing hidden edges: the SVG carries `stroke-dasharray` with the
        // fixed dash length.
        let hid = hidden_square_segments(20.0);
        let per_view = vec![Ok(hid), Ok(Vec::new()), Ok(Vec::new()), Ok(Vec::new())];
        let mut backend = MockBackend::new(per_view, Some(20.0));
        let (drawing, _w) = project_drawing(
            &mut backend,
            Handle(0),
            "has-hidden".to_string(),
            "0.7.0.0".to_string(),
        )
        .expect("projection succeeds");
        let svg = drawing.render_svg();
        assert!(
            svg.contains(&format!(
                r#"stroke-dasharray="{} {}""#,
                format_value(HIDDEN_DASH_MM),
                format_value(HIDDEN_DASH_MM),
            )),
            "a hidden line renders a fixed-length dash pattern",
        );
    }

    #[test]
    fn render_pdf_smoke_via_mock_backend() {
        // The PDF path runs over the SAME layout as the SVG: a happy-path projection
        // renders non-empty bytes with the PDF magic.
        let segs = square_segments(20.0);
        let per_view = vec![Ok(segs.clone()), Ok(segs.clone()), Ok(segs.clone()), Ok(segs)];
        let mut backend = MockBackend::new(per_view, Some(20.0));
        let (drawing, _w) = project_drawing(
            &mut backend,
            Handle(0),
            "widget".to_string(),
            "0.7.0.0".to_string(),
        )
        .expect("projection succeeds");

        let pdf = drawing.render_pdf();
        assert!(pdf.starts_with(b"%PDF"), "PDF magic header");
        assert!(!pdf.is_empty());
    }

    #[test]
    fn render_png_smoke_via_mock_backend() {
        // The PNG path runs over the SAME layout as the SVG/PDF: a happy-path projection
        // renders non-empty bytes with the 8-byte PNG signature.
        let segs = square_segments(20.0);
        let per_view = vec![Ok(segs.clone()), Ok(segs.clone()), Ok(segs.clone()), Ok(segs)];
        let mut backend = MockBackend::new(per_view, Some(20.0));
        let (drawing, _w) = project_drawing(
            &mut backend,
            Handle(0),
            "widget".to_string(),
            "0.7.0.0".to_string(),
        )
        .expect("projection succeeds");

        let png = drawing.render_png();
        assert_eq!(
            &png[0..8],
            &[0x89, 0x50, 0x4E, 0x47, 0x0D, 0x0A, 0x1A, 0x0A],
            "PNG signature",
        );
        assert!(!png.is_empty());
    }

    /// Two distinct colored quads, near and far, for the `--color` tests.
    fn two_faces() -> Vec<Face2D> {
        vec![
            Face2D {
                points: vec![(0.0, 0.0), (20.0, 0.0), (20.0, 20.0), (0.0, 20.0)],
                depth: 1.0,
                color: 0xE06666,
            },
            Face2D {
                points: vec![(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)],
                depth: 9.0,
                color: 0x6CC8D8,
            },
        ]
    }

    #[test]
    fn project_drawing_with_faces_builds_fills_in_the_layout() {
        // The `--color` happy path: a mock whose project_faces returns two quads ⇒ the
        // Drawing carries faces per view ⇒ the layout's view sections carry placed fills.
        let segs = square_segments(20.0);
        let per_view = vec![Ok(segs.clone()), Ok(segs.clone()), Ok(segs.clone()), Ok(segs)];
        let mut backend = MockBackend::with_faces(per_view, Some(20.0), two_faces());
        let (drawing, _w) = project_drawing_with(
            &mut backend,
            Handle(0),
            "colored".to_string(),
            "0.7.2.0".to_string(),
            true,
        )
        .expect("projection succeeds");

        // Every view carries the two faces.
        assert!(drawing.views.iter().all(|v| v.faces.len() == 2), "each view has its faces");

        let layout = drawing.layout();
        // The view sections carry placed fills (the title block does not).
        let view_fills: usize = layout
            .sections
            .iter()
            .filter(|s| matches!(s.kind, SectionKind::View(_)))
            .map(|s| s.fills.len())
            .sum();
        assert!(view_fills > 0, "the view sections carry placed fills");
        // The title block never has fills.
        let tb = layout.sections.last().unwrap();
        assert_eq!(tb.kind, SectionKind::TitleBlock);
        assert!(tb.fills.is_empty(), "the title block carries no fills");
    }

    #[test]
    fn project_drawing_with_false_leaves_fills_empty() {
        // `with_faces = false` (the default project_drawing path) ⇒ no project_faces call
        // ⇒ every view's faces empty ⇒ no fills in the layout (wireframe-only, unchanged).
        let segs = square_segments(20.0);
        let per_view = vec![Ok(segs.clone()), Ok(segs.clone()), Ok(segs.clone()), Ok(segs)];
        // Even though the mock COULD return faces, with_faces=false must not call it.
        let mut backend = MockBackend::with_faces(per_view, Some(20.0), two_faces());
        let (drawing, _w) = project_drawing_with(
            &mut backend,
            Handle(0),
            "plain".to_string(),
            "0.7.2.0".to_string(),
            false,
        )
        .expect("projection succeeds");
        assert!(drawing.views.iter().all(|v| v.faces.is_empty()), "no faces when with_faces=false");
        let layout = drawing.layout();
        assert!(
            layout.sections.iter().all(|s| s.fills.is_empty()),
            "no fills anywhere when colors are off",
        );
    }

    #[test]
    fn render_svg_emits_polygon_iff_faces_present() {
        // WITH faces: the SVG carries a `<polygon … fill="#` for the colored surfaces.
        let segs = square_segments(20.0);
        let per_view = vec![Ok(segs.clone()), Ok(segs.clone()), Ok(segs.clone()), Ok(segs)];
        let mut backend = MockBackend::with_faces(per_view, Some(20.0), two_faces());
        let (drawing, _w) = project_drawing_with(
            &mut backend,
            Handle(0),
            "colored".to_string(),
            "0.7.2.0".to_string(),
            true,
        )
        .expect("projection succeeds");
        let svg = drawing.render_svg();
        assert!(svg.contains(r#"<polygon points="#), "colored faces emit <polygon>");
        assert!(svg.contains(r##"fill="#"##), "the polygon carries a hex fill");
        assert!(svg.contains(r##"fill="#e06666""##), "the palette color is formatted as #rrggbb");

        // WITHOUT faces (no-color path): no `<polygon>` anywhere — byte-identical to the
        // wireframe-only SVG.
        let segs = square_segments(20.0);
        let per_view = vec![Ok(segs.clone()), Ok(segs.clone()), Ok(segs.clone()), Ok(segs)];
        let mut backend = MockBackend::new(per_view, Some(20.0));
        let (drawing, _w) = project_drawing(
            &mut backend,
            Handle(0),
            "plain".to_string(),
            "0.7.2.0".to_string(),
        )
        .expect("projection succeeds");
        let svg = drawing.render_svg();
        assert!(!svg.contains("<polygon"), "no faces ⇒ no <polygon>");
    }
}
