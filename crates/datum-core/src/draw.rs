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

use crate::geom::{GeometryBackend, GeometryError, GeometryResult, Handle, Segment2D};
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
    let mut views: Vec<ProjectedView> = Vec::with_capacity(PHASE1_VIEWS.len());
    let mut warnings: Vec<String> = Vec::new();

    // Project each standard view in fixed order. A failed view degrades to empty + a
    // warning (resilient), so one bad projection never sinks the whole drawing.
    for &dir in &PHASE1_VIEWS {
        let (dx, dy, dz) = dir.dir();
        match backend.project_hlr(root, dx, dy, dz) {
            Ok(segments) => views.push(ProjectedView { dir, segments }),
            Err(e) => {
                warnings.push(format!("view {} could not be projected: {}", dir.label(), e));
                views.push(ProjectedView {
                    dir,
                    segments: Vec::new(),
                });
            }
        }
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
// SVG serialization
// ---------------------------------------------------------------------------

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
    /// Render the drawing as a deterministic, newline-terminated SVG sheet.
    ///
    /// The four views lay out in a fixed 2×2 grid (front top-left, top bottom-left, right
    /// top-right, iso bottom-right), a single sheet scale chosen from the largest view
    /// extent, a `<line>` per segment, a `<text>` view label, and a title block (a `<rect>`
    /// frame plus `<text>` rows: title, overall `W × D × H mm` or "—", scale, units,
    /// `datum cad v<…>`, sheet `1/1`). Coordinates are already quantized by the backend, so
    /// every number is just `format_value`'d — and the output is BYTE-IDENTICAL across runs.
    pub fn render(&self) -> String {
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

        let mut out = String::new();
        let _ = writeln!(out, r#"<?xml version="1.0" encoding="UTF-8"?>"#);
        let _ = writeln!(
            out,
            r#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {} {}" width="{}mm" height="{}mm">"#,
            format_value(SHEET_W),
            format_value(SHEET_H),
            format_value(SHEET_W),
            format_value(SHEET_H),
        );

        // Each view in fixed PHASE1_VIEWS order; segments are already canonical-ordered.
        for &dir in &PHASE1_VIEWS {
            let Some(view) = self.views.iter().find(|v| v.dir == dir) else {
                continue;
            };
            let (ox, oy) = cell_origin(dir);
            let _ = writeln!(out, r#"  <g data-view="{}">"#, dir.label());

            // Place the view's geometry: scale it, flip Y (SVG Y grows downward, drawing
            // Y grows upward), and seat its bbox at the cell origin. If the view is empty
            // there is no bbox — just emit the label.
            if let Some((min_x, _min_y, _max_x, max_y)) = view_bbox(&view.segments) {
                let place = |x: f64, y: f64| -> (f64, f64) {
                    let px = ox + (x - min_x) * scale;
                    // Flip Y about the view's own top so the part is upright (SVG Y grows
                    // downward, drawing Y grows upward).
                    let py = oy + (max_y - y) * scale;
                    (crate::geom::quantize(px), crate::geom::quantize(py))
                };
                for s in &view.segments {
                    let (x1, y1) = place(s.a.0, s.a.1);
                    let (x2, y2) = place(s.b.0, s.b.1);
                    let _ = writeln!(
                        out,
                        r#"    <line x1="{}" y1="{}" x2="{}" y2="{}" stroke="black" stroke-width="0.25"/>"#,
                        format_value(x1),
                        format_value(y1),
                        format_value(x2),
                        format_value(y2),
                    );
                }
            }

            // The view label, seated at the cell's bottom-left corner.
            let lx = crate::geom::quantize(ox);
            let ly = crate::geom::quantize(oy + cell_h);
            let _ = writeln!(
                out,
                r#"    <text x="{}" y="{}" font-family="monospace" font-size="3">{}</text>"#,
                format_value(lx),
                format_value(ly),
                dir.label(),
            );
            let _ = writeln!(out, "  </g>");
        }

        // The title block: a framed strip across the bottom of the sheet.
        let tb_y = SHEET_H - MARGIN - TITLE_H;
        let tb_x = MARGIN;
        let tb_w = SHEET_W - 2.0 * MARGIN;
        let _ = writeln!(out, r#"  <g data-title-block="1">"#);
        let _ = writeln!(
            out,
            r#"    <rect x="{}" y="{}" width="{}" height="{}" fill="none" stroke="black" stroke-width="0.35"/>"#,
            format_value(crate::geom::quantize(tb_x)),
            format_value(crate::geom::quantize(tb_y)),
            format_value(crate::geom::quantize(tb_w)),
            format_value(TITLE_H),
        );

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
        let row = |i: f64| -> String { format_value(crate::geom::quantize(tb_y + 5.0 + i * 5.0)) };
        let tx = format_value(crate::geom::quantize(tb_x + 3.0));
        let _ = writeln!(
            out,
            r#"    <text x="{}" y="{}" font-family="monospace" font-size="3.5">{}</text>"#,
            tx,
            row(0.0),
            self.title,
        );
        let _ = writeln!(
            out,
            r#"    <text x="{}" y="{}" font-family="monospace" font-size="3">overall: {}</text>"#,
            tx,
            row(1.0),
            dims,
        );
        let _ = writeln!(
            out,
            r#"    <text x="{}" y="{}" font-family="monospace" font-size="3">scale: {}:1   units: {}</text>"#,
            tx,
            row(2.0),
            format_value(scale),
            self.units,
        );
        let _ = writeln!(
            out,
            r#"    <text x="{}" y="{}" font-family="monospace" font-size="3">datum cad v{}   sheet 1/1</text>"#,
            tx,
            row(3.0),
            self.version,
        );
        let _ = writeln!(out, "  </g>");

        let _ = writeln!(out, "</svg>");
        out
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
    }

    impl MockBackend {
        fn new(per_view: Vec<GeometryResult<Vec<Segment2D>>>, extent: Option<f64>) -> Self {
            MockBackend {
                per_view,
                next: 0,
                extent,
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
    }

    /// A simple closed square — a few segments with a known 20mm extent so
    /// the rendered SVG / overall dims are checkable.
    fn square_segments(side: f64) -> Vec<Segment2D> {
        vec![
            Segment2D { a: (0.0, 0.0), b: (side, 0.0) },
            Segment2D { a: (side, 0.0), b: (side, side) },
            Segment2D { a: (side, side), b: (0.0, side) },
            Segment2D { a: (0.0, side), b: (0.0, 0.0) },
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

        let svg = drawing.render();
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
        let a = drawing.render();
        let b = drawing.render();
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
        let svg = drawing.render();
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
        let svg = drawing.render();
        assert!(svg.contains("overall: —"), "unmeasurable dims render an em-dash");
    }
}
