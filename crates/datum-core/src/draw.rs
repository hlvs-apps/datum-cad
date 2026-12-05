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

use crate::geom::{EdgeKind, GeometryBackend, GeometryError, GeometryResult, Handle, Segment2D};
use crate::ir::format_value;
use std::fmt::Write as _;

/// Pixels per millimetre for shaded raster renders — a fixed 4 px/mm, the same scale the
/// PNG serializer ([`crate::draw_png`]) rasterises at, so a view's OCCT render is sized to
/// match its placed sheet slot. Kept here (not imported) so the no-default-features build
/// of this module needs nothing from the renderers; the PNG module keeps its own private
/// copy for its line raster.
const PX_PER_MM: f64 = 4.0;

/// A standard orthographic / pictorial view direction. Fixed set for Phase 1.
///
/// The sheet is a **third-angle projection** (the layout puts TOP directly above FRONT
/// and RIGHT directly right of FRONT, and the title block says so): each view is the part
/// as seen FROM the side it is named after. The backend's HLR projector and the shaded
/// renderer's camera both put the EYE on the `+dir` side of [`ViewDir::dir`] — verified
/// with a blind hole: `dir = +Z` draws a top-face hole VISIBLE, `dir = -Z` draws it hidden.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ViewDir {
    /// Seen from the FRONT (eye at `-Y`, looking toward `+Y`) — the XZ face.
    Front,
    /// Seen from ABOVE (eye at `+Z`, looking down) — the XY face.
    Top,
    /// Seen from the RIGHT (eye at `+X`, looking toward `-X`) — the YZ face.
    Right,
    /// A pictorial isometric view from front-right-above (eye at `+X -Y +Z`), showing the
    /// same three faces as FRONT / TOP / RIGHT.
    Iso,
}

impl ViewDir {
    /// The HLR projection direction: the vector from the part TOWARD the eye (the
    /// backend's projector and camera sit on the `+dir` side).
    pub fn dir(self) -> (f64, f64, f64) {
        match self {
            ViewDir::Front => (0.0, -1.0, 0.0), // eye at -Y (the XZ face)
            ViewDir::Top => (0.0, 0.0, 1.0),    // eye above, at +Z (the XY face)
            ViewDir::Right => (1.0, 0.0, 0.0),  // eye at +X (the YZ face)
            ViewDir::Iso => (1.0, -1.0, 1.0),   // pictorial, eye front-right-above
        }
    }

    /// The view's page-UP vector — the 3D direction that maps to "up the sheet" — which
    /// pins the projector's 2D orientation so the four views align as a third-angle
    /// drawing. CONVENTION (matches the backend shim): page-up = `up`, page-X = `up × dir`
    /// (both hold when `up ⊥ dir`). The values are chosen so the standard views align, and
    /// every `up` is non-parallel to its `dir` so the page-X cross product is well-defined:
    ///
    /// - FRONT `dir=(0,-1,0)`, `up=(0,0,1)` ⇒ page-X=+X, page-up=+Z (X-horizontal, Z-vertical).
    /// - TOP `dir=(0,0,1)`, `up=(0,1,0)` ⇒ page-X=+X (aligns with FRONT on X), page-up=+Y:
    ///   the part's front edge (`-Y`) is the view's bottom edge, nearest the FRONT view.
    /// - RIGHT `dir=(1,0,0)`, `up=(0,0,1)` ⇒ page-X=+Y, page-up=+Z (aligns with FRONT on
    ///   Z): the part's front edge (`-Y`) is the view's left edge, nearest the FRONT view.
    /// - ISO `dir=(1,-1,1)`, `up=(0,0,1)` ⇒ Z up, the conventional pictorial.
    pub fn up(self) -> (f64, f64, f64) {
        match self {
            ViewDir::Front => (0.0, 0.0, 1.0),
            ViewDir::Top => (0.0, 1.0, 0.0),
            ViewDir::Right => (0.0, 0.0, 1.0),
            ViewDir::Iso => (0.0, 0.0, 1.0),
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

/// The fixed Phase-1 view set, in render order (the third-angle layout + projection loop
/// both iterate this — a single source of truth, so the order is never iteration-dependent).
pub const PHASE1_VIEWS: [ViewDir; 4] = [ViewDir::Front, ViewDir::Top, ViewDir::Right, ViewDir::Iso];

/// The axis of a SECTION cut plane (`datum draw --section <axis>=<offset>`): the plane is
/// `p[axis] = offset`, viewed along the axis.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SectionAxis {
    /// The plane `x = offset`, viewed from `+X` (page-right = `+Y`, page-up = `+Z`).
    X,
    /// The plane `y = offset`, viewed from `-Y` like the FRONT view (page-right = `+X`,
    /// page-up = `+Z`).
    Y,
    /// The plane `z = offset`, viewed from `+Z` — a plan view looking DOWN (page-right =
    /// `+X`, page-up = `+Y`).
    Z,
}

impl SectionAxis {
    /// The axis index (0/1/2 = X/Y/Z) the backend's `section` takes.
    pub fn index(self) -> usize {
        match self {
            SectionAxis::X => 0,
            SectionAxis::Y => 1,
            SectionAxis::Z => 2,
        }
    }

    /// The upper-case axis letter used in the view label (`SECTION X=…`).
    pub fn letter(self) -> char {
        match self {
            SectionAxis::X => 'X',
            SectionAxis::Y => 'Y',
            SectionAxis::Z => 'Z',
        }
    }

    /// The HLR projection direction of the section view. The backend's HLR eye sits on
    /// the `+dir` side (verified against a blind hole: `dir = +Z` sees a top hole as
    /// VISIBLE), so each section is seen face-on from the side of the plane whose
    /// material was removed.
    pub fn dir(self) -> (f64, f64, f64) {
        match self {
            SectionAxis::X => (1.0, 0.0, 0.0),
            SectionAxis::Y => (0.0, -1.0, 0.0),
            SectionAxis::Z => (0.0, 0.0, 1.0),
        }
    }

    /// The section view's page-UP vector (same convention as [`ViewDir::up`]).
    pub fn up(self) -> (f64, f64, f64) {
        match self {
            SectionAxis::X => (0.0, 0.0, 1.0),
            SectionAxis::Y => (0.0, 0.0, 1.0),
            SectionAxis::Z => (0.0, 1.0, 0.0),
        }
    }

    /// Which half of the part the section KEEPS: the half AWAY from the eye, i.e.
    /// `p[axis] >= offset` when the view looks along `-axis` (`Y`), else `p[axis] <=
    /// offset` (`X`, `Z`).
    pub fn keep_above(self) -> bool {
        matches!(self, SectionAxis::Y)
    }
}

/// One requested section plane: `p[axis] = offset` (mm).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SectionSpec {
    /// The plane's axis.
    pub axis: SectionAxis,
    /// The plane's offset along the axis (mm, the part's own frame).
    pub offset: f64,
}

impl SectionSpec {
    /// The view label, e.g. `SECTION X=0` / `SECTION Z=-12.5` (offset via
    /// [`format_value`], like the title block).
    pub fn label(&self) -> String {
        format!(
            "SECTION {}={}",
            self.axis.letter(),
            format_value(self.offset)
        )
    }
}

/// The most `--section` views one sheet accepts — keeps the sheet (and the work) bounded.
pub const MAX_SECTIONS: usize = 8;

/// Parse one `--section` argument: `<axis>=<offset>` with `axis` one of `x`/`y`/`z`
/// (case-insensitive) and `offset` a finite number of millimetres, optionally suffixed
/// `mm` (`x=0`, `y=12.5mm`, `Z=-30mm`). Anything else — another axis, a unit other than
/// `mm`, an empty / non-numeric / non-finite (`NaN`, `inf`, overflowing) offset — is an
/// `Err` with a message naming the accepted forms (the CLI maps it to a usage error,
/// exit 2, before compiling).
pub fn parse_section_spec(spec: &str) -> Result<SectionSpec, String> {
    let usage = || {
        format!(
            "invalid --section `{spec}`: expected <axis>=<offset> with axis x, y or z and a \
             finite offset in mm, e.g. `x=0`, `y=12.5mm`, `z=-30mm`"
        )
    };
    let (axis, offset) = spec.split_once('=').ok_or_else(usage)?;
    let axis = match axis.trim().to_ascii_lowercase().as_str() {
        "x" => SectionAxis::X,
        "y" => SectionAxis::Y,
        "z" => SectionAxis::Z,
        _ => return Err(usage()),
    };
    let offset = offset.trim();
    let number = offset
        .strip_suffix("mm")
        .or_else(|| offset.strip_suffix("MM"))
        .unwrap_or(offset)
        .trim();
    // Only plain decimal numbers: reject Rust's `inf`/`NaN` spellings outright (and any
    // other alphabetic token) rather than relying on the finiteness check alone.
    if number.is_empty()
        || !number
            .chars()
            .all(|c| c.is_ascii_digit() || matches!(c, '.' | '-' | '+' | 'e' | 'E'))
    {
        return Err(usage());
    }
    let offset: f64 = number.parse().map_err(|_| usage())?;
    if !offset.is_finite() {
        return Err(usage());
    }
    Ok(SectionSpec { axis, offset })
}

/// A raw RGB raster image — the bytes of a shaded OCCT render (M11 — `datum draw
/// --color`). `rgb` is `w * h * 3` bytes, row-major, top-down (one byte each for R, G, B
/// per pixel). The renderers blit/embed it into the view's placed sheet rect.
#[derive(Clone, Debug, PartialEq)]
pub struct RasterImage {
    /// The raster width in pixels.
    pub w: u32,
    /// The raster height in pixels.
    pub h: u32,
    /// The RGB bytes, `w * h * 3`, row-major top-down.
    pub rgb: Vec<u8>,
}

/// A robot-grasp overlay marker, in the part's OWN 3D frame (mm) — the `datum robot-plan`
/// pick/feeder annotation. [`Drawing::layout`] projects it into EACH view (the same HLR
/// frame the segments use), so the grip lands consistently across the four views. It draws
/// a crosshair at [`position`](GripOverlay::position) and a jaw-close SPAN of length
/// `2·half_len_mm` along [`close_axis`](GripOverlay::close_axis) with inward arrowheads
/// (the closing jaws). Purely additive: an empty [`Drawing::overlays`] leaves every render
/// byte-for-byte the un-annotated drawing.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GripOverlay {
    /// The grasp point (AABB center), in the part's own frame (mm).
    pub position: [f64; 3],
    /// The unit axis the jaws close along, in the part's own frame.
    pub close_axis: [f64; 3],
    /// Half the jaw span (mm) — the span line runs `position ± close_axis · half_len_mm`.
    pub half_len_mm: f64,
}

/// A world-reference marker — the datum origin annotation drawn onto an ASSEMBLY-STATE
/// render (`datum robot-plan` step images). It marks a world point (typically the origin
/// `(0,0,0)`) with a crosshair plus three short `+X/+Y/+Z` axis stubs, so an AI reading the
/// build-progress images can locate the world datum every part is placed against. Projected
/// into EACH view by [`Drawing::layout`] (the same HLR frame the segments use) and drawn in a
/// DISTINCT color ([`REF_MARKER_COLOR`], strong orange — separate from the red grip overlay
/// and from part fills). Purely additive: an empty [`Drawing::reference_markers`] leaves every
/// render byte-for-byte the un-marked drawing.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ReferenceMarker {
    /// The world point to mark (mm) — the datum reference, typically `(0,0,0)`.
    pub position: [f64; 3],
    /// The length (mm) of each `+X/+Y/+Z` axis stub drawn out of the marked point.
    pub axis_len_mm: f64,
}

/// A two-jaw parallel-gripper overlay, in the part's OWN 3D frame (mm) — the `datum
/// robot-plan` "how to grab" annotation. It draws a schematic standard gripper straddling
/// the grasp: TWO rectangular finger outlines offset `±(jaw_width/2 + clearance)` along
/// [`close_axis`](GripperOverlay::close_axis), each extending back along
/// [`approach`](GripperOverlay::approach) (the direction the gripper comes IN from), joined
/// by a back-bar body. Projected into EACH view by [`Drawing::layout`] (the same HLR frame
/// the segments use) and drawn in a DISTINCT color ([`GRIPPER_COLOR`], strong teal —
/// separate from the red grip crosshair and the orange datum marker). Purely additive: an
/// empty [`Drawing::grippers`] leaves every render byte-for-byte the un-annotated drawing.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GripperOverlay {
    /// The grasp point (AABB center), in the part's own frame (mm) — where the jaws close.
    pub position: [f64; 3],
    /// The unit axis the jaws CLOSE along (the two fingers straddle the part along this).
    pub close_axis: [f64; 3],
    /// The unit APPROACH axis the gripper comes in along (the fingers + body extend along
    /// `+approach`, away from the part toward the wrist). Perpendicular to `close_axis`.
    pub approach: [f64; 3],
    /// The jaw opening (mm) — the extent the jaws close across; the fingers sit just outside
    /// it (`± (jaw_width/2 + clearance)`).
    pub jaw_width_mm: f64,
}

/// A placed overlay line (mm, top-left origin, Y-down) with an explicit RGB `color`, drawn
/// ON TOP of a view's wireframe OR shaded raster (unlike a [`LineP`], which a shaded view
/// replaces with its raster). Carries the grip crosshair + jaw-close arrows so they stay
/// visible over a colored render. Always solid.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OverlayLine {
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
    /// The stroke color (R, G, B).
    pub color: [u8; 3],
}

/// One projected view: its direction + 2D segments (already quantized and
/// canonical-ordered by the backend), used with its own 2D bounding box for layout.
#[derive(Clone, Debug)]
pub struct ProjectedView {
    /// Which standard view this is.
    pub dir: ViewDir,
    /// The view's visible edges as 2D segments (canonical order, may be empty if the
    /// view failed to project — see [`project_drawing`]).
    pub segments: Vec<Segment2D>,
    /// The view's SHADED raster (M11 — `datum draw --color`). `None` unless shaded mode
    /// was requested (`shaded`) AND the view's render succeeded; an Err or the no-color
    /// path leaves it `None` (so the wireframe-only output is unchanged). When `Some`, the
    /// renderers draw THIS raster (not the wireframe lines) at the view's [`placed`] rect.
    /// See [`project_drawing_with`].
    pub shaded: Option<RasterImage>,
    /// The view's PLACED sheet rect `(x, y, w, h)` in mm (top-left origin, Y-down), set by
    /// [`Drawing::layout`]. `None` for an empty view (no placed geometry). The renderers
    /// read this to know where to blit/embed the shaded raster.
    pub placed: Option<(f64, f64, f64, f64)>,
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
    /// Robot-grasp overlays, in the part's OWN 3D frame — the `datum robot-plan` pick
    /// annotation. Projected into every view by [`Drawing::layout`]. Empty by default
    /// (every non-robot-plan caller), so the render is byte-for-byte unchanged.
    pub overlays: Vec<GripOverlay>,
    /// World-reference markers (the datum-origin annotation for `datum robot-plan` assembly
    /// -state images). Projected into every view by [`Drawing::layout`] in [`REF_MARKER_COLOR`].
    /// Empty by default (every non-assembly caller), so the render is byte-for-byte unchanged.
    pub reference_markers: Vec<ReferenceMarker>,
    /// Two-jaw gripper overlays, in the part's OWN 3D frame — the `datum robot-plan` "how to
    /// grab" annotation. Projected into every view by [`Drawing::layout`] in
    /// [`GRIPPER_COLOR`]. Empty by default (every non-grab caller), so the render is
    /// byte-for-byte unchanged.
    pub grippers: Vec<GripperOverlay>,
    /// SECTION views (`datum draw --section`), attached by the caller from
    /// [`project_sections`]. [`Drawing::layout`] seats them in rows BELOW the four-view
    /// block (the sheet grows taller) with their cut faces hatched. Empty by default, so a
    /// drawing without sections is byte-for-byte the four-view sheet.
    pub sections: Vec<ProjectedSection>,
}

/// One boundary segment `(a, b)` of a section's cut face, in a 2D frame (mm): the page
/// frame in [`ProjectedSection::faces`], the sheet frame inside [`hatch_face`].
pub type FaceSegment = ((f64, f64), (f64, f64));

/// One projected SECTION view: the kept half of the part seen face-on to the cut plane
/// (see [`SectionAxis`]), plus the cut faces to hatch.
#[derive(Clone, Debug)]
pub struct ProjectedSection {
    /// The requested plane.
    pub spec: SectionSpec,
    /// The offset (mm) the part was ACTUALLY cut at: `spec.offset`, unless the requested
    /// plane lay exactly on a planar face and was nudged by [`SECTION_NUDGE_MM`].
    pub cut_offset: f64,
    /// The VISIBLE edges of the kept half in the section view's page frame (canonical
    /// order). Hidden edges are omitted — the drafting convention for section views (the
    /// hatching already shows what is cut; dashed lines behind it would only clutter).
    pub segments: Vec<Segment2D>,
    /// The cut faces, each as its boundary segments in the page frame (quantized). The
    /// layout hatches each face with an even-odd fill, so holes stay clear.
    pub faces: Vec<Vec<FaceSegment>>,
}

impl ProjectedSection {
    /// Whether the requested plane lay on a planar face and the part was cut at a nudged
    /// offset instead.
    pub fn nudged(&self) -> bool {
        self.cut_offset != self.spec.offset
    }

    /// The label drawn under the view: the requested plane (`SECTION X=65`), plus — when
    /// nudged — where it was actually cut and why (`… (CUT AT X=65.01: PLANE ON A FACE)`),
    /// so the sheet never silently shows a different plane than the one asked for.
    pub fn label(&self) -> String {
        let base = self.spec.label();
        if self.nudged() {
            format!(
                "{base} (CUT AT {}={}: PLANE ON A FACE)",
                self.spec.axis.letter(),
                format_value(self.cut_offset)
            )
        } else {
            base
        }
    }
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
/// Overall extents come from the TIGHT box
/// ([`measure_bbox_tight`](GeometryBackend::measure_bbox_tight)); if it errors (the
/// stub / no-kernel path), `overall` is `None` and the title block shows "—" — the
/// discharge-engine Indeterminate policy, never a fabricated dimension.
pub fn project_drawing(
    backend: &mut impl GeometryBackend,
    root: Handle,
    title: String,
    version: String,
) -> GeometryResult<(Drawing, Vec<String>)> {
    // The wireframe-only path: no shaded render (so existing callers / the no-`--color`
    // CLI path are byte-for-byte unchanged).
    project_drawing_with(backend, root, title, version, false)
}

/// Project the four Phase-1 views of `root` like [`project_drawing`], OPTIONALLY also
/// rendering each view as a SHADED raster (M11 — `datum draw --color`).
///
/// The HLR edge projection ALWAYS runs (the line geometry sizes the layout slots and is
/// the default render mode). When `shaded` is true, each view ALSO calls
/// [`render_shaded`](GeometryBackend::render_shaded) at the pixel size of its placed sheet
/// slot (`slot_mm × PX_PER_MM`), and the resulting raster is stored on
/// [`ProjectedView::shaded`]. Like the edge projection it is PER-VIEW RESILIENT: an `Err`
/// (e.g. the stub / no-kernel path, or a single view that fails) leaves `shaded = None`
/// for that view plus a `note:` warning — never a hard failure. When `shaded` is false
/// (the default [`project_drawing`] path), no render runs and every view's `shaded` is
/// `None`, so the output is identical to the wireframe-only drawing. In shaded mode the
/// renderers draw the RASTER (not the lines).
///
/// But if `shaded` was requested and EVERY view fails to render (no kernel / no GL in a
/// headless run) so not one raster is produced, that is the hard error **E0471** — never a
/// silent degrade to a grayscale line drawing claiming `--color` succeeded. The first
/// shaded-render warning is carried into the message so the user sees why. A PARTIAL
/// failure (≥1 view rendered) stays `Ok` (resilient, warnings surfaced as notes).
pub fn project_drawing_with(
    backend: &mut impl GeometryBackend,
    root: Handle,
    title: String,
    version: String,
    shaded: bool,
) -> GeometryResult<(Drawing, Vec<String>)> {
    let mut views: Vec<ProjectedView> = Vec::with_capacity(PHASE1_VIEWS.len());
    let mut warnings: Vec<String> = Vec::new();

    // Project each standard view's EDGES in fixed order. A failed view degrades to empty +
    // a warning (resilient), so one bad projection never sinks the whole drawing. The
    // shaded render (when requested) happens in a SECOND pass below, once the line geometry
    // has sized each view's placed slot.
    for &dir in &PHASE1_VIEWS {
        let (dx, dy, dz) = dir.dir();
        // The page-UP vector pins each view's 2D orientation (page-X = up × dir) so the
        // views align as a third-angle drawing.
        let (ux, uy, uz) = dir.up();
        let segments = match backend.project_hlr(root, dx, dy, dz, ux, uy, uz) {
            Ok(segments) => segments,
            Err(e) => {
                warnings.push(format!(
                    "view {} could not be projected: {}",
                    dir.label(),
                    e
                ));
                Vec::new()
            }
        };
        views.push(ProjectedView {
            dir,
            segments,
            shaded: None,
            placed: None,
        });
    }

    // A drawing with ZERO visible edges anywhere is degenerate — a hard error, never a
    // blank sheet (the no-silent-failure invariant).
    if views.iter().all(|v| v.segments.is_empty()) {
        return Err(GeometryError::new(
            "drawing projection produced no visible edges (degenerate or empty solid)",
        )
        .with_code("E0470"));
    }

    // Shaded second pass (M11 `--color`): the line geometry now sizes each view's placed
    // slot, so render each view at that slot's PIXEL size. We lay out a provisional drawing
    // (with no rasters yet) to read each view's placed sheet rect, then render to that
    // aspect. Per-view resilient: an Err leaves `shaded = None` + a warning, mirroring the
    // edge pass. The HLR edges still exist, so a shaded view carries BOTH the raster and
    // the line bbox (the layout sizes slots from the lines).
    if shaded {
        // Remember how many warnings predate the shaded pass, so the all-fail guard below
        // can report the FIRST shaded-render warning (the reason colour rendering failed),
        // not an earlier edge-projection note.
        let warnings_before_shading = warnings.len();
        // The placed rect of each view, in mm, from a provisional layout over the lines.
        let provisional = Drawing {
            title: title.clone(),
            views: views.clone(),
            overall: None,
            units: "mm",
            version: version.clone(),
            // The provisional layout only reads each view's placed slot rect (sized by the
            // segments); overlays never affect placement, so leave them empty here.
            overlays: Vec::new(),
            reference_markers: Vec::new(),
            grippers: Vec::new(),
            sections: Vec::new(),
        };
        let provisional_layout = provisional.layout();
        for view in views.iter_mut() {
            // The placed slot rect (mm) for this view, from the provisional layout.
            let Some((_x, _y, w_mm, h_mm)) = provisional_layout
                .sections
                .iter()
                .find(|s| s.kind == SectionKind::View(view.dir))
                .and_then(|s| s.placed)
            else {
                // An empty view (no placed geometry) gets no raster — just its label.
                continue;
            };
            // Target pixel size from the slot's mm size × PX_PER_MM, at least 1 px so a
            // sliver view never asks the kernel for a zero-size buffer.
            let w_px = ((w_mm * PX_PER_MM).round() as i64).max(1) as u32;
            let h_px = ((h_mm * PX_PER_MM).round() as i64).max(1) as u32;
            let (dx, dy, dz) = view.dir.dir();
            let (ux, uy, uz) = view.dir.up();
            match backend.render_shaded(root, dx, dy, dz, ux, uy, uz, w_px, h_px) {
                Ok(rgb) if rgb.len() == (w_px as usize) * (h_px as usize) * 3 => {
                    view.shaded = Some(RasterImage {
                        w: w_px,
                        h: h_px,
                        rgb,
                    });
                }
                Ok(rgb) => {
                    warnings.push(format!(
                        "view {} shaded render returned {} bytes, expected {} ({}×{}×3) — skipped",
                        view.dir.label(),
                        rgb.len(),
                        (w_px as usize) * (h_px as usize) * 3,
                        w_px,
                        h_px,
                    ));
                }
                Err(e) => {
                    warnings.push(format!(
                        "view {} could not be shaded-rendered: {}",
                        view.dir.label(),
                        e
                    ));
                }
            }
        }

        // ALL-SHADED-FAIL guard (the no-silent-failure invariant): `--color` was requested
        // but NOT ONE view produced a raster (e.g. no kernel / no GL in a headless run).
        // Returning Ok here would ship a grayscale line drawing while the CLI prints
        // "(colored)" and exits 0 — a wrong artifact claiming success. So this is a hard
        // error, with the FIRST shaded-render warning carried into the message so the user
        // sees WHY. A PARTIAL failure (≥1 view rendered) stays Ok and surfaces the warnings
        // as `note:` lines (resilient — unchanged). The PNG/title-block guard E0470 covers
        // the all-empty-edges case; this is its `--color` analogue (the next free drawing
        // code, E0471).
        if views.iter().all(|v| v.shaded.is_none()) {
            let first = warnings
                .get(warnings_before_shading)
                .map(String::as_str)
                .unwrap_or("no view produced a shaded raster");
            return Err(GeometryError::new(format!(
                "--color shaded render failed for every view (no kernel/GL available): {first}"
            ))
            .with_code("E0471"));
        }
    }

    // Overall extents along X/Y/Z from the TIGHT box (a reported dimension: the
    // conservative `bounding_extent` box over-states filleted / tilted parts by
    // millimetres). Unmeasurable or non-finite ⇒ no overall (the title block shows "—");
    // never a fabricated number.
    let overall = backend.measure_bbox_tight(root).ok().and_then(|bb| {
        // Quantize the measured extents (the same 1e-4 mm determinism knob the segments
        // use): a raw OCCT box carries ~1e-7 kernel noise (e.g. 60.0000002), which the
        // title block must not show verbatim.
        let q = |i: usize| crate::geom::quantize(bb.max[i] - bb.min[i]);
        let (x, y, z) = (q(0), q(1), q(2));
        let ok = |v: f64| v.is_finite() && v >= 0.0;
        (ok(x) && ok(y) && ok(z)).then_some((x, y, z))
    });

    let drawing = Drawing {
        title,
        views,
        overall,
        units: "mm",
        version,
        // Overlays are attached by the caller (the robot-plan CLI) after projection; the
        // default drawing has none, so its render is byte-for-byte the un-annotated sheet.
        overlays: Vec::new(),
        // Reference markers are attached by the caller (the robot-plan assembly-state path)
        // after projection; the default drawing has none.
        reference_markers: Vec::new(),
        // Gripper overlays are attached by the caller (the robot-plan grab-sheet path) after
        // projection; the default drawing has none.
        grippers: Vec::new(),
        // Section views are attached by the caller (`datum draw --section`) from
        // `project_sections`; the default drawing has none.
        sections: Vec::new(),
    };
    Ok((drawing, warnings))
}

/// The margin (mm) a section plane must keep from the part's bounding box: a plane AT
/// (or beyond) the extent cuts nothing.
const SECTION_EXTENT_EPS: f64 = 1e-6;

/// Project every requested SECTION of `root` (`datum draw --section`), in request order.
///
/// Per spec: the plane must lie STRICTLY inside the part's measured extent along its
/// axis (else **E0484** "misses the part", naming the extent — never a blank view); the
/// backend [`section`](GeometryBackend::section)s the part (keeping the half away from the
/// viewer, see [`SectionAxis::keep_above`]); the kept half is HLR-projected in the section
/// view's frame keeping only VISIBLE edges; and the cut faces are projected into the same
/// page frame (the frame the HLR projector uses) and quantized. Unlike the four standard
/// views this is NOT per-view resilient: the author asked for each section explicitly, so
/// any failure is the localized hard error E0484 (the backend's own code when it has one).
/// More than [`MAX_SECTIONS`] specs is also E0484.
pub fn project_sections(
    backend: &mut impl GeometryBackend,
    root: Handle,
    specs: &[SectionSpec],
) -> GeometryResult<Vec<ProjectedSection>> {
    if specs.is_empty() {
        return Ok(Vec::new());
    }
    if specs.len() > MAX_SECTIONS {
        return Err(GeometryError::new(format!(
            "too many section views: {} requested, at most {MAX_SECTIONS} fit one sheet",
            specs.len()
        ))
        .with_code("E0484"));
    }
    // The TIGHT box: a plane in the conservative box's slack would cut nothing.
    let bbox = backend.measure_bbox_tight(root).map_err(|e| {
        GeometryError::new(format!(
            "section views need the part's measured extent, which is unavailable: {}",
            e.message
        ))
        .with_code("E0484")
    })?;
    let mut out = Vec::with_capacity(specs.len());
    for spec in specs {
        let label = spec.label();
        let i = spec.axis.index();
        let (lo, hi) = (bbox.min[i], bbox.max[i]);
        let inside = spec.offset.is_finite()
            && spec.offset > lo + SECTION_EXTENT_EPS
            && spec.offset < hi - SECTION_EXTENT_EPS;
        if !inside {
            return Err(GeometryError::new(format!(
                "section plane {}={} misses the part: its {} extent is {}..{} mm — pick an offset \
                 strictly inside it",
                spec.axis.letter(),
                format_value(spec.offset),
                spec.axis.letter(),
                format_value(crate::geom::quantize(lo)),
                format_value(crate::geom::quantize(hi)),
            ))
            .with_code("E0484"));
        }
        // A plane exactly ON a planar face of the part (a pocket floor, a step) is an
        // ambiguous cut the backend refuses; the drafter's intent is "just past that
        // face", so NUDGE it by SECTION_NUDGE_MM — first toward +axis, then −axis
        // (deterministic) — and say so in the label. Off a face: cut exactly as asked.
        let probe_err = |e: GeometryError| {
            GeometryError::new(format!("{label}: could not probe the plane: {}", e.message))
                .with_code(e.code.clone().unwrap_or_else(|| "E0484".to_string()))
        };
        let on_face = backend
            .section_plane_on_face(root, i, spec.offset)
            .map_err(probe_err)?;
        if !on_face {
            let (segments, faces) =
                section_at(backend, root, spec, spec.offset, &label).map_err(|(e, _)| e)?;
            out.push(ProjectedSection {
                spec: *spec,
                cut_offset: spec.offset,
                segments,
                faces,
            });
            continue;
        }
        let mut tried: Vec<String> = Vec::new();
        let mut done = false;
        for sign in [1.0, -1.0] {
            // Quantized so the label (and the bytes) never carry float noise.
            let cand = crate::geom::quantize(spec.offset + sign * SECTION_NUDGE_MM);
            let shown = format!("{}={}", spec.axis.letter(), format_value(cand));
            if !(cand > lo + SECTION_EXTENT_EPS && cand < hi - SECTION_EXTENT_EPS) {
                tried.push(format!("{shown} (outside the part)"));
                continue;
            }
            if backend
                .section_plane_on_face(root, i, cand)
                .map_err(probe_err)?
            {
                tried.push(format!("{shown} (also on a face)"));
                continue;
            }
            match section_at(backend, root, spec, cand, &label) {
                Ok((segments, faces)) => {
                    out.push(ProjectedSection {
                        spec: *spec,
                        cut_offset: cand,
                        segments,
                        faces,
                    });
                    done = true;
                    break;
                }
                // The nudged PLANE was refused or cut nothing (e.g. it lands in the gap
                // beside a body) — try the other side. A kernel failure is reported as
                // is, never hidden behind a retry.
                Err((e, true)) => {
                    let why = e
                        .message
                        .strip_prefix(&format!("{label}: "))
                        .unwrap_or(&e.message);
                    tried.push(format!("{shown} ({why})"));
                }
                Err((e, false)) => return Err(e),
            }
        }
        if !done {
            return Err(GeometryError::new(format!(
                "{label}: the plane lies on a planar face of the part, and neither nudged plane \
                 sections it: {} — pick an offset clearly inside the material",
                tried.join(", ")
            ))
            .with_code("E0484"));
        }
    }
    Ok(out)
}

/// How far (mm) `project_sections` moves a plane that lies exactly ON a planar face —
/// far beyond the 1e-6 mm on-plane tolerance, the 1e-4 mm quantum and the face
/// tolerances of filleted / imported parts (where a cut 1 µm off a face is unreliable),
/// yet invisible at any drawing scale. (The value the old E0484 hint recommended.)
pub const SECTION_NUDGE_MM: f64 = 0.01;

/// One section attempt: the kept half's visible edges + the page-frame cut faces, or the
/// error plus whether the PLANE was the problem (see [`section_at`]).
type SectionAttempt = Result<(Vec<Segment2D>, Vec<Vec<FaceSegment>>), (GeometryError, bool)>;

/// Section `root` by `spec`'s axis at `offset` (the requested plane or its nudge), HLR
/// the kept half keeping only VISIBLE edges, and project the cut faces into the section
/// view's page frame (quantized). A plane that cuts no material is `E0484`; a backend
/// failure keeps the backend's code (default `E0484`), prefixed with `label`.
///
/// The error's flag is `true` when the PLANE itself was the problem — the backend's own
/// coded `E0484` refusal (on a face, no material on the kept side) or no cut face — so
/// the nudge may try the other side; `false` for a kernel / projection failure.
fn section_at(
    backend: &mut impl GeometryBackend,
    root: Handle,
    spec: &SectionSpec,
    offset: f64,
    label: &str,
) -> SectionAttempt {
    let wrap = |what: &str, e: GeometryError| {
        let plane_refused = e.code.as_deref() == Some("E0484");
        let code = e.code.clone().unwrap_or_else(|| "E0484".to_string());
        (
            GeometryError::new(format!("{label}: {what}: {}", e.message)).with_code(code),
            plane_refused,
        )
    };
    let cut = backend
        .section(root, spec.axis.index(), offset, spec.axis.keep_above())
        .map_err(|e| wrap("could not cut the part", e))?;
    let (dx, dy, dz) = spec.axis.dir();
    let (ux, uy, uz) = spec.axis.up();
    let segments: Vec<Segment2D> = backend
        .project_hlr(cut.remainder, dx, dy, dz, ux, uy, uz)
        .map_err(|e| (wrap("could not project the section", e).0, false))?
        .into_iter()
        .filter(|s| s.kind == EdgeKind::Visible)
        .collect();
    let q = crate::geom::quantize;
    let faces: Vec<Vec<FaceSegment>> = cut
        .faces
        .iter()
        .map(|face| {
            face.iter()
                .map(|[a, b]| {
                    let (ax, ay) = frame_project(spec.axis.dir(), spec.axis.up(), *a);
                    let (bx, by) = frame_project(spec.axis.dir(), spec.axis.up(), *b);
                    ((q(ax), q(ay)), (q(bx), q(by)))
                })
                .collect()
        })
        .filter(|f: &Vec<_>| !f.is_empty())
        .collect();
    if faces.is_empty() {
        return Err((
            GeometryError::new(format!("{label}: the plane cuts no material")).with_code("E0484"),
            true,
        ));
    }
    Ok((segments, faces))
}

// ---------------------------------------------------------------------------
// The shared sheet layout (format-agnostic placement) — M11.
//
// The placement math lives ONCE in [`Drawing::layout`]: it folds ONE shared scale
// (maximized to fill the drawing area), seats the four views in the standard
// third-angle arrangement (TOP above FRONT, RIGHT beside FRONT, ISO upper-right) —
// each view CENTERED on its slot and aligned so FRONT/TOP share a center-x and
// FRONT/RIGHT a center-y — drops each view's label directly under it, frames the sheet
// with a border, and lays out the title-block rows. It emits format-agnostic
// [`LineP`] / [`RectP`] / [`TextP`] primitives (plus, in shaded mode, each view's raster
// + placed rect) into ordered
// [`LayoutSection`]s. Every serializer — SVG here, PDF in [`crate::draw_pdf`], PNG in
// `draw_png` — consumes that ONE layout, so the three formats can never disagree (the
// same-IR / DRY invariant). Coordinate frame: top-left origin, Y grows DOWN,
// millimetres (the PDF renderer flips Y itself).
// ---------------------------------------------------------------------------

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
    /// A SECTION view (`datum draw --section`), carrying its label (`SECTION X=0`).
    Section(String),
    /// The bottom-of-sheet title block.
    TitleBlock,
}

/// One section of the sheet: a `View` (its placed edges + label) or the `TitleBlock`
/// (its frame + text rows). Primitives are pre-placed in mm, top-left origin, Y-down.
#[derive(Clone, Debug, PartialEq)]
pub struct LayoutSection {
    /// What this section is.
    pub kind: SectionKind,
    /// The view's SHADED raster (M11 — `datum draw --color`), carried through from the
    /// [`ProjectedView`]. `None` unless shaded mode was requested AND the view rendered;
    /// the no-color path leaves it `None`, so the output is byte-for-byte the wireframe
    /// drawing. When `Some`, every serializer draws THIS raster at [`placed`](
    /// LayoutSection::placed) INSTEAD of the section's wireframe lines.
    pub shaded: Option<RasterImage>,
    /// The view's PLACED sheet rect `(x, y, w, h)` in mm (top-left origin, Y-down) — where
    /// the shaded raster goes. `None` for the title block / an empty view.
    pub placed: Option<(f64, f64, f64, f64)>,
    /// Placed lines (view edges, etc.).
    pub lines: Vec<LineP>,
    /// Placed rectangle frames (the title-block frame).
    pub rects: Vec<RectP>,
    /// Placed text items (view labels, title-block rows).
    pub texts: Vec<TextP>,
    /// Placed robot-grasp overlay lines (the `datum robot-plan` crosshair + jaw arrows),
    /// drawn ON TOP of the wireframe/raster in their own color. Empty unless the
    /// [`Drawing`] carries [`overlays`](Drawing::overlays); the title block never has any.
    pub overlay: Vec<OverlayLine>,
}

/// The fully-placed sheet: the format-agnostic primitives every renderer serializes.
/// Sections are in fixed order — one `View` per [`PHASE1_VIEWS`] entry (front, top,
/// right, iso), then one `Section` per requested `--section` (request order), then one
/// `TitleBlock` — so iteration is never order-dependent.
#[derive(Clone, Debug, PartialEq)]
pub struct SheetLayout {
    /// The sheet width (mm) — [`SHEET_W`].
    pub sheet_w: f64,
    /// The sheet height (mm) — [`SHEET_H`], plus one [`SECTION_ROW_H`] per row of section
    /// views.
    pub sheet_h: f64,
    /// The chosen single view scale (for the title block).
    pub scale: f64,
    /// The placed sections, in fixed `[views…, section views…, title block]` order.
    pub sections: Vec<LayoutSection>,
}

/// The sheet dimensions (SVG user units = mm), an A4-ish landscape sheet.
const SHEET_W: f64 = 297.0;
const SHEET_H: f64 = 210.0;
/// Fixed margins (mm) — no iteration- or extent-derived layout, so the placement is a
/// deterministic function of the views.
const MARGIN: f64 = 12.0;
/// The height (mm) reserved at the bottom of the sheet for the title block.
const TITLE_H: f64 = 28.0;
/// The gap (mm) between the two view columns / rows of the aligned third-angle block —
/// the channel the projection lines would run through.
const GAP: f64 = 10.0;
/// The gap (mm) between a view's placed bottom edge and its label baseline.
const LABEL_GAP: f64 = 4.0;
/// The fraction of the available area the scaled view block fills (the rest is breathing
/// room + label space). Bigger ⇒ larger views; `0.9` fills the sheet without crowding the
/// border or stranding the labels.
const FILL: f64 = 0.9;
/// The view-edge stroke width (mm), used by every serializer.
const EDGE_WIDTH: f64 = 0.25;
/// The title-block frame stroke width (mm).
const FRAME_WIDTH: f64 = 0.35;
/// The sheet-border frame stroke width (mm) — the classic drawing frame inset `MARGIN`
/// from the sheet edge.
const BORDER_WIDTH: f64 = 0.5;
/// The hidden-edge dash length (mm) — a FIXED on/off length (equal dash and gap) so the
/// dashed pattern is a deterministic constant, never derived from anything variable.
/// Shared by every serializer (SVG `stroke-dasharray`, PDF `d`, PNG dashed Bresenham).
pub const HIDDEN_DASH_MM: f64 = 1.2;
/// Section views per row below the four-view block.
const SECTION_COLS: usize = 2;
/// The height (mm) one row of section views adds to the sheet (view slot + label + gaps).
const SECTION_ROW_H: f64 = 90.0;
/// The perpendicular spacing (mm, on the SHEET) of a section's 45° hatch lines — a fixed
/// visual pitch at any scale.
const HATCH_PITCH_MM: f64 = 1.5;
/// The hatch-line stroke width (mm) — thinner than an edge so the outline reads first.
const HATCH_WIDTH: f64 = 0.13;

/// Hatch one cut face: 45° lines (rising to the right on the sheet) at the fixed
/// [`HATCH_PITCH_MM`], clipped to the face by an EVEN-ODD scanline over its boundary
/// segments, so the face's holes stay clear. `boundary` is in SHEET coordinates (mm,
/// Y-down) and must be closed loops (outer + holes, any order/orientation).
///
/// The lines are `x + y = k·Δ` (Δ = pitch·√2) on a GLOBAL grid, so they never depend on
/// iteration order. Each boundary segment is crossed under the HALF-OPEN rule
/// `min(s) <= c < max(s)` (a scanline through a shared vertex counts once, through a
/// local extremum zero or two times — parity stays right); crossings are sorted with
/// `total_cmp` and paired. Every coordinate is quantized. Total and bounded: the sheet is
/// finite, a degenerate/non-finite boundary yields no lines.
fn hatch_face(boundary: &[FaceSegment]) -> Vec<LineP> {
    let ds = HATCH_PITCH_MM * std::f64::consts::SQRT_2;
    let mut smin = f64::INFINITY;
    let mut smax = f64::NEG_INFINITY;
    for &((x1, y1), (x2, y2)) in boundary {
        for s in [x1 + y1, x2 + y2] {
            if s.is_finite() {
                smin = smin.min(s);
                smax = smax.max(s);
            }
        }
    }
    if !(smin.is_finite() && smax.is_finite()) || smax <= smin {
        return Vec::new();
    }
    let k0 = (smin / ds).ceil() as i64;
    let k1 = (smax / ds).floor() as i64;
    // A sheet is < 1 m across, so this never binds; it only keeps a corrupt input total.
    if k1 - k0 > 100_000 {
        return Vec::new();
    }
    let q = crate::geom::quantize;
    let mut out = Vec::new();
    let mut crossings: Vec<f64> = Vec::new();
    for k in k0..=k1 {
        let c = k as f64 * ds;
        crossings.clear();
        for &((x1, y1), (x2, y2)) in boundary {
            let (s1, s2) = (x1 + y1, x2 + y2);
            if !(s1.is_finite() && s2.is_finite()) || s1 == s2 {
                continue;
            }
            let (lo, hi) = if s1 < s2 { (s1, s2) } else { (s2, s1) };
            if c < lo || c >= hi {
                continue;
            }
            let t = (c - s1) / (s2 - s1);
            let x = x1 + t * (x2 - x1);
            let y = y1 + t * (y2 - y1);
            crossings.push(x - y);
        }
        crossings.sort_by(f64::total_cmp);
        for &[u0, u1] in crossings.as_chunks::<2>().0 {
            if u1 - u0 < 1e-6 {
                continue;
            }
            // On the line x + y = c, the point with x − y = u is ((c + u)/2, (c − u)/2).
            out.push(LineP {
                x1: q((c + u0) / 2.0),
                y1: q((c - u0) / 2.0),
                x2: q((c + u1) / 2.0),
                y2: q((c - u1) / 2.0),
                width: HATCH_WIDTH,
                kind: EdgeKind::Visible,
            });
        }
    }
    out
}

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

/// The robot-grasp overlay stroke width (mm) — a touch heavier than an edge so the pick
/// annotation reads clearly over a shaded render.
const OVERLAY_WIDTH: f64 = 0.6;
/// The overlay stroke color (R, G, B) — a saturated red, distinct from the black edges /
/// shaded surfaces so the grip is unmistakable.
const OVERLAY_COLOR: [u8; 3] = [220, 20, 20];
/// The world-reference (datum-origin) marker color (R, G, B) — a strong orange, DISTINCT
/// from the red grip overlay ([`OVERLAY_COLOR`]) and from the shaded part fills, so the datum
/// point an assembly-state image is built against is unmistakable.
const REF_MARKER_COLOR: [u8; 3] = [255, 140, 0];
/// The reference-marker crosshair arm half-length (mm, on the sheet) — a touch larger than the
/// grip cross so the datum reads as a distinct annotation.
const REF_MARKER_CROSS_MM: f64 = 4.0;
/// The two-jaw gripper overlay color (R, G, B) — a strong TEAL, DISTINCT from the red grip
/// crosshair ([`OVERLAY_COLOR`]), the orange datum marker ([`REF_MARKER_COLOR`]), and the
/// shaded part fills, so the "how to grab" gripper reads unmistakably.
const GRIPPER_COLOR: [u8; 3] = [0, 168, 168];
/// The gripper overlay stroke width (mm) — matches the grip overlay so the annotation reads
/// clearly over a shaded render.
const GRIPPER_WIDTH: f64 = OVERLAY_WIDTH;
/// The gripper finger LENGTH (mm, own frame) — how far each jaw extends back along the
/// approach axis (the visible finger reach).
const GRIPPER_FINGER_LEN_MM: f64 = 12.0;
/// The gripper finger WIDTH (mm, own frame) — the thin cross-section of each rectangular jaw
/// along the close axis.
const GRIPPER_FINGER_W_MM: f64 = 2.5;
/// The jaw side CLEARANCE (mm, own frame) — the gap between the part's grasp extent and the
/// inner face of each finger, so the fingers straddle (not overlap) the part.
const GRIPPER_CLEARANCE_MM: f64 = 1.5;
/// The gripper BODY height (mm, own frame) — the thickness of the back bar joining the two
/// fingers, drawn beyond the finger tops along the approach axis.
const GRIPPER_BODY_H_MM: f64 = 3.0;
/// The grip crosshair arm half-length (mm, on the sheet).
const OVERLAY_CROSS_MM: f64 = 3.0;
/// The jaw-close arrowhead barb length + half-width (mm, on the sheet).
const OVERLAY_ARROW_LEN_MM: f64 = 2.5;
const OVERLAY_ARROW_HALF_MM: f64 = 1.4;

/// Project a 3D point in the part's own frame into a view's 2D PAGE coordinates — the SAME
/// frame the backend's HLR projector uses (`gp_Ax2(origin, dir, up × dir)`), so an overlay
/// lands exactly where the projected geometry does. page-X is along `up × dir`, page-Y is
/// along `dir × page-X` (= `up` when `up ⊥ dir`). A degenerate frame (zero-length dir or
/// `up ∥ dir`) falls back to `(0, 0)` rather than producing a NaN — total, never a panic.
fn project_to_page(view: ViewDir, p: [f64; 3]) -> (f64, f64) {
    frame_project(view.dir(), view.up(), p)
}

/// Project a 3D point into the page frame of view direction `dir` with page-up `up` —
/// the shared math behind [`project_to_page`] and the section views (the HLR projector's
/// `gp_Ax2(origin, dir, up × dir)` frame). Total: a degenerate frame yields `(0, 0)`.
fn frame_project(dir: (f64, f64, f64), up: (f64, f64, f64), p: [f64; 3]) -> (f64, f64) {
    let d = normalize3([dir.0, dir.1, dir.2]);
    let x = normalize3(cross3([up.0, up.1, up.2], d));
    let y = cross3(d, x); // unit: d ⊥ x, both unit
    (dot3(p, x), dot3(p, y))
}

fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn normalize3(a: [f64; 3]) -> [f64; 3] {
    let len = (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt();
    if len > 1e-12 {
        [a[0] / len, a[1] / len, a[2] / len]
    } else {
        [0.0, 0.0, 0.0]
    }
}

/// Push a grip crosshair (a `+`, two arms of `OVERLAY_CROSS_MM`) centered on a placed sheet
/// point `(cx, cy)`, quantized like every other coordinate.
fn push_grip_marker(out: &mut Vec<OverlayLine>, cx: f64, cy: f64) {
    let q = crate::geom::quantize;
    let a = OVERLAY_CROSS_MM;
    out.push(OverlayLine {
        x1: q(cx - a),
        y1: q(cy),
        x2: q(cx + a),
        y2: q(cy),
        width: OVERLAY_WIDTH,
        color: OVERLAY_COLOR,
    });
    out.push(OverlayLine {
        x1: q(cx),
        y1: q(cy - a),
        x2: q(cx),
        y2: q(cy + a),
        width: OVERLAY_WIDTH,
        color: OVERLAY_COLOR,
    });
}

/// Push the jaw-close SPAN — a line between the two placed jaw contacts `(ax, ay)`→`(bx, by)`
/// plus an INWARD arrowhead at each end (the jaws closing toward the grip). All-sheet-space
/// math, quantized, deterministic; a zero-length span (a span seen end-on) draws the line
/// but skips the degenerate arrowheads.
fn push_jaw_span(out: &mut Vec<OverlayLine>, ax: f64, ay: f64, bx: f64, by: f64) {
    let q = crate::geom::quantize;
    out.push(OverlayLine {
        x1: q(ax),
        y1: q(ay),
        x2: q(bx),
        y2: q(by),
        width: OVERLAY_WIDTH,
        color: OVERLAY_COLOR,
    });
    // The inward unit direction (end → the other end) in sheet space, and its perpendicular.
    let dx = bx - ax;
    let dy = by - ay;
    let len = (dx * dx + dy * dy).sqrt();
    if len <= 1e-9 {
        return;
    }
    let (ux, uy) = (dx / len, dy / len);
    let (px, py) = (-uy, ux);
    let l = OVERLAY_ARROW_LEN_MM;
    let hw = OVERLAY_ARROW_HALF_MM;
    // Arrowhead at end A points inward (+u); at end B points inward (−u). Two barbs each.
    let mut barb = |tipx: f64, tipy: f64, inx: f64, iny: f64| {
        for s in [1.0f64, -1.0] {
            out.push(OverlayLine {
                x1: q(tipx),
                y1: q(tipy),
                x2: q(tipx + inx * l + px * hw * s),
                y2: q(tipy + iny * l + py * hw * s),
                width: OVERLAY_WIDTH,
                color: OVERLAY_COLOR,
            });
        }
    };
    barb(ax, ay, ux, uy);
    barb(bx, by, -ux, -uy);
}

/// Push a world-reference (datum-origin) marker in [`REF_MARKER_COLOR`]: a crosshair (`+`) at
/// the placed origin `(ox, oy)` plus one stub line to each of the three placed `+X/+Y/+Z` axis
/// endpoints `axes` (already projected + placed by the caller, in view/sheet space). All-sheet
/// -space, quantized, deterministic — distinct from the red grip crosshair so an assembly-state
/// image plainly shows the datum every part is built against.
fn push_ref_marker(out: &mut Vec<OverlayLine>, ox: f64, oy: f64, axes: [(f64, f64); 3]) {
    let q = crate::geom::quantize;
    let a = REF_MARKER_CROSS_MM;
    out.push(OverlayLine {
        x1: q(ox - a),
        y1: q(oy),
        x2: q(ox + a),
        y2: q(oy),
        width: OVERLAY_WIDTH,
        color: REF_MARKER_COLOR,
    });
    out.push(OverlayLine {
        x1: q(ox),
        y1: q(oy - a),
        x2: q(ox),
        y2: q(oy + a),
        width: OVERLAY_WIDTH,
        color: REF_MARKER_COLOR,
    });
    // A stub out to each projected axis endpoint (a degenerate stub seen end-on collapses to a
    // point — harmless, still deterministic).
    for (ex, ey) in axes {
        out.push(OverlayLine {
            x1: q(ox),
            y1: q(oy),
            x2: q(ex),
            y2: q(ey),
            width: OVERLAY_WIDTH,
            color: REF_MARKER_COLOR,
        });
    }
}

/// The 3D edge segments (own frame, mm) of a schematic two-jaw parallel gripper straddling
/// `g`'s grasp: two rectangular finger outlines offset `±(jaw_width/2 + clearance)` along the
/// close axis — each extending `GRIPPER_FINGER_LEN_MM` back along `+approach` — plus a back-bar
/// body joining their tops. Pure (no projection/placement): the caller projects each returned
/// segment into a view. `close_axis`/`approach` are normalized defensively (a degenerate zero
/// axis collapses that direction, never a NaN). Deterministic — a fixed `Vec` of 12 segments.
fn gripper_segments_3d(g: &GripperOverlay) -> Vec<[[f64; 3]; 2]> {
    let c = normalize3(g.close_axis);
    let a = normalize3(g.approach);
    let p = g.position;
    // The fingers sit just OUTSIDE the grasp extent (half the jaw span + a side clearance).
    let half_open = g.jaw_width_mm * 0.5 + GRIPPER_CLEARANCE_MM;
    let fl = GRIPPER_FINGER_LEN_MM;
    let fw = GRIPPER_FINGER_W_MM;
    let bh = GRIPPER_BODY_H_MM;
    // A point offset `cs` along the close axis and `ac` along the approach axis from the grasp.
    let pt = |cs: f64, ac: f64| {
        [
            p[0] + c[0] * cs + a[0] * ac,
            p[1] + c[1] * cs + a[1] * ac,
            p[2] + c[2] * cs + a[2] * ac,
        ]
    };
    // The four edges of the (close, approach)-plane rectangle spanning `[c_lo,c_hi]×[a_lo,a_hi]`.
    let rect = |c_lo: f64, a_lo: f64, c_hi: f64, a_hi: f64| -> [[[f64; 3]; 2]; 4] {
        let bl = pt(c_lo, a_lo);
        let br = pt(c_hi, a_lo);
        let tr = pt(c_hi, a_hi);
        let tl = pt(c_lo, a_hi);
        [[bl, br], [br, tr], [tr, tl], [tl, bl]]
    };
    let mut segs: Vec<[[f64; 3]; 2]> = Vec::with_capacity(12);
    // Two fingers, straddling the part at ±half_open, each reaching from the grasp (0) back
    // along +approach to the finger length.
    for &s in &[-half_open, half_open] {
        segs.extend_from_slice(&rect(s - fw * 0.5, 0.0, s + fw * 0.5, fl));
    }
    // The back-bar body joins the finger tops, spanning the full outer width beyond them.
    segs.extend_from_slice(&rect(
        -half_open - fw * 0.5,
        fl,
        half_open + fw * 0.5,
        fl + bh,
    ));
    segs
}

/// Escape a string for inclusion in SVG/XML text content and double-quoted attribute
/// values. `&` is replaced FIRST (so the `&` it introduces in the other replacements is
/// not double-escaped), then `<`, `>`, `"`. Pure char math, fully deterministic — every
/// piece of DYNAMIC text written into the SVG (title-block rows, view labels, the
/// `data-view` attribute) runs through this so a `&`/`<`/`>`/`"` in a user's `emit` name
/// never produces malformed XML. Machine-generated numeric coordinates are NOT escaped.
/// Write one placed [`LineP`] as an SVG `<line>` — the single line serialization shared
/// by the view and section groups. A hidden edge gets a fixed (deterministic) dash pattern
/// in mm user units; a visible edge has no dash attribute.
fn svg_line(out: &mut String, l: &LineP) {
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

fn escape_xml(s: &str) -> String {
    s.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
        .replace('"', "&quot;")
}

/// Standard-alphabet base64 encode (RFC 4648), with `=` padding — a tiny deterministic
/// encoder (std ships none) used only to inline a shaded PNG into an SVG `data:` URI. Pure
/// byte math, no allocation churn beyond the output `String`, fully deterministic.
fn base64_encode(data: &[u8]) -> String {
    const ALPHABET: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut out = String::with_capacity(data.len().div_ceil(3) * 4);
    let (chunks, rem) = data.as_chunks::<3>();
    for c in chunks {
        let n = ((c[0] as u32) << 16) | ((c[1] as u32) << 8) | (c[2] as u32);
        out.push(ALPHABET[((n >> 18) & 0x3F) as usize] as char);
        out.push(ALPHABET[((n >> 12) & 0x3F) as usize] as char);
        out.push(ALPHABET[((n >> 6) & 0x3F) as usize] as char);
        out.push(ALPHABET[(n & 0x3F) as usize] as char);
    }
    // The final 1 or 2 leftover bytes pad with `=`.
    match rem.len() {
        1 => {
            let n = (rem[0] as u32) << 16;
            out.push(ALPHABET[((n >> 18) & 0x3F) as usize] as char);
            out.push(ALPHABET[((n >> 12) & 0x3F) as usize] as char);
            out.push('=');
            out.push('=');
        }
        2 => {
            let n = ((rem[0] as u32) << 16) | ((rem[1] as u32) << 8);
            out.push(ALPHABET[((n >> 18) & 0x3F) as usize] as char);
            out.push(ALPHABET[((n >> 12) & 0x3F) as usize] as char);
            out.push(ALPHABET[((n >> 6) & 0x3F) as usize] as char);
            out.push('=');
        }
        _ => {}
    }
    out
}

impl Drawing {
    /// Compute the deterministic sheet layout — the placement math, ONCE. The four views
    /// lay out in the standard THIRD-ANGLE arrangement (TOP directly above FRONT, RIGHT
    /// directly beside FRONT, ISO in the upper-right), under ONE shared scale maximized to
    /// FILL the drawing area; each view is CENTERED on its slot and aligned so FRONT/TOP
    /// share a center-x (vertical projection lines) and FRONT/RIGHT a center-y (horizontal
    /// projection lines). Each view's label sits directly under it; a BORDER frames the
    /// sheet; the title block stays at the bottom. Every coordinate is quantized via
    /// [`crate::geom::quantize`]; sections come back in fixed order ([`PHASE1_VIEWS`] then
    /// the title block), iterating only `Vec`s and the fixed view array (no `HashMap`), so
    /// the placement is a deterministic function of the views and the three serializers can
    /// never disagree.
    pub fn layout(&self) -> SheetLayout {
        // The drawing area above the title block (the border sits at MARGIN; the views fill
        // inside it). `area_h_views` reserves a sliver of the bottom of each row for the
        // labels-under-views, so a maximally-scaled view never overruns its own label.
        let area_x = MARGIN;
        let area_y = MARGIN;
        let area_w = SHEET_W - 2.0 * MARGIN;
        let area_h = SHEET_H - 2.0 * MARGIN - TITLE_H;
        // Two label rows (top row + bottom row), each LABEL_GAP + a line of text tall.
        let label_room = 2.0 * (LABEL_GAP + 4.0);
        let area_h_views = area_h - label_room;

        // Each view's raw 2D extent (vw, vh) at scale 1, NaN-safe (empty → 0). Computed in
        // fixed PHASE1_VIEWS order; the helper folds with strict compares, never unwrap.
        let extent = |dir: ViewDir| -> (f64, f64) {
            self.views
                .iter()
                .find(|v| v.dir == dir)
                .and_then(|v| view_bbox(&v.segments))
                .map(|(min_x, min_y, max_x, max_y)| {
                    let w = max_x - min_x;
                    let h = max_y - min_y;
                    (
                        if w.is_finite() && w > 0.0 { w } else { 0.0 },
                        if h.is_finite() && h > 0.0 { h } else { 0.0 },
                    )
                })
                .unwrap_or((0.0, 0.0))
        };
        let (front_w, front_h) = extent(ViewDir::Front);
        let (top_w, top_h) = extent(ViewDir::Top);
        let (right_w, right_h) = extent(ViewDir::Right);
        let (iso_w, iso_h) = extent(ViewDir::Iso);

        // The aligned block's column widths and row heights (raw, at scale 1). Left column
        // = FRONT over TOP (share center-x); right column = RIGHT under ISO. Top row = TOP
        // / ISO; bottom row = FRONT / RIGHT. `max` keeps both members of a column/row
        // inside it.
        let max2 = |a: f64, b: f64| -> f64 {
            if a > b {
                a
            } else {
                b
            }
        };
        let left_col_w = max2(front_w, top_w);
        let right_col_w = max2(right_w, iso_w);
        let top_row_h = max2(top_h, iso_h);
        let bot_row_h = max2(front_h, right_h);

        // ONE shared scale, maximized to FILL the area. The block needs
        // (left_col_w + right_col_w) wide + GAP and (top_row_h + bot_row_h) tall + GAP, so
        // pick the scale that just fits both, times FILL. Denominators are quantized (no
        // trailing-bit noise); a degenerate / non-finite block falls back to scale 1 —
        // never a divide-by-zero or NaN.
        let block_raw_w = crate::geom::quantize(left_col_w + right_col_w);
        let block_raw_h = crate::geom::quantize(top_row_h + bot_row_h);
        let scale = {
            let avail_w = area_w - GAP;
            let avail_h = area_h_views - GAP;
            let s_w = if block_raw_w > 0.0 && avail_w.is_finite() && avail_w > 0.0 {
                avail_w / block_raw_w
            } else {
                f64::INFINITY
            };
            let s_h = if block_raw_h > 0.0 && avail_h.is_finite() && avail_h > 0.0 {
                avail_h / block_raw_h
            } else {
                f64::INFINITY
            };
            let s = FILL * if s_w < s_h { s_w } else { s_h };
            if s.is_finite() && s > 0.0 {
                s
            } else {
                1.0
            }
        };
        let scale = crate::geom::quantize(scale);

        // The assembled block size at the final scale, then CENTER it in the area.
        let block_w = (left_col_w + right_col_w) * scale + GAP;
        let block_h = (top_row_h + bot_row_h) * scale + GAP;
        let block_x = area_x + (area_w - block_w) / 2.0;
        let block_y = area_y + (area_h_views - block_h) / 2.0;

        // The slot CENTERS (the point each view is centered on). Columns: left column holds
        // FRONT/TOP, right column holds RIGHT/ISO. Rows: top row holds TOP/ISO, bottom row
        // holds FRONT/RIGHT. FRONT & TOP therefore share `left_cx`; FRONT & RIGHT share
        // `bot_cy` — exactly the third-angle alignment.
        let left_cx = block_x + left_col_w * scale / 2.0;
        let right_cx = block_x + left_col_w * scale + GAP + right_col_w * scale / 2.0;
        let top_cy = block_y + top_row_h * scale / 2.0;
        let bot_cy = block_y + top_row_h * scale + GAP + bot_row_h * scale / 2.0;
        let slot_center = |dir: ViewDir| -> (f64, f64) {
            match dir {
                ViewDir::Front => (left_cx, bot_cy),  // anchor (lower-left)
                ViewDir::Top => (left_cx, top_cy),    // directly ABOVE front (shared cx)
                ViewDir::Right => (right_cx, bot_cy), // directly RIGHT of front (shared cy)
                ViewDir::Iso => (right_cx, top_cy),   // upper-right spare slot
            }
        };

        let mut sections: Vec<LayoutSection> = Vec::with_capacity(PHASE1_VIEWS.len() + 1);

        // One View section per PHASE1_VIEWS entry, in fixed order; segments are already
        // canonical-ordered by the backend.
        for &dir in &PHASE1_VIEWS {
            let Some(view) = self.views.iter().find(|v| v.dir == dir) else {
                continue;
            };
            let (cx, cy) = slot_center(dir);
            let mut lines: Vec<LineP> = Vec::with_capacity(view.segments.len());

            // Place the view's geometry CENTERED on its slot center: scale it about the
            // view's own bbox center, flip Y (sheet Y grows downward, drawing Y grows
            // upward). A view smaller than its slot is centered, not corner-stuck; an empty
            // view has no bbox — just its label.
            //
            // Track the PLACED bbox (min/max x & y) so the label can sit centered under the
            // view's actual extent AND the shaded raster knows where to go.
            let mut placed_bbox: Option<(f64, f64, f64, f64)> = None;
            // Robot-grasp overlay lines for THIS view (empty for an un-annotated drawing or
            // a view with no placed geometry) — populated inside the placement block below so
            // it reuses the SAME `place` transform as the segments.
            let mut overlay: Vec<OverlayLine> = Vec::new();
            if let Some((min_x, min_y, max_x, max_y)) = view_bbox(&view.segments) {
                let view_cx = (min_x + max_x) / 2.0;
                let view_cy = (min_y + max_y) / 2.0;
                let place = |x: f64, y: f64| -> (f64, f64) {
                    let px = cx + (x - view_cx) * scale;
                    // Flip Y about the view center so the part is upright (sheet Y grows
                    // downward, drawing Y grows upward).
                    let py = cy - (y - view_cy) * scale;
                    (crate::geom::quantize(px), crate::geom::quantize(py))
                };
                let mut grow = |x: f64, y: f64| {
                    placed_bbox = Some(match placed_bbox {
                        None => (x, y, x, y),
                        Some((lx, ly, hx, hy)) => (
                            if x < lx { x } else { lx },
                            if y < ly { y } else { ly },
                            if x > hx { x } else { hx },
                            if y > hy { y } else { hy },
                        ),
                    });
                };
                for s in &view.segments {
                    let (x1, y1) = place(s.a.0, s.a.1);
                    let (x2, y2) = place(s.b.0, s.b.1);
                    grow(x1, y1);
                    grow(x2, y2);
                    // Carry the segment's visibility through to the line so the serializer
                    // draws hidden edges dashed; visible edges solid.
                    lines.push(LineP {
                        x1,
                        y1,
                        x2,
                        y2,
                        width: EDGE_WIDTH,
                        kind: s.kind,
                    });
                }

                // Project each robot-grasp overlay into THIS view (the same HLR page frame as
                // the segments) then place it, so the crosshair + jaw-close arrows land
                // consistently across the four views. `place` maps a 2D page point to the
                // sheet exactly as the segments were mapped.
                for ov in &self.overlays {
                    let (gx, gy) = project_to_page(dir, ov.position);
                    let (mcx, mcy) = place(gx, gy);
                    push_grip_marker(&mut overlay, mcx, mcy);
                    // The two jaw contacts: position ± close_axis · half_len, own frame.
                    let half = ov.half_len_mm;
                    let e0 = [
                        ov.position[0] - ov.close_axis[0] * half,
                        ov.position[1] - ov.close_axis[1] * half,
                        ov.position[2] - ov.close_axis[2] * half,
                    ];
                    let e1 = [
                        ov.position[0] + ov.close_axis[0] * half,
                        ov.position[1] + ov.close_axis[1] * half,
                        ov.position[2] + ov.close_axis[2] * half,
                    ];
                    let (p0x, p0y) = project_to_page(dir, e0);
                    let (p1x, p1y) = project_to_page(dir, e1);
                    let (a0x, a0y) = place(p0x, p0y);
                    let (a1x, a1y) = place(p1x, p1y);
                    push_jaw_span(&mut overlay, a0x, a0y, a1x, a1y);
                }

                // Project each world-reference (datum-origin) marker into THIS view (the same
                // HLR page frame as the segments) then place it, so the datum crosshair + its
                // +X/+Y/+Z axis stubs land consistently across the four views, in their own
                // distinct color.
                for rm in &self.reference_markers {
                    let (ogx, ogy) = project_to_page(dir, rm.position);
                    let (ox, oy) = place(ogx, ogy);
                    let len = rm.axis_len_mm;
                    let mut axes = [(0.0, 0.0); 3];
                    for (k, ep) in axes.iter_mut().enumerate() {
                        let mut end = rm.position;
                        end[k] += len;
                        let (egx, egy) = project_to_page(dir, end);
                        *ep = place(egx, egy);
                    }
                    push_ref_marker(&mut overlay, ox, oy, axes);
                }

                // Project each two-jaw gripper into THIS view (the same HLR page frame as the
                // segments) then place it, so the finger outlines + back-bar body land
                // consistently across the four views, in their own distinct color.
                for gr in &self.grippers {
                    for seg in gripper_segments_3d(gr) {
                        let (g0x, g0y) = project_to_page(dir, seg[0]);
                        let (g1x, g1y) = project_to_page(dir, seg[1]);
                        let (a0x, a0y) = place(g0x, g0y);
                        let (a1x, a1y) = place(g1x, g1y);
                        overlay.push(OverlayLine {
                            x1: a0x,
                            y1: a0y,
                            x2: a1x,
                            y2: a1y,
                            width: GRIPPER_WIDTH,
                            color: GRIPPER_COLOR,
                        });
                    }
                }
            }

            // The placed sheet rect (mm, top-left origin, Y-down) of this view — where the
            // shaded raster goes. Derived from the placed line bbox; `None` for an empty
            // view. Quantized like every other coordinate so the layout stays deterministic.
            let placed = placed_bbox.map(|(lx, ly, hx, hy)| {
                (
                    crate::geom::quantize(lx),
                    crate::geom::quantize(ly),
                    crate::geom::quantize(hx - lx),
                    crate::geom::quantize(hy - ly),
                )
            });

            // The view label, centered horizontally on the view's PLACED bbox center-x,
            // just BELOW its placed bottom (LABEL_GAP). An empty view has no placed bbox →
            // fall back to the slot center so the label still sits in the slot. The mono
            // label is approx-centered by shifting the left-baseline anchor left by half
            // its rendered width (`chars * 0.6 * size`) — deterministic, no measurement.
            let label = dir.label();
            let label_size = 3.0_f64;
            let (label_cx, label_bottom) = match placed_bbox {
                Some((lx, _ly, hx, hy)) => ((lx + hx) / 2.0, hy),
                None => (cx, cy),
            };
            let half_text = 0.5 * label.chars().count() as f64 * 0.6 * label_size;
            let lx = crate::geom::quantize(label_cx - half_text);
            let ly = crate::geom::quantize(label_bottom + LABEL_GAP + label_size);
            let texts = vec![TextP {
                x: lx,
                y: ly,
                size: label_size,
                content: label.to_string(),
            }];

            sections.push(LayoutSection {
                kind: SectionKind::View(dir),
                // Carry the view's shaded raster (if any) + its placed rect so the
                // serializers can blit/embed it. `None` on the wireframe path.
                shaded: view.shaded.clone(),
                placed,
                lines,
                rects: Vec::new(),
                texts,
                overlay,
            });
        }

        // SECTION views (`--section`) sit in rows BETWEEN the four-view block and the title
        // block; the sheet grows taller by their rows. With no sections the sheet height is
        // exactly SHEET_H and nothing below changes (byte-identical default output).
        let sheet_h = if self.sections.is_empty() {
            SHEET_H
        } else {
            let (placed_sections, rows) = self.layout_sections(scale);
            sections.extend(placed_sections);
            SHEET_H + rows as f64 * SECTION_ROW_H
        };

        // The title block: a framed strip across the bottom of the sheet.
        let tb_y = sheet_h - MARGIN - TITLE_H;
        let tb_x = MARGIN;
        let tb_w = SHEET_W - 2.0 * MARGIN;
        let frame = RectP {
            x: crate::geom::quantize(tb_x),
            y: crate::geom::quantize(tb_y),
            w: crate::geom::quantize(tb_w),
            h: TITLE_H,
            width: FRAME_WIDTH,
        };
        // The sheet BORDER: a classic drawing frame inset MARGIN from the sheet edge,
        // wrapping the whole drawing (views + title block). It is a RectP like the
        // title-block frame, so every serializer already draws it.
        let border = RectP {
            x: crate::geom::quantize(MARGIN),
            y: crate::geom::quantize(MARGIN),
            w: crate::geom::quantize(SHEET_W - 2.0 * MARGIN),
            h: crate::geom::quantize(sheet_h - 2.0 * MARGIN),
            width: BORDER_WIDTH,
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
            TextP {
                x: tx,
                y: row(0.0),
                size: 3.5,
                content: self.title.clone(),
            },
            TextP {
                x: tx,
                y: row(1.0),
                size: 3.0,
                content: format!("overall: {dims}"),
            },
            TextP {
                x: tx,
                y: row(2.0),
                size: 3.0,
                // The projection method is part of the sheet (ISO 5456-2): the views are
                // laid out and seen third-angle (see `ViewDir`).
                content: format!(
                    "scale: {}:1   units: {}   3rd-angle projection",
                    format_value(scale),
                    self.units
                ),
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
            shaded: None,
            placed: None,
            lines: Vec::new(),
            // The sheet border first (outermost frame), then the title-block strip frame.
            rects: vec![border, frame],
            texts,
            overlay: Vec::new(),
        });

        SheetLayout {
            sheet_w: SHEET_W,
            sheet_h,
            scale,
            sections,
        }
    }

    /// Place the SECTION views (`datum draw --section`) in rows of [`SECTION_COLS`] below
    /// the four-view block, returning their layout sections (in request order) and the
    /// number of rows used. One shared section scale — the main view `main_scale` unless a
    /// section would not fit its slot, then the largest that fits them all (the label then
    /// names it) — so sections compare directly with the standard views. Each cut face is
    /// hatched by [`hatch_face`] in SHEET coordinates (a constant visual pitch at any scale).
    fn layout_sections(&self, main_scale: f64) -> (Vec<LayoutSection>, usize) {
        let n = self.sections.len();
        let cols = n.clamp(1, SECTION_COLS);
        let rows = n.div_ceil(SECTION_COLS);
        let area_x = MARGIN;
        let area_w = SHEET_W - 2.0 * MARGIN;
        // The band starts where the four-view area ends (its labels included).
        let band_y = SHEET_H - MARGIN - TITLE_H;
        let slot_w = (area_w - GAP * (cols as f64 - 1.0)) / cols as f64;
        let label_room = LABEL_GAP + 4.0;
        let slot_h = SECTION_ROW_H - GAP - label_room;

        // Each section's raw extent: its visible edges AND its cut-face boundaries.
        let raw_bbox = |sec: &ProjectedSection| -> Option<(f64, f64, f64, f64)> {
            let mut all: Vec<Segment2D> = sec.segments.clone();
            for face in &sec.faces {
                for &(a, b) in face {
                    all.push(Segment2D {
                        a,
                        b,
                        kind: EdgeKind::Visible,
                    });
                }
            }
            view_bbox(&all)
        };
        let mut sec_scale = main_scale;
        for sec in &self.sections {
            if let Some((lx, ly, hx, hy)) = raw_bbox(sec) {
                let (w, h) = (hx - lx, hy - ly);
                if w.is_finite() && w > 0.0 {
                    let s = FILL * slot_w / w;
                    if s < sec_scale {
                        sec_scale = s;
                    }
                }
                if h.is_finite() && h > 0.0 {
                    let s = FILL * slot_h / h;
                    if s < sec_scale {
                        sec_scale = s;
                    }
                }
            }
        }
        let sec_scale = crate::geom::quantize(sec_scale);
        let sec_scale = if sec_scale.is_finite() && sec_scale > 0.0 {
            sec_scale
        } else {
            main_scale
        };

        let mut out = Vec::with_capacity(n);
        for (k, sec) in self.sections.iter().enumerate() {
            let (r, c) = (k / cols, k % cols);
            let cx = area_x + c as f64 * (slot_w + GAP) + slot_w / 2.0;
            let cy = band_y + r as f64 * SECTION_ROW_H + GAP / 2.0 + slot_h / 2.0;
            let mut lines: Vec<LineP> = Vec::new();
            let mut placed_bbox: Option<(f64, f64, f64, f64)> = None;
            if let Some((min_x, min_y, max_x, max_y)) = raw_bbox(sec) {
                let (vcx, vcy) = ((min_x + max_x) / 2.0, (min_y + max_y) / 2.0);
                let place = |x: f64, y: f64| -> (f64, f64) {
                    (
                        crate::geom::quantize(cx + (x - vcx) * sec_scale),
                        crate::geom::quantize(cy - (y - vcy) * sec_scale),
                    )
                };
                let mut grow = |x: f64, y: f64| {
                    placed_bbox = Some(match placed_bbox {
                        None => (x, y, x, y),
                        Some((lx, ly, hx, hy)) => (
                            if x < lx { x } else { lx },
                            if y < ly { y } else { ly },
                            if x > hx { x } else { hx },
                            if y > hy { y } else { hy },
                        ),
                    });
                };
                for s in &sec.segments {
                    let (x1, y1) = place(s.a.0, s.a.1);
                    let (x2, y2) = place(s.b.0, s.b.1);
                    grow(x1, y1);
                    grow(x2, y2);
                    lines.push(LineP {
                        x1,
                        y1,
                        x2,
                        y2,
                        width: EDGE_WIDTH,
                        kind: EdgeKind::Visible,
                    });
                }
                let mut hatch: Vec<LineP> = Vec::new();
                for face in &sec.faces {
                    let placed_face: Vec<FaceSegment> = face
                        .iter()
                        .map(|&(a, b)| {
                            let pa = place(a.0, a.1);
                            let pb = place(b.0, b.1);
                            grow(pa.0, pa.1);
                            grow(pb.0, pb.1);
                            (pa, pb)
                        })
                        .collect();
                    // Outline the cut face with the SAME polyline the hatch is clipped to,
                    // so a large arc's hatch never pokes past (or stops short of) the drawn
                    // edge — the HLR outline tessellates curves more coarsely.
                    for &((x1, y1), (x2, y2)) in &placed_face {
                        if (x1, y1) != (x2, y2) {
                            lines.push(LineP {
                                x1,
                                y1,
                                x2,
                                y2,
                                width: EDGE_WIDTH,
                                kind: EdgeKind::Visible,
                            });
                        }
                    }
                    hatch.extend(hatch_face(&placed_face));
                }
                // One canonical outline: orient each edge a <= b, sort, drop the duplicates
                // a straight cut-face edge and its HLR projection produce.
                for l in &mut lines {
                    if (l.x2, l.y2) < (l.x1, l.y1) {
                        std::mem::swap(&mut l.x1, &mut l.x2);
                        std::mem::swap(&mut l.y1, &mut l.y2);
                    }
                }
                lines.sort_by(|a, b| {
                    a.x1.total_cmp(&b.x1)
                        .then(a.y1.total_cmp(&b.y1))
                        .then(a.x2.total_cmp(&b.x2))
                        .then(a.y2.total_cmp(&b.y2))
                });
                lines.dedup();
                // One canonical order for the hatch (faces may arrive in any kernel order).
                hatch.sort_by(|a, b| {
                    a.x1.total_cmp(&b.x1)
                        .then(a.y1.total_cmp(&b.y1))
                        .then(a.x2.total_cmp(&b.x2))
                        .then(a.y2.total_cmp(&b.y2))
                });
                hatch.dedup();
                lines.extend(hatch);
            }
            let placed = placed_bbox.map(|(lx, ly, hx, hy)| {
                (
                    crate::geom::quantize(lx),
                    crate::geom::quantize(ly),
                    crate::geom::quantize(hx - lx),
                    crate::geom::quantize(hy - ly),
                )
            });
            // The section's identity (`SectionKind`, SVG `data-section`) stays the
            // REQUESTED plane; the drawn text also says where a nudged plane was cut.
            let label = sec.spec.label();
            let text = if sec_scale < main_scale {
                format!("{}  (scale {}:1)", sec.label(), format_value(sec_scale))
            } else {
                sec.label()
            };
            let label_size = 3.0_f64;
            let (label_cx, label_bottom) = match placed_bbox {
                Some((lx, _ly, hx, hy)) => ((lx + hx) / 2.0, hy),
                None => (cx, cy),
            };
            let half_text = 0.5 * text.chars().count() as f64 * 0.6 * label_size;
            let tx = crate::geom::quantize(label_cx - half_text);
            let ty = crate::geom::quantize(label_bottom + LABEL_GAP + label_size);
            out.push(LayoutSection {
                kind: SectionKind::Section(label),
                shaded: None,
                placed,
                lines,
                rects: Vec::new(),
                texts: vec![TextP {
                    x: tx,
                    y: ty,
                    size: label_size,
                    content: text,
                }],
                overlay: Vec::new(),
            });
        }
        (out, rows)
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
                    let _ = writeln!(out, r#"  <g data-view="{}">"#, escape_xml(dir.label()));
                    // SHADED mode (M11 `--color`): a view with a raster embeds it as a
                    // base64 PNG `<image>` at its placed rect — INSTEAD of the wireframe
                    // lines (the raster already carries shaded surfaces + black edges). The
                    // no-color path has no raster, so the lines below render as today.
                    if let (Some(raster), Some((px, py, pw, ph))) =
                        (&section.shaded, section.placed)
                    {
                        let png = crate::draw_png::encode_rgb_png(raster.w, raster.h, &raster.rgb);
                        let b64 = base64_encode(&png);
                        let _ = writeln!(
                            out,
                            r#"    <image x="{}" y="{}" width="{}" height="{}" href="data:image/png;base64,{}"/>"#,
                            format_value(px),
                            format_value(py),
                            format_value(pw),
                            format_value(ph),
                            b64,
                        );
                    } else {
                        for l in &section.lines {
                            svg_line(&mut out, l);
                        }
                    }
                    for t in &section.texts {
                        let _ = writeln!(
                            out,
                            r#"    <text x="{}" y="{}" font-family="monospace" font-size="{}">{}</text>"#,
                            format_value(t.x),
                            format_value(t.y),
                            format_value(t.size),
                            escape_xml(&t.content),
                        );
                    }
                    // Robot-grasp overlay lines, drawn ON TOP in their own color (the
                    // shaded/wireframe path already ran above). None on a non-robot-plan sheet.
                    for o in &section.overlay {
                        let _ = writeln!(
                            out,
                            r#"    <line x1="{}" y1="{}" x2="{}" y2="{}" stroke="rgb({},{},{})" stroke-width="{}"/>"#,
                            format_value(o.x1),
                            format_value(o.y1),
                            format_value(o.x2),
                            format_value(o.y2),
                            o.color[0],
                            o.color[1],
                            o.color[2],
                            format_value(o.width),
                        );
                    }
                    let _ = writeln!(out, "  </g>");
                }
                SectionKind::Section(label) => {
                    // A section view: its visible edges + 45° hatch lines (all plain
                    // `<line>`s, no raster — sections are line views even on a `--color`
                    // sheet) and its label.
                    let _ = writeln!(out, r#"  <g data-section="{}">"#, escape_xml(label));
                    for l in &section.lines {
                        svg_line(&mut out, l);
                    }
                    for t in &section.texts {
                        let _ = writeln!(
                            out,
                            r#"    <text x="{}" y="{}" font-family="monospace" font-size="{}">{}</text>"#,
                            format_value(t.x),
                            format_value(t.y),
                            format_value(t.size),
                            escape_xml(&t.content),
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
                            escape_xml(&t.content),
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
        /// `true` ⇒ `render_shaded` returns a known FIXED RGB buffer of the requested size
        /// (the recognizable mock pattern); `false` ⇒ it returns an `Err` (the no-render
        /// path). Used by the `--color` (shaded) tests. The render is a deterministic
        /// function of `(w, hgt)`, so the renderer logic is tested deterministically.
        render: bool,
    }

    /// The single mock-render fill color (so a sheet pixel can be checked against it).
    const MOCK_RENDER_RGB: (u8, u8, u8) = (0x11, 0x88, 0xCC);

    impl MockBackend {
        fn new(per_view: Vec<GeometryResult<Vec<Segment2D>>>, extent: Option<f64>) -> Self {
            MockBackend {
                per_view,
                next: 0,
                extent,
                render: false,
            }
        }

        /// Build a mock whose `render_shaded` returns a known solid-color RGB buffer of the
        /// requested size (the shaded-mode tests).
        fn with_render(per_view: Vec<GeometryResult<Vec<Segment2D>>>, extent: Option<f64>) -> Self {
            MockBackend {
                per_view,
                next: 0,
                extent,
                render: true,
            }
        }
    }

    impl GeometryBackend for MockBackend {
        fn cylinder(&mut self, _d: f64, _h: f64) -> GeometryResult<Handle> {
            Ok(Handle(0))
        }
        fn cone(&mut self, _base: f64, _top: f64, _h: f64) -> GeometryResult<Handle> {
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
        // The drawing's `overall` reads the (tight) box: a cube of side `extent` at the
        // origin, or unmeasurable.
        fn measure_bbox(&mut self, _h: Handle) -> GeometryResult<crate::geom::BBox> {
            match self.extent {
                Some(e) => Ok(crate::geom::BBox {
                    min: [0.0; 3],
                    max: [e; 3],
                }),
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
        // The up vector is ignored by the mock (it returns fixed data); the signature is
        // threaded only so it matches the trait.
        #[allow(clippy::too_many_arguments)]
        fn project_hlr(
            &mut self,
            _h: Handle,
            _dx: f64,
            _dy: f64,
            _dz: f64,
            _ux: f64,
            _uy: f64,
            _uz: f64,
        ) -> GeometryResult<Vec<Segment2D>> {
            let i = self.next;
            self.next += 1;
            self.per_view
                .get(i)
                .cloned()
                .unwrap_or_else(|| Ok(Vec::new()))
        }
        // The shaded-render primitive (M11 `--color`): return a known FIXED solid-color RGB
        // buffer of the requested size, or an Err when rendering is off (the no-render
        // path). The direction/up vectors are ignored by the mock; the signature is
        // threaded to match the trait. Because the bytes are a deterministic function of
        // (w, hgt), the renderer logic is tested deterministically.
        #[allow(clippy::too_many_arguments)]
        fn render_shaded(
            &mut self,
            _h: Handle,
            _dx: f64,
            _dy: f64,
            _dz: f64,
            _ux: f64,
            _uy: f64,
            _uz: f64,
            w: u32,
            hgt: u32,
        ) -> GeometryResult<Vec<u8>> {
            if !self.render {
                return Err(GeometryError::new("mock: rendering disabled"));
            }
            let (r, g, b) = MOCK_RENDER_RGB;
            Ok([r, g, b].repeat((w as usize) * (hgt as usize)))
        }
    }

    /// Decode an RGB PNG (color_type 2) rendered by `draw_png` back to `(w, h, pixels)`
    /// where `pixels[(y*w+x)*3 + c]` is channel `c` (test-only). Walks the stored-DEFLATE
    /// blocks the encoder emits and strips each row's leading filter byte.
    fn decode_rgb_png(png: &[u8]) -> (usize, usize, Vec<u8>) {
        // IHDR data starts at byte 16 (sig 8 + len 4 + type 4); width/height are BE u32s.
        let be = |b: &[u8]| {
            ((b[0] as usize) << 24)
                | ((b[1] as usize) << 16)
                | ((b[2] as usize) << 8)
                | b[3] as usize
        };
        let w = be(&png[16..20]);
        let h = be(&png[20..24]);
        // Walk chunks for the IDAT.
        let mut i = 8usize;
        let mut idat: Vec<u8> = Vec::new();
        while i + 8 <= png.len() {
            let len = be(&png[i..i + 4]);
            let kind = &png[i + 4..i + 8];
            if kind == b"IDAT" {
                idat.extend_from_slice(&png[i + 8..i + 8 + len]);
            }
            i = i + 8 + len + 4;
        }
        // Strip the 2-byte zlib header + 4-byte Adler trailer, walk stored blocks.
        let body = &idat[2..idat.len() - 4];
        let mut p = 0usize;
        let mut filtered = Vec::new();
        loop {
            let bfinal = body[p] & 1 == 1;
            let len = u16::from_le_bytes([body[p + 1], body[p + 2]]) as usize;
            p += 5;
            filtered.extend_from_slice(&body[p..p + len]);
            p += len;
            if bfinal {
                break;
            }
        }
        let row_bytes = w * 3;
        let mut pixels = Vec::with_capacity(row_bytes * h);
        for row in 0..h {
            let start = row * (1 + row_bytes) + 1;
            pixels.extend_from_slice(&filtered[start..start + row_bytes]);
        }
        (w, h, pixels)
    }

    /// A simple closed square of VISIBLE edges — a few segments with a known 20mm extent
    /// so the rendered SVG / overall dims are checkable.
    fn square_segments(side: f64) -> Vec<Segment2D> {
        vec![
            Segment2D {
                a: (0.0, 0.0),
                b: (side, 0.0),
                kind: EdgeKind::Visible,
            },
            Segment2D {
                a: (side, 0.0),
                b: (side, side),
                kind: EdgeKind::Visible,
            },
            Segment2D {
                a: (side, side),
                b: (0.0, side),
                kind: EdgeKind::Visible,
            },
            Segment2D {
                a: (0.0, side),
                b: (0.0, 0.0),
                kind: EdgeKind::Visible,
            },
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
            assert!(
                svg.contains(dir.label()),
                "view label {} present",
                dir.label()
            );
        }
    }

    #[test]
    fn render_is_byte_identical_across_runs() {
        // Determinism: rendering the SAME drawing twice yields byte-identical SVG (the
        // bom.rs render byte-identity discipline, applied to the drawing writer).
        let segs = square_segments(20.0);
        let per_view = vec![
            Ok(segs.clone()),
            Ok(segs.clone()),
            Ok(segs.clone()),
            Ok(segs),
        ];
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
        assert!(warnings
            .iter()
            .all(|w| w.contains("could not be projected")));
        // It still renders a valid sheet (no E0470).
        let svg = drawing.render_svg();
        assert!(svg.contains("<svg") && svg.contains("<line"));
    }

    #[test]
    fn overall_none_renders_an_em_dash_never_a_number() {
        // bounding_extent errors ⇒ overall=None ⇒ the title block shows "—".
        let per_view = vec![
            Ok(square_segments(5.0)),
            Ok(Vec::new()),
            Ok(Vec::new()),
            Ok(Vec::new()),
        ];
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
        assert!(
            svg.contains("overall: —"),
            "unmeasurable dims render an em-dash"
        );
    }

    #[test]
    fn layout_has_four_view_sections_and_a_title_block_with_dims() {
        // A known mock Drawing yields the fixed-order layout: one section per
        // PHASE1_VIEWS view (4) then the title block (1), and the title block carries
        // the overall-dims text row.
        let segs = square_segments(20.0);
        let per_view = vec![
            Ok(segs.clone()),
            Ok(segs.clone()),
            Ok(segs.clone()),
            Ok(segs),
        ];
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
            assert!(
                !sec.lines.is_empty(),
                "view {} has placed edges",
                dir.label()
            );
        }
        // The last is the title block: the sheet border + the title-block strip frame +
        // the dims text row.
        let tb = &layout.sections[4];
        assert_eq!(tb.kind, SectionKind::TitleBlock);
        assert_eq!(
            tb.rects.len(),
            2,
            "the sheet border + the title-block frame"
        );
        assert!(
            tb.texts.iter().any(|t| t.content.contains("overall: 20")),
            "the title block carries the dims text",
        );
    }

    /// A square whose four edges are HIDDEN (an occluded feature) — to exercise the
    /// dashed render path end-to-end.
    fn hidden_square_segments(side: f64) -> Vec<Segment2D> {
        vec![
            Segment2D {
                a: (0.0, 0.0),
                b: (side, 0.0),
                kind: EdgeKind::Hidden,
            },
            Segment2D {
                a: (side, 0.0),
                b: (side, side),
                kind: EdgeKind::Hidden,
            },
            Segment2D {
                a: (side, side),
                b: (0.0, side),
                kind: EdgeKind::Hidden,
            },
            Segment2D {
                a: (0.0, side),
                b: (0.0, 0.0),
                kind: EdgeKind::Hidden,
            },
        ]
    }

    #[test]
    fn layout_carries_segment_kind_into_line_kind() {
        // A view whose first edge is Visible and whose second is Hidden must produce a
        // layout where the matching LineP carries the SAME kind — the layout is the single
        // source the three serializers read, so kind must round-trip through it.
        let segs = vec![
            Segment2D {
                a: (0.0, 0.0),
                b: (20.0, 0.0),
                kind: EdgeKind::Visible,
            },
            Segment2D {
                a: (0.0, 5.0),
                b: (20.0, 5.0),
                kind: EdgeKind::Hidden,
            },
        ];
        let per_view = vec![
            Ok(segs.clone()),
            Ok(Vec::new()),
            Ok(Vec::new()),
            Ok(Vec::new()),
        ];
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
        let per_view = vec![
            Ok(segs.clone()),
            Ok(segs.clone()),
            Ok(segs.clone()),
            Ok(segs),
        ];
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
        let per_view = vec![
            Ok(segs.clone()),
            Ok(segs.clone()),
            Ok(segs.clone()),
            Ok(segs),
        ];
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

    #[test]
    fn project_drawing_with_shaded_builds_rasters_and_placed_rects() {
        // The `--color` happy path: a mock whose render_shaded returns a known buffer ⇒
        // every view carries a shaded raster + a placed rect, and the layout's view sections
        // carry the raster + placed.
        let segs = square_segments(20.0);
        let per_view = vec![
            Ok(segs.clone()),
            Ok(segs.clone()),
            Ok(segs.clone()),
            Ok(segs),
        ];
        let mut backend = MockBackend::with_render(per_view, Some(20.0));
        let (drawing, _w) = project_drawing_with(
            &mut backend,
            Handle(0),
            "shaded".to_string(),
            "0.7.3.0".to_string(),
            true,
        )
        .expect("projection succeeds");

        // Every view carries a shaded raster of its slot's pixel size (w*h*3 bytes).
        assert!(
            drawing.views.iter().all(|v| {
                v.shaded
                    .as_ref()
                    .is_some_and(|r| r.rgb.len() == (r.w as usize) * (r.h as usize) * 3 && r.w > 0)
            }),
            "each view has a correctly-sized shaded raster",
        );

        let layout = drawing.layout();
        // The view sections carry the raster + placed rect (the title block does not).
        let shaded_views = layout
            .sections
            .iter()
            .filter(|s| matches!(s.kind, SectionKind::View(_)))
            .filter(|s| s.shaded.is_some() && s.placed.is_some())
            .count();
        assert!(
            shaded_views > 0,
            "the view sections carry the shaded raster + placed rect"
        );
        // The title block never carries a raster.
        let tb = layout.sections.last().unwrap();
        assert_eq!(tb.kind, SectionKind::TitleBlock);
        assert!(tb.shaded.is_none(), "the title block carries no raster");
    }

    #[test]
    fn project_drawing_with_false_leaves_shaded_none() {
        // `shaded = false` (the default project_drawing path) ⇒ no render_shaded call ⇒
        // every view's shaded is None ⇒ no raster in the layout (wireframe-only, unchanged).
        let segs = square_segments(20.0);
        let per_view = vec![
            Ok(segs.clone()),
            Ok(segs.clone()),
            Ok(segs.clone()),
            Ok(segs),
        ];
        // Even though the mock COULD render, shaded=false must not call it.
        let mut backend = MockBackend::with_render(per_view, Some(20.0));
        let (drawing, _w) = project_drawing_with(
            &mut backend,
            Handle(0),
            "plain".to_string(),
            "0.7.3.0".to_string(),
            false,
        )
        .expect("projection succeeds");
        assert!(
            drawing.views.iter().all(|v| v.shaded.is_none()),
            "no raster when shaded=false"
        );
        let layout = drawing.layout();
        assert!(
            layout.sections.iter().all(|s| s.shaded.is_none()),
            "no raster anywhere when colors are off",
        );
    }

    #[test]
    fn shaded_all_views_fail_is_the_e0471_hard_error() {
        // `--color` requested but render_shaded ALWAYS errs (no kernel/GL): not one view
        // produces a raster ⇒ the hard error E0471, never a grayscale line drawing claiming
        // success (the no-silent-failure invariant). The message carries the first
        // shaded-render warning so the user sees WHY.
        let segs = square_segments(20.0);
        let per_view = vec![
            Ok(segs.clone()),
            Ok(segs.clone()),
            Ok(segs.clone()),
            Ok(segs),
        ];
        // `new` ⇒ render disabled ⇒ render_shaded is always Err, while project_hlr succeeds.
        let mut backend = MockBackend::new(per_view, Some(20.0));
        let err = project_drawing_with(
            &mut backend,
            Handle(0),
            "no-gl".to_string(),
            "0.7.3.0".to_string(),
            true,
        )
        .expect_err("an all-shaded-fail --color render is a hard error");
        assert_eq!(err.code.as_deref(), Some("E0471"));
        assert!(
            err.message.contains("could not be shaded-rendered"),
            "the message carries the first shaded-render warning, got: {}",
            err.message,
        );

        // The non-shaded (shaded=false) path is UNAFFECTED: the same backend renders a plain
        // wireframe drawing with no error.
        let segs = square_segments(20.0);
        let per_view = vec![
            Ok(segs.clone()),
            Ok(segs.clone()),
            Ok(segs.clone()),
            Ok(segs),
        ];
        let mut backend = MockBackend::new(per_view, Some(20.0));
        let (drawing, _w) = project_drawing_with(
            &mut backend,
            Handle(0),
            "no-gl".to_string(),
            "0.7.3.0".to_string(),
            false,
        )
        .expect("the no-color path is unaffected by the all-shaded-fail guard");
        assert!(drawing.views.iter().all(|v| v.shaded.is_none()));
    }

    #[test]
    fn render_svg_emits_image_iff_shaded() {
        // SHADED: the SVG embeds a base64 PNG `<image … data:image/png;base64,` per view.
        let segs = square_segments(20.0);
        let per_view = vec![
            Ok(segs.clone()),
            Ok(segs.clone()),
            Ok(segs.clone()),
            Ok(segs),
        ];
        let mut backend = MockBackend::with_render(per_view, Some(20.0));
        let (drawing, _w) = project_drawing_with(
            &mut backend,
            Handle(0),
            "shaded".to_string(),
            "0.7.3.0".to_string(),
            true,
        )
        .expect("projection succeeds");
        let svg = drawing.render_svg();
        assert!(svg.contains("<image "), "a shaded view embeds an <image>");
        assert!(
            svg.contains("data:image/png;base64,"),
            "the image is a base64 PNG data URI"
        );
        // A shaded view draws the raster INSTEAD of wireframe lines.
        assert!(
            !svg.contains("<line"),
            "a shaded view draws no wireframe lines"
        );

        // WITHOUT shaded (no-color path): no `<image>` anywhere — the wireframe-only SVG.
        let segs = square_segments(20.0);
        let per_view = vec![
            Ok(segs.clone()),
            Ok(segs.clone()),
            Ok(segs.clone()),
            Ok(segs),
        ];
        let mut backend = MockBackend::new(per_view, Some(20.0));
        let (drawing, _w) = project_drawing(
            &mut backend,
            Handle(0),
            "plain".to_string(),
            "0.7.3.0".to_string(),
        )
        .expect("projection succeeds");
        let svg = drawing.render_svg();
        assert!(!svg.contains("<image"), "no shaded ⇒ no <image>");
        assert!(
            svg.contains("<line"),
            "the no-color path draws wireframe lines"
        );
    }

    #[test]
    fn base64_encode_round_trips_known_vectors() {
        // The tiny base64 encoder used for the SVG data URI — RFC 4648 standard alphabet,
        // `=` padding. A few canonical vectors pin the alphabet + padding.
        assert_eq!(base64_encode(b""), "");
        assert_eq!(base64_encode(b"f"), "Zg==");
        assert_eq!(base64_encode(b"fo"), "Zm8=");
        assert_eq!(base64_encode(b"foo"), "Zm9v");
        assert_eq!(base64_encode(b"foob"), "Zm9vYg==");
        assert_eq!(base64_encode(b"fooba"), "Zm9vYmE=");
        assert_eq!(base64_encode(b"foobar"), "Zm9vYmFy");
        // The two non-alphanumeric alphabet chars (`+`, `/`) appear for the right bytes.
        assert_eq!(base64_encode(&[0xFB, 0xFF]), "+/8=");
    }

    #[test]
    fn escape_xml_escapes_the_xml_metacharacters_and_amp_first() {
        // `&` is escaped FIRST so it is never double-escaped; `<`/`>`/`"` follow.
        assert_eq!(escape_xml("a & b"), "a &amp; b");
        assert_eq!(escape_xml("<part>"), "&lt;part&gt;");
        assert_eq!(escape_xml("x\"y"), "x&quot;y");
        // The amp introduced by a later replacement must not be re-escaped.
        assert_eq!(
            escape_xml(r#"R&D <part> "x""#),
            "R&amp;D &lt;part&gt; &quot;x&quot;"
        );
        // No metacharacters ⇒ unchanged.
        assert_eq!(escape_xml("plain title"), "plain title");
    }

    #[test]
    fn render_svg_escapes_a_title_with_xml_metacharacters() {
        // A title carrying `&`, `<`, `>`, `"` must be XML-escaped in the SVG: the escaped
        // forms appear and the RAW `<part>` does NOT (which would corrupt the markup).
        let segs = square_segments(20.0);
        let per_view = vec![
            Ok(segs.clone()),
            Ok(segs.clone()),
            Ok(segs.clone()),
            Ok(segs),
        ];
        let mut backend = MockBackend::new(per_view, Some(20.0));
        let (drawing, _w) = project_drawing(
            &mut backend,
            Handle(0),
            r#"R&D <part> "x""#.to_string(),
            "0.7.3.0".to_string(),
        )
        .expect("projection succeeds");
        let svg = drawing.render_svg();
        assert!(
            svg.contains("R&amp;D &lt;part&gt; &quot;x&quot;"),
            "the title is XML-escaped in the SVG",
        );
        assert!(
            !svg.contains("<part>"),
            "the raw <part> must not appear (it would be malformed)"
        );
        // The dynamic title introduces no stray `&`: every `&` in the SVG begins a known
        // entity (`&amp;`/`&lt;`/`&gt;`/`&quot;`), so the document stays well-formed.
        for (i, _) in svg.match_indices('&') {
            let tail = &svg[i..];
            assert!(
                tail.starts_with("&amp;")
                    || tail.starts_with("&lt;")
                    || tail.starts_with("&gt;")
                    || tail.starts_with("&quot;"),
                "every & must begin a known XML entity, found a bare & at byte {i}",
            );
        }
    }

    #[test]
    fn shaded_png_is_rgb_and_renders_the_blit() {
        // End-to-end shaded PNG: color_type 2 (RGB), and a pixel inside a placed view rect
        // is the mock render color (the blit ran).
        let segs = square_segments(20.0);
        let per_view = vec![
            Ok(segs.clone()),
            Ok(segs.clone()),
            Ok(segs.clone()),
            Ok(segs),
        ];
        let mut backend = MockBackend::with_render(per_view, Some(20.0));
        let (drawing, _w) = project_drawing_with(
            &mut backend,
            Handle(0),
            "shaded".to_string(),
            "0.7.3.0".to_string(),
            true,
        )
        .expect("projection succeeds");
        let png = drawing.render_png();
        // color_type byte is at IHDR offset 9 (after the 8-byte sig + 4 len + 4 type + 8
        // w/h + 1 depth). Locate the IHDR data start: sig(8)+len(4)+type(4) = 16, +9 = 25.
        assert_eq!(
            png[25], 2,
            "a shaded drawing renders an RGB PNG (color_type 2)"
        );
        // Find a placed view rect (FRONT) and check a pixel near its center is the mock RGB.
        let layout = drawing.layout();
        let front = layout
            .sections
            .iter()
            .find(|s| s.kind == SectionKind::View(ViewDir::Front))
            .unwrap();
        let (px, py, pw, ph) = front.placed.expect("front is placed");
        let cx_mm = px + pw / 2.0;
        let cy_mm = py + ph / 2.0;
        let cx = (cx_mm * 4.0).round() as usize; // PX_PER_MM = 4
        let cy = (cy_mm * 4.0).round() as usize;
        let (w_px, _h_px, pixels) = decode_rgb_png(&png);
        let base = (cy * w_px + cx) * 3;
        assert_eq!(
            (pixels[base], pixels[base + 1], pixels[base + 2]),
            MOCK_RENDER_RGB,
            "the placed view rect blits the mock render color",
        );
    }

    #[test]
    fn shaded_pdf_embeds_an_image_and_keeps_exact_xref() {
        // End-to-end shaded PDF: an image XObject (`/Subtype /Image`), and the dynamic xref
        // still has each entry pointing at its `N 0 obj` header.
        let segs = square_segments(20.0);
        let per_view = vec![
            Ok(segs.clone()),
            Ok(segs.clone()),
            Ok(segs.clone()),
            Ok(segs),
        ];
        let mut backend = MockBackend::with_render(per_view, Some(20.0));
        let (drawing, _w) = project_drawing_with(
            &mut backend,
            Handle(0),
            "shaded".to_string(),
            "0.7.3.0".to_string(),
            true,
        )
        .expect("projection succeeds");
        let pdf = drawing.render_pdf();
        let find = |needle: &[u8]| {
            (0..=pdf.len().saturating_sub(needle.len()))
                .any(|i| &pdf[i..i + needle.len()] == needle)
        };
        assert!(
            find(b"/Subtype /Image"),
            "the shaded PDF embeds an image XObject"
        );
        // Parse the xref entry count + assert each offset points at its `N 0 obj` header.
        let xref_kw = (0..pdf.len() - 7)
            .find(|&i| &pdf[i..i + 7] == b"xref\n0 ")
            .expect("xref subsection");
        let count_start = xref_kw + 7;
        let nl = count_start + pdf[count_start..].iter().position(|&b| b == b'\n').unwrap();
        let n_entries: usize = std::str::from_utf8(&pdf[count_start..nl])
            .unwrap()
            .trim()
            .parse()
            .unwrap();
        let entries_start = nl + 1;
        for n in 1..n_entries {
            let off = entries_start + n * 20;
            let digits = std::str::from_utf8(&pdf[off..off + 10]).unwrap();
            let obj_off: usize = digits.parse().unwrap();
            let header = format!("{n} 0 obj");
            assert_eq!(
                &pdf[obj_off..obj_off + header.len()],
                header.as_bytes(),
                "shaded-PDF xref offset for object {n} still points at its header",
            );
        }
    }

    /// The placed (min_x, min_y, max_x, max_y) bbox of a section's LINES, NaN-safe. Used
    /// by the third-angle alignment tests to read each view's actual sheet placement.
    fn section_line_bbox(sec: &LayoutSection) -> Option<(f64, f64, f64, f64)> {
        let mut acc: Option<(f64, f64, f64, f64)> = None;
        for l in &sec.lines {
            for &(x, y) in &[(l.x1, l.y1), (l.x2, l.y2)] {
                acc = Some(match acc {
                    None => (x, y, x, y),
                    Some((lx, ly, hx, hy)) => (
                        if x < lx { x } else { lx },
                        if y < ly { y } else { ly },
                        if x > hx { x } else { hx },
                        if y > hy { y } else { hy },
                    ),
                });
            }
        }
        acc
    }

    /// The View section for a given direction.
    fn view_section(layout: &SheetLayout, dir: ViewDir) -> &LayoutSection {
        layout
            .sections
            .iter()
            .find(|s| s.kind == SectionKind::View(dir))
            .expect("view section present")
    }

    /// A drawing whose four views have DISTINCT extents (so alignment/centering is a real
    /// test, not a symmetric coincidence). Front/right are wider, top is taller, etc.
    fn distinct_drawing() -> Drawing {
        let per_view = vec![
            Ok(square_segments(40.0)), // front
            Ok(square_segments(30.0)), // top
            Ok(square_segments(25.0)), // right
            Ok(square_segments(20.0)), // iso
        ];
        let mut backend = MockBackend::new(per_view, Some(40.0));
        project_drawing(
            &mut backend,
            Handle(0),
            "distinct".to_string(),
            "0.7.2.0".to_string(),
        )
        .expect("projection succeeds")
        .0
    }

    #[test]
    fn third_angle_front_and_top_share_center_x() {
        // TOP sits directly ABOVE FRONT: their placed geometry shares a common center-x
        // (vertical projection lines). Assert the centers match within a small tolerance.
        let drawing = distinct_drawing();
        let layout = drawing.layout();
        let (fl, _, fh, _) = section_line_bbox(view_section(&layout, ViewDir::Front)).unwrap();
        let (tl, _, th, _) = section_line_bbox(view_section(&layout, ViewDir::Top)).unwrap();
        let front_cx = (fl + fh) / 2.0;
        let top_cx = (tl + th) / 2.0;
        assert!(
            (front_cx - top_cx).abs() < 0.01,
            "FRONT center-x {front_cx} must align with TOP center-x {top_cx}",
        );
        // And TOP is genuinely ABOVE FRONT (smaller Y = higher on the sheet).
        let (_, _, _, front_maxy) =
            section_line_bbox(view_section(&layout, ViewDir::Front)).unwrap();
        let (_, top_miny, _, _) = section_line_bbox(view_section(&layout, ViewDir::Top)).unwrap();
        assert!(top_miny < front_maxy, "TOP sits above FRONT on the sheet");
    }

    #[test]
    fn third_angle_front_and_right_share_center_y() {
        // RIGHT sits directly BESIDE FRONT: their placed geometry shares a common center-y
        // (horizontal projection lines). Assert the centers match within a small tolerance.
        let drawing = distinct_drawing();
        let layout = drawing.layout();
        let (_, ft, _, fb) = section_line_bbox(view_section(&layout, ViewDir::Front)).unwrap();
        let (_, rt, _, rb) = section_line_bbox(view_section(&layout, ViewDir::Right)).unwrap();
        let front_cy = (ft + fb) / 2.0;
        let right_cy = (rt + rb) / 2.0;
        assert!(
            (front_cy - right_cy).abs() < 0.01,
            "FRONT center-y {front_cy} must align with RIGHT center-y {right_cy}",
        );
        // And RIGHT is genuinely to the RIGHT of FRONT (larger X).
        let (_, _, front_maxx, _) =
            section_line_bbox(view_section(&layout, ViewDir::Front)).unwrap();
        let (right_minx, _, _, _) =
            section_line_bbox(view_section(&layout, ViewDir::Right)).unwrap();
        assert!(right_minx > front_maxx, "RIGHT sits to the right of FRONT");
    }

    #[test]
    fn each_label_is_centered_under_its_view() {
        // Each view's label's center-x ≈ its view's placed center-x, and its baseline is
        // BELOW the view (labels-under-views, not stranded at a cell corner).
        let drawing = distinct_drawing();
        let layout = drawing.layout();
        for &dir in &PHASE1_VIEWS {
            let sec = view_section(&layout, dir);
            let (lx, _ly, hx, hy) = section_line_bbox(sec).unwrap();
            let view_cx = (lx + hx) / 2.0;
            let label = &sec.texts[0];
            // The label is a left-baseline anchor shifted left by half its width; recover
            // its center the same way the layout placed it.
            let half_text = 0.5 * label.content.chars().count() as f64 * 0.6 * label.size;
            let label_cx = label.x + half_text;
            assert!(
                (label_cx - view_cx).abs() < 0.5,
                "{} label center-x {label_cx} ≈ view center-x {view_cx}",
                dir.label(),
            );
            assert!(label.y > hy, "{} label sits BELOW its view", dir.label());
        }
    }

    #[test]
    fn the_sheet_border_rect_exists() {
        // The title-block section carries a BORDER rect inset MARGIN from the sheet edge
        // (the classic drawing frame), in addition to the title-block strip frame.
        let drawing = distinct_drawing();
        let layout = drawing.layout();
        let tb = layout.sections.last().unwrap();
        assert_eq!(tb.kind, SectionKind::TitleBlock);
        let border = tb.rects.iter().find(|r| {
            (r.x - MARGIN).abs() < 1e-6
                && (r.y - MARGIN).abs() < 1e-6
                && (r.w - (SHEET_W - 2.0 * MARGIN)).abs() < 1e-6
                && (r.h - (SHEET_H - 2.0 * MARGIN)).abs() < 1e-6
        });
        assert!(border.is_some(), "a sheet-border frame inset MARGIN exists");
        // The SVG renders it (it's a RectP, drawn natively by the SVG path).
        let svg = drawing.render_svg();
        assert!(svg.contains("<rect"), "the border + frame render as <rect>");
    }

    #[test]
    fn layout_is_deterministic_across_calls() {
        // Two layout() calls on the same drawing are structurally equal (no HashMap, fixed
        // consts, quantized coords).
        let drawing = distinct_drawing();
        let a = drawing.layout();
        let b = drawing.layout();
        assert_eq!(a, b, "two layouts of the same drawing are identical");
    }

    #[test]
    fn render_svg_and_png_are_byte_identical_across_runs() {
        // Determinism end-to-end: the SVG and PNG of the same drawing are byte-identical
        // across runs (the new centered/aligned placement preserves it).
        let drawing = distinct_drawing();
        assert_eq!(
            drawing.render_svg(),
            drawing.render_svg(),
            "SVG byte-identical"
        );
        assert_eq!(
            drawing.render_png(),
            drawing.render_png(),
            "PNG byte-identical"
        );
    }

    #[test]
    fn views_fill_the_drawing_area() {
        // FILL-to-sheet: the assembled block of placed views spans a large fraction of the
        // BINDING dimension of the drawing area (proving the over-conservative 0.8×cell
        // scaling is gone). One axis is maximized; the other is constrained by aspect
        // ratio, so we require the union to fill ~FILL of whichever axis bound the scale.
        let drawing = distinct_drawing();
        let layout = drawing.layout();
        let mut union: Option<(f64, f64, f64, f64)> = None;
        for &dir in &PHASE1_VIEWS {
            if let Some((lx, ly, hx, hy)) = section_line_bbox(view_section(&layout, dir)) {
                union = Some(match union {
                    None => (lx, ly, hx, hy),
                    Some((ux, uy, uxx, uyy)) => (ux.min(lx), uy.min(ly), uxx.max(hx), uyy.max(hy)),
                });
            }
        }
        let (ux, uy, uxx, uyy) = union.expect("some placed geometry");
        let span_w = uxx - ux;
        let span_h = uyy - uy;
        let area_w = SHEET_W - 2.0 * MARGIN;
        // The label-reduced view area height (mirrors `area_h_views` in `layout`).
        let area_h = SHEET_H - 2.0 * MARGIN - TITLE_H;
        let area_h_views = area_h - 2.0 * (LABEL_GAP + 4.0);
        let frac_w = span_w / area_w;
        let frac_h = span_h / area_h_views;
        // At least one axis is filled near FILL (the other is aspect-constrained).
        assert!(
            frac_w > 0.75 || frac_h > 0.75,
            "the views fill the sheet on the binding axis: frac_w {frac_w}, frac_h {frac_h}",
        );
    }

    #[test]
    fn view_dir_up_table_and_non_parallel_to_dir() {
        // The page-UP vector per view (the third-angle alignment fix): the four fixed
        // values, plus the invariant that `up` is never parallel to `dir` — otherwise the
        // projector's page-X = up × dir would collapse to zero and the orientation would be
        // undefined.
        assert_eq!(ViewDir::Front.up(), (0.0, 0.0, 1.0));
        assert_eq!(ViewDir::Right.up(), (0.0, 0.0, 1.0));
        assert_eq!(ViewDir::Iso.up(), (0.0, 0.0, 1.0));
        assert_eq!(ViewDir::Top.up(), (0.0, 1.0, 0.0));
        // Third-angle: every view is seen FROM the side it is named after (the backend's
        // eye sits on the +dir side) — TOP from above, RIGHT from +X, FRONT from -Y, and
        // the ISO from front-right-above so it shows those same three faces.
        assert_eq!(ViewDir::Front.dir(), (0.0, -1.0, 0.0));
        assert_eq!(ViewDir::Top.dir(), (0.0, 0.0, 1.0));
        assert_eq!(ViewDir::Right.dir(), (1.0, 0.0, 0.0));
        assert_eq!(ViewDir::Iso.dir(), (1.0, -1.0, 1.0));

        // For every view, up × dir is non-zero (up not parallel to dir), so page-X is
        // well-defined.
        for &dir in &PHASE1_VIEWS {
            let (dx, dy, dz) = dir.dir();
            let (ux, uy, uz) = dir.up();
            let cx = uy * dz - uz * dy;
            let cy = uz * dx - ux * dz;
            let cz = ux * dy - uy * dx;
            let cross_mag2 = cx * cx + cy * cy + cz * cz;
            assert!(
                cross_mag2 > 1e-9,
                "{}: up {:?} must not be parallel to dir {:?} (|up×dir|²={cross_mag2})",
                dir.label(),
                (ux, uy, uz),
                (dx, dy, dz),
            );
        }
    }

    /// A fixed, representative drawing (four views with visible + hidden + curved-ish
    /// segments, measured overall extents) built WITHOUT a backend — the input of the
    /// frozen-output regression test below.
    fn frozen_fixture_drawing() -> Drawing {
        let v = EdgeKind::Visible;
        let h = EdgeKind::Hidden;
        let s = |a: (f64, f64), b: (f64, f64), kind| Segment2D { a, b, kind };
        let mut arc = Vec::new();
        for i in 0..8 {
            let t0 = i as f64 * 0.25;
            let t1 = (i + 1) as f64 * 0.25;
            arc.push(s(
                (
                    crate::geom::quantize(30.0 + 6.0 * t0.cos()),
                    crate::geom::quantize(10.0 + 6.0 * t0.sin()),
                ),
                (
                    crate::geom::quantize(30.0 + 6.0 * t1.cos()),
                    crate::geom::quantize(10.0 + 6.0 * t1.sin()),
                ),
                v,
            ));
        }
        let front = vec![
            s((0.0, 0.0), (60.0, 0.0), v),
            s((60.0, 0.0), (60.0, 20.0), v),
            s((60.0, 20.0), (0.0, 20.0), v),
            s((0.0, 20.0), (0.0, 0.0), v),
            s((26.0, 0.0), (26.0, 20.0), h),
            s((34.0, 0.0), (34.0, 20.0), h),
        ];
        let mut top = vec![
            s((0.0, -40.0), (60.0, -40.0), v),
            s((60.0, -40.0), (60.0, 0.0), v),
            s((60.0, 0.0), (0.0, 0.0), v),
            s((0.0, 0.0), (0.0, -40.0), v),
        ];
        top.extend(arc);
        let right = vec![
            s((-40.0, 0.0), (0.0, 0.0), v),
            s((0.0, 0.0), (0.0, 20.0), v),
            s((0.0, 20.0), (-40.0, 20.0), v),
            s((-40.0, 20.0), (-40.0, 0.0), v),
            s((-24.0, 0.0), (-24.0, 20.0), h),
        ];
        let iso = vec![
            s((0.0, 0.0), (52.0, 30.0), v),
            s((52.0, 30.0), (52.0, 50.0), v),
            s((0.0, 0.0), (0.0, 20.0), v),
            s((0.0, 20.0), (52.0, 50.0), v),
            s((10.0, 5.0), (40.0, 22.0), h),
        ];
        let views = [front, top, right, iso]
            .into_iter()
            .zip(PHASE1_VIEWS)
            .map(|(segs, dir)| ProjectedView {
                dir,
                segments: crate::geom::canonicalize_segments(segs),
                shaded: None,
                placed: None,
            })
            .collect();
        Drawing {
            title: "frozen".to_string(),
            views,
            overall: Some((60.0, 40.0, 20.0)),
            units: "mm",
            version: "0.0.0-frozen".to_string(),
            overlays: Vec::new(),
            reference_markers: Vec::new(),
            grippers: Vec::new(),
            sections: Vec::new(),
        }
    }

    #[test]
    fn default_sheet_bytes_are_frozen() {
        // A FROZEN fixture captured BEFORE section views were added: the default (no
        // `--section`) sheet must stay BYTE-identical in all three formats. A change here
        // means the default drawing output changed — never update these constants to make
        // a feature pass unless the default output is MEANT to change.
        //
        // Re-baselined ONCE, deliberately: the title block now states the projection
        // method (`3rd-angle projection`, ISO 5456-2) alongside the TOP/RIGHT/ISO view
        // direction fix (the fixture's segments are fixed 2D data, so only that text row
        // moved the bytes).
        let d = frozen_fixture_drawing();
        let svg = crate::geom::fnv1a_hex(d.render_svg().as_bytes());
        let pdf = crate::geom::fnv1a_hex(&d.render_pdf());
        let png = crate::geom::fnv1a_hex(&d.render_png());
        assert_eq!(
            (svg.as_str(), pdf.as_str(), png.as_str()),
            ("5d3a4b69307ca1fc", "a6c6e702bbc747e5", "2625f345096ede22"),
            "the default sheet bytes changed"
        );
    }

    // ---- `datum draw --section`: parsing, hatching, layout, projection ----------------

    #[test]
    fn parse_section_spec_accepts_the_documented_forms() {
        let ok = |s: &str, axis, offset: f64| {
            assert_eq!(
                parse_section_spec(s),
                Ok(SectionSpec { axis, offset }),
                "{s}"
            );
        };
        ok("x=0", SectionAxis::X, 0.0);
        ok("y=12.5mm", SectionAxis::Y, 12.5);
        ok("Z=-30mm", SectionAxis::Z, -30.0);
        ok(" z = 4.25 ", SectionAxis::Z, 4.25);
        ok("x=+3", SectionAxis::X, 3.0);
        ok("y=1e1", SectionAxis::Y, 10.0);
        for bad in [
            "q=1", "x", "x=", "=3", "x=abc", "x=inf", "x=NaN", "x=1e999", "x=3cm", "x=3 in",
            "xy=3", "x==3", "",
        ] {
            assert!(parse_section_spec(bad).is_err(), "`{bad}` must be rejected");
        }
        assert!(
            parse_section_spec("q=1").unwrap_err().contains("x=0"),
            "names the forms"
        );
    }

    #[test]
    fn section_labels_and_view_conventions() {
        let s = SectionSpec {
            axis: SectionAxis::Z,
            offset: -12.5,
        };
        assert_eq!(s.label(), "SECTION Z=-12.5");
        assert_eq!(
            SectionSpec {
                axis: SectionAxis::X,
                offset: 40.0
            }
            .label(),
            "SECTION X=40"
        );
        // The kept half is the one AWAY from the eye (which sits at +dir).
        for axis in [SectionAxis::X, SectionAxis::Y, SectionAxis::Z] {
            let d = axis.dir();
            let along = [d.0, d.1, d.2][axis.index()];
            assert_eq!(axis.keep_above(), along < 0.0, "{axis:?}");
        }
        // Plan view for Z: page-x = +X, page-y = +Y.
        let (px, py) = frame_project(SectionAxis::Z.dir(), SectionAxis::Z.up(), [3.0, 4.0, 9.0]);
        assert!((px - 3.0).abs() < 1e-12 && (py - 4.0).abs() < 1e-12);
        // X: page-x = +Y, page-y = +Z.
        let (px, py) = frame_project(SectionAxis::X.dir(), SectionAxis::X.up(), [9.0, 3.0, 4.0]);
        assert!((px - 3.0).abs() < 1e-12 && (py - 4.0).abs() < 1e-12);
        // Y (front-like): page-x = +X, page-y = +Z.
        let (px, py) = frame_project(SectionAxis::Y.dir(), SectionAxis::Y.up(), [3.0, 9.0, 4.0]);
        assert!((px - 3.0).abs() < 1e-12 && (py - 4.0).abs() < 1e-12);
    }

    /// A closed axis-aligned rectangle loop (sheet coords).
    fn rect_loop(x0: f64, y0: f64, x1: f64, y1: f64) -> Vec<FaceSegment> {
        vec![
            ((x0, y0), (x1, y0)),
            ((x1, y0), (x1, y1)),
            ((x1, y1), (x0, y1)),
            ((x0, y1), (x0, y0)),
        ]
    }

    #[test]
    fn hatch_fills_a_square_with_45_degree_lines_inside_it() {
        let lines = hatch_face(&rect_loop(0.0, 0.0, 20.0, 20.0));
        assert!(!lines.is_empty());
        let mut covered = 0.0;
        for l in &lines {
            // 45°: |dx| == |dy|, rising to the right on the sheet (y-down => dy = -dx).
            let (dx, dy) = (l.x2 - l.x1, l.y2 - l.y1);
            assert!((dx + dy).abs() < 1e-3, "45° line: {l:?}");
            for (x, y) in [(l.x1, l.y1), (l.x2, l.y2)] {
                assert!(
                    (-1e-3..=20.001).contains(&x) && (-1e-3..=20.001).contains(&y),
                    "{l:?}"
                );
            }
            assert_eq!(l.width, HATCH_WIDTH);
            covered += (dx * dx + dy * dy).sqrt();
        }
        // Total hatch length ≈ area / pitch.
        let expected = 400.0 / HATCH_PITCH_MM;
        assert!(
            (covered - expected).abs() < 0.1 * expected,
            "{covered} vs {expected}"
        );
        // Deterministic.
        assert_eq!(lines, hatch_face(&rect_loop(0.0, 0.0, 20.0, 20.0)));
    }

    #[test]
    fn hatch_leaves_a_hole_clear_and_ignores_loop_order() {
        let mut face = rect_loop(0.0, 0.0, 30.0, 30.0);
        face.extend(rect_loop(10.0, 10.0, 20.0, 20.0));
        let lines = hatch_face(&face);
        let mut length = 0.0;
        for l in &lines {
            // No hatch segment's midpoint lies inside the hole.
            let (mx, my) = ((l.x1 + l.x2) / 2.0, (l.y1 + l.y2) / 2.0);
            assert!(
                !(mx > 10.01 && mx < 19.99 && my > 10.01 && my < 19.99),
                "hatch inside the hole: {l:?}"
            );
            length += ((l.x2 - l.x1).powi(2) + (l.y2 - l.y1).powi(2)).sqrt();
        }
        let expected = (900.0 - 100.0) / HATCH_PITCH_MM;
        assert!(
            (length - expected).abs() < 0.1 * expected,
            "{length} vs {expected}"
        );
        // Reversed / shuffled boundary segments hatch identically (the fill is
        // order- and orientation-free).
        let mut shuffled: Vec<_> = face.iter().rev().map(|&(a, b)| (b, a)).collect();
        shuffled.rotate_left(3);
        let mut a = hatch_face(&shuffled);
        let mut b = lines.clone();
        let key = |l: &LineP| (l.x1, l.y1, l.x2, l.y2);
        a.sort_by(|p, q| key(p).partial_cmp(&key(q)).unwrap());
        b.sort_by(|p, q| key(p).partial_cmp(&key(q)).unwrap());
        assert_eq!(a, b);
        // Degenerate input is total: no lines, no panic.
        assert!(hatch_face(&[]).is_empty());
        assert!(hatch_face(&[((f64::NAN, 0.0), (1.0, 1.0))]).is_empty());
    }

    fn fixture_section(axis: SectionAxis, offset: f64) -> ProjectedSection {
        let v = EdgeKind::Visible;
        ProjectedSection {
            spec: SectionSpec { axis, offset },
            cut_offset: offset,
            segments: vec![
                Segment2D {
                    a: (0.0, 0.0),
                    b: (40.0, 0.0),
                    kind: v,
                },
                Segment2D {
                    a: (40.0, 0.0),
                    b: (40.0, 20.0),
                    kind: v,
                },
                Segment2D {
                    a: (40.0, 20.0),
                    b: (0.0, 20.0),
                    kind: v,
                },
                Segment2D {
                    a: (0.0, 20.0),
                    b: (0.0, 0.0),
                    kind: v,
                },
            ],
            faces: vec![rect_loop(0.0, 0.0, 40.0, 20.0)],
        }
    }

    #[test]
    fn sections_grow_the_sheet_and_keep_the_four_views_in_place() {
        let base = frozen_fixture_drawing();
        let base_layout = base.layout();
        for n in [1usize, 2, 3, 8] {
            let mut d = frozen_fixture_drawing();
            d.sections = (0..n)
                .map(|i| fixture_section(SectionAxis::X, i as f64))
                .collect();
            let layout = d.layout();
            let rows = n.div_ceil(SECTION_COLS);
            assert_eq!(
                layout.sheet_h,
                SHEET_H + rows as f64 * SECTION_ROW_H,
                "n={n}"
            );
            // The four views are placed exactly as without sections.
            assert_eq!(&layout.sections[..4], &base_layout.sections[..4]);
            // Then the sections in request order, then the title block LAST.
            let kinds: Vec<_> = layout.sections.iter().map(|s| s.kind.clone()).collect();
            for (i, k) in kinds[4..4 + n].iter().enumerate() {
                assert_eq!(k, &SectionKind::Section(format!("SECTION X={i}")));
            }
            assert_eq!(kinds.last(), Some(&SectionKind::TitleBlock));
            assert_eq!(kinds.len(), 4 + n + 1);
            // Every section is placed inside the border, above the title block.
            let tb_y = layout.sheet_h - MARGIN - TITLE_H;
            for sec in &layout.sections[4..4 + n] {
                let (x, y, w, h) = sec.placed.expect("placed");
                assert!(x >= MARGIN && x + w <= SHEET_W - MARGIN, "{:?}", sec.placed);
                assert!(
                    y >= SHEET_H - MARGIN - TITLE_H && y + h <= tb_y,
                    "{:?}",
                    sec.placed
                );
                assert!(sec.lines.iter().any(|l| l.width == HATCH_WIDTH), "hatched");
            }
        }
    }

    #[test]
    fn a_section_too_big_for_its_slot_is_scaled_down_and_says_so() {
        let mut d = frozen_fixture_drawing();
        let mut big = fixture_section(SectionAxis::Y, 5.0);
        // 40 mm tall at the main scale would overflow the ~72 mm section row.
        for s in &mut big.segments {
            s.a.1 *= 40.0;
            s.b.1 *= 40.0;
        }
        big.faces = vec![rect_loop(0.0, 0.0, 40.0, 800.0)];
        d.sections = vec![big];
        let layout = d.layout();
        let sec = &layout.sections[4];
        assert!(
            sec.texts[0].content.starts_with("SECTION Y=5  (scale "),
            "{:?}",
            sec.texts
        );
        let (_, _, _, h) = sec.placed.unwrap();
        assert!(h <= SECTION_ROW_H - GAP, "scaled to fit its row: {h}");
    }

    #[test]
    fn section_svg_pdf_png_are_deterministic_and_carry_the_section_group() {
        let mut d = frozen_fixture_drawing();
        d.sections = vec![fixture_section(SectionAxis::Z, 7.5)];
        let svg = d.render_svg();
        assert!(svg.contains(r#"<g data-section="SECTION Z=7.5">"#), "{svg}");
        assert!(
            svg.contains(r#"stroke-width="0.13""#),
            "hatch lines present"
        );
        assert!(svg.contains(&format!(
            r#"viewBox="0 0 297 {}""#,
            format_value(SHEET_H + SECTION_ROW_H)
        )));
        assert_eq!(svg, d.render_svg());
        assert_eq!(d.render_pdf(), d.render_pdf());
        let png = d.render_png();
        assert_eq!(png, d.render_png());
        // The PNG grows with the sheet: IHDR height = sheet_h × 4 px/mm.
        let h = u32::from_be_bytes([png[20], png[21], png[22], png[23]]);
        assert_eq!(h, ((SHEET_H + SECTION_ROW_H) * 4.0).round() as u32);
    }

    /// A backend that sections a 40×30×20 block (bbox [0,40]×[0,30]×[0,20]): `section`
    /// returns a rectangle cut face in 3D and `project_hlr` a visible + a hidden segment.
    #[derive(Default)]
    struct SectionMock {
        calls: Vec<(usize, f64, bool)>,
        /// Planes `(axis, offset)` the on-face probe reports as lying ON a planar face.
        on_face: Vec<(usize, f64)>,
        /// Planes whose cut is the shim's coded "cuts no material" refusal.
        no_material: Vec<(usize, f64)>,
        /// Planes whose cut is a plain (uncoded) kernel failure.
        kernel_fail: Vec<(usize, f64)>,
    }

    fn plane_in(list: &[(usize, f64)], axis: usize, offset: f64) -> bool {
        list.iter()
            .any(|&(a, o)| a == axis && (o - offset).abs() < 1e-9)
    }

    impl GeometryBackend for SectionMock {
        fn cylinder(&mut self, _d: f64, _h: f64) -> GeometryResult<Handle> {
            Ok(Handle(0))
        }
        fn cone(&mut self, _b: f64, _t: f64, _h: f64) -> GeometryResult<Handle> {
            Ok(Handle(0))
        }
        fn box3(&mut self, _x: f64, _y: f64, _z: f64) -> GeometryResult<Handle> {
            Ok(Handle(0))
        }
        fn cut(&mut self, _a: Handle, _b: Handle) -> GeometryResult<Handle> {
            Ok(Handle(0))
        }
        fn fuse(&mut self, _a: Handle, _b: Handle) -> GeometryResult<Handle> {
            Ok(Handle(0))
        }
        fn translate(&mut self, h: Handle, _x: f64, _y: f64, _z: f64) -> GeometryResult<Handle> {
            Ok(h)
        }
        fn compound(&mut self, _p: &[Handle]) -> GeometryResult<Handle> {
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
            _x: f64,
            _y: f64,
            _z: f64,
        ) -> GeometryResult<f64> {
            Ok(1.0)
        }
        fn measure_bbox(&mut self, _h: Handle) -> GeometryResult<crate::geom::BBox> {
            Ok(crate::geom::BBox {
                min: [0.0, 0.0, 0.0],
                max: [40.0, 30.0, 20.0],
            })
        }
        fn section(
            &mut self,
            _h: Handle,
            axis: usize,
            offset: f64,
            keep_above: bool,
        ) -> GeometryResult<crate::geom::SectionCut> {
            self.calls.push((axis, offset, keep_above));
            if plane_in(&self.no_material, axis, offset) {
                return Err(
                    GeometryError::new("the section plane cuts no material").with_code("E0484")
                );
            }
            if plane_in(&self.kernel_fail, axis, offset) {
                return Err(GeometryError::new("OCCT section: BOP failed"));
            }
            let p = |a: f64, b: f64| -> [f64; 3] {
                match axis {
                    0 => [offset, a, b],
                    1 => [a, offset, b],
                    _ => [a, b, offset],
                }
            };
            let face = vec![
                [p(0.0, 0.0), p(10.0, 0.0)],
                [p(10.0, 0.0), p(10.0, 5.0)],
                [p(10.0, 5.0), p(0.0, 5.0)],
                [p(0.0, 5.0), p(0.0, 0.0)],
            ];
            Ok(crate::geom::SectionCut {
                remainder: Handle(7),
                faces: vec![face],
            })
        }
        fn section_plane_on_face(
            &mut self,
            _h: Handle,
            axis: usize,
            offset: f64,
        ) -> GeometryResult<bool> {
            Ok(plane_in(&self.on_face, axis, offset))
        }
        #[allow(clippy::too_many_arguments)]
        fn project_hlr(
            &mut self,
            h: Handle,
            _dx: f64,
            _dy: f64,
            _dz: f64,
            _ux: f64,
            _uy: f64,
            _uz: f64,
        ) -> GeometryResult<Vec<Segment2D>> {
            assert_eq!(
                h,
                Handle(7),
                "the REMAINDER is projected, not the whole part"
            );
            Ok(vec![
                Segment2D {
                    a: (0.0, 0.0),
                    b: (10.0, 0.0),
                    kind: EdgeKind::Visible,
                },
                Segment2D {
                    a: (0.0, 1.0),
                    b: (10.0, 1.0),
                    kind: EdgeKind::Hidden,
                },
            ])
        }
        fn write_step(&mut self, _h: Handle, _p: &std::path::Path) -> GeometryResult<()> {
            Ok(())
        }
        fn write_stl(
            &mut self,
            _h: Handle,
            _p: &std::path::Path,
            _d: f64,
        ) -> GeometryResult<usize> {
            Ok(0)
        }
    }

    #[test]
    fn project_sections_cuts_projects_and_drops_hidden_edges() {
        let mut b = SectionMock::default();
        let specs = [
            SectionSpec {
                axis: SectionAxis::X,
                offset: 20.0,
            },
            SectionSpec {
                axis: SectionAxis::Y,
                offset: 15.0,
            },
            SectionSpec {
                axis: SectionAxis::Z,
                offset: 10.0,
            },
        ];
        let secs = project_sections(&mut b, Handle(0), &specs).expect("sections project");
        assert_eq!(
            b.calls,
            vec![(0, 20.0, false), (1, 15.0, true), (2, 10.0, false)]
        );
        assert_eq!(secs.len(), 3);
        for sec in &secs {
            assert!(
                sec.segments.iter().all(|s| s.kind == EdgeKind::Visible),
                "hidden dropped"
            );
            assert_eq!(sec.faces.len(), 1);
            assert_eq!(sec.faces[0].len(), 4);
        }
        // Z (plan view): the face's page coords are its (x, y).
        assert_eq!(secs[2].faces[0][1], ((10.0, 0.0), (10.0, 5.0)));
        assert!(project_sections(&mut b, Handle(0), &[])
            .expect("none")
            .is_empty());
    }

    #[test]
    fn a_section_plane_outside_the_part_is_e0484_naming_the_extent() {
        let mut b = SectionMock::default();
        for (axis, offset) in [
            (SectionAxis::X, 999.0),
            (SectionAxis::Z, 20.0), // ON the top face: cuts nothing
            (SectionAxis::Y, -0.5),
            (SectionAxis::X, f64::NAN),
        ] {
            let err = project_sections(&mut b, Handle(0), &[SectionSpec { axis, offset }])
                .expect_err("a plane outside the extent is rejected");
            assert_eq!(err.code.as_deref(), Some("E0484"), "{err:?}");
            assert!(err.message.contains("misses the part"), "{}", err.message);
        }
        assert!(b.calls.is_empty(), "rejected BEFORE any kernel cut");
        let err = project_sections(
            &mut b,
            Handle(0),
            &[SectionSpec {
                axis: SectionAxis::X,
                offset: 120.0,
            }],
        )
        .unwrap_err();
        assert!(
            err.message.contains("X extent is 0..40 mm"),
            "{}",
            err.message
        );
        let too_many = vec![
            SectionSpec {
                axis: SectionAxis::X,
                offset: 1.0
            };
            MAX_SECTIONS + 1
        ];
        let err = project_sections(&mut b, Handle(0), &too_many).unwrap_err();
        assert_eq!(err.code.as_deref(), Some("E0484"));
    }

    fn one_section(
        b: &mut SectionMock,
        axis: SectionAxis,
        offset: f64,
    ) -> GeometryResult<ProjectedSection> {
        project_sections(b, Handle(0), &[SectionSpec { axis, offset }]).map(|mut v| v.remove(0))
    }

    #[test]
    fn a_plane_on_a_face_is_nudged_plus_first_and_labelled() {
        // z = 10 lies on a pocket floor: cut just above it instead, and SAY so.
        let mut b = SectionMock {
            on_face: vec![(2, 10.0)],
            ..Default::default()
        };
        let sec = one_section(&mut b, SectionAxis::Z, 10.0).expect("an on-face plane is nudged");
        assert_eq!(b.calls.len(), 1, "{:?}", b.calls);
        assert!(
            (b.calls[0].1 - 10.01).abs() < 1e-12,
            "cut at +0.01: {:?}",
            b.calls
        );
        assert!(sec.nudged());
        assert_eq!(sec.spec.offset, 10.0, "the REQUESTED plane is kept");
        assert_eq!(
            sec.label(),
            "SECTION Z=10 (CUT AT Z=10.01: PLANE ON A FACE)"
        );
        // Off a face: cut exactly as asked, plain label.
        let mut b = SectionMock::default();
        let sec = one_section(&mut b, SectionAxis::Z, 10.0).expect("plain cut");
        assert_eq!(b.calls, vec![(2, 10.0, false)]);
        assert!(!sec.nudged());
        assert_eq!(sec.label(), "SECTION Z=10");
    }

    #[test]
    fn a_nudge_that_cuts_nothing_falls_back_to_the_other_side() {
        // x = 20 on a face, x = 20.01 in a gap beside the body: cut at 19.99.
        let mut b = SectionMock {
            on_face: vec![(0, 20.0)],
            no_material: vec![(0, 20.01)],
            ..Default::default()
        };
        let sec = one_section(&mut b, SectionAxis::X, 20.0).expect("the minus nudge sections it");
        assert_eq!(b.calls.len(), 2, "{:?}", b.calls);
        assert!((sec.cut_offset - 19.99).abs() < 1e-12, "{}", sec.cut_offset);
        assert_eq!(
            sec.label(),
            "SECTION X=20 (CUT AT X=19.99: PLANE ON A FACE)"
        );
    }

    #[test]
    fn both_nudges_failing_is_e0484_naming_each_plane_tried() {
        let mut b = SectionMock {
            on_face: vec![(0, 20.0), (0, 19.99)],
            no_material: vec![(0, 20.01)],
            ..Default::default()
        };
        let err = one_section(&mut b, SectionAxis::X, 20.0).expect_err("no nudge works");
        assert_eq!(err.code.as_deref(), Some("E0484"), "{err:?}");
        let m = &err.message;
        assert!(m.contains("lies on a planar face"), "{m}");
        assert!(
            m.contains("X=20.01 (could not cut the part: the section plane cuts no material)"),
            "{m}"
        );
        assert!(m.contains("X=19.99 (also on a face)"), "{m}");
        // A nudge past the extent is skipped, never cut (x extent 0..40).
        let mut b = SectionMock {
            on_face: vec![(0, 39.995)],
            ..Default::default()
        };
        let sec = one_section(&mut b, SectionAxis::X, 39.995).expect("the inward nudge");
        assert_eq!(
            b.calls.len(),
            1,
            "the outward candidate is never cut: {:?}",
            b.calls
        );
        assert!(
            (sec.cut_offset - 39.985).abs() < 1e-12,
            "{}",
            sec.cut_offset
        );
    }

    #[test]
    fn a_kernel_failure_on_a_nudge_is_reported_not_retried() {
        let mut b = SectionMock {
            on_face: vec![(0, 20.0)],
            kernel_fail: vec![(0, 20.01)],
            ..Default::default()
        };
        let err = one_section(&mut b, SectionAxis::X, 20.0).expect_err("a kernel failure surfaces");
        assert!(err.message.contains("BOP failed"), "{}", err.message);
        assert_eq!(
            b.calls.len(),
            1,
            "the other side is NOT tried: {:?}",
            b.calls
        );
    }

    #[test]
    fn a_nudged_section_keeps_its_requested_identity_on_the_sheet() {
        let mut d = frozen_fixture_drawing();
        let mut sec = fixture_section(SectionAxis::Z, 10.0);
        sec.cut_offset = 10.01;
        d.sections.push(sec);
        let svg = d.render_svg();
        assert!(svg.contains(r#"<g data-section="SECTION Z=10">"#), "{svg}");
        assert!(
            svg.contains("SECTION Z=10 (CUT AT Z=10.01: PLANE ON A FACE)"),
            "{svg}"
        );
    }
}
