//! The render-pipeline wiring for `datum configure`: from pinned argument values to
//! everything the window draws — the 3D mesh and, per view, the projected edges plus
//! the driven (provenance-tagged) dimensions.
//!
//! This module has NO egui dependency, so it is unit-testable headlessly: it is the
//! end-to-end proof that tuning an argument yields a fresh mesh + dimensioned plans.

use datum_core::ast::Program;
use datum_core::diag::{Diagnostic, Severity};
use datum_core::dimension::{driven_dimensions, project_dims, ProjectedDim};
use datum_core::draw::ViewDir;
use datum_core::eval::evaluate_for_configure;
use datum_core::geom::{lower_shape_to, GeometryBackend, Segment2D, TriMesh};
use datum_core::span::Span;
use datum_core::units::Quantity;
use datum_occt::OcctBackend;
use std::collections::BTreeMap;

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
    let mut best: BTreeMap<String, ProjectedDim> = BTreeMap::new();
    for d in dims {
        if let Provenance::Direct { param } = &d.provenance {
            match best.get(param) {
                Some(existing) if seg_len(existing) >= seg_len(d) => {}
                _ => {
                    best.insert(param.clone(), d.clone());
                }
            }
        }
    }
    best.into_values().collect()
}

/// A dimension placed for drawing: the feature endpoints (witness origins), the
/// offset dimension-line endpoints, and the label + position, all in page mm.
pub struct PlacedDim {
    pub fa: (f64, f64),
    pub fb: (f64, f64),
    pub la: (f64, f64),
    pub lb: (f64, f64),
    pub label: (f64, f64),
    pub text: String,
    pub editable: bool,
    /// The tunable argument this dimension drives (for click-to-edit on the plan).
    pub param: Option<String>,
}

/// The human-readable label for a dimension (`name=value` for a tunable arg).
pub fn dim_label(d: &ProjectedDim) -> String {
    use datum_core::dimension::DimKind;
    use datum_core::ir::format_quantity;
    let v = format_quantity(&d.value);
    let m = match d.kind {
        DimKind::Diameter => format!("D{v}"),
        DimKind::Radius => format!("R{v}"),
        DimKind::Count => format!("x{v}"),
        DimKind::Linear | DimKind::Angular => v,
    };
    match &d.provenance {
        datum_core::ir::Provenance::Direct { param } => format!("{param}={m}"),
        _ => m,
    }
}

/// Lay out a view's decluttered dimensions as a readable ladder: horizontal
/// dimensions stack BELOW the part and vertical ones stack to its LEFT, each at an
/// increasing offset, so parallel dimensions never overlap (the naive fixed-offset
/// placement piled them on top of each other). Coordinates are page mm; the renderer
/// maps them to pixels. Returns the placed dims in draw order.
pub fn placed_dims(vr: &ViewRender) -> Vec<PlacedDim> {
    let cleaned = clean_dims(&vr.dims);
    if cleaned.is_empty() {
        return Vec::new();
    }

    // Part bounding box (from the outline edges, falling back to the dims).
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
    for d in &cleaned {
        grow(d.a2);
        grow(d.b2);
    }
    let span = (hi.0 - lo.0).max(hi.1 - lo.1).max(1.0);
    let base = span * 0.10;
    let step = span * 0.085;

    let mut out = Vec::with_capacity(cleaned.len());
    let (mut h_i, mut v_i) = (0.0f64, 0.0f64);
    for d in &cleaned {
        let param = match &d.provenance {
            datum_core::ir::Provenance::Direct { param } => Some(param.clone()),
            _ => None,
        };
        let dx = d.b2.0 - d.a2.0;
        let dy = d.b2.1 - d.a2.1;
        if dx.abs() >= dy.abs() {
            // Horizontal dimension → ladder BELOW the part (page +Y is up).
            let y = lo.1 - (base + h_i * step);
            h_i += 1.0;
            out.push(PlacedDim {
                fa: d.a2,
                fb: d.b2,
                la: (d.a2.0, y),
                lb: (d.b2.0, y),
                label: ((d.a2.0 + d.b2.0) * 0.5, y - step * 0.45),
                text: dim_label(d),
                editable: d.editable,
                param: param.clone(),
            });
        } else {
            // Vertical dimension → ladder to the LEFT of the part. Labels are wide; to
            // guarantee no overlap (thin views pack many thickness dims at similar
            // heights), place each label in a staircase ABOVE the part keyed purely on
            // ladder level — never on the feature's own height (which can coincide).
            let level = v_i;
            v_i += 1.0;
            let x = lo.0 - (base + level * step);
            out.push(PlacedDim {
                fa: d.a2,
                fb: d.b2,
                la: (x, d.a2.1),
                lb: (x, d.b2.1),
                label: (x, hi.1 + step * (1.0 + level)),
                text: dim_label(d),
                editable: d.editable,
                param,
            });
        }
    }
    out
}

/// Evaluate `fn_name` with `pinned`, lower the deliverable, and produce the 3D mesh
/// plus each view's (edges + driven dimensions). On a compile error, an absent
/// deliverable, or an OCCT failure, returns the diagnostics for the UI to show.
pub fn build_render(
    program: &Program,
    fn_name: &str,
    pinned: &BTreeMap<String, Quantity>,
    deflection: f64,
) -> Result<RenderData, Vec<Diagnostic>> {
    let ev = evaluate_for_configure(program, fn_name, pinned);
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

    // Enforce the part's `require(...)` constraints (the evaluator records whether each
    // holds, but the configure path skips the check phase). An out-of-range value would
    // otherwise lower to broken geometry — reject it cleanly so the UI keeps the last
    // good view and shows why, instead of "bugging around".
    let failed: Vec<Diagnostic> = design
        .requirements
        .iter()
        .filter(|r| !r.holds)
        .map(|r| Diagnostic::error(format!("requirement does not hold: {}", r.description), r.span))
        .collect();
    if !failed.is_empty() {
        return Err(failed);
    }

    let mut backend = OcctBackend::new();
    let (handle, _placements) = lower_shape_to(&design, &mut backend, root)?;

    let mesh = backend
        .triangulate(handle, deflection)
        .map_err(|e| vec![e.into_diagnostic(Span::new(0, 0))])?;

    let dims = driven_dimensions(&design, root);
    let mut views = Vec::with_capacity(PREVIEW_VIEWS.len());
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

    Ok(RenderData { mesh, views })
}
