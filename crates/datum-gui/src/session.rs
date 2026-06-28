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
