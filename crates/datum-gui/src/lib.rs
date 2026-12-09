//! `datum-gui` — the native parametric configure window for datum cad.
//!
//! `datum configure <part.datum> -o <out.gen.datum>` opens a window to tune a part
//! function's arguments visually: a 3D view you orbit, 2D feature plans whose
//! dimensions are labeled with the source argument name, and a side table of every
//! argument. Saving writes the Go-style private-sibling wrapper.
//!
//! [`session::build_render`] is the egui-free render pipeline (testable headlessly);
//! [`raster`] turns its output into RGB images (z-buffered 3D + dimensioned plans),
//! shared by the live window and the headless [`render_to_dir`] PNG export.

pub mod app;
pub mod raster;
pub mod session;
pub mod view2d;
pub mod view3d;

use datum_core::ast::Program;
use datum_core::configure::ArgModel;
use datum_core::diag::Diagnostic;
use datum_core::span::Span;
use datum_core::units::Quantity;
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::sync::Arc;

/// Open the configure window for an already-validated part function. The caller (the
/// CLI) has parsed the source and discovered `model`, so this only builds the app and
/// runs the native event loop.
///
/// `seed` is the pinned name→value map to pre-load — the re-parsed pins of an existing
/// generated wrapper at `-o` (plus any `--set` overrides), or `None` for a fresh open.
/// A seeded row opens pinned at its value; unseeded rows fall back to the default
/// free-pinned / derived-live pattern.
pub fn launch(
    program: Program,
    fn_name: String,
    model: ArgModel,
    output: PathBuf,
    seed: Option<BTreeMap<String, Quantity>>,
    calibration: datum_core::calibration::Calibration,
) -> eframe::Result<()> {
    let app = app::ConfigureApp::new(Arc::new(program), fn_name, output, model, seed, calibration);
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_inner_size([1280.0, 820.0])
            .with_title("datum configure"),
        ..Default::default()
    };
    eframe::run_native(
        "datum configure",
        options,
        Box::new(|_cc| Ok(Box::new(app) as Box<dyn eframe::App>)),
    )
}

/// Headless: render the part's 3D view + each feature plan to PNG files in `dir` (no
/// window). Returns the written paths. Backs `datum configure --render <dir>`, and
/// lets the renders be inspected without a display.
pub fn render_to_dir(
    program: &Program,
    fn_name: &str,
    pinned: &BTreeMap<String, Quantity>,
    dir: &Path,
    calibration: &datum_core::calibration::Calibration,
) -> Result<Vec<PathBuf>, Vec<Diagnostic>> {
    let rd = session::build_render(program, fn_name, pinned, 0.4, calibration)?;
    std::fs::create_dir_all(dir).map_err(io_diag)?;
    let cam = raster::Camera::default();

    let mut written = Vec::new();
    let p3d = dir.join("view3d.png");
    std::fs::write(&p3d, raster::mesh_png(&rd.mesh, &cam, 1000, 760)).map_err(io_diag)?;
    written.push(p3d);
    for v in &rd.views {
        let p = dir.join(format!("{:?}.png", v.view).to_lowercase());
        std::fs::write(&p, raster::plan_png(v, 760, 560)).map_err(io_diag)?;
        written.push(p);
    }
    Ok(written)
}

fn io_diag(e: std::io::Error) -> Vec<Diagnostic> {
    vec![Diagnostic::error(
        format!("cannot write render: {e}"),
        Span::new(0, 0),
    )]
}
