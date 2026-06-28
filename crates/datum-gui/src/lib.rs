//! `datum-gui` — the native parametric configure window for datum cad.
//!
//! `datum configure <part.datum> -o <out.gen.datum>` opens a window to tune a part
//! function's arguments visually: a 3D view you orbit, 2D feature plans whose
//! dimensions are labeled with the source argument name, and a side table of every
//! argument. Saving writes the Go-style private-sibling wrapper.
//!
//! [`session::build_render`] is the egui-free render pipeline (testable headlessly);
//! the window modules render its output. The CLI validates the part (parse +
//! [`datum_core::configure::discover_args`]) and then calls [`launch`].

pub mod app;
pub mod session;
pub mod view2d;
pub mod view3d;

use datum_core::ast::Program;
use datum_core::configure::ArgModel;
use std::path::PathBuf;
use std::sync::Arc;

/// Open the configure window for an already-validated part function. The caller (the
/// CLI) has parsed the source and discovered `model`, so this only builds the app and
/// runs the native event loop.
pub fn launch(
    program: Program,
    fn_name: String,
    model: ArgModel,
    output: PathBuf,
) -> eframe::Result<()> {
    let app = app::ConfigureApp::new(Arc::new(program), fn_name, output, model);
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
