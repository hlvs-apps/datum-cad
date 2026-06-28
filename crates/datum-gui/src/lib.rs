//! `datum-gui` — the native parametric configure window for datum cad.
//!
//! `datum configure <part.datum> -o <out.gen.datum>` opens a window to tune a part
//! function's arguments visually: a 3D view you orbit, 2D feature plans whose
//! dimensions are labeled with the source argument name, and a side table of every
//! argument. Saving writes the Go-style private-sibling wrapper.
//!
//! [`session::build_render`] is the egui-free render pipeline (testable headlessly);
//! the window modules render its output.

pub mod session;
