//! OpenCascade (OCCT) geometry backend for datum cad.
//!
//! [`OcctBackend`] implements [`datum_core::geom::GeometryBackend`] by delegating
//! to a thin, exception-safe C++ shim (see `src/shim.{h,cpp}`) over the cxx FFI.
//! It builds a real b-rep and exports valid STL / STEP.
//!
//! `datum-core` itself has NO dependency on OCCT; only this crate (pulled in by
//! the CLI behind the optional `occt` feature) links the kernel. The shim owns an
//! arena of shapes and only ever hands Rust a `usize` index, so no kernel pointer
//! crosses the FFI and OCCT failures arrive as [`Err`], never as a panic or UB.

use std::path::Path;

use datum_core::geom::{GeometryBackend, GeometryError, GeometryResult, Handle};

#[cxx::bridge(namespace = "datum_occt")]
mod ffi {
    unsafe extern "C++" {
        include!("src/shim.h");

        type OcctCtx;

        fn new_ctx() -> UniquePtr<OcctCtx>;

        fn cylinder(self: Pin<&mut OcctCtx>, diameter: f64, height: f64) -> Result<usize>;
        fn box3(self: Pin<&mut OcctCtx>, dx: f64, dy: f64, dz: f64) -> Result<usize>;
        fn cut(self: Pin<&mut OcctCtx>, a: usize, b: usize) -> Result<usize>;
        fn fuse(self: Pin<&mut OcctCtx>, a: usize, b: usize) -> Result<usize>;
        fn translate(
            self: Pin<&mut OcctCtx>,
            h: usize,
            dx: f64,
            dy: f64,
            dz: f64,
        ) -> Result<usize>;
        fn compound(self: Pin<&mut OcctCtx>, parts: &[usize]) -> Result<usize>;
        fn write_step(self: Pin<&mut OcctCtx>, h: usize, path: &str) -> Result<()>;
        fn write_stl(
            self: Pin<&mut OcctCtx>,
            h: usize,
            path: &str,
            deflection: f64,
        ) -> Result<usize>;
    }
}

/// A real OpenCascade geometry backend.
pub struct OcctBackend {
    ctx: cxx::UniquePtr<ffi::OcctCtx>,
}

impl OcctBackend {
    /// Create a fresh backend with an empty shape arena.
    pub fn new() -> Self {
        OcctBackend {
            ctx: ffi::new_ctx(),
        }
    }
}

impl Default for OcctBackend {
    fn default() -> Self {
        Self::new()
    }
}

/// Map a cxx exception (an OCCT failure surfaced across the FFI) to a datum
/// [`GeometryError`].
fn err(e: cxx::Exception) -> GeometryError {
    GeometryError::new(e.what())
}

/// A `Path` must be valid UTF-8 to cross the cxx boundary as `&str`.
fn path_str(path: &Path) -> GeometryResult<&str> {
    path.to_str()
        .ok_or_else(|| GeometryError::new(format!("non-UTF-8 path: {}", path.display())))
}

impl GeometryBackend for OcctBackend {
    fn cylinder(&mut self, diameter: f64, height: f64) -> GeometryResult<Handle> {
        self.ctx
            .pin_mut()
            .cylinder(diameter, height)
            .map(Handle)
            .map_err(err)
    }

    fn box3(&mut self, dx: f64, dy: f64, dz: f64) -> GeometryResult<Handle> {
        self.ctx.pin_mut().box3(dx, dy, dz).map(Handle).map_err(err)
    }

    fn cut(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
        self.ctx.pin_mut().cut(a.0, b.0).map(Handle).map_err(err)
    }

    fn fuse(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
        self.ctx.pin_mut().fuse(a.0, b.0).map(Handle).map_err(err)
    }

    fn translate(&mut self, h: Handle, dx: f64, dy: f64, dz: f64) -> GeometryResult<Handle> {
        self.ctx
            .pin_mut()
            .translate(h.0, dx, dy, dz)
            .map(Handle)
            .map_err(err)
    }

    fn compound(&mut self, parts: &[Handle]) -> GeometryResult<Handle> {
        let idx: Vec<usize> = parts.iter().map(|h| h.0).collect();
        self.ctx.pin_mut().compound(&idx).map(Handle).map_err(err)
    }

    fn write_step(&mut self, h: Handle, path: &Path) -> GeometryResult<()> {
        let p = path_str(path)?;
        self.ctx.pin_mut().write_step(h.0, p).map_err(err)
    }

    fn write_stl(&mut self, h: Handle, path: &Path, linear_deflection: f64) -> GeometryResult<usize> {
        let p = path_str(path)?;
        self.ctx
            .pin_mut()
            .write_stl(h.0, p, linear_deflection)
            .map_err(err)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tmp(name: &str) -> std::path::PathBuf {
        std::env::temp_dir().join(format!("datum_occt_test_{name}"))
    }

    #[test]
    fn cylinder_with_bore_exports_valid_stl_and_step() {
        let mut b = OcctBackend::new();
        let blank = b.cylinder(20.0, 6.0).expect("cylinder");
        let cutter = b.cylinder(8.0, 8.0).expect("cutter");
        let cutter = b.translate(cutter, 0.0, 0.0, -1.0).expect("translate");
        let tube = b.cut(blank, cutter).expect("cut");

        let stl = tmp("bushing.stl");
        let tris = b.write_stl(tube, &stl, 0.1).expect("write stl");
        assert!(tris > 0, "expected triangles, got {tris}");
        let stl_bytes = std::fs::read(&stl).expect("read stl");
        assert!(!stl_bytes.is_empty(), "stl is empty");
        assert!(
            stl_bytes.starts_with(b"solid"),
            "ascii STL should start with `solid`"
        );

        let step = tmp("bushing.step");
        b.write_step(tube, &step).expect("write step");
        let step_text = std::fs::read_to_string(&step).expect("read step");
        assert!(
            step_text.contains("ISO-10303-21"),
            "STEP should contain the ISO-10303-21 header"
        );

        let _ = std::fs::remove_file(&stl);
        let _ = std::fs::remove_file(&step);
    }

    #[test]
    fn fuse_and_compound_work() {
        let mut b = OcctBackend::new();
        let a = b.cylinder(10.0, 5.0).expect("a");
        let c = b.cylinder(10.0, 5.0).expect("c");
        let c = b.translate(c, 3.0, 0.0, 0.0).expect("translate");
        b.fuse(a, c).expect("fuse");

        let p = b.cylinder(4.0, 4.0).expect("p");
        let q = b.cylinder(4.0, 4.0).expect("q");
        let q = b.translate(q, 20.0, 0.0, 0.0).expect("translate q");
        b.compound(&[p, q]).expect("compound");
    }

    #[test]
    fn negative_dimensions_are_rejected_not_crashing() {
        let mut b = OcctBackend::new();
        assert!(b.cylinder(-1.0, 5.0).is_err());
        assert!(b.cylinder(5.0, 0.0).is_err());
        assert!(b.box3(1.0, -2.0, 3.0).is_err());
    }

    #[test]
    fn out_of_range_handle_is_an_error() {
        let mut b = OcctBackend::new();
        assert!(b.cut(Handle(99), Handle(100)).is_err());
    }
}
