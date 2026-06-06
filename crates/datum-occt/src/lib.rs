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
        fn gear_prism(
            self: Pin<&mut OcctCtx>,
            pts: &[f64],
            height: f64,
            twist: f64,
        ) -> Result<usize>;
        fn extrude(
            self: Pin<&mut OcctCtx>,
            ops: &[f64],
            plane: i32,
            height: f64,
            twist: f64,
        ) -> Result<usize>;
        fn revolve(
            self: Pin<&mut OcctCtx>,
            ops: &[f64],
            plane: i32,
            angle: f64,
        ) -> Result<usize>;
        fn loft(
            self: Pin<&mut OcctCtx>,
            ops: &[f64],
            lengths: &[usize],
            zs: &[f64],
        ) -> Result<usize>;
        fn cut(self: Pin<&mut OcctCtx>, a: usize, b: usize) -> Result<usize>;
        fn fuse(self: Pin<&mut OcctCtx>, a: usize, b: usize) -> Result<usize>;
        fn translate(
            self: Pin<&mut OcctCtx>,
            h: usize,
            dx: f64,
            dy: f64,
            dz: f64,
        ) -> Result<usize>;
        fn rotate_z(self: Pin<&mut OcctCtx>, h: usize, angle: f64) -> Result<usize>;
        fn compound(self: Pin<&mut OcctCtx>, parts: &[usize]) -> Result<usize>;
        fn distance(self: Pin<&mut OcctCtx>, a: usize, b: usize) -> Result<f64>;
        fn common_volume(self: Pin<&mut OcctCtx>, a: usize, b: usize) -> Result<f64>;
        fn volume(self: Pin<&mut OcctCtx>, h: usize) -> Result<f64>;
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

    fn gear_prism(
        &mut self,
        profile: &[(f64, f64)],
        height: f64,
        twist: f64,
    ) -> GeometryResult<Handle> {
        let mut flat = Vec::with_capacity(profile.len() * 2);
        for (x, y) in profile {
            flat.push(*x);
            flat.push(*y);
        }
        self.ctx
            .pin_mut()
            .gear_prism(&flat, height, twist)
            .map(Handle)
            .map_err(err)
    }

    fn extrude(
        &mut self,
        profile: &datum_core::sketch::Sketch,
        height: f64,
        twist: f64,
    ) -> GeometryResult<Handle> {
        // plane 0 = XY: (u, v) -> (X, Y), sweep +Z.
        let ops = profile.encode();
        self.ctx
            .pin_mut()
            .extrude(&ops, 0, height, twist)
            .map(Handle)
            .map_err(err)
    }

    fn revolve(
        &mut self,
        profile: &datum_core::sketch::Sketch,
        angle: f64,
    ) -> GeometryResult<Handle> {
        // plane 1 = XZ: (u, v) -> (X = radius, Z = height), revolve about +Z.
        let ops = profile.encode();
        self.ctx
            .pin_mut()
            .revolve(&ops, 1, angle)
            .map(Handle)
            .map_err(err)
    }

    fn loft(&mut self, sections: &[(datum_core::sketch::Sketch, f64)]) -> GeometryResult<Handle> {
        // Concatenate each section's opcode stream; carry per-section lengths and
        // z-heights alongside so the shim can split the concatenation back out.
        let mut ops = Vec::new();
        let mut lengths = Vec::with_capacity(sections.len());
        let mut zs = Vec::with_capacity(sections.len());
        for (profile, z) in sections {
            let enc = profile.encode();
            lengths.push(enc.len());
            zs.push(*z);
            ops.extend_from_slice(&enc);
        }
        self.ctx
            .pin_mut()
            .loft(&ops, &lengths, &zs)
            .map(Handle)
            .map_err(err)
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

    fn rotate_z(&mut self, h: Handle, angle: f64) -> GeometryResult<Handle> {
        self.ctx.pin_mut().rotate_z(h.0, angle).map(Handle).map_err(err)
    }

    fn compound(&mut self, parts: &[Handle]) -> GeometryResult<Handle> {
        let idx: Vec<usize> = parts.iter().map(|h| h.0).collect();
        self.ctx.pin_mut().compound(&idx).map(Handle).map_err(err)
    }

    fn distance(&mut self, a: Handle, b: Handle) -> GeometryResult<f64> {
        self.ctx.pin_mut().distance(a.0, b.0).map_err(err)
    }

    fn common_volume(&mut self, a: Handle, b: Handle) -> GeometryResult<f64> {
        self.ctx.pin_mut().common_volume(a.0, b.0).map_err(err)
    }

    fn volume(&mut self, h: Handle) -> GeometryResult<f64> {
        self.ctx.pin_mut().volume(h.0).map_err(err)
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
    fn gear_prism_extrudes_a_profile_to_a_solid_with_volume() {
        // A straight prism (zero twist) of a real involute gear profile is a solid
        // with positive volume; a helical (twisted) extrude of the same profile is
        // also a valid solid. Determinism caveat: assert structure, never bytes.
        use datum_core::gear::involute_profile;
        let profile = involute_profile(2.0, 12, 20.0_f64.to_radians());

        let mut b = OcctBackend::new();
        let spur = b.gear_prism(&profile, 6.0, 0.0).expect("spur prism");
        let v_spur = b.volume(spur).expect("spur volume");
        assert!(v_spur > 0.0, "a gear prism has positive volume, got {v_spur}");

        let helical = b
            .gear_prism(&profile, 10.0, 0.3)
            .expect("helical loft (twist 0.3 rad)");
        let v_hel = b.volume(helical).expect("helical volume");
        assert!(v_hel > 0.0, "a helical gear has positive volume, got {v_hel}");

        // The straight prism exports a valid STL with many triangles (teeth).
        let stl = tmp("gear.stl");
        let tris = b.write_stl(spur, &stl, 0.1).expect("write gear stl");
        assert!(tris > 50, "a toothed gear has many triangles, got {tris}");
        let bytes = std::fs::read(&stl).expect("read stl");
        assert!(bytes.starts_with(b"solid"), "ascii STL starts with `solid`");
        let _ = std::fs::remove_file(&stl);
    }

    #[test]
    fn gear_prism_rejects_a_degenerate_profile_not_crashing() {
        let mut b = OcctBackend::new();
        // Too few points.
        assert!(b.gear_prism(&[(0.0, 0.0), (1.0, 0.0)], 5.0, 0.0).is_err());
        // Non-finite height / twist.
        let sq = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)];
        assert!(b.gear_prism(&sq, f64::INFINITY, 0.0).is_err());
        assert!(b.gear_prism(&sq, 5.0, f64::NAN).is_err());
        assert!(b.gear_prism(&sq, -1.0, 0.0).is_err());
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
    fn separated_cylinders_have_positive_distance_and_zero_common_volume() {
        // Two unit-diameter cylinders, centers 10mm apart on +X. Radius 0.5 each,
        // so the gap between surfaces is 10 - 0.5 - 0.5 = 9.0mm.
        let mut b = OcctBackend::new();
        let a = b.cylinder(1.0, 5.0).expect("a");
        let c = b.cylinder(1.0, 5.0).expect("c");
        let c = b.translate(c, 10.0, 0.0, 0.0).expect("translate");

        let dist = b.distance(a, c).expect("distance");
        // Determinism caveat: assert a tolerance band, never bit-exact equality.
        assert!(
            (dist - 9.0).abs() < 1e-6,
            "expected ~9.0mm clearance, got {dist}"
        );

        let vol = b.common_volume(a, c).expect("common_volume");
        assert!(
            vol < 1e-9,
            "separated solids must have ~zero common volume, got {vol}"
        );
    }

    #[test]
    fn overlapping_cylinders_have_zero_distance_and_positive_common_volume() {
        // Two diameter-10 cylinders, centers 4mm apart on +X: they interpenetrate.
        let mut b = OcctBackend::new();
        let a = b.cylinder(10.0, 5.0).expect("a");
        let c = b.cylinder(10.0, 5.0).expect("c");
        let c = b.translate(c, 4.0, 0.0, 0.0).expect("translate");

        let dist = b.distance(a, c).expect("distance");
        assert!(
            dist < 1e-9,
            "overlapping solids touch, distance must be ~0, got {dist}"
        );

        let vol = b.common_volume(a, c).expect("common_volume");
        assert!(
            vol > 1.0,
            "overlapping solids must have positive common volume, got {vol}"
        );
    }

    #[test]
    fn single_solid_volume_matches_the_analytic_value() {
        // A diameter-10, height-5 cylinder has volume pi*r^2*h = pi*25*5 ~= 392.7.
        // The new `volume` shim measures it (BRepGProp::VolumeProperties + Mass).
        // Determinism caveat: a tolerance band, never bit-exact equality.
        let mut b = OcctBackend::new();
        let c = b.cylinder(10.0, 5.0).expect("cylinder");
        let vol = b.volume(c).expect("volume");
        let expected = std::f64::consts::PI * 25.0 * 5.0;
        assert!(
            (vol - expected).abs() < 1e-3,
            "cylinder volume should be ~{expected}, got {vol}"
        );
        assert!(vol > 0.0, "volume must be positive");
    }

    #[test]
    fn volume_of_a_tube_is_the_bored_difference() {
        // An outer cylinder (d=20, h=10) with a coaxial d=8 through-bore: the volume
        // is the annulus pi/4 * (20^2 - 8^2) * 10. A real measurement of the boolean
        // result (not a fabricated figure).
        let mut b = OcctBackend::new();
        let blank = b.cylinder(20.0, 10.0).expect("blank");
        let cutter = b.cylinder(8.0, 12.0).expect("cutter");
        let cutter = b.translate(cutter, 0.0, 0.0, -1.0).expect("translate");
        let tube = b.cut(blank, cutter).expect("cut");
        let vol = b.volume(tube).expect("volume");
        let expected = std::f64::consts::PI / 4.0 * (400.0 - 64.0) * 10.0;
        assert!(
            (vol - expected).abs() < 1e-2,
            "tube volume should be ~{expected}, got {vol}"
        );
    }

    #[test]
    fn volume_of_an_out_of_range_handle_is_an_error_not_a_panic() {
        let mut b = OcctBackend::new();
        assert!(b.volume(Handle(99)).is_err());
    }

    #[test]
    fn negative_dimensions_are_rejected_not_crashing() {
        let mut b = OcctBackend::new();
        assert!(b.cylinder(-1.0, 5.0).is_err());
        assert!(b.cylinder(5.0, 0.0).is_err());
        assert!(b.box3(1.0, -2.0, 3.0).is_err());
    }

    #[test]
    fn non_finite_dimensions_are_rejected_not_crashing() {
        // A bare `> 0` guard lets +Infinity through; an infinite diameter would
        // build a radius-Infinity solid that HANGS a later boolean/measurement.
        // NaN was always rejected (NaN > 0 is false); assert both, for cylinder,
        // box, and the STL deflection.
        let mut b = OcctBackend::new();
        assert!(b.cylinder(f64::INFINITY, 5.0).is_err());
        assert!(b.cylinder(5.0, f64::INFINITY).is_err());
        assert!(b.cylinder(f64::NAN, 5.0).is_err());
        assert!(b.box3(f64::INFINITY, 2.0, 3.0).is_err());
        assert!(b.box3(1.0, f64::NAN, 3.0).is_err());
    }

    #[test]
    fn non_finite_translate_offset_is_rejected_not_a_segfault() {
        // A NaN/Infinity translate offset positions a shape at a non-finite
        // coordinate; feeding that into distance()/common_volume() FAULTS (SIGSEGV)
        // deep inside OCCT — an OS signal that bypasses every C++ catch. The shim
        // must reject the offset at the boundary so it surfaces as a clean Err and
        // the process survives. (If this regresses, the test process dies with
        // SIGSEGV rather than failing an assert — which is itself the signal.)
        let mut b = OcctBackend::new();
        let a = b.cylinder(2.0, 2.0).expect("a");
        let c = b.cylinder(2.0, 2.0).expect("c");
        assert!(b.translate(c, f64::NAN, 0.0, 0.0).is_err());
        assert!(b.translate(c, f64::INFINITY, 0.0, 0.0).is_err());
        assert!(b.translate(c, 0.0, f64::NEG_INFINITY, 0.0).is_err());
        // A finite offset still works, and measuring the placed shape is fine.
        let placed = b.translate(c, 10.0, 0.0, 0.0).expect("finite translate");
        assert!(b.distance(a, placed).is_ok());
        assert!(b.common_volume(a, placed).is_ok());
    }

    #[test]
    fn out_of_range_handle_is_an_error() {
        let mut b = OcctBackend::new();
        assert!(b.cut(Handle(99), Handle(100)).is_err());
        // fuse over a bad handle is also a clean Err, never a crash (the at() guard
        // throws before the boolean runs).
        assert!(b.fuse(Handle(99), Handle(100)).is_err());
    }

    #[test]
    fn degenerate_boolean_is_a_clean_err_or_empty_not_a_crash() {
        // FIX D: cut/fuse now Build()/IsDone()/IsNull-check before pushing, so a
        // degenerate boolean surfaces as a clean Err (or a measurable empty result),
        // NEVER a bad shape that FAULTS past the FFI later. We exercise:
        //   - a self-cut (a solid cut by an identical solid -> empty result): must
        //     NOT crash; whatever it returns (Err, or an Ok empty solid) is fine, and
        //     if Ok its measured volume is ~0 (a valid, finite measurement).
        //   - a fuse of two coincident solids: must complete cleanly with a positive
        //     volume (a valid result must NOT be falsely rejected by the new guards).
        // (The same-diameter-bore degenerate case is rejected upstream in datum-core,
        // so this is defense-in-depth; the test asserts the shim does not signal.)
        let mut b = OcctBackend::new();

        let a = b.cylinder(10.0, 5.0).expect("a");
        let a2 = b.cylinder(10.0, 5.0).expect("a2 (identical, coincident)");
        // Self-cut: identical solids -> the difference is empty. The process must
        // survive (no SIGSEGV); the result is either a clean Err or a finite,
        // ~zero-volume empty solid.
        match b.cut(a, a2) {
            Ok(empty) => {
                let v = b.volume(empty).expect("empty-cut volume is a finite measurement");
                assert!(v.is_finite() && v < 1e-6, "an empty cut has ~0 volume, got {v}");
            }
            Err(_) => { /* a clean Err is equally acceptable — the point is no crash */ }
        }

        // A legitimately-valid fuse of two coincident solids must NOT be rejected by
        // the new IsDone/IsNull guards: it completes with a positive volume.
        let c = b.cylinder(10.0, 5.0).expect("c");
        let d = b.cylinder(10.0, 5.0).expect("d (coincident)");
        let fused = b.fuse(c, d).expect("a valid fuse must succeed, not be falsely rejected");
        let vf = b.volume(fused).expect("fused volume");
        assert!(vf > 1.0, "a valid fuse has positive volume, got {vf}");
    }

    // --- M9b: sketch-driven solids (extrude / revolve / loft) ----------------
    use datum_core::sketch::{PathSeg, Point2, Sketch};

    fn pt(x: f64, y: f64) -> Point2 {
        Point2::new(x, y)
    }

    #[test]
    fn extrude_circle_is_a_cylinder_of_the_right_volume() {
        // extrude(circle(20mm), 12mm, 0) == cylinder(20, 12): volume = pi*r^2*h.
        // The cylinder bridge — exact circle edge, not a polygon. Determinism caveat:
        // a tolerance band, never bit-exact.
        let mut b = OcctBackend::new();
        let h = b.extrude(&Sketch::circle(20.0), 12.0, 0.0).expect("extrude circle");
        let vol = b.volume(h).expect("volume");
        let expected = std::f64::consts::PI * 100.0 * 12.0;
        assert!(
            (vol - expected).abs() / expected < 1e-3,
            "extruded circle volume should be ~{expected}, got {vol}"
        );
        assert!(vol > 0.0, "volume must be positive");
    }

    #[test]
    fn extrude_a_path_with_an_arc_makes_a_positive_volume_solid() {
        // The bracket-style profile: lines + a rounded corner (arc). Exact edges.
        let profile = Sketch::path(
            pt(0.0, 0.0),
            vec![
                PathSeg::Line(pt(40.0, 0.0)),
                PathSeg::Line(pt(40.0, 10.0)),
                PathSeg::Arc {
                    mid: pt(28.0, 18.0),
                    end: pt(10.0, 20.0),
                },
                PathSeg::Line(pt(0.0, 20.0)),
            ],
        );
        let mut b = OcctBackend::new();
        let h = b.extrude(&profile, 4.0, 0.0).expect("extrude bracket");
        let vol = b.volume(h).expect("volume");
        assert!(vol > 0.0, "an extruded bracket has positive volume, got {vol}");

        // It also exports a valid STL.
        let stl = tmp("bracket.stl");
        let tris = b.write_stl(h, &stl, 0.2).expect("write stl");
        assert!(tris > 0, "expected triangles, got {tris}");
        let _ = std::fs::remove_file(&stl);
    }

    #[test]
    fn twisted_extrude_makes_a_positive_volume_solid() {
        // A non-zero twist exercises the helical ThruSections path.
        let profile = Sketch::path(
            pt(-5.0, -5.0),
            vec![
                PathSeg::Line(pt(5.0, -5.0)),
                PathSeg::Line(pt(5.0, 5.0)),
                PathSeg::Line(pt(-5.0, 5.0)),
            ],
        );
        let mut b = OcctBackend::new();
        let h = b.extrude(&profile, 20.0, 0.5).expect("twisted extrude");
        let vol = b.volume(h).expect("volume");
        assert!(vol > 0.0, "a twisted prism has positive volume, got {vol}");
    }

    #[test]
    fn revolve_an_off_axis_rectangle_makes_a_positive_volume_solid() {
        // An L/rectangle profile strictly off the +Z axis (u = radius in [6, 14]).
        // revolve(360deg) about +Z gives a ring/collar with positive volume.
        let profile = Sketch::path(
            pt(6.0, 0.0),
            vec![
                PathSeg::Line(pt(14.0, 0.0)),
                PathSeg::Line(pt(14.0, 4.0)),
                PathSeg::Line(pt(8.0, 4.0)),
                PathSeg::Line(pt(8.0, 20.0)),
                PathSeg::Line(pt(6.0, 20.0)),
            ],
        );
        let mut b = OcctBackend::new();
        let h = b.revolve(&profile, 2.0 * std::f64::consts::PI).expect("revolve");
        let vol = b.volume(h).expect("volume");
        assert!(vol > 0.0, "a revolved collar has positive volume, got {vol}");

        // It exports a valid STEP (exact surfaces of revolution).
        let step = tmp("collar.step");
        b.write_step(h, &step).expect("write step");
        let text = std::fs::read_to_string(&step).expect("read step");
        assert!(text.contains("ISO-10303-21"), "STEP header missing");
        let _ = std::fs::remove_file(&step);
    }

    #[test]
    fn loft_two_circles_at_different_z_makes_a_positive_volume_solid() {
        // A round-to-round reducer: Ø20 at z=0, Ø12 at z=30.
        let sections = vec![(Sketch::circle(20.0), 0.0), (Sketch::circle(12.0), 30.0)];
        let mut b = OcctBackend::new();
        let h = b.loft(&sections).expect("loft");
        let vol = b.volume(h).expect("volume");
        assert!(vol > 0.0, "a lofted reducer has positive volume, got {vol}");
    }

    #[test]
    fn degenerate_or_empty_sketch_solids_are_clean_errors_not_crashes() {
        let mut b = OcctBackend::new();
        // An empty opcode stream cannot reach the trait method (a Sketch always
        // encodes >= 1 opcode), so exercise the failure paths the shim guards:
        // a non-positive extrude height, a non-finite twist, a zero revolve angle,
        // and a single-section loft. None may crash; all must be Err.
        let sq = Sketch::path(
            pt(0.0, 0.0),
            vec![
                PathSeg::Line(pt(10.0, 0.0)),
                PathSeg::Line(pt(10.0, 10.0)),
                PathSeg::Line(pt(0.0, 10.0)),
            ],
        );
        assert!(b.extrude(&sq, 0.0, 0.0).is_err(), "zero height must be Err");
        assert!(b.extrude(&sq, -1.0, 0.0).is_err(), "negative height must be Err");
        assert!(b.extrude(&sq, 5.0, f64::NAN).is_err(), "NaN twist must be Err");
        assert!(b.extrude(&sq, f64::INFINITY, 0.0).is_err(), "inf height must be Err");
        assert!(b.revolve(&sq, 0.0).is_err(), "zero revolve angle must be Err");
        assert!(b.revolve(&sq, f64::NAN).is_err(), "NaN revolve angle must be Err");
        // A single-section loft is rejected by the shim (needs >= 2).
        assert!(
            b.loft(&[(Sketch::circle(10.0), 0.0)]).is_err(),
            "a single-section loft must be Err"
        );
    }
}
