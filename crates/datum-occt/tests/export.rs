//! End-to-end M1 export tests: compile a `.datum` source (the shipped examples),
//! lower the IR through the real OCCT backend, and assert the exported STL/STEP
//! are structurally valid.
//!
//! Per the design doc's determinism caveat, these assert STRUCTURE (file exists,
//! non-empty, valid header, triangle/entity counts > 0), never byte-identity —
//! OCCT geometry is not guaranteed bit-reproducible across platforms.

use datum_core::geom::{lower, lower_standard_part, EdgeKey, FaceKey, GeometryBackend};
use datum_core::pipeline::{compile, compile_path};
use datum_core::span::Span;
use datum_core::standard;
use datum_occt::OcctBackend;
use std::path::PathBuf;

/// Validate the exported STL/STEP of an already-compiled design (LANGUAGE v2: a
/// design comes either from an embedded single-file source via [`compile`] or from
/// a module DIRECTORY on disk via [`compile_path`]).
fn validate_design(design: &datum_core::ir::Design, name: &str) {
    let mut backend = OcctBackend::new();
    let handle = lower(design, &mut backend).expect("lowering should succeed");

    let dir = std::env::temp_dir();
    let stl = dir.join(format!("datum_m1_export_{name}.stl"));
    let step = dir.join(format!("datum_m1_export_{name}.step"));

    let tris = backend.write_stl(handle, &stl, 0.1).expect("STL export");
    assert!(tris > 0, "`{name}` STL should have triangles, got {tris}");
    let stl_bytes = std::fs::read(&stl).expect("read STL");
    assert!(stl_bytes.len() > 100, "`{name}` STL suspiciously small");
    assert!(
        stl_bytes.starts_with(b"solid"),
        "`{name}` ASCII STL should start with `solid`"
    );

    backend.write_step(handle, &step).expect("STEP export");
    let step_text = std::fs::read_to_string(&step).expect("read STEP");
    assert!(
        step_text.contains("ISO-10303-21"),
        "`{name}` STEP should contain the ISO-10303-21 header"
    );
    assert!(
        step_text.contains("MANIFOLD_SOLID_BREP")
            || step_text.contains("CLOSED_SHELL")
            || step_text.contains("ADVANCED_BREP_SHAPE_REPRESENTATION"),
        "`{name}` STEP should contain b-rep entities"
    );

    let _ = std::fs::remove_file(&stl);
    let _ = std::fs::remove_file(&step);
}

/// Compile an embedded single-FILE example source (LANGUAGE v2: a `fn main` with a
/// process default + `emit`) and validate its export.
fn build_and_validate(src: &str, name: &str) {
    let result = compile(src);
    assert!(
        result.accepted(),
        "compile of `{name}` failed: {:?}",
        result.diagnostics
    );
    let design = result
        .design
        .as_ref()
        .unwrap_or_else(|| panic!("`{name}` compiled but produced no IR"));
    validate_design(design, name);
}

/// Compile a shipped example ENTRY by on-disk path — a single `.datum` FILE or a v2
/// module DIRECTORY (e.g. `gear_pair/`, which `include_str!` cannot embed) — and
/// validate its export. `CARGO_MANIFEST_DIR` points at the `datum-occt` crate, so the
/// examples sit two directories up.
fn build_and_validate_path(name: &str) {
    let path = PathBuf::from(format!(
        "{}/../../examples/{}",
        env!("CARGO_MANIFEST_DIR"),
        name
    ));
    let result = compile_path(&path);
    assert!(
        result.accepted(),
        "compile of `{name}` failed: {:?}",
        result.diagnostics
    );
    let design = result
        .design
        .as_ref()
        .unwrap_or_else(|| panic!("`{name}` compiled but produced no IR"));
    validate_design(design, name);
}

#[test]
fn bushing_example_exports_valid_stl_and_step() {
    build_and_validate(include_str!("../../../examples/bushing.datum"), "bushing");
}

#[test]
fn box_plate_example_exports_valid_stl_and_step() {
    build_and_validate(
        include_str!("../../../examples/box_plate.datum"),
        "box_plate",
    );
}

#[test]
fn box_volume_equals_extent_product() {
    // The `box(x, y, z)` builder lowers to OCCT `box3`, whose volume must be the
    // exact extent product (within meshing/float tolerance). 60 x 40 x 5 mm =
    // 12_000 mm^3. This is the M1 "real geometry, not a stub" check for box.
    let src = r#"
        fn main() { process fdm; emit b(); }
        fn b() -> Solid {
            return box(60.0mm, 40.0mm, 5.0mm);
        }
    "#;
    let result = compile(src);
    assert!(
        result.accepted(),
        "compile of box volume program failed: {:?}",
        result.diagnostics
    );
    let design = result.design.as_ref().expect("box program produced IR");

    let mut backend = OcctBackend::new();
    let handle = lower(design, &mut backend).expect("box should lower");
    let vol = backend.volume(handle).expect("OCCT measures box volume");
    let expected = 60.0 * 40.0 * 5.0; // 12_000 mm^3
    assert!(
        (vol - expected).abs() < 1e-3,
        "box volume {vol} should equal extent product {expected}"
    );
}

#[test]
fn cut_volume_equals_base_minus_overlap() {
    // `cut(base, tool)` lowers to the OCCT boolean DIFFERENCE. A 20x20x20 base
    // (8_000 mm^3) with a 10x10x30 tool sharing the origin corner removes exactly
    // the overlap column (10x10x20 = 2_000 mm^3; the tool's z 20..30 is outside the
    // base), so the carved solid is 8_000 - 2_000 = 6_000 mm^3. This is the M1
    // "real boolean, not a stub" check for the general subtraction primitive.
    let src = r#"
        fn main() { process fdm; emit carved(); }
        fn carved() -> Solid {
            let base = box(20.0mm, 20.0mm, 20.0mm);
            let tool = box(10.0mm, 10.0mm, 30.0mm);
            return cut(base, tool);
        }
    "#;
    let result = compile(src);
    assert!(
        result.accepted(),
        "compile of cut volume program failed: {:?}",
        result.diagnostics
    );
    let design = result.design.as_ref().expect("cut program produced IR");

    let mut backend = OcctBackend::new();
    let handle = lower(design, &mut backend).expect("cut should lower");
    let vol = backend.volume(handle).expect("OCCT measures cut volume");
    let base_volume = 20.0 * 20.0 * 20.0; // 8_000 mm^3
    let overlap_volume = 10.0 * 10.0 * 20.0; // 2_000 mm^3 (tool ∩ base)
    let expected = base_volume - overlap_volume; // 6_000 mm^3
    assert!(
        (vol - expected).abs() < expected * 1e-6,
        "cut volume {vol} should equal base − overlap {expected}"
    );
}

#[test]
fn degenerate_cut_that_removes_nothing_is_e0468() {
    // A `cut` whose tool MISSES the base removes no material — a degenerate, silent
    // no-op that must be a LOUD localized diagnostic (E0468), never an unchanged
    // solid the author believes was carved. The tool box is `move`d 50mm away in +X
    // so it never overlaps the 20mm base.
    let src = r#"
        fn main() { process fdm; emit carved(); }
        fn carved() -> Solid {
            let base = box(20.0mm, 20.0mm, 20.0mm);
            let tool = move(box(10.0mm, 10.0mm, 10.0mm), 50.0mm, 0.0mm, 0.0mm);
            return cut(base, tool);
        }
    "#;
    let result = compile(src);
    assert!(
        result.accepted(),
        "the program itself type-checks; the degenerate cut is a LOWERING error: {:?}",
        result.diagnostics
    );
    let design = result.design.as_ref().expect("cut program produced IR");

    let mut backend = OcctBackend::new();
    let err = lower(design, &mut backend).expect_err("a no-op cut must fail to lower");
    assert!(
        err.iter().any(|d| d.code.as_deref() == Some("E0468")),
        "expected E0468 for a cut that removes nothing, got: {:?}",
        err.iter().map(|d| &d.code).collect::<Vec<_>>()
    );
}

#[test]
fn fuse_volume_equals_combined_minus_overlap() {
    // `fuse(a, b)` lowers to the OCCT boolean UNION welded into ONE solid. Two
    // 20x20x20 boxes (8_000 mm^3 each) overlapping by a 10x20x20 = 4_000 mm^3 column
    // (box B moved +10 in X) weld into a single body of 8_000 + 8_000 − 4_000 =
    // 12_000 mm^3. A `union`/compound of the same pair would DOUBLE-COUNT the overlap
    // (16_000 mm^3), so this volume proves the fuse WELDED (one solid), not compounded.
    let src = r#"
        fn main() { process fdm; emit welded(); }
        fn welded() -> Solid {
            let a = box(20.0mm, 20.0mm, 20.0mm);
            let b = move(box(20.0mm, 20.0mm, 20.0mm), 10.0mm, 0.0mm, 0.0mm);
            return fuse(a, b);
        }
    "#;
    let result = compile(src);
    assert!(
        result.accepted(),
        "compile of fuse volume program failed: {:?}",
        result.diagnostics
    );
    let design = result.design.as_ref().expect("fuse program produced IR");

    let mut backend = OcctBackend::new();
    let handle = lower(design, &mut backend).expect("fuse should lower");
    let vol = backend.volume(handle).expect("OCCT measures fuse volume");
    let box_volume = 20.0 * 20.0 * 20.0; // 8_000 mm^3 each
    let overlap_volume = 10.0 * 20.0 * 20.0; // 4_000 mm^3 (a ∩ b)
    let expected = 2.0 * box_volume - overlap_volume; // 12_000 mm^3 (welded, overlap once)
    assert!(
        (vol - expected).abs() < expected * 1e-6,
        "fuse volume {vol} should equal combined − overlap {expected} (a welded single \
         solid, NOT a compound that double-counts the overlap)"
    );
}

#[test]
fn revolve_disc_example_exports_valid_stl_and_step() {
    // The `revolve` builder, end to end: the disc example exports a valid solid of
    // revolution as STL/STEP.
    build_and_validate(
        include_str!("../../../examples/revolve_disc.datum"),
        "revolve_disc",
    );
}

#[test]
fn revolve_full_turn_volume_is_the_analytic_disc() {
    // `revolve(width, height, angle, axis)` lowers to OCCT `revolve`. A FULL 2π turn
    // of a `width`x`height` section (inner edge on the axis) is a solid disc of
    // radius `width` and height `height`, so its volume is the analytic
    // π·width²·height (within meshing/float tolerance — cylinder/disc volume is an
    // exact b-rep measure). This is the M1 "real geometry, not a stub" check for
    // revolve. 20mm radius, 6mm thick => π·20²·6.
    let src = r#"
        fn main() { process fdm; emit d(); }
        fn d() -> Solid {
            let axis: Axis = datum_z();
            return revolve(20.0mm, 6.0mm, 360deg, axis);
        }
    "#;
    let result = compile(src);
    assert!(
        result.accepted(),
        "compile of revolve volume program failed: {:?}",
        result.diagnostics
    );
    let design = result.design.as_ref().expect("revolve program produced IR");

    let mut backend = OcctBackend::new();
    let handle = lower(design, &mut backend).expect("revolve should lower");
    let vol = backend
        .volume(handle)
        .expect("OCCT measures revolve volume");
    let expected = std::f64::consts::PI * 20.0 * 20.0 * 6.0; // π·r²·h
    assert!(
        (vol - expected).abs() < expected * 1e-3,
        "full-turn revolve volume {vol} should equal the analytic disc {expected}"
    );
}

#[test]
fn cone_frustum_volume_is_the_analytic_frustum() {
    // `cone(base_diameter, top_diameter, height, axis)` lowers to OCCT
    // `BRepPrimAPI_MakeCone` — a TRUE analytic frustum. Its volume is the analytic
    // π·h/3·(R1² + R1·R2 + R2²) (within meshing/float tolerance — an analytic
    // surface gives an exact b-rep measure). This is the M1 "real geometry, not a
    // stub" check for cone. base Ø 4mm (R1 = 2), top Ø 8mm (R2 = 4), h = 3mm =>
    // π·3/3·(2² + 2·4 + 4²) = π·28 ≈ 87.96 mm³.
    let src = r#"
        fn main() { process fdm; emit c(); }
        fn c() -> Solid {
            let axis: Axis = datum_z();
            return cone(4.0mm, 8.0mm, 3.0mm, axis);
        }
    "#;
    let result = compile(src);
    assert!(
        result.accepted(),
        "compile of cone volume program failed: {:?}",
        result.diagnostics
    );
    let design = result.design.as_ref().expect("cone program produced IR");

    let mut backend = OcctBackend::new();
    let handle = lower(design, &mut backend).expect("cone should lower");
    let vol = backend.volume(handle).expect("OCCT measures cone volume");
    // π·h/3·(R1² + R1·R2 + R2²), R1 = 2, R2 = 4, h = 3 => π·28.
    let (r1, r2, h) = (2.0_f64, 4.0_f64, 3.0_f64);
    let expected = std::f64::consts::PI * h / 3.0 * (r1 * r1 + r1 * r2 + r2 * r2);
    assert!(
        (vol - expected).abs() < expected * 1e-3,
        "cone frustum volume {vol} should equal the analytic frustum {expected}"
    );
}

#[test]
fn revolve_partial_angle_is_proportionally_smaller_and_positive() {
    // A partial sweep is a wedge of the full disc: a quarter turn (90deg) of the
    // SAME section has exactly a quarter of the full-turn volume (a revolve scales
    // linearly in the angle), is strictly positive, and finite.
    let full_src = r#"
        fn main() { process fdm; emit d(); }
        fn d() -> Solid {
            let axis: Axis = datum_z();
            return revolve(20.0mm, 6.0mm, 360deg, axis);
        }
    "#;
    let quarter_src = r#"
        fn main() { process fdm; emit d(); }
        fn d() -> Solid {
            let axis: Axis = datum_z();
            return revolve(20.0mm, 6.0mm, 90deg, axis);
        }
    "#;
    let measure = |src: &str| {
        let result = compile(src);
        assert!(
            result.accepted(),
            "compile of revolve program failed: {:?}",
            result.diagnostics
        );
        let design = result.design.as_ref().expect("revolve program produced IR");
        let mut backend = OcctBackend::new();
        let handle = lower(design, &mut backend).expect("revolve should lower");
        backend
            .volume(handle)
            .expect("OCCT measures revolve volume")
    };

    let full = measure(full_src);
    let quarter = measure(quarter_src);
    assert!(
        quarter.is_finite() && quarter > 0.0,
        "a partial revolve must have a positive, finite volume, got {quarter}"
    );
    assert!(
        (quarter - full / 4.0).abs() < full * 1e-3,
        "a 90deg revolve volume {quarter} should be a quarter of the full turn {full}"
    );
}

#[test]
fn fillet_box_example_exports_valid_stl_and_step() {
    // The `fillet` builder, end to end: a rounded block exports as a valid STL/STEP.
    build_and_validate(
        include_str!("../../../examples/fillet_box.datum"),
        "fillet_box",
    );
}

#[test]
fn filleted_box_volume_is_strictly_less_than_the_raw_box() {
    // `fillet(solid, radius)` lowers to a real OCCT `BRepFilletAPI_MakeFillet` that
    // ROUNDS all edges, removing material at the corners/edges. The filleted solid
    // therefore has STRICTLY LESS volume than the raw box — the defining property of
    // a fillet (and the M1 "real geometry, not a stub" check for the builder).
    let raw_src = r#"
        fn main() { process fdm; emit b(); }
        fn b() -> Solid { return box(50.0mm, 30.0mm, 20.0mm); }
    "#;
    let filleted_src = r#"
        fn main() { process fdm; emit b(); }
        fn b() -> Solid {
            let block = box(50.0mm, 30.0mm, 20.0mm);
            return fillet(block, 4.0mm);
        }
    "#;

    let raw_design = compile(raw_src);
    assert!(
        raw_design.accepted(),
        "raw box compile: {:?}",
        raw_design.diagnostics
    );
    let filleted_design = compile(filleted_src);
    assert!(
        filleted_design.accepted(),
        "filleted box compile: {:?}",
        filleted_design.diagnostics
    );

    let mut backend = OcctBackend::new();
    let raw = lower(raw_design.design.as_ref().unwrap(), &mut backend).expect("raw box lowers");
    let raw_vol = backend.volume(raw).expect("OCCT measures raw box volume");

    let filleted =
        lower(filleted_design.design.as_ref().unwrap(), &mut backend).expect("filleted box lowers");
    let filleted_vol = backend
        .volume(filleted)
        .expect("OCCT measures filleted box volume");

    assert!(raw_vol > 0.0, "raw box has positive volume, got {raw_vol}");
    assert!(
        filleted_vol > 0.0,
        "filleted box has positive volume, got {filleted_vol}"
    );
    assert!(
        filleted_vol < raw_vol,
        "filleting must REMOVE material: filleted {filleted_vol} should be < raw {raw_vol}"
    );
}

#[test]
fn fillet_radius_too_large_for_the_smallest_edge_is_an_error_not_a_crash() {
    // A radius larger than the smallest edge can accommodate makes the kernel fillet
    // fail to converge. The shim REQUIRES IsDone() before returning, so this surfaces
    // as a clean Err (E0430 upstream), never a crash / invalid shape. A 60mm radius
    // on a 20 x 20 x 20mm cube (half-edge 10mm) is far too large.
    let mut backend = OcctBackend::new();
    let cube = backend.box3(20.0, 20.0, 20.0).expect("cube");
    let result = backend.fillet(cube, 60.0);
    assert!(
        result.is_err(),
        "an over-large fillet radius must surface as an Err, not a crash"
    );
    // A sane radius on the same cube succeeds and removes material.
    let cube2 = backend.box3(20.0, 20.0, 20.0).expect("cube2");
    let raw = backend.volume(cube2).expect("raw cube volume");
    let rounded = backend
        .fillet(cube2, 3.0)
        .expect("a 3mm fillet on a 20mm cube succeeds");
    let rounded_vol = backend.volume(rounded).expect("rounded volume");
    assert!(
        rounded_vol < raw,
        "a real fillet removes material: {rounded_vol} < {raw}"
    );
}

#[test]
fn chamfer_box_example_exports_valid_stl_and_step() {
    // The `chamfer` builder, end to end: a bevelled block exports as a valid STL/STEP.
    build_and_validate(
        include_str!("../../../examples/chamfer_box.datum"),
        "chamfer_box",
    );
}

#[test]
fn chamfered_box_volume_is_strictly_less_than_the_raw_box() {
    // `chamfer(solid, distance)` lowers to a real OCCT `BRepFilletAPI_MakeChamfer`
    // that BEVELS all edges, removing material at the corners/edges. The chamfered
    // solid therefore has STRICTLY LESS volume than the raw box — the defining
    // property of a chamfer (and the M1 "real geometry, not a stub" check for the
    // builder).
    let raw_src = r#"
        fn main() { process fdm; emit b(); }
        fn b() -> Solid { return box(50.0mm, 30.0mm, 20.0mm); }
    "#;
    let chamfered_src = r#"
        fn main() { process fdm; emit b(); }
        fn b() -> Solid {
            let block = box(50.0mm, 30.0mm, 20.0mm);
            return chamfer(block, 4.0mm);
        }
    "#;

    let raw_design = compile(raw_src);
    assert!(
        raw_design.accepted(),
        "raw box compile: {:?}",
        raw_design.diagnostics
    );
    let chamfered_design = compile(chamfered_src);
    assert!(
        chamfered_design.accepted(),
        "chamfered box compile: {:?}",
        chamfered_design.diagnostics
    );

    let mut backend = OcctBackend::new();
    let raw = lower(raw_design.design.as_ref().unwrap(), &mut backend).expect("raw box lowers");
    let raw_vol = backend.volume(raw).expect("OCCT measures raw box volume");

    let chamfered = lower(chamfered_design.design.as_ref().unwrap(), &mut backend)
        .expect("chamfered box lowers");
    let chamfered_vol = backend
        .volume(chamfered)
        .expect("OCCT measures chamfered box volume");

    assert!(raw_vol > 0.0, "raw box has positive volume, got {raw_vol}");
    assert!(
        chamfered_vol > 0.0,
        "chamfered box has positive volume, got {chamfered_vol}"
    );
    assert!(
        chamfered_vol < raw_vol,
        "chamfering must REMOVE material: chamfered {chamfered_vol} should be < raw {raw_vol}"
    );
}

#[test]
fn chamfer_distance_too_large_for_the_smallest_edge_is_an_error_not_a_crash() {
    // A distance larger than the smallest edge can accommodate makes the kernel
    // chamfer fail to converge. The shim REQUIRES IsDone() before returning, so this
    // surfaces as a clean Err (E0433 upstream), never a crash / invalid shape. A 60mm
    // distance on a 20 x 20 x 20mm cube (half-edge 10mm) is far too large.
    let mut backend = OcctBackend::new();
    let cube = backend.box3(20.0, 20.0, 20.0).expect("cube");
    let result = backend.chamfer(cube, 60.0);
    assert!(
        result.is_err(),
        "an over-large chamfer distance must surface as an Err, not a crash"
    );
    // A sane distance on the same cube succeeds and removes material.
    let cube2 = backend.box3(20.0, 20.0, 20.0).expect("cube2");
    let raw = backend.volume(cube2).expect("raw cube volume");
    let bevelled = backend
        .chamfer(cube2, 3.0)
        .expect("a 3mm chamfer on a 20mm cube succeeds");
    let bevelled_vol = backend.volume(bevelled).expect("bevelled volume");
    assert!(
        bevelled_vol < raw,
        "a real chamfer removes material: {bevelled_vol} < {raw}"
    );
}

// ---- Rigid-body transforms: move / rotate ------------------------------------

#[test]
fn moved_box_preserves_volume_and_actually_relocates() {
    // `move(solid, dx, dy, dz)` lowers to a real OCCT `gp_Trsf` translation. A rigid
    // motion PRESERVES volume exactly (the M1 "real geometry, not a stub" check), and it
    // must ACTUALLY relocate the solid — moving a 20mm box 100mm in X leaves the moved
    // copy with ZERO overlap against the original (proving it is not a silent no-op).
    let raw_src = r#"
        fn main() { process fdm; emit b(); }
        fn b() -> Solid { return box(20.0mm, 20.0mm, 20.0mm); }
    "#;
    let moved_src = r#"
        fn main() { process fdm; emit b(); }
        fn b() -> Solid {
            let block = box(20.0mm, 20.0mm, 20.0mm);
            return move(block, 100.0mm, 0mm, 0mm);
        }
    "#;
    let raw_design = compile(raw_src);
    assert!(
        raw_design.accepted(),
        "raw box compile: {:?}",
        raw_design.diagnostics
    );
    let moved_design = compile(moved_src);
    assert!(
        moved_design.accepted(),
        "moved box compile: {:?}",
        moved_design.diagnostics
    );

    let mut backend = OcctBackend::new();
    let raw = lower(raw_design.design.as_ref().unwrap(), &mut backend).expect("raw box lowers");
    let raw_vol = backend.volume(raw).expect("OCCT measures raw box volume");
    let moved =
        lower(moved_design.design.as_ref().unwrap(), &mut backend).expect("moved box lowers");
    let moved_vol = backend
        .volume(moved)
        .expect("OCCT measures moved box volume");

    assert!(raw_vol > 0.0, "raw box has positive volume, got {raw_vol}");
    assert!(
        (moved_vol - raw_vol).abs() < raw_vol * 1e-6,
        "a move PRESERVES volume: moved {moved_vol} should equal raw {raw_vol}"
    );
    // The moved copy (X in [100,120]) does not overlap the original (X in [0,20]).
    let overlap = backend
        .common_volume(raw, moved)
        .expect("OCCT measures common volume");
    assert!(
        overlap < raw_vol * 1e-3,
        "a 100mm move must relocate the box clear of the original: overlap {overlap} ~ 0"
    );
}

#[test]
fn rotated_box_preserves_volume() {
    // `rotate(solid, ax, ay, az, angle)` lowers to a real OCCT `gp_Trsf` rotation. A
    // rigid rotation PRESERVES volume exactly: a 50x30x20 box quarter-turned about +Z is
    // reoriented but still 30000 mm^3 (the M1 "real geometry, not a stub" check, and the
    // defining invariant of a rotation vs. a deforming op like fillet/shell).
    let raw_src = r#"
        fn main() { process fdm; emit b(); }
        fn b() -> Solid { return box(50.0mm, 30.0mm, 20.0mm); }
    "#;
    let rotated_src = r#"
        fn main() { process fdm; emit b(); }
        fn b() -> Solid {
            let block = box(50.0mm, 30.0mm, 20.0mm);
            return rotate(block, 0, 0, 1, 90deg);
        }
    "#;
    let raw_design = compile(raw_src);
    assert!(
        raw_design.accepted(),
        "raw box compile: {:?}",
        raw_design.diagnostics
    );
    let rotated_design = compile(rotated_src);
    assert!(
        rotated_design.accepted(),
        "rotated box compile: {:?}",
        rotated_design.diagnostics
    );

    let mut backend = OcctBackend::new();
    let raw = lower(raw_design.design.as_ref().unwrap(), &mut backend).expect("raw box lowers");
    let raw_vol = backend.volume(raw).expect("OCCT measures raw box volume");
    let rotated =
        lower(rotated_design.design.as_ref().unwrap(), &mut backend).expect("rotated box lowers");
    let rotated_vol = backend
        .volume(rotated)
        .expect("OCCT measures rotated box volume");

    let expected = 50.0 * 30.0 * 20.0; // 30_000 mm^3
    assert!(
        (raw_vol - expected).abs() < 1e-3 && (rotated_vol - expected).abs() < 1e-3,
        "a rotation PRESERVES volume: raw {raw_vol} and rotated {rotated_vol} should equal {expected}"
    );
}

#[test]
fn rotate_with_a_zero_axis_is_rejected_e0464_through_occt() {
    // The zero-axis guard fires at lowering even with the REAL kernel backend (it is a
    // datum-core guard, uniform across backends), surfacing as a clean E0464 — never a
    // crash or an invalid `gp_Trsf`.
    let src = r#"
        fn main() { process fdm; emit b(); }
        fn b() -> Solid {
            let block = box(20.0mm, 20.0mm, 20.0mm);
            return rotate(block, 0, 0, 0, 45deg);
        }
    "#;
    let result = compile(src);
    assert!(
        result.accepted(),
        "zero-axis rotate compiles (the guard is at lowering): {:?}",
        result.diagnostics
    );
    let mut backend = OcctBackend::new();
    let r = lower(result.design.as_ref().unwrap(), &mut backend);
    assert!(
        r.is_err(),
        "a zero rotation axis must be a clean Err through OCCT, not a crash"
    );
    let diags = r.unwrap_err();
    assert!(
        diags.iter().any(|d| d.code.as_deref() == Some("E0464")),
        "expected E0464, got: {:?}",
        diags
    );
}

#[test]
fn bore_hole_through_a_z_moved_cylinder_removes_the_full_through_annulus() {
    // REGRESSION (round-2 CRITICAL #1): the cutter must FOLLOW a pure-`+Z` move of the
    // blank, not stay anchored at the origin. `bore_hole` sizes AND places its cutter
    // from the blank's IR `+Z` interval (`shape_z_interval`), which a `move(_,0,0,25mm)`
    // shifts to [25, 25+h]. A correct through-bore leaves the analytic through-annulus
    // volume π·(R²−r²)·h; the former origin-anchored cutter would miss the moved blank
    // and ship the FULL solid (no hole) — this volume equality is the proof it followed.
    let src = r#"
        fn main() { process fdm; emit b(); }
        fn b() -> Solid {
            let blank = cylinder(20.0mm, 40.0mm, datum_z());
            let moved = move(blank, 0mm, 0mm, 25.0mm);
            return bore_hole(moved, 8.0mm, datum_z());
        }
    "#;
    let result = compile(src);
    assert!(
        result.accepted(),
        "compile of moved-cylinder bore failed: {:?}",
        result.diagnostics
    );
    let design = result
        .design
        .as_ref()
        .expect("moved-cylinder bore produced IR");

    let mut backend = OcctBackend::new();
    let handle = lower(design, &mut backend).expect("moved-cylinder bore should lower");
    let vol = backend
        .volume(handle)
        .expect("OCCT measures the bored volume");

    let big_r = 10.0_f64; // Ø20 → R = 10
    let bore_r = 4.0_f64; // Ø8  → r = 4
    let h = 40.0_f64;
    let expected = std::f64::consts::PI * (big_r * big_r - bore_r * bore_r) * h;
    assert!(
        (vol - expected).abs() < 1.0,
        "a through-bore of a +Z-moved cylinder must leave the annulus {expected}, got {vol} \
         (a wrong value near the FULL solid {} means the cutter did not follow the move)",
        std::f64::consts::PI * big_r * big_r * h
    );
}

#[test]
fn bore_hole_through_a_box_removes_a_corner_quarter_cylinder() {
    // A `box(dx,dy,dz)` blank is borable: `box3` places the box with a corner at the
    // origin, and the cutter is the coaxial `+Z` cylinder at x=y=0 (that corner), so the
    // through-bore removes exactly a QUARTER cylinder (¼·π·r²·dz) over the full `dz`.
    // Proves "box blanks borable" + the corner placement is intentional (the cutter
    // height spans the full box `dz`, not a 2mm sliver).
    let src = r#"
        fn main() { process fdm; emit b(); }
        fn b() -> Solid {
            return bore_hole(box(40.0mm, 40.0mm, 12.0mm), 8.0mm, datum_z());
        }
    "#;
    let result = compile(src);
    assert!(
        result.accepted(),
        "compile of box bore failed: {:?}",
        result.diagnostics
    );
    let design = result.design.as_ref().expect("box bore produced IR");

    let mut backend = OcctBackend::new();
    let handle = lower(design, &mut backend).expect("box bore should lower");
    let vol = backend
        .volume(handle)
        .expect("OCCT measures the bored box volume");

    let bore_r = 4.0_f64; // Ø8 → r = 4
    let dz = 12.0_f64;
    let box_vol = 40.0 * 40.0 * dz;
    let quarter_cyl = 0.25 * std::f64::consts::PI * bore_r * bore_r * dz;
    let expected = box_vol - quarter_cyl;
    assert!(
        (vol - expected).abs() < 1.0,
        "a corner bore of the box must remove a quarter cylinder: expected {expected}, got {vol}"
    );
}

#[test]
fn bore_hole_through_a_plain_cylinder_removes_the_full_through_annulus() {
    // The baseline: a plain (un-moved) cylinder still through-bores to the analytic
    // annulus π·(R²−r²)·h — the conservative `shape_z_interval` of a Cylinder is exactly
    // [0, h]. (Ø20 wall − Ø8 bore leaves a 6mm wall, clear of fdm's 1.2mm min wall.)
    let src = r#"
        fn main() { process fdm; emit b(); }
        fn b() -> Solid {
            return bore_hole(cylinder(20.0mm, 40.0mm, datum_z()), 8.0mm, datum_z());
        }
    "#;
    let result = compile(src);
    assert!(
        result.accepted(),
        "compile of plain-cylinder bore failed: {:?}",
        result.diagnostics
    );
    let design = result
        .design
        .as_ref()
        .expect("plain-cylinder bore produced IR");

    let mut backend = OcctBackend::new();
    let handle = lower(design, &mut backend).expect("plain-cylinder bore should lower");
    let vol = backend
        .volume(handle)
        .expect("OCCT measures the bored volume");

    let big_r = 10.0_f64;
    let bore_r = 4.0_f64;
    let h = 40.0_f64;
    let expected = std::f64::consts::PI * (big_r * big_r - bore_r * bore_r) * h;
    assert!(
        (vol - expected).abs() < 1.0,
        "a plain through-bore must leave the annulus {expected}, got {vol}"
    );
}

#[test]
fn cut_removes_the_tool_volume_from_the_base() {
    // `cut(base, tool)` lowers to OCCT `BRepAlgoAPI_Cut`. A 40³ box (64_000 mm³)
    // with a 20×20×30 box `move`d fully inside it (12_000 mm³, contained within the
    // 40³ envelope) leaves the difference 64_000 − 12_000 = 52_000 mm³ (within
    // meshing/float tolerance). The M10 "real geometry, not a stub" check for cut.
    let src = r#"
        fn main() { process fdm; emit b(); }
        fn b() -> Solid {
            let base = box(40.0mm, 40.0mm, 40.0mm);
            let tool = move(box(20.0mm, 20.0mm, 30.0mm), 10.0mm, 10.0mm, 10.0mm);
            return cut(base, tool);
        }
    "#;
    let result = compile(src);
    assert!(
        result.accepted(),
        "compile of cut program failed: {:?}",
        result.diagnostics
    );
    let design = result.design.as_ref().expect("cut program produced IR");

    let mut backend = OcctBackend::new();
    let handle = lower(design, &mut backend).expect("cut should lower");
    let vol = backend
        .volume(handle)
        .expect("OCCT measures the cut volume");
    let expected = 64_000.0 - 12_000.0; // 52_000 mm³
    assert!(
        (vol - expected).abs() < 1.0,
        "cut must remove the tool's contained volume: expected {expected}, got {vol}"
    );
}

#[test]
fn cut_with_a_moved_cylinder_drills_an_off_center_hole() {
    // The LOAD-BEARING capability for the part: `cut` + `move` drills a hole that is
    // NOT on the bore axis — something `bore_hole` (coaxial-only) cannot do. A
    // 40×40×10 plate (16_000 mm³) with a Ø16 (r=8) cylinder, 10mm tall, `move`d to
    // (10, 10, 0) so it sits wholly inside the plate footprint and punches straight
    // through the 10mm thickness, removes π·8²·10 ≈ 2010.6 mm³.
    let src = r#"
        fn main() { process fdm; emit b(); }
        fn b() -> Solid {
            let plate = box(40.0mm, 40.0mm, 10.0mm);
            let drill = move(cylinder(16.0mm, 10.0mm, datum_z()), 10.0mm, 10.0mm, 0.0mm);
            return cut(plate, drill);
        }
    "#;
    let result = compile(src);
    assert!(
        result.accepted(),
        "compile of off-center cut failed: {:?}",
        result.diagnostics
    );
    let design = result.design.as_ref().expect("off-center cut produced IR");

    let mut backend = OcctBackend::new();
    let handle = lower(design, &mut backend).expect("off-center cut should lower");
    let vol = backend
        .volume(handle)
        .expect("OCCT measures the off-center cut volume");
    let bore_r = 8.0_f64;
    let removed = std::f64::consts::PI * bore_r * bore_r * 10.0;
    let expected = 16_000.0 - removed;
    assert!(
        (vol - expected).abs() < 1.0,
        "an off-center through-cut must remove π·r²·h: expected {expected}, got {vol}"
    );
}

#[test]
fn cut_with_a_moved_and_rotated_tool_lowers_to_a_positive_finite_volume() {
    // Proves no `+Z` coaxial restriction leaked into `lower_cut`: a tool that is BOTH
    // `move`d AND `rotate`d off the bore axis must lower (a `bore_hole` would reject
    // this with E0465). The result need only be a positive, finite solid strictly
    // smaller than the base — the tool clips a corner of the plate.
    let src = r#"
        fn main() { process fdm; emit b(); }
        fn b() -> Solid {
            let base = box(40.0mm, 40.0mm, 20.0mm);
            let tool = move(rotate(box(10.0mm, 10.0mm, 40.0mm), 1, 0, 0, 30deg), 5.0mm, 5.0mm, 0.0mm);
            return cut(base, tool);
        }
    "#;
    let result = compile(src);
    assert!(
        result.accepted(),
        "compile of moved+rotated cut failed: {:?}",
        result.diagnostics
    );
    let design = result
        .design
        .as_ref()
        .expect("moved+rotated cut produced IR");

    let mut backend = OcctBackend::new();
    let handle = lower(design, &mut backend)
        .expect("a moved-AND-rotated tool must lower (no +Z restriction)");
    let vol = backend
        .volume(handle)
        .expect("OCCT measures the cut volume");
    let base_vol = 40.0 * 40.0 * 20.0; // 32_000 mm³
    assert!(
        vol.is_finite() && vol > 0.0 && vol < base_vol,
        "moved+rotated cut must yield a positive, finite volume below the base {base_vol}, got {vol}"
    );
}

#[test]
fn cut_whose_tool_contains_the_base_is_rejected_e0467_through_occt() {
    // No-silent-failures: when the tool fully contains the base the boolean yields a
    // null/empty body. `lower_cut` MEASURES the result with the real kernel and
    // rejects an empty volume as a HARD error (E0467) — never a silent empty solid.
    // A 20³ tool box swallows the 10³ base box entirely.
    let src = r#"
        fn main() { process fdm; emit b(); }
        fn b() -> Solid {
            let base = box(10.0mm, 10.0mm, 10.0mm);
            let tool = box(20.0mm, 20.0mm, 20.0mm);
            return cut(base, tool);
        }
    "#;
    let result = compile(src);
    assert!(
        result.accepted(),
        "the empty-result guard is at lowering, so the program compiles: {:?}",
        result.diagnostics
    );
    let mut backend = OcctBackend::new();
    let r = lower(result.design.as_ref().unwrap(), &mut backend);
    assert!(
        r.is_err(),
        "a tool that contains the base must be a clean Err (empty result), not a silent empty solid"
    );
    let diags = r.unwrap_err();
    assert!(
        diags.iter().any(|d| d.code.as_deref() == Some("E0467")),
        "expected E0467 (cut empty result), got: {:?}",
        diags
    );
}

#[test]
fn fuse_produces_one_cuttable_solid_through_occt() {
    // Regression: `fuse` (the explicit boolean weld) lowers to a real FUSE, not a
    // compound — so the welded body is a single solid OCCT can boolean. (This is the
    // merged-design owner of the "one cuttable solid" contract; `union` deliberately
    // stays a SEPARABLE compound for multi-body export — see `lower_union`.) Two
    // OVERLAPPING boxes (A at [0,20], B moved +5mm to [5,25] on X) fuse into one
    // connected solid; a 40³ tool box then cuts away the +X portion. The cut result
    // must measure LESS volume than the fused body alone — proving the cut actually
    // removed material, i.e. the fused body was a single cuttable solid (a compound
    // would silently no-op).
    let src = r#"
        fn main() { process fdm; emit b(); }
        fn b() -> Solid {
            let body = fuse(box(20.0mm, 20.0mm, 10.0mm), move(box(20.0mm, 20.0mm, 10.0mm), 5.0mm, 0.0mm, 0.0mm));
            return cut(body, move(box(40.0mm, 40.0mm, 40.0mm), 10.0mm, -5.0mm, -5.0mm));
        }
    "#;
    let result = compile(src);
    assert!(
        result.accepted(),
        "compile of fuse+cut failed: {:?}",
        result.diagnostics
    );
    let design = result.design.as_ref().expect("fuse+cut produced IR");

    // The deliverable (the cut body) lowers + measures.
    let mut backend = OcctBackend::new();
    let cut_handle =
        lower(design, &mut backend).expect("fused body must be cuttable (a single solid)");
    let cut_vol = backend
        .volume(cut_handle)
        .expect("OCCT measures the cut volume");

    // Build the fused body alone (the same two overlapping boxes, no cut) on a fresh
    // backend so we have its pre-cut volume to compare against. Two overlapping
    // 20x20x10 boxes fused span x in [0,25], y [0,20], z [0,10] => 25*20*10 = 5000 mm³
    // (the overlap counted once, as a fuse does — not twice, as a compound would).
    let mut ub = OcctBackend::new();
    let a = ub.box3(20.0, 20.0, 10.0).expect("box A");
    let b2 = ub.box3(20.0, 20.0, 10.0).expect("box B");
    let b2 = ub.translate(b2, 5.0, 0.0, 0.0).expect("move B +5x");
    let fused_handle = ub.fuse(a, b2).expect("fuse the two overlapping boxes");
    let fused_vol = ub
        .volume(fused_handle)
        .expect("OCCT measures the fused volume");

    assert!(
        fused_vol.is_finite() && fused_vol > 0.0,
        "the fused body must have a positive finite volume, got {fused_vol}"
    );
    assert!(
        cut_vol.is_finite() && cut_vol > 0.0,
        "the cut result must have a positive finite volume, got {cut_vol}"
    );
    assert!(
        cut_vol < fused_vol,
        "the cut must remove material from the fused body (cut {cut_vol} < fused {fused_vol}); \
         a no-op here would mean fuse built a non-cuttable compound"
    );
}

#[test]
fn cut_whose_tool_misses_the_base_is_rejected_e0468_through_occt() {
    // Regression (Change B): a no-op `cut` — the tool entirely MISSES the base, so
    // nothing is removed — is a HARD error (E0468), never a silent success reporting
    // an unchanged body. The 5³ tool moved to (100,100,100) is nowhere near the 10³
    // base at the origin. Needs the real kernel (the stub's volume() errors, skipping
    // the guard), so it lives in the OCCT test suite.
    let src = r#"
        fn main() { process fdm; emit b(); }
        fn b() -> Solid {
            let base = box(10.0mm, 10.0mm, 10.0mm);
            let tool = move(box(5.0mm, 5.0mm, 5.0mm), 100.0mm, 100.0mm, 100.0mm);
            return cut(base, tool);
        }
    "#;
    let result = compile(src);
    assert!(
        result.accepted(),
        "the no-op guard is at lowering, so the program compiles: {:?}",
        result.diagnostics
    );
    let mut backend = OcctBackend::new();
    let r = lower(result.design.as_ref().unwrap(), &mut backend);
    assert!(
        r.is_err(),
        "a tool that misses the base must be a clean Err (no-op cut), not a silent unchanged solid"
    );
    let diags = r.unwrap_err();
    assert!(
        diags.iter().any(|d| d.code.as_deref() == Some("E0468")),
        "expected E0468 (no-op cut), got: {:?}",
        diags
    );
}

#[test]
fn import_move_rotate_example_exports_valid_stl_and_step() {
    // The "re-frame imported geometry" showcase, end to end through the REAL kernel:
    // read the foreign cube.step, `rotate` + `move` it into a canonical pose, `union` it
    // onto a base plate, and export valid STL/STEP. Loaded by PATH so the relative
    // `import_geometry` asset resolves against the example's directory and is read at
    // build time.
    build_and_validate_path("import_move_rotate.datum");
}

#[test]
fn extrude_hexpost_example_exports_valid_stl_and_step() {
    // The `extrude` builder, end to end: the hex post example exports as a valid
    // STL/STEP.
    build_and_validate(
        include_str!("../../../examples/extrude_hexpost.datum"),
        "extrude_hexpost",
    );
}

#[test]
fn extruded_hexagon_volume_equals_analytic_area_times_height() {
    // `extrude(regular_profile(6, a), h, axis)` lowers to a real OCCT
    // MakeFace -> MakePrism. A regular hexagon sized by its across-flats `a` has area
    // (sqrt(3)/2)*a^2; the prism's volume is that times the height. For a = 12mm,
    // h = 25mm: area ≈ 124.71 mm^2, volume ≈ 3117.7 mm^3. This is the M1 "real
    // geometry, not a stub" check for extrude.
    let src = r#"
        fn main() { process fdm; emit p(); }
        fn p() -> Solid {
            return extrude(regular_profile(6, 12.0mm), 25.0mm, datum_z());
        }
    "#;
    let result = compile(src);
    assert!(
        result.accepted(),
        "compile of hex post failed: {:?}",
        result.diagnostics
    );
    let design = result.design.as_ref().expect("hex post produced IR");

    let mut backend = OcctBackend::new();
    let handle = lower(design, &mut backend).expect("hex post should lower");
    let vol = backend
        .volume(handle)
        .expect("OCCT measures hex prism volume");

    let a = 12.0_f64;
    let area = (3.0_f64).sqrt() / 2.0 * a * a; // (sqrt(3)/2)*a^2 for across-flats a
    let expected = area * 25.0;
    assert!(
        (vol - expected).abs() < 1.0,
        "hex prism volume {vol} should equal analytic area*height {expected}"
    );
}

#[test]
fn extruded_rect_profile_volume_equals_the_equivalent_box() {
    // A `rect_profile(w, h)` extruded by `depth` is exactly a box of those extents:
    // its measured volume must equal w*h*depth (within meshing tolerance). 40 x 20mm
    // section extruded 5mm = 4000 mm^3. (rect_profile + extrude == box volume.)
    let src = r#"
        fn main() { process fdm; emit p(); }
        fn p() -> Solid {
            return extrude(rect_profile(40.0mm, 20.0mm), 5.0mm, datum_z());
        }
    "#;
    let result = compile(src);
    assert!(
        result.accepted(),
        "compile failed: {:?}",
        result.diagnostics
    );
    let design = result.design.as_ref().expect("produced IR");

    let mut backend = OcctBackend::new();
    let handle = lower(design, &mut backend).expect("rect extrude lowers");
    let vol = backend
        .volume(handle)
        .expect("OCCT measures extruded box volume");
    let expected = 40.0 * 20.0 * 5.0; // 4000 mm^3
    assert!(
        (vol - expected).abs() < 1e-2,
        "extruded rect volume {vol} should equal the box volume {expected}"
    );
}

#[test]
fn extrude_of_a_degenerate_profile_is_an_error_not_a_crash() {
    // A zero-width profile has no area: the discretization rejects it (E0439 upstream)
    // before the kernel, and even a direct backend call on a degenerate (< 3 vertex)
    // polygon surfaces as a clean Err, never a crash.
    let mut backend = OcctBackend::new();
    // A 2-point "polygon" is not a closed planar wire.
    let degenerate = backend.profile(&[(0.0, 0.0), (1.0, 0.0)]);
    assert!(
        degenerate.is_err(),
        "a < 3-vertex profile must surface as an Err, not a crash"
    );
    // A real square profile extrudes to a positive-volume prism.
    let square = backend
        .profile(&[(-5.0, -5.0), (5.0, -5.0), (5.0, 5.0), (-5.0, 5.0)])
        .expect("a square profile builds a face");
    let prism = backend.extrude(square, 3.0).expect("the square extrudes");
    let vol = backend.volume(prism).expect("prism volume");
    assert!(
        (vol - 10.0 * 10.0 * 3.0).abs() < 1e-2,
        "a 10x10 square extruded 3mm is 300 mm^3, got {vol}"
    );
    // A non-positive height is rejected at the backend boundary too.
    let square2 = backend
        .profile(&[(-5.0, -5.0), (5.0, -5.0), (5.0, 5.0), (-5.0, 5.0)])
        .expect("square 2");
    assert!(
        backend.extrude(square2, 0.0).is_err(),
        "a zero-height extrude must surface as an Err"
    );
}

#[test]
fn linear_pattern_example_exports_valid_stl_and_step() {
    // The `linear_pattern` builder, end to end: a row of pegs exports as a valid
    // compound STL/STEP.
    build_and_validate(
        include_str!("../../../examples/linear_pattern.datum"),
        "linear_pattern",
    );
}

#[test]
fn linear_pattern_volume_is_count_times_single_copy() {
    // `linear_pattern(solid, count, spacing, axis)` lowers to an OCCT compound of
    // `count` NON-OVERLAPPING translated copies, so its measured volume is exactly
    // `count` single-copy volumes (within meshing/float tolerance). A 6mm-dia,
    // 4mm-tall peg has volume pi*3^2*4; five of them, spaced 10mm (> 4mm tall) so
    // they never touch, total 5x that. This is the M1 "real geometry, not a stub"
    // + "compound, no overlap" check for the pattern builder.
    let src = r#"
        fn main() { process fdm; emit row(); }
        fn row() -> Solid {
            let axis: Axis = datum_z();
            let peg = cylinder(6.0mm, 4.0mm, axis);
            return linear_pattern(peg, 5, 10.0mm, axis);
        }
    "#;
    let result = compile(src);
    assert!(
        result.accepted(),
        "compile of linear_pattern volume program failed: {:?}",
        result.diagnostics
    );
    let design = result.design.as_ref().expect("pattern program produced IR");

    let mut backend = OcctBackend::new();
    let handle = lower(design, &mut backend).expect("linear pattern should lower");
    let vol = backend
        .volume(handle)
        .expect("OCCT measures pattern volume");

    let single = std::f64::consts::PI * 3.0_f64 * 3.0 * 4.0; // pi*r^2*h, r=3mm, h=4mm
    let expected = 5.0 * single;
    // Cylinder volume is meshing-independent (exact b-rep), so a tight relative band.
    assert!(
        (vol - expected).abs() < expected * 1e-3,
        "5-copy pattern volume {vol} should equal 5 single pegs {expected}"
    );
}

#[test]
fn circular_pattern_example_exports_valid_stl_and_step() {
    // The `circular_pattern` builder, end to end: a bolt circle of bosses exports
    // as a valid compound STL/STEP.
    build_and_validate(
        include_str!("../../../examples/circular_pattern.datum"),
        "circular_pattern",
    );
}

#[test]
fn circular_pattern_volume_is_count_times_single_copy() {
    // `circular_pattern(solid, count, radius, axis)` lowers to an OCCT compound of
    // `count` NON-OVERLAPPING copies revolved around the axis, so its measured
    // volume is exactly `count` single-copy volumes (within meshing/float
    // tolerance). A 6mm-dia, 4mm-tall boss has volume pi*3^2*4; six of them on a
    // 25mm radius (50mm pitch circle, far bigger than the 6mm bosses) never touch,
    // total 6x that. This is the M1 "real geometry, not a stub" + "compound, no
    // overlap" check for the circular pattern builder.
    let src = r#"
        fn main() { process fdm; emit bolts(); }
        fn bolts() -> Solid {
            let axis: Axis = datum_z();
            let boss = cylinder(6.0mm, 4.0mm, axis);
            return circular_pattern(boss, 6, 25.0mm, axis);
        }
    "#;
    let result = compile(src);
    assert!(
        result.accepted(),
        "compile of circular_pattern volume program failed: {:?}",
        result.diagnostics
    );
    let design = result.design.as_ref().expect("pattern program produced IR");

    let mut backend = OcctBackend::new();
    let handle = lower(design, &mut backend).expect("circular pattern should lower");
    let vol = backend
        .volume(handle)
        .expect("OCCT measures pattern volume");

    let single = std::f64::consts::PI * 3.0_f64 * 3.0 * 4.0; // pi*r^2*h, r=3mm, h=4mm
    let expected = 6.0 * single;
    // Cylinder volume is meshing-independent (exact b-rep), so a tight relative band.
    assert!(
        (vol - expected).abs() < expected * 1e-3,
        "6-copy bolt circle volume {vol} should equal 6 single bosses {expected}"
    );
}

#[test]
fn gear_pair_example_exports_valid_stl_and_step() {
    // `gear_pair/` is a MULTI-FILE module (main.datum + gears.datum) in v2, so we
    // load it by PATH — `include_str!` cannot embed a directory.
    build_and_validate_path("gear_pair");
}

#[test]
fn spaced_gears_example_exports_valid_stl_and_step() {
    // The PASS-clearance example: separated blanks still export as a valid
    // compound assembly.
    build_and_validate(
        include_str!("../../../examples/spaced_gears.datum"),
        "spaced_gears",
    );
}

#[test]
fn interference_demo_example_exports_valid_stl_and_step() {
    // The interfering example: overlapping blanks still export validly as a
    // compound (a boolean fuse would be fragile; a compound is robust).
    build_and_validate(
        include_str!("../../../examples/interference_demo.datum"),
        "interference_demo",
    );
}

#[test]
fn bolted_plate_example_exports_valid_stl_and_step() {
    // The made-part-paired-with-a-norm-part example: the made plate has real
    // geometry (the cap screw is a purchased envelope, not lowered by `lower`), so
    // the design exports validly.
    build_and_validate(
        include_str!("../../../examples/bolted_plate.datum"),
        "bolted_plate",
    );
}

/// Lower a standard part's simplified ENVELOPE through the real OCCT backend and
/// assert the exported STL/STEP are structurally valid. This is the OCCT half of
/// the M3 "envelope lowers + exports valid STL/STEP" obligation (datum-core covers
/// the no-OCCT stub path).
fn build_and_validate_envelope(part: &datum_core::ir::StandardPart, name: &str) {
    let mut backend = OcctBackend::new();
    let handle =
        lower_standard_part(part, &mut backend).expect("standard-part envelope should lower");

    let dir = std::env::temp_dir();
    let stl = dir.join(format!("datum_m3_envelope_{name}.stl"));
    let step = dir.join(format!("datum_m3_envelope_{name}.step"));

    let tris = backend.write_stl(handle, &stl, 0.1).expect("STL export");
    assert!(
        tris > 0,
        "`{name}` envelope STL should have triangles, got {tris}"
    );
    let stl_bytes = std::fs::read(&stl).expect("read STL");
    assert!(
        stl_bytes.len() > 100,
        "`{name}` envelope STL suspiciously small"
    );
    assert!(
        stl_bytes.starts_with(b"solid"),
        "`{name}` ASCII STL should start with `solid`"
    );

    backend.write_step(handle, &step).expect("STEP export");
    let step_text = std::fs::read_to_string(&step).expect("read STEP");
    assert!(
        step_text.contains("ISO-10303-21"),
        "`{name}` envelope STEP should contain the ISO-10303-21 header"
    );
    assert!(
        step_text.contains("MANIFOLD_SOLID_BREP")
            || step_text.contains("CLOSED_SHELL")
            || step_text.contains("ADVANCED_BREP_SHAPE_REPRESENTATION"),
        "`{name}` envelope STEP should contain b-rep entities"
    );

    let _ = std::fs::remove_file(&stl);
    let _ = std::fs::remove_file(&step);
}

#[test]
fn cap_screw_envelope_exports_valid_stl_and_step() {
    // Cap screw envelope = shank cylinder + head cylinder (a stepped solid), NOT a
    // thread.
    let screw = standard::cap_screw("M8x20", Span::new(0, 0)).expect("M8x20 builds");
    build_and_validate_envelope(&screw, "cap_screw_m8x20");
}

#[test]
fn hex_nut_envelope_exports_valid_stl_and_step() {
    // Hex nut envelope = a conservative across-corners cylinder, NOT a true hex.
    let nut = standard::hex_nut("M8", Span::new(0, 0)).expect("M8 nut builds");
    build_and_validate_envelope(&nut, "hex_nut_m8");
}

#[test]
fn ball_bearing_envelope_exports_valid_stl_and_step() {
    // Ball bearing envelope = annular ring (outer cylinder minus bore), NOT rolling
    // elements.
    let bearing = standard::ball_bearing("608", Span::new(0, 0)).expect("608 builds");
    build_and_validate_envelope(&bearing, "ball_bearing_608");
}

// ---- shell (Pillar 2 Phase 1: hollow a solid, open faces) --------------------

#[test]
fn shell_box_example_exports_valid_stl_and_step() {
    // The `shell` builder, end to end: the open-top cup example exports valid STL/STEP.
    build_and_validate(
        include_str!("../../../examples/shell_box.datum"),
        "shell_box",
    );
}

#[test]
fn shelled_box_volume_is_strictly_less_than_the_raw_box_and_positive() {
    // `shell(solid, b.face_top, thickness)` lowers to a real OCCT
    // `BRepOffsetAPI_MakeThickSolid` that HOLLOWS the block (the interior is removed,
    // the top opened). The shelled solid therefore has STRICTLY LESS volume than the
    // raw box, but still POSITIVE (the walls remain) — the defining property of a
    // shell (the M1 "real geometry, not a stub" check for the builder).
    let raw_src = r#"
        fn main() { process fdm; emit b(); }
        fn b() -> Solid { return box(50.0mm, 30.0mm, 20.0mm); }
    "#;
    let cup_src = r#"
        fn main() { process fdm; emit b(); }
        fn b() -> Solid {
            let block = box(50.0mm, 30.0mm, 20.0mm);
            return shell(block, block.face_top, 2.0mm);
        }
    "#;

    let raw_design = compile(raw_src);
    assert!(
        raw_design.accepted(),
        "raw box compile: {:?}",
        raw_design.diagnostics
    );
    let cup_design = compile(cup_src);
    assert!(
        cup_design.accepted(),
        "cup compile: {:?}",
        cup_design.diagnostics
    );

    let mut backend = OcctBackend::new();
    let raw = lower(raw_design.design.as_ref().unwrap(), &mut backend).expect("raw box lowers");
    let raw_vol = backend.volume(raw).expect("OCCT measures raw box volume");

    let cup = lower(cup_design.design.as_ref().unwrap(), &mut backend).expect("cup lowers");
    let cup_vol = backend.volume(cup).expect("OCCT measures cup volume");

    assert!(raw_vol > 0.0, "raw box has positive volume, got {raw_vol}");
    assert!(
        cup_vol > 0.0,
        "the shelled cup keeps positive (wall) volume, got {cup_vol}"
    );
    assert!(
        cup_vol < raw_vol,
        "shelling must REMOVE material: cup {cup_vol} should be < raw {raw_vol}"
    );
    // The cup is a THIN wall, so it removes the bulk of the block — far less than the
    // solid. (50*30*20 = 30000 mm^3; a 2mm-walled open-top cup is well under half.)
    assert!(
        cup_vol < raw_vol * 0.5,
        "a 2mm-walled cup hollows out most of the block: cup {cup_vol} should be < half raw {raw_vol}"
    );
}

#[test]
fn shelled_cup_outer_bounding_box_is_unchanged_the_top_is_open() {
    // Shelling REMOVES interior material and OPENS the top, but the OUTER hull is
    // unchanged (the walls sit on the original faces). We verify the open-top cup by a
    // robust geometric proxy: the cup's volume equals the analytic thin-wall volume of
    // an open-top box (floor + 4 walls), so the top face really is open (a closed box
    // shell would have a larger volume by one 2mm-thick lid).
    //
    //   outer 50 x 30 x 20, wall t = 2mm, open top:
    //     floor slab:  50 * 30 * 2                       = 3000
    //     4 walls (height 20-2 = 18 above the floor):
    //       2 walls along X (inner span):  (50-2*2) * 2 * 18 * ... handled by cavity diff
    //   It is cleaner to compute as outer - cavity, where the cavity (open top) is the
    //   inner box 46 x 26 x 18 OPEN at the top, i.e. removed volume = 46 * 26 * 18.
    let cup_src = r#"
        fn main() { process fdm; emit b(); }
        fn b() -> Solid {
            let block = box(50.0mm, 30.0mm, 20.0mm);
            return shell(block, block.face_top, 2.0mm);
        }
    "#;
    let cup_design = compile(cup_src);
    assert!(
        cup_design.accepted(),
        "cup compile: {:?}",
        cup_design.diagnostics
    );
    let mut backend = OcctBackend::new();
    let cup = lower(cup_design.design.as_ref().unwrap(), &mut backend).expect("cup lowers");
    let cup_vol = backend.volume(cup).expect("OCCT measures cup volume");

    // Removed cavity (top open): inner box (50-2t) x (30-2t) x (20-t) = 46 x 26 x 18.
    let outer = 50.0 * 30.0 * 20.0;
    let cavity = 46.0 * 26.0 * 18.0;
    let expected = outer - cavity;
    assert!(
        (cup_vol - expected).abs() < expected * 0.02,
        "open-top cup volume {cup_vol} should be ~ outer-cavity {expected} (the top is open)"
    );
}

#[test]
fn shell_face_top_of_a_cylinder_is_an_error_not_a_silent_empty_set() {
    // `.face_top` is the BOX catalog; on a cylinder it names no face under the §3 rule,
    // so the cup compiles its IR but LOWERING rejects it with E0434 (a zero-match tag),
    // never a silent empty open set / crash.
    let src = r#"
        fn main() { process fdm; emit b(); }
        fn b() -> Solid {
            let cyl = cylinder(34.0mm, 20.0mm, datum_z());
            return shell(cyl, cyl.face_top, 2.0mm);
        }
    "#;
    let result = compile(src);
    assert!(
        result.accepted(),
        "cylinder-cup compile: {:?}",
        result.diagnostics
    );
    let mut backend = OcctBackend::new();
    let r = lower(result.design.as_ref().unwrap(), &mut backend);
    assert!(r.is_err(), "a .face_top on a cylinder must be a clean Err");
    let diags = r.unwrap_err();
    assert!(
        diags.iter().any(|d| d.code.as_deref() == Some("E0434")),
        "expected E0434, got: {:?}",
        diags
    );
}

#[test]
fn shell_thickness_too_large_for_the_wall_is_an_error_not_a_crash() {
    // A thickness the kernel cannot offset (here far larger than the wall can take)
    // makes MakeThickSolid fail. The shim REQUIRES IsDone() before returning, so this
    // surfaces as a clean Err, never a crash / invalid shape. We drive the backend
    // directly (the lowerer would reject it even earlier with E0437, also fine).
    let mut backend = OcctBackend::new();
    let cube = backend.box3(20.0, 20.0, 20.0).expect("cube");
    // Open the +Z face: centroid (10,10,20), outward normal +Z.
    let top = FaceKey {
        point: (10.0, 10.0, 20.0),
        normal: (0.0, 0.0, 1.0),
    };
    // A 50mm wall on a 20mm cube is impossible.
    let result = backend.shell(cube, &[top], 50.0);
    assert!(
        result.is_err(),
        "an over-thick shell wall must surface as an Err, not a crash"
    );
    // A sane wall on the same cube succeeds and removes material.
    let cube2 = backend.box3(20.0, 20.0, 20.0).expect("cube2");
    let raw = backend.volume(cube2).expect("raw cube volume");
    let top2 = FaceKey {
        point: (10.0, 10.0, 20.0),
        normal: (0.0, 0.0, 1.0),
    };
    let cup = backend
        .shell(cube2, &[top2], 2.0)
        .expect("a 2mm shell on a 20mm cube succeeds");
    let cup_vol = backend.volume(cup).expect("cup volume");
    assert!(cup_vol > 0.0, "the cup keeps positive wall volume");
    assert!(
        cup_vol < raw,
        "a real shell removes material: {cup_vol} < {raw}"
    );
}

#[test]
fn shell_open_face_key_far_from_any_face_is_an_error_not_a_silent_wrong_pick() {
    // The backend matches each resolved key to its NEAREST kernel face, but a key that
    // lands far from EVERY face (a resolution/geometry disagreement) is rejected, never
    // a silent wrong pick (invariant 3). A point 1m away from a 20mm cube matches
    // nothing within tolerance.
    let mut backend = OcctBackend::new();
    let cube = backend.box3(20.0, 20.0, 20.0).expect("cube");
    let far = FaceKey {
        point: (1000.0, 1000.0, 1000.0),
        normal: (0.0, 0.0, 1.0),
    };
    let result = backend.shell(cube, &[far], 2.0);
    assert!(
        result.is_err(),
        "a face key matching no face must be an Err, not a silent wrong pick"
    );
}

// ---- selective fillet_edges / chamfer_edges (Pillar 2 Phase 2) ---------------

#[test]
fn fillet_edges_box_example_exports_valid_stl_and_step() {
    // The `fillet_edges` builder, end to end: the round-only-the-verticals example
    // exports valid STL/STEP.
    build_and_validate(
        include_str!("../../../examples/fillet_edges_box.datum"),
        "fillet_edges_box",
    );
}

/// Lower a single-part source to a real OCCT solid and measure its volume.
fn volume_of(src: &str, backend: &mut OcctBackend) -> f64 {
    let design = compile(src);
    assert!(design.accepted(), "compile: {:?}", design.diagnostics);
    let h = lower(design.design.as_ref().unwrap(), backend).expect("lowers");
    backend.volume(h).expect("OCCT measures volume")
}

#[test]
fn selective_fillet_volume_is_between_the_raw_box_and_the_all_edges_fillet() {
    // THE selectivity property, end to end through real OCCT geometry:
    //   raw box  >  selective (4 vertical edges)  >  all-edges fillet (12 edges)
    // Rounding ONLY 4 edges removes LESS material than rounding all 12, but still
    // removes SOME (so it is strictly below the raw box). This proves both that the
    // selective builder really runs the kernel fillet (real geometry, not a stub) AND
    // that it rounds a proper SUBSET (the whole point of Phase 2).
    let raw_src = r#"
        fn main() { process fdm; emit b(); }
        fn b() -> Solid { return box(50.0mm, 30.0mm, 20.0mm); }
    "#;
    let selective_src = r#"
        fn main() { process fdm; emit b(); }
        fn b() -> Solid {
            let block = box(50.0mm, 30.0mm, 20.0mm);
            return fillet_edges(block.edge_vertical, 4.0mm);
        }
    "#;
    let all_edges_src = r#"
        fn main() { process fdm; emit b(); }
        fn b() -> Solid {
            let block = box(50.0mm, 30.0mm, 20.0mm);
            return fillet(block, 4.0mm);
        }
    "#;

    let mut backend = OcctBackend::new();
    let raw = volume_of(raw_src, &mut backend);
    let selective = volume_of(selective_src, &mut backend);
    let all_edges = volume_of(all_edges_src, &mut backend);

    assert!(
        raw > 0.0 && selective > 0.0 && all_edges > 0.0,
        "all volumes positive"
    );
    assert!(
        selective < raw,
        "a selective fillet REMOVES material: selective {selective} should be < raw {raw}"
    );
    assert!(
        selective > all_edges,
        "rounding FEWER edges removes LESS material: selective {selective} should be > \
         all-edges {all_edges} (proving selectivity)"
    );
}

#[test]
fn selective_chamfer_box_removes_material() {
    // The selective chamfer of a box's top-rim edges runs the real kernel chamfer and
    // removes material (the chamfered solid is strictly smaller than the raw box).
    let raw_src = r#"
        fn main() { process fdm; emit b(); }
        fn b() -> Solid { return box(50.0mm, 30.0mm, 20.0mm); }
    "#;
    let bevelled_src = r#"
        fn main() { process fdm; emit b(); }
        fn b() -> Solid {
            let block = box(50.0mm, 30.0mm, 20.0mm);
            return chamfer_edges(block.edge_top, 3.0mm);
        }
    "#;
    let mut backend = OcctBackend::new();
    let raw = volume_of(raw_src, &mut backend);
    let bevelled = volume_of(bevelled_src, &mut backend);
    assert!(bevelled > 0.0, "the bevelled box keeps positive volume");
    assert!(
        bevelled < raw,
        "a selective chamfer removes material: {bevelled} < {raw}"
    );
}

#[test]
fn edge_between_fillet_rounds_exactly_one_edge() {
    // `edge_between(face_top, face_xmin)` names ONE edge; filleting it removes LESS
    // material than filleting the 4 vertical edges (one edge < four edges), and more
    // than the raw box removes (which is zero). This confirms edge_between resolves to
    // a single edge end to end through real geometry.
    let one_edge_src = r#"
        fn main() { process fdm; emit b(); }
        fn b() -> Solid {
            let block = box(50.0mm, 30.0mm, 20.0mm);
            let e = edge_between(block.face_top, block.face_xmin);
            return fillet_edges(e, 3.0mm);
        }
    "#;
    let four_edges_src = r#"
        fn main() { process fdm; emit b(); }
        fn b() -> Solid {
            let block = box(50.0mm, 30.0mm, 20.0mm);
            return fillet_edges(block.edge_vertical, 3.0mm);
        }
    "#;
    let raw_src = r#"
        fn main() { process fdm; emit b(); }
        fn b() -> Solid { return box(50.0mm, 30.0mm, 20.0mm); }
    "#;
    let mut backend = OcctBackend::new();
    let raw = volume_of(raw_src, &mut backend);
    let one = volume_of(one_edge_src, &mut backend);
    let four = volume_of(four_edges_src, &mut backend);
    assert!(
        one < raw,
        "filleting one edge removes material: {one} < raw {raw}"
    );
    assert!(
        one > four,
        "filleting ONE edge removes less than filleting FOUR: {one} should be > {four}"
    );
}

#[test]
fn selective_fillet_radius_too_large_is_an_error_not_a_crash() {
    // A radius larger than the smallest SELECTED edge can take makes the kernel fillet
    // fail. The shim REQUIRES IsDone() before returning, so it surfaces as a clean Err
    // (mapped to E0436 upstream), never a crash. We drive the backend directly with a
    // resolved vertical edge of a 20mm cube and an impossible 60mm radius.
    let mut backend = OcctBackend::new();
    let cube = backend.box3(20.0, 20.0, 20.0).expect("cube");
    // A vertical edge of the cube: midpoint (0,0,10), length 20.
    let vert = EdgeKey {
        point: (0.0, 0.0, 10.0),
        length: 20.0,
    };
    let result = backend.fillet_edges(cube, &[vert], 60.0);
    assert!(
        result.is_err(),
        "an over-large selective fillet radius must surface as an Err, not a crash"
    );
    // A sane radius on the same edge succeeds and removes material.
    let cube2 = backend.box3(20.0, 20.0, 20.0).expect("cube2");
    let raw = backend.volume(cube2).expect("raw cube volume");
    let vert2 = EdgeKey {
        point: (0.0, 0.0, 10.0),
        length: 20.0,
    };
    let rounded = backend
        .fillet_edges(cube2, &[vert2], 3.0)
        .expect("a 3mm selective fillet on a 20mm cube edge succeeds");
    let rounded_vol = backend.volume(rounded).expect("rounded volume");
    assert!(
        rounded_vol > 0.0 && rounded_vol < raw,
        "a real fillet removes material: {rounded_vol} < {raw}"
    );
}

#[test]
fn selective_edge_key_far_from_any_edge_is_an_error_not_a_silent_wrong_pick() {
    // The backend matches each resolved key to its NEAREST kernel edge, but a key that
    // lands far from EVERY edge (a resolution/geometry disagreement) is rejected, never
    // a silent wrong pick (invariant 3). A point 1m away from a 20mm cube matches no
    // edge within tolerance.
    let mut backend = OcctBackend::new();
    let cube = backend.box3(20.0, 20.0, 20.0).expect("cube");
    let far = EdgeKey {
        point: (1000.0, 1000.0, 1000.0),
        length: 20.0,
    };
    let result = backend.fillet_edges(cube, &[far], 2.0);
    assert!(
        result.is_err(),
        "an edge key matching no edge must be an Err, not a silent wrong pick"
    );
}

#[test]
fn selective_fillet_edge_selection_is_deterministic_across_build_orders() {
    // DESIGN RISK #2 (the determinism contract) END TO END through OCCT: the SAME cup
    // built two different ways must produce the SAME selectively-filleted geometry —
    // here the SAME measured volume — because the edge selection depends only on the IR
    // extents + the tag (the §3 canonical rule), never the kernel's edge order.
    let via_let = r#"
        fn main() { process fdm; emit b(); }
        fn b() -> Solid {
            let block = box(50.0mm, 30.0mm, 20.0mm);
            return fillet_edges(block.edge_vertical, 4.0mm);
        }
    "#;
    let via_helper = r#"
        fn main() { process fdm; emit b(); }
        fn mk() -> Solid { return box(50.0mm, 30.0mm, 20.0mm); }
        fn b() -> Solid {
            let block = mk();
            return fillet_edges(block.edge_vertical, 4.0mm);
        }
    "#;
    let mut backend = OcctBackend::new();
    let a = volume_of(via_let, &mut backend);
    let b = volume_of(via_helper, &mut backend);
    assert!(
        (a - b).abs() < a * 1e-9,
        "the same selective fillet built two ways must measure the same volume: {a} vs {b}"
    );
}

// ---- Sweep + loft (Pillar 2 Phase 3) -------------------------------------

#[test]
fn sweep_pipe_example_exports_valid_stl_and_step() {
    // The `sweep` builder, end to end: the elbow pipe example exports as a valid
    // STL/STEP through the real OCCT MakePipeShell.
    build_and_validate(
        include_str!("../../../examples/sweep_pipe.datum"),
        "sweep_pipe",
    );
}

#[test]
fn loft_transition_example_exports_valid_stl_and_step() {
    // The `loft` builder, end to end: the square-to-round transition example exports
    // as a valid STL/STEP through the real OCCT ThruSections.
    build_and_validate(
        include_str!("../../../examples/loft_transition.datum"),
        "loft_transition",
    );
}

#[test]
fn swept_pipe_volume_is_approximately_section_area_times_path_length() {
    // `sweep(circle_profile(d), arc_path(r, angle))` lowers to a real OCCT
    // MakePipeShell. By Pappus's theorem the swept solid's volume is the section AREA
    // times the path's CENTERLINE length: π·(d/2)² · (r·angle). For d = 10mm, r = 30mm,
    // angle = 90° (π/2): area ≈ 78.54 mm², centerline ≈ 47.12 mm, volume ≈ 3701 mm³.
    // This is the M1 "real geometry, not a stub" check for sweep. (Generous tolerance:
    // the polyline-approximated path and the pipe end-caps perturb the exact value.)
    let src = r#"
        fn main() { process fdm; emit p(); }
        fn p() -> Solid {
            return sweep(circle_profile(10.0mm), arc_path(30.0mm, 90deg));
        }
    "#;
    let result = compile(src);
    assert!(
        result.accepted(),
        "compile failed: {:?}",
        result.diagnostics
    );
    let design = result.design.as_ref().expect("sweep produced IR");

    let mut backend = OcctBackend::new();
    let handle = lower(design, &mut backend).expect("sweep lowers");
    let vol = backend.volume(handle).expect("OCCT measures swept volume");

    let area = std::f64::consts::PI * 5.0 * 5.0; // π·r², r = d/2 = 5mm
    let centerline = 30.0 * std::f64::consts::FRAC_PI_2; // r·angle, 90°
    let expected = area * centerline; // ≈ 3701 mm³
    assert!(
        vol.is_finite() && vol > 0.0,
        "a swept pipe has positive, finite volume, got {vol}"
    );
    assert!(
        (vol - expected).abs() < expected * 0.1,
        "swept pipe volume {vol} should be ~ section_area*path_length {expected} (within 10%)"
    );
}

#[test]
fn lofted_volume_is_between_its_two_section_extrusions() {
    // `loft([rect, circle], height, axis)` blends the two sections over the height. A
    // blended solid's volume must lie BETWEEN the two degenerate cases — extruding the
    // SMALLER section the whole height (a lower bound) and extruding the LARGER section
    // the whole height (an upper bound). This proves the loft really runs the kernel
    // ThruSections (real geometry, not a stub) AND blends (it is neither prism). Here
    // rect 40x20 (area 800) and circle d=15 (area ≈ 176.7) over 30mm.
    let loft_src = r#"
        fn main() { process fdm; emit b(); }
        fn b() -> Solid {
            return loft([rect_profile(40.0mm, 20.0mm), circle_profile(15.0mm)], 30.0mm, datum_z());
        }
    "#;
    // The lower-bound prism: the smaller (circle) section the whole height.
    let small_src = r#"
        fn main() { process fdm; emit b(); }
        fn b() -> Solid { return extrude(circle_profile(15.0mm), 30.0mm, datum_z()); }
    "#;
    // The upper-bound prism: the larger (rect) section the whole height.
    let big_src = r#"
        fn main() { process fdm; emit b(); }
        fn b() -> Solid { return extrude(rect_profile(40.0mm, 20.0mm), 30.0mm, datum_z()); }
    "#;
    let mut backend = OcctBackend::new();
    let lofted = volume_of(loft_src, &mut backend);
    let small = volume_of(small_src, &mut backend);
    let big = volume_of(big_src, &mut backend);
    assert!(
        lofted.is_finite() && lofted > 0.0,
        "a lofted solid has positive, finite volume, got {lofted}"
    );
    assert!(
        lofted > small && lofted < big,
        "lofted volume {lofted} should be between the small {small} and large {big} extrusions"
    );
}

#[test]
fn helix_sweep_builds_a_coarse_spring_with_positive_volume() {
    // A `helix_path` sweep is a spring/thread: the real OCCT sweep over a multi-turn
    // helical spine must yield a valid solid whose volume is the profile's AXIAL section
    // screwed along the axis — Pappus: area × 2π · centroid radius × turns. (The old
    // Frenet sweep left the z = 0 profile lying in the plane the helix starts along and
    // built a flat ribbon of ~6 % of that volume, which a bare `vol > 0` never caught.)
    let src = r#"
        fn main() { process fdm; emit s(); }
        fn s() -> Solid {
            return sweep(circle_profile(3.0mm), helix_path(20.0mm, 8.0mm, 3));
        }
    "#;
    let result = compile(src);
    assert!(
        result.accepted(),
        "compile failed: {:?}",
        result.diagnostics
    );
    let design = result.design.as_ref().expect("helix sweep produced IR");

    let mut backend = OcctBackend::new();
    let handle = lower(design, &mut backend).expect("helix sweep lowers");
    let vol = backend.volume(handle).expect("OCCT measures spring volume");
    // circle_profile is a fixed regular polygon: measure its area on the kernel too.
    let section = lower(
        compile(
            "fn main() { process fdm; emit extrude(circle_profile(3.0mm), 1.0mm, datum_z()); }",
        )
        .design
        .as_ref()
        .expect("section prism IR"),
        &mut backend,
    )
    .expect("section prism lowers");
    let area = backend.volume(section).expect("section area (1 mm prism)");
    let pappus = area * std::f64::consts::TAU * 20.0 * 3.0;
    assert!(
        ((vol - pappus) / pappus).abs() < 1e-4,
        "a helical spring holds area × 2π·R × turns = {pappus}, got {vol}"
    );

    // It exports a valid STL with many triangles (a helix is geometrically rich).
    let dir = std::env::temp_dir();
    let stl = dir.join("datum_m1_export_spring.stl");
    let tris = backend.write_stl(handle, &stl, 0.2).expect("STL export");
    assert!(tris > 50, "a helical spring has many triangles, got {tris}");
    let _ = std::fs::remove_file(&stl);
}

#[test]
fn a_helix_thread_ridge_fuses_onto_its_core_and_its_volume_is_exact() {
    // An M6-like external thread: a V ridge (axial section, x radially outward) screwed
    // nine turns along a helix of radius 2.1865 mm, its root 0.1 mm inside a Ø4.573 core.
    // The fuse must find the overlap (a multi-turn helicoidal face against a cylinder is
    // where OCCT's face/face intersection loses it: the fuse came back as the plain SUM of
    // the two volumes), and the ridge alone must hold its exact Pappus volume.
    let src = r#"
        fn main() { process fdm; emit fuse(core(), ridge()); }
        fn ridge() -> Solid {
            let prof = polygon_profile([(0mm, -0.4167mm), (0.6135mm, -0.0625mm),
                                        (0.6135mm, 0.0625mm), (0mm, 0.4167mm)]);
            return move(sweep(prof, helix_path(2.1865mm, 1mm, 9)), 2.1865mm, 0mm, 8mm);
        }
        fn core() -> Solid { return move(cylinder(4.573mm, 5.5mm, datum_z()), 0mm, 0mm, 9mm); }
    "#;
    let result = compile(src);
    assert!(
        result.accepted(),
        "compile failed: {:?}",
        result.diagnostics
    );
    let design = result.design.as_ref().expect("thread produced IR");
    let mut backend = OcctBackend::new();
    let fused = lower(design, &mut backend).expect("the threaded bolt lowers");
    let ridge_src = src.replace("emit fuse(core(), ridge());", "emit ridge();");
    let ridge = lower(
        compile(&ridge_src).design.as_ref().expect("ridge IR"),
        &mut backend,
    )
    .expect("the ridge lowers");
    let core_src = src.replace("emit fuse(core(), ridge());", "emit core();");
    let core = lower(
        compile(&core_src).design.as_ref().expect("core IR"),
        &mut backend,
    )
    .expect("the core lowers");
    let (vf, vr, vc) = (
        backend.volume(fused).unwrap(),
        backend.volume(ridge).unwrap(),
        backend.volume(core).unwrap(),
    );
    // Trapezoid (0..h, half-widths a at x = 0, b at x = h): area h·(a + b), centroid
    // x = h·(a + 2b) / (3·(a + b)).
    let (h, a, b) = (0.6135_f64, 0.4167_f64, 0.0625_f64);
    let area = h * (a + b);
    let xc = h * (a + 2.0 * b) / (3.0 * (a + b));
    let pappus = area * std::f64::consts::TAU * (2.1865 + xc) * 9.0;
    assert!(
        ((vr - pappus) / pappus).abs() < 1e-5,
        "ridge volume {vr} vs Pappus {pappus}"
    );
    let overlap = vr + vc - vf;
    assert!(
        overlap > 5.0 && overlap < 9.0,
        "the ridge root runs 0.1 mm inside the core for 5.5 turns (~6.9 mm³ of overlap): \
         fuse {vf}, ridge {vr}, core {vc}"
    );
    let common = backend.common_volume(core, ridge).unwrap();
    assert!(
        (common - overlap).abs() < 1e-3,
        "common {common} = ridge + core - fuse {overlap}"
    );
}

#[test]
fn a_helix_profile_taller_than_the_pitch_or_reaching_the_axis_is_e0443() {
    for (what, prof, radius) in [
        (
            "taller than the pitch (turn k runs into turn k + 1)",
            "polygon_profile([(0mm, -0.6mm), (0.5mm, 0mm), (0mm, 0.6mm)])",
            "3mm",
        ),
        (
            "reaching the axis (local x <= -radius)",
            "polygon_profile([(-3.5mm, -0.3mm), (0.5mm, 0mm), (-3.5mm, 0.3mm)])",
            "3mm",
        ),
    ] {
        let src = format!(
            "fn main() {{ process fdm; emit sweep({prof}, helix_path({radius}, 1mm, 4)); }}"
        );
        let result = compile(&src);
        assert!(
            result.accepted(),
            "{what}: compile failed: {:?}",
            result.diagnostics
        );
        let mut backend = OcctBackend::new();
        let err = lower(result.design.as_ref().unwrap(), &mut backend).expect_err(what);
        assert!(
            err.iter().any(|d| d.code.as_deref() == Some("E0443")),
            "{what}: {err:?}"
        );
    }
}

#[test]
fn a_union_of_moved_copies_writes_its_geometry_once_and_reads_back_whole() {
    // Ten moved copies of a drilled block (each `move` is a private deep copy) and one
    // DIFFERENT block: the STEP stores the drilled block's B-rep once and places it ten times
    // (instancing), so the file is a fraction of ten full copies — and reading it back gives
    // all eleven solids, at their own places, with their own volumes.
    let copies = r#"
        fn main() { process fdm; emit union(..[move(part(), i * 30mm, 0mm, 0mm) for i in 0..10], other()); }
        fn part() -> Solid {
            return cut(box(20mm, 20mm, 10mm), move(cylinder(6mm, 12mm, datum_z()), 10mm, 10mm, -1mm));
        }
        fn other() -> Solid { return move(box(20mm, 20mm, 12mm), 0mm, 40mm, 0mm); }
    "#;
    let one = r#"
        fn main() { process fdm; emit part(); }
        fn part() -> Solid {
            return cut(box(20mm, 20mm, 10mm), move(cylinder(6mm, 12mm, datum_z()), 10mm, 10mm, -1mm));
        }
    "#;
    let mut backend = OcctBackend::new();
    let dir = std::env::temp_dir();
    let mut sizes = Vec::new();
    let mut handles = Vec::new();
    for (name, src) in [("copies", copies), ("one", one)] {
        let result = compile(src);
        assert!(result.accepted(), "{name}: {:?}", result.diagnostics);
        let h = lower(result.design.as_ref().unwrap(), &mut backend).expect("lowers");
        let step = dir.join(format!(
            "datum_instancing_{}_{name}.step",
            std::process::id()
        ));
        backend.write_step(h, &step).expect("STEP export");
        sizes.push(std::fs::metadata(&step).unwrap().len());
        handles.push((h, step));
    }
    assert!(
        sizes[0] < 3 * sizes[1],
        "ten placed copies (+ one other block) cost far less than ten full copies: \
         {} bytes vs one copy {} bytes",
        sizes[0],
        sizes[1]
    );
    let (built, step) = &handles[0];
    let (read, _) = backend
        .import_step(step)
        .expect("the instanced STEP reads back");
    let built_vol = backend.volume(*built).unwrap();
    let read_vol = backend.volume(read).unwrap();
    assert!(
        (built_vol - read_vol).abs() < 1e-6 * built_vol,
        "same total volume: built {built_vol}, read {read_vol}"
    );
    // Every copy is back at its own place: the read-back shape coincides with the built one.
    let common = backend.common_volume(*built, read).unwrap();
    assert!(
        (common - built_vol).abs() < 1e-4 * built_vol,
        "the read-back solids sit where they were built: common {common} of {built_vol}"
    );
    for (_, step) in &handles {
        let _ = std::fs::remove_file(step);
    }
}

#[test]
fn lofted_solid_built_two_ways_measures_the_same_volume() {
    // DETERMINISM (design risk #2): the same loft, expressed two ways (inline vs via a
    // helper that returns the profiles' base solid path), must lower to the SAME
    // measured volume — the section discretization + even placement depend only on the
    // IR (the §3 contract), never the kernel's section order.
    let via_inline = r#"
        fn main() { process fdm; emit b(); }
        fn b() -> Solid {
            return loft([rect_profile(40.0mm, 20.0mm), circle_profile(15.0mm)], 30.0mm, datum_z());
        }
    "#;
    let via_let = r#"
        fn main() { process fdm; emit b(); }
        fn b() -> Solid {
            let a: Profile = rect_profile(40.0mm, 20.0mm);
            let c: Profile = circle_profile(15.0mm);
            let axis: Axis = datum_z();
            return loft([a, c], 30.0mm, axis);
        }
    "#;
    let mut backend = OcctBackend::new();
    let a = volume_of(via_inline, &mut backend);
    let b = volume_of(via_let, &mut backend);
    assert!(
        (a - b).abs() < a * 1e-9,
        "the same loft built two ways must measure the same volume: {a} vs {b}"
    );
}

#[test]
fn sweep_and_loft_reject_degenerate_inputs_not_crashing() {
    // The kernel boundary re-guards degenerate inputs (the lowerer already rejects
    // them as E0440/E0442, but a direct backend call must surface a clean Err, never a
    // crash). A single-point path and a <2-section loft are both rejected.
    use datum_core::geom::{PathSpec, PathSpecKind};
    let mut backend = OcctBackend::new();
    let square = backend
        .profile(&[(-5.0, -5.0), (5.0, -5.0), (5.0, 5.0), (-5.0, 5.0)])
        .expect("a square profile builds a face");
    // A degenerate helix-sampled path with a single point cannot be swept (the
    // B-spline fit needs at least two distinct points).
    let one_point = PathSpec {
        kind: PathSpecKind::Helix {
            radius: 10.0,
            pitch: 2.0,
            turns: 1.0,
        },
        points: vec![(0.0, 0.0, 0.0)],
    };
    assert!(
        backend.sweep(square, &one_point).is_err(),
        "a single-point path must surface as an Err, not a crash"
    );
    // A <2-section loft is degenerate.
    let one_section = [square];
    assert!(
        backend.loft(&one_section).is_err(),
        "a 1-section loft must surface as an Err, not a crash"
    );
}
