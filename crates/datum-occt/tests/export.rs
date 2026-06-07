//! End-to-end M1 export tests: compile a `.datum` source (the shipped examples),
//! lower the IR through the real OCCT backend, and assert the exported STL/STEP
//! are structurally valid.
//!
//! Per the design doc's determinism caveat, these assert STRUCTURE (file exists,
//! non-empty, valid header, triangle/entity counts > 0), never byte-identity —
//! OCCT geometry is not guaranteed bit-reproducible across platforms.

use datum_core::geom::{lower, lower_standard_part, GeometryBackend};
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
        step_text.contains("MANIFOLD_SOLID_BREP") || step_text.contains("CLOSED_SHELL") || step_text.contains("ADVANCED_BREP_SHAPE_REPRESENTATION"),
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
    let vol = backend.volume(handle).expect("OCCT measures revolve volume");
    let expected = std::f64::consts::PI * 20.0 * 20.0 * 6.0; // π·r²·h
    assert!(
        (vol - expected).abs() < expected * 1e-3,
        "full-turn revolve volume {vol} should equal the analytic disc {expected}"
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
        backend.volume(handle).expect("OCCT measures revolve volume")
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
    assert!(raw_design.accepted(), "raw box compile: {:?}", raw_design.diagnostics);
    let filleted_design = compile(filleted_src);
    assert!(
        filleted_design.accepted(),
        "filleted box compile: {:?}",
        filleted_design.diagnostics
    );

    let mut backend = OcctBackend::new();
    let raw = lower(raw_design.design.as_ref().unwrap(), &mut backend).expect("raw box lowers");
    let raw_vol = backend.volume(raw).expect("OCCT measures raw box volume");

    let filleted = lower(filleted_design.design.as_ref().unwrap(), &mut backend)
        .expect("filleted box lowers");
    let filleted_vol = backend.volume(filleted).expect("OCCT measures filleted box volume");

    assert!(raw_vol > 0.0, "raw box has positive volume, got {raw_vol}");
    assert!(filleted_vol > 0.0, "filleted box has positive volume, got {filleted_vol}");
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
    let rounded = backend.fillet(cube2, 3.0).expect("a 3mm fillet on a 20mm cube succeeds");
    let rounded_vol = backend.volume(rounded).expect("rounded volume");
    assert!(rounded_vol < raw, "a real fillet removes material: {rounded_vol} < {raw}");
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
    assert!(raw_design.accepted(), "raw box compile: {:?}", raw_design.diagnostics);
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
    let chamfered_vol = backend.volume(chamfered).expect("OCCT measures chamfered box volume");

    assert!(raw_vol > 0.0, "raw box has positive volume, got {raw_vol}");
    assert!(chamfered_vol > 0.0, "chamfered box has positive volume, got {chamfered_vol}");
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
    let bevelled = backend.chamfer(cube2, 3.0).expect("a 3mm chamfer on a 20mm cube succeeds");
    let bevelled_vol = backend.volume(bevelled).expect("bevelled volume");
    assert!(bevelled_vol < raw, "a real chamfer removes material: {bevelled_vol} < {raw}");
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
    let vol = backend.volume(handle).expect("OCCT measures hex prism volume");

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
    assert!(result.accepted(), "compile failed: {:?}", result.diagnostics);
    let design = result.design.as_ref().expect("produced IR");

    let mut backend = OcctBackend::new();
    let handle = lower(design, &mut backend).expect("rect extrude lowers");
    let vol = backend.volume(handle).expect("OCCT measures extruded box volume");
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
    let vol = backend.volume(handle).expect("OCCT measures pattern volume");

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
    let vol = backend.volume(handle).expect("OCCT measures pattern volume");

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
    assert!(tris > 0, "`{name}` envelope STL should have triangles, got {tris}");
    let stl_bytes = std::fs::read(&stl).expect("read STL");
    assert!(stl_bytes.len() > 100, "`{name}` envelope STL suspiciously small");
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
