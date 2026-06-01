//! End-to-end M1 export tests: compile a `.datum` source (the shipped examples),
//! lower the IR through the real OCCT backend, and assert the exported STL/STEP
//! are structurally valid.
//!
//! Per the design doc's determinism caveat, these assert STRUCTURE (file exists,
//! non-empty, valid header, triangle/entity counts > 0), never byte-identity —
//! OCCT geometry is not guaranteed bit-reproducible across platforms.

use datum_core::geom::{lower, GeometryBackend};
use datum_core::pipeline::compile;
use datum_occt::OcctBackend;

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

#[test]
fn bushing_example_exports_valid_stl_and_step() {
    build_and_validate(include_str!("../../../examples/bushing.datum"), "bushing");
}

#[test]
fn gear_pair_example_exports_valid_stl_and_step() {
    build_and_validate(include_str!("../../../examples/gear_pair.datum"), "gear_pair");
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
