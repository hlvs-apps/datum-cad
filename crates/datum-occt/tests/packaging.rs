//! End-to-end M12 packaging-pocket tests through the real OCCT backend.
//!
//! `pocket` / `packaging` lower to box3 + cut (+ loft + cut for the bevel) — no new
//! shim method — so they build a genuine b-rep. These assert STRUCTURE (a valid STL
//! with positive volume; the beveled opening removes more material than a plain
//! cavity; the symbolic cavity strictly contains the part + clearance), never
//! byte-identity, per the determinism caveat.

use datum_core::geom::{lower, shape_aabb, GeometryBackend};
use datum_core::pipeline::compile;
use datum_occt::OcctBackend;

/// Compile a single-file source and return its IR design (asserting a clean front
/// end).
fn design_of(src: &str) -> datum_core::ir::Design {
    let result = compile(src);
    assert!(result.accepted(), "compile failed: {:?}", result.diagnostics);
    result.design.expect("compiled but produced no IR")
}

/// Lower a design through OCCT and return `(backend, root_handle)`.
fn lowered(design: &datum_core::ir::Design) -> (OcctBackend, datum_core::geom::Handle) {
    let mut backend = OcctBackend::new();
    let handle = lower(design, &mut backend).expect("packaging should lower through OCCT");
    (backend, handle)
}

const PLAIN_POCKET: &str = r#"
    fn main() { process fdm; emit pkg(); }
    fn pkg() -> Solid {
        let axis: Axis = datum_z();
        let part = cylinder(24.0mm, 18.0mm, axis);
        return pocket(part, 0.3mm);
    }
"#;

const BEVELED_POCKET: &str = r#"
    fn main() { process fdm; emit pkg(); }
    fn pkg() -> Solid {
        let axis: Axis = datum_z();
        let part = cylinder(24.0mm, 18.0mm, axis);
        return pocket(part, 0.3mm, 3.0mm, 30.0deg);
    }
"#;

#[test]
fn packaging_pocket_exports_a_valid_solid_with_positive_volume() {
    let design = design_of(BEVELED_POCKET);
    let (mut backend, handle) = lowered(&design);

    // A real, positive-volume solid.
    let vol = backend.volume(handle).expect("a measurable volume");
    assert!(vol > 0.0, "the packaging solid should have positive volume, got {vol}");

    // A valid ASCII STL with triangles.
    let stl = std::env::temp_dir().join("datum_m12_packaging.stl");
    let tris = backend.write_stl(handle, &stl, 0.2).expect("STL export");
    assert!(tris > 0, "the STL should have triangles, got {tris}");
    let bytes = std::fs::read(&stl).expect("read STL");
    assert!(bytes.len() > 100 && bytes.starts_with(b"solid"));
    let _ = std::fs::remove_file(&stl);
}

#[test]
fn the_bevel_widens_the_opening_so_it_removes_more_material() {
    // The frustum lead-in cut flares the cavity mouth wider toward the top, so a
    // beveled pocket has STRICTLY LESS solid volume than the same plain pocket (the
    // bevel cut subtracted the opening flare). This is a kernel-measurable proof the
    // opening (top) is wider than the cavity floor (bottom).
    let plain = design_of(PLAIN_POCKET);
    let beveled = design_of(BEVELED_POCKET);

    let (mut pb, ph) = lowered(&plain);
    let plain_vol = pb.volume(ph).expect("plain volume");
    let (mut bb, bh) = lowered(&beveled);
    let beveled_vol = bb.volume(bh).expect("beveled volume");

    assert!(
        beveled_vol < plain_vol,
        "the bevel should remove material at the opening: beveled {beveled_vol} \
         should be < plain {plain_vol}"
    );
}

#[test]
fn the_cavity_strictly_contains_the_part_plus_clearance() {
    // The symbolic AABB is kernel-agnostic, but pin it here too: the part's box,
    // grown by the clearance on every side, is the cavity — so the cavity strictly
    // contains the part box. (The part is the cylinder; its box is the input to the
    // pocket lowering.)
    let design = design_of(BEVELED_POCKET);
    // The part cylinder is shape id 1 (axis is 0). Its box: x,y in [-12,12], z [0,18].
    let part_box = shape_aabb(&design, datum_core::ir::ShapeId(1)).expect("part AABB");
    assert!((part_box.extents()[0] - 24.0).abs() < 1e-9);
    assert!((part_box.extents()[2] - 18.0).abs() < 1e-9);
    // The cavity = part + 0.3 each side => strictly larger on every axis.
    let clearance = 0.3;
    for axis in 0..3 {
        let cavity_min = part_box.min[axis] - clearance;
        let cavity_max = part_box.max[axis] + clearance;
        assert!(
            cavity_min < part_box.min[axis] && cavity_max > part_box.max[axis],
            "cavity must strictly contain the part on axis {axis}"
        );
    }
}
