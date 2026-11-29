//! An n-ary `fuse(a, b, c, …)` never drops an operand — and neither does a binary one.
//!
//! A printed nut cutter (core bore + helical thread ridge + entry countersink cone) fused in
//! ONE n-ary General Fuse came back from OCCT as the bare core: the ridge and the cone were
//! gone, `IsDone` was true and the only sign was a warning
//! (`BOPAlgo_AlertAcquiredSelfIntersection`), in the M12 case not even that. The cause was
//! the RIDGE, not the n-ary fuse: the countersink's top circle lies on the ridge's inner
//! helical face, which `BRepOffsetAPI_MakePipeShell` builds up to ~2e-5 mm off the exact
//! sweep while declaring a tolerance of 1e-7 — so even the binary `ridge ∪ cone` measured
//! 0 mm³. Every sweep now declares its real surface error, and the plain n-ary fuse (no
//! check, no fallback) measures exactly what the fold measures.

use datum_core::geom::{lower, GeometryBackend};
use datum_core::pipeline::compile;
use datum_occt::OcctBackend;

/// The M6 x 1 nut cutter of the thread test coupon, its three operands spelled out.
const CORE: &str = "move(cylinder(5.2922mm, 7mm, datum_z()), 0mm, 0mm, -1mm)";
const RIDGE: &str = "move(sweep(polygon_profile([(0mm, -0.4689mm), (0.5539mm, -0.1491mm), \
                     (0.5539mm, 0.1491mm), (0mm, 0.4689mm)]), helix_path(2.5961mm, 1mm, 7)), \
                     2.5961mm, 0mm, -1mm)";
const CSK: &str = "cone(6.7mm, 5.1922mm, 0.7539mm, datum_z())";

fn volume_of(expr: &str) -> f64 {
    let src = format!(
        "fn main() {{ process fdm; emit nut(); }}\nfn nut() -> Solid {{ return {expr}; }}\n"
    );
    let design = compile(&src);
    assert!(design.accepted(), "compile: {:?}", design.diagnostics);
    let mut backend = OcctBackend::new();
    // Measure the kernel, not a disk-cache hit.
    backend.set_geom_cache_dir(None);
    let h = lower(design.design.as_ref().unwrap(), &mut backend).expect("lowers");
    backend.volume(h).expect("OCCT measures volume")
}

#[test]
fn an_n_ary_fuse_keeps_every_operand_of_a_thread_cutter() {
    let core = volume_of(CORE);
    let ridge = volume_of(RIDGE);
    let folded = volume_of(&format!("fuse(fuse({CORE}, {RIDGE}), {CSK})"));
    let n_ary = volume_of(&format!("fuse({CORE}, {RIDGE}, {CSK})"));
    assert!(
        folded > core + 0.5 * ridge,
        "the fold keeps the ridge: {folded} (core alone {core}, ridge {ridge})"
    );
    assert!(
        (n_ary - folded).abs() < 1e-6 * folded,
        "the n-ary fuse {n_ary} must keep every operand like the fold {folded} (core alone {core})"
    );
}

/// The M12 x 1.75 nut cutter (flank play 0.35): here the n-ary fuse used to lose the ridge
/// with NO warning at all.
const M12_CORE: &str = "move(cylinder(10.95564mm, 20.5mm, datum_z()), 0mm, 0mm, -1.75mm)";
const M12_RIDGE: &str = "move(sweep(polygon_profile([(0mm, -0.843868mm), (0.72218mm, -0.426925mm), \
                         (0.72218mm, 0.426925mm), (0mm, 0.843868mm)]), helix_path(5.42782mm, 1.75mm, 12)), \
                         5.42782mm, 0mm, -1.75mm)";
const M12_CAP: &str = "move(cylinder(12.7mm, 1.01mm, datum_z()), 0mm, 0mm, -1mm)";
const M12_CSK: &str = "cone(12.7mm, 10.85564mm, 0.92218mm, datum_z())";
const M12_EXIT: &str = "move(cone(10.93564mm, 11.95564mm, 0.51mm, datum_z()), 0mm, 0mm, 16.5mm)";

#[test]
fn an_n_ary_fuse_of_five_thread_cutter_operands_keeps_every_one() {
    let folded = volume_of(&format!(
        "fuse(fuse(fuse(fuse({M12_CORE}, {M12_RIDGE}), {M12_CAP}), {M12_CSK}), {M12_EXIT})"
    ));
    let n_ary = volume_of(&format!(
        "fuse({M12_CORE}, {M12_RIDGE}, {M12_CAP}, {M12_CSK}, {M12_EXIT})"
    ));
    let core = volume_of(M12_CORE);
    let ridge = volume_of(M12_RIDGE);
    assert!(
        folded > core + 0.5 * ridge,
        "the fold keeps the ridge: {folded} (core alone {core}, ridge {ridge})"
    );
    assert!(
        (n_ary - folded).abs() < 1e-6 * folded,
        "the n-ary fuse {n_ary} must keep every operand like the fold {folded} (core alone {core})"
    );
}

/// The pair that broke both fuses on its own: a helical ridge and a cone whose top circle
/// lies exactly on the ridge's inner face. Their union is `ridge + cone - common`.
#[test]
fn a_sweep_fused_with_a_cone_touching_its_face_keeps_both() {
    for (ridge, cone) in [(RIDGE, CSK), (M12_RIDGE, M12_CSK)] {
        let r = volume_of(ridge);
        let c = volume_of(cone);
        let both = volume_of(&format!("intersect({ridge}, {cone})"));
        let union = volume_of(&format!("fuse({ridge}, {cone})"));
        let want = r + c - both;
        assert!(
            (union - want).abs() < 1e-5 * want,
            "ridge {r} + cone {c} - common {both} = {want}, fused {union}"
        );
    }
}
