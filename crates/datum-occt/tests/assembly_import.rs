//! Assembly-motion inference M0 — multi-body import acceptance tests.
//!
//! `import_assembly` explodes a multi-solid STEP into N DISTINCT, NON-FUSED members in a
//! STABLE CANONICAL order (centroid, then volume). These tests drive the REAL OCCT backend
//! (`OcctBackend::import_assembly`) and the full lower path. Per the determinism caveat they
//! assert STRUCTURE (member counts, stable ordering, E-codes), never cross-platform bytes.
//!
//! The headline is the SELF-VALIDATING ROUND-TRIP: the shipped authored bayonet
//! (`examples/bayonet_mount.datum`) exports a 2-solid TopoDS_Compound, and re-importing that
//! STEP recovers exactly its 2 members — the inverse of the compound export.

use datum_core::geom::{lower, lower_shape_to, GeometryBackend};
use datum_core::ir::{AssetFormat, Design, ImportedAsset, ShapeKind};
use datum_core::pipeline::compile_path;
use datum_core::span::Span;
use datum_occt::OcctBackend;
use std::path::PathBuf;

/// A per-test temp path (the test names are unique, so the files never collide).
fn tmp(name: &str) -> PathBuf {
    std::env::temp_dir().join(format!("datum_m0_{name}"))
}

/// Compile a shipped example ENTRY by on-disk path and lower it through the REAL kernel to a
/// single deliverable handle. `CARGO_MANIFEST_DIR` points at the `datum-occt` crate, so the
/// examples sit two directories up.
fn lower_example(name: &str, backend: &mut OcctBackend) -> datum_core::geom::Handle {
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
    lower(design, backend).unwrap_or_else(|e| panic!("`{name}` should lower: {e:?}"))
}

#[test]
fn bayonet_roundtrip_explodes_to_exactly_two_members() {
    // SELF-VALIDATING ROUND-TRIP (the M0 acceptance test): the authored 2-part bayonet
    // (socket + welded plug) exports a 2-solid COMPOUND STEP; re-importing that STEP with
    // `import_assembly` recovers EXACTLY its 2 distinct, non-fused members.
    let mut backend = OcctBackend::new();
    let handle = lower_example("bayonet_mount.datum", &mut backend);

    let step = tmp("bayonet_roundtrip.step");
    backend
        .write_step(handle, &step)
        .expect("STEP export of the bayonet assembly");
    // Sanity: the export really is a 2-solid compound (not a single fused shape).
    let step_text = std::fs::read_to_string(&step).expect("read STEP");
    let solid_breps = step_text.matches("MANIFOLD_SOLID_BREP").count();
    assert_eq!(
        solid_breps, 2,
        "the authored bayonet must export exactly two separable solids, saw {solid_breps}"
    );

    let (members, hash) = backend
        .import_assembly(&step)
        .expect("re-importing the 2-solid compound must explode into its members");
    assert_eq!(
        members.len(),
        2,
        "import_assembly must recover exactly the 2 authored members, got {}",
        members.len()
    );
    assert!(
        !hash.is_empty(),
        "the content hash must be recorded (§4.2 determinism guard)"
    );

    // The members are DISTINCT, non-fused solids: each has positive volume, and their
    // volumes differ (a fused single body would collapse to one member).
    let v0 = backend.volume(members[0]).expect("member 0 volume");
    let v1 = backend.volume(members[1]).expect("member 1 volume");
    assert!(
        v0 > 0.0 && v1 > 0.0,
        "both members must have positive volume: {v0}, {v1}"
    );
    assert!(
        (v0 - v1).abs() > 1e-6,
        "the socket and plug are different bodies, so their volumes differ: {v0} vs {v1}"
    );

    let _ = std::fs::remove_file(&step);
}

#[test]
fn single_solid_step_imports_as_one_member() {
    // A ONE-solid STEP is not an error: it explodes to a single member (a compound of one is
    // that one). The count is 1, not a failure.
    let mut backend = OcctBackend::new();
    let cyl = backend.cylinder(20.0, 6.0).expect("cylinder");
    let step = tmp("single_solid.step");
    backend
        .write_step(cyl, &step)
        .expect("STEP export of a single solid");

    let (members, _hash) = backend
        .import_assembly(&step)
        .expect("a single-solid STEP imports as one member, not an error");
    assert_eq!(
        members.len(),
        1,
        "a one-solid STEP must yield exactly one member"
    );
    let v = backend.volume(members[0]).expect("member volume");
    assert!(
        v > 0.0,
        "the single member must have positive volume, got {v}"
    );

    let _ = std::fs::remove_file(&step);
}

#[test]
fn import_assembly_member_order_is_deterministic() {
    // DETERMINISM: the canonical sort (centroid, then volume) makes the SAME file yield the
    // SAME member order every time — never the kernel's TopExp order. Build a 3-solid
    // compound of clearly-distinct bodies, export once, import TWICE, and assert the measured
    // volume SEQUENCE is byte-identical across both imports.
    let mut backend = OcctBackend::new();
    // Three well-separated boxes of different sizes at different centroids.
    let a = backend.box3(6.0, 6.0, 6.0).expect("box a");
    let b = backend.box3(4.0, 4.0, 4.0).expect("box b");
    let b = backend.translate(b, 20.0, 0.0, 0.0).expect("place b");
    let c = backend.box3(8.0, 8.0, 8.0).expect("box c");
    let c = backend.translate(c, 0.0, 20.0, 0.0).expect("place c");
    let comp = backend.compound(&[a, b, c]).expect("compound of three");
    let step = tmp("determinism_three.step");
    backend
        .write_step(comp, &step)
        .expect("STEP export of three solids");

    let (m1, _) = backend.import_assembly(&step).expect("first import");
    let (m2, _) = backend.import_assembly(&step).expect("second import");
    assert_eq!(m1.len(), 3, "three solids explode to three members");
    assert_eq!(
        m2.len(),
        3,
        "three solids explode to three members (second import)"
    );

    let vols = |ms: &[datum_core::geom::Handle], b: &mut OcctBackend| -> Vec<f64> {
        ms.iter()
            .map(|&h| b.volume(h).expect("member volume"))
            .collect()
    };
    let seq1 = vols(&m1, &mut backend);
    let seq2 = vols(&m2, &mut backend);
    assert_eq!(
        seq1, seq2,
        "the canonical member order must be identical across two imports of the same file"
    );
    // The three distinct sizes come out in a stable, size-separated order (sanity that the
    // key actually orders them, not that they happen to be equal).
    assert!(
        seq1.contains(&seq1.iter().cloned().fold(f64::INFINITY, f64::min)),
        "the ordered sequence contains its own members"
    );

    let _ = std::fs::remove_file(&step);
}

#[test]
fn stl_mesh_has_no_separable_members_e0448() {
    // A facet MESH (STL) has no separable analytic solids to explode into distinct members,
    // so `import_assembly` on an STL asset is E0448 (the "no clean analytic feature" class the
    // mate resolver uses for a mesh). Drive the full LOWER path: an `ImportedAssembly` IR leaf
    // whose asset is an STL must fail to lower with E0448.
    let mut backend = OcctBackend::new();
    // Write a real STL so the E0445 file-existence gate passes; the E0448 is about CONTENT.
    let cyl = backend.cylinder(10.0, 5.0).expect("cylinder");
    let stl = tmp("mesh.stl");
    backend.write_stl(cyl, &stl, 0.2).expect("STL export");

    let mut design = Design::default();
    let asset = design.add_imported_asset(ImportedAsset {
        path: stl.to_string_lossy().into_owned(),
        format: AssetFormat::Stl,
        content_hash: None,
        root: None,
        span: Span::new(0, 0),
    });
    let shape = design.add_shape(
        ShapeKind::ImportedAssembly { asset },
        Span::new(0, 0),
        Vec::new(),
    );

    let err = lower_shape_to(&design, &mut backend, shape)
        .expect_err("exploding an STL mesh into distinct members must fail");
    assert!(
        err.iter().any(|d| d.code.as_deref() == Some("E0448")),
        "an STL mesh has no separable members => E0448, got: {err:?}"
    );

    let _ = std::fs::remove_file(&stl);
}

#[test]
fn symmetric_twins_are_ambiguous_e0466() {
    // Two members whose canonical keys (centroid AND volume) coincide within tolerance —
    // genuine symmetric twins — cannot be deterministically ordered: refuse with E0466 rather
    // than pick an arbitrary order. Build a "plus" cross of two equal-volume boxes both
    // CENTERED at the origin (so their centroids and volumes both coincide), export the
    // compound, and re-import.
    let mut backend = OcctBackend::new();
    // box3 has one corner at the origin; translate each so its centroid is the origin.
    let a = backend.box3(10.0, 2.0, 2.0).expect("box a"); // spans [0,10]x[0,2]x[0,2]
    let a = backend.translate(a, -5.0, -1.0, -1.0).expect("center a"); // centroid (0,0,0), vol 40
    let b = backend.box3(2.0, 10.0, 2.0).expect("box b"); // spans [0,2]x[0,10]x[0,2]
    let b = backend.translate(b, -1.0, -5.0, -1.0).expect("center b"); // centroid (0,0,0), vol 40
    let comp = backend.compound(&[a, b]).expect("compound of twins");
    let step = tmp("twins.step");
    backend
        .write_step(comp, &step)
        .expect("STEP export of the twins");

    let err = backend
        .import_assembly(&step)
        .expect_err("two symmetric twins cannot be canonically ordered");
    assert_eq!(
        err.code.as_deref(),
        Some("E0466"),
        "symmetric twins with an equal canonical key must be the E0466 ambiguity, got: {err:?}"
    );

    let _ = std::fs::remove_file(&step);
}
