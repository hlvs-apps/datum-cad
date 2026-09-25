use datum_core::geom::{GeometryBackend, Handle};
use datum_occt::OcctBackend;

fn translated_box(b: &mut OcctBackend, size: [f64; 3], p: [f64; 3]) -> Handle {
    let h = b.box3(size[0], size[1], size[2]).unwrap();
    b.translate(h, p[0], p[1], p[2]).unwrap()
}

#[test]
fn tight_sweep_preserves_the_ledge_below_a_mushroom_cap() {
    let mut b = OcctBackend::new();
    let stem = b.box3(10., 10., 10.).unwrap();
    let cap = translated_box(&mut b, [20., 20., 4.], [-5., -5., 10.]);
    let part = b.fuse(stem, cap).unwrap();
    let swept = b.swept_volume(part, [0., 0., 1.], 25., 0.2, 0.1).unwrap();
    let ledge = translated_box(&mut b, [2., 2., 2.], [-3., 3., 4.]);
    assert!(
        b.common_volume(swept, ledge).unwrap() < 1e-7,
        "a silhouette prism incorrectly removes this ledge"
    );
    for z in [0., 0.037, 2., 9.4, 16., 25.] {
        let pose = b.translate(part, 0., 0., z).unwrap();
        let outside = b.cut(pose, swept).unwrap();
        assert!(
            b.volume(outside).unwrap().abs() < 1e-6,
            "the continuous sweep must contain the pose at {z}"
        );
    }
}

#[test]
fn box_sweep_works_in_oblique_and_negative_directions() {
    for direction in [
        [1., 0., 0.],
        [-1., 0., 0.],
        [0., 1., 0.],
        [0., -1., 0.],
        [0., 0., 1.],
        [0., 0., -1.],
        [1., 2., 3.],
        [-3., 2., -1.],
    ] {
        let mut b = OcctBackend::new();
        let part = b.box3(3., 4., 5.).unwrap();
        let swept = b.swept_volume(part, direction, 7., 0., 0.01).unwrap();
        let n = direction.iter().map(|x| x * x).sum::<f64>().sqrt();
        let v = direction.map(|x| x / n * 7.);
        let exact = 60. + 20. * v[0].abs() + 15. * v[1].abs() + 12. * v[2].abs();
        let volume = b.volume(swept).unwrap();
        assert!(
            volume >= exact - 1e-7 && volume < exact + 2.,
            "{direction:?}: {volume} vs {exact}"
        );
        for t in [0., 0.131, 0.5, 0.917, 1.] {
            let pose = b.translate(part, v[0] * t, v[1] * t, v[2] * t).unwrap();
            let outside = b.cut(pose, swept).unwrap();
            assert!(b.volume(outside).unwrap().abs() < 1e-7);
        }
    }
}

#[test]
fn invalid_parameters_fail_before_meshing() {
    let mut b = OcctBackend::new();
    let part = b.box3(3., 4., 5.).unwrap();
    for direction in [[0., 0., 0.], [f64::NAN, 1., 0.], [f64::INFINITY, 0., 0.]] {
        assert!(b.swept_volume(part, direction, 10., 0.2, 0.1).is_err());
    }
    for (travel, clearance, tolerance) in [
        (0., 0.2, 0.1),
        (10., -0.2, 0.1),
        (10., 0.2, 0.),
        (10., 0.2, f64::INFINITY),
    ] {
        assert!(b
            .swept_volume(part, [0., 0., 1.], travel, clearance, tolerance)
            .is_err());
    }
}

#[test]
fn curved_insert_keeps_radial_clearance_within_requested_tolerance() {
    let mut b = OcctBackend::new();
    let part = b.cylinder(10., 8.).unwrap();
    let swept = b.swept_volume(part, [0., 0., 1.], 12., 0.3, 0.1).unwrap();
    let bounds = b.measure_bbox(swept).unwrap();
    assert!(bounds.min[0] <= -5.3 && bounds.min[0] >= -5.4, "{bounds:?}");
    assert!(bounds.max[0] >= 5.3 && bounds.max[0] <= 5.4, "{bounds:?}");
    assert!(bounds.min[2] <= -0.3 && bounds.min[2] >= -0.4, "{bounds:?}");
    assert!(bounds.max[2] >= 20.3 && bounds.max[2] <= 20.4, "{bounds:?}");
}

#[test]
fn sweep_preserves_disconnected_components_and_is_deterministic() {
    let mut b = OcctBackend::new();
    let a = b.box3(2., 2., 2.).unwrap();
    let other = translated_box(&mut b, [2., 2., 2.], [20., 0., 0.]);
    let parts = b.compound(&[a, other]).unwrap();
    let first = b.swept_volume(parts, [0., 0., 1.], 5., 0.2, 0.1).unwrap();
    let second = b.swept_volume(parts, [0., 0., 1.], 5., 0.2, 0.1).unwrap();
    assert_eq!(
        b.triangulate(first, 0.1).unwrap(),
        b.triangulate(second, 0.1).unwrap()
    );
    let gap = translated_box(&mut b, [10., 1., 1.], [5., 0.5, 1.]);
    assert_eq!(b.common_volume(first, gap).unwrap(), 0.);
    for h in [a, other] {
        let missing = b.cut(h, first).unwrap();
        assert_eq!(b.volume(missing).unwrap(), 0.);
    }
}

#[test]
fn transforms_of_a_swept_mesh_match_the_original_frame() {
    let mut b = OcctBackend::new();
    let shape = b.box3(2., 3., 4.).unwrap();
    let swept = b.swept_volume(shape, [0., 0., 1.], 5., 0.2, 0.1).unwrap();
    let before = b.volume(swept).unwrap();
    let rotated = b.rotate(swept, 1., 2., 3., 0.71).unwrap();
    let translated = b.translate(rotated, 17., -9., 11.).unwrap();
    let moved_back = b.translate(translated, -17., 9., -11.).unwrap();
    let restored = b.rotate(moved_back, 1., 2., 3., -0.71).unwrap();
    assert!((b.volume(restored).unwrap() - before).abs() < 1e-8);
    let missing = b.cut(swept, restored).unwrap();
    assert!(b.volume(missing).unwrap().abs() < 1e-7);
    assert!(b.rotate(swept, 0., 0., 0., 1.).is_err());
    assert!(b.translate(swept, f64::INFINITY, 0., 0.).is_err());
}

#[test]
fn uneven_bspline_parameters_do_not_force_geometric_tolerance_inflation() {
    let mut b = OcctBackend::new();
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../examples/vendor/parameterized_box.step");
    let (part, _) = b.import_step(&path).unwrap();
    let (mesh, error) = b.certified_triangulate(part, 0.025).unwrap();
    assert!(error <= 0.025);
    assert!(
        mesh.tris.len() < 1000,
        "a flat but unevenly parameterized patch should not need a dense export"
    );
    let sweep = b.swept_volume(part, [1., 2., 3.], 15., 0.2, 0.1).unwrap();
    let pose = b.translate(part, 0., 0., 0.).unwrap();
    let outside = b.cut(pose, sweep).unwrap();
    assert!(b.volume(outside).unwrap().abs() < 1e-7);
}

#[test]
fn parallel_convex_batches_are_repeatable() {
    let mut b = OcctBackend::new();
    let mut parts = Vec::new();
    for i in 0..64 {
        parts.push(translated_box(
            &mut b,
            [2., 3., 4.],
            [f64::from(i % 8) * 10., f64::from(i / 8) * 10., 0.],
        ));
    }
    let input = b.compound(&parts).unwrap();
    let first = b
        .swept_volume(input, [0.2, -0.3, 1.], 5., 0.1, 0.05)
        .unwrap();
    let reference = b.triangulate(first, 0.1).unwrap();
    for _ in 0..2 {
        let next = b
            .swept_volume(input, [0.2, -0.3, 1.], 5., 0.1, 0.05)
            .unwrap();
        assert!(
            b.triangulate(next, 0.1).unwrap() == reference,
            "parallel sweep must return identical meshes"
        );
    }
}

#[test]
fn swept_volume_is_a_normal_native_solid() {
    let mut b = OcctBackend::new();
    let base = b.box3(3., 4., 5.).unwrap();
    let swept = b.swept_volume(base, [1., 2., 3.], 7., 0.2, 0.1).unwrap();
    assert!(b.solid_is_valid(swept).unwrap());
    assert!(b.centroid(swept).unwrap().iter().all(|v| v.is_finite()));
    let second = b.swept_volume(swept, [0., 0., 1.], 3., 0.2, 0.1).unwrap();
    assert!(b.volume(second).unwrap() > b.volume(swept).unwrap());
    let path = std::env::temp_dir().join(format!("datum_sweep_normal_{}.step", std::process::id()));
    b.write_step(swept, &path).unwrap();
    let (read, _) = b.import_step(&path).unwrap();
    assert!(b.solid_is_valid(read).unwrap());
    assert!((b.volume(read).unwrap() - b.volume(swept).unwrap()).abs() < 1e-5);
    std::fs::remove_file(path).unwrap();
}

#[test]
fn minimum_sweep_tolerance_supports_mixed_native_cut() {
    let mut b = OcctBackend::new();
    let base = b.box3(3., 4., 5.).unwrap();
    let insert = b.box3(1., 1., 1.).unwrap();
    let sweep = b
        .swept_volume(insert, [0., 0., 1.], 7., 0., 0.00001)
        .unwrap();
    let result = b.cut(base, sweep).unwrap();
    assert!(b.volume(result).unwrap() < 60.);
}

#[test]
fn distant_sweep_cut_of_a_curved_base_keeps_e0468() {
    let program=datum_core::compile("fn main() { let c = move(box(1mm,1mm,1mm),50mm,0mm,0mm); emit cut(cylinder(10mm,10mm,datum_z()),swept_volume(c,0,0,1,3mm,0.3mm,0.1mm)); }");
    let design = program.design.unwrap();
    let errors = datum_core::geom::lower(&design, &mut OcctBackend::new()).unwrap_err();
    assert!(
        errors.iter().any(|e| e.code.as_deref() == Some("E0468")),
        "{errors:?}"
    );
}
