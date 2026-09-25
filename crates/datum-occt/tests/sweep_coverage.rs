//! Public API regressions for the mesh/native boundary and generic STEP writer.
use datum_core::geom::{GeometryBackend, Handle};
use datum_occt::OcctBackend;

fn sweep(b: &mut OcctBackend) -> Handle {
    let base = b.box3(2., 3., 4.).unwrap();
    b.swept_volume(base, [0., 0., 1.], 2., 0., 0.01).unwrap()
}

fn roundtrip(b: &mut OcctBackend, h: Handle, name: &str) {
    let path = std::env::temp_dir().join(format!("datum_audit_{name}_{}.step", std::process::id()));
    let expected = b.volume(h).unwrap();
    b.write_step(h, &path).unwrap();
    let text = std::fs::read_to_string(&path).unwrap();
    assert!(text.contains("ISO-10303-21"));
    let (read, _) = b.import_step(&path).unwrap();
    assert!(b.solid_is_valid(read).unwrap());
    assert!((b.volume(read).unwrap() - expected).abs() < expected * 1e-8);
    std::fs::remove_file(path).unwrap();
}

#[test]
fn ordinary_large_compound_step_roundtrip() {
    let mut b = OcctBackend::new();
    let box_ = b.box3(2., 3., 4.).unwrap();
    let parts: Vec<_> = (0..90)
        .map(|i| b.translate(box_, f64::from(i) * 5., 0., 0.).unwrap())
        .collect();
    let compound = b.compound(&parts).unwrap();
    roundtrip(&mut b, compound, "large_compound");
}

#[test]
fn ordinary_large_polygonal_solid_step_roundtrip() {
    let mut b = OcctBackend::new();
    let polygon: Vec<_> = (0..514)
        .map(|i| {
            let angle = std::f64::consts::TAU * f64::from(i) / 514.;
            (10. * angle.cos(), 10. * angle.sin())
        })
        .collect();
    let profile = b.profile(&polygon).unwrap();
    let h = b.extrude(profile, 4.).unwrap();
    roundtrip(&mut b, h, "large_solid");
}

#[test]
fn conical_surface_certificate_accepts_frustum_and_rejects_unproven_apex() {
    let mut b = OcctBackend::new();
    for top in [0., 2.] {
        let h = b.cone(6., top, 5.).unwrap();
        let result = b.certified_triangulate(h, 0.05);
        if top == 0. {
            assert!(result
                .unwrap_err()
                .message
                .contains("within six refinements"));
            continue;
        }
        let (mesh, error) = result.unwrap();
        assert!(!mesh.tris.is_empty());
        assert!(error > 0. && error <= 0.05);
    }
}

#[test]
fn ordinary_large_step_keeps_void_orientation() {
    let mut b = OcctBackend::new();
    let outer = b.box3(4., 4., 4.).unwrap();
    let inner = b.box3(2., 2., 2.).unwrap();
    let inner = b.translate(inner, 1., 1., 1.).unwrap();
    let hollow = b.cut(outer, inner).unwrap();
    let parts: Vec<_> = (0..45)
        .map(|i| b.translate(hollow, f64::from(i) * 6., 0., 0.).unwrap())
        .collect();
    let compound = b.compound(&parts).unwrap();
    roundtrip(&mut b, compound, "voids");
}

#[test]
fn curved_booleans_preserve_volume_identities_in_both_operand_orders() {
    let mut b = OcctBackend::new();
    let swept = sweep(&mut b);
    let curved = b.cylinder(4., 4.).unwrap();
    let a = b.volume(swept).unwrap();
    let c = b.volume(curved).unwrap();
    let common = b.common_volume(swept, curved).unwrap();
    assert!(common > 1. && common < a.min(c));
    for (left, right, volume) in [(swept, curved, a), (curved, swept, c)] {
        let cut = b.cut(left, right).unwrap();
        let union = b.fuse(left, right).unwrap();
        assert!(b.solid_is_valid(cut).unwrap());
        assert!(b.solid_is_valid(union).unwrap());
        assert!((b.volume(cut).unwrap() + common - volume).abs() < 1e-5);
        assert!((b.volume(union).unwrap() + common - a - c).abs() < 1e-5);
    }
}

#[test]
fn transformed_mesh_materializes_independently_of_cached_original() {
    let mut b = OcctBackend::new();
    let h = sweep(&mut b);
    let center = b.centroid(h).unwrap();
    assert_eq!(b.centroid(h).unwrap(), center);
    let rotated = b.rotate_z(h, std::f64::consts::FRAC_PI_2).unwrap();
    let moved = b.translate(rotated, 20., 0., 0.).unwrap();
    let moved_center = b.centroid(moved).unwrap();
    for (actual, expected) in moved_center
        .into_iter()
        .zip([20. - center[1], center[0], center[2]])
    {
        assert!((actual - expected).abs() < 1e-7);
    }
    assert!(b.distance(h, moved).unwrap() > 10.);
    assert_eq!(b.centroid(h).unwrap(), center);
    assert!(
        (b.bounding_extent(rotated, 1., 0., 0.).unwrap()
            - b.bounding_extent(h, 0., 1., 0.).unwrap())
        .abs()
            < 1e-7
    );
}

#[test]
fn certificate_and_empty_mesh_errors_are_recoverable() {
    let mut b = OcctBackend::new();
    let h = sweep(&mut b);
    for budget in [0., -1., f64::NAN, f64::INFINITY] {
        assert!(b.certified_triangulate(h, budget).is_err());
    }
    let (mesh, error) = b.certified_triangulate(h, 0.1).unwrap();
    assert_eq!(error, 0.);
    assert_eq!(mesh, b.triangulate(h, 0.1).unwrap());
    assert!(b.bounding_extent(h, 0., 0., 0.).is_err());
    let empty = b.cut(h, h).unwrap();
    assert_eq!(b.volume(empty).unwrap(), 0.);
    assert!(b.measure_bbox(empty).is_err());
    assert!(b.bounding_extent(empty, 1., 0., 0.).is_err());
    assert!(b.centroid(empty).is_err());
    assert!(b.swept_volume(empty, [0., 0., 1.], 1., 0., 0.1).is_err());
    assert!(b.solid_is_valid(h).unwrap());
}

#[test]
fn stl_precision_failure_does_not_publish_output() {
    let mut b = OcctBackend::new();
    let h = sweep(&mut b);
    let moved = b.translate(h, 10000000.25, 0., 0.).unwrap();
    let path =
        std::env::temp_dir().join(format!("datum_audit_precision_{}.stl", std::process::id()));
    let error = b.write_stl(moved, &path, 0.1).unwrap_err();
    assert!(error.message.contains("precision"), "{error:?}");
    assert!(!path.exists());
}

#[test]
fn compound_preserves_sweep_stl_precision_budget() {
    let mut b = OcctBackend::new();
    let base = b.box3(2., 3., 4.).unwrap();
    let h = b.swept_volume(base, [0., 0., 1.], 2., 0., 0.00001).unwrap();
    let moved = b.translate(h, 1000.00002, 0., 0.).unwrap();
    let compound = b.compound(&[moved]).unwrap();
    for (name, shape) in [("direct", moved), ("compound", compound)] {
        let path = std::env::temp_dir().join(format!(
            "datum_audit_budget_{name}_{}.stl",
            std::process::id()
        ));
        let result = b.write_stl(shape, &path, 0.1);
        let published = path.exists();
        if published {
            std::fs::remove_file(&path).unwrap();
        }
        assert!(
            result.is_err(),
            "{name} bypassed source tolerance and published STL: {result:?}"
        );
        assert!(
            !published,
            "{name} published an STL that exceeds source precision budget"
        );
    }
}
