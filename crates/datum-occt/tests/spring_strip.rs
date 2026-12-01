use datum_core::assembly::Transform;
use datum_core::geom::{lower_shape_to, GeometryBackend};
use datum_core::ir::Design;
use datum_core::mechanism::place;
use datum_core::span::Span;
use datum_core::spring::strip::{DiscSpring, StripSpring, StripStock, WaveSpring};
use datum_occt::OcctBackend;

#[test]
fn disc_revolves_to_one_solid_and_bears_on_the_two_correct_rims() {
    let stock = StripStock::new(206_000.0, 0.3, 1600.0).unwrap();
    let spring = StripSpring::Disc(DiscSpring::new(25.0, 12.5, 1.25, 0.5, stock).unwrap());
    for length in [1.50, 1.65] {
        let pose = spring.pose(length).unwrap();
        let mut ir = Design::default();
        let shape = pose.append_geometry(&mut ir, Span::new(1, 2)).unwrap();
        let mut backend = OcctBackend::new();
        let (body, _) = lower_shape_to(&ir, &mut backend, shape).unwrap();
        assert!(backend.valid_single_solid(body).unwrap());
        let bounds = backend.measure_bbox_tight(body).unwrap();
        assert!(bounds.min[2].abs() < 1e-6);
        assert!((bounds.max[2] - length).abs() < 1e-6);
        let volume = std::f64::consts::PI * (12.5_f64.powi(2) - 6.25_f64.powi(2)) * 1.25;
        assert!((backend.volume(body).unwrap() - volume).abs() < 1e-6);
        let mut ring = |inner, outer, z| {
            let outer = backend.cylinder(outer, 1.0).unwrap();
            let inner = backend.cylinder(inner, 1.0).unwrap();
            let ring = backend.cut(outer, inner).unwrap();
            place(&mut backend, ring, &Transform::translation(0.0, 0.0, z)).unwrap()
        };
        let outer_support = ring(24.8, 25.2, -1.0);
        let inner_support = ring(12.3, 12.7, length + 0.01);
        let wrong_support = ring(24.8, 25.2, length);
        let [a, b] = pose.contacts();
        let top = Transform::translation(0.0, 0.0, length);
        assert!(
            a.measure(&mut backend, body, outer_support, &Transform::IDENTITY)
                .unwrap()
                .max_gap
                < 1e-6
        );
        assert!(
            (b.finished_offset(&mut backend, inner_support, &top)
                .unwrap()
                - 0.01)
                .abs()
                < 1e-8
        );
        assert_eq!(
            b.finished_offset(&mut backend, wrong_support, &top)
                .unwrap_err()
                .code(),
            "E0838"
        );
        let inner_support = place(
            &mut backend,
            inner_support,
            &Transform::translation(0.0, 0.0, -0.01),
        )
        .unwrap();
        assert!(
            b.measure(&mut backend, body, inner_support, &top)
                .unwrap()
                .max_gap
                < 1e-6
        );
    }
}

#[test]
fn wave_sweeps_to_one_solid_with_seated_crests_and_padded_envelope() {
    let stock = StripStock::new(206_000.0, 0.3, 1600.0).unwrap();
    let spring = StripSpring::Wave(
        WaveSpring::new(20.0, 3.0, 0.6, 1.8, 3.0, 10_f64.to_radians(), stock).unwrap(),
    );
    for length in [1.55, 1.70] {
        let pose = spring.pose(length).unwrap();
        let mut ir = Design::default();
        let shape = pose.append_geometry(&mut ir, Span::new(1, 2)).unwrap();
        let mut backend = OcctBackend::new();
        let (body, _) = lower_shape_to(&ir, &mut backend, shape).unwrap();
        assert!(backend.valid_single_solid(body).unwrap());
        pose.measure_envelope(&mut backend, body, &Transform::IDENTITY)
            .unwrap();
        let a_seat = backend.cylinder(26.0, 1.0).unwrap();
        let b_seat = place(
            &mut backend,
            a_seat,
            &Transform::translation(0.0, 0.0, length),
        )
        .unwrap();
        let a_seat = place(
            &mut backend,
            a_seat,
            &Transform::translation(0.0, 0.0, -1.0),
        )
        .unwrap();
        let [a, b] = pose.contacts();
        let lower = a
            .measure(&mut backend, body, a_seat, &Transform::IDENTITY)
            .unwrap();
        let upper = b
            .measure(
                &mut backend,
                body,
                b_seat,
                &Transform::translation(0.0, 0.0, length),
            )
            .unwrap();
        assert!(lower.probe_area > 0.2 && upper.probe_area > 0.2);
        assert!(lower.max_gap < 0.001 && upper.max_gap < 0.001);
        assert!(backend.common_volume(body, a_seat).unwrap() < 1e-6);
        assert!(backend.common_volume(body, b_seat).unwrap() < 1e-6);
    }
}
