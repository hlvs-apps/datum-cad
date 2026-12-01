use datum_core::geom::{lower_shape_to, GeometryBackend};
use datum_core::ir::Design;
use datum_core::material::WireMaterialId;
use datum_core::span::Span;
use datum_core::spring::wire_ends::{Extension, Torsion};
use datum_core::spring::Wire;
use datum_occt::OcctBackend;

const WIRE: Wire = Wire {
    d: 2.0,
    mean_d: 16.0,
    material: WireMaterialId::Dh,
};

#[test]
fn extension_hook_sweep_is_a_single_solid_at_two_lengths() {
    let spring = Extension::new(WIRE, 6.0, 10.0, 4.0).unwrap();
    let mut kernel = OcctBackend::new();
    for length in [spring.free_length(), 45.0] {
        let pose = spring.at(length).unwrap();
        let mut design = Design::default();
        let shape = pose.pose_geometry(&mut design, Span::new(0, 1)).unwrap();
        let (body, _) = lower_shape_to(&design, &mut kernel, shape)
            .unwrap_or_else(|d| panic!("at {length} mm: {d:?}"));
        assert!(kernel.valid_single_solid(body).unwrap(), "at {length} mm");
        let hits = kernel
            .ray_hits(
                body,
                &[
                    [0.0, 0.0, 0.5, 0.0, 0.0, -1.0],
                    [0.0, 0.0, length - 0.5, 0.0, 0.0, 1.0],
                ],
            )
            .unwrap();
        assert_eq!(hits.len(), 2);
        for end in hits {
            assert!(end.iter().any(|t| (t - 0.5).abs() < 0.002), "{end:?}");
        }
    }
}

#[test]
fn torsion_leg_sweep_is_a_single_solid_at_two_angles() {
    let spring = Torsion::new(WIRE, 6.0, [5.0; 2]).unwrap();
    let mut kernel = OcctBackend::new();
    for angle in [0.0, 30f64.to_radians()] {
        let pose = spring.at(angle).unwrap();
        let mut design = Design::default();
        let shape = pose.pose_geometry(&mut design, Span::new(0, 1)).unwrap();
        let (body, _) = lower_shape_to(&design, &mut kernel, shape)
            .unwrap_or_else(|d| panic!("at {angle} rad: {d:?}"));
        assert!(kernel.valid_single_solid(body).unwrap(), "at {angle} rad");
        let bbox = kernel.measure_bbox_tight(body).unwrap();
        assert!(
            bbox.max[2] - bbox.min[2] <= pose.axial_span_max(),
            "{bbox:?}"
        );
    }
}
