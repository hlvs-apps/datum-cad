//! UV trimming must preserve the underlying patch and parameterize a nested trim
//! relative to the retained face. A flat control net has analytically known bounds.

use datum_core::geom::{lower, GeometryBackend};
use datum_core::pipeline::compile;
use datum_occt::OcctBackend;

const PATCH: &str = "surface_patch([[(0mm, 0mm, 0mm), (20mm, 0mm, 0mm)], \
                                    [(0mm, 12mm, 0mm), (20mm, 12mm, 0mm)]])";

#[test]
fn nested_trims_use_the_preceding_surface_domain() {
    let source = format!(
        "fn main() {{
        let strip = trim_surface({PATCH}, 0.25, 0.75, 0, 1);
        emit thicken(trim_surface(strip, 0.5, 1, 0.25, 0.75), 2mm);
    }}"
    );
    let result = compile(&source);
    assert!(result.accepted(), "{:?}", result.diagnostics);
    let mut backend = OcctBackend::new();
    let solid = lower(&result.design.unwrap(), &mut backend).unwrap();
    let survey = backend.survey(solid).unwrap();
    assert_eq!(survey.solids, 1);
    for (got, want) in [
        (survey.bbox_min[0], 10.0),
        (survey.bbox_max[0], 15.0),
        (survey.bbox_min[1], 3.0),
        (survey.bbox_max[1], 9.0),
        (survey.volume, 60.0),
    ] {
        assert!((got - want).abs() < 1e-5, "{survey:?}");
    }
}

#[test]
fn trim_rejects_empty_reversed_and_out_of_domain_intervals_on_either_axis() {
    for bounds in [
        "0, 0, 0, 1",
        "0, 1, 0.8, 0.5",
        "-0.1, 1, 0, 1",
        "0, 1, 0, 1.01",
    ] {
        let source = format!("fn main() {{ emit thicken(trim_surface({PATCH}, {bounds}), 2mm); }}");
        let result = compile(&source);
        assert!(
            result
                .diagnostics
                .iter()
                .any(|d| d.code.as_deref() == Some("E0515")),
            "{bounds}: {:?}",
            result.diagnostics
        );
    }
}
