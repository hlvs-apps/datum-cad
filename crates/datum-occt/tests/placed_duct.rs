//! Measure wall thickness after boolean subtraction of two placed lofts.

use datum_core::geom::{lower, GeometryBackend, Handle};
use datum_core::pipeline::compile;
use datum_occt::OcctBackend;

fn closed_solid(source: &str) -> (OcctBackend, Handle) {
    let result = compile(source);
    assert!(result.accepted(), "{:?}", result.diagnostics);
    let mut backend = OcctBackend::new();
    let handle = lower(&result.design.unwrap(), &mut backend).expect("build the example");
    let survey = backend.survey(handle).expect("inspect the solid");
    assert_eq!(survey.solids, 1);
    assert!(survey.open.is_empty());
    assert!(survey.volume > 0.0);
    (backend, handle)
}

#[test]
fn the_offset_duct_has_two_walls_at_its_tilted_middle_section() {
    let (mut backend, duct) = closed_solid(include_str!("fixtures/placed_duct.datum"));
    // The tilt is around Y. This Y-parallel ray lies in the middle section and
    // crosses its outside/inside ellipses at the ends of their Y semiaxes.
    let hits = backend
        .ray_hits(duct, &[[3.5, -20., 14., 0., 1., 0.]])
        .expect("measure duct walls");
    let mut crossings = hits[0].clone();
    crossings.sort_by(f64::total_cmp);
    crossings.dedup_by(|a, b| (*a - *b).abs() < 1e-5);
    assert_eq!(crossings.len(), 4, "{crossings:?}");
    for (hit, expected) in crossings.iter().zip([9.5, 11.5, 28.5, 30.5]) {
        assert!((hit - expected).abs() < 0.01, "{crossings:?}");
    }
}
