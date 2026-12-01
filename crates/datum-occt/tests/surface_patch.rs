//! Evaluate B-spline pole influence and knot support against measured surface points.
use datum_core::geom::{lower_shape_to, GeometryBackend};
use datum_core::ir::{ShapeId, ShapeKind};
use datum_core::pipeline::compile;
use datum_occt::OcctBackend;

fn source(net: &str) -> String {
    format!(
        "fn panel() -> Surface {{ return surface_patch({net}); }}
             fn main() {{ let patch: Surface = panel(); emit box(1mm,1mm,1mm); }}"
    )
}

#[test]
fn moving_one_pole_only_affects_its_knot_support() {
    // Greville abscissae for cubic uniform spans of width 3 yield x(u)=15u.
    // The fourth pole's basis at x=6 is 2/3, and vanishes beyond x=12.
    let measure = |rise: i32| {
        let row = |y, bump| {
            let points: Vec<_> = [0, 1, 3, 6, 9, 12, 14, 15]
                .iter()
                .enumerate()
                .map(|(i, x)| format!("({x}mm, {y}mm, {}mm)", if i == 3 { bump } else { 0 }))
                .collect();
            format!("[{}]", points.join(","))
        };
        let result = compile(&source(&format!("[{},{}]", row(0, 0), row(10, rise))));
        assert!(result.accepted(), "{:?}", result.diagnostics);
        let design = result.design.unwrap();
        let id = ShapeId(
            design
                .shapes
                .iter()
                .position(|s| matches!(s.kind, ShapeKind::SurfacePatch { .. }))
                .unwrap(),
        );
        let mut backend = OcctBackend::new();
        let (handle, _) = lower_shape_to(&design, &mut backend, id).expect("build open patch");
        let hits = backend
            .ray_hits(
                handle,
                &[[6., 5., 20., 0., 0., -1.], [14., 5., 20., 0., 0., -1.]],
            )
            .unwrap();
        assert!(hits.iter().all(|h| h.len() == 1), "{hits:?}");
        [20. - hits[0][0], 20. - hits[1][0]]
    };
    let flat = measure(0);
    let raised = measure(3);
    for (got, expected) in flat.into_iter().chain(raised).zip([0., 0., 1., 0.]) {
        assert!((got - expected).abs() < 1e-6, "height {got} vs {expected}");
    }
}

#[test]
fn control_nets_are_rectangular_bounded_and_dimension_checked() {
    for (net, code) in [
        ("[[(0mm,0mm,0mm),(1mm,0mm,0mm)]]", "E0512"),
        ("[[(0mm,0mm,0mm),(1mm,0mm,0mm)],[(0mm,1mm,0mm)]]", "E0512"),
        ("[[(i*1mm,0mm,0mm) for i in 0..65] for j in 0..2]", "E0512"),
        (
            "[[(0deg,0mm,0mm),(1deg,0mm,0mm)],[(0deg,1mm,0mm),(1deg,1mm,0mm)]]",
            "E0100",
        ),
    ] {
        let result = compile(&source(net));
        assert!(
            result
                .diagnostics
                .iter()
                .any(|d| d.code.as_deref() == Some(code)),
            "{:?}",
            result.diagnostics
        );
    }
    let emit_face = compile("fn main() { emit surface_patch([[(0mm,0mm,0mm),(1mm,0mm,0mm)],[(0mm,1mm,0mm),(1mm,1mm,0mm)]]); }");
    assert!(
        !emit_face.accepted(),
        "a face must be converted to a solid to emit"
    );
}

#[test]
fn collapsed_patch_is_a_kernel_error() {
    let source = source("[[(0mm,0mm,0mm), (1mm,0mm,0mm)], [(2mm,0mm,0mm), (3mm,0mm,0mm)]]");
    let design = compile(&source).design.unwrap();
    let mut backend = OcctBackend::new();
    let err = lower_shape_to(&design, &mut backend, ShapeId(0)).expect_err("collinear net");
    assert!(
        err.iter().any(|d| d.code.as_deref() == Some("E0512")),
        "{err:?}"
    );
}
