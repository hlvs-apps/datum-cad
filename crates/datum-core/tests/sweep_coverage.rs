use datum_core::geom::{lower, StubBackend};

#[test]
fn unsupported_sweep_backend_reports_localized_e0484() {
    let source = "fn main() { emit swept_volume(box(1mm,2mm,3mm),0,0,1,4mm,0mm,0.1mm); }";
    let design = datum_core::compile(source).design.unwrap();
    let errors = lower(&design, &mut StubBackend::new()).unwrap_err();
    let error = errors
        .iter()
        .find(|e| e.code.as_deref() == Some("E0484"))
        .expect("backend inability has its own diagnostic");
    assert!(error.message.contains("cannot certify"));
    assert!(source[error.span.start..error.span.end].contains("swept_volume"));
}

#[test]
fn malformed_sweep_ir_reports_e0483_for_missing_or_non_solid_input() {
    use datum_core::ir::ShapeKind;
    for missing in [true, false] {
        let mut design = datum_core::compile(
            "fn main() { emit swept_volume(box(1mm,2mm,3mm),0,0,1,4mm,0mm,0.1mm); }",
        )
        .design
        .unwrap();
        if missing {
            design
                .shapes
                .iter_mut()
                .find(|s| matches!(s.kind, ShapeKind::SweptVolume { .. }))
                .unwrap()
                .inputs
                .clear();
        } else {
            design
                .shapes
                .iter_mut()
                .find(|s| matches!(s.kind, ShapeKind::Box { .. }))
                .unwrap()
                .kind = ShapeKind::Axis;
        }
        let errors = lower(&design, &mut StubBackend::new()).unwrap_err();
        assert!(
            errors.iter().any(|e| e.code.as_deref() == Some("E0483")),
            "{errors:?}"
        );
    }
}
