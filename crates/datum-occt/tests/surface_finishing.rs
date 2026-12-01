//! Typed surface finishing against real OCCT topology and measured geometry.

use datum_core::diag::Diagnostic;
use datum_core::geom::{lower, GeometryBackend, Handle};
use datum_core::pipeline::compile;
use datum_occt::OcctBackend;

const PATCHES: &str = r#"
    let o = (0mm, 0mm, 0mm);
    let x = (10mm, 0mm, 0mm);
    let y = (0mm, 8mm, 0mm);
    let xy = (10mm, 8mm, 0mm);
    let z = (0mm, 0mm, 6mm);
    let xz = (10mm, 0mm, 6mm);
    let yz = (0mm, 8mm, 6mm);
    let xyz = (10mm, 8mm, 6mm);
    let bottom = surface_patch([[o, x], [y, xy]]);
    let top = surface_patch([[z, xz], [yz, xyz]]);
    let front = surface_patch([[o, x], [z, xz]]);
    let back = surface_patch([[y, xy], [yz, xyz]]);
    let left = surface_patch([[o, y], [z, yz]]);
    let right = surface_patch([[x, xy], [xz, xyz]]);
"#;

fn build(body: &str) -> Result<(OcctBackend, Handle), Vec<Diagnostic>> {
    let source = format!("fn main() {{ process fdm; {body} }}");
    let result = compile(&source);
    if !result.accepted() {
        return Err(result.diagnostics);
    }
    let design = result.design.expect("accepted design");
    let mut backend = OcctBackend::new();
    let h = lower(&design, &mut backend)?;
    Ok((backend, h))
}

fn error(body: &str, code: &str) {
    match build(body) {
        Ok(_) => panic!("expected {code}"),
        Err(ds) => assert!(ds.iter().any(|d| d.code.as_deref() == Some(code)), "{ds:?}"),
    }
}

#[test]
fn six_patches_with_mixed_normals_stitch_into_a_single_outward_solid() {
    let (mut b, h) = build(&format!(
        "{PATCHES} emit stitch([top, front, right, bottom, left, back]);"
    ))
    .expect("stitch the sides of the block");
    let s = b.survey(h).unwrap();
    assert_eq!((s.solids, s.shells, s.faces), (1, 1, 6));
    assert!(s.open.is_empty());
    assert!((s.volume - 480.).abs() < 1e-6, "{s:?}");
}

#[test]
fn open_duplicate_and_disconnected_patches_do_not_stitch() {
    for faces in [
        "top, front, right, bottom, left",
        "top, front, right, bottom, left, back, left",
        "top, front, right, bottom, left, back, remote",
    ] {
        error(
            &format!(
                "{PATCHES}
           let remote = surface_patch([[(20mm,0mm,0mm),(30mm,0mm,0mm)],
                                       [(20mm,8mm,0mm),(30mm,8mm,0mm)]]);
           emit stitch([{faces}]);"
            ),
            "E0513",
        );
    }
}

#[test]
fn signed_thickening_uses_the_surface_normal_and_caps_the_entire_perimeter() {
    let sheet = "let p = surface_patch([[(0mm,0mm,0mm),(10mm,0mm,0mm)],
                                        [(0mm,8mm,0mm),(10mm,8mm,0mm)]]);";
    for (d, zmin, zmax) in [("2mm", 0., 2.), ("-2mm", -2., 0.)] {
        let (mut b, h) = build(&format!("{sheet} emit thicken(p, {d});")).unwrap();
        let s = b.survey(h).unwrap();
        assert_eq!(s.solids, 1);
        assert!(s.open.is_empty());
        assert!((s.volume - 160.).abs() < 1e-6);
        let bb = b.measure_bbox_tight(h).unwrap();
        assert!(
            (bb.min[2] - zmin).abs() < 1e-6 && (bb.max[2] - zmax).abs() < 1e-6,
            "{bb:?}"
        );
    }
    error(&format!("{sheet} emit thicken(p, 0mm);"), "E0514");
    error(&format!("{sheet} emit stitch([p]);"), "E0513");
}

#[test]
fn a_curved_patch_thickens_to_one_closed_body() {
    let (mut b, h) = build(
        "let sheet = surface_patch([
        [(0mm,0mm,0mm), (5mm,0mm,3mm), (10mm,0mm,0mm)],
        [(0mm,8mm,0mm), (5mm,8mm,3mm), (10mm,8mm,0mm)]]);
        emit thicken(sheet, 1mm);",
    )
    .unwrap();
    let s = b.survey(h).unwrap();
    assert_eq!(s.solids, 1);
    assert!(s.open.is_empty() && s.volume > 80., "{s:?}");
}
