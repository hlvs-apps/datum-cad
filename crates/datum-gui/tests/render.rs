//! Headless end-to-end test of the configure render pipeline on the real hinge:
//! tuning the hinge's arguments yields a mesh + dimensioned plans, and a Direct
//! argument reaches a plan as an editable dimension. (The window itself is not
//! exercised here — only the egui-free `session::build_render`.)

use datum_core::configure::discover_args;
use datum_core::parser::parse_source;
use datum_gui::session::build_render;
use std::collections::BTreeMap;

fn example(name: &str) -> String {
    format!("{}/../../examples/{name}", env!("CARGO_MANIFEST_DIR"))
}

#[test]
fn build_render_meshes_and_dimensions_the_hinge() {
    let src = std::fs::read_to_string(example("cabinet_hinge_mount.datum")).expect("read hinge");
    let parsed = parse_source(&src);
    assert!(parsed.errors.is_empty(), "hinge parses: {:?}", parsed.errors);

    let model = discover_args(&parsed.program, "cabinet_hinge_mount").expect("configurable");
    let mut pinned = BTreeMap::new();
    for row in &model.rows {
        if let Some(d) = row.default {
            pinned.insert(row.name.clone(), d);
        }
    }

    let rd = build_render(&parsed.program, "cabinet_hinge_mount", &pinned, 0.5)
        .expect("the hinge renders");

    // 3D mesh for the viewport.
    assert!(!rd.mesh.positions.is_empty(), "mesh has vertices");
    assert!(rd.mesh.tris.len() >= 12, "a solid meshes to many triangles");

    // 2D plans with outline edges.
    assert!(
        rd.views.iter().any(|v| !v.edges.is_empty()),
        "at least one plan has projected edges"
    );

    // The headline feature: an argument reaches a plan as an editable (Direct) dimension.
    let editable = rd
        .views
        .iter()
        .flat_map(|v| &v.dims)
        .any(|d| d.editable);
    assert!(
        editable,
        "at least one Direct (editable) driven dimension reaches a feature plan"
    );
}

#[test]
fn render_to_dir_writes_valid_pngs() {
    let src = std::fs::read_to_string(example("cabinet_hinge_mount.datum")).expect("read hinge");
    let parsed = parse_source(&src);
    let model = discover_args(&parsed.program, "cabinet_hinge_mount").expect("configurable");
    let mut pinned = BTreeMap::new();
    for row in &model.rows {
        if let Some(d) = row.default {
            pinned.insert(row.name.clone(), d);
        }
    }

    let dir = std::env::temp_dir().join("datum_gui_render_test");
    let _ = std::fs::remove_dir_all(&dir);
    let paths = datum_gui::render_to_dir(&parsed.program, "cabinet_hinge_mount", &pinned, &dir)
        .expect("render writes pngs");
    assert_eq!(paths.len(), 4, "view3d + front/top/right");
    for p in &paths {
        let bytes = std::fs::read(p).expect("png readable");
        assert!(
            bytes.starts_with(&[0x89, 0x50, 0x4E, 0x47]),
            "{} is a valid PNG",
            p.display()
        );
    }
    let _ = std::fs::remove_dir_all(&dir);
}
