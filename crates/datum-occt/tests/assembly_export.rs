//! The ASSEMBLED STEP export against the real kernel: write the solved assembly
//! (members + fastener envelopes as named solids), read it back with the
//! multi-body importer, and check the same solids came back — count, volumes and
//! bounding boxes — and that the file is byte-deterministic within one process.

use datum_core::assembly::{build_graph, solve};
use datum_core::assembly_export::{plan_assembly_export, write_assembly_step};
use datum_core::geom::GeometryBackend;
use datum_core::pipeline::compile_path;
use datum_occt::OcctBackend;
use std::path::PathBuf;

fn glued() -> datum_core::ir::Design {
    let path = PathBuf::from(format!(
        "{}/../../examples/glued_assembly.datum",
        env!("CARGO_MANIFEST_DIR")
    ));
    let r = compile_path(&path);
    assert!(r.accepted(), "{:?}", r.diagnostics);
    r.design.unwrap()
}

fn tmp(name: &str) -> PathBuf {
    std::env::temp_dir().join(format!("{name}_{}.step", std::process::id()))
}

/// (centroid, volume, bbox) of a handle, for order-free comparison.
fn signature(b: &mut OcctBackend, h: datum_core::geom::Handle) -> ([f64; 3], f64, [f64; 6]) {
    let c = b.centroid(h).expect("centroid");
    let v = b.volume(h).expect("volume");
    let bb = b.measure_bbox(h).expect("bbox");
    (
        c,
        v,
        [bb.min[0], bb.min[1], bb.min[2], bb.max[0], bb.max[1], bb.max[2]],
    )
}

#[test]
fn the_assembled_step_round_trips_through_import_assembly() {
    let d = glued();
    let g = build_graph(&d);
    let s = solve(&d, &g);
    let mut b = OcctBackend::new();
    let path = tmp("datum_assembly_roundtrip");
    let plan = write_assembly_step(&d, &g, &s, "glued_assembly", &path, &mut b)
        .expect("assembled STEP written");
    assert_eq!(plan.members, 5);
    assert_eq!(plan.fasteners, 3);
    let mut exported: Vec<_> = plan
        .items
        .iter()
        .map(|i| signature(&mut b, i.handle))
        .collect();

    let (imported, _hash) = b.import_assembly(&path).expect("re-import the STEP");
    assert_eq!(imported.len(), 8, "5 members + 3 fastener envelopes come back");
    let mut back: Vec<_> = imported.iter().map(|&h| signature(&mut b, h)).collect();
    let key = |s: &([f64; 3], f64, [f64; 6])| {
        (
            (s.0[0] * 1e3).round() as i64,
            (s.0[1] * 1e3).round() as i64,
            (s.0[2] * 1e3).round() as i64,
        )
    };
    exported.sort_by_key(key);
    back.sort_by_key(key);
    for (e, r) in exported.iter().zip(back.iter()) {
        for k in 0..3 {
            assert!((e.0[k] - r.0[k]).abs() < 1e-4, "centroid {e:?} vs {r:?}");
        }
        assert!((e.1 - r.1).abs() <= 1e-6 * e.1.max(1.0), "volume {e:?} vs {r:?}");
        for k in 0..6 {
            assert!((e.2[k] - r.2[k]).abs() < 1e-3, "bbox {e:?} vs {r:?}");
        }
    }
    let _ = std::fs::remove_file(&path);
}

#[test]
fn the_screw_envelopes_sit_on_the_lid_with_their_shank_in_the_tray() {
    // M2x6: shank Ø2 × 6 below the head (Ø3.8 × 2); the lid is 2 thick on a 12 high
    // tray, so the head bears on z = 14 and the shank runs down to z = 8.
    let d = glued();
    let g = build_graph(&d);
    let s = solve(&d, &g);
    let mut b = OcctBackend::new();
    let plan = plan_assembly_export(&d, &g, &s, &mut b).expect("plan");
    let screw = &plan.items[5];
    assert_eq!(screw.name, "ISO 4762 M2x6");
    let bb = b.measure_bbox(screw.handle).expect("bbox");
    assert!((bb.min[2] - 8.0).abs() < 1e-6, "{bb:?}");
    assert!((bb.max[2] - 16.0).abs() < 1e-6, "{bb:?}");
    assert!((0.5 * (bb.min[0] + bb.max[0]) - 5.0).abs() < 1e-6);
    assert!((0.5 * (bb.min[1] + bb.max[1]) - 5.0).abs() < 1e-6);
}

#[test]
fn two_writes_in_one_process_are_byte_identical() {
    let d = glued();
    let g = build_graph(&d);
    let s = solve(&d, &g);
    let (p1, p2) = (tmp("datum_assembly_det_a"), tmp("datum_assembly_det_b"));
    write_assembly_step(&d, &g, &s, "glued_assembly", &p1, &mut OcctBackend::new()).unwrap();
    write_assembly_step(&d, &g, &s, "glued_assembly", &p2, &mut OcctBackend::new()).unwrap();
    let (t1, t2) = (
        std::fs::read_to_string(&p1).unwrap(),
        std::fs::read_to_string(&p2).unwrap(),
    );
    if t1 != t2 {
        let diff: Vec<String> = t1
            .lines()
            .zip(t2.lines())
            .enumerate()
            .filter(|(_, (a, b))| a != b)
            .take(8)
            .map(|(i, (a, b))| format!("line {}: `{a}` vs `{b}`", i + 1))
            .collect();
        panic!("the two writes differ:\n{}", diff.join("\n"));
    }
    let _ = std::fs::remove_file(&p1);
    let _ = std::fs::remove_file(&p2);
}
