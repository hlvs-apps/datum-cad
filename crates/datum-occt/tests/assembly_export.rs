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
        [
            bb.min[0], bb.min[1], bb.min[2], bb.max[0], bb.max[1], bb.max[2],
        ],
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
    assert_eq!(
        imported.len(),
        8,
        "5 members + 3 fastener envelopes come back"
    );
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
        assert!(
            (e.1 - r.1).abs() <= 1e-6 * e.1.max(1.0),
            "volume {e:?} vs {r:?}"
        );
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

#[test]
// Value: protects=located washers, their screws and bare screws seat on material inside each
// annulus; fails_when=a remote boss raises the seat (a screw floats beside it) or an oversized
// hole supports a washer; why_new=the existing cover has a uniform top; seam=none;
// no_claim=material over a head.
fn located_washers_bear_on_the_cover_at_each_hole() {
    let src = include_str!("../../../examples/glued_assembly.datum")
        .replace("let body = cut(l2", "let flat = cut(l2")
        .replace(
            "// The lid's hole frames",
            "let body = fuse(flat, move(box(2mm,2mm,3mm), 56.5mm,4.5mm,t));\n    // The lid's hole frames",
        )
        .replace("cap_screw(M2, 6))", "cap_screw(M2, 6), plain_washer(M2))");
    let export = |source: &str, backend: &mut OcctBackend| {
        let r = datum_core::pipeline::compile(source);
        assert!(r.accepted(), "{:?}", r.diagnostics);
        let design = r.design.unwrap();
        let graph = build_graph(&design);
        plan_assembly_export(&design, &graph, &solve(&design, &graph), backend)
    };
    let mut backend = OcctBackend::new();
    let plan = export(&src, &mut backend).unwrap();
    let bare = src.replace(", plain_washer(M2)", "");
    let without = export(&bare, &mut backend).unwrap();
    // The boss is clear of the first washer and under the outer edge of the second, and so for
    // the heads.
    for (plan, name, bottom) in [
        (&plan, "ISO 7089 M2", 14.),
        (&plan, "ISO 4762 M2x6", 8.3),
        (&plan, "ISO 7089 M2-2", 17.),
        (&plan, "ISO 4762 M2x6-2", 11.3),
        (&without, "ISO 4762 M2x6", 8.),
        (&without, "ISO 4762 M2x6-2", 11.),
    ] {
        let item = plan.items.iter().find(|item| item.name == name).unwrap();
        let bbox = backend.measure_bbox_tight(item.handle).unwrap();
        assert!((bbox.min[2] - bottom).abs() < 1e-6, "{name}: {bbox:?}");
    }

    // A 6 mm through-hole clears the entire 5 mm outside diameter of an M2 washer.
    let missing_seat = src.replace("2.4mm, 4.0mm", "6mm, 4.0mm");
    let errors = export(&missing_seat, &mut backend).unwrap_err();
    assert!(
        errors.iter().any(|e| e.code.as_deref() == Some("E0504")),
        "{errors:?}"
    );
}

#[test]
fn washer_seats_under_the_screw_and_counts_each_installation() {
    // All three located joints reuse one catalog washer binding. The first M2 screw
    // and ring are centred at (5,5) on the lid's z=14 face.
    let src = include_str!("../../../examples/glued_assembly.datum")
        .replace(
            "bolt(base.h1",
            "let ring = plain_washer(M2); let screw = cap_screw(M2, 6);\n    bolt(base.h1",
        )
        .replace("cap_screw(M2, 6));", "screw, ring);");
    let r = datum_core::pipeline::compile(&src);
    assert!(r.accepted(), "{:?}", r.diagnostics);
    let design = r.design.unwrap();
    let bom = datum_core::bom::Bom::of(&design);
    assert_eq!(
        bom.lines.iter().find(|l| l.norm == "ISO 7089").unwrap().qty,
        3
    );
    assert_eq!(
        bom.lines.iter().find(|l| l.norm == "ISO 4762").unwrap().qty,
        3
    );

    let graph = build_graph(&design);
    let solved = solve(&design, &graph);
    let mut backend = OcctBackend::new();
    let plan = plan_assembly_export(&design, &graph, &solved, &mut backend).unwrap();
    let locate = |name| plan.items.iter().find(|p| p.name == name).unwrap().handle;
    let screw = locate("ISO 4762 M2x6");
    let ring = locate("ISO 7089 M2");
    let bb = backend.measure_bbox(ring).unwrap();
    for (got, want) in bb
        .min
        .iter()
        .chain(&bb.max)
        .zip([2.5, 2.5, 14., 7.5, 7.5, 14.3])
    {
        assert!((got - want).abs() < 1e-6, "washer bounds: {bb:?}");
    }
    let screw_box = backend.measure_bbox(screw).unwrap();
    assert!((screw_box.min[2] - 8.3).abs() < 1e-6);
    assert!((screw_box.max[2] - 16.3).abs() < 1e-6);
    assert!(backend.common_volume(screw, ring).unwrap() < 1e-7);
    let volume = std::f64::consts::PI * (5.0_f64.powi(2) - 2.2_f64.powi(2)) * 0.3 / 4.;
    assert!((backend.volume(ring).unwrap() - volume).abs() < 1e-6);
}

#[test]
fn washer_collisions_use_the_installed_annulus_above_the_cover() {
    // At its original position the pad clears the washer. Moving it onto the
    // bolt station leaves the lid/pad face contact unchanged but covers the ring.
    let src = include_str!("../../../examples/glued_assembly.datum").replace(
        "bolt(base.h1, cover.h1, cap_screw(M2, 6))",
        "bolt(base.h1, cover.h1, cap_screw(M2, 6), plain_washer(M2))",
    );
    for (x, expected) in [(40.0, false), (2.0, true)] {
        let design = datum_core::pipeline::compile(
            &src.replace("40.0mm, 26.0mm, t", &format!("{x}mm, 2.0mm, t")),
        )
        .design
        .unwrap();
        let graph = build_graph(&design);
        let report = datum_core::assembly_collision::check_collisions(
            &design,
            &graph,
            &mut OcctBackend::new(),
        );
        assert_eq!(report.washers.len(), graph.parts.len());
        assert_eq!(report.has_collision(), expected, "{report:?}");
        assert_eq!(report.indeterminate(), 0);
    }
}

#[test]
fn adjacent_stations_check_washers_against_other_washers_and_bare_screws() {
    use datum_core::assembly_collision::{check_collisions_with, PairFilter};
    use datum_core::discharge::Status;
    use datum_core::ir::StandardPartKind::{CapScrew, PlainWasher};

    let source = r#"
        struct Hole { d: Length }
        fn plate(seat: Length) -> Solid {
            let first = move(cylinder(9mm, 12mm, datum_z()), 12mm, 12mm, -1mm);
            let second = move(first, GAP, 0mm, 0mm);
            let body = cut(cut(box(50mm, 24mm, 10mm), first), second);
            provide(body.one, Hole { d: 8mm }, move(first, 0mm, 0mm, seat + 1mm));
            provide(body.two, Hole { d: 8mm }, move(second, 0mm, 0mm, seat + 1mm));
            return body;
        }
        fn main() {
            let base = plate(10mm);
            let cover = plate(0mm);
            bolt(base.one, cover.one, cap_screw(M8, 20), plain_washer(M8));
            bolt(base.two, cover.two, cap_screw(M8, 20)SECOND_WASHER);
            emit assembly(base, cover);
        }
    "#;
    for (gap, second_has_washer, colliding) in [
        ("14mm", true, Some(PlainWasher)), // diameter 16 mm
        ("13mm", false, Some(CapScrew)),   // bare screw head diameter 13 mm
        ("20mm", true, None),
    ] {
        let second = if second_has_washer {
            ", plain_washer(M8)"
        } else {
            ""
        };
        let result = datum_core::pipeline::compile(
            &source.replace("GAP", gap).replace("SECOND_WASHER", second),
        );
        assert!(result.accepted(), "{:?}", result.diagnostics);
        let design = result.design.unwrap();
        let graph = build_graph(&design);
        for filter in [PairFilter::BoundingBox, PairFilter::Exhaustive] {
            let report = check_collisions_with(&design, &graph, &mut OcctBackend::new(), filter);
            assert_eq!(report.indeterminate(), 0, "{report:?}");
            assert_eq!(report.has_collision(), colliding.is_some(), "{report:?}");
            assert_eq!(
                report.bolt_hardware.len(),
                if second_has_washer { 3 } else { 1 }
            );
            let failed: Vec<_> = report
                .bolt_hardware
                .iter()
                .filter(|p| p.status == Status::Fail)
                .map(|p| p.other_kind)
                .collect();
            assert_eq!(
                failed,
                colliding.into_iter().collect::<Vec<_>>(),
                "{report:?}"
            );
        }
    }
}

#[test]
fn bolt_rejects_mismatched_washers_and_non_washers_under_the_head() {
    for hardware in [
        "cap_screw(M2, 6), plain_washer(M3)",
        "cap_screw(M2, 6), hex_nut(M2)",
        "plain_washer(M2)",
    ] {
        let src = include_str!("../../../examples/glued_assembly.datum")
            .replace("cap_screw(M2, 6)", hardware);
        let result = datum_core::pipeline::compile(&src);
        assert!(
            result
                .diagnostics
                .iter()
                .any(|d| d.code.as_deref() == Some("E0351")),
            "{:?}",
            result.diagnostics
        );
    }
}

// Value: protects=a bolt that clamps a part supplied as STL is placed, on top of it, and the assembled
// STEP is written; fails_when=the place of its head is asked of a boolean alone, which makes no solid
// of a mesh: E0504, exit 1; why_new=every other clamped part is a solid; seam=none; no_claim=a
// counterbore in an STL (the head sits on the highest point) and a washer on one (E0504)
#[test]
fn a_bolt_that_clamps_an_stl_part_is_placed() {
    let dir = std::env::temp_dir().join(format!("datum_stl_cover_{}", std::process::id()));
    std::fs::create_dir_all(&dir).expect("a directory");
    let (stl, source) = (dir.join("cover.stl"), dir.join("machine.datum"));
    let mut b = OcctBackend::new();
    let cover = b.box3(20.0, 20.0, 10.0).expect("box");
    let hole = b.cylinder(4.5, 12.0).expect("hole");
    let hole = b.translate(hole, 10.0, 10.0, -1.0).expect("move");
    let cover = b.cut(cover, hole).expect("cover");
    let cover = b.translate(cover, 0.0, 0.0, 20.0).expect("move");
    b.write_stl(cover, &stl, 0.1).expect("write stl");
    let text = r#"
        struct Hole { d: Length }
        import_geometry cover "cover.stl";
        fn main() {
            let at = move(cylinder(4mm, 1mm, datum_z()), 10mm, 10mm, 20mm);
            let base = cut(box(20mm, 20mm, 20mm), move(cylinder(3.3mm, 20mm, datum_z()), 10mm, 10mm, 5mm));
            let lid = COVER;
            bolt(provide(base.h, Hole { d: 4mm }, at), provide(lid.h, Hole { d: 4mm }, at), cap_screw(M4, 16));
            emit assembly(base, lid);
        }
    "#;
    // The mesh alone, and with a foot of its own beside it.
    let plans = [
        "move(cover, 0mm, 0mm, 0mm)",
        "move(union(cover, move(box(5mm, 20mm, 4mm), 20mm, 0mm, 20mm)), 0mm, 0mm, 0mm)",
    ]
    .map(|lid| {
        std::fs::write(&source, text.replace("COVER", lid)).expect("write the design");
        let compiled = compile_path(&source);
        assert!(compiled.accepted(), "{:?}", compiled.diagnostics);
        let d = compiled.design.expect("design");
        let g = build_graph(&d);
        plan_assembly_export(&d, &g, &solve(&d, &g), &mut b)
    });
    for file in [&stl, &source] {
        let _ = std::fs::remove_file(file);
    }
    let _ = std::fs::remove_dir(&dir);
    for plan in plans {
        let plan = plan.expect("every bolt placed");
        assert_eq!((plan.members, plan.fasteners), (2, 1));
        let screw = b.measure_bbox(plan.items[2].handle).expect("bbox");
        // The shank from the cover's top down, the head on it.
        assert!((screw.min[2] - 14.0).abs() < 1e-3, "{screw:?}");
        assert!((screw.max[2] - 34.0).abs() < 1e-3, "{screw:?}");
    }
}
