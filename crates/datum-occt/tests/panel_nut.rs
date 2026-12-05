//! `panel_mount(hole, part, nut)` against the REAL kernel: the panel nut is placed
//! coaxially under the panel, exported as its own named solid, collision-checked
//! against the members (not against its own part — the thread engagement), and kept
//! out of the insertion sweep.

use datum_core::assembly::{build_graph, loose_parts, solve};
use datum_core::assembly_collision::check_collisions;
use datum_core::assembly_export::plan_assembly_export;
use datum_core::discharge::Status;
use datum_core::geom::GeometryBackend;
use datum_core::insertion::{solve_order, OrderOutcome};
use datum_core::ir::Design;
use datum_core::pipeline::{compile, compile_path};
use datum_occt::OcctBackend;
use std::path::PathBuf;

fn example() -> PathBuf {
    PathBuf::from(format!(
        "{}/../../examples/panel_mount_nut.datum",
        env!("CARGO_MANIFEST_DIR")
    ))
}

fn example_with(edit: &str) -> Design {
    // `edit` overrides one default of `socket_block` via the emit.
    let src = std::fs::read_to_string(example())
        .expect("the example exists")
        .replace(
            "emit socket_block();",
            &format!("emit socket_block({edit});"),
        );
    let r = compile(&src);
    assert!(r.accepted(), "{:?}", r.diagnostics);
    r.design.unwrap()
}

#[test]
fn the_panel_mount_nut_example_places_exports_and_clears_its_nut() {
    let r = compile_path(&example());
    assert!(r.accepted(), "{:?}", r.diagnostics);
    let d = r.design.unwrap();
    let g = build_graph(&d);
    let s = solve(&d, &g);
    assert!(!loose_parts(&d, &g, &s).has_loose());
    let mut b = OcctBackend::new();

    // The nut clears the nut room (member 0); it is never measured against the socket.
    let col = check_collisions(&d, &g, &mut b);
    assert!(
        !col.has_collision() && col.indeterminate() == 0,
        "{:?} {:?}",
        col.pairs,
        col.nuts
    );
    assert_eq!(col.nuts.len(), 1, "{:?}", col.nuts);
    assert_eq!((col.nuts[0].part, col.nuts[0].member), (1, 0));
    assert_eq!(col.nuts[0].status, Status::Pass, "{}", col.nuts[0].detail);

    // The nut is not a member: the socket still inserts straight down the hole.
    let order = solve_order(&d, &g, &s, &mut b);
    assert_eq!(order.outcome, OrderOutcome::Ordered, "{}", order.detail);

    // Exported as its own named solid, coaxial under the 2 mm plate (top at z 28).
    let plan = plan_assembly_export(&d, &g, &s, &mut b).expect("export plan");
    assert_eq!((plan.members, plan.fasteners, plan.nuts), (2, 0, 1));
    let names: Vec<&str> = plan.items.iter().map(|i| i.name.as_str()).collect();
    assert_eq!(names, ["block", "socket", "socket nut"]);
    let bb = b.measure_bbox(plan.items[2].handle).expect("nut bbox");
    assert!(
        (bb.max[2] - 28.0).abs() < 1e-3,
        "nut top on the plate underside: {bb:?}"
    );
    assert!((bb.min[2] - 23.0).abs() < 1e-3, "5 mm nut: {bb:?}");
    assert!(
        (bb.min[0] + bb.max[0]).abs() < 1e-3,
        "coaxial with the hole: {bb:?}"
    );
}

#[test]
fn a_nut_too_big_for_its_nut_room_collides_with_the_panel_part() {
    // AF 40 (≈46 across corners) in a Ø38 room.
    let d = example_with("nut_af: 40.0mm");
    let g = build_graph(&d);
    let mut b = OcctBackend::new();
    let col = check_collisions(&d, &g, &mut b);
    assert!(col.has_collision(), "{:?}", col.nuts);
    assert_eq!(col.nuts[0].status, Status::Fail, "{}", col.nuts[0].detail);
    // The member pair itself is still clear: only the nut fouls the block.
    assert!(
        col.pairs.iter().all(|p| p.status == Status::Pass),
        "{:?}",
        col.pairs
    );
}

#[test]
fn a_norm_hex_nut_is_placed_under_the_panel_and_named_by_its_designation() {
    let src = r#"
        struct Panel { d: Length, t: Length }
        fn main() { emit a(); }
        fn a() -> Part {
            let z: Axis = datum_z();
            let plate = cut(box(40.0mm, 40.0mm, 2.0mm), move(cylinder(8.4mm, 4.0mm, z), 20.0mm, 20.0mm, -1.0mm));
            provide(plate.hole, Panel { d: 8.4mm, t: 2.0mm }, move(cylinder(8.4mm, 1.0mm, z), 20.0mm, 20.0mm, 2.0mm));
            let stud = fuse(cylinder(14.0mm, 1.5mm, z), move(cylinder(8.0mm, 15.0mm, z), 0.0mm, 0.0mm, -15.0mm));
            provide(stud.flange, Panel { d: 8.4mm, t: 2.0mm }, cylinder(14.0mm, 1.5mm, z));
            panel_mount(plate.hole, stud.flange, hex_nut(M8));
            return assembly(plate, stud);
        }
    "#;
    let r = compile(src);
    assert!(r.accepted(), "{:?}", r.diagnostics);
    let d = r.design.unwrap();
    let g = build_graph(&d);
    let s = solve(&d, &g);
    let mut b = OcctBackend::new();
    let col = check_collisions(&d, &g, &mut b);
    assert!(
        !col.has_collision() && col.indeterminate() == 0,
        "{:?}",
        col.nuts
    );
    let plan = plan_assembly_export(&d, &g, &s, &mut b).expect("export plan");
    assert_eq!(plan.items[2].name, "ISO 4032 M8");
    let bb = b.measure_bbox(plan.items[2].handle).expect("nut bbox");
    // ISO 4032 M8: m = 6.8; its top on the plate underside (z 0), centred on the hole.
    assert!(
        bb.max[2].abs() < 1e-3 && (bb.min[2] + 6.8).abs() < 1e-3,
        "{bb:?}"
    );
    assert!(
        ((bb.min[0] + bb.max[0]) / 2.0 - 20.0).abs() < 1e-3,
        "{bb:?}"
    );
}
