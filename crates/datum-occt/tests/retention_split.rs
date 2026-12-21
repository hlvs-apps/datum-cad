//! Retention on a path or a shaft distributed over rigidly joined members.
use datum_core::assembly::{build_graph, loose_parts, solve, ClaimKind};
use datum_core::discharge::Status;
use datum_core::retention::{prove_retention, ClaimResult};
use datum_occt::OcctBackend;

fn claims(src: &str, kind: ClaimKind) -> Vec<ClaimResult> {
    let compiled = datum_core::pipeline::compile(src);
    assert!(compiled.accepted(), "{:?}", compiled.diagnostics);
    let design = compiled.design.unwrap();
    let graph = build_graph(&design);
    let solved = solve(&design, &graph);
    let loose = loose_parts(&design, &graph, &solved);
    let report = prove_retention(&design, &graph, &solved, &loose, &mut OcctBackend::new());
    let found: Vec<_> = report
        .results
        .into_iter()
        .filter(|r| r.claim.kind == kind)
        .collect();
    assert_eq!(found.len(), 2, "{found:#?}");
    found
}

// A shaft extending into the bearing from a pinion, with its bottom face held
// 0.4 mm off the pedestal. The axle locator spans the bearing, the pinion does
// not. Shortening the shaft to the wheel must defeat the engagement proof.
const BEARING: &str = r#"
struct Seat { d: Length }
fn main() {
    process fdm;
    let bore = move(cylinder(4.4mm, 8mm, datum_z()), 0mm, 0mm, 6mm);
    let pedestal = cylinder(8mm, 1.6mm, datum_z());
    let motor = reference(fuse(cut(move(cylinder(20mm, 10mm, datum_z()), 0mm, 0mm, 6mm), bore),
                               move(box(2mm, 2mm, 7mm), 8mm, -1mm, 0mm),
                               box(9mm, 1mm, 1mm), pedestal));
    let seat = move(cylinder(4mm, 3mm, datum_z()), 0mm, 0mm, 2mm);
    let wheel = cut(move(cylinder(12mm, 3mm, datum_z()), 0mm, 0mm, 2mm), seat);
    let shaft = reference(move(cylinder(4mm, 11.5mm, datum_z()), 0mm, 0mm, 2mm));
    let axle = move(cylinder(4mm, 8mm, datum_z()), 0mm, 0mm, 6mm);
    pivot(provide(wheel.axle, Seat { d: 4mm }, axle), provide(motor.bore, Seat { d: 4.4mm }, bore));
    attach(provide(wheel.seat, Seat { d: 4mm }, seat), provide(shaft.seat, Seat { d: 4mm }, seat));
    let demo = assembly(motor, wheel, shaft);
    emit demo;
}
"#;

#[test]
fn pivot_pin_may_be_the_attached_shaft_but_must_reach_the_bearing() {
    let good = claims(BEARING, ClaimKind::Axial);
    assert!(good.iter().all(|r| r.status == Status::Pass), "{good:#?}");
    let short = claims(&BEARING.replace("11.5mm", "3mm"), ClaimKind::Axial);
    assert!(
        short.iter().all(|r| r.status == Status::Indeterminate),
        "{short:#?}"
    );
}

// Straight track split at x=46 between two of the regular capture stations.
// The heads are 6 mm apart. A 10 mm interruption in the groove would let
// both escape even though every regular station is captured.
const SPLIT: &str = r#"
struct Seat { d: Length }
fn guide(x: Length, length: Length, end: Length) -> Solid {
    let body = box(length, 14mm, 8mm);
    let bore = move(rotate(cylinder(4.5mm, length + 2mm, datum_z()), 0, 1, 0, 90deg), -1mm, 7mm, 4mm);
    let slot = move(box(length + 2mm, 3.4mm, 5mm), -1mm, 5.3mm, 4mm);
    let stop = move(box(2mm, 14mm, 8mm), end, 0mm, 8mm);
    return move(fuse(cut(body, fuse(bore, slot)), stop), x, -7mm, -4mm);
}
fn pin() -> Solid {
    let head = rotate(cylinder(4mm, 1mm, datum_z()), 0, 1, 0, 90deg);
    return fuse(head, move(box(1mm, 2.4mm, 6mm), 0mm, -1.2mm, 0mm));
}
fn main() {
    process fdm;
    let path = point_path([(0mm,0mm,0mm),(100mm,0mm,0mm)],(0,0,1));
    let a = guide(0mm, 46mm, 0mm);
    let gap = 0.2mm;
    let b = guide(46mm + gap, 54mm - gap, 52mm - gap);
    let seat = move(cylinder(1mm, 1mm, datum_z()), 46mm, 0mm, -4mm);
    glue(provide(a.seat, Seat { d: 1mm }, seat), provide(b.seat, Seat { d: 1mm }, seat));
    let carriage = fuse(move(box(12mm, 10mm, 3mm), 14mm, -5mm, 5mm),
                        move(pin(), 16.5mm, 0mm, 0mm), move(pin(), 22.5mm, 0mm, 0mm));
    let frame = on_path(cylinder(1mm, 1mm, datum_z()), path, 20mm);
    rail_along(a, provide(carriage.rail, Seat { d: 4mm }, frame), path, 20mm, 80mm);
    let demo = assembly(a, b, carriage);
    emit demo;
}
"#;

#[test]
fn a_rigid_split_guide_requires_a_transfer_with_both_sides_capturing() {
    let good = claims(SPLIT, ClaimKind::Travel);
    assert!(good.iter().all(|r| r.status == Status::Pass), "{good:#?}");
    assert!(
        good.iter()
            .all(|r| r.detail.contains("captured by both #0 and #1")),
        "{good:#?}"
    );
    let gap = claims(&SPLIT.replace("0.2mm", "10mm"), ClaimKind::Travel);
    assert!(
        gap.iter().all(|r| r.status == Status::Indeterminate
            && r.detail.contains("no pose is shown captured by both")),
        "{gap:#?}"
    );
}
