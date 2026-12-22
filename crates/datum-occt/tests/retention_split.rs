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

// A carriage on a CLOSED loop (no end to run off): two pins whose 4 mm heads ride a 4.5 mm
// bore under a 3.4 mm neck. Widening the neck to 5 mm opens the channel: nothing holds the
// carriage in its guide across the path any more.
const LOOP: &str = r#"
struct Seat { d: Length }
fn main() {
    process fdm;
    let pts = [(60mm * cos(i * 15deg), 60mm * sin(i * 15deg), 0mm) for i in 0..24];
    let path = closed_point_path(pts, (0, 0, 1));
    let body = sweep(rect_profile(14mm, 8mm), path);
    let bore = sweep(circle_profile(4.5mm), path);
    let half = NECK / 2.0;
    let slot = sweep(polygon_profile([(0mm - half, 0mm), (half, 0mm), (half, 6mm), (0mm - half, 6mm)]), path);
    let track = cut(body, fuse(bore, slot));
    let pin = fuse(move(cylinder(4mm, 1mm, datum_z()), 0mm, 0mm, -0.5mm),
                   move(box(2.4mm, 6mm, 1mm), -1.2mm, 0mm, -0.5mm));
    let local = fuse(move(box(10mm, 3mm, 12mm), -5mm, 5mm, -6mm),
                     move(pin, 0mm, 0mm, -3mm), move(pin, 0mm, 0mm, 3mm));
    let carriage = on_path(local, path, 40mm);
    let frame = on_path(cylinder(0.5mm, 0.5mm, datum_z()), path, 40mm);
    rail_along(track, provide(carriage.rail, Seat { d: 4mm }, frame), path, 20mm, 200mm);
    let demo = assembly(track, carriage);
    emit demo;
}
"#;

/// [`LOOP`] with everything above its bore cut away over ~60 mm round s = 290 mm.
fn with_opening(src: &str) -> String {
    let out = src.replace(
        "let track = cut(body, fuse(bore, slot));",
        "let opening = on_path(move(box(30mm, 10mm, 60mm), -15mm, 0mm, -30mm), path, 290mm);\n    \
         let track = cut(body, fuse(bore, slot, opening));",
    );
    assert_ne!(out, src, "the opening was not put in");
    out
}

#[test]
fn a_carriage_on_a_closed_loop_must_still_be_captured_in_its_guide() {
    // Value: protects=a closed path skips only the stop, never the capture; fails_when=the
    // closed-path claim passes before any station is measured (an open channel on a loop
    // reads RETAINED); why_new=every run-off test used an open path; seam=none
    let held = claims(&LOOP.replace("NECK", "3.4mm"), ClaimKind::Travel);
    assert!(held.iter().all(|r| r.status == Status::Pass), "{held:#?}");
    // Value: protects=nothing stops a carriage on a closed path at its range's ends, so the
    // capture is shown over one WHOLE lap; fails_when=the stations cover only the declared
    // range (20..200 mm) and an opening in the guide elsewhere on the loop (all above the
    // bore cut away over ~60 mm round s = 290 mm) reads RETAINED; why_new=the closed-loop
    // case had one uniform guide only; seam=none
    let gap = claims(
        &with_opening(&LOOP.replace("NECK", "3.4mm")),
        ClaimKind::Travel,
    );
    assert!(
        gap.iter().all(|r| r.status == Status::Indeterminate
            && r.detail
                .contains("its capture in its guide across the path is not shown")),
        "{gap:#?}"
    );
    let open = claims(&LOOP.replace("NECK", "5mm"), ClaimKind::Travel);
    assert!(
        open.iter().all(|r| r.status == Status::Indeterminate),
        "{open:#?}"
    );
    assert!(
        held.iter().all(|r| r
            .detail
            .contains("captured in its guide over the whole loop")),
        "{held:#?}"
    );
    // Value: protects=a loop that travels over a fixed carriage is held by its capture all
    // round, like a carriage on it, and not without it; fails_when=the stations are read with
    // the carriage where it stands (an opening elsewhere on the loop unseen), or a loop's track
    // is never proven; why_new=only carriages were driven; seam=none
    let over = |neck: &str, gap: bool| {
        let mut src = LOOP
            .replace("NECK", neck)
            .replace("assembly(track, carriage)", "assembly(carriage, track)");
        if gap {
            src = with_opening(&src);
        }
        claims(&src, ClaimKind::Travel)
    };
    let held = over("3.4mm", false);
    assert!(
        held.iter().all(|r| r.status == Status::Pass
            && r.member == 1
            && r.detail.contains("its carriage, part #0, is captured")),
        "{held:#?}"
    );
    for open in [over("3.4mm", true), over("5mm", false)] {
        assert!(
            open.iter().all(|r| r.status == Status::Indeterminate
                && r.detail.contains("its carriage's capture in its guide")),
            "{open:#?}"
        );
    }
}
