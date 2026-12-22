//! `rail_along` and `rack_drive` through the language, without the kernel: the home arc length
//! found from the carriage's frame, the range in absolute `s`, the joint's motion along the path
//! frame, the coordinate read back from a pose, the pinion's turn by the rolling advance, a loop
//! closed through two `rail_along`s, and the E-codes (`E0525`–`E0527`, `E0773`) with their
//! spans and numbers.

use datum_core::assembly::{build_graph, loose_parts, solve, ClaimKind, Transform};
use datum_core::ir::MechKind;
use datum_core::pipeline::compile;

/// A carriage on a climbing S (100 mm along +X, 20 mm sideways, 10 mm up), a rack on the left
/// (pitch line x 8, y 6), the carriage's home at its 8th tooth station; a 10-tooth pinion turned
/// `PHASE` about its axis, its centre 5.25 mm in from the pitch line; `AT` the pose (or
/// nothing).
const MACHINE: &str = r#"
struct Seat { d: Length }
fn main() { process fdm; emit machine(); }
fn smooth(t: Dimensionless) -> Dimensionless { return t * t * t * (10.0 - 15.0 * t + 6.0 * t * t); }
fn up_marker(x: Length, y: Length) -> Solid {
    return move(rotate(cylinder(0.1mm, 0.1mm, datum_z()), 1, 0, 0, -90deg), x, y, 0mm);
}
fn machine() -> Part {
    let path = point_path([(100.0mm * i / 20, 20.0mm * smooth(i / 20), 10.0mm * smooth(i / 20)) for i in 0..21], (0, 0, 1));
    let rack = rack_along(path, 1.0mm, 20deg, 4.0mm, (8.0mm, 6.0mm), (-1, 0), 5.0mm, 95.0mm);
    let track = fuse(sweep(polygon_profile([(-12.0mm, -3.0mm), (12.0mm, -3.0mm), (12.0mm, 10.0mm), (10.0mm, 10.0mm), (10.0mm, 0.0mm), (-12.0mm, 0.0mm)]), path), rack);
    let home = rolling_stations(path, (8.0mm, 6.0mm, 0mm), 3.14159265358979mm, 5.0mm, 95.0mm)[8];
    let carriage = on_path(move(box(10.0mm, 3.0mm, 10.0mm), -5.0mm, 0.5mm, -5.0mm), path, home);
    let frame = on_path(MARKER, path, home);
    rail_along(track, provide(carriage.rail, Seat { d: 1mm }, frame), path, 20.0mm, 80.0mm AT);
    let gear = move(rotate(rotate(spur_gear(1.0mm, 10, 20deg, 4.0mm), 0, 0, 1, PHASE), 1, 0, 0, -90deg), 2.75mm, 4.0mm, 0mm);
    let pinion = on_path(gear, path, home);
    let seat = on_path(up_marker(2.75mm, 4.0mm), path, home);
    pivot(provide(carriage.post, Seat { d: 1mm }, seat), provide(pinion.bore, Seat { d: 1.2mm }, seat));
    DRIVE
    return assembly(track, carriage, pinion);
}
"#;

fn src(marker: &str, at: &str, phase: &str, drive: &str) -> String {
    MACHINE
        .replace("MARKER", marker)
        .replace(" AT)", &format!("{at})"))
        .replace("PHASE", phase)
        .replace("DRIVE", drive)
}

const ON: &str = "cylinder(0.1mm, 0.1mm, datum_z())";
const DRIVE: &str = "rack_drive(rack, pinion);";

fn design(s: &str) -> datum_core::ir::Design {
    let r = compile(s);
    assert!(r.accepted(), "{:#?}", r.diagnostics);
    r.design.expect("design")
}

fn rejected(s: &str, code: &str) -> datum_core::diag::Diagnostic {
    let r = compile(s);
    r.diagnostics
        .iter()
        .find(|d| d.code.as_deref() == Some(code))
        .cloned()
        .unwrap_or_else(|| panic!("expected {code}, got {:#?}", r.diagnostics))
}

fn close(a: &Transform, b: &Transform, tol: f64) -> bool {
    a.trans
        .iter()
        .zip(&b.trans)
        .all(|(x, y)| (x - y).abs() <= tol)
        && a.rot
            .iter()
            .flatten()
            .zip(b.rot.iter().flatten())
            .all(|(x, y)| (x - y).abs() <= tol)
}

#[test]
fn the_home_is_where_the_carriage_sits_and_the_range_is_absolute() {
    let d = design(&src(ON, "", "18deg", DRIVE));
    let rail = &d.path_rails[0];
    // The carriage was placed at the rack's 8th tooth station: that is its home.
    let frames = datum_core::path_frame::Rail::from_design(&d, rail.path).expect("frames");
    let station = frames
        .rolling_stations([8.0, 6.0, 0.0], std::f64::consts::PI, 5.0, 95.0)
        .expect("stations")[8];
    assert!(
        (rail.home - station).abs() < 1e-6,
        "home {} vs the 8th station {station}",
        rail.home
    );
    let j = d
        .mech_joints
        .iter()
        .position(|m| matches!(m.kind, MechKind::PathRail { .. }))
        .expect("the rail_along joint");
    let (lo, hi) = d.mech_joints[j].range.expect("a range");
    assert!((rail.shown(lo) - 20.0).abs() < 1e-9 && (rail.shown(hi) - 80.0).abs() < 1e-9);
    // The joint's motion is the path frame at home + u.
    for u in [-10.0, 0.0, 12.5, 49.0] {
        let got = rail
            .home_frame
            .compose(&datum_core::mechanism::joint_motion(&d, j, &[u]));
        let want = rail.frame(rail.home + u).expect("a frame");
        assert!(close(&got, &want, 1e-9), "u = {u}: {got:?} vs {want:?}");
    }
}

#[test]
fn a_driven_pose_is_placed_and_read_back_and_the_pinion_rolls() {
    let d = design(&src(ON, ", 60.0mm", "18deg", DRIVE));
    let g = build_graph(&d);
    let solved = solve(&d, &g);
    let rj = d.rack_drives[0].rail_joint;
    let pj = d.rack_drives[0].pivot_joint;
    let rail = &d.path_rails[0];
    let u = 60.0 - rail.home;
    let values = datum_core::mechanism::joint_values(&d, &g, &solved);
    let read = values[rj].as_ref().expect("the rail's value")[0];
    assert!((read - u).abs() < 1e-6, "read back {read} for {u}");
    // The pinion turned by the rolling advance over the pitch radius (5 mm), in one sense.
    let drive = &d.rack_drives[0];
    let rolled = drive.rolled(rail, 60.0).unwrap() - drive.rolled(rail, rail.home).unwrap();
    let turn = solved.coords[pj][0];
    assert!(
        (turn.abs() - rolled / 5.0).abs() < 1e-9 && turn != 0.0,
        "turn {turn} for {rolled} mm rolled"
    );
    // ... and the static check finds it still in mesh at s = 60 (no E0527 at the pose).
    assert!(compile(&src(ON, ", 60.0mm", "18deg", DRIVE)).accepted());
}

#[test]
fn a_carriage_off_its_path_is_e0525_with_the_offset_and_the_nearest_s() {
    let d = rejected(
        &src(
            "move(cylinder(0.1mm, 0.1mm, datum_z()), 0mm, 2.0mm, 0mm)",
            "",
            "18deg",
            DRIVE,
        ),
        "E0525",
    );
    assert!(
        d.message
            .contains("2.0000mm from the path frame at the nearest arc length s = "),
        "{}",
        d.message
    );
}

#[test]
fn a_home_outside_the_range_is_e0773_and_a_range_off_the_path_e0525() {
    let s = src(ON, "", "18deg", DRIVE).replace("20.0mm, 80.0mm", "40.0mm, 80.0mm");
    let d = rejected(&s, "E0773");
    assert!(
        d.message
            .contains("lies outside its range s = 40mm .. 80mm"),
        "{}",
        d.message
    );
    let s = src(ON, "", "18deg", DRIVE).replace("20.0mm, 80.0mm", "20.0mm, 180.0mm");
    let d = rejected(&s, "E0525");
    assert!(d.message.contains("leaves the path"), "{}", d.message);
}

#[test]
fn a_pinion_out_of_phase_is_e0527_and_a_drive_without_a_pivot_e0526() {
    let d = rejected(&src(ON, "", "0deg", DRIVE), "E0527");
    assert!(
        d.message.contains("(0.500 of a tooth pitch)") && d.message.contains("a tooth on a tooth"),
        "{}",
        d.message
    );
    // The drive written before the pivot: it turns on no pivot yet.
    let s = src(ON, "", "18deg", "").replace(
        "    pivot(provide(carriage.post",
        "    rack_drive(rack, pinion);\n    pivot(provide(carriage.post",
    );
    let d = rejected(&s, "E0526");
    assert!(d.message.contains("turns on no `pivot`"), "{}", d.message);
    // A pinion of another module.
    let s = src(ON, "", "18deg", DRIVE).replace("spur_gear(1.0mm, 10", "spur_gear(1.5mm, 10");
    let d = rejected(&s, "E0526");
    assert!(d.message.contains("does not fit the rack"), "{}", d.message);
}

/// Two carriages' worth of guide on ONE part: a sled on two parallel straight paths 30 mm
/// apart, one `rail_along` each — a loop (the second closes it). Driven to s = 40 on the
/// first, the second reads 40 too and closes.
#[test]
fn a_loop_through_two_rail_alongs_closes() {
    let s = r#"
struct Seat { d: Length }
fn main() { process fdm; emit sled(); }
fn sled() -> Part {
    let a = point_path([(0.0mm, 0.0mm, 0.0mm), (50.0mm, 0.0mm, 0.0mm), (100.0mm, 0.0mm, 0.0mm)], (0, 0, 1));
    let b = point_path([(0.0mm, 30.0mm, 0.0mm), (50.0mm, 30.0mm, 0.0mm), (100.0mm, 30.0mm, 0.0mm)], (0, 0, 1));
    let base = move(box(100.0mm, 40.0mm, 4.0mm), 0mm, -5.0mm, -4.0mm);
    let sled = move(box(10.0mm, 40.0mm, 4.0mm), 15.0mm, -5.0mm, 1.0mm);
    let fa = on_path(cylinder(0.1mm, 0.1mm, datum_z()), a, 20.0mm);
    let fb = on_path(cylinder(0.1mm, 0.1mm, datum_z()), b, 20.0mm);
    rail_along(base, provide(sled.ra, Seat { d: 1mm }, fa), a, 10.0mm, 90.0mm, 40.0mm);
    rail_along(base, provide(sled.rb, Seat { d: 1mm }, fb), b, 10.0mm, 90.0mm);
    return assembly(base, sled);
}
"#;
    let r = compile(s);
    assert!(r.accepted(), "{:#?}", r.diagnostics);
    let d = r.design.expect("design");
    let g = build_graph(&d);
    let solved = solve(&d, &g);
    let values = datum_core::mechanism::joint_values(&d, &g, &solved);
    for (j, v) in values.iter().enumerate() {
        let v = v.as_ref().expect("a value")[0];
        let shown = datum_core::mechanism::shown_value(&d, j, v);
        assert!((shown - 40.0).abs() < 1e-6, "joint {j} at s = {shown}");
    }
}

#[test]
fn a_pose_too_many_laps_out_to_be_told_apart_is_e0773() {
    // Value: protects=on a loop the carriage's home is the pose it is modeled in on whichever
    // lap the range names; fails_when=the lap is added to an arc length so long that its digits
    // run out (16 mm at 1e17 mm) and the machine is checked with the carriage somewhere else;
    // why_new=no test put a range further out than a lap; seam=none
    let ring = |lo: &str, hi: &str| {
        format!(
            "struct Seat {{ d: Length }}\n\
             fn main() {{ process fdm; emit machine(); }}\n\
             fn machine() -> Part {{\n\
             let ring = closed_point_path([(60mm * cos(i * 15deg), 60mm * sin(i * 15deg), 0mm) for i in 0..24], (0, 0, 1));\n\
             let pin = on_path(cylinder(4mm, 1mm, datum_z()), ring, 40mm);\n\
             let frame = on_path(cylinder(0.5mm, 0.5mm, datum_z()), ring, 40mm);\n\
             let track = box(10mm, 10mm, 10mm);\n\
             rail_along(track, provide(pin.rail, Seat {{ d: 4mm }}, frame), ring, {lo}, {hi});\n\
             return assembly(track, pin);\n}}\n"
        )
    };
    // A million laps out the pose is still the modeled one.
    let d = design(&ring("376988726mm", "376989200mm"));
    let rail = &d.path_rails[0];
    assert!(rail.home > 3.7e8 && close(&rail.motion(0.0), &Transform::IDENTITY, 1e-5));
    let e = rejected(
        &ring("100000000000000000mm", "100000000000000400mm"),
        "E0773",
    );
    assert!(
        e.message.contains("too many laps") && e.message.contains("s = 40mm on the first lap"),
        "{}",
        e.message
    );
}

/// The carriage fixed as the base and the TRACK travelling over it: the track still owes its
/// run-off proof (a `Travel` claim on its own side), never counted as fully held.
#[test]
fn a_track_moving_over_a_fixed_carriage_still_owes_its_run_off_proof() {
    // Value: protects=a `rail_along` is claimed from the side that moves; fails_when=only the
    // carriage's side is ever claimed, so a track over a grounded carriage reads fully held
    // (no E0366, no INDETERMINATE); why_new=every example grounds the track; seam=none
    let s = src(ON, "", "18deg", "").replace(
        "return assembly(track, carriage, pinion);",
        "return assembly(carriage, track, pinion);",
    );
    let d = design(&s);
    let g = build_graph(&d);
    let solved = solve(&d, &g);
    let report = loose_parts(&d, &g, &solved);
    let travel: Vec<usize> = report
        .loose
        .iter()
        .flat_map(|l| {
            l.claims
                .iter()
                .filter(|c| c.kind == ClaimKind::Travel)
                .map(move |_| l.member)
        })
        .collect();
    assert_eq!(
        travel,
        [1, 1],
        "the track (member 1) owes both ways: {report:#?}"
    );
}
