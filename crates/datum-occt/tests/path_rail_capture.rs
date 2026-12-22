//! The capture of a `rail_along` carriage in its guide BETWEEN the stations it is measured at
//! (issue #43), on the kernel.
use datum_core::assembly::{build_graph, loose_parts, solve, ClaimKind};
use datum_core::discharge::Status::{self, Indeterminate, Pass};
use datum_core::retention::prove_retention;
use datum_occt::OcctBackend;

/// The run-off claims' verdicts of `src`, both ends of the path.
fn claims(src: &str) -> [(Status, String); 2] {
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
        .filter(|r| r.claim.kind == ClaimKind::Travel)
        .map(|r| (r.status, r.detail))
        .collect();
    found.try_into().expect("a claim at either end")
}

/// [`claims`] of every case's design, all at once.
fn each<C: Sync>(cases: &[C], src: impl Fn(&C) -> String + Sync) -> Vec<[(Status, String); 2]> {
    std::thread::scope(|s| {
        let runs: Vec<_> = cases.iter().map(|c| s.spawn(|| claims(&src(c)))).collect();
        runs.into_iter().map(|r| r.join().unwrap()).collect()
    })
}

/// The arc length a verdict says the capture is not shown at.
fn lost_at(detail: &str) -> f64 {
    let (_, at) = detail
        .split_once("is not shown at s = ")
        .unwrap_or_else(|| panic!("{detail}"));
    at.split("mm").next().unwrap().parse().unwrap()
}

// A straight track with a keyhole groove (4.5 mm bore, 3.4 mm neck) and a wall at each end. Its
// carriage travels s = 20 .. 80 mm: the capture's stations lie at 20, 40, 60 and 80 mm (and
// towards the walls). `CUTS` are cut out of the guide, `PINS` hang under the carriage at s = 20.
const GUIDE: &str = r#"
struct Seat { d: Length }
fn pin(at: Length, len: Length) -> Solid {
    let head = rotate(cylinder(4mm, len, datum_z()), 0, 1, 0, 90deg);
    return move(fuse(head, move(box(len, 2.4mm, 6mm), 0mm, -1.2mm, 0mm)), at - len / 2.0, 0mm, 0mm);
}
fn main() {
    process fdm;
    let path = point_path([(0mm,0mm,0mm),(100mm,0mm,0mm)],(0,0,1));
    let body = move(box(100mm, 14mm, 8mm), 0mm, -7mm, -4mm);
    let bore = move(rotate(cylinder(4.5mm, 102mm, datum_z()), 0, 1, 0, 90deg), -1mm, 0mm, 0mm);
    let slot = move(box(102mm, 3.4mm, 5mm), -1mm, -1.7mm, 0mm);
    let walls = fuse(move(box(2mm, 14mm, 8mm), 0mm, -7mm, 4mm), move(box(2mm, 14mm, 8mm), 98mm, -7mm, 4mm));
    let track = fuse(cut(body, fuse(bore, slot CUTS)), walls);
    let carriage = fuse(move(box(12mm, 10mm, 3mm), 14mm, -5mm, 5mm), PINS);
    let frame = on_path(cylinder(1mm, 1mm, datum_z()), path, 20mm);
    rail_along(track, provide(carriage.rail, Seat { d: 4mm }, frame), path, 20mm, 80mm);
    let demo = assembly(track, carriage);
    emit demo;
}
"#;

/// Two pins 1 mm long, 6 mm apart; one 6 mm long.
const TWO: &str = "pin(17mm, 1mm), pin(23mm, 1mm)";
const ONE: &str = "pin(20mm, 6mm)";

fn guide(cuts: &str, pins: &str) -> String {
    let cuts = if cuts.is_empty() {
        String::new()
    } else {
        format!(", {cuts}")
    };
    GUIDE.replace(" CUTS", &cuts).replace("PINS", pins)
}

/// The guide's roof (all above the bore's middle) cut away over `len` mm from `x` on.
fn roof(x: f64, len: f64) -> String {
    format!("move(box({len}mm, 10mm, 6mm), {x}mm, -5mm, 0mm)")
}

#[test]
fn an_opening_between_two_stations_lets_the_carriage_out() {
    // Value: protects=a carriage is captured at EVERY coordinate of its travel, not only at the
    // stations; fails_when=an opening the carriage fits through between two of them (at 40 and
    // 60 mm) reads "captured in its guide on the way"; why_new=issue #43; seam=none;
    // no_claim=a carriage that leaves its path in a wider groove
    let cases = [
        // (Both pins are free for s = 47 .. 53, ... 49.9 .. 50.1, 43.95 .. 44.05 only.)
        ("wide", roof(43.5, 13.0), TWO, (47.0, 53.0)),
        ("barely", roof(46.4, 7.2), TWO, (49.9, 50.1)),
        ("off the middle", roof(40.45, 7.1), TWO, (43.9, 44.1)),
        ("one tenon", roof(46.95, 6.1), ONE, (49.9, 50.1)),
        (
            "to one side",
            "move(box(10mm, 9mm, 7mm), 45mm, 0mm, -2.1mm)".to_string(),
            TWO,
            (48.0, 52.0),
        ),
    ];
    let got = each(&cases, |(_, cuts, pins, _)| guide(cuts, pins));
    for ((what, _, _, open), got) in cases.iter().zip(got) {
        for (status, detail) in got {
            assert_eq!(status, Indeterminate, "{what}: {detail}");
            let at = lost_at(&detail);
            // (Where the pins' middles are out: a little more than where they are whole.)
            assert!(
                (open.0 - 0.6..=open.1 + 0.6).contains(&at),
                "{what}: s = {at}"
            );
        }
    }
}

#[test]
fn an_opening_the_carriage_bridges_does_no_harm() {
    // Value: protects=a guide with holes shorter than what holds the carriage still passes: the
    // walls that go on hold it, or one pin while the other crosses; fails_when=every hole in a
    // wall between two stations makes the claim INDETERMINATE (a mounting hole, a drain, a joint
    // between sections); why_new=issue #43; seam=none; no_claim=openings within the last 0.5 mm
    // of what the pins bridge
    let hole = |d: f64| {
        format!("move(rotate(cylinder({d}mm, 10mm, datum_z()), 1, 0, 0, -90deg), 50mm, 0mm, 0mm)")
    };
    let slit = "move(box(0.02mm, 20mm, 20mm), 47.3mm, -10mm, -3mm)";
    let cases = [
        ("no opening", String::new(), TWO),
        ("no opening, one tenon", String::new(), ONE),
        ("one pin at a time", roof(47.5, 5.0), TWO),
        ("nearly both pins", roof(46.85, 6.3), TWO),
        ("a roof missing over half the tenon", roof(48.5, 3.0), ONE),
        (
            "cut through",
            "move(box(3mm, 20mm, 20mm), 48.5mm, -10mm, -3mm)".to_string(),
            ONE,
        ),
        ("a slit, one tenon", slit.to_string(), ONE),
        ("a slit, two pins", slit.to_string(), TWO),
        ("a screw hole in the bore", hole(3.0), TWO),
        ("a hole wider than the pins", hole(5.0), TWO),
        (
            "a wider bore from 47 mm on",
            "move(rotate(cylinder(5.2mm, 30mm, datum_z()), 0, 1, 0, 90deg), 47mm, 0mm, 0mm)"
                .to_string(),
            TWO,
        ),
    ];
    let got = each(&cases, |(_, cuts, pins)| guide(cuts, pins));
    for ((what, ..), got) in cases.iter().zip(got) {
        for (status, detail) in got {
            assert_eq!(status, Pass, "{what}: {detail}");
            assert!(
                detail.contains("captured in its guide on the way")
                    && detail.contains("walls followed from each to the next"),
                "{what}: {detail}"
            );
        }
    }
}

#[test]
fn a_track_over_a_fixed_carriage_needs_its_guide_whole_too() {
    // Value: protects=the proof between the stations is about the two bodies' relative motion,
    // whichever the solver moves; fails_when=the walls are followed with the track where it
    // moved to, or not at all for a track's claim; why_new=issue #43; seam=none; no_claim=none
    let over = |cuts: &str| {
        let src = guide(cuts, TWO);
        claims(&src.replace("assembly(track, carriage)", "assembly(carriage, track)"))
    };
    for (status, detail) in over("") {
        assert_eq!(status, Pass, "{detail}");
    }
    for (status, detail) in over(&roof(43.5, 13.0)) {
        assert_eq!(status, Indeterminate, "{detail}");
        assert!(
            detail.contains("its carriage's capture in its guide"),
            "{detail}"
        );
    }
}

// The same carriage on a CLOSED loop (r 60 mm, stations every 23.6 mm from s = 20 mm on): its
// walls run along curves. `CUTS` are cut out of the guide.
const LOOP: &str = r#"
struct Seat { d: Length }
fn main() {
    process fdm;
    let pts = [(60mm * cos(i * 15deg), 60mm * sin(i * 15deg), 0mm) for i in 0..24];
    let path = closed_point_path(pts, (0, 0, 1));
    let body = sweep(rect_profile(14mm, 8mm), path);
    let bore = sweep(circle_profile(4.5mm), path);
    let slot = sweep(polygon_profile([(-1.7mm, 0mm), (1.7mm, 0mm), (1.7mm, 6mm), (-1.7mm, 6mm)]), path);
    let track = cut(body, fuse(bore, slot CUTS));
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

#[test]
fn the_walls_are_followed_round_a_bend() {
    // Value: protects=on a curved path an opening between two stations is found and one a pin
    // bridges is not taken for a way out; fails_when=a straight strand across the bend leaves the
    // wall it follows (a sound guide INDETERMINATE), or the opening is stepped over; why_new=
    // issue #43; seam=none; no_claim=none
    // (Stations at 20 + 23.56 k mm: 161.4, 184.9; the opening's middle at 173 mm.)
    let open = |len: f64| {
        format!(
            ", on_path(move(box(10mm, 6mm, {len}mm), -5mm, 0mm, {}mm), path, 173mm)",
            -0.5 * len
        )
    };
    let cuts = [String::new(), open(5.0), open(8.0)];
    let [whole, bridged, out] = each(&cuts, |c| LOOP.replace(" CUTS", c))
        .try_into()
        .unwrap();
    for (status, detail) in whole.into_iter().chain(bridged) {
        assert_eq!(status, Pass, "{detail}");
        assert!(
            detail.contains("captured in its guide over the whole loop"),
            "{detail}"
        );
    }
    for (status, detail) in out {
        assert_eq!(status, Indeterminate, "{detail}");
        let at = lost_at(&detail);
        assert!((171.0..=175.0).contains(&at), "s = {at}");
    }
}

// A straight track in two halves glued together at x = 46 (the carriage's two pins hand over
// from one to the other there), `CUTS` cut out of the second.
const SPLIT: &str = r#"
struct Seat { d: Length }
fn guide(x: Length, length: Length, end: Length, hole: Length) -> Solid {
    let body = box(length, 14mm, 8mm);
    let bore = move(rotate(cylinder(4.5mm, length + 2mm, datum_z()), 0, 1, 0, 90deg), -1mm, 7mm, 4mm);
    let slot = move(box(length + 2mm, 3.4mm, 5mm), -1mm, 5.3mm, 4mm);
    let opening = move(box(hole, 10mm, 6mm), 5mm, 2mm, 4mm);
    let stop = move(box(2mm, 14mm, 8mm), end, 0mm, 8mm);
    return move(fuse(cut(body, fuse(bore, slot, opening)), stop), x, -7mm, -4mm);
}
fn pin() -> Solid {
    let head = rotate(cylinder(4mm, 1mm, datum_z()), 0, 1, 0, 90deg);
    return fuse(head, move(box(1mm, 2.4mm, 6mm), 0mm, -1.2mm, 0mm));
}
fn main() {
    process fdm;
    let path = point_path([(0mm,0mm,0mm),(100mm,0mm,0mm)],(0,0,1));
    let a = guide(0mm, 46mm, 0mm, 0.1mm);
    let b = guide(46.2mm, 53.8mm, 51.8mm, HOLE);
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
fn a_split_guide_is_followed_on_either_side_of_its_joint() {
    // Value: protects=the pose where one half hands over to the other is no licence for the rest
    // of the way to the next station: each half's walls are followed up to it; fails_when=an
    // opening beside the joint (x = 51.2 .. 59.2, the stations at 40 and 60) is passed over;
    // why_new=issue #43; seam=none; no_claim=none
    for (status, detail) in claims(&SPLIT.replace("HOLE", "0.1mm")) {
        assert_eq!(status, Pass, "{detail}");
        assert!(detail.contains("captured by both #0 and #1"), "{detail}");
    }
    for (status, detail) in claims(&SPLIT.replace("HOLE", "8mm")) {
        assert_eq!(status, Indeterminate, "{detail}");
        let at = lost_at(&detail);
        assert!((54.0..=56.5).contains(&at), "s = {at}");
    }
}

#[test]
fn an_imported_track_of_two_solids_reads_as_the_material_it_is() {
    // Value: protects=a track of several solids (a STEP file's) captures by its material: where
    // they overlap it is one wall, and an opening through both is an opening; fails_when=the faces
    // of all its solids are counted together along a ray; why_new=review of issue #43; seam=none;
    // no_claim=the straight `rail`'s groove
    let dir = tempfile::tempdir().unwrap();
    let run = |cuts: &str| {
        // The guide in two solids that overlap from x = 40 to 60 mm, the second one wider and
        // deeper: a ray out through both meets three faces.
        let whole = guide(cuts, TWO);
        let line = whole
            .lines()
            .find(|l| l.contains("let track = "))
            .expect("the track");
        let halves = line
            .replace("let track = fuse(cut(body, ", "let hollow = ")
            .replace(")), walls);", ");");
        assert!(halves.contains("let hollow = fuse("), "{halves}");
        let made = whole.replace(
            line,
            &format!(
                "{halves}
    let left = fuse(cut(move(box(60mm, 14mm, 8mm), 0mm, -7mm, -4mm), hollow), move(box(2mm, 14mm, 8mm), 0mm, -7mm, 4mm));
    let right = fuse(cut(move(box(60mm, 20mm, 10mm), 40mm, -10mm, -6mm), hollow), move(box(2mm, 14mm, 8mm), 98mm, -7mm, 4mm));
    emit union(left, right);
}}
fn unused() {{"
            ),
        );
        let made = &made[..made.find("fn unused()").unwrap()];
        let design = datum_core::pipeline::compile(made);
        let design = design
            .design
            .unwrap_or_else(|| panic!("{made}\n{:?}", design.diagnostics));
        let mut kernel = OcctBackend::new();
        let body = datum_core::geom::lower(&design, &mut kernel).unwrap();
        let file = dir.path().join(format!("track{}.step", cuts.len()));
        datum_core::geom::GeometryBackend::write_step(&mut kernel, body, &file).unwrap();
        format!(
            "import_geometry track {file:?};\n{}",
            whole.replace(line, "")
        )
    };
    let cases = [
        ("whole", run(""), Pass),
        ("an opening", run(&roof(43.5, 13.0)), Indeterminate),
    ];
    let got = each(&cases, |(_, src, _)| src.clone());
    for ((what, _, want), got) in cases.iter().zip(got) {
        for (status, detail) in got {
            assert_eq!(status, *want, "{what}: {detail}");
        }
    }
}

#[test]
fn a_carriage_of_two_solids_is_held_by_its_tenon_not_by_its_plate() {
    // Value: protects=a carriage of several solids (a moved `union`) is captured by the material it
    // has: a tenon thinner than the neck lifts out, whatever a ray to the plate above touches;
    // fails_when=a ray that only grazes a corner of the plate (it lies exactly on the 45 degree ray
    // from the bore's axis) is taken to start inside it, and the void up to there reads as tenon;
    // or a tenon in two halves is read by neither; why_new=reviews of issue #43 (the first passed);
    // seam=none; no_claim=none
    let carriage = |head: &str| {
        let src = guide("", ONE).replace(
            "let carriage = fuse(move(box(12mm, 10mm, 3mm), 14mm, -5mm, 5mm), pin(20mm, 6mm));",
            "let carriage = move(union(move(box(12mm, 10mm, 3mm), 14mm, -5mm, 5mm), pin(20mm, 6mm)), 0mm, 0mm, 0mm);",
        );
        assert!(src.contains("union("), "{src}");
        src.replace("cylinder(4mm, len", &format!("cylinder({head}, len"))
            .replace("box(len, 2.4mm, 6mm)", "box(len, 2.4mm, 5mm)")
    };
    let halves = carriage("4mm").replace(
        "pin(20mm, 6mm)), 0mm, 0mm, 0mm);",
        "cut(pin(20mm, 6mm), move(box(20mm, 5mm, 20mm), 10mm, 0mm, -10mm)),
         cut(pin(20mm, 6mm), move(box(20mm, 5mm, 20mm), 10mm, -5mm, -10mm))), 0mm, 0mm, 0mm);",
    );
    assert!(halves.contains("cut(pin("), "{halves}");
    let cases = [
        ("wider than the neck", carriage("4mm"), Pass),
        ("in two halves", halves, Pass),
        ("thinner than the neck", carriage("3mm"), Indeterminate),
    ];
    let got = each(&cases, |(_, src, _)| src.clone());
    for ((what, _, want), got) in cases.iter().zip(got) {
        for (status, detail) in got {
            assert_eq!(status, *want, "{what}: {detail}");
        }
    }
}

#[test]
fn thin_rods_of_their_own_hold_a_carriage_too() {
    // Value: protects=a guide of thin rods that are solids of their own is seen even where a single
    // ray meets each; fails_when=what no neighbouring ray confirms is dropped unasked (a carriage
    // held all round reads INDETERMINATE); why_new=review of issue #43; seam=none; no_claim=none
    const RODS: &str = r#"
struct Seat { d: Length }
fn wall(x: Length) -> Solid { return move(box(2mm, 20mm, 20mm), x, -10mm, -10mm); }
fn rod(y: Length, z: Length) -> Solid { return move(box(98.5mm, 0.4mm, 0.4mm), 0.75mm, y - 0.2mm, z - 0.2mm); }
fn main() {
    process fdm;
    let path = point_path([(0mm,0mm,0mm),(100mm,0mm,0mm)],(0,0,1));
    let track = move(union(wall(0mm), wall(98mm), rod(5.3mm, 0mm), rod(-5.3mm, 0mm), rod(0mm, 5.3mm), rod(0mm, -5.3mm)), 0mm, 0mm, 0mm);
    let carriage = move(rotate(cylinder(10mm, 6mm, datum_z()), 0, 1, 0, 90deg), 17mm, 0mm, 0mm);
    let frame = on_path(cylinder(1mm, 1mm, datum_z()), path, 20mm);
    rail_along(track, provide(carriage.rail, Seat { d: 4mm }, frame), path, 20mm, 80mm);
    let demo = assembly(track, carriage);
    emit demo;
}
"#;
    for (status, detail) in claims(RODS) {
        assert_eq!(status, Pass, "{detail}");
    }
}

#[test]
fn the_walls_are_followed_over_the_joints_of_an_exact_track() {
    // Value: protects=on a `segment_path` (exact lines and arcs, its curvature jumping where they
    // meet) a sound guide is shown whole and an opening on the turn is found; fails_when=the drift
    // between a line and an arc is misjudged (INDETERMINATE all over, or an opening passed over);
    // why_new=segment paths became exact pieces while issue #43 was fixed; seam=none; no_claim=none
    const TRACK: &str = r#"
struct Seat { d: Length }
fn main() {
    process fdm;
    let path = segment_path((0mm, 0mm, 0mm), 0deg, [path_line(40mm), path_turn(50mm, 60deg), path_line(40mm)]);
    let len = path_length(path);
    let body = sweep(rect_profile(14mm, 8mm), path);
    let bore = sweep(circle_profile(4.5mm), path);
    let slot = sweep(polygon_profile([(-1.7mm, 0mm), (1.7mm, 0mm), (1.7mm, 6mm), (-1.7mm, 6mm)]), path);
    let wall = move(box(14mm, 6mm, 2mm), -7mm, 3mm, -1mm);
    let track = fuse(cut(body, fuse(bore, slot CUTS)), on_path(wall, path, 2mm), on_path(wall, path, len - 2mm));
    let pin = fuse(move(cylinder(4mm, 1mm, datum_z()), 0mm, 0mm, -0.5mm),
                   move(box(2.4mm, 6mm, 1mm), -1.2mm, 0mm, -0.5mm));
    let local = fuse(move(box(10mm, 3mm, 12mm), -5mm, 5mm, -6mm),
                     move(pin, 0mm, 0mm, -3mm), move(pin, 0mm, 0mm, 3mm));
    let carriage = on_path(local, path, 20mm);
    let frame = on_path(cylinder(0.5mm, 0.5mm, datum_z()), path, 20mm);
    rail_along(track, provide(carriage.rail, Seat { d: 4mm }, frame), path, 15mm, len - 15mm);
    let demo = assembly(track, carriage);
    emit demo;
}
"#;
    // (Stations every 25.6 mm or less from 15 mm on: the opening's middle at 54 mm lies between
    // two of them, just past the start of the turn at 40 mm.)
    let cuts = [
        "",
        ", on_path(move(box(10mm, 6mm, 9mm), -5mm, 0mm, -4.5mm), path, 54mm)",
    ];
    let [whole, open] = each(&cuts, |c| TRACK.replace(" CUTS", c))
        .try_into()
        .unwrap();
    for (status, detail) in whole {
        assert_eq!(status, Pass, "{detail}");
    }
    for (status, detail) in open {
        assert_eq!(status, Indeterminate, "{detail}");
        let at = lost_at(&detail);
        assert!((51.0..=57.0).contains(&at), "s = {at}");
    }
}
