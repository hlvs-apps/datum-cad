//! The designs the CLI tests run besides the examples (`in_parts::examples`): the fixtures in
//! the repository, and those a test writes.
#![allow(dead_code)]

use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicUsize, Ordering};

pub fn workspace() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}

/// A process-unique scratch directory in the system temp dir.
pub fn scratch(test: &str) -> PathBuf {
    static N: AtomicUsize = AtomicUsize::new(0);
    let dir = std::env::temp_dir().join(format!(
        "datum_{test}_{}_{}",
        std::process::id(),
        N.fetch_add(1, Ordering::Relaxed)
    ));
    std::fs::create_dir_all(&dir).expect("scratch dir");
    dir
}

/// Every `.datum` file directly in `dir` whose name `filter` takes, sorted.
fn datum_files(dir: &Path, filter: impl Fn(&str) -> bool) -> Vec<PathBuf> {
    let mut v: Vec<PathBuf> = std::fs::read_dir(dir)
        .unwrap_or_else(|e| panic!("read {}: {e}", dir.display()))
        .map(|e| e.expect("dir entry").path())
        .filter(|p| {
            p.extension().is_some_and(|x| x == "datum")
                && p.file_name().and_then(|n| n.to_str()).is_some_and(&filter)
        })
        .collect();
    v.sort();
    v
}

/// Every W5 joint golden (positive and negative): snap, keyed and locked joints, whose
/// insertion order sweeps the carved interference and the keyed turn.
pub fn w5_goldens() -> Vec<PathBuf> {
    let golden = workspace().join("crates/datum-cli/tests/golden");
    let mut out = Vec::new();
    for kind in ["positive", "negative"] {
        out.extend(datum_files(&golden.join(kind), |n| n.starts_with("w5_")));
    }
    assert!(out.len() >= 3, "the W5 goldens are missing: {out:?}");
    out
}

/// The design `name` below `tests/fixtures`.
pub fn fixture(name: &str) -> PathBuf {
    workspace()
        .join("crates/datum-cli/tests/fixtures")
        .join(name)
}

/// Every design below `tests/fixtures`, sorted. A folder with a `main.datum` is one design.
pub fn fixtures() -> Vec<PathBuf> {
    fn walk(dir: &Path, out: &mut Vec<PathBuf>) {
        let entries = std::fs::read_dir(dir).expect("read a folder of fixtures");
        let mut entries: Vec<PathBuf> = entries.map(|e| e.expect("dir entry").path()).collect();
        entries.sort();
        for path in entries {
            if path.join("main.datum").is_file() {
                out.push(path);
            } else if path.is_dir() {
                walk(&path, out);
            } else if path.extension().is_some_and(|x| x == "datum") {
                out.push(path);
            }
        }
    }
    let mut out = Vec::new();
    walk(&fixture(""), &mut out);
    assert!(out.len() >= 60, "the fixtures are missing: {out:?}");
    out
}

/// Whether the fixture is there for the search for its mounting order: bolts and nuts, units
/// that are threaded, parts that come in round a corner.
pub fn is_for_the_search(fixture: &Path) -> bool {
    let folder = fixture.parent().and_then(Path::file_name);
    ["hardware", "mounting", "rigid_paths"]
        .iter()
        .any(|&f| folder.is_some_and(|folder| folder == f))
}

/// The committed link-chain fixture with `n` links: consecutive links glued head-to-tail
/// along +X (`stair == false`), or with the head pad lifted 3 mm so every link climbs
/// onto the previous one (`stair == true` — overlapping withdrawal sweeps). Written to
/// `dir`; returns the path.
pub fn link_fixture(dir: &Path, n: usize, stair: bool) -> PathBuf {
    let src = std::fs::read_to_string(
        workspace().join("crates/datum-occt/tests/fixtures/link_chain.datum"),
    )
    .expect("read the link-chain fixture");
    let chain_default = "n: Count = 128";
    let chain_head = "move(box(2.0mm, 2.0mm, 1.0mm), pitch + 8.0mm, 0.0mm, 0.0mm)";
    assert!(
        src.contains(chain_default) && src.contains(chain_head),
        "the link-chain fixture changed"
    );
    let mut src = src.replace(chain_default, &format!("n: Count = {n}"));
    if stair {
        src = src.replace(
            chain_head,
            "move(box(2.0mm, 2.0mm, 1.0mm), pitch, 0.0mm, 3.0mm)",
        );
    }
    let path = dir.join(format!(
        "{}{n}.datum",
        if stair { "stair" } else { "chain" }
    ));
    std::fs::write(&path, src).expect("write the fixture");
    path
}

/// The retained-joint probes of `cli_joints.rs` / `datum-occt/tests/joints.rs` (a
/// hanging-ball link `pair` with `cup` / `hanger` variants) plus an open 4-link snap
/// chain at 26 mm pitch: every joint motion the located search sweeps — the snap carve,
/// the keyed turn, an ALTERED joint whose partner moves uncarved (E0736 / E0739) and a
/// blocked motion (E0737). Written to `dir`; returns the paths.
pub fn joint_fixtures(dir: &Path) -> Vec<PathBuf> {
    const SNAP: &str = "ball_joint(10mm, 20deg, 360deg, snap, pla)";
    const KEYED: &str = "ball_joint(10mm, 20deg, 30deg, keyed)";
    const CUP: &str = "fuse(move(box(20mm, 12mm, 4mm), 0mm, -6mm, 0mm), sock)";
    let pair = |joint: &str, cup: &str| {
        format!(
            "fn main() {{
                process fdm;
                let j = {joint};
                let sock = move(j.socket, 10mm, 0mm, 4mm + j.receiver_bottom);
                let cup = {cup};
                cup.material = pla;
                let ball = move(j.ball, 10mm, 0mm, 4mm + j.receiver_bottom);
                let hanger = fuse(move(box(20mm, 12mm, 3mm), 0mm, -6mm, 4mm + j.receiver_bottom + j.mover_top), ball);
                hanger.material = pla;
                joint(sock, ball);
                emit assembly(cup, hanger);
            }}"
        )
    };
    let cases: Vec<(&str, String)> = vec![
        ("joint_snap", pair(SNAP, CUP)),
        ("joint_keyed", pair(KEYED, CUP)),
        // E0736 + E0735: the hooks cut away after the socket was placed.
        (
            "joint_cut_open",
            pair(
                SNAP,
                "cut(fuse(move(box(20mm, 12mm, 4mm), 0mm, -6mm, 0mm), sock), \
                 move(cylinder(11.5mm, 20mm, datum_z()), 10mm, 0mm, 4mm + j.receiver_bottom))",
            ),
        ),
        // E0736: the socket's +X wall cut away.
        (
            "joint_wall_cut",
            pair(
                SNAP,
                "cut(fuse(move(box(20mm, 12mm, 4mm), 0mm, -6mm, 0mm), sock), \
                 move(box(20mm, 30mm, 60mm), 10mm, -15mm, 4mm))",
            ),
        ),
        // E0739: a collar fused around the fingers (an altered joint: uncarved push).
        (
            "joint_collar",
            pair(
                SNAP,
                "fuse(move(box(20mm, 12mm, 4mm), 0mm, -6mm, 0mm), sock, \
                 move(cut(cylinder(j.receiver_width + 4mm, j.receiver_bottom + 3mm, datum_z()), \
                 cylinder(12mm, j.receiver_bottom + 3mm, datum_z())), 10mm, 0mm, 4mm))",
            ),
        ),
        // E0737: a bridge over the hanger blocks the snap push.
        (
            "joint_bridge",
            pair(
                SNAP,
                "fuse(move(box(20mm, 12mm, 4mm), 0mm, -6mm, 0mm), sock, \
                 move(box(20mm, 2mm, 4mm + j.receiver_bottom + j.mover_top + 6.2mm), 0mm, 7mm, 0mm), \
                 move(box(20mm, 15mm, 1mm), 0mm, -6mm, 4mm + j.receiver_bottom + j.mover_top + 5.2mm))",
            ),
        ),
        // E0737 / E0734: a post stops the keyed assembly turn.
        (
            "joint_keyed_post",
            pair(
                KEYED,
                "fuse(move(box(20mm, 12mm, 4mm), 0mm, -6mm, 0mm), sock, \
                 move(box(4mm, 4mm, 4mm + j.receiver_bottom + j.mover_top + 2mm), 16mm, 7mm, 0mm))",
            ),
        ),
        (
            "joint_snap_chain4",
            "fn cup(j: Joint) -> (Solid, Solid, Solid) {
                let s0 = move(j.socket, 0mm, 0mm, 4mm + j.receiver_bottom);
                let s1 = move(j.socket, 26mm, 0mm, 4mm + j.receiver_bottom);
                return (fuse(move(box(26mm, 8mm, 4mm), 0mm, -4mm, 0mm), s0, s1), s0, s1);
            }
            fn hanger(j: Joint) -> (Solid, Solid, Solid) {
                let b0 = move(j.ball, 0mm, 0mm, 4mm + j.receiver_bottom);
                let b1 = move(j.ball, 26mm, 0mm, 4mm + j.receiver_bottom);
                return (fuse(move(box(26mm, 8mm, 3mm), 0mm, -4mm, 4mm + j.receiver_bottom + j.mover_top), b0, b1), b0, b1);
            }
            fn body_of(t: (Solid, Solid, Solid)) -> Solid { let (b, x, y) = t; return b; }
            fn main() {
                process fdm;
                let j = ball_joint(10mm, 20deg, 30deg, snap, pla);
                let cups = [cup(j) for i in 0..2];
                let hangers = [hanger(j) for i in 0..2];
                for i in 0..2 {
                    let (a, a0, a1) = cups[i];
                    let (b, b0, b1) = hangers[i];
                    a.material = pla;
                    b.material = pla;
                    joint(a1, b0);
                }
                let (a, a0, a1) = cups[1];
                let (b, b0, b1) = hangers[0];
                joint(a0, b1);
                emit assembly(..concat([body_of(cups[i]) for i in 0..2], [body_of(hangers[i]) for i in 0..2]));
            }"
            .to_string(),
        ),
    ];
    cases
        .into_iter()
        .map(|(name, src)| {
            let path = dir.join(format!("{name}.datum"));
            std::fs::write(&path, src).expect("write the joint fixture");
            path
        })
        .collect()
}

/// A committed `datum-occt` test fixture, `(from, to)`-replaced (each must occur), written
/// to `dir/<name>.datum`.
fn fixture_variant(dir: &Path, fixture: &str, name: &str, pairs: &[(&str, &str)]) -> PathBuf {
    let mut src = std::fs::read_to_string(
        workspace()
            .join("crates/datum-occt/tests/fixtures")
            .join(fixture),
    )
    .expect("read the fixture");
    for (from, to) in pairs {
        assert!(src.contains(from), "{fixture} no longer contains `{from}`");
        src = src.replace(from, to);
    }
    let path = dir.join(format!("{name}.datum"));
    std::fs::write(&path, src).expect("write the fixture");
    path
}

const BEAM_SWAP: [(&str, &str); 2] = [
    ("glue(left.top, beam.l);", "glue(beam.l, left.top);"),
    ("glue(right.top, beam.r);", "glue(beam.r, right.top);"),
];
const POST_SWAP: [(&str, &str); 2] = [
    ("glue(base.p1, left.bottom);", "glue(left.bottom, base.p1);"),
    (
        "glue(base.p2, right.bottom);",
        "glue(right.bottom, base.p2);",
    ),
];
const WALL_FIRST: (&str, &str) = (
    "    glue(ground.floor_spot, bracket.bottom);\n    glue(ground.wall_spot, bracket.side);\n",
    "    glue(ground.wall_spot, bracket.side);\n    glue(ground.floor_spot, bracket.bottom);\n",
);

/// The glue frame in every operand order (`frame_*`) and the glue corner in both
/// declaration orders (`corner_*`).
pub fn glue_order_fixtures(dir: &Path) -> (Vec<PathBuf>, Vec<PathBuf>) {
    let all: Vec<(&str, &str)> = BEAM_SWAP.iter().chain(POST_SWAP.iter()).copied().collect();
    let frames = vec![
        fixture_variant(dir, "glue_frame.datum", "frame_fwd", &[]),
        fixture_variant(dir, "glue_frame.datum", "frame_beam_swapped", &BEAM_SWAP),
        fixture_variant(dir, "glue_frame.datum", "frame_posts_swapped", &POST_SWAP),
        fixture_variant(dir, "glue_frame.datum", "frame_all_swapped", &all),
    ];
    let corners = vec![
        fixture_variant(dir, "glue_corner.datum", "corner_floor_first", &[]),
        fixture_variant(dir, "glue_corner.datum", "corner_wall_first", &[WALL_FIRST]),
    ];
    (frames, corners)
}

/// The glue shim under a thin and a thick roof. Neither way along its mate axis is open (the
/// thick roof is where a nested pose must not be taken for a clear one): it slides in from
/// the side.
pub fn shim_fixtures(dir: &Path) -> Vec<PathBuf> {
    vec![
        fixture_variant(dir, "glue_shim.datum", "shim_thin_roof", &[]),
        fixture_variant(
            dir,
            "glue_shim.datum",
            "shim_thick_roof",
            &[(
                "roof_z: Length = 2.0mm, roof_h: Length = 2.0mm",
                "roof_z: Length = 6.0mm, roof_h: Length = 10.0mm",
            )],
        ),
    ]
}

/// A link turning on the shoulder of a printed M6 screw screwed into a block (the thread
/// `thread_len` long in an 8 mm blind hole).
fn pivot_demo(thread_len: &str) -> String {
    format!(
        r#"
struct Axle {{ d: Length }}
fn main() {{
    process fdm;
    let hole = move(rotate(printed_thread_hole(6mm, 1mm, 8mm), 1, 0, 0, 180deg), 10mm, 10mm, 12mm);
    let block = cut(box(20mm, 20mm, 12mm), hole);
    let thread = printed_thread(6mm, 1mm, {thread_len});
    let shoulder = move(cylinder(7mm, 4.2mm, datum_z()), 0mm, 0mm, -4.2mm);
    let bolt = fuse(move(extrude(regular_profile(6, 10mm), 4mm, datum_z()), 0mm, 0mm, -8.2mm), shoulder, thread);
    screw(hole, thread);
    let bore = cylinder(7.4mm, 4mm, datum_z());
    let link = cut(move(box(30mm, 10mm, 4mm), -5mm, -5mm, 0mm), bore);
    pivot(provide(bolt.shoulder, Axle {{ d: 7mm }}, shoulder), provide(link.bore, Axle {{ d: 7.4mm }}, bore));
    let demo = assembly(block, bolt, link);
    emit demo;
}}
"#
    )
}

/// A four-bar linkage on a base, its first crank ranged −30°..60° (`POST` is an extra
/// solid fused to the base, or nothing).
const FOURBAR: &str = r#"
struct Pin { d: Length }
fn crank() -> (Solid, Solid, Solid) {
    let bore = move(cylinder(6.4mm, 5mm, datum_z()), 0mm, 0mm, -0.5mm);
    let pin = move(rotate(cylinder(6mm, 4mm, datum_z()), 0, 0, 1, -90deg), 30mm, 0mm, 4mm);
    let bar = cut(move(box(40mm, 10mm, 4mm), -5mm, -5mm, 0mm), bore);
    return (fuse(bar, pin), bore, pin);
}
fn main() {
    process fdm;
    let pin1 = rotate(cylinder(6mm, 9mm, datum_z()), 0, 0, 1, 90deg);
    let pin2 = move(rotate(cylinder(6mm, 9mm, datum_z()), 0, 0, 1, 90deg), 40mm, 0mm, 0mm);
    let base = fuse(move(box(60mm, 20mm, 3mm), -10mm, -10mm, -3mm), pin1, pin2, POST);
    let (k1, b1, p1) = crank();
    let (k2, b2, p2) = crank();
    let c1 = move(cylinder(6.4mm, 5mm, datum_z()), 0mm, 0mm, -0.5mm);
    let c2 = move(cylinder(6.4mm, 5mm, datum_z()), 40mm, 0mm, -0.5mm);
    let koppel = cut(cut(move(box(50mm, 10mm, 4mm), -5mm, -5mm, 0mm), c1), c2);
    pivot(provide(base.pin1, Pin { d: 6mm }, pin1), provide(k1.bore, Pin { d: 6.4mm }, b1), -30deg, 60deg);
    pivot(provide(base.pin2, Pin { d: 6mm }, pin2), provide(k2.bore, Pin { d: 6.4mm }, b2));
    pivot(provide(k1.pin, Pin { d: 6mm }, p1), provide(koppel.b1, Pin { d: 6.4mm }, c1));
    pivot(provide(k2.pin, Pin { d: 6mm }, p2), provide(koppel.b2, Pin { d: 6.4mm }, c2));
    let linkage = assembly(base, k1, k2, koppel);
    emit linkage;
}
"#;

/// `path_rail_drive` in small: a carriage with a tail in a dovetail groove travels a track of
/// 23 mm that swings 4 mm sideways and climbs 2 mm, from s = 5.6 mm to `HI`, and its pinion of 8
/// teeth rolls on a rack of 6. The path is curved, so that the track's walls are B-spline faces;
/// `BAR` is an extra solid fused to the track, or nothing. The sizes are chosen for what they
/// make the checks do ([`path_rail_travel_is_judged_on_the_meshes_and_in_windows`]). Where the
/// carriage goes a long way (off its range, out of the track, the whole range of the barred one)
/// the space it sweeps is over half the track's box, so the track is clipped window by window and
/// not once; the space the pinion sweeps on the free one is under half of it, which keeps the
/// kernel's probes of its teeth cheap.
const PATH_RAIL: &str = r#"
struct Seat { d: Length }
fn smooth(t: Dimensionless) -> Dimensionless { return t * t * t * (10.0 - 15.0 * t + 6.0 * t * t); }
fn upright(part: Solid, x: Length, y: Length) -> Solid { return move(rotate(part, 1, 0, 0, -90deg), x, y, 0mm); }
fn rod(d: Length, from: Length, to: Length) -> Solid { return upright(cylinder(d, to - from, datum_z()), 1.75mm, from); }
fn mark(x: Length, y: Length) -> Solid { return upright(cylinder(0.1mm, 0.1mm, datum_z()), x, y); }
fn main() {
    process fdm;
    let path = point_path([(2.75mm * i, 4mm * smooth(i / 8), 2mm * smooth(i / 8)) for i in 0..9], (0, 0, 1));
    let end = path_length(path);
    let section = polygon_profile([
        (-3.5mm, -3.6mm), (9mm, -3.6mm), (9mm, 4mm), (8mm, 4mm), (8mm, 0mm),
        (1.5mm, 0mm), (3mm, -2.4mm), (-3mm, -2.4mm), (-1.5mm, 0mm), (-3.5mm, 0mm),
    ]);
    let rack = rack_along(path, 1mm, 20deg, 2mm, (6.25mm, 2.5mm), (-1, 0), 1.5mm, 20.5mm, 1mm, 0.4mm);
    let wall = on_path(move(box(6mm, 1.4mm, 2mm), -3mm, -0.3mm, -1mm), path, end - 1.5mm);
    let track = fuse(sweep(section, path), rack, wall, BAR);

    let home = rolling_stations(path, (6.25mm, 2.5mm, 0mm), 3.14159265358979mm, 1.5mm, 20.5mm)[1];
    let block = move(box(5mm, 1mm, 5mm), -2mm, 0.4mm, -2.5mm);
    let tenon = move(extrude(polygon_profile([(-0.8mm, 0.6mm), (-2.36mm, -1.9mm), (2.36mm, -1.9mm), (0.8mm, 0.6mm)]), 4mm, datum_z()), 0mm, 0mm, -2mm);
    let carriage = on_path(fuse(block, tenon, rod(2.5mm, 1.2mm, 3.4mm)), path, home);
    let frame = on_path(cylinder(0.1mm, 0.1mm, datum_z()), path, home);
    rail_along(track, provide(carriage.rail, Seat { d: 4mm }, frame), path, 5.6mm, HI);

    let gear = upright(rotate(spur_gear(1mm, 8, 20deg, 1mm), 0, 0, 1, 22.5deg), 1.75mm, 2mm);
    let bore = rod(3.1mm, 2mm, 3mm);
    let pinion = on_path(cut(gear, bore), path, home);
    let axle = on_path(fuse(mark(1.75mm, 2mm), rod(2.5mm, 1.5mm, 3.4mm)), path, home);
    pivot(provide(carriage.post, Seat { d: 2.5mm }, axle), provide(pinion.bore, Seat { d: 3.1mm }, on_path(bore, path, home)));
    rack_drive(rack, pinion);

    let cap = on_path(rod(5mm, 3.4mm, 3.9mm), path, home);
    let top = on_path(mark(1.75mm, 3.4mm), path, home);
    glue(provide(carriage.top, Seat { d: 2.5mm }, top), provide(cap.seat, Seat { d: 2.5mm }, top));
    let stop = on_path(move(box(6mm, 1.2mm, 1.5mm), -3mm, 0mm, -0.75mm), path, 1.25mm);
    let seat = on_path(mark(0mm, 0mm), path, 1.25mm);
    glue(provide(track.stop_seat, Seat { d: 1mm }, seat), provide(stop.seat, Seat { d: 1mm }, seat));
    emit assembly(track, stop, cap, pinion, carriage);
}
"#;

/// The carriage travels freely, held at both ends.
pub fn path_rail_clear() -> String {
    PATH_RAIL.replace(", BAR", "").replace("HI", "8.4mm")
}

/// A bar across the track, bowed toward the carriage: the pinion meets it, then the carriage's
/// flat front, on the bar's curved face, at s = 8.8 mm.
pub fn path_rail_barred() -> String {
    PATH_RAIL
        .replace(
            "BAR",
            "on_path(sweep(polygon_profile([(-0.5mm, -0.3mm), (0.5mm, -0.3mm), (0.5mm, 3mm), \
             (-0.5mm, 3mm)]), point_path([(-1.5mm, 0mm, 3.44mm), (1.1mm, 0mm, 3.24mm), \
             (4mm, 0mm, 3.44mm)], (0, 1, 0))), path, 8.5mm)",
        )
        .replace("HI", "15.6mm")
}

/// The mechanism designs, written to `dir`.
pub fn mechanism_fixtures(dir: &Path) -> Vec<PathBuf> {
    let cases = [
        ("pivot", pivot_demo("5mm")),
        ("blind", pivot_demo("10mm")),
        ("fourbar_clear", FOURBAR.replace(", POST", "")),
        (
            "fourbar_post",
            FOURBAR.replace("POST", "move(box(4mm, 4mm, 12mm), -27mm, 16mm, 0mm)"),
        ),
        ("path_rail_clear", path_rail_clear()),
        ("path_rail_barred", path_rail_barred()),
    ];
    cases
        .iter()
        .map(|(name, src)| {
            let p = dir.join(format!("{name}.datum"));
            std::fs::write(&p, src).expect("write the fixture");
            p
        })
        .collect()
}
