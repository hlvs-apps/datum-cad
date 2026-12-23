//! The PRUNED insertion-order search (`datum_core::insertion`, "The pruned search")
//! through the real CLI: `datum assembly` prints the same report, byte for byte, and
//! exits with the same code under the pruned search (the default) and the exhaustive
//! reference (`DATUM_INSERTION_EXHAUSTIVE=1`) — on every example, every W5 joint golden,
//! the retained-joint probes (snap, keyed, altered E0736 / E0739, blocked E0737, a 4-link
//! snap chain), the glued link chain / stair fixtures at N = 4, 8, 16, and the glue frame /
//! corner / shim fixtures in every operand and declaration order. The one documented
//! difference (an unmeasurable sample on provably separated geometry is a proven clear
//! one) does not arise on any of them, so the reports must be identical.
//!
//! The verdict and the order are the same whatever the operand order of a `glue` or which
//! glue line comes first (a part leaves along any of its connectors' mate axes, both ways).
//!
//! And it SCALES: a 64-link chain and a 64-link stair assemble within a generous bound
//! (the exhaustive search was O(N³·S) kernel booleans — ~7 minutes at N = 32 — so a
//! regression to it fails the bound by orders of magnitude). Requires the default
//! `occt` feature. Each `datum` run is its own process, so the runs are parallelized.

use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::time::{Duration, Instant};

#[macro_use]
mod in_parts;

fn workspace() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}

/// Every example program: each `.datum` file (recursively) and each module directory,
/// skipping the `vendor/` asset folder — the golden snapshot's case list.
fn example_programs() -> Vec<PathBuf> {
    fn walk(dir: &Path, out: &mut Vec<PathBuf>) {
        let mut entries: Vec<PathBuf> = std::fs::read_dir(dir)
            .expect("read examples/")
            .map(|e| e.expect("dir entry").path())
            .collect();
        entries.sort();
        for p in entries {
            let name = p.file_name().and_then(|n| n.to_str()).unwrap_or("");
            if name.starts_with("_p5p3_probe_") {
                continue;
            }
            if p.is_dir() {
                if name != "vendor" {
                    out.push(p.clone());
                    walk(&p, out);
                }
            } else if p.extension().is_some_and(|x| x == "datum") {
                out.push(p);
            }
        }
    }
    let mut out = Vec::new();
    walk(&workspace().join("examples"), &mut out);
    out
}

/// Every W5 joint golden (positive and negative).
fn w5_goldens() -> Vec<PathBuf> {
    let mut out = Vec::new();
    for kind in ["positive", "negative"] {
        let dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("tests/golden")
            .join(kind);
        let mut v: Vec<PathBuf> = std::fs::read_dir(&dir)
            .expect("read the goldens")
            .map(|e| e.expect("dir entry").path())
            .filter(|p| {
                p.extension().is_some_and(|x| x == "datum")
                    && p.file_name()
                        .and_then(|n| n.to_str())
                        .is_some_and(|n| n.starts_with("w5_"))
            })
            .collect();
        v.sort();
        out.extend(v);
    }
    out
}

/// A process-unique scratch directory in the system temp dir.
fn scratch() -> PathBuf {
    static N: AtomicUsize = AtomicUsize::new(0);
    let dir = std::env::temp_dir().join(format!(
        "datum_cli_insertion_search_{}_{}",
        std::process::id(),
        N.fetch_add(1, Ordering::Relaxed)
    ));
    std::fs::create_dir_all(&dir).expect("scratch dir");
    dir
}

/// The committed link-chain fixture with `n` links: consecutive links glued head-to-tail
/// along +X (`stair == false`), or with the head pad lifted 3 mm so every link climbs
/// onto the previous one (`stair == true` — overlapping withdrawal sweeps). Written to
/// `dir`; returns the path.
fn link_fixture(dir: &Path, n: usize, stair: bool) -> PathBuf {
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
fn joint_fixtures(dir: &Path) -> Vec<PathBuf> {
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
fn glue_order_fixtures(dir: &Path) -> (Vec<PathBuf>, Vec<PathBuf>) {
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
fn shim_fixtures(dir: &Path) -> Vec<PathBuf> {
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

/// One `datum assembly` run: (exit code, stdout, stderr, wall time).
fn assemble(path: &Path, exhaustive: bool) -> (Option<i32>, String, String, Duration) {
    let mut c = Command::new(env!("CARGO_BIN_EXE_datum"));
    c.arg("assembly").arg(path).current_dir(workspace());
    // Both searches must really run (never a gate verdict cached by another test).
    c.env("DATUM_GATE_CACHE", "off");
    if exhaustive {
        c.env("DATUM_INSERTION_EXHAUSTIVE", "1");
    } else {
        c.env_remove("DATUM_INSERTION_EXHAUSTIVE");
    }
    let started = Instant::now();
    let out = c.output().expect("run datum assembly");
    (
        out.status.code(),
        String::from_utf8_lossy(&out.stdout).into_owned(),
        String::from_utf8_lossy(&out.stderr).into_owned(),
        started.elapsed(),
    )
}

/// The first line two texts differ on, for a readable failure.
fn first_difference(a: &str, b: &str) -> String {
    for (i, (x, y)) in a.lines().zip(b.lines()).enumerate() {
        if x != y {
            return format!("line {}: pruned `{x}`\n          exhaustive `{y}`", i + 1);
        }
    }
    format!("{} vs {} lines", a.lines().count(), b.lines().count())
}

/// Run every case under both searches (in parallel, each run its own process) and
/// return the mismatches.
fn compare(path: &Path) -> Vec<String> {
    let (pc, po, pe, pt) = assemble(path, false);
    let (ec, eo, ee, et) = assemble(path, true);
    eprintln!(
        "insertion search {}: exit {pc:?}, pruned {pt:?}, exhaustive {et:?}",
        path.display()
    );
    let mut f = Vec::new();
    if pc != ec {
        f.push(format!("exit code {pc:?} vs {ec:?}"));
    }
    if po != eo {
        f.push(format!("stdout differs: {}", first_difference(&po, &eo)));
    }
    if pe != ee {
        f.push(format!("stderr differs: {}", first_difference(&pe, &ee)));
    }
    f
}

check_in_parts!(
    the_pruned_search_reports_exactly_what_the_exhaustive_search_reports,
    pruned_matches_exhaustive
);

fn pruned_matches_exhaustive(part: usize, parts: usize) {
    let dir = scratch();
    let mut cases = example_programs();
    assert!(cases.len() >= 20, "the example list looks wrong: {cases:?}");
    let goldens = w5_goldens();
    assert!(
        goldens.len() >= 3,
        "the W5 goldens are missing: {goldens:?}"
    );
    cases.extend(goldens);
    for n in [4, 8, 16] {
        cases.push(link_fixture(&dir, n, false));
        cases.push(link_fixture(&dir, n, true));
    }
    cases.extend(joint_fixtures(&dir));
    let (frames, corners) = glue_order_fixtures(&dir);
    cases.extend(frames);
    cases.extend(corners);
    cases.extend(shim_fixtures(&dir));
    in_parts::check_part("pruned search", &cases, part, parts, |_, path| {
        compare(path)
    });
    let _ = std::fs::remove_dir_all(&dir);
}

/// The verdict lines (`ORDERED:` / `NO-ORDER:` / `INDETERMINATE:` and `insertion order:`)
/// of one `datum assembly` run, with its exit code.
fn verdict(path: &Path) -> (Option<i32>, Vec<String>) {
    let (code, out, _, _) = assemble(path, false);
    let lines = out
        .lines()
        .filter(|l| {
            [
                "ORDERED: ",
                "NO-ORDER: ",
                "INDETERMINATE: ",
                "insertion order: ",
            ]
            .iter()
            .any(|p| l.starts_with(p))
        })
        .map(str::to_string)
        .collect();
    (code, lines)
}

#[test]
fn the_verdict_does_not_depend_on_glue_operand_or_declaration_order() {
    let dir = scratch();
    let (frames, corners) = glue_order_fixtures(&dir);
    for (group, want_order) in [
        (
            frames,
            "insertion order: part #0 (ground) -> part #2 -> part #1 -> part #3",
        ),
        (corners, "insertion order: part #0 (ground) -> part #1"),
    ] {
        for path in &group {
            let (code, lines) = verdict(path);
            assert_eq!(code, Some(0), "{}: {lines:?}", path.display());
            assert!(
                lines.iter().any(|l| l.starts_with("ORDERED: "))
                    && lines.iter().any(|l| l == want_order),
                "{}: {lines:?}",
                path.display()
            );
        }
    }
    for path in shim_fixtures(&dir) {
        // (Straight up or down it would pass through material: only the path from the side is
        // an order.)
        let (code, out, _, _) = assemble(&path, false);
        assert_eq!(code, Some(0), "{}:\n{out}", path.display());
        assert!(
            out.contains("ORDERED: ") && out.contains("Guide `shim` through these poses"),
            "{}: the shim's way in from the side was missed:\n{out}",
            path.display()
        );
    }
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn a_64_link_chain_and_stair_assemble_within_a_generous_bound() {
    // The exhaustive search needed ~1 h here (O(N³·S) booleans); the pruned one takes
    // seconds. 60 s per run (debug build) catches a regression to the cubic search with
    // a wide margin for a loaded machine.
    let dir = scratch();
    for stair in [false, true] {
        let path = link_fixture(&dir, 64, stair);
        let (code, out, err, took) = assemble(&path, false);
        eprintln!("{}: {took:?}", path.display());
        assert_eq!(code, Some(0), "{}: {out}\n{err}", path.display());
        assert!(
            out.lines().any(|l| l.starts_with("ORDERED: ")),
            "{}: no insertion order found:\n{out}",
            path.display()
        );
        assert!(
            took < Duration::from_secs(60),
            "{}: `datum assembly` took {took:?} (bound 60 s) — the insertion-order search \
             no longer scales",
            path.display()
        );
    }
    let _ = std::fs::remove_dir_all(&dir);
}

/// `datum assembly` on a hardware fixture, `edits` applied to its text: `(exit code, stdout,
/// stderr)`.
fn hardware(name: &str, edits: &[(&str, &str)]) -> (Option<i32>, String, String) {
    edited(
        &workspace()
            .join("crates/datum-cli/tests/fixtures/hardware")
            .join(name),
        edits,
    )
}

/// `datum assembly` on the design at `path`, `edits` applied to its text.
fn edited(path: &Path, edits: &[(&str, &str)]) -> (Option<i32>, String, String) {
    let dir = tempfile::tempdir().expect("a scratch directory");
    let mut src = std::fs::read_to_string(path).expect("read the design");
    for (from, to) in edits {
        assert!(src.contains(from), "the design changed: `{from}`");
        src = src.replace(from, to);
    }
    let path = dir.path().join(path.file_name().expect("a file name"));
    std::fs::write(&path, src).expect("write the design");
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .env("DATUM_GATE_CACHE", "off")
        .arg("assembly")
        .arg(&path)
        .output()
        .expect("run datum");
    (
        out.status.code(),
        String::from_utf8_lossy(&out.stdout).into_owned(),
        String::from_utf8_lossy(&out.stderr).into_owned(),
    )
}

/// The steps of the mounting instructions, each from its number on.
fn steps(stdout: &str) -> Vec<&str> {
    stdout
        .lines()
        .skip_while(|l| !l.starts_with("Mounting instructions"))
        .skip(1)
        .take_while(|l| l.starts_with(|c: char| c.is_ascii_digit()))
        .collect()
}

// Value: protects=bolts whose heads a later part covers go in before it: accepted, with one
// warning that names bolt and cover; the head sits in its counterbore, so the cover lies flat;
// fails_when=tool access is judged on the finished machine (exit 1), nobody is told that the
// cover has to come off, or the head is stood on the plate's top face; why_new=the finished
// machine decided; seam=none; no_claim=how the bolts are loosened.
#[test]
fn bolts_go_in_before_the_part_that_covers_them() {
    let (code, out, err) = hardware("recessed_bolt_under_cover.datum", &[]);
    assert_eq!(code, Some(0), "{out}\n{err}");
    let steps = steps(&out);
    assert_eq!(steps.len(), 4, "{steps:#?}");
    assert!(
        steps[2].starts_with("3. Put in 2 x ISO 4762 M4x12 and tighten"),
        "{steps:#?}"
    );
    assert!(steps[3].contains("`cover`"), "{steps:#?}");
    assert_eq!(err.matches("[W0369]").count(), 1, "{err}");
    assert!(
        err.contains("2 bolts `M4x12` are covered by `cover` (part #2)"),
        "{err}"
    );
    assert!(
        out.contains("2 fastener(s) reachable, 0 obstructed"),
        "{out}"
    );
}

// Value: protects=a bolt that can never be put in is rejected, naming what is in the way, also
// when that is one of its own two parts; fails_when=the bolt's own parts are left out of its
// way or its tool's (REACHABLE, exit 0); why_new=they were; seam=none; no_claim=a tool that
// turns a corner.
#[test]
fn a_bolt_its_own_parts_keep_out_is_rejected() {
    let cases = [
        // The base's roof over the head; the clamped part's own flange, which has no hole.
        (
            "bolt_under_roof.datum",
            "`a` (part #0) is in the way of its tool",
        ),
        (
            "roof_of_the_clamped.datum",
            "`bracket` (part #1) has no hole for its shank there",
        ),
    ];
    for (fixture, blocker) in cases {
        let (code, out, err) = hardware(fixture, &[]);
        assert_eq!(code, Some(1), "{fixture}: {out}\n{err}");
        let said = format!("`ISO 4762 M3x12` cannot be put in: {blocker}");
        assert!(
            out.contains(&format!("OBSTRUCTED: fastener at connector #0 — {said}")),
            "{out}"
        );
        assert!(
            out.contains("NO-ORDER: ") && !out.contains("ORDERED: a coll"),
            "{out}"
        );
    }
    // Room enough over the head, for bolt and tool: the same bolt goes in.
    let roof = "move(box(20mm, 20mm, 3mm), -10mm, -10mm, 21mm)";
    let high = "move(box(20mm, 20mm, 3mm), -10mm, -10mm, 61mm)";
    let wall = "move(box(3mm, 20mm, 14mm), -10mm, -10mm, 9mm)";
    let tall = "move(box(3mm, 20mm, 54mm), -10mm, -10mm, 9mm)";
    let (code, out, err) = hardware("bolt_under_roof.datum", &[(roof, high), (wall, tall)]);
    assert_eq!(code, Some(0), "{out}\n{err}");
    // It passes under the roof sideways, then goes down its hole.
    assert!(
        steps(&out)
            .iter()
            .any(|s| s.contains("Put in 1 x ISO 4762 M3x12 and tighten")
                && s.contains(", then 13 mm down (−Z)")),
        "{out}"
    );
}

// Value: protects=a hole has to be there, and deep enough, for the bolt's shank;
// fails_when=everything inside the shank's cylinder counts as its thread (a bolt run through
// solid material passes); why_new=only the threads may overlap; seam=none; no_claim=a wrong
// thread size.
#[test]
fn a_bolt_needs_its_hole() {
    let core = "move(cylinder(3.3mm, 13mm, z), 20mm, 0mm, 2mm)";
    for (what, hole) in [
        (
            "too short",
            "move(cylinder(3.3mm, 5mm, z), 20mm, 0mm, 10mm)",
        ),
        (
            "beside the bolt",
            "move(cylinder(3.3mm, 13mm, z), 14mm, 0mm, 2mm)",
        ),
    ] {
        let (code, out, err) = hardware("recessed_bolt_under_cover.datum", &[(core, hole)]);
        assert_eq!(code, Some(1), "{what}: {out}\n{err}");
        assert!(
            out.contains(
                "`ISO 4762 M4x12-2` cannot be put in: `base` (part #0) has no hole for its shank"
            ),
            "{what}: {out}"
        );
    }
}

// Value: protects=the part under a bolt's head lets the whole shank through: a hole as wide as the
// thread's core there is no order, and the message names the part and both diameters; one exactly
// as wide as the shank is enough; fails_when=both parts may overlap the thread (ORDERED, exit 0);
// why_new=they might; seam=none; no_claim=a clamped part with a thread of its own (rejected too).
#[test]
fn the_part_under_the_head_lets_the_shank_through() {
    let with = |hole: &str| {
        let clearance = "cylinder(4.5mm, 10mm, z)";
        hardware("recessed_bolt_under_cover.datum", &[(clearance, hole)])
    };
    let (code, out, err) = with("cylinder(3.3mm, 10mm, z)");
    assert_eq!(code, Some(1), "{out}\n{err}");
    assert!(
        out.contains(
            "`ISO 4762 M4x12` cannot be put in: its shank is 4 mm thick, and `plate` (part #1) \
             leaves it a hole of only 3.3 mm"
        ),
        "{out}"
    );
    let (code, out, err) = with("cylinder(4mm, 10mm, z)");
    assert_eq!(code, Some(0), "{out}\n{err}");
}

// Value: protects=a bolt already in is in the way of the part that comes after it: here the part
// goes in first and the bolt through its hole, and with that hole too narrow there is no order;
// fails_when=a straight way in is swept past the parts alone (the slide goes through the bolt's
// head, ORDERED); why_new=it was; seam=none; no_claim=which of two possible orders is chosen.
#[test]
fn a_part_does_not_slide_through_a_bolt_that_is_in() {
    let (code, out, err) = hardware("bolt_in_the_way.datum", &[]);
    assert_eq!(code, Some(0), "{out}\n{err}");
    let at = |what: &str| {
        steps(&out)
            .iter()
            .position(|s| s.contains(what))
            .unwrap_or_else(|| panic!("no `{what}`: {out}"))
    };
    assert!(at("Place `plate`") < at("Bond `slide`"), "{out}");
    assert!(at("Bond `slide`") < at("Put in 1 x ISO 4762 M3x8"), "{out}");
    let narrow = ("emit clamp(access: 9.4mm);", "emit clamp(access: 4.0mm);");
    let (code, out, err) = hardware("bolt_in_the_way.datum", &[narrow]);
    assert_eq!(code, Some(1), "{out}\n{err}");
    assert!(
        out.contains("NO-ORDER: ") && out.contains("`slide` (part #2) is in the way of its tool"),
        "{out}"
    );
}

// Value: protects=a gland in the lid of a closed box is mounted the way it is done by hand: into
// the lid with its nut on the bench, then the lid goes on and is bolted down; fails_when=the
// search turns the gland out first and finds the nut shut in the box, so that nothing holds or
// frees the lid (NO-ORDER for a box anybody can close); why_new=it did; seam=none; no_claim=a
// nut that has to wait shut in for its part.
#[test]
fn a_gland_goes_into_the_lid_with_its_nut_before_the_lid_goes_on() {
    let (code, out, err) = hardware("gland_in_a_lid.datum", &[]);
    assert_eq!(code, Some(0), "{out}\n{err}");
    let steps = steps(&out);
    let at = |what: &str| {
        steps
            .iter()
            .position(|s| s.contains(what))
            .unwrap_or_else(|| panic!("no `{what}`: {out}"))
    };
    let sequence = [
        "Pre-assemble `lid`, `gland` on their own",
        "Turn the nut `gland nut` onto `gland`",
        "Guide the pre-assembled group",
        "Put in 4 x ISO 4762 M3x10 and tighten",
    ];
    for pair in sequence.windows(2) {
        assert!(at(pair[0]) < at(pair[1]), "{pair:?}: {out}");
    }
}

// Value: protects=a nut that comes off its group after its part does is a step of that group: it
// goes in once the panel is there; fails_when=the group is taken apart until its parts are off and
// the nut is forgotten (it is then "put in its place" before the block it hangs in, exit 0);
// why_new=it did; seam=none; no_claim=a nut that no way leads to on the bench.
#[test]
fn a_nut_of_a_group_goes_in_after_its_panel() {
    // The block of the example on a shelf: a roof over the socket, so both slide in together.
    let shelf = "let shelf = fuse(bx(-30.0mm, 60.0mm, -36.0mm, 36.0mm, -5.0mm, 0.0mm),
                         bx(-30.0mm, 60.0mm, 30.0mm, 36.0mm, -5.0mm, 42.0mm),
                         bx(-30.0mm, 60.0mm, -36.0mm, 36.0mm, 37.5mm, 42.0mm));
        let spot = move(cylinder(1mm, 1mm, z), 40mm, 25mm, 0mm);
        glue(provide(shelf.s, Seat { d: 1mm }, spot), provide(block.s, Seat { d: 1mm }, spot));
        return assembly(shelf, block, socket);";
    let (code, out, err) = edited(
        &workspace().join("examples/panel_mount_nut.datum"),
        &[
            ("return assembly(block, socket);", shelf),
            ("struct Panel", "struct Seat { d: Length }\nstruct Panel"),
        ],
    );
    assert_eq!(code, Some(0), "{out}\n{err}");
    let steps = steps(&out);
    let at = |what: &str| {
        steps
            .iter()
            .position(|s| s.contains(what))
            .unwrap_or_else(|| panic!("no `{what}`: {out}"))
    };
    assert!(
        at("start with `block`") < at("Put the nut `socket nut`"),
        "{out}"
    );
    assert!(
        at("Put the nut `socket nut`") < at("Mount `socket`"),
        "{out}"
    );
}

// Value: protects=a nut that no straight way brings behind its panel is turned on the way: here it
// goes in on edge through a slot and is laid flat inside, and its step lists those poses and the
// last leg; fails_when=the search for a path with turns leaves hardware out (NO-ORDER for a machine
// somebody can build), or its step says only that the nut is put in its place; why_new=no design
// had such a nut; seam=none; no_claim=how it is held there.
#[test]
fn a_nut_that_only_goes_in_on_edge_is_guided_through_its_poses() {
    let (code, out, err) = hardware("nut_through_a_slot.datum", &[]);
    assert_eq!(code, Some(0), "{out}\n{err}");
    let steps = steps(&out);
    assert_eq!(steps.len(), 3, "{steps:#?}");
    let nut = steps[1];
    assert!(
        nut.starts_with("2. Put the nut `socket nut` in its place behind `block`"),
        "{nut}"
    );
    let poses = [
        "through these poses in order",
        "-10.000000) mm at 90.000000° about (1.000000, 0.000000, 0.000000) → ",
        "-10.000000) mm at seated orientation. From the last pose it goes up (+Z) into its place.",
    ];
    for part in poses {
        assert!(nut.contains(part), "no `{part}`: {nut}");
    }
    assert!(steps[2].contains("Mount `socket`"), "{steps:#?}");
}

// Value: protects=a panel nut that slides along its panel is swept past the springs that stand:
// here its corner would go through a coil, so it goes in before the coil does; fails_when=only a
// way with a first leg counts as sideways, and the slide is taken for the way along the nut's
// axis (the nut goes in after the coil, through it); why_new=it did; seam=none; no_claim=a way in
// beside a spring that is clear of it.
#[test]
fn a_nut_goes_in_before_the_spring_beside_its_way() {
    let (code, out, err) = hardware("nut_beside_a_spring.datum", &[]);
    assert_eq!(code, Some(0), "{out}\n{err}");
    let at = |what: &str| {
        steps(&out)
            .iter()
            .position(|s| s.contains(what))
            .unwrap_or_else(|| panic!("no `{what}`: {out}"))
    };
    assert!(
        at("Put the nut `socket nut`") < at("Seat the relaxed spring #0"),
        "{out}"
    );
}

// Value: protects=the report on every hardware fixture is the same, byte for byte, under the
// pruned search and the exhaustive reference; fails_when=they judge hardware differently;
// why_new=the example comparison has few bolts; seam=`DATUM_INSERTION_EXHAUSTIVE`;
// no_claim=run time.
#[test]
fn both_searches_report_the_same_on_hardware() {
    let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/hardware");
    let mut fixtures: Vec<PathBuf> = std::fs::read_dir(dir)
        .expect("read the fixtures")
        .map(|e| e.expect("an entry").path())
        .collect();
    fixtures.sort();
    assert!(fixtures.len() >= 6, "{fixtures:?}");
    std::thread::scope(|scope| {
        for path in &fixtures {
            scope.spawn(move || {
                let run = |exhaustive: &str| {
                    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
                        .env("DATUM_GATE_CACHE", "off")
                        .env("DATUM_INSERTION_EXHAUSTIVE", exhaustive)
                        .arg("assembly")
                        .arg(path)
                        .output()
                        .expect("run datum");
                    (
                        out.status.code(),
                        String::from_utf8_lossy(&out.stdout).into_owned(),
                    )
                };
                assert_eq!(run("0"), run("1"), "{}", path.display());
            });
        }
    });
}
