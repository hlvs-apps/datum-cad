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
use std::sync::Mutex;
use std::time::{Duration, Instant};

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
fn compare_all(cases: &[PathBuf]) -> Vec<String> {
    let next = AtomicUsize::new(0);
    let failures = Mutex::new(Vec::new());
    let workers = std::thread::available_parallelism()
        .map_or(4, |n| n.get())
        .clamp(1, 12);
    std::thread::scope(|s| {
        for _ in 0..workers {
            s.spawn(|| loop {
                let i = next.fetch_add(1, Ordering::Relaxed);
                let Some(path) = cases.get(i) else { break };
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
                if !f.is_empty() {
                    failures
                        .lock()
                        .unwrap_or_else(|e| e.into_inner())
                        .push(format!("{}: {}", path.display(), f.join("; ")));
                }
            });
        }
    });
    let mut failures = failures.into_inner().unwrap_or_else(|e| e.into_inner());
    failures.sort();
    failures
}

#[test]
fn the_pruned_search_reports_exactly_what_the_exhaustive_search_reports() {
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
    let failures = compare_all(&cases);
    let _ = std::fs::remove_dir_all(&dir);
    assert!(
        failures.is_empty(),
        "the pruned search diverged from the exhaustive reference:\n{}",
        failures.join("\n")
    );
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
