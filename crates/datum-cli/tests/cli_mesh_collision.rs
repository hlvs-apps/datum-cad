//! The MESH collision (`datum_core::collide`) through the real CLI: `datum assembly` prints
//! the same report, byte for byte, and exits with the same code with the sweeps judged on
//! collision meshes (the default) and with every sample measured by the kernel boolean
//! (`DATUM_MESH_COLLISION=off`) — on every example, every W5 joint golden and the mechanism
//! designs (a link on a printed shoulder screw, the same with a thread too long for its blind
//! hole, a four-bar linkage swept over its range, free and with a post it runs into). The
//! meshes can only disagree with the kernel within their measured deviation, below any
//! clearance these designs use, so the reports must be identical. Requires the default
//! `occt` feature. Each `datum` run is its own process, so the runs are parallelized.

use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Mutex;

fn workspace() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}

/// Every example program: each `.datum` file (recursively) and each module directory,
/// skipping the `vendor/` asset folder (as the golden snapshot's case list) and the examples
/// [`KERNEL_ONLY_TOO_HEAVY`] names.
/// Examples whose kernel-only run (`DATUM_MESH_COLLISION=off`) is too heavy for this test:
/// `path_rail_drive` sweeps a carriage, a pinion and their run-off past a swept track with a
/// rack of a few dozen teeth — about 11 000 CPU seconds without the meshes (650 s wall on 16
/// cores, release), 25 s with them. The meshes' verdicts on it are pinned by
/// `cli_path_rail.rs` instead.
const KERNEL_ONLY_TOO_HEAVY: [&str; 1] = ["path_rail_drive.datum"];

fn example_programs() -> Vec<PathBuf> {
    fn walk(dir: &Path, out: &mut Vec<PathBuf>) {
        let mut entries: Vec<PathBuf> = std::fs::read_dir(dir)
            .expect("read examples/")
            .map(|e| e.expect("dir entry").path())
            .collect();
        entries.sort();
        for p in entries {
            let name = p.file_name().and_then(|n| n.to_str()).unwrap_or("");
            if name.starts_with("_p5p3_probe_") || KERNEL_ONLY_TOO_HEAVY.contains(&name) {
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

/// Every W5 joint golden (positive and negative): snap, keyed and locked joints, whose
/// insertion order sweeps the carved interference and the keyed turn.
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

/// A process-unique scratch directory in the system temp dir.
fn scratch() -> PathBuf {
    static N: AtomicUsize = AtomicUsize::new(0);
    let dir = std::env::temp_dir().join(format!(
        "datum_cli_mesh_collision_{}_{}",
        std::process::id(),
        N.fetch_add(1, Ordering::Relaxed)
    ));
    std::fs::create_dir_all(&dir).expect("scratch dir");
    dir
}

/// The mechanism designs, written to `dir`.
fn mechanism_fixtures(dir: &Path) -> Vec<PathBuf> {
    let cases = [
        ("pivot", pivot_demo("5mm")),
        ("blind", pivot_demo("10mm")),
        ("fourbar_clear", FOURBAR.replace(", POST", "")),
        (
            "fourbar_post",
            FOURBAR.replace("POST", "move(box(4mm, 4mm, 12mm), -27mm, 16mm, 0mm)"),
        ),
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

/// `datum assembly <path>` with the meshes on or off: (exit code, stdout, stderr).
fn assemble(path: &Path, meshes: bool) -> (Option<i32>, String, String) {
    let mut c = Command::new(env!("CARGO_BIN_EXE_datum"));
    c.arg("assembly").arg(path).current_dir(workspace());
    // Both modes must really run (never a gate verdict cached by another test).
    c.env("DATUM_GATE_CACHE", "off");
    c.env_remove("DATUM_ASSEMBLY_PROFILE");
    c.env_remove("DATUM_MESH_DEBUG");
    c.env("DATUM_MESH_COLLISION", if meshes { "on" } else { "off" });
    let out = c.output().expect("run datum assembly");
    (
        out.status.code(),
        String::from_utf8_lossy(&out.stdout).into_owned(),
        String::from_utf8_lossy(&out.stderr).into_owned(),
    )
}

/// `datum assembly <path>` with `DATUM_ASSEMBLY_PROFILE=1`: the counts of the LAST
/// `mesh judge:` line on stderr (the process totals) as `(meshes, apart, touch)`, and the
/// line itself.
fn judge_counts(path: &Path, meshes: bool) -> ((u64, u64, u64), String) {
    let mut c = Command::new(env!("CARGO_BIN_EXE_datum"));
    c.arg("assembly").arg(path).current_dir(workspace());
    c.env("DATUM_GATE_CACHE", "off");
    c.env("DATUM_ASSEMBLY_PROFILE", "1");
    c.env_remove("DATUM_MESH_DEBUG");
    c.env("DATUM_MESH_COLLISION", if meshes { "on" } else { "off" });
    let out = c.output().expect("run datum assembly");
    let stderr = String::from_utf8_lossy(&out.stderr).into_owned();
    let line = stderr
        .lines()
        .rfind(|l| l.contains("mesh judge:"))
        .unwrap_or_else(|| panic!("no `mesh judge:` line with DATUM_ASSEMBLY_PROFILE=1:\n{stderr}"))
        .to_string();
    // "mesh judge: A apart, T touch, … ; K kernel sweeps; M meshes, …"
    let count = |label: &str| -> u64 {
        let words: Vec<&str> = line.split([',', ';', ':']).collect();
        words
            .iter()
            .find_map(|w| {
                let w = w.trim();
                w.strip_suffix(label).and_then(|n| n.trim().parse().ok())
            })
            .unwrap_or_else(|| panic!("no `{label}` count in `{line}`"))
    };
    ((count(" meshes"), count(" apart"), count(" touch")), line)
}

// Value: protects=the parity test compares a run that really judges on meshes; fails_when=no part is meshed (or no pose is decided on the meshes) in the default mode, so both runs measure every sample with the kernel; why_new=the parity test passes whether or not a mesh is ever built; seam=none; no_claim=does not check the verdicts' correctness (the parity test does)
#[test]
fn the_mesh_judge_really_runs_in_the_default_mode() {
    let dir = scratch();
    let fixtures = mechanism_fixtures(&dir);
    let pivot = fixtures
        .iter()
        .find(|p| p.file_stem().is_some_and(|s| s == "pivot"))
        .expect("the pivot fixture");
    let ((meshes, apart, touch), line) = judge_counts(pivot, true);
    assert!(meshes > 0, "no part was meshed: {line}");
    assert!(
        apart > 0 && touch > 0,
        "no pose was decided on the meshes: {line}"
    );
    // Switched off, nothing is meshed: the parity test's two runs differ.
    let ((meshes, apart, touch), line) = judge_counts(pivot, false);
    assert_eq!((meshes, apart, touch), (0, 0, 0), "{line}");
    let _ = std::fs::remove_dir_all(&dir);
}

/// The first line two texts differ on, for a readable failure.
fn first_difference(a: &str, b: &str) -> String {
    for (i, (x, y)) in a.lines().zip(b.lines()).enumerate() {
        if x != y {
            return format!("line {}: meshes `{x}`\n          kernel `{y}`", i + 1);
        }
    }
    format!("{} vs {} lines", a.lines().count(), b.lines().count())
}

#[test]
fn the_mesh_collision_reports_exactly_what_the_kernel_reports() {
    let dir = scratch();
    let mut cases = example_programs();
    assert!(cases.len() >= 20, "the example list looks wrong: {cases:?}");
    let goldens = w5_goldens();
    assert!(
        goldens.len() >= 3,
        "the W5 goldens are missing: {goldens:?}"
    );
    cases.extend(goldens);
    cases.extend(mechanism_fixtures(&dir));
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
                let (mc, mo, me) = assemble(path, true);
                let (kc, ko, ke) = assemble(path, false);
                let mut f = Vec::new();
                if mc != kc {
                    f.push(format!("exit code {mc:?} vs {kc:?}"));
                }
                if mo != ko {
                    f.push(format!("stdout differs: {}", first_difference(&mo, &ko)));
                }
                if me != ke {
                    f.push(format!("stderr differs: {}", first_difference(&me, &ke)));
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
    let _ = std::fs::remove_dir_all(&dir);
    let mut failures = failures.into_inner().unwrap_or_else(|e| e.into_inner());
    failures.sort();
    assert!(
        failures.is_empty(),
        "the mesh collision diverged from the kernel:\n{}",
        failures.join("\n")
    );
}
