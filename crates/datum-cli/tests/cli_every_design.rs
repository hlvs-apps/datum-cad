//! ONE comparison over every design: the examples, the W5 joint goldens, the fixtures and the
//! designs `designs/mod.rs` writes. `datum assembly` prints the same report — stdout, stderr
//! and exit code, byte for byte — whichever way it comes by it:
//!
//! - with every shortcut off ([`SHORTCUTS`]): nothing read from a cache, the checks one after the
//!   other on the main thread, each backend building its own collision meshes, the exhaustive
//!   insertion-order search, every sample of a sweep measured by the kernel. This is the
//!   REFERENCE;
//! - by default, every check lane running, while it fills a verdict cache;
//! - replayed from that cache; and `datum verify` after it reports what a `datum verify` that
//!   measures reports;
//! - with two lanes, with one, and in sequence with shared meshes (not the fixtures and the written
//!   designs that are there for the searches and the meshes).
//!
//! Each of these is computed once per design. The runs that only spread the checks differently
//! take the GATE VERDICT (the joint proofs and jointed orders, `src/gate_cache.rs`) from the
//! default run: it is settled before the first lane starts. They never see its verdict cache
//! entry, which would replay the whole report.
//!
//! One reference stands for five switches, so a difference does not say whose it is: only then
//! each switch runs alone and the failure names those that change the report ([`blame`]).
//! Requires the default `occt` feature. Each `datum` run is its own process.

use std::path::{Path, PathBuf};
use std::process::Command;

#[macro_use]
mod in_parts;
mod designs;

/// A shortcut `datum assembly` takes by default.
struct Shortcut {
    /// The switch that turns it off.
    off: (&'static str, &'static str),
    /// Designs whose reference has it on, by file name: too slow for this file without it, or
    /// beyond what the way without it can find.
    kept_for: &'static [&'static str],
}

const SHORTCUTS: [Shortcut; 5] = [
    // Shapes and pair measurements an earlier run left in the persistent geometry cache.
    Shortcut {
        off: ("DATUM_GEOM_CACHE", "off"),
        kept_for: &[],
    },
    Shortcut {
        off: ("DATUM_CONCURRENT_PHASES", "off"),
        kept_for: &[],
    },
    Shortcut {
        off: ("DATUM_SHARED_MESHES", "off"),
        kept_for: &[],
    },
    // `path_rail_drive` takes too long without the next two: the exhaustive search about 1 000 CPU
    // seconds on one thread, its sweeps past a rack of a few dozen teeth without the meshes about
    // 11 000 (650 s wall on 16 cores, release) instead of 25.
    // `designs::path_rail_clear` / `path_rail_barred` have the same joints on a short track; what
    // the example itself reports is pinned by `cli_path_rail.rs`.
    // The exhaustive search takes a part out along straight ways only: where one comes in round a
    // corner it finds no order (`under_the_roof`) or one with more moves (`under_the_board`). That
    // the ways round the corner are clear is measured in `cli_mounting_steps.rs`.
    Shortcut {
        off: ("DATUM_INSERTION_EXHAUSTIVE", "1"),
        kept_for: &[
            "path_rail_drive.datum",
            "under_the_roof.datum",
            "under_the_board.datum",
        ],
    },
    // A distance the kernel measures counts for more of the work the search for a path with turns
    // may do than one between meshes: with those alone it ends before it is through `zigzag`.
    Shortcut {
        off: ("DATUM_MESH_COLLISION", "off"),
        kept_for: &["path_rail_drive.datum", "zigzag.datum"],
    },
];

/// The designs left out. The fixture `chain_bend` takes ten minutes here: `bolted_chain`,
/// `threaded_chain` and the example `stand_in_chain` are rides too, and `cli_ride.rs` simulates
/// this one. The example `gripper` takes minutes per run: `path_rail_drive` moves a rack
/// past a pinion, too, and `cli_path_rail.rs` runs the gripper once.
const LEFT_OUT: [&str; 2] = ["chain_bend", "gripper.datum"];

/// Every check lane, whatever memory is free: the default run.
const LANES: (&str, &str) = ("DATUM_ASSEMBLY_LANES", "3");

/// One `datum` run.
struct Run {
    code: Option<i32>,
    stdout: String,
    /// Without the profile lines and the gate cache's notes that it reused a verdict.
    stderr: String,
    /// What the verdict cache said it did.
    cache: Vec<String>,
    gate_reused: bool,
}

/// `datum <command> <design>` with the cache at `cache` (`None`: off) and the switches `env`,
/// every other knob of the environment cleared.
fn datum(command: &str, design: &Path, cache: Option<&Path>, env: &[(&str, &str)]) -> Run {
    let mut c = Command::new(env!("CARGO_BIN_EXE_datum"));
    c.arg(command).arg(design).current_dir(designs::workspace());
    for (name, _) in std::env::vars_os() {
        let known = name.to_string_lossy();
        if known.starts_with("DATUM_") && !known.starts_with("DATUM_GEOM_CACHE") {
            c.env_remove(&name);
        }
    }
    match cache {
        // The profile says what the cache did.
        Some(dir) => c
            .env("DATUM_GATE_CACHE", dir)
            .env("DATUM_ASSEMBLY_PROFILE", "1"),
        None => c.env("DATUM_GATE_CACHE", "off"),
    };
    c.envs(env.iter().copied());
    let out = c.output().expect("run datum");
    let mut run = Run {
        code: out.status.code(),
        stdout: String::from_utf8_lossy(&out.stdout).into_owned(),
        stderr: String::new(),
        cache: Vec::new(),
        gate_reused: false,
    };
    for line in String::from_utf8_lossy(&out.stderr).split_inclusive('\n') {
        if let Some(did) = line.strip_prefix("[assembly-profile] verdict cache: ") {
            run.cache.push(did.trim_end().to_string());
        } else if line.starts_with("note: gate verdict reused from cache") {
            run.gate_reused = true;
        } else if line.starts_with("note: motion verdict reused from cache") {
            // (`datum verify` asks for the circulation of a ride that is threaded.)
        } else if cache.is_none() || !line.starts_with("[assembly-profile]") {
            run.stderr.push_str(line);
        }
    }
    run
}

impl Run {
    /// The reports the verdict cache `did` ("stored" / "reused") in this run, each with its key.
    fn units(&self, did: &str) -> Vec<(&str, &str)> {
        let done = self.cache.iter().filter_map(|line| {
            let (unit, rest) = line.split_once(&format!(" {did} ("))?;
            Some((unit, rest.split_once("key ")?.1.trim_end_matches(')')))
        });
        done.collect()
    }

    /// What differs from the report `want`, `how` this one came about.
    fn differences(&self, how: &str, want: &Run) -> Vec<String> {
        let mut out = Vec::new();
        if self.code != want.code {
            out.push(format!(
                "{how}: exit code {:?}, not {:?}",
                self.code, want.code
            ));
        }
        for (stream, a, b) in [
            ("stdout", &self.stdout, &want.stdout),
            ("stderr", &self.stderr, &want.stderr),
        ] {
            if a != b {
                out.push(format!("{how}: {stream}: {}", first_difference(a, b)));
            }
        }
        out
    }
}

/// The first line two texts differ on.
fn first_difference(a: &str, b: &str) -> String {
    for (i, (x, y)) in a.lines().zip(b.lines()).enumerate() {
        if x != y {
            return format!("line {}: `{x}`\n          not `{y}`", i + 1);
        }
    }
    format!("{} lines, not {}", a.lines().count(), b.lines().count())
}

/// Why the report `default` of `design` is not the reference's: whether recording it changed it,
/// and each switch of `off` that changes it when it alone is thrown.
fn blame(design: &Path, off: &[(&str, &str)], default: &Run) -> Vec<String> {
    let plain = datum("assembly", design, None, &[LANES]);
    let mut out = default.differences("only recorded in the verdict cache", &plain);
    for &switch in off {
        let alone = datum("assembly", design, None, &[LANES, switch]);
        out.extend(alone.differences(&format!("{}={} alone", switch.0, switch.1), &plain));
    }
    if out.is_empty() {
        out.push(format!(
            "no switch alone changes it, only together: {off:?}"
        ));
    }
    out
}

/// The gate verdict stored in `cache`, if the design has joints: its file name and content.
fn gate_verdict(cache: &Path) -> Option<(PathBuf, Vec<u8>)> {
    let entries = std::fs::read_dir(cache).ok()?;
    let mut entries: Vec<PathBuf> = entries.map(|e| e.expect("an entry").path()).collect();
    entries.retain(|p| p.extension().is_some_and(|x| x == "json"));
    let mut found = entries.into_iter().filter_map(|p| {
        let bytes = std::fs::read(&p).expect("read the entry");
        let entry: serde_json::Value = serde_json::from_slice(&bytes).expect("a JSON entry");
        // (A ride's motion verdict is stored beside it: a check of the report, not of the gate.)
        entry["motion"].is_null().then_some((p, bytes))
    });
    let one = found.next();
    assert!(found.next().is_none(), "one gate verdict per design");
    one
}

// Value: protects=the report of a design does not depend on how `datum assembly` came by it: (1)
// the independent checks on their own threads and backends — all lanes or fewer — sharing their
// collision meshes; (2) the insertion-order search pruned; (3) the sweeps judged on collision
// meshes; (4) the shapes and pair measurements of an earlier run read from the geometry cache; (5)
// the report replayed from the verdict cache, and the `datum verify` after it, which reuses the
// spring checks the assembly stored; fails_when=(1) a check reads state another check left on the
// shared backend (a memo that is not exact, a handle numbering that reaches a verdict), a job's
// result is printed out of order or lost, a lane count reaches a verdict, or a shared mesh is not
// the mesh its backend would build; (2) the pruning skips a sample that decides an order; (3) a
// mesh disagrees with the kernel by more than its measured deviation; (4) an entry holds another
// shape than its key names; (5) a byte is lost in the capture, an entry holds another exit code,
// the replay computes again, or the assembly stores a spring check that differs from the one `datum
// verify` measures; why_new=one reference for what four tests compared, each with runs of its own;
// seam=none; no_claim=designs outside the list; the speed; two shortcuts wrong in ways that cancel
// out in every report (then the default report is right).
check_in_parts!(every_design_reports_the_same_every_way, the_same_every_way);

fn the_same_every_way(part: usize, parts: usize) {
    let dir = designs::scratch("every_design");
    let kept = |design: &PathBuf| !LEFT_OUT.iter().any(|left| design.ends_with(left));
    let mut cases = in_parts::examples();
    cases.retain(kept);
    cases.extend(designs::w5_goldens());
    let (searched, fixtures): (Vec<PathBuf>, Vec<PathBuf>) = designs::fixtures()
        .into_iter()
        .filter(kept)
        .partition(|f| designs::is_for_the_search(f));
    cases.extend(fixtures);
    let spread = cases.len();
    cases.extend(searched);
    for n in [4, 8, 16] {
        cases.push(designs::link_fixture(&dir, n, false));
        cases.push(designs::link_fixture(&dir, n, true));
    }
    cases.extend(designs::joint_fixtures(&dir));
    let (frames, corners) = designs::glue_order_fixtures(&dir);
    cases.extend(frames);
    cases.extend(corners);
    cases.extend(designs::shim_fixtures(&dir));
    cases.extend(designs::mechanism_fixtures(&dir));
    in_parts::check_part("every way", &cases, part, parts, |n, design| {
        compare(design, &dir.join(format!("case{n}")), n < spread)
    });
    let _ = std::fs::remove_dir_all(&dir);
}

/// Every way to come by the report of `design`, with `dir` for the caches; `spread` adds the ways
/// to spread the checks between all lanes and the reference's one after the other.
fn compare(design: &Path, dir: &Path, spread: bool) -> Vec<String> {
    let name = design.file_name().and_then(|n| n.to_str()).unwrap_or("");
    let off = SHORTCUTS.iter().filter(|s| !s.kept_for.contains(&name));
    let off: Vec<(&str, &str)> = off.map(|s| s.off).collect();
    std::thread::scope(|scope| {
        let reference = scope.spawn(|| datum("assembly", design, None, &off));
        let cache = dir.join("default");
        let default = datum("assembly", design, Some(&cache), &[LANES]);
        let gate = gate_verdict(&cache);
        let mut out = the_cache_replays(design, &cache, &default);
        let spreads = [
            ("two lanes", ("DATUM_ASSEMBLY_LANES", "2")),
            ("one lane", ("DATUM_ASSEMBLY_LANES", "1")),
            ("in sequence", ("DATUM_CONCURRENT_PHASES", "off")),
        ];
        for (how, env) in spreads.into_iter().filter(|_| spread) {
            let cache = cache_with(dir.join(how), gate.as_ref());
            let run = datum("assembly", design, Some(&cache), &[env]);
            out.extend(run.differences(how, &default));
            if run.gate_reused != gate.is_some() {
                out.push(format!("{how}: the gate verdict was not reused"));
            }
        }
        let reference = reference.join().expect("the reference run");
        let differs = default.differences("the default run against the reference", &reference);
        if !differs.is_empty() {
            out.extend(differs);
            out.extend(blame(design, &off, &default));
        }
        out
    })
}

/// A cache at `dir` that holds the gate verdict `gate` and nothing else.
fn cache_with(dir: PathBuf, gate: Option<&(PathBuf, Vec<u8>)>) -> PathBuf {
    std::fs::create_dir_all(&dir).expect("a cache directory");
    if let Some((file, bytes)) = gate {
        let file = file.file_name().expect("a file");
        std::fs::write(dir.join(file), bytes).expect("write the gate verdict");
    }
    dir
}

/// A second `datum assembly` on `cache`, which the run `default` filled, and `datum verify` on it
/// report what the runs that measure report, from the stored reports.
fn the_cache_replays(design: &Path, cache: &Path, default: &Run) -> Vec<String> {
    let replay = datum("assembly", design, Some(cache), &[]);
    let mut out = replay.differences("the replay", default);
    let stored = default.units("stored");
    if default.stdout.contains("Assembly instructions:")
        && !stored.iter().any(|(unit, _)| unit.starts_with("assembly "))
    {
        out.push(format!("the report was not stored: {:?}", default.cache));
    }
    let reused = replay.units("reused");
    for unit in stored {
        // (The spring checks are stored for `datum verify`.)
        if !unit.0.starts_with("spring checks ") && !reused.contains(&unit) {
            out.push(format!("the replay computed {} again", unit.0));
        }
    }
    if !replay.units("stored").is_empty() {
        out.push(format!("the replay stored {:?}", replay.units("stored")));
    }
    // Everything measured by `datum verify` itself.
    let measured = datum("verify", design, None, &[]);
    for how in ["a verify after the assembly", "a second verify"] {
        let verify = datum("verify", design, Some(cache), &[]);
        out.extend(verify.differences(how, &measured));
        if how == "a second verify" && !verify.units("stored").is_empty() {
            out.push(format!("{how} stored {:?}", verify.units("stored")));
        }
    }
    out
}
