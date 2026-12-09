//! The VERDICT CACHE of the assembly checks (`DATUM_GATE_CACHE`, `src/verdict_cache.rs`): a
//! command on an UNCHANGED design prints the stored reports of `datum assembly` (each
//! deliverable) and of the spring checks of each emitted root (`datum verify` / `datum
//! export`; stored by `datum assembly` too) instead of measuring again — stdout, stderr
//! (without profile lines) and the exit code exactly those of a fresh run, the written files
//! too; any change of the design, the source or a switch misses; a corrupt entry is a miss.
//! Requires the default `occt` feature. Each `datum` run is its own process.

use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Mutex;

fn workspace() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn tmp(stem: &str) -> PathBuf {
    let dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR"))
        .join(format!("cli_verdict_cache_{stem}_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("create the test dir");
    dir
}

/// One run: exit code, stdout, stderr WITHOUT the profile lines and the gate cache's own
/// note (the D13 cache says on stderr when it reuses its verdict), and the profile lines.
#[derive(Debug)]
struct Run {
    code: Option<i32>,
    stdout: String,
    stderr: String,
    profile: String,
}

impl Run {
    /// How many entries the verdict cache reused in this run.
    fn reused(&self) -> usize {
        self.cache_lines(" reused (key ")
    }

    /// How many entries the verdict cache stored in this run.
    fn stored(&self) -> usize {
        self.cache_lines(" stored (")
    }

    fn cache_lines(&self, what: &str) -> usize {
        self.profile
            .lines()
            .filter(|l| l.contains("] verdict cache: ") && l.contains(what))
            .count()
    }

    fn same_report(&self, other: &Run) -> bool {
        self.code == other.code && self.stdout == other.stdout && self.stderr == other.stderr
    }
}

/// `datum <args>` in the workspace with the cache at `cache` (`None`: `off`), the profile on
/// (it says what the cache did), every other knob of the environment cleared.
fn datum(args: &[&str], cache: Option<&Path>, env: &[(&str, &str)]) -> Run {
    let mut c = Command::new(env!("CARGO_BIN_EXE_datum"));
    c.args(args)
        .current_dir(workspace())
        .env("DATUM_ASSEMBLY_PROFILE", "1");
    for v in [
        "DATUM_MESH_DEBUG",
        "DATUM_INSERTION_DEBUG",
        "DATUM_JOINT_PROFILE",
        "DATUM_MOTION_PROFILE",
        "DATUM_GEOM_MEMO",
        "DATUM_MESH_COLLISION",
        "DATUM_LOWERING_MEMO",
        "DATUM_CONCURRENT_PHASES",
    ] {
        c.env_remove(v);
    }
    match cache {
        Some(dir) => c.env("DATUM_GATE_CACHE", dir),
        None => c.env("DATUM_GATE_CACHE", "off"),
    };
    for (k, v) in env {
        c.env(k, v);
    }
    let out = c.output().expect("run datum");
    let stderr = String::from_utf8_lossy(&out.stderr);
    let (profile, rest): (Vec<&str>, Vec<&str>) = stderr
        .split_inclusive('\n')
        .partition(|l| l.starts_with("[assembly-profile]"));
    Run {
        code: out.status.code(),
        stdout: String::from_utf8_lossy(&out.stdout).into_owned(),
        stderr: rest
            .into_iter()
            .filter(|l| !l.starts_with("note: gate verdict reused from cache"))
            .collect(),
        profile: profile.concat(),
    }
}

fn entries(cache: &Path) -> Vec<PathBuf> {
    let mut v: Vec<PathBuf> = std::fs::read_dir(cache)
        .map(|rd| {
            rd.filter_map(Result::ok)
                .map(|e| e.path())
                .filter(|p| p.extension().is_some_and(|x| x == "verdict"))
                .collect()
        })
        .unwrap_or_default();
    v.sort();
    v
}

/// The first line two texts differ on, for a readable failure.
fn first_difference(a: &str, b: &str) -> String {
    for (i, (x, y)) in a.lines().zip(b.lines()).enumerate() {
        if x != y {
            return format!("line {}: `{x}`\n      vs `{y}`", i + 1);
        }
    }
    format!("{} vs {} lines", a.lines().count(), b.lines().count())
}

fn assert_same(case: &str, what: &str, got: &Run, want: &Run) {
    assert!(
        got.same_report(want),
        "{case}: {what} differs from a fresh run: exit {:?} vs {:?}\nstdout: {}\nstderr: {}",
        got.code,
        want.code,
        first_difference(&got.stdout, &want.stdout),
        first_difference(&got.stderr, &want.stderr),
    );
}

/// `datum assembly` twice, `datum verify` twice on one cache: every run reports exactly what
/// a fresh run (cache off) reports. Returns (first assembly, second assembly, first verify).
fn replay_matches_fresh(case: &str, cache: &Path) -> (Run, Run, Run) {
    let fresh_assembly = datum(&["assembly", case], None, &[]);
    let fresh_verify = datum(&["verify", case], None, &[]);
    let a1 = datum(&["assembly", case], Some(cache), &[]);
    assert_same(case, "the first cached assembly", &a1, &fresh_assembly);
    let v1 = datum(&["verify", case], Some(cache), &[]);
    assert_same(case, "a verify after the assembly", &v1, &fresh_verify);
    let a2 = datum(&["assembly", case], Some(cache), &[]);
    assert_same(case, "the second assembly", &a2, &fresh_assembly);
    let v2 = datum(&["verify", case], Some(cache), &[]);
    assert_same(case, "the second verify", &v2, &fresh_verify);
    assert_eq!(v2.stored(), 0, "{case}: a second verify stores nothing new");
    (a1, a2, v1)
}

// Value: protects=a repeat `datum assembly` and a `datum verify` after it print exactly what
// a fresh run prints — stdout, stderr, exit code — while reusing the stored reports (the
// deliverables' reports, the spring checks `datum assembly` stored for each root);
// fails_when=a byte is lost or reordered in the capture, a profile line is stored, an exit
// code is stored wrong, the spring check stored by the assembly differs from the one verify
// measures, or a hit is never taken; why_new=new cache; seam=none; no_claim=the speed
#[test]
fn a_repeat_run_replays_every_report_byte_for_byte() {
    let dir = tmp("replay");
    for (n, case) in [
        // settled statics, a spring stop and a load
        "examples/spring_plunger.datum",
        // two emitted roots (`Springs in emitted pose #N`), several deliverables
        "examples/compression_spring_travel.datum",
        // a printed coil
        "examples/printed_coil_spring.datum",
        // dovetail tables
        "examples/dovetail_split_block.datum",
        // a FAIL (exit 1)
        "examples/colliding_gears.datum",
        // laser plates (`laser cutting: verified …`, its own unit)
        "examples/laser_slot_stand.datum",
    ]
    .into_iter()
    .enumerate()
    {
        let cache = dir.join(format!("cache{n}"));
        let (a1, a2, v1) = replay_matches_fresh(case, &cache);
        if case.contains("laser") {
            assert!(
                a2.profile.contains("laser plate verification reused"),
                "{case}: the laser plates are reused\n{}",
                a2.profile
            );
        }
        assert!(a1.stored() >= 1, "{case}: the assembly stores its report\n{}", a1.profile);
        assert_eq!(a1.reused(), 0, "{case}: a cold cache reuses nothing");
        assert!(a2.reused() >= 1, "{case}: the second assembly reuses\n{}", a2.profile);
        assert_eq!(a2.stored(), 0, "{case}: and stores nothing\n{}", a2.profile);
        if case.contains("spring") {
            // `datum assembly` stored the spring check of every root it checked: the verify
            // right after it measures none of them.
            assert!(v1.reused() >= 1, "{case}: verify reuses\n{}", v1.profile);
            assert_eq!(v1.stored(), 0, "{case}: verify stores nothing\n{}", v1.profile);
        }
    }
}

// Value: protects=`datum export` after `datum assembly` (the owner's flow) reuses the stored
// spring checks and writes byte-identical files with the same report; fails_when=the gate
// replays a different verdict (a refused write, or a write the fresh gate refuses) or a
// replay changes a file; why_new=new cache; seam=none; no_claim=-
#[test]
fn an_export_after_an_assembly_writes_the_same_files() {
    let dir = tmp("export");
    let cache = dir.join("cache");
    let case = "examples/spring_plunger.datum";
    let cold = dir.join("cold");
    let fresh = datum(&["export", case, "-o", cold.to_str().unwrap()], None, &[]);
    assert_eq!(fresh.code, Some(0), "{fresh:?}");
    let assembly = datum(&["assembly", case], Some(&cache), &[]);
    assert!(assembly.stored() >= 2, "{}", assembly.profile);
    let warm = dir.join("warm");
    let export = datum(&["export", case, "-o", warm.to_str().unwrap()], Some(&cache), &[]);
    assert!(export.reused() >= 1, "{}", export.profile);
    let normalize = |s: &str, d: &Path| s.replace(&d.display().to_string(), "<OUT>");
    assert_eq!(export.code, fresh.code);
    assert_eq!(normalize(&export.stdout, &warm), normalize(&fresh.stdout, &cold));
    assert_eq!(normalize(&export.stderr, &warm), normalize(&fresh.stderr, &cold));
    let files = |d: &Path| {
        let mut v: Vec<String> = std::fs::read_dir(d)
            .expect("the export directory")
            .map(|e| e.expect("entry").file_name().to_string_lossy().into_owned())
            .collect();
        v.sort();
        v
    };
    assert_eq!(files(&warm), files(&cold));
    assert!(!files(&cold).is_empty());
    for f in files(&cold) {
        assert_eq!(
            std::fs::read(cold.join(&f)).unwrap(),
            std::fs::read(warm.join(&f)).unwrap(),
            "{f}"
        );
    }
}

// Value: protects=an entry is reused only for the exact design, source and switches it was
// stored under, never under a trace switch; fails_when=a changed dimension, a changed
// comment (diagnostics render the source), a memo switched off or a debug trace replays a
// stored report; why_new=new cache; seam=none; no_claim=imported assets (as the gate cache)
#[test]
fn any_change_of_the_design_the_source_or_a_switch_misses() {
    let dir = tmp("miss");
    let cache = dir.join("cache");
    let src = std::fs::read_to_string(workspace().join("examples/spring_plunger.datum"))
        .expect("the example");
    let file = dir.join("plunger.datum");
    let path = file.to_str().unwrap().to_string();
    std::fs::write(&file, &src).unwrap();
    let first = datum(&["assembly", &path], Some(&cache), &[]);
    assert!(first.stored() >= 1);
    assert!(datum(&["assembly", &path], Some(&cache), &[]).reused() >= 1);
    // Every switch a check reads: a miss (and a fresh report, the same here).
    for (k, v) in [
        ("DATUM_GEOM_MEMO", "off"),
        ("DATUM_MESH_COLLISION", "off"),
        ("DATUM_LOWERING_MEMO", "off"),
        ("DATUM_INSERTION_EXHAUSTIVE", "1"),
    ] {
        let r = datum(&["assembly", &path], Some(&cache), &[(k, v)]);
        assert_eq!(r.reused(), 0, "{k}={v}\n{}", r.profile);
    }
    // A trace switch neither reads nor writes the cache.
    let before = entries(&cache);
    let r = datum(&["assembly", &path], Some(&cache), &[("DATUM_MESH_DEBUG", "1")]);
    assert_eq!((r.reused(), r.stored()), (0, 0), "{}", r.profile);
    assert_eq!(entries(&cache), before);
    // A source-only change (a comment: diagnostics quote the source) and a design change.
    for changed in [
        format!("// a comment\n{src}"),
        src.replacen("mm", "mm + 0.001mm", 1),
    ] {
        assert_ne!(changed, src);
        std::fs::write(&file, &changed).unwrap();
        let r = datum(&["assembly", &path], Some(&cache), &[]);
        assert_eq!(r.reused(), 0, "{}", r.profile);
    }
    // Back to the original: its own entries again.
    std::fs::write(&file, &src).unwrap();
    let r = datum(&["assembly", &path], Some(&cache), &[]);
    assert!(r.reused() >= 1, "{}", r.profile);
    assert!(r.same_report(&first));
}

// Value: protects=a truncated or corrupted entry is a miss (recomputed, the same report) and
// is replaced by a good one; fails_when=a corrupt entry replays wrong bytes or fails the
// command; why_new=new entry format with a checksum; seam=none; no_claim=-
#[test]
fn a_corrupt_entry_is_a_miss() {
    let dir = tmp("corrupt");
    let cache = dir.join("cache");
    let case = "examples/spring_plunger.datum";
    let first = datum(&["assembly", case], Some(&cache), &[]);
    let stored = entries(&cache);
    assert!(!stored.is_empty());
    for (n, damage) in ["flip", "truncate", "empty"].into_iter().enumerate() {
        for e in entries(&cache) {
            let mut bytes = std::fs::read(&e).unwrap();
            match damage {
                "flip" => {
                    let at = bytes.len() / 2 + n;
                    bytes[at] ^= 0x20;
                }
                "truncate" => bytes.truncate(bytes.len() - 7),
                _ => bytes.clear(),
            }
            std::fs::write(&e, bytes).unwrap();
        }
        let r = datum(&["assembly", case], Some(&cache), &[]);
        assert_eq!(r.reused(), 0, "{damage}: {}", r.profile);
        assert!(r.stored() >= 1, "{damage}: rewritten\n{}", r.profile);
        assert!(r.same_report(&first), "{damage}");
        let again = datum(&["assembly", case], Some(&cache), &[]);
        assert!(again.reused() >= 1, "{damage}: {}", again.profile);
        assert!(again.same_report(&first), "{damage}");
    }
}

/// Every example program and the spring fixtures (the concurrent-phases corpus).
fn corpus() -> Vec<PathBuf> {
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
    let tests = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests");
    let files = |dir: PathBuf| {
        let mut v: Vec<PathBuf> = std::fs::read_dir(&dir)
            .unwrap_or_else(|e| panic!("read {}: {e}", dir.display()))
            .map(|e| e.expect("dir entry").path())
            .filter(|p| p.extension().is_some_and(|x| x == "datum"))
            .collect();
        v.sort();
        v
    };
    for d in [
        "spring-review",
        "spring-review-p2",
        "spring-statics",
        "spring_flexure",
        "spring_review",
    ] {
        out.extend(files(tests.join("fixtures").join(d)));
    }
    out.extend(files(tests.join("fixtures")));
    out
}

// Value: protects=on every example and spring fixture, a cached `datum assembly` (stored, then
// replayed) and the `datum verify` after it (the spring checks the assembly stored) report
// exactly what fresh runs report; fails_when=the assembly stores a spring check that differs
// from what `check_roots` measures (a value the prefill assumed equal is not), or a replay
// differs; why_new=new cache; seam=none; no_claim=designs outside the corpus
#[test]
fn every_example_and_fixture_replays_exactly() {
    let cases = corpus();
    assert!(cases.len() >= 40, "the corpus looks wrong: {cases:?}");
    let dir = tmp("corpus");
    let next = AtomicUsize::new(0);
    let failures = Mutex::new(Vec::new());
    let workers = std::thread::available_parallelism()
        .map_or(4, |n| n.get())
        .clamp(1, 8);
    std::thread::scope(|s| {
        for _ in 0..workers {
            s.spawn(|| loop {
                let n = next.fetch_add(1, Ordering::Relaxed);
                let Some(case) = cases.get(n) else {
                    return;
                };
                let case = case.display().to_string();
                let cache = dir.join(format!("cache{n}"));
                if let Err(e) = std::panic::catch_unwind(|| replay_matches_fresh(&case, &cache)) {
                    let msg = e
                        .downcast_ref::<String>()
                        .cloned()
                        .or_else(|| e.downcast_ref::<&str>().map(|s| s.to_string()))
                        .unwrap_or_default();
                    failures
                        .lock()
                        .unwrap_or_else(|p| p.into_inner())
                        .push(msg);
                }
            });
        }
    });
    let failures = failures.into_inner().unwrap_or_else(|p| p.into_inner());
    assert!(failures.is_empty(), "{}", failures.join("\n\n"));
}
