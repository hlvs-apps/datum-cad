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
        "DATUM_ASSEMBLY_LANES",
        "DATUM_SHARED_MESHES",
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
        assert!(
            a1.stored() >= 1,
            "{case}: the assembly stores its report\n{}",
            a1.profile
        );
        assert_eq!(a1.reused(), 0, "{case}: a cold cache reuses nothing");
        assert!(
            a2.reused() >= 1,
            "{case}: the second assembly reuses\n{}",
            a2.profile
        );
        assert_eq!(a2.stored(), 0, "{case}: and stores nothing\n{}", a2.profile);
        if case.contains("spring") {
            // `datum assembly` stored the spring check of every root it checked: the verify
            // right after it measures none of them.
            assert!(v1.reused() >= 1, "{case}: verify reuses\n{}", v1.profile);
            assert_eq!(
                v1.stored(),
                0,
                "{case}: verify stores nothing\n{}",
                v1.profile
            );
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
    let export = datum(
        &["export", case, "-o", warm.to_str().unwrap()],
        Some(&cache),
        &[],
    );
    assert!(export.reused() >= 1, "{}", export.profile);
    let normalize = |s: &str, d: &Path| s.replace(&d.display().to_string(), "<OUT>");
    assert_eq!(export.code, fresh.code);
    assert_eq!(
        normalize(&export.stdout, &warm),
        normalize(&fresh.stdout, &cold)
    );
    assert_eq!(
        normalize(&export.stderr, &warm),
        normalize(&fresh.stderr, &cold)
    );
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
    let r = datum(
        &["assembly", &path],
        Some(&cache),
        &[("DATUM_MESH_DEBUG", "1")],
    );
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

/// `datum <args>` through `sh` with stdout and stderr on ONE pipe (`2>&1`, as a terminal or an
/// agent's shell shows them), pinned to one CPU when `taskset` exists (the readers of a
/// capture and the program then compete for it), with the cache at `cache` (`None`: `off`),
/// profile off: (exit code, the combined output without the gate cache's own note).
#[cfg(unix)]
fn datum_merged(
    args: &[&str],
    cache: Option<&Path>,
    env: &[(&str, &str)],
) -> (Option<i32>, String) {
    let pin = Path::new("/usr/bin/taskset").is_file() || Path::new("/bin/taskset").is_file();
    let script = if pin {
        "exec taskset -c 0 \"$0\" \"$@\" 2>&1"
    } else {
        "exec \"$0\" \"$@\" 2>&1"
    };
    let mut c = Command::new("sh");
    c.arg("-c")
        .arg(script)
        .arg(env!("CARGO_BIN_EXE_datum"))
        .args(args)
        .current_dir(workspace())
        .env_remove("DATUM_ASSEMBLY_PROFILE")
        .env_remove("DATUM_EXPORT_PROFILE")
        .env_remove("DATUM_CONCURRENT_PHASES");
    match cache {
        Some(dir) => c.env("DATUM_GATE_CACHE", dir),
        None => c.env("DATUM_GATE_CACHE", "off"),
    };
    for (k, v) in env {
        c.env(k, v);
    }
    let out = c.output().expect("run datum through sh");
    assert!(out.stderr.is_empty(), "everything went to the one pipe");
    let text: String = String::from_utf8_lossy(&out.stdout)
        .split_inclusive('\n')
        .filter(|l| !l.starts_with("note: gate verdict reused from cache"))
        .collect();
    (out.status.code(), text)
}

// Value: protects=with stdout and stderr on ONE destination (`2>&1`, a terminal) the combined
// output of a first (recording) run and of a replay is exactly a cache-off run's — every
// stderr line where the program wrote it, however the threads are scheduled — and a `datum
// verify` after the assembly replays the spring checks stored silently in that mode;
// fails_when=the two streams are recorded on separate pipes (their readers then reorder an
// `error:` line against the report lines it sums up, and the replay freezes that order);
// why_new=merged-stream capture; seam=none; no_claim=two different terminals
#[cfg(unix)]
#[test]
fn one_destination_keeps_the_program_write_order_cold_and_warm() {
    let dir = tmp("merged");
    for (n, case) in [
        // `error: … loose …` after the `NO-ORDER:` line it sums up
        "examples/loose_bracket.datum",
        // a settled spring report, a silent spring-root entry stored by the assembly
        "examples/spring_plunger.datum",
    ]
    .into_iter()
    .enumerate()
    {
        let fresh = datum_merged(&["assembly", case], None, &[]);
        let fresh_verify = datum_merged(&["verify", case], None, &[]);
        // Several runs at once, each with its own cache: cold (recording), then warm.
        let runs = 6;
        let caches: Vec<PathBuf> = (0..runs)
            .map(|i| dir.join(format!("cache{n}-{i}")))
            .collect();
        for phase in ["a cold", "a warm"] {
            let outs: Vec<(Option<i32>, String)> = std::thread::scope(|s| {
                let handles: Vec<_> = caches
                    .iter()
                    .map(|c| s.spawn(move || datum_merged(&["assembly", case], Some(c), &[])))
                    .collect();
                handles
                    .into_iter()
                    .map(|h| h.join().expect("a run"))
                    .collect()
            });
            for (i, out) in outs.iter().enumerate() {
                assert_eq!(out.0, fresh.0, "{case}: {phase} run {i}: exit code");
                assert!(
                    out.1 == fresh.1,
                    "{case}: {phase} run {i} differs from the cache-off run: {}",
                    first_difference(&out.1, &fresh.1)
                );
            }
        }
        assert!(
            !entries(&caches[0]).is_empty(),
            "{case}: merged output is stored"
        );
        // The warm runs replayed (the profile, merged into the output, says so: a replay
        // needs no capture).
        let (_, profiled) = datum_merged(
            &["assembly", case],
            Some(&caches[0]),
            &[("DATUM_ASSEMBLY_PROFILE", "1")],
        );
        assert!(
            profiled.contains("] verdict cache: assembly `") && profiled.contains(" reused (key "),
            "{case}: the assembly is reused\n{profiled}"
        );
        let verify = datum_merged(&["verify", case], Some(&caches[0]), &[]);
        assert_eq!(verify.0, fresh_verify.0, "{case}: verify exit code");
        assert!(
            verify.1 == fresh_verify.1,
            "{case}: a verify after the assembly differs: {}",
            first_difference(&verify.1, &fresh_verify.1)
        );
        if case.contains("spring") {
            let (_, profiled) = datum_merged(
                &["verify", case],
                Some(&caches[1]),
                &[("DATUM_ASSEMBLY_PROFILE", "1")],
            );
            assert!(
                profiled.contains("spring checks of emitted root #1 reused"),
                "{case}: the spring checks the assembly stored are reused\n{profiled}"
            );
        }
    }
}

// Value: protects=a report stored while profiling (its profile lines shown, never stored)
// replays without them when the profile is off — exactly a fresh unprofiled run;
// fails_when=a profile line, or a byte next to one, is stored; why_new=review: no test
// stored with the profile on and replayed with it off; seam=none; no_claim=-
#[cfg(unix)]
#[test]
fn a_report_stored_while_profiling_replays_exactly_without_the_profile() {
    let dir = tmp("profile");
    let cache = dir.join("cache");
    let case = "examples/compression_spring_travel.datum";
    let plain = |cache: Option<&Path>| {
        let mut c = Command::new(env!("CARGO_BIN_EXE_datum"));
        c.args(["assembly", case])
            .current_dir(workspace())
            .env_remove("DATUM_ASSEMBLY_PROFILE")
            .env(
                "DATUM_GATE_CACHE",
                cache.map_or("off".into(), |c| c.display().to_string()),
            );
        c.output().expect("run datum")
    };
    let fresh = plain(None);
    let stored = datum(&["assembly", case], Some(&cache), &[]);
    assert!(stored.stored() >= 1, "{}", stored.profile);
    let entries = entries(&cache);
    // A hit refreshes an entry's modification time; a miss could not store (the directory
    // is read-only): the times say the unprofiled run replayed.
    let old = std::time::SystemTime::UNIX_EPOCH + std::time::Duration::from_secs(1_000_000_000);
    for e in &entries {
        std::fs::File::options()
            .write(true)
            .open(e)
            .and_then(|f| f.set_modified(old))
            .expect("age the entry");
    }
    use std::os::unix::fs::PermissionsExt;
    let mode = |m: u32| std::fs::Permissions::from_mode(m);
    std::fs::set_permissions(&cache, mode(0o555)).expect("read-only cache");
    let replayed = plain(Some(&cache));
    std::fs::set_permissions(&cache, mode(0o755)).expect("writable cache");
    let refreshed = entries
        .iter()
        .filter(|e| {
            std::fs::metadata(e)
                .and_then(|m| m.modified())
                .expect("mtime")
                > old
        })
        .count();
    assert!(
        refreshed >= 1,
        "the unprofiled run reused the stored report"
    );
    assert_eq!(replayed.status.code(), fresh.status.code());
    assert_eq!(
        String::from_utf8_lossy(&replayed.stdout),
        String::from_utf8_lossy(&fresh.stdout)
    );
    let stderr: String = String::from_utf8_lossy(&replayed.stderr)
        .split_inclusive('\n')
        .filter(|l| !l.starts_with("note: gate verdict reused from cache"))
        .collect();
    assert_eq!(stderr, String::from_utf8_lossy(&fresh.stderr));
    assert!(!stderr.contains("-profile]"), "{stderr}");
}

// Value: protects=a capture that cannot start (no descriptor left: `ulimit -n`) never
// changes the output and never poisons an entry — a silent unit (the spring checks the
// assembly stores) is then skipped, not run printing; fails_when=the silent unit runs
// uncaptured inside the assembly's capture (its report printed twice, and stored twice for
// every later run); why_new=review: reproduced with ulimit -n 10..14; seam=none;
// no_claim=thread-spawn failures (the same path)
#[cfg(unix)]
#[test]
fn a_capture_that_cannot_start_never_changes_or_poisons_the_output() {
    let dir = tmp("ulimit");
    let case = "examples/spring_plunger.datum";
    let fresh = datum(&["assembly", case], None, &[]);
    let mut skipped = 0;
    for n in 6..=20 {
        let cache = dir.join(format!("cache{n}"));
        let mut c = Command::new("sh");
        c.arg("-c")
            .arg(format!("ulimit -n {n} && exec \"$0\" \"$@\""))
            .arg(env!("CARGO_BIN_EXE_datum"))
            .args(["assembly", case])
            .current_dir(workspace())
            .env("DATUM_ASSEMBLY_PROFILE", "1")
            .env("DATUM_GATE_CACHE", &cache);
        let out = c.output().expect("run datum under a descriptor limit");
        let stderr = String::from_utf8_lossy(&out.stderr);
        if out.status.code() == fresh.code {
            assert_eq!(
                String::from_utf8_lossy(&out.stdout),
                fresh.stdout,
                "ulimit -n {n}: the limited run's report"
            );
            let verdicts: String = stderr
                .split_inclusive('\n')
                .filter(|l| !l.starts_with("[assembly-profile]"))
                .filter(|l| !l.starts_with("note: gate verdict reused from cache"))
                .collect();
            assert_eq!(
                verdicts, fresh.stderr,
                "ulimit -n {n}: the limited run's stderr"
            );
        }
        if stderr.contains("not recorded: its output could not be captured") {
            skipped += 1;
        }
        // Whatever the limited run stored, a normal run reports what a fresh one does.
        let after = datum(&["assembly", case], Some(&cache), &[]);
        assert_same(case, &format!("a run after ulimit -n {n}"), &after, &fresh);
    }
    assert!(skipped >= 1, "some limit made the silent capture fail");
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
                    failures.lock().unwrap_or_else(|p| p.into_inner()).push(msg);
                }
            });
        }
    });
    let failures = failures.into_inner().unwrap_or_else(|p| p.into_inner());
    assert!(failures.is_empty(), "{}", failures.join("\n\n"));
}
