//! The P2 backend geometry memo through the real CLI (plan W3 perf bullet P2, Outside
//! Voice OV7): `datum export` / `datum build -o` on the many-identical-parts fixture
//! (`crates/datum-occt/tests/fixtures/link_chain.datum`, 128 glued links) write the SAME
//! files, byte for byte, with the memo on (the default) and off (`DATUM_GEOM_MEMO=off`) —
//! and the per-part export still writes all 128 parts under the existing names (nothing
//! merged). Requires the default `occt` feature.

use std::path::{Path, PathBuf};
use std::process::Command;

fn fixture() -> String {
    format!(
        "{}/../datum-occt/tests/fixtures/link_chain.datum",
        env!("CARGO_MANIFEST_DIR")
    )
}

/// A process-unique scratch path in the system temp dir.
fn unique_tmp(stem: &str) -> PathBuf {
    use std::sync::atomic::{AtomicU64, Ordering};
    static COUNTER: AtomicU64 = AtomicU64::new(0);
    let n = COUNTER.fetch_add(1, Ordering::Relaxed);
    std::env::temp_dir().join(format!(
        "datum_cli_geom_memo_{stem}_{}_{n}",
        std::process::id()
    ))
}

/// Run `datum <args...>` with the memo on or off: (exit code, stdout, stderr).
fn run(memo: bool, args: &[&str]) -> (Option<i32>, String, String) {
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(args)
        .env("DATUM_GEOM_MEMO", if memo { "on" } else { "off" })
        // Both modes must really compute (never a gate verdict cached by another test).
        .env("DATUM_GATE_CACHE", "off")
        .output()
        .expect("run datum");
    (
        out.status.code(),
        String::from_utf8_lossy(&out.stdout).into_owned(),
        String::from_utf8_lossy(&out.stderr).into_owned(),
    )
}

/// `(file name, bytes)` of every file in `dir`, sorted by name.
fn files(dir: &Path) -> Vec<(String, Vec<u8>)> {
    let mut v: Vec<(String, Vec<u8>)> = std::fs::read_dir(dir)
        .expect("read the export dir")
        .map(|e| {
            let e = e.expect("dir entry");
            (
                e.file_name().to_string_lossy().into_owned(),
                std::fs::read(e.path()).expect("read an exported file"),
            )
        })
        .collect();
    v.sort();
    v
}

#[test]
fn export_writes_the_same_128_parts_with_and_without_the_memo() {
    let src = fixture();
    let mut outputs = Vec::new();
    for memo in [false, true] {
        let dir = unique_tmp(if memo { "on" } else { "off" });
        let (code, stdout, stderr) =
            run(memo, &["export", &src, "-o", dir.to_str().expect("utf-8")]);
        assert_eq!(
            code,
            Some(0),
            "memo {memo}: stdout:\n{stdout}\nstderr:\n{stderr}"
        );
        // The output directory is the only thing that differs between the two runs.
        let stdout = stdout.replace(dir.to_str().expect("utf-8"), "<DIR>");
        outputs.push((files(&dir), stdout, stderr));
        let _ = std::fs::remove_dir_all(&dir);
    }
    let (off, on) = (&outputs[0], &outputs[1]);
    // OV7: 128 links are 128 parts (one STEP + one STL each), under the existing names, plus
    // the deliverable's one 3MF of its printed parts (byte-compared below as well).
    assert_eq!(on.0.len(), 257);
    assert_eq!(on.0.iter().filter(|(n, _)| n.ends_with(".3mf")).count(), 1);
    for k in 0..128 {
        for ext in ["step", "stl"] {
            let name = format!("part-{k}.{ext}");
            assert!(on.0.iter().any(|(n, _)| *n == name), "{name} written");
        }
    }
    assert!(on.1.contains("part `part-127`"), "{}", on.1);
    let names = |v: &[(String, Vec<u8>)]| v.iter().map(|(n, _)| n.clone()).collect::<Vec<_>>();
    assert_eq!(names(&on.0), names(&off.0));
    for ((name, a), (_, b)) in on.0.iter().zip(off.0.iter()) {
        assert!(a == b, "{name}: the memo changed the exported bytes");
    }
    assert_eq!(on.1, off.1, "the same report");
    assert_eq!(on.2, off.2);
}

#[test]
fn build_writes_the_same_assembled_step_with_and_without_the_memo() {
    let src = fixture();
    let mut outputs = Vec::new();
    for memo in [false, true] {
        let dir = unique_tmp(if memo { "build_on" } else { "build_off" });
        std::fs::create_dir_all(&dir).expect("mk dir");
        // The same file NAME in both runs: it is pinned into the STEP header.
        let out = dir.join("chain.step");
        let (code, stdout, stderr) =
            run(memo, &["build", &src, "-o", out.to_str().expect("utf-8")]);
        assert_eq!(
            code,
            Some(0),
            "memo {memo}: stdout:\n{stdout}\nstderr:\n{stderr}"
        );
        outputs.push(std::fs::read(&out).expect("read the STEP"));
        let _ = std::fs::remove_dir_all(&dir);
    }
    assert!(outputs[0].starts_with(b"ISO-10303-21"));
    assert!(
        outputs[0] == outputs[1],
        "the memo changed the assembled STEP bytes"
    );
}
