//! The pre-write gate's VERDICT CACHE (`DATUM_GATE_CACHE`, `src/gate_cache.rs`): a command
//! on an unchanged design reuses the joint proofs + insertion orders a previous command
//! computed (`note: gate verdict reused from cache (key …)` on stderr), with the same
//! reports and the same write decision; anything that could change the verdict misses.

use std::path::{Path, PathBuf};
use std::process::Command;

fn tmp(stem: &str) -> PathBuf {
    let dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR"))
        .join(format!("cli_gate_cache_{stem}_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("create the test dir");
    dir
}

/// `datum <args>` with the gate cache at `cache` (`None`: `off`).
fn run(args: &[&str], cache: Option<&Path>) -> (Option<i32>, String, String) {
    let mut c = Command::new(env!("CARGO_BIN_EXE_datum"));
    c.args(args).env("NO_COLOR", "1");
    match cache {
        Some(dir) => c.env("DATUM_GATE_CACHE", dir),
        None => c.env("DATUM_GATE_CACHE", "off"),
    };
    let out = c.output().expect("run datum");
    (
        out.status.code(),
        String::from_utf8_lossy(&out.stdout).into_owned(),
        String::from_utf8_lossy(&out.stderr).into_owned(),
    )
}

const NOTE: &str = "note: gate verdict reused from cache (key ";

/// A cup + a hanging ball joined by a retained snap ball joint (proven in seconds);
/// `cut_open` removes the socket's hooks — the retention proof then FAILs.
fn pair(width: &str, cut_open: bool) -> String {
    let cup = if cut_open {
        "cut(fuse(move(box(20mm, 12mm, 4mm), 0mm, -6mm, 0mm), sock), \
         move(cylinder(11.5mm, 20mm, datum_z()), 10mm, 0mm, 4mm + j.receiver_bottom))"
    } else {
        "fuse(move(box(20mm, 12mm, 4mm), 0mm, -6mm, 0mm), sock)"
    };
    format!(
        "fn main() {{
            process fdm;
            let j = ball_joint(10mm, 20deg, 360deg, snap, pla);
            let sock = move(j.socket, 10mm, 0mm, 4mm + j.receiver_bottom);
            let cup = {cup};
            cup.material = pla;
            let ball = move(j.ball, 10mm, 0mm, 4mm + j.receiver_bottom);
            let hanger = fuse(move(box(20mm, {width}, 3mm), 0mm, -6mm, 4mm + j.receiver_bottom + j.mover_top), ball);
            hanger.material = pla;
            joint(sock, ball);
            emit assembly(cup, hanger);
        }}"
    )
}

fn write(dir: &Path, name: &str, src: &str) -> String {
    let p = dir.join(name);
    std::fs::write(&p, src).expect("write the source");
    p.display().to_string()
}

fn entries(cache: &Path) -> Vec<PathBuf> {
    let mut v: Vec<PathBuf> = std::fs::read_dir(cache)
        .map(|rd| {
            rd.filter_map(Result::ok)
                .map(|e| e.path())
                .filter(|p| p.extension().is_some_and(|x| x == "json"))
                .collect()
        })
        .unwrap_or_default();
    v.sort();
    v
}

#[test]
fn an_export_after_an_assembly_reuses_the_gate_verdict_and_writes_the_same_files() {
    let dir = tmp("reuse");
    let cache = dir.join("cache");
    let src = write(&dir, "pair.datum", &pair("12mm", false));
    // A cold export (cache off) is the reference.
    let cold = dir.join("cold");
    let (code, cold_out, stderr) = run(&["export", &src, "-o", cold.to_str().unwrap()], None);
    assert_eq!(code, Some(0), "{cold_out}\n{stderr}");
    assert!(!stderr.contains(NOTE));
    assert!(!cache.exists(), "`off` writes no cache");
    // `datum assembly` proves the gate and stores its verdict …
    let (code, stdout, stderr) = run(&["assembly", &src], Some(&cache));
    assert_eq!(code, Some(0), "{stdout}\n{stderr}");
    assert!(!stderr.contains(NOTE), "a cold cache never reuses");
    assert_eq!(entries(&cache).len(), 1);
    // … which the export reuses: the same report, the same files.
    let warm = dir.join("warm");
    let (code, warm_out, stderr) = run(
        &["export", &src, "-o", warm.to_str().unwrap()],
        Some(&cache),
    );
    assert_eq!(code, Some(0), "{warm_out}\n{stderr}");
    assert!(stderr.contains(NOTE), "{stderr}");
    let normalize = |s: &str, d: &Path| s.replace(&d.display().to_string(), "<OUT>");
    assert_eq!(normalize(&warm_out, &warm), normalize(&cold_out, &cold));
    for f in ["cup.step", "cup.stl", "hanger.step", "hanger.stl"] {
        assert_eq!(
            std::fs::read(cold.join(f)).unwrap(),
            std::fs::read(warm.join(f)).unwrap(),
            "{f}"
        );
    }
    // A re-run of the assembly reuses it too, and reports exactly what it reported cold.
    let (code, stdout2, stderr) = run(&["assembly", &src], Some(&cache));
    assert_eq!(code, Some(0));
    assert!(stderr.contains(NOTE), "{stderr}");
    assert_eq!(stdout2, stdout);
}

#[test]
fn any_ir_change_or_proof_switch_misses() {
    let dir = tmp("miss");
    let cache = dir.join("cache");
    let a = write(&dir, "a.datum", &pair("12mm", false));
    let (code, _, _) = run(&["verify", &a], Some(&cache));
    assert_eq!(code, Some(0));
    // The hanger 0.5 mm narrower: another IR, another key.
    let b = write(&dir, "b.datum", &pair("11.5mm", false));
    let (code, _, stderr) = run(&["verify", &b], Some(&cache));
    assert_eq!(code, Some(0), "{stderr}");
    assert!(!stderr.contains(NOTE), "{stderr}");
    assert_eq!(entries(&cache).len(), 2);
    // The same IR under another proof switch: a miss as well.
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(["verify", &a])
        .env("DATUM_GATE_CACHE", &cache)
        .env("DATUM_JOINT_MEMO", "off")
        .output()
        .unwrap();
    assert!(!String::from_utf8_lossy(&out.stderr).contains(NOTE));
    // And the original reuses its own entry.
    let (_, _, stderr) = run(&["verify", &a], Some(&cache));
    assert!(stderr.contains(NOTE), "{stderr}");
}

#[test]
fn a_failing_verdict_is_cached_and_reported_the_same_way() {
    let dir = tmp("fail");
    let cache = dir.join("cache");
    let src = write(&dir, "open.datum", &pair("12mm", true));
    let out1 = dir.join("o1.stl");
    let (code1, stdout1, stderr1) =
        run(&["build", &src, "-o", out1.to_str().unwrap()], Some(&cache));
    assert_eq!(code1, Some(1), "{stderr1}");
    assert!(stderr1.contains("E0735"), "{stderr1}");
    assert!(!out1.exists());
    let (code2, stdout2, stderr2) =
        run(&["build", &src, "-o", out1.to_str().unwrap()], Some(&cache));
    assert_eq!(code2, Some(1));
    assert!(stderr2.contains(NOTE), "{stderr2}");
    assert!(stderr2.contains("E0735"), "{stderr2}");
    assert!(!out1.exists(), "a cached FAIL writes nothing either");
    assert_eq!(stdout2, stdout1);
}

#[test]
fn a_corrupt_entry_is_ignored_and_replaced() {
    let dir = tmp("corrupt");
    let cache = dir.join("cache");
    let src = write(&dir, "pair.datum", &pair("12mm", false));
    let (code, _, _) = run(&["verify", &src], Some(&cache));
    assert_eq!(code, Some(0));
    let entry = entries(&cache).pop().expect("an entry");
    std::fs::write(&entry, b"{ not a verdict").unwrap();
    let (code, _, stderr) = run(&["verify", &src], Some(&cache));
    assert_eq!(code, Some(0), "{stderr}");
    assert!(
        !stderr.contains(NOTE),
        "a corrupt entry is a miss: {stderr}"
    );
    // Recomputed and stored again: the next run reuses it.
    let (_, _, stderr) = run(&["verify", &src], Some(&cache));
    assert!(stderr.contains(NOTE), "{stderr}");
}
