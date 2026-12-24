//! CLI tests for the PER-PART export, `datum export <PATH> -o <DIR>` (plan W3 / T6):
//! one STEP + one STL per fabricated part, stable collision-free names, byte-determinism,
//! and every failure path as an E-code / exit code (never a panic, never a half-written
//! directory). Requires the default `occt` feature.

use std::collections::BTreeSet;
use std::path::{Path, PathBuf};
use std::process::Command;

fn example(name: &str) -> String {
    format!("{}/../../examples/{name}", env!("CARGO_MANIFEST_DIR"))
}

/// A process-unique scratch path in the system temp dir (pid + counter, so parallel test
/// threads and concurrent `cargo test` runs never share one). Never asserted on.
fn unique_tmp(stem: &str) -> PathBuf {
    use std::sync::atomic::{AtomicU64, Ordering};
    static COUNTER: AtomicU64 = AtomicU64::new(0);
    let n = COUNTER.fetch_add(1, Ordering::Relaxed);
    std::env::temp_dir().join(format!(
        "datum_cli_export_{stem}_{}_{n}",
        std::process::id()
    ))
}

/// Run `datum <args...>`: (exit code, stdout, stderr).
fn run(args: &[&str]) -> (Option<i32>, String, String) {
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(args)
        .output()
        .expect("run datum");
    (
        out.status.code(),
        String::from_utf8_lossy(&out.stdout).into_owned(),
        String::from_utf8_lossy(&out.stderr).into_owned(),
    )
}

/// `datum export <src> -o <dir>`.
fn export(src: &str, dir: &Path) -> (Option<i32>, String, String) {
    run(&["export", src, "-o", dir.to_str().expect("utf-8 path")])
}

/// The file names in `dir`, sorted.
fn files_in(dir: &Path) -> Vec<String> {
    let mut v: Vec<String> = std::fs::read_dir(dir)
        .expect("read export dir")
        .filter_map(|e| e.ok())
        .map(|e| e.file_name().to_string_lossy().into_owned())
        .collect();
    v.sort();
    v
}

/// `files` plus each print set's `<set>.3mf` (a deliverable's printed parts for the slicer),
/// sorted like [`files_in`].
fn with_3mf(mut files: Vec<String>, sets: &[&str]) -> Vec<String> {
    files.extend(sets.iter().map(|s| format!("{s}.3mf")));
    files.sort();
    files
}

/// `<stem>.step` + `<stem>.stl` for every stem, sorted like [`files_in`].
fn pairs_of(stems: &[&str]) -> Vec<String> {
    let mut v: Vec<String> = stems
        .iter()
        .flat_map(|s| [format!("{s}.step"), format!("{s}.stl")])
        .collect();
    v.sort();
    v
}

/// Write `src` as `<dir>/main.datum` (a fresh dir) and return the file path.
fn source_file(tag: &str, src: &str) -> PathBuf {
    let dir = unique_tmp(tag);
    std::fs::create_dir_all(&dir).expect("mk source dir");
    let file = dir.join("main.datum");
    std::fs::write(&file, src).expect("write source");
    file
}

#[test]
fn export_writes_one_step_and_one_stl_per_assembly_member() {
    // glued_assembly: five members bound `base, disc, board, cover, pad`.
    let out = unique_tmp("glued");
    let (code, stdout, stderr) = export(&example("glued_assembly.datum"), &out);
    assert_eq!(code, Some(0), "stdout:\n{stdout}\nstderr:\n{stderr}");
    assert_eq!(
        files_in(&out),
        with_3mf(
            pairs_of(&["base", "disc", "board", "cover", "pad"]),
            &["glued_assembly"]
        )
    );
    for stem in ["base", "disc", "board", "cover", "pad"] {
        let step = std::fs::read_to_string(out.join(format!("{stem}.step"))).expect("step");
        assert!(
            step.starts_with("ISO-10303-21"),
            "{stem}.step is a STEP file"
        );
        let stl = std::fs::read(out.join(format!("{stem}.stl"))).expect("stl");
        assert!(stl.starts_with(b"solid"), "{stem}.stl is an STL file");
    }
    assert!(stdout.contains("OK: wrote 5 parts"), "{stdout}");
    assert!(
        stdout.contains("part `cover` (deliverable `glued_assembly`)"),
        "{stdout}"
    );
    let _ = std::fs::remove_dir_all(&out);
}

#[test]
fn export_writes_every_deliverable_of_a_multi_emit_design() {
    // `build -o` refuses two emits (one path, two parts); `export` writes both.
    let out = unique_tmp("per_part");
    let (code, stdout, stderr) = export(&example("per_part_process.datum"), &out);
    assert_eq!(code, Some(0), "stdout:\n{stdout}\nstderr:\n{stderr}");
    // Only the printed cover is a print set: the housing is milled.
    assert_eq!(
        files_in(&out),
        with_3mf(
            pairs_of(&["machined_housing", "printed_cover"]),
            &["printed_cover"]
        )
    );
    let _ = std::fs::remove_dir_all(&out);
}

#[test]
fn export_flattens_a_nested_sub_assembly() {
    let out = unique_tmp("sub");
    let (code, stdout, stderr) = export(&example("sub_assembly.datum"), &out);
    assert_eq!(code, Some(0), "stdout:\n{stdout}\nstderr:\n{stderr}");
    // `br/a`, `br/b` (the bracket's plates) and the lid bound as `cover`.
    assert_eq!(files_in(&out), pairs_of(&["br_a", "br_b", "cover"]));
    let _ = std::fs::remove_dir_all(&out);
}

#[test]
fn export_writes_a_custom_panel_nut_like_the_assembled_step() {
    // panel_mount_nut: the socket's OWN nut is a custom solid — a fabricated part the
    // assembled STEP writes as `socket nut`. The per-part export must write it too.
    let out = unique_tmp("panel_nut");
    let (code, stdout, stderr) = export(&example("panel_mount_nut.datum"), &out);
    assert_eq!(code, Some(0), "stdout:\n{stdout}\nstderr:\n{stderr}");
    assert_eq!(
        files_in(&out),
        with_3mf(
            pairs_of(&["block", "socket", "socket_nut"]),
            &["socket_block"]
        )
    );
    assert!(stdout.contains("part `socket nut`"), "{stdout}");
    let _ = std::fs::remove_dir_all(&out);
}

#[test]
fn export_is_byte_deterministic_and_a_part_step_equals_build() {
    let a = unique_tmp("det_a");
    let b = unique_tmp("det_b");
    assert_eq!(export(&example("glued_assembly.datum"), &a).0, Some(0));
    assert_eq!(export(&example("glued_assembly.datum"), &b).0, Some(0));
    assert_eq!(files_in(&a), files_in(&b));
    for name in files_in(&a) {
        let x = std::fs::read(a.join(&name)).expect("read a");
        let y = std::fs::read(b.join(&name)).expect("read b");
        assert!(x == y, "{name} differs between two identical exports");
    }
    let _ = std::fs::remove_dir_all(&a);
    let _ = std::fs::remove_dir_all(&b);

    // A single-part deliverable's STEP is exactly what `build -o <stem>.step` writes
    // (and its STL what `build -o <stem>.stl` writes).
    let out = unique_tmp("bushing");
    assert_eq!(export(&example("bushing.datum"), &out).0, Some(0));
    assert_eq!(
        files_in(&out),
        with_3mf(pairs_of(&["bushing"]), &["bushing"])
    );
    let built = unique_tmp("bushing_build");
    std::fs::create_dir_all(&built).expect("mk");
    for ext in ["step", "stl"] {
        let path = built.join(format!("bushing.{ext}"));
        let (code, _, stderr) = run(&[
            "build",
            &example("bushing.datum"),
            "-o",
            path.to_str().expect("utf-8"),
        ]);
        assert_eq!(code, Some(0), "{stderr}");
        let x = std::fs::read(&path).expect("built");
        let y = std::fs::read(out.join(format!("bushing.{ext}"))).expect("exported");
        assert!(x == y, "export's bushing.{ext} must equal `build -o`'s");
    }
    let _ = std::fs::remove_dir_all(&out);
    let _ = std::fs::remove_dir_all(&built);
}

#[test]
fn export_resolves_name_collisions_deterministically() {
    // Member names that clash once made file-safe and case-insensitive: two `plate()`
    // calls (same callee name), `Link` vs `link`, and the nested `br/a` vs a top-level
    // `br_a`.
    let src = r#"
fn plate() -> Solid {
    let axis: Axis = datum_z();
    return cylinder(20.0mm, 4.0mm, axis);
}
fn bracket() -> Part {
    let a = plate();
    let b = plate();
    return assembly(a, b);
}
fn rig() -> Part {
    let br = bracket();
    let br_a = plate();
    let Link = plate();
    let link = plate();
    return assembly(br, br_a, Link, link, plate(), plate());
}
fn main() { emit rig(); }
"#;
    let file = source_file("collide_src", src);
    let file = file.to_str().expect("utf-8");
    let out = unique_tmp("collide");
    let (code, stdout, stderr) = export(file, &out);
    assert_eq!(code, Some(0), "stdout:\n{stdout}\nstderr:\n{stderr}");
    let expected = [
        "br_a", "br_b", "br_a-2", "Link", "link-2", "plate", "plate-2",
    ];
    let files = files_in(&out);
    assert_eq!(files, with_3mf(pairs_of(&expected), &["rig"]));
    // Collision-free even on a case-insensitive file system.
    let folded: BTreeSet<String> = files.iter().map(|f| f.to_ascii_lowercase()).collect();
    assert_eq!(folded.len(), files.len());
    // And stable: a second export picks the same names for the same parts.
    let again = unique_tmp("collide_again");
    let (code2, stdout2, _) = export(file, &again);
    assert_eq!(code2, Some(0));
    assert_eq!(files_in(&again), files);
    let mapping = |s: &str| -> Vec<String> {
        s.lines()
            .filter(|l| l.starts_with("part `"))
            .map(|l| l.split(": ").next().unwrap_or("").to_string())
            .collect()
    };
    assert_eq!(mapping(&stdout), mapping(&stdout2));
    let _ = std::fs::remove_dir_all(&out);
    let _ = std::fs::remove_dir_all(&again);
    let _ = std::fs::remove_dir_all(Path::new(file).parent().expect("dir"));
}

#[test]
fn export_refuses_an_output_that_is_an_existing_file() {
    // E0508, exit 2, checked before compiling — the file is left untouched.
    let path = unique_tmp("not_a_dir");
    std::fs::write(&path, b"keep me").expect("write");
    let (code, _, stderr) = export(&example("glued_assembly.datum"), &path);
    assert_eq!(code, Some(2), "{stderr}");
    assert!(stderr.contains("[E0508]"), "{stderr}");
    assert_eq!(std::fs::read(&path).expect("still there"), b"keep me");
    let _ = std::fs::remove_file(&path);

    // A single-file path is refused too (it would become a directory named `x.stl`).
    for name in ["parts.stl", "parts.STEP", "parts.stp"] {
        let path = unique_tmp("file_like").join(name);
        let (code, _, stderr) = export(&example("glued_assembly.datum"), &path);
        assert_eq!(code, Some(2), "{name}: {stderr}");
        assert!(stderr.contains("[E0508]"), "{stderr}");
        assert!(!path.exists(), "{name} must not be created");
    }

    // Exporting INTO the source file itself is the same refusal.
    let src = source_file(
        "self_src",
        "fn main() { let a: Axis = datum_z(); emit cylinder(5.0mm, 5.0mm, a); }",
    );
    let before = std::fs::read(&src).expect("src");
    let (code, _, stderr) = export(src.to_str().expect("utf-8"), &src);
    assert_eq!(code, Some(2), "{stderr}");
    assert!(stderr.contains("[E0508]"), "{stderr}");
    assert_eq!(std::fs::read(&src).expect("src"), before);
    let _ = std::fs::remove_dir_all(src.parent().expect("dir"));
}

#[test]
fn export_of_a_purchased_only_design_is_e0509_and_writes_nothing() {
    let out = unique_tmp("bearing");
    let (code, stdout, stderr) = export(&example("ball_bearing.datum"), &out);
    assert_eq!(code, Some(2), "stdout:\n{stdout}\nstderr:\n{stderr}");
    assert!(stderr.contains("[E0509]"), "{stderr}");
    assert!(
        stdout.contains("purchased"),
        "the skip is never silent: {stdout}"
    );
    assert!(!out.exists(), "nothing written, not even the directory");
}

#[test]
fn export_of_a_rejected_or_missing_program_writes_nothing() {
    let out = unique_tmp("rejected");
    let (code, _, _) = export(&example("bad_module.datum"), &out);
    assert_eq!(code, Some(1), "a rejected program exits 1");
    assert!(!out.exists(), "no directory on rejection");

    let missing = unique_tmp("missing_src");
    let (code, _, stderr) = export(missing.to_str().expect("utf-8"), &out);
    assert_eq!(
        code,
        Some(2),
        "a missing entry path is a usage error: {stderr}"
    );
    assert!(!out.exists());
}

#[test]
fn export_rejects_a_bad_deflection_as_a_usage_error() {
    let out = unique_tmp("deflection");
    for bad in ["0", "-0.1", "inf", "NaN", "x"] {
        let (code, _, stderr) = run(&[
            "export",
            &example("bushing.datum"),
            "-o",
            out.to_str().expect("utf-8"),
            "--deflection",
            bad,
        ]);
        assert_eq!(code, Some(2), "--deflection {bad}: {stderr}");
        assert!(!out.exists(), "--deflection {bad} wrote something");
    }
}

// Value: protects=a part whose mesh does not get within the deflection is refused (E0510) and nothing is
// written, and `build` leaves the earlier file; fails_when=the last mesh is written although it is
// farther from the part; why_new=every shape of the other tests reaches its deflection; seam=none;
// no_claim=which shapes the kernel cannot mesh: 10^13 mm away numbers are 0.002 mm apart
#[test]
fn a_mesh_that_cannot_keep_the_deflection_is_never_written() {
    let src = source_file(
        "coarse",
        "fn main() {
            process fdm;
            let far = 10000000000000mm;
            emit move(rotate(box(10mm, 20mm, 30mm), 1, 2, 3, 40deg), far, far, 0mm);
        }",
    );
    let dir = src.parent().expect("a folder");
    let src = src.to_str().expect("utf-8");
    let refused = "over the deflection 0.0010 mm";
    let out = dir.join("out");
    let written = |to: &Path, how: &str| {
        run(&[
            how,
            src,
            "-o",
            to.to_str().expect("utf-8"),
            "--deflection",
            "0.001",
        ])
    };
    let (code, _, stderr) = written(&out, "export");
    assert_eq!(code, Some(1), "{stderr}");
    assert!(
        stderr.contains("[E0510]") && stderr.contains(refused),
        "{stderr}"
    );
    assert!(!out.exists(), "{:?}", files_in(&out));

    let stl = dir.join("part.stl");
    std::fs::write(&stl, "OLD").expect("an earlier file");
    let (code, _, stderr) = written(&stl, "build");
    assert_eq!(code, Some(1), "{stderr}");
    assert!(stderr.contains(refused), "{stderr}");
    assert_eq!(std::fs::read(&stl).expect("still there"), b"OLD");
    let _ = std::fs::remove_dir_all(dir);
}

#[test]
fn a_failed_write_removes_the_files_this_export_wrote() {
    // `pad.stl` is in the way (a directory), so the export is refused (E0510, exit 1)
    // before anything is moved into place; the user's own directory is left alone.
    let out = unique_tmp("blocked");
    std::fs::create_dir_all(out.join("pad.stl")).expect("mk blocker");
    let (code, stdout, stderr) = export(&example("glued_assembly.datum"), &out);
    assert_eq!(code, Some(1), "stdout:\n{stdout}\nstderr:\n{stderr}");
    assert!(stderr.contains("[E0510]"), "{stderr}");
    assert_eq!(
        files_in(&out),
        ["pad.stl"],
        "only the pre-existing blocker remains"
    );
    assert!(out.join("pad.stl").is_dir());
    let _ = std::fs::remove_dir_all(&out);
}

#[test]
fn a_failed_export_never_loses_the_users_previous_files() {
    // Review repro: `base.step`, `disc.stl` and the deliverable's 3MF from an earlier run,
    // plus a DIRECTORY named `pad.stl` in the way. The export fails (E0510) — and the
    // earlier files are still there, byte for byte; nothing new and no staging directory is
    // left behind.
    // The earlier 3MF is one datum wrote (a foreign one would stop the export before it
    // reaches the blocker) with OTHER contents than this export's, so a replacement shows:
    // another design's 3MF, exported into a side directory.
    let earlier = unique_tmp("keep_old_3mf");
    let (code, _, stderr) = export(&example("fillet_box.datum"), &earlier);
    assert_eq!(code, Some(0), "{stderr}");
    let old_3mf = std::fs::read(earlier.join("rounded_block.3mf")).expect("earlier 3mf");
    let _ = std::fs::remove_dir_all(&earlier);
    let out = unique_tmp("keep_old");
    std::fs::create_dir_all(out.join("pad.stl")).expect("mk blocker");
    std::fs::write(out.join("base.step"), b"OLD-STEP").expect("old step");
    std::fs::write(out.join("disc.stl"), b"OLD-STL").expect("old stl");
    std::fs::write(out.join("glued_assembly.3mf"), &old_3mf).expect("old 3mf");
    let (code, stdout, stderr) = export(&example("glued_assembly.datum"), &out);
    assert_eq!(code, Some(1), "stdout:\n{stdout}\nstderr:\n{stderr}");
    assert!(stderr.contains("[E0510]"), "{stderr}");
    assert!(
        stderr.contains("pad.stl"),
        "the blocker, not the 3MF: {stderr}"
    );
    assert_eq!(
        files_in(&out),
        ["base.step", "disc.stl", "glued_assembly.3mf", "pad.stl"]
    );
    assert_eq!(
        std::fs::read(out.join("glued_assembly.3mf")).expect("kept"),
        old_3mf
    );
    assert_eq!(
        std::fs::read(out.join("base.step")).expect("kept"),
        b"OLD-STEP"
    );
    assert_eq!(
        std::fs::read(out.join("disc.stl")).expect("kept"),
        b"OLD-STL"
    );
    let _ = std::fs::remove_dir_all(&out);
}

#[test]
fn a_successful_export_replaces_its_own_files_and_leaves_others_alone() {
    // Re-exporting overwrites the previous parts (like `build -o`), never touches an
    // unrelated entry — not even a hidden directory named like the staging area — and
    // leaves no staging directory behind.
    let out = unique_tmp("rerun");
    std::fs::create_dir_all(out.join(".datum-export-staging-1")).expect("mk lookalike");
    std::fs::write(out.join(".datum-export-staging-1/keep.txt"), b"mine").expect("w");
    std::fs::write(out.join("notes.txt"), b"mine").expect("w");
    std::fs::write(out.join("base.step"), b"OLD").expect("w");
    let (code, stdout, stderr) = export(&example("glued_assembly.datum"), &out);
    assert_eq!(code, Some(0), "stdout:\n{stdout}\nstderr:\n{stderr}");
    let mut expected = with_3mf(
        pairs_of(&["base", "disc", "board", "cover", "pad"]),
        &["glued_assembly"],
    );
    expected.push(".datum-export-staging-1".into());
    expected.push("notes.txt".into());
    expected.sort();
    assert_eq!(files_in(&out), expected);
    let step = std::fs::read_to_string(out.join("base.step")).expect("new");
    assert!(
        step.starts_with("ISO-10303-21"),
        "the old base.step was replaced"
    );
    assert_eq!(
        std::fs::read(out.join(".datum-export-staging-1/keep.txt")).expect("kept"),
        b"mine"
    );
    let _ = std::fs::remove_dir_all(&out);
}

#[test]
fn a_failing_obligation_flips_the_exit_code_but_keeps_the_export_like_build() {
    // interference_demo's overlapping blanks fail their interference obligation: like
    // `build -o`, the parts are still written (the instructive case) and the exit is 1.
    let out = unique_tmp("interference");
    let (code, stdout, stderr) = export(&example("interference_demo.datum"), &out);
    assert_eq!(code, Some(1), "stdout:\n{stdout}\nstderr:\n{stderr}");
    assert!(stdout.contains("FAIL"), "{stdout}");
    let parts: Vec<String> = files_in(&out)
        .into_iter()
        .filter(|f| !f.ends_with(".3mf"))
        .collect();
    assert_eq!(parts.len(), 4, "two parts written: {parts:?}");
    let _ = std::fs::remove_dir_all(&out);
}

/// The bounding box `[(min, max); 3]` of an STL (binary or ASCII).
fn stl_bounds(path: &Path) -> [(f64, f64); 3] {
    let d = std::fs::read(path).expect("read the STL");
    let mut pts: Vec<[f64; 3]> = Vec::new();
    if d.starts_with(b"solid") {
        for l in String::from_utf8_lossy(&d).lines() {
            let mut it = l.split_whitespace();
            if it.next() == Some("vertex") {
                let v: Vec<f64> = it.map(|x| x.parse().expect("a coordinate")).collect();
                pts.push([v[0], v[1], v[2]]);
            }
        }
    } else {
        let n = u32::from_le_bytes(d[80..84].try_into().unwrap()) as usize;
        for i in 0..n {
            let t = &d[84 + 50 * i..84 + 50 * i + 50];
            for k in 1..4 {
                let f = |j: usize| {
                    let o = 12 * k + 4 * j;
                    f32::from_le_bytes(t[o..o + 4].try_into().unwrap()) as f64
                };
                pts.push([f(0), f(1), f(2)]);
            }
        }
    }
    assert!(!pts.is_empty(), "an empty STL");
    [0, 1, 2].map(|k| {
        let lo = pts.iter().map(|p| p[k]).fold(f64::INFINITY, f64::min);
        let hi = pts.iter().map(|p| p[k]).fold(f64::NEG_INFINITY, f64::max);
        ((lo * 1e3).round() / 1e3, (hi * 1e3).round() / 1e3)
    })
}

/// A 20 × 10 × 4 mm plate with a Ø6 × 10 mm peg on top, `orient` before its emit, plus
/// a plain 30 × 10 × 5 mm bar `side` with `side_orient`.
fn oriented(orient: &str, side_orient: &str) -> String {
    format!(
        "fn main() {{
            process fdm;
            let a = fuse(box(20mm, 10mm, 4mm), move(cylinder(6mm, 10mm, datum_z()), 10mm, 5mm, 4mm));
            {orient}
            let side = box(30mm, 10mm, 5mm);
            {side_orient}
            emit a;
            emit side;
        }}"
    )
}

#[test]
fn every_exported_stl_is_in_print_orientation_and_the_step_stays_modelled() {
    // W7 B7: `part.print_up` turns the STL so the part's up direction is +Z (the slicer
    // only drops it on the bed); the STEP is the modeling-frame B-rep.
    let plain_out = unique_tmp("orient_plain");
    let src = source_file("orient_plain", &oriented("", ""));
    let (code, stdout, stderr) = export(src.to_str().unwrap(), &plain_out);
    assert_eq!(code, Some(0), "{stdout}\n{stderr}");
    assert!(!stdout.contains("print orientation"), "{stdout}");
    assert_eq!(
        stl_bounds(&plain_out.join("a.stl")),
        [(0.0, 20.0), (0.0, 10.0), (0.0, 14.0)]
    );

    let out = unique_tmp("orient");
    let src = source_file(
        "orient",
        &oriented("a.print_up = (0, 0, -1);", "side.print_up = (1, 0, 0);"),
    );
    let (code, stdout, stderr) = export(src.to_str().unwrap(), &out);
    assert_eq!(code, Some(0), "{stdout}\n{stderr}");
    assert!(
        stdout.contains("STL in print orientation, part (0, 0, -1) up"),
        "{stdout}"
    );
    // Upside down: half a turn about +X — the peg now points down, the plate on top.
    assert_eq!(
        stl_bounds(&out.join("a.stl")),
        [(0.0, 20.0), (-10.0, 0.0), (-14.0, 0.0)]
    );
    // On its side: the part's +X is up (x 0..30 → z 0..30), its +Z turns to -X.
    assert_eq!(
        stl_bounds(&out.join("side.stl")),
        [(-5.0, 0.0), (0.0, 10.0), (0.0, 30.0)]
    );
    // The STEP is the modelled solid, byte for byte.
    for part in ["a", "side"] {
        assert_eq!(
            std::fs::read(out.join(format!("{part}.step"))).unwrap(),
            std::fs::read(plain_out.join(format!("{part}.step"))).unwrap(),
            "{part}.step"
        );
    }
    // `build -o part.stl` of a single part writes it in print orientation too.
    let one = source_file(
        "orient_one",
        "fn main() { process fdm; let a = box(20mm, 10mm, 4mm); a.print_up = (0, 0, -1); emit a; }",
    );
    let stl = one.with_file_name("one.stl");
    let (code, stdout, stderr) =
        run(&["build", one.to_str().unwrap(), "-o", stl.to_str().unwrap()]);
    assert_eq!(code, Some(0), "{stdout}\n{stderr}");
    assert!(
        stdout.contains("in print orientation: part (0, 0, -1) up"),
        "{stdout}"
    );
    assert_eq!(stl_bounds(&stl), [(0.0, 20.0), (-10.0, 0.0), (-4.0, 0.0)]);
}

#[test]
fn identical_parts_are_built_once_and_written_under_their_own_names() {
    // Export performance: structurally identical parts (here three links built by one
    // function, and one different part) are lowered ONCE; every copy is still written as its
    // own STEP + STL, byte-identical to a separate build (each STEP names its own product).
    let src = source_file(
        "identical_parts",
        "fn link() -> Solid {
            return cut(box(30mm, 10mm, 6mm), move(cylinder(4mm, 8mm, datum_z()), 15mm, 5mm, -1mm));
        }
        fn main() {
            process fdm;
            let a = link();
            let b = link();
            let c = link();
            let d = box(5mm, 5mm, 5mm);
            emit assembly(a, b, c, d);
        }",
    );
    let out = unique_tmp("identical_parts_out");
    let res = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(["export", src.to_str().unwrap(), "-o", out.to_str().unwrap()])
        .env("DATUM_EXPORT_PROFILE", "1")
        .output()
        .expect("run datum");
    let (stdout, stderr) = (
        String::from_utf8_lossy(&res.stdout),
        String::from_utf8_lossy(&res.stderr),
    );
    assert_eq!(res.status.code(), Some(0), "{stdout}\n{stderr}");
    assert_eq!(
        files_in(&out),
        with_3mf(pairs_of(&["a", "b", "c", "d"]), &["assembly"])
    );
    // Lowered once per construction: `a` (shared by b and c) and `d`.
    let lowered: Vec<&str> = stderr
        .lines()
        .filter(|l| l.starts_with("[export-profile] lower part"))
        .collect();
    assert_eq!(lowered.len(), 2, "{stderr}");
    // The copies' meshes are byte-identical; each STEP is a separate build of the same solid.
    let stl = |p: &str| std::fs::read(out.join(format!("{p}.stl"))).unwrap();
    assert_eq!(stl("a"), stl("b"));
    assert_eq!(stl("a"), stl("c"));
    // A copy's STEP is byte-identical to `datum build -o` of that part alone.
    let alone = source_file(
        "identical_parts_alone",
        "fn link() -> Solid {
            return cut(box(30mm, 10mm, 6mm), move(cylinder(4mm, 8mm, datum_z()), 15mm, 5mm, -1mm));
        }
        fn main() { process fdm; emit link(); }",
    );
    let dir = unique_tmp("identical_parts_alone_out");
    std::fs::create_dir_all(&dir).unwrap();
    let step = dir.join("c.step");
    let (code, stdout, stderr) = run(&[
        "build",
        alone.to_str().unwrap(),
        "-o",
        step.to_str().unwrap(),
    ]);
    assert_eq!(code, Some(0), "{stdout}\n{stderr}");
    assert_eq!(
        std::fs::read(&step).unwrap(),
        std::fs::read(out.join("c.step")).unwrap()
    );
}
