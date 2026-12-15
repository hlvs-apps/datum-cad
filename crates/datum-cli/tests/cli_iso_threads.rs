//! CLI tests for the thread geometry of CAD exchange files (LANGUAGE.md §11.4): a STEP and the
//! Fusion export carry the ISO 68-1 basic thread by default (Fusion: its own ISO thread
//! feature), the printed geometry only with `--printed-threads`; STL and 3MF are always the
//! printed geometry. The build needs the default `occt` feature.

use std::path::{Path, PathBuf};
use std::process::Command;

/// A process-unique scratch directory, created empty.
fn scratch(stem: &str) -> PathBuf {
    use std::sync::atomic::{AtomicU64, Ordering};
    static COUNTER: AtomicU64 = AtomicU64::new(0);
    let n = COUNTER.fetch_add(1, Ordering::Relaxed);
    let d = std::env::temp_dir().join(format!(
        "datum_cli_iso_threads_{stem}_{}_{n}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&d);
    std::fs::create_dir_all(&d).expect("scratch dir");
    d
}

/// Run `datum <args...>` in `dir`: (exit code, stdout, stderr).
fn run(dir: &Path, args: &[&str]) -> (Option<i32>, String, String) {
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(args)
        .current_dir(dir)
        .env("DATUM_GATE_CACHE", "off")
        .env("NO_COLOR", "1")
        .output()
        .expect("run datum");
    (
        out.status.code(),
        String::from_utf8_lossy(&out.stdout).into_owned(),
        String::from_utf8_lossy(&out.stderr).into_owned(),
    )
}

/// A part with a printed M6 screw on a head (pretuned: ISO × 0.9) and a block with a printed
/// M6 hole; `{screw}` / `{hole}` name the builders (`printed_thread` / `…_iso`).
fn design(screw: &str, hole: &str) -> String {
    format!(
        "fn main() {{\n    process fdm;\n    emit schraube();\n    emit block();\n    emit plain();\n}}\n\
         fn schraube() -> Solid {{ return fuse(move(box(12mm, 12mm, 4mm), -6mm, -6mm, -4mm), {screw}(6mm, 1mm, 10mm)); }}\n\
         fn block() -> Solid {{ return cut(move(box(14mm, 14mm, 8mm), -7mm, -7mm, 0mm), {hole}(6mm, 1mm, 9mm)); }}\n\
         fn plain() -> Solid {{ return box(10mm, 10mm, 2mm); }}\n"
    )
}

/// Build emit `n` of `src` in `dir` into `out` (its own directory per variant, so the STEP's
/// file and product names are equal), with `extra` flags.
fn build_one(dir: &Path, src: &str, which: &str, out: &str, extra: &[&str]) -> Vec<u8> {
    let sub = dir.join(format!("{which}-{}", extra.len()));
    std::fs::create_dir_all(&sub).unwrap();
    // one emit per file: keep only `which`
    let one = src.replace(
        "    emit schraube();\n    emit block();\n    emit plain();\n",
        &format!("    emit {which}();\n"),
    );
    std::fs::write(sub.join("d.datum"), one).unwrap();
    let mut args = vec!["build", "d.datum", "-o", out];
    args.extend_from_slice(extra);
    let (code, o, e) = run(&sub, &args);
    assert_eq!(code, Some(0), "{args:?}\n{o}\n{e}");
    std::fs::read(sub.join(out)).expect("written")
}

// Value: protects=a STEP of a part with a printed thread carries EXACTLY the ISO 68-1 thread of
// clearance 0 (byte-identical to the same part built with `printed_thread_iso`), the printed
// geometry only with `--printed-threads`, says which in its report line, while the STL is the
// printed geometry either way; a part without a thread is unchanged; fails_when=the STEP keeps
// the pretuned / calibrated geometry, the flag is ignored, or the STL changes; why_new=the ISO
// export is new; seam=main.rs `export` → printed_thread::iso_export_view; no_claim=the per-part
// export (the next test).
#[test]
fn a_step_carries_the_iso_thread_unless_printed_threads() {
    let dir = scratch("build");
    let printed = design("printed_thread", "printed_thread_hole");
    let iso = design("printed_thread_iso", "printed_thread_hole_iso");
    for which in ["schraube", "block"] {
        let p_step = build_one(&dir.join("p"), &printed, which, "x.step", &[]);
        let i_step = build_one(&dir.join("i"), &iso, which, "x.step", &[]);
        assert!(
            p_step == i_step,
            "{which}: the default STEP is the ISO thread"
        );
        let pp_step = build_one(
            &dir.join("pp"),
            &printed,
            which,
            "x.step",
            &["--printed-threads"],
        );
        assert!(
            pp_step != i_step,
            "{which}: --printed-threads writes the printed thread"
        );
        let p_stl = build_one(&dir.join("ps"), &printed, which, "x.stl", &[]);
        let pp_stl = build_one(
            &dir.join("pps"),
            &printed,
            which,
            "x.stl",
            &["--printed-threads"],
        );
        let i_stl = build_one(&dir.join("is"), &iso, which, "x.stl", &[]);
        assert!(
            p_stl == pp_stl,
            "{which}: the STL is the printed geometry either way"
        );
        assert!(p_stl != i_stl, "{which}: … not the ISO one");
    }
    let plain_a = build_one(&dir.join("pa"), &printed, "plain", "x.step", &[]);
    let plain_b = build_one(
        &dir.join("pb"),
        &printed,
        "plain",
        "x.step",
        &["--printed-threads"],
    );
    assert!(plain_a == plain_b);
    // the report line says which thread the STEP carries
    let sub = dir.join("say");
    std::fs::create_dir_all(&sub).unwrap();
    std::fs::write(
        sub.join("d.datum"),
        printed.replace(
            "    emit schraube();\n    emit block();\n    emit plain();\n",
            "    emit schraube();\n",
        ),
    )
    .unwrap();
    let (_, out, _) = run(&sub, &["build", "d.datum", "-o", "a.step"]);
    assert!(out.contains("(STEP, ISO 68-1 threads,"), "{out}");
    let (_, out, _) = run(
        &sub,
        &["build", "d.datum", "-o", "b.step", "--printed-threads"],
    );
    assert!(out.contains("(STEP, printed threads,"), "{out}");
    let _ = std::fs::remove_dir_all(&dir);
}

// Value: protects=`datum export -o dir` writes each threaded part's STEP with the ISO thread
// (equal to `build -o` of the ISO part) and says so on its line, while every STL and 3MF is
// byte-identical with and without `--printed-threads` and an unthreaded part's STEP too;
// fails_when=the per-part writer lowers the STEP from the printed design, or the ISO lowering
// leaks into the print files; why_new=the ISO export is new; seam=part_export::export_parts;
// no_claim=assembled mechanism STEPs (the oracle run on the real design).
#[test]
fn the_per_part_export_writes_iso_steps_and_printed_prints() {
    let dir = scratch("export");
    std::fs::write(
        dir.join("d.datum"),
        design("printed_thread", "printed_thread_hole"),
    )
    .unwrap();
    let (code, out, err) = run(&dir, &["export", "d.datum", "-o", "iso"]);
    assert_eq!(code, Some(0), "{out}\n{err}");
    assert!(
        out.lines().any(
            |l| l.starts_with("part `schraube`") && l.contains("; STEP with ISO 68-1 threads)")
        ),
        "{out}"
    );
    assert!(
        out.lines()
            .any(|l| l.starts_with("part `plain`") && !l.contains("threads")),
        "{out}"
    );
    let (code, out, err) = run(
        &dir,
        &["export", "d.datum", "-o", "printed", "--printed-threads"],
    );
    assert_eq!(code, Some(0), "{out}\n{err}");
    assert!(out.contains("; STEP with printed threads)"), "{out}");
    let read = |d: &str, f: &str| std::fs::read(dir.join(d).join(f)).expect(f);
    for f in ["schraube.stl", "block.stl", "plain.stl", "plain.step"] {
        assert!(read("iso", f) == read("printed", f), "{f}");
    }
    let threemf: Vec<String> = std::fs::read_dir(dir.join("iso"))
        .unwrap()
        .filter_map(|e| e.ok())
        .map(|e| e.file_name().to_string_lossy().into_owned())
        .filter(|n| n.ends_with(".3mf"))
        .collect();
    assert!(!threemf.is_empty());
    for f in &threemf {
        assert!(read("iso", f) == read("printed", f), "{f}");
    }
    for f in ["schraube.step", "block.step"] {
        assert!(read("iso", f) != read("printed", f), "{f}");
    }
    // the export's ISO STEP is the ISO part's own STEP
    let iso_src = dir.join("isosrc");
    std::fs::create_dir_all(&iso_src).unwrap();
    std::fs::write(
        iso_src.join("d.datum"),
        design("printed_thread_iso", "printed_thread_hole_iso").replace(
            "    emit schraube();\n    emit block();\n    emit plain();\n",
            "    emit schraube();\n",
        ),
    )
    .unwrap();
    let (code, out, err) = run(&iso_src, &["build", "d.datum", "-o", "schraube.step"]);
    assert_eq!(code, Some(0), "{out}\n{err}");
    assert!(std::fs::read(iso_src.join("schraube.step")).unwrap() == read("iso", "schraube.step"));
    let _ = std::fs::remove_dir_all(&dir);
}

// Value: protects=the Fusion export puts Fusion's OWN ISO thread on a printed thread (the
// plain cylinder / D1 bore + `thread(…)` with ISO Metric profile, M6x1, 6g / 6H, modeled) and
// checks it by its parameters and the body plainly (the check row carries the thread count);
// with `--printed-threads` there is no thread feature and the printed helix solid is built;
// `fusion-push` refuses an export whose thread geometry its flag does not name (exit 2, before
// any connection); fails_when=the thread is lowered as a helix by default, the designation /
// class is wrong, the flag is ignored, or the push runs a mismatched export; why_new=the ISO
// export is new; seam=param_export → datum_param lower::threads → fusion writer; no_claim=that
// Fusion accepts the script (no Fusion here: structural).
#[test]
fn the_fusion_export_uses_fusions_iso_thread_unless_printed_threads() {
    let dir = scratch("fusion");
    std::fs::write(
        dir.join("schraube.datum"),
        "fn main() {\n    process fdm;\n    emit schraube();\n}\n\
         fn schraube() -> Solid { return fuse(move(box(12mm, 12mm, 4mm), -6mm, -6mm, -4mm), printed_thread(6mm, 1mm, 10mm)); }\n",
    )
    .unwrap();
    std::fs::write(
        dir.join("block.datum"),
        "fn main() {\n    process fdm;\n    emit block();\n}\n\
         fn block() -> Solid { return cut(move(box(14mm, 14mm, 8mm), -7mm, -7mm, 0mm), printed_thread_hole(6mm, 1mm, 9mm)); }\n",
    )
    .unwrap();
    let script = |out: &str, stem: &str| {
        std::fs::read_to_string(dir.join(out).join(format!("{stem}.fusion.ts"))).expect("script")
    };
    for (stem, internal, class, d) in [
        ("schraube", "false", "6g", "6"),
        ("block", "true", "6H", "4.917468"),
    ] {
        let src = format!("{stem}.datum");
        let out = format!("{stem}-iso");
        let (code, o, e) = run(
            &dir,
            &[
                "export",
                &src,
                "--target",
                "fusion",
                "-o",
                &out,
                "--readable",
            ],
        );
        assert_eq!(code, Some(0), "{o}\n{e}");
        let ts = script(&out, stem);
        assert!(ts.contains("// threads: iso"), "{ts}");
        let call = ts
            .lines()
            .find(|l| l.contains("= thread("))
            .unwrap_or_else(|| panic!("no thread feature:\n{ts}"));
        assert!(
            call.contains(&format!("{internal}, 'M6x1', '{class}'")),
            "{call}"
        );
        assert!(ts.contains("'ISO Metric profile'") && ts.contains("ti.isModeled = true"));
        // the plain cylinder / bore it lies on, no helix
        assert!(ts.contains(d), "{d}:\n{ts}");
        assert!(!ts.contains("sweep(") || !ts.contains("helix(f"), "{ts}");
        // the check row ends with the thread count (1)
        let check = ts
            .lines()
            .find(|l| l.contains("CHECKS.push(check"))
            .expect("check");
        assert!(
            check.contains("checkThreads(") && check.trim_end().ends_with(", 1]));"),
            "{check}"
        );

        let out_p = format!("{stem}-printed");
        let (code, o, e) = run(
            &dir,
            &[
                "export",
                &src,
                "--target",
                "fusion",
                "-o",
                &out_p,
                "--readable",
                "--printed-threads",
            ],
        );
        assert_eq!(code, Some(0), "{o}\n{e}");
        let tp = script(&out_p, stem);
        assert!(tp.contains("// threads: printed"), "{tp}");
        assert!(!tp.lines().any(|l| l.contains("= thread(")), "{tp}");
        assert!(
            tp.lines().any(|l| l.contains("= helix(")),
            "the printed helix:\n{tp}"
        );
        let check = tp
            .lines()
            .find(|l| l.contains("CHECKS.push(checkPart("))
            .expect("check");
        assert!(!check.trim_end().ends_with(", 1]));"), "{check}");

        // fusion-push: the flag must match the export (exit 2 before any connection)
        let main = format!("{out}/{stem}.fusion.ts");
        let (code, _, e) = run(&dir, &["fusion-push", &main, "--printed-threads"]);
        assert_eq!(code, Some(2), "{e}");
        assert!(e.contains("carries Fusion's ISO thread features"), "{e}");
        let main = format!("{out_p}/{stem}.fusion.ts");
        let (code, _, e) = run(&dir, &["fusion-push", &main]);
        assert_eq!(code, Some(2), "{e}");
        assert!(e.contains("was exported with `--printed-threads`"), "{e}");
    }
    let _ = std::fs::remove_dir_all(&dir);
}

// Value: protects=a part split off a threaded whole (two holes drilled, then intersected with a
// half) carries a Fusion thread feature only for the hole it still has; fails_when=every thread
// of the tree becomes a feature and Fusion's check finds no bore for the cut-away one (E0926 in
// the MSUP push of the Verschalung's Kopf_B, 2026-12-15); why_new=the thread walk follows the
// construction tree, which keeps the cut-away hole's builder; seam=datum_param lower::threads
// (in_part); no_claim=the Fusion run itself.
#[test]
fn a_split_part_gets_a_thread_feature_only_for_the_holes_it_has() {
    let dir = scratch("split");
    std::fs::write(
        dir.join("haelfte.datum"),
        "fn main() {\n    process fdm;\n    emit haelfte();\n}\n\
         fn haelfte() -> Solid {\n    \
         let ganz = cut(cut(move(box(40mm, 14mm, 8mm), -20mm, -7mm, 0mm), \
         move(printed_thread_hole(6mm, 1mm, 9mm), -10mm, 0mm, 0mm)), \
         move(printed_thread_hole(6mm, 1mm, 9mm), 10mm, 0mm, 0mm));\n    \
         return intersect(ganz, move(box(20mm, 14mm, 8mm), -20mm, -7mm, 0mm));\n}\n",
    )
    .unwrap();
    let (code, o, e) = run(
        &dir,
        &[
            "export",
            "haelfte.datum",
            "--target",
            "fusion",
            "-o",
            "out",
            "--readable",
        ],
    );
    assert_eq!(code, Some(0), "{o}\n{e}");
    let ts = std::fs::read_to_string(dir.join("out").join("haelfte.fusion.ts")).expect("script");
    let calls: Vec<&str> = ts.lines().filter(|l| l.contains("= thread(")).collect();
    assert_eq!(calls.len(), 1, "{calls:#?}");
    // the hole at x = -10 (the one the half keeps)
    assert!(calls[0].contains("[-10, 0, "), "{}", calls[0]);
}
