//! `datum inspect` measures a geometry file or a design (so analysing a supplied part never
//! needs a hand-written kernel or mesh script): the body table, `--section` curves, `--ray`
//! crossings, and `--thread` fits with the screw / hole pairs — on datum's own printed
//! threads, whose dimensions are known exactly (`printed_thread::radii`), read back from a
//! design and from the STEP file it exports. Requires the default `occt` feature.

use std::path::{Path, PathBuf};
use std::process::Command;

fn unique_tmp(stem: &str) -> PathBuf {
    use std::sync::atomic::{AtomicU64, Ordering};
    static COUNTER: AtomicU64 = AtomicU64::new(0);
    let n = COUNTER.fetch_add(1, Ordering::Relaxed);
    let dir = std::env::temp_dir().join(format!(
        "datum_cli_inspect_{stem}_{}_{n}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("scratch dir");
    dir
}

fn run(args: &[&str]) -> (Option<i32>, String, String) {
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(args)
        .env("DATUM_GEOM_CACHE", "off")
        .output()
        .expect("run datum");
    (
        out.status.code(),
        String::from_utf8_lossy(&out.stdout).into_owned(),
        String::from_utf8_lossy(&out.stderr).into_owned(),
    )
}

fn write(dir: &Path, name: &str, src: &str) -> String {
    let p = dir.join(name);
    std::fs::write(&p, src).expect("write source");
    p.to_string_lossy().into_owned()
}

/// The number after `key` on the first line holding it.
fn number_after(text: &str, key: &str) -> f64 {
    let i = text
        .find(key)
        .unwrap_or_else(|| panic!("`{key}` in:\n{text}"));
    let rest = &text[i + key.len()..];
    let end = rest
        .find(|c: char| !(c.is_ascii_digit() || c == '.' || c == '-'))
        .unwrap_or(rest.len());
    rest[..end]
        .parse()
        .unwrap_or_else(|_| panic!("a number after `{key}` in:\n{text}"))
}

const BLOCK: &str = r#"
fn main() {
    process fdm;
    emit cut(box(20mm, 10mm, 6mm), move(cylinder(4mm, 6mm, datum_z()), 10mm, 5mm, 0mm));
}
"#;

#[test]
fn a_design_reports_its_bodies_sections_and_rays() {
    let dir = unique_tmp("block");
    let src = write(&dir, "block.datum", BLOCK);
    let (code, out, err) = run(&["inspect", &src, "--section", "z=3", "--ray", "0,5,3:1,0,0"]);
    assert_eq!(code, Some(0), "stdout:\n{out}\nstderr:\n{err}");
    assert!(out.contains("1 body (design)"), "{out}");
    // 20 x 10 x 6 minus a Ø4 bore
    let vol = 20.0 * 10.0 * 6.0 - std::f64::consts::PI * 4.0 * 6.0;
    assert!((number_after(&out, "volume ") - vol).abs() < 1e-3, "{out}");
    assert!(out.contains("(20.0000 × 10.0000 × 6.0000)"), "{out}");
    // the section: the four outer edges as exact lines, the bore as an exact circle
    assert!(out.contains("section z=3 (x, y)"), "{out}");
    assert_eq!(out.matches("    line ").count(), 4, "{out}");
    assert!(
        out.contains("arc    centre (10.0000, 5.0000)  r 2.0000"),
        "{out}"
    );
    // the ray along y = 5 meets the block, the bore, the block
    assert!(out.contains("4 crossings"), "{out}");
    assert!(
        out.contains("in material: 0.0000..8.0000 (8.0000), 12.0000..20.0000 (8.0000)"),
        "{out}"
    );
}

const THREADS: &str = r#"
fn main() {
    process fdm;
    emit screw();
    emit cutter();
}
fn screw() -> Solid { return printed_thread(6mm, 1mm, 12mm); }
fn cutter() -> Solid { return move(printed_thread_hole(6mm, 1mm, 12mm), 10mm, 0mm, 0mm); }
"#;

/// The printed M6 screw is ISO x 0.9 (major 5.4), its hole cutter ISO x 1.083 (6.498):
/// read back from the design and from its STEP export, and the pair's gaps.
#[test]
fn printed_threads_are_measured_back_from_a_design_and_a_step_file() {
    let dir = unique_tmp("threads");
    let src = write(&dir, "threads.datum", THREADS);
    let (code, out, err) = run(&["inspect", &src, "--thread"]);
    assert_eq!(code, Some(0), "stdout:\n{out}\nstderr:\n{err}");
    assert!(out.contains("2 bodies (design)"), "{out}");
    let screw = &out[out.find("body 1: screw").expect("screw")..out.find("body 2:").expect("2")];
    let hole = &out[out.find("body 2: cutter").expect("cutter")..];
    for (part, major, scale) in [(screw, 5.4, 0.9), (hole, 6.498, 1.083)] {
        assert!(part.contains("external"), "{part}");
        assert!((number_after(part, "pitch ") - 1.0).abs() < 2e-4, "{part}");
        assert!(
            (number_after(part, "major Ø") - major).abs() < 2e-3,
            "{part}"
        );
        assert!(
            (number_after(part, "scaled radially ×") - scale).abs() < 2e-3,
            "{part}"
        );
        assert!(number_after(part, "deviation rms ") < 0.005, "{part}");
        assert!(!part.contains("NOT this profile"), "{part}");
    }
    // the cutter's axis sits at x = 10
    assert!(hole.contains("through (10.0000, 0.0000,"), "{hole}");
    // screw 1 in cutter 2: the tested M6 fit
    assert!(out.contains("body 1 in body 2: flank gap 0.2"), "{out}");
    assert!(!out.contains("body 2 in body 1"), "{out}");

    // the same through its STEP file: one emit per file
    let one = write(
        &dir,
        "screw.datum",
        "fn main() { process fdm; emit printed_thread(6mm, 1mm, 12mm); }\n",
    );
    let step = dir.join("screw.step");
    let (code, out, err) = run(&["build", &one, "-o", step.to_str().expect("utf-8")]);
    assert_eq!(code, Some(0), "stdout:\n{out}\nstderr:\n{err}");
    let (code, out, err) = run(&["inspect", step.to_str().expect("utf-8"), "--thread"]);
    assert_eq!(code, Some(0), "stdout:\n{out}\nstderr:\n{err}");
    assert!(out.contains("1 body (STEP)"), "{out}");
    assert!((number_after(&out, "major Ø") - 5.4).abs() < 2e-3, "{out}");
    assert!(
        (number_after(&out, "scaled radially ×") - 0.9).abs() < 2e-3,
        "{out}"
    );
}

#[test]
fn a_body_without_a_thread_says_why() {
    let dir = unique_tmp("plain");
    let src = write(
        &dir,
        "rod.datum",
        "fn main() { process fdm; emit cylinder(6mm, 20mm, datum_z()); }\n",
    );
    let (code, out, err) = run(&["inspect", &src, "--thread"]);
    assert_eq!(code, Some(0), "stdout:\n{out}\nstderr:\n{err}");
    assert!(
        out.contains(
            "thread: none — the radius does not vary along the axis (a plain cylinder of Ø6.0000)"
        ),
        "{out}"
    );
    assert!(out.contains("screw / hole pairs: none"), "{out}");
}

#[test]
fn usage_errors_are_exit_2() {
    let dir = unique_tmp("usage");
    let src = write(&dir, "block.datum", BLOCK);
    for args in [
        vec!["inspect", src.as_str(), "--section", "w=3"],
        vec!["inspect", src.as_str(), "--ray", "1,2:0,0,1"],
        vec!["inspect", src.as_str(), "--axis", "0,0,0:0,0,1"],
        vec!["inspect", src.as_str(), "--body", "0"],
        vec!["inspect", src.as_str(), "--body", "2"],
        vec!["inspect", "/no/such/file.step"],
    ] {
        let (code, out, err) = run(&args);
        assert_eq!(code, Some(2), "{args:?}\nstdout:\n{out}\nstderr:\n{err}");
    }
    // a file that is not geometry
    let bad = write(&dir, "bad.step", "not a step file\n");
    let (code, _, err) = run(&["inspect", &bad]);
    assert_eq!(code, Some(1), "{err}");
    assert!(err.contains("cannot read"), "{err}");
}
