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
        assert!(
            part.contains("external") && part.contains("right-hand"),
            "{part}"
        );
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
    let step = step.to_str().expect("utf-8");
    // a STEP carries the ISO 68-1 thread by default, the printed one with `--printed-threads`
    for (flag, major, scale) in [(None, 6.0, 1.0), (Some("--printed-threads"), 5.4, 0.9)] {
        let mut args = vec!["build", one.as_str(), "-o", step];
        args.extend(flag);
        let (code, out, err) = run(&args);
        assert_eq!(code, Some(0), "stdout:\n{out}\nstderr:\n{err}");
        let (code, out, err) = run(&["inspect", step, "--thread"]);
        assert_eq!(code, Some(0), "stdout:\n{out}\nstderr:\n{err}");
        assert!(out.contains("1 body (STEP)"), "{out}");
        assert!(
            (number_after(&out, "major Ø") - major).abs() < 2e-3,
            "{out}"
        );
        assert!(
            (number_after(&out, "scaled radially ×") - scale).abs() < 2e-3,
            "{out}"
        );
    }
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

// Value: protects=`datum inspect <design>` prints the build warnings of an accepted design
// (a `cut_opt` that removes nothing: W0491) on stderr and still measures it, exit 0;
// fails_when=inspect drops the lowering's warnings (the base is silently measured as if the
// cut had happened) or fails on a warning; why_new=no test covered inspect's warning output;
// seam=none; no_claim=check-time notes (no accepted design here emits one).
#[test]
fn an_accepted_designs_build_warnings_are_printed() {
    let dir = unique_tmp("cut_opt");
    let src = write(
        &dir,
        "miss.datum",
        "fn main() {\n    process fdm;\n    emit cut_opt(box(20mm, 10mm, 6mm), \
         move(box(2mm, 2mm, 2mm), 50mm, 0mm, 0mm));\n}\n",
    );
    let (code, out, err) = run(&["inspect", &src]);
    assert_eq!(code, Some(0), "stdout:\n{out}\nstderr:\n{err}");
    assert!(
        err.contains("W0491") && err.contains("cut_opt removed no material"),
        "{err}"
    );
    assert!(!out.contains("W0491"), "warnings go to stderr:\n{out}");
    assert!(out.contains("1 body (design)"), "{out}");
    assert!(
        (number_after(&out, "volume ") - 20.0 * 10.0 * 6.0).abs() < 1e-3,
        "{out}"
    );
}

#[test]
fn usage_errors_are_exit_2() {
    let dir = unique_tmp("usage");
    let src = write(&dir, "block.datum", BLOCK);
    for args in [
        vec!["inspect", src.as_str(), "--section", "w=3"],
        vec!["inspect", src.as_str(), "--ray", "1,2:0,0,1"],
        // A point 1e300 mm out: refused before the kernel's cast (which never returned).
        vec!["inspect", src.as_str(), "--ray=1e300,5,5:1,0,0"],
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

// Value: protects=the hand of each thread is measured on the real B-rep and a screw pairs
// only with a hole of its own hand; fails_when=handedness is not read, so a mirrored
// (left-hand) cutter pairs with a right-hand screw; why_new=every thread tested was
// right-hand; seam=none; no_claim=multi-start threads.
#[test]
fn a_left_hand_thread_is_measured_and_pairs_only_with_a_left_hand_one() {
    let dir = unique_tmp("hand");
    let src = write(
        &dir,
        "hand.datum",
        "fn main() {\n    process fdm;\n    emit right();\n    emit left();\n    emit cutter();\n}\n\
         fn right() -> Solid { return printed_thread(6mm, 1mm, 12mm); }\n\
         fn left() -> Solid { return move(mirror(printed_thread(6mm, 1mm, 12mm), 0, 1, 0), 0mm, 20mm, 0mm); }\n\
         fn cutter() -> Solid { return move(mirror(printed_thread_hole(6mm, 1mm, 12mm), 1, 0, 0), 10mm, 0mm, 0mm); }\n",
    );
    let (code, out, err) = run(&["inspect", &src, "--thread"]);
    assert_eq!(code, Some(0), "stdout:\n{out}\nstderr:\n{err}");
    let body = |n: usize| {
        let at = out.find(&format!("body {n}: ")).expect("body");
        let end = out[at + 1..]
            .find("\nbody ")
            .map_or(out.len(), |e| at + 1 + e);
        &out[at..end]
    };
    assert!(
        body(1).contains("external (read on the outermost surface), right-hand"),
        "{out}"
    );
    assert!(
        body(2).contains("external (read on the outermost surface), left-hand"),
        "{out}"
    );
    assert!(
        body(3).contains("external (read on the outermost surface), left-hand"),
        "{out}"
    );
    assert!(
        out.contains(
            "body 1 in body 3: not a pair — the sizes fit, but the screw is right-hand and the \
             hole left-hand"
        ),
        "{out}"
    );
    // the mirrored screw in the mirrored cutter: the tested M6 fit (radial engagement 0.115)
    let pair = &out[out
        .find("body 2 in body 3: flank gap 0.2")
        .expect("a left-hand pair")..];
    assert!(
        (number_after(pair, "engagement ") - 0.115).abs() < 2e-3,
        "{out}"
    );
    assert!(!out.contains("body 1 in body 3: flank gap"), "{out}");
}

// Value: protects=`--thread --axis` measures about the GIVEN line (re-centred on the crest)
// and an axis that misses the body says so; fails_when=`--axis` is parsed but ignored (the
// symmetry axis used instead) or not re-centred; why_new=only `--axis` without `--thread`
// (a usage error) was tested; seam=none; no_claim=a tilted axis is re-aimed (core tests).
#[test]
fn a_given_thread_axis_is_used_and_re_centred_on_the_crest() {
    let dir = unique_tmp("axis");
    let src = write(
        &dir,
        "cutter.datum",
        "fn main() { process fdm; emit move(printed_thread_hole(6mm, 1mm, 12mm), 10mm, 0mm, 0mm); }\n",
    );
    // 0.05 mm off the thread's axis and pointing down: re-centred, reported along +Z
    let (code, out, err) = run(&["inspect", &src, "--thread", "--axis", "10.05,0,6:0,0,-1"]);
    assert_eq!(code, Some(0), "stdout:\n{out}\nstderr:\n{err}");
    assert!(
        out.contains("axis (0.0000, 0.0000, 1.0000) through ("),
        "{out}"
    );
    assert!(
        (number_after(&out, "through (") - 10.0).abs() < 1e-3,
        "{out}"
    );
    assert!(
        (number_after(&out, "major Ø") - 6.498).abs() < 2e-3,
        "{out}"
    );
    assert!((number_after(&out, "pitch ") - 1.0).abs() < 2e-4, "{out}");
    // an axis beside the body is measured as given (the symmetry axis would find the thread)
    let (code, out, err) = run(&["inspect", &src, "--thread", "--axis", "40,0,0:0,0,1"]);
    assert_eq!(code, Some(0), "stdout:\n{out}\nstderr:\n{err}");
    assert!(
        out.contains("thread: none — no surface around the axis (is the axis outside the body?)"),
        "{out}"
    );
}

// Value: protects=an `.stl` input is read as its mesh (the triangles, named by the file stem,
// the exact box, a ray through the facets); fails_when=the STL branch misreads the file or
// names / measures it wrongly; why_new=only `.datum` and `.step` inputs were tested;
// seam=none; no_claim=a multi-shell STL is split into bodies.
#[test]
fn an_stl_file_is_measured_as_its_mesh() {
    let dir = unique_tmp("stl");
    let src = write(&dir, "block.datum", BLOCK);
    let stl = dir.join("block.stl");
    let stl = stl.to_str().expect("utf-8");
    // A coarse mesh (not the 0.01 mm default) whose bore polygon has a vertex on the ray, so the
    // crossings below are exact.
    let (code, out, err) = run(&["build", &src, "-o", stl, "--deflection", "0.1"]);
    assert_eq!(code, Some(0), "stdout:\n{out}\nstderr:\n{err}");
    let (code, out, err) = run(&["inspect", stl, "--ray", "0,5,3:1,0,0"]);
    assert_eq!(code, Some(0), "stdout:\n{out}\nstderr:\n{err}");
    assert!(
        out.contains("1 body (STL)") && out.contains("body 1: block"),
        "{out}"
    );
    assert!(out.contains("(20.0000 × 10.0000 × 6.0000)"), "{out}");
    // the faceted bore is a little smaller than the true one (its chords lie inside it)
    let exact = 20.0 * 10.0 * 6.0 - std::f64::consts::PI * 4.0 * 6.0;
    let vol = number_after(&out, "volume ");
    assert!(
        vol >= exact && vol < exact * 1.002,
        "{vol} vs {exact}\n{out}"
    );
    // a triangle mesh: plane faces only
    assert!(
        out.contains(" plane)") && !out.contains("cylinder"),
        "{out}"
    );
    assert!(
        out.contains("in material: 0.0000..8.0000 (8.0000), 12.0000..20.0000 (8.0000)"),
        "{out}"
    );
}

// Value: protects=a STEP with several solids lists each at its place, named by its product
// path, and `--body` selects among them; fails_when=only the first solid is read, names
// are lost, or `--body` reports the wrong body; why_new=every STEP test held one body;
// seam=none; no_claim=the STEP colours.
#[test]
fn a_step_file_with_several_bodies_lists_each_and_body_selects() {
    let dir = unique_tmp("bodies");
    let src = write(
        &dir,
        "asm.datum",
        "fn main() {\n    let klein = box(2mm, 2mm, 2mm);\n    let gross = move(box(10mm, 10mm, 10mm), 20mm, 0mm, 0mm);\n    emit union(klein, gross);\n}\n",
    );
    let step = dir.join("asm.step");
    let step = step.to_str().expect("utf-8");
    let (code, out, err) = run(&["build", &src, "-o", step]);
    assert_eq!(code, Some(0), "stdout:\n{out}\nstderr:\n{err}");
    let (code, out, err) = run(&["inspect", step]);
    assert_eq!(code, Some(0), "stdout:\n{out}\nstderr:\n{err}");
    assert!(out.contains("2 bodies (STEP)"), "{out}");
    let (b1, b2) = (
        &out[out.find("body 1: asm/klein").expect("body 1")..out.find("body 2:").expect("2")],
        &out[out.find("body 2: asm/gross").expect("body 2")..],
    );
    assert!((number_after(b1, "volume ") - 8.0).abs() < 1e-6, "{b1}");
    assert!((number_after(b2, "volume ") - 1000.0).abs() < 1e-6, "{b2}");
    assert!(b2.contains("box x 20.0000..30.0000"), "{b2}");
    // `--body 2`: the header still counts both, only body 2 is measured
    let (code, out, err) = run(&["inspect", step, "--body", "2"]);
    assert_eq!(code, Some(0), "stdout:\n{out}\nstderr:\n{err}");
    assert!(
        out.contains("2 bodies (STEP)") && out.contains("body 2: asm/gross"),
        "{out}"
    );
    assert!(!out.contains("body 1:"), "{out}");
    assert!(
        (number_after(&out, "volume ") - 1000.0).abs() < 1e-6,
        "{out}"
    );
    // past the last body: a usage error naming the count
    let (code, _, err) = run(&["inspect", step, "--body", "3"]);
    assert_eq!(code, Some(2), "{err}");
    assert!(err.contains("has 2 bodies"), "{err}");
}

// Value: protects=`--points` lists every sample of a section `curve` (and only with it), on
// the true curve; fails_when=the flag is ignored, prints a different count than the curve
// line says, or wrong coordinates; why_new=`--points` was never exercised; seam=none;
// no_claim=how many samples a curve gets.
#[test]
fn points_lists_every_sample_of_a_section_curve() {
    let dir = unique_tmp("points");
    // Ø10 → Ø4 over 10 mm: the plane x = 1 cuts the cone in two hyperbola branches
    let src = write(
        &dir,
        "cone.datum",
        "fn main() { process fdm; emit cone(10mm, 4mm, 10mm, datum_z()); }\n",
    );
    let (code, plain, err) = run(&["inspect", &src, "--section", "x=1"]);
    assert_eq!(code, Some(0), "stdout:\n{plain}\nstderr:\n{err}");
    assert!(plain.contains("section x=1 (y, z): 4 curves"), "{plain}");
    assert_eq!(plain.matches("    curve  ").count(), 2, "{plain}");
    assert!(!plain.lines().any(|l| l.starts_with("      ")), "{plain}");
    let (code, out, err) = run(&["inspect", &src, "--section", "x=1", "--points"]);
    assert_eq!(code, Some(0), "stdout:\n{out}\nstderr:\n{err}");
    let lines: Vec<&str> = out.lines().collect();
    let mut curves = 0;
    for (i, l) in lines.iter().enumerate() {
        let Some(rest) = l.strip_prefix("    curve  ") else {
            continue;
        };
        curves += 1;
        let n: usize = rest
            .split_whitespace()
            .next()
            .and_then(|t| t.parse().ok())
            .unwrap_or_else(|| panic!("a count in `{l}`"));
        let samples: Vec<&str> = lines[i + 1..]
            .iter()
            .take_while(|s| s.starts_with("      "))
            .copied()
            .collect();
        assert_eq!(samples.len(), n, "{out}");
        for s in samples {
            let v: Vec<f64> = s
                .split_whitespace()
                .map(|t| t.parse().expect("a number"))
                .collect();
            let (y, z) = (v[0], v[1]);
            // on the cone: x² + y² = r(z)², r = 5 - 0.3 z, at x = 1
            let r = 5.0 - 0.3 * z;
            assert!(
                (1.0 + y * y - r * r).abs() < 2e-3,
                "({y}, {z}) off the cone\n{out}"
            );
        }
    }
    assert_eq!(curves, 2, "{out}");
}
