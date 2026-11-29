//! Which VIEW of a mechanism design each check measures, with the real kernel: the
//! assembly CHECK VIEW (`mechanism::check_view`: printed threads as their major / root
//! cylinders, screwed parts as their turn envelopes) is a SUPERSET of the real parts, so
//! only the checks it is conservative for may read it; everything else reads the real parts.

use std::path::{Path, PathBuf};
use std::process::Command;

fn scratch(name: &str) -> PathBuf {
    let dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR"))
        .join(format!("cli_mechanism_views_{name}_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("scratch dir");
    dir
}

fn write(dir: &Path, name: &str, src: &str) -> String {
    let p = dir.join(name);
    std::fs::write(&p, src).expect("write source");
    p.display().to_string()
}

/// `datum <args>` with the gate cache off (a warm cache would skip proof output): exit code,
/// stdout, stderr.
fn run(args: &[&str]) -> (Option<i32>, String, String) {
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(args)
        .env("NO_COLOR", "1")
        .env("DATUM_GATE_CACHE", "off")
        .output()
        .expect("run datum");
    (
        out.status.code(),
        String::from_utf8_lossy(&out.stdout).into_owned(),
        String::from_utf8_lossy(&out.stderr).into_owned(),
    )
}

/// The measured value of the obligation `description` in a `verify` summary
/// (`PASS: <description> [fdm] — measured <metric> <value><unit> …`).
fn measured(stdout: &str, description: &str) -> String {
    let line = stdout
        .lines()
        .find(|l| l.contains(&format!(": {description} [fdm] — measured ")))
        .unwrap_or_else(|| panic!("no summary line for `{description}`:\n{stdout}"));
    let rest = line.split(" — measured ").nth(1).unwrap_or_default();
    rest.split_whitespace()
        .nth(1)
        .unwrap_or_default()
        .to_string()
}

/// One printed hex bolt: a 10 mm (across flats) head over an M6 x 1 thread.
const BOLT: &str =
    "fuse(move(extrude(regular_profile(6, 10mm), 4mm, datum_z()), 0mm, 0mm, -4mm), THREAD)";

/// Two printed bolts screwed into one block, their axes 14 mm apart: the real heads' flats
/// face each other 4 mm apart; their turn envelopes (the across-corners circles) only
/// 2.45 mm. `OBLIGATIONS` is replaced by the obligations under test.
fn two_bolts(obligations: &str) -> String {
    format!(
        r#"
fn main() {{
    process fdm;
    let h1 = move(rotate(printed_thread_hole(6mm, 1mm, 8mm), 1, 0, 0, 180deg), 10mm, 10mm, 12mm);
    let h2 = move(rotate(printed_thread_hole(6mm, 1mm, 8mm), 1, 0, 0, 180deg), 24mm, 10mm, 12mm);
    let block = cut(cut(box(34mm, 20mm, 12mm), h1), h2);
    let t1 = printed_thread(6mm, 1mm, 5mm);
    let b1 = {b1};
    let t2 = printed_thread(6mm, 1mm, 5mm);
    let b2 = {b2};
    screw(h1, t1);
    screw(h2, t2);
    {obligations}
    let demo = assembly(block, b1, b2);
    emit demo;
}}
"#,
        b1 = BOLT.replace("THREAD", "t1"),
        b2 = BOLT.replace("THREAD", "t2"),
    )
}

// Value: protects=a mechanism design's obligations are measured on the view they are sound on
// (lower-bound clearance on the superset check view, volume and every other form on the real
// parts); fails_when=every obligation of a mechanism design is discharged on the check view
// again (the volume reads the thread's major cylinder, the upper-bound clearance the turn
// envelopes); why_new=no test measured a mechanism obligation against the real parts;
// seam=none; no_claim=the FEM obligations' view (same rule, not run here: needs gmsh/ccx)
#[test]
fn a_mechanism_measures_only_the_conservative_forms_on_its_check_view() {
    let dir = scratch("obligations");
    let src = write(
        &dir,
        "two_bolts.datum",
        &two_bolts(
            "obligation(clearance(b1, b2) >= 1mm, fdm);
    obligation(volume(b1) >= 1 * 1mm * 1mm * 1mm, fdm);
    obligation(clearance(b1, b2) <= 100mm, fdm);",
        ),
    );
    let (code, stdout, stderr) = run(&["verify", &src]);
    assert_eq!(code, Some(0), "{stdout}\n{stderr}");
    // One report, in source order.
    let order: Vec<&str> = stdout
        .lines()
        .filter(|l| l.starts_with("PASS: "))
        .map(|l| l.split(" [fdm]").next().unwrap_or_default())
        .collect();
    assert_eq!(
        order,
        [
            "PASS: clearance(b1, b2) >= 1mm",
            "PASS: volume(b1) >= 1 * 1mm * 1mm * 1mm",
            "PASS: clearance(b1, b2) <= 100mm"
        ],
        "{stdout}"
    );
    assert!(
        stdout.contains("obligations: 3 passed, 0 failed, 0 indeterminate"),
        "{stdout}"
    );

    // The lower bound reads the check view: the turn envelopes are closer than the real
    // heads, so it never passes optimistically …
    let lower: f64 = measured(&stdout, "clearance(b1, b2) >= 1mm")
        .trim_end_matches("mm")
        .parse()
        .expect("a clearance");
    // … while the upper bound reads the real heads (on the envelopes it could pass a gap
    // the real parts exceed).
    let upper: f64 = measured(&stdout, "clearance(b1, b2) <= 100mm")
        .trim_end_matches("mm")
        .parse()
        .expect("a clearance");
    assert!(
        (lower - 2.453).abs() < 0.01,
        "the >= clearance is the turn envelopes' gap: {lower}\n{stdout}"
    );
    assert!(
        (upper - 4.0).abs() < 0.01,
        "the <= clearance is the real flats' gap: {upper}\n{stdout}"
    );

    // The volume is the REAL bolt's (helical thread), exactly what the same bolt measures
    // in a design that is no mechanism — not the check view's major-diameter cylinder.
    let alone = write(
        &dir,
        "bolt_alone.datum",
        &format!(
            "fn main() {{
    process fdm;
    let t1 = printed_thread(6mm, 1mm, 5mm);
    let b1 = {};
    obligation(volume(b1) >= 1 * 1mm * 1mm * 1mm, fdm);
    emit b1;
}}",
            BOLT.replace("THREAD", "t1")
        ),
    );
    let (code, alone_out, stderr) = run(&["verify", &alone]);
    assert_eq!(code, Some(0), "{alone_out}\n{stderr}");
    let real = measured(&alone_out, "volume(b1) >= 1 * 1mm * 1mm * 1mm");
    assert_eq!(
        measured(&stdout, "volume(b1) >= 1 * 1mm * 1mm * 1mm"),
        real,
        "the mechanism's volume obligation measures the real bolt\n{stdout}"
    );

    // `build -o` and `export` discharge through the same path: the same report.
    let summary = |out: &str| -> Vec<String> {
        out.lines()
            .filter(|l| l.starts_with("PASS: ") || l.starts_with("obligations: "))
            .map(str::to_string)
            .collect()
    };
    let step = dir.join("demo.step");
    let (code, build_out, stderr) = run(&["build", &src, "-o", step.to_str().unwrap()]);
    assert_eq!(code, Some(0), "{build_out}\n{stderr}");
    assert_eq!(summary(&build_out), summary(&stdout), "build -o");
    let out = dir.join("out");
    let (code, export_out, stderr) = run(&["export", &src, "-o", out.to_str().unwrap()]);
    assert_eq!(code, Some(0), "{export_out}\n{stderr}");
    assert_eq!(summary(&export_out), summary(&stdout), "export");
}
