//! The GLOBAL STEP of a mechanism assembly in `datum export` holds the machine's HARDWARE
//! too: every bolted fastener's envelope and every `panel_mount` nut, placed and named exactly
//! as the assembled STEP of `datum assembly -o` places them — a custom nut exported as its
//! own print file is never missing from the machine. Requires the default `occt` feature.

use std::path::{Path, PathBuf};
use std::process::Command;

fn scratch(name: &str) -> PathBuf {
    let dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join(format!(
        "cli_export_mechanism_hardware_{name}_{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("scratch dir");
    dir
}

fn datum(args: &[&str]) -> (Option<i32>, String, String) {
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(args)
        .env("NO_COLOR", "1")
        .env("DATUM_GATE_CACHE", "off")
        .env("DATUM_GEOM_CACHE", "off")
        .output()
        .expect("run datum");
    (
        out.status.code(),
        String::from_utf8_lossy(&out.stdout).into_owned(),
        String::from_utf8_lossy(&out.stderr).into_owned(),
    )
}

/// `datum inspect <step>` without its first line (which names the file).
fn bodies_of(step: &Path) -> String {
    let (code, out, err) = datum(&["inspect", step.to_str().expect("utf-8")]);
    assert_eq!(code, Some(0), "stdout:\n{out}\nstderr:\n{err}");
    out.split_once('\n')
        .map(|(_, rest)| rest.to_string())
        .unwrap_or_default()
}

/// A mechanism (a `rest` joint) holding a stud panel-mounted with a CUSTOM nut solid and a
/// lid bolted on with a norm cap screw. (A writer test: the layout need not be assemblable.)
const RIG: &str = r#"
struct Panel { d: Length, t: Length }
struct S { d: Length }
struct Hole { d: Length }
fn stud() -> Solid {
    let z: Axis = datum_z();
    let s = fuse(cylinder(14.0mm, 1.5mm, z), move(cylinder(8.0mm, 15.0mm, z), 0.0mm, 0.0mm, -15.0mm));
    provide(s.flange, Panel { d: 8.4mm, t: 2.0mm }, cylinder(14.0mm, 1.5mm, z));
    return s;
}
fn rig() -> Part {
    let z: Axis = datum_z();
    let plate = cut(box(80.0mm, 40.0mm, 2.0mm), move(cylinder(8.4mm, 4.0mm, z), 20.0mm, 20.0mm, -1.0mm));
    provide(plate.hole, Panel { d: 8.4mm, t: 2.0mm }, move(cylinder(8.4mm, 1.0mm, z), 20.0mm, 20.0mm, 2.0mm));
    let left = stud();
    panel_mount(plate.hole, left.flange, cylinder(14.0mm, 5.0mm, z));
    let table = box(100.0mm, 100.0mm, 5.0mm);
    provide(table.h1, Hole { d: 3.0mm }, move(cylinder(3.0mm, 1.0mm, z), 90.0mm, 90.0mm, 5.0mm));
    rest(provide(table.top, S { d: 1mm }, move(cylinder(1mm, 0.2mm, z), 10.0mm, 30.0mm, 5.0mm)), provide(plate.foot, S { d: 1mm }, cylinder(1mm, 0.2mm, z)));
    let lid = box(10.0mm, 10.0mm, 2.0mm);
    provide(lid.h1, Hole { d: 3.0mm }, move(cylinder(3.0mm, 1.0mm, z), 5.0mm, 5.0mm, 0.0mm));
    bolt(table.h1, lid.h1, cap_screw(M3, 10));
    return assembly(table, plate, left, lid);
}
fn main() {
    process fdm;
    emit rig();
}
"#;

// Value: protects=a mechanism's global STEP (`datum export`) holds its bolted fastener and its
// custom panel nut, placed and named exactly as `datum assembly -o` writes them, while the nut
// stays its own print file; fails_when=the named writer writes only the graph members (the
// nut a file of its own but missing from the machine, the screw gone); why_new=no test
// looked inside a mechanism's global STEP for hardware; seam=none; no_claim=the STEP's
// product grouping of identical hardware, a mechanism whose hardware cannot be placed.
#[test]
fn a_mechanism_global_step_holds_its_fasteners_and_panel_nuts() {
    let dir = scratch("rig");
    let src = dir.join("rig.datum");
    std::fs::write(&src, RIG).expect("write source");
    let src = src.to_str().expect("utf-8");
    let out_dir = dir.join("out");
    let (code, out, err) = datum(&["export", src, "-o", out_dir.to_str().expect("utf-8")]);
    assert_eq!(code, Some(0), "stdout:\n{out}\nstderr:\n{err}");
    assert!(
        out_dir.join("left_nut.step").is_file(),
        "the nut is a print file:\n{out}"
    );
    let global = bodies_of(&out_dir.join("rig.step"));

    let assembled = dir.join("assembled.step");
    let (code, out, err) = datum(&["assembly", src, "-o", assembled.to_str().expect("utf-8")]);
    assert!(
        assembled.is_file(),
        "exit {code:?}\nstdout:\n{out}\nstderr:\n{err}"
    );
    assert!(out.contains("1 fastener(s) + 1 panel nut(s)"), "{out}");

    let names: Vec<&str> = global.lines().filter(|l| l.starts_with("body ")).collect();
    assert_eq!(
        names,
        [
            "body 1: rig/table",
            "body 2: rig/plate",
            "body 3: rig/left",
            "body 4: rig/lid",
            "body 5: rig/ISO 4762 M3x10",
            "body 6: rig/left nut"
        ],
        "{global}"
    );
    // Every body — the hardware included — measures exactly as in the assembled STEP.
    assert_eq!(global, bodies_of(&assembled));
}
