//! The GLOBAL STEP of a mechanism assembly in `datum export` (`part_export::PlannedAssembly`):
//! its file name is planned together with the parts' (never one of theirs, never another
//! assembly's, whatever the case), and it is staged and committed in the parts' transaction
//! (a failure keeps nothing from the export and leaves the previous files as they were).

use std::collections::BTreeSet;
use std::path::{Path, PathBuf};
use std::process::Command;

fn scratch(name: &str) -> PathBuf {
    let dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join(format!(
        "cli_export_assembly_step_{name}_{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("scratch dir");
    dir
}

fn write(dir: &Path, name: &str, src: &str) -> String {
    let p = dir.join(name);
    std::fs::write(&p, src).expect("write source");
    p.display().to_string()
}

/// `datum export <src> -o <out>` (gate cache off): exit code, stdout, stderr.
fn export(src: &str, out: &Path) -> (Option<i32>, String, String) {
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(["export", src, "-o", out.to_str().expect("utf-8 path")])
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

fn read(p: &Path) -> String {
    std::fs::read_to_string(p).unwrap_or_else(|e| format!("<{}: {e}>", p.display()))
}

/// The file names in `dir`, sorted.
fn listing(dir: &Path) -> Vec<String> {
    let mut v: Vec<String> = std::fs::read_dir(dir)
        .expect("read dir")
        .filter_map(Result::ok)
        .map(|e| e.file_name().to_string_lossy().into_owned())
        .collect();
    v.sort();
    v
}

/// A four-bar linkage built by `machine()`: a frame with two pins, two identical cranks and a
/// coupler; the frame is bound as `FRAME`, the coupler as `COUPLER`. `MAIN` is `main`'s body.
const MACHINE: &str = r#"
struct Pin { d: Length }
fn crank() -> (Solid, Solid, Solid) {
    let bore = move(cylinder(6.4mm, 5mm, datum_z()), 0mm, 0mm, -0.5mm);
    let pin = move(rotate(cylinder(6mm, 4mm, datum_z()), 0, 0, 1, -90deg), 30mm, 0mm, 4mm);
    let bar = cut(move(box(40mm, 10mm, 4mm), -5mm, -5mm, 0mm), bore);
    return (fuse(bar, pin), bore, pin);
}
fn machine() -> Part {
    let pin1 = rotate(cylinder(6mm, 9mm, datum_z()), 0, 0, 1, 90deg);
    let pin2 = move(rotate(cylinder(6mm, 9mm, datum_z()), 0, 0, 1, 90deg), 40mm, 0mm, 0mm);
    let FRAME = fuse(move(box(60mm, 20mm, 3mm), -10mm, -10mm, -3mm), pin1, pin2);
    let (k1, b1, p1) = crank();
    let (k2, b2, p2) = crank();
    let c1 = move(cylinder(6.4mm, 5mm, datum_z()), 0mm, 0mm, -0.5mm);
    let c2 = move(cylinder(6.4mm, 5mm, datum_z()), 40mm, 0mm, -0.5mm);
    let COUPLER = cut(cut(move(box(50mm, 10mm, 4mm), -5mm, -5mm, 0mm), c1), c2);
    pivot(provide(FRAME.pin1, Pin { d: 6mm }, pin1), provide(k1.bore, Pin { d: 6.4mm }, b1), -30deg, 60deg);
    pivot(provide(FRAME.pin2, Pin { d: 6mm }, pin2), provide(k2.bore, Pin { d: 6.4mm }, b2));
    pivot(provide(k1.pin, Pin { d: 6mm }, p1), provide(COUPLER.b1, Pin { d: 6.4mm }, c1));
    pivot(provide(k2.pin, Pin { d: 6mm }, p2), provide(COUPLER.b2, Pin { d: 6.4mm }, c2));
    return assembly(FRAME, k1, k2, COUPLER);
}
fn main() {
    process fdm;
    MAIN
}
"#;

fn machine(frame: &str, coupler: &str, main: &str) -> String {
    MACHINE
        .replace("FRAME", frame)
        .replace("COUPLER", coupler)
        .replace("MAIN", main)
}

// Value: protects=a mechanism assembly's global STEP never overwrites a part's file or another
// assembly's; fails_when=the assembly stem is derived on its own again (`<emit>_assembly` lands
// on a part of that name, two emits differing only in case share a name on a case-insensitive
// file system); why_new=no test exported an assembly whose name clashes; seam=none;
// no_claim=the STEP content of the assembly (cli_mechanism)
#[test]
fn an_assembly_step_never_takes_a_parts_or_another_assemblys_file_name() {
    let dir = scratch("names");
    // The frame is named like the emit, the coupler like `<emit>_assembly`; a second pose of
    // the machine is emitted under the same name but for its case.
    let src = write(
        &dir,
        "linkage.datum",
        &machine(
            "linkage",
            "linkage_assembly",
            "let linkage = machine();
    emit linkage;
    let Linkage = machine();
    emit Linkage;",
        ),
    );
    let out = dir.join("out");
    let (code, stdout, stderr) = export(&src, &out);
    assert_eq!(code, Some(0), "{stdout}\n{stderr}");
    let files = listing(&out);
    // Every file name is distinct even on a case-insensitive file system.
    let folded: BTreeSet<String> = files.iter().map(|f| f.to_ascii_lowercase()).collect();
    assert_eq!(folded.len(), files.len(), "{files:?}");
    // The coupler's STEP is the coupler: one product, not the assembly.
    let coupler = read(&out.join("linkage_assembly.step"));
    assert!(
        coupler.contains("PRODUCT('linkage_assembly'"),
        "{coupler:.300}"
    );
    assert!(
        !coupler.contains("PRODUCT('k1'"),
        "the part was overwritten by the assembly"
    );
    // Each assembly has its own file, holding every member.
    for (name, file) in [
        ("linkage", "linkage_assembly-2.step"),
        ("Linkage", "Linkage_assembly-3.step"),
    ] {
        assert!(
            stdout.contains(&format!("assembly `{name}`: {}", out.join(file).display())),
            "{stdout}"
        );
        let step = read(&out.join(file));
        assert!(
            step.contains("PRODUCT('k1'") && step.contains("PRODUCT('linkage'"),
            "{file}"
        );
    }
}

// Value: protects=one NAMED assembly emitted in two poses gets `<name>_<pose>.step` (the part
// of each emit's name the other does not share), and that name still never takes a part's
// file, whatever the case; fails_when=the poses fall back to `<name>` / `<name>-2`, or a
// pose file lands on a part named like it (`Linkage_open` vs the part `linkage_open`), or
// unnamed emits are taken for poses of one assembly; why_new=d8ebeeb named pose files without
// an export test; seam=none; no_claim=the poses' STEP content (cli_mechanism)
#[test]
fn a_named_assembly_in_two_poses_gets_pose_files_that_never_take_a_parts_name() {
    let dir = scratch("poses");
    // The machine is named `Linkage`; its coupler part is `linkage_open`, the stem the open
    // pose's file would get (case aside).
    let src = write(
        &dir,
        "poses.datum",
        &machine(
            "frame",
            "linkage_open",
            "let linkage_open = machine();
    emit linkage_open;
    let linkage_closed = machine();
    emit linkage_closed;",
        )
        .replace(
            "    return assembly(frame, k1, k2, linkage_open);",
            "    let m = assembly(frame, k1, k2, linkage_open);
    m.name = \"Linkage\";
    return m;",
        ),
    );
    let out = dir.join("out");
    let (code, stdout, stderr) = export(&src, &out);
    assert_eq!(code, Some(0), "{stdout}\n{stderr}");
    let files = listing(&out);
    let folded: BTreeSet<String> = files.iter().map(|f| f.to_ascii_lowercase()).collect();
    assert_eq!(folded.len(), files.len(), "{files:?}");
    // The coupler keeps its own file and product.
    let coupler = read(&out.join("linkage_open.step"));
    assert!(coupler.contains("PRODUCT('linkage_open'"), "{coupler:.300}");
    assert!(
        !coupler.contains("PRODUCT('k1'"),
        "the part was overwritten"
    );
    // The poses: `Linkage_closed`, and `Linkage_open` moved off the coupler's name.
    for (pose, file) in [
        ("closed", "Linkage_closed.step"),
        ("open", "Linkage_open_assembly.step"),
    ] {
        assert!(
            stdout.contains(&format!("assembly `Linkage`: {}", out.join(file).display())),
            "{pose}: {stdout}\n{files:?}"
        );
        let step = read(&out.join(file));
        assert!(step.contains("PRODUCT('k1'"), "{file}");
    }
    assert!(!files.iter().any(|f| f.contains("-2")), "{files:?}");
}

// Value: protects=the assembly STEP is part of the export's transaction: when it cannot be
// placed, nothing from the export is kept and the previous files are untouched; fails_when=the
// assembly STEP is written after the parts' commit again (the parts are replaced, then the
// export exits 1); why_new=the rollback was only tested for part files; seam=none;
// no_claim=a kernel failure while staging (same `?` path, not reproducible on demand)
#[test]
fn a_failing_assembly_step_keeps_the_previous_files() {
    let dir = scratch("rollback");
    let src = write(
        &dir,
        "linkage.datum",
        &machine(
            "base",
            "koppel",
            "let linkage = machine();\n    emit linkage;",
        ),
    );
    // The previous export's files, and a DIRECTORY where the assembly STEP goes.
    let out = dir.join("out");
    std::fs::create_dir_all(out.join("linkage.step")).expect("mkdir");
    std::fs::write(out.join("k1.step"), "OLD-K1").expect("write");
    std::fs::write(out.join("base.stl"), "OLD-BASE").expect("write");
    let before = listing(&out);
    let (code, stdout, stderr) = export(&src, &out);
    assert_eq!(code, Some(1), "{stdout}\n{stderr}");
    assert!(stderr.contains("[E0510]"), "{stderr}");
    assert!(
        stderr.contains("linkage.step` exists and is not a plain file"),
        "{stderr}"
    );
    assert_eq!(read(&out.join("k1.step")), "OLD-K1");
    assert_eq!(read(&out.join("base.stl")), "OLD-BASE");
    // Nothing new kept (no part file, no staging directory).
    assert_eq!(listing(&out), before);
    assert!(out.join("linkage.step").is_dir());
}
