//! `datum verify` on a MECHANISM design (printed screws / mechanism joints): which pose and
//! which view an obligation's operands are measured in, and how an `interference(x)` report
//! names them. Requires the default `occt` feature.

use std::process::Command;

fn scratch(name: &str) -> std::path::PathBuf {
    let dir = std::env::temp_dir().join(format!("datum_cli_discharge_poses_{name}_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("scratch dir");
    dir
}

fn run(args: &[&str]) -> (Option<i32>, String) {
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(args)
        .env("NO_COLOR", "1")
        .env("DATUM_GATE_CACHE", "off")
        .env("DATUM_GEOM_CACHE", "off")
        .output()
        .expect("run datum");
    let mut text = String::from_utf8_lossy(&out.stdout).to_string();
    text.push_str(&String::from_utf8_lossy(&out.stderr));
    (out.status.code(), text)
}

fn write(dir: &std::path::Path, name: &str, src: &str) -> String {
    let p = dir.join(name);
    std::fs::write(&p, src).expect("write source");
    p.to_string_lossy().to_string()
}

/// The verdict line of the obligation whose description starts with `what`.
fn verdict<'a>(out: &'a str, what: &str) -> &'a str {
    out.lines()
        .find(|l| {
            ["PASS: ", "FAIL: ", "INDETERMINATE: "]
                .iter()
                .any(|t| l.strip_prefix(t).is_some_and(|r| r.starts_with(what)))
        })
        .unwrap_or_else(|| panic!("no verdict for `{what}` in:\n{out}"))
}

/// A printed M6 screw (hex head, shoulder, 5 mm of thread) screwed into a block, its
/// shoulder seated on the block's top: a mechanism design. `EXTRA` adds statements.
const SCREWED: &str = r#"
fn main() {
    process fdm;
    let hole = move(rotate(printed_thread_hole(6mm, 1mm, 8mm), 1, 0, 0, 180deg), 10mm, 10mm, 12mm);
    let block = cut(box(20mm, 20mm, 12mm), hole);
    let thread = printed_thread(6mm, 1mm, 5mm);
    let shoulder = move(cylinder(7mm, 4.2mm, datum_z()), 0mm, 0mm, -4.2mm);
    let bolt = fuse(move(extrude(regular_profile(6, 10mm), 4mm, datum_z()), 0mm, 0mm, -8.2mm), shoulder, thread);
    screw(hole, thread);
    EXTRA
}
"#;

// Value: protects=an `interference(x)` report on a union of assembly members (measured as the
// flat compound of its leaf members) names each overlapping solid by the members it lies in;
// fails_when=the flat compound's paths are decoded with the NESTED union tree, so the second
// board reads as the group `bretter` and the third as the unnamed root; why_new=no test put
// `interference(x)` on a nested union of a mechanism's members; seam=none; no_claim=the
// verdict (it was right before)
#[test]
fn an_interference_report_on_a_union_of_members_names_its_leaves() {
    let dir = scratch("flat_names");
    let src = SCREWED.replace(
        "EXTRA",
        "let kopf = move(box(5mm, 5mm, 5mm), 40mm, 0mm, 0mm);
    let brett = move(box(5mm, 5mm, 5mm), 60mm, 0mm, 0mm);
    let brett2 = move(box(5mm, 5mm, 5mm), 62mm, 0mm, 0mm);
    let bretter = union(brett, brett2);
    let teile = union(kopf, bretter);
    obligation(interference(teile) <= 0.0, fdm);
    let demo = assembly(block, bolt, kopf, brett, brett2);
    emit demo;",
    );
    let f = write(&dir, "names.datum", &src);
    let (code, out) = run(&["verify", &f]);
    let line = verdict(&out, "interference(teile)");
    assert!(line.starts_with("FAIL: "), "{out}");
    assert!(line.contains("bretter/brett <-> bretter/brett2: 75mm³"), "{line}");
    assert_eq!(code, Some(1), "{out}");
}

/// A printed M6 screw whose head is a 30 mm LEVER (along x at its modeled angle) screwed
/// into a 20 mm block at (10, 10); a wall 2 mm off the block's +y face, 10 mm from the
/// lever at its modeled angle — but within the lever's reach once it turns (its turn
/// envelope reaches y = 25.1). `EXTRA` adds statements.
const LEVER: &str = r#"
fn main() {
    process fdm;
    let hole = move(rotate(printed_thread_hole(6mm, 1mm, 8mm), 1, 0, 0, 180deg), 10mm, 10mm, 12mm);
    let block = cut(box(20mm, 20mm, 12mm), hole);
    let thread = printed_thread(6mm, 1mm, 5mm);
    let shoulder = move(cylinder(7mm, 4.2mm, datum_z()), 0mm, 0mm, -4.2mm);
    let lever = fuse(move(box(30mm, 4mm, 4mm), -15mm, -2mm, -8.2mm), shoulder, thread);
    screw(hole, thread);
    let wall = move(box(40mm, 5mm, 30mm), -10mm, 22mm, 0mm);
    EXTRA
}
"#;

// Value: protects=an obligation on the emitted ROOT of a mechanism, measured on the check
// view, reads its screwed parts as their turn envelopes; fails_when=the root's compound
// keeps the screwed lever at its modeled angle (only the members' own entries are
// substituted), so `clearance(demo, wall) >= 1mm` PASSES at 2 mm although the lever, turned,
// reaches into the wall; why_new=no test measured an obligation on the emitted root of a
// screwed design; seam=none; no_claim=the measured value of the overlap
#[test]
fn an_obligation_on_the_emitted_root_reads_its_screwed_parts_at_every_angle() {
    let dir = scratch("root_turned");
    let src = LEVER.replace(
        "EXTRA",
        "let demo = union(block, lever);
    obligation(clearance(demo, wall) >= 1mm, fdm);
    obligation(clearance(block, wall) >= 1mm, fdm);
    emit demo;",
    );
    let f = write(&dir, "root.datum", &src);
    let (code, out) = run(&["verify", &f]);
    assert!(verdict(&out, "clearance(demo, wall)").starts_with("FAIL: "), "{out}");
    // The block alone keeps its 2 mm.
    assert!(
        verdict(&out, "clearance(block, wall)").contains("measured clearance 2mm"),
        "{out}"
    );
    assert_eq!(code, Some(1), "{out}");
}
