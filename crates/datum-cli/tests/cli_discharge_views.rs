//! Where `datum verify` measures an obligation's operands: on the assembly check view or on
//! the real parts, and in which frame. Requires the default `occt` feature.

use std::process::Command;

fn scratch(name: &str) -> std::path::PathBuf {
    let dir = std::env::temp_dir().join(format!(
        "datum_cli_discharge_views_{name}_{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("scratch dir");
    dir
}

fn run(args: &[&str]) -> (Option<i32>, String) {
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(args)
        .env("NO_COLOR", "1")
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

/// A printed M6 screw (hex head, shoulder, 5 mm of thread) screwed into a block, its
/// shoulder seated on the block's top.
const SCREWED: &str = r#"
fn main() {
    process fdm;
    let hole = move(rotate(printed_thread_hole(6mm, 1mm, 8mm), 1, 0, 0, 180deg), 10mm, 10mm, 12mm);
    let block = cut(box(20mm, 20mm, 12mm), hole);
    let thread = printed_thread(6mm, 1mm, 5mm);
    let shoulder = move(cylinder(7mm, 4.2mm, datum_z()), 0mm, 0mm, -4.2mm);
    let bolt = fuse(move(extrude(regular_profile(6, 10mm), 4mm, datum_z()), 0mm, 0mm, -8.2mm), shoulder, thread);
    screw(hole, thread);
    obligation(interference(bolt, block) <= 0.0, fdm);
    let demo = assembly(block, bolt);
    emit demo;
}
"#;

// Value: protects=an obligation between a `screw` connector's two parts never counts the engaged thread: on the check view the screwed part is measured outside the screw's thread exemption (as the collision check does); fails_when=`interference(bolt, block) <= 0` is measured on the check view as is, where the screw is its major cylinder in the hole's minor bore, so a real printed pair (its flanks apart) FAILS with a thread artefact; why_new=no test put an obligation on a screw pair; seam=none; no_claim=does not pin the real pair's flank gap
#[test]
fn an_obligation_on_a_screw_pair_does_not_count_the_engaged_thread() {
    let dir = scratch("screw_pair");
    let f = write(&dir, "screwed.datum", SCREWED);
    let (code, out) = run(&["verify", &f]);
    assert!(
        out.contains("PASS: interference(bolt, block) <= 0 [fdm] — measured interference 0mm³"),
        "{out}"
    );
    assert!(
        out.contains("obligations: 1 passed, 0 failed, 0 indeterminate"),
        "{out}"
    );
    assert_eq!(code, Some(0), "{out}");
}

/// Two 10 mm cubes 10 mm apart, `a` at the origin and `b` 20 mm along x; `EMIT` is the
/// deliverable (it may move them).
const TWO_CUBES: &str = r#"
fn main() {
    process fdm;
    let a = box(10mm, 10mm, 10mm);
    let c = move(box(10mm, 10mm, 10mm), 0mm, 20mm, 0mm);
    let b = move(box(10mm, 10mm, 10mm), 20mm, 0mm, 0mm);
    obligation(clearance(a, b) >= 15mm, fdm);
    obligation(clearance(a, c) >= 5mm, fdm);
    emit EMIT;
}
"#;

// Value: protects=in a design without connectors an obligation is never measured with its operands where the deliverable does not put them; fails_when=an operand the deliverable moves (`emit union(move(a, 50mm, …), b)`, or `a` inside a moved sub-union, whose member placement is recorded where it was built) is measured at its built pose next to an unmoved one, so `clearance(a, b) >= 15mm` FAILS at 10 mm although the deliverable keeps them 20 mm apart; why_new=no test moved one operand of an obligation in the deliverable; seam=none; no_claim=does not measure the moved pair at the deliverable's pose (it is left indeterminate)
#[test]
fn an_obligation_on_operands_the_deliverable_moves_apart_is_indeterminate() {
    let dir = scratch("frames");
    let unframed = "INDETERMINATE: clearance(a, b) >= 15mm [fdm] — the emitted deliverable places the two operands differently";
    for (name, emit) in [
        ("moved", "union(move(a, 50mm, 0mm, 0mm), b, c)"),
        ("nested", "union(move(union(a, c), 50mm, 0mm, 0mm), b)"),
    ] {
        let f = write(
            &dir,
            &format!("{name}.datum"),
            &TWO_CUBES.replace("EMIT", emit),
        );
        let (code, out) = run(&["verify", &f]);
        assert!(out.contains(unframed), "{name}: {out}");
        assert!(!out.contains("FAIL: clearance(a, b)"), "{name}: {out}");
        assert_eq!(code, Some(3), "{name}: {out}");
    }
    // `a` and `c` moved together are measured where they were built (their gap is the
    // deliverable's); `b` beside them unmoved is not.
    let f = write(
        &dir,
        "nested_pair.datum",
        &TWO_CUBES.replace("EMIT", "union(move(union(a, c), 50mm, 0mm, 0mm), b)"),
    );
    let (_, out) = run(&["verify", &f]);
    assert!(
        out.contains("PASS: clearance(a, c) >= 5mm [fdm] — measured clearance 10mm"),
        "{out}"
    );
    // Both moved alike: measured.
    let f = write(
        &dir,
        "together.datum",
        &TWO_CUBES.replace("EMIT", "move(union(a, b, c), 50mm, 0mm, 0mm)"),
    );
    let (code, out) = run(&["verify", &f]);
    assert!(
        out.contains("FAIL: clearance(a, b) >= 15mm [fdm] — measured clearance 10mm"),
        "{out}"
    );
    assert!(out.contains("PASS: clearance(a, c) >= 5mm"), "{out}");
    assert_eq!(code, Some(1), "{out}");
}
