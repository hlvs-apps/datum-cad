//! Where `datum verify` measures an obligation's operands: on the assembly check view or on
//! the real parts, and in which frame. Requires the default `occt` feature.

use std::process::Command;

fn scratch(name: &str) -> std::path::PathBuf {
    let dir = std::env::temp_dir().join(format!("datum_cli_discharge_views_{name}_{}", std::process::id()));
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

// Value: protects=an obligation between a `screw` connector's two parts is measured on the real printed threads, never on the check view's overlapping thread envelopes; fails_when=conservative_on_check_view sends `interference(bolt, block) <= 0` to the check view, where the screw is its major cylinder in the hole's minor bore, so a real printed pair (its flanks apart) FAILS with a thread artefact; why_new=no test put an obligation on a screw pair; seam=none; no_claim=does not pin the real pair's flank gap
#[test]
fn an_obligation_on_a_screw_pair_is_measured_on_the_real_threads() {
    let dir = scratch("screw_pair");
    let f = write(&dir, "screwed.datum", SCREWED);
    let (code, out) = run(&["verify", &f]);
    assert!(
        out.contains("PASS: interference(bolt, block) <= 0 [fdm] — measured interference 0mm³"),
        "{out}"
    );
    assert!(out.contains("obligations: 1 passed, 0 failed, 0 indeterminate"), "{out}");
    assert_eq!(code, Some(0), "{out}");
}
