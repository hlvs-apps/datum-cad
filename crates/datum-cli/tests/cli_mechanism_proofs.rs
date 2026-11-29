//! Mechanism proofs with the real kernel (`datum assembly`) that must never pass on what the
//! finished geometry does not show: a printed screw's thread-zone exemption covers its
//! thread only.

use std::process::Command;

fn scratch(name: &str) -> std::path::PathBuf {
    let dir = std::env::temp_dir().join(format!("datum_cli_mechanism_proofs_{name}_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("scratch dir");
    dir
}

fn run(args: &[&str]) -> (Option<i32>, String) {
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(args)
        .env("NO_COLOR", "1")
        .env("DATUM_GATE_CACHE", "off")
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

/// A link turning on the shoulder of a printed M6 screw screwed into a block; `EXTRA` is
/// fused into the bolt next to its thread (`""`: nothing).
const SCREWED_LINK: &str = r#"
struct Axle { d: Length }
fn main() {
    process fdm;
    let hole = move(rotate(printed_thread_hole(6mm, 1mm, 8mm), 1, 0, 0, 180deg), 10mm, 10mm, 12mm);
    let block = cut(box(20mm, 20mm, 12mm), hole);
    let thread = printed_thread(6mm, 1mm, 5mm);
    let shoulder = move(cylinder(7mm, 4.2mm, datum_z()), 0mm, 0mm, -4.2mm);
    let bolt = fuse(move(extrude(regular_profile(6, 10mm), 4mm, datum_z()), 0mm, 0mm, -8.2mm), shoulder, thread EXTRA);
    screw(hole, thread);
    let bore = cylinder(7.4mm, 4mm, datum_z());
    let link = cut(move(box(30mm, 10mm, 4mm), -5mm, -5mm, 0mm), bore);
    pivot(provide(bolt.shoulder, Axle { d: 7mm }, shoulder), provide(link.bore, Axle { d: 7.4mm }, bore));
    let demo = assembly(block, bolt, link);
    emit demo;
}
"#;

// Value: protects=a printed screw's thread-zone exemption covers only overlap by its THREAD:
// material fused next to the thread inside the zone (its grooves filled) still meets the hole
// part, in the collision check and in the insertion search; fails_when=the whole zone is
// exempted (the screw with a Ø5.5 / Ø5.4 mm filler reads "screwed in", ORDERED, exit 0), or
// the exemption also drops a pilot inside the hole's minor bore; why_new=no test put
// non-thread material inside a thread zone; seam=none; no_claim=a screwed part whose material
// cannot be bounded (W0771: no exemption, the pair indeterminate) and a hole whose thread is
// refilled with a ring
#[test]
fn a_screw_whose_grooves_are_filled_collides_with_its_hole() {
    let dir = scratch("filled");
    for filler in ["5.5mm", "5.4mm"] {
        let src = SCREWED_LINK.replace(" EXTRA", &format!(", cylinder({filler}, 5mm, datum_z())"));
        let f = write(&dir, "filled.datum", &src);
        let (code, out) = run(&["assembly", &f]);
        assert_eq!(code, Some(1), "Ø{filler}:\n{out}");
        assert!(
            out.contains("FAIL: parts #0 / #1")
                && out.contains("inside the thread zone the screw meets its hole part with more than its thread"),
            "Ø{filler}: the filled grooves meet the hole's thread:\n{out}"
        );
        assert!(!out.contains("screwed in"), "Ø{filler}:\n{out}");
        assert!(
            out.contains("NO-ORDER") && !out.contains("ORDERED"),
            "Ø{filler}: a screw with filled grooves cannot be screwed in:\n{out}"
        );
    }
    // The real screw, and one with a pilot inside the hole's minor bore (Ø5.17 mm) past the
    // thread's end, stay clear.
    for extra in ["", ", move(cylinder(5mm, 2mm, datum_z()), 0mm, 0mm, 5mm)"] {
        let f = write(&dir, "clear.datum", &SCREWED_LINK.replace(" EXTRA", extra));
        let (code, out) = run(&["assembly", &f]);
        assert_eq!(code, Some(0), "extra `{extra}`:\n{out}");
        assert!(out.contains("PASS: parts #0 / #1 — screwed in: overlap only inside the thread zone"), "{out}");
        assert!(out.contains("ORDERED: a collision-free insertion order exists"), "{out}");
    }
}
