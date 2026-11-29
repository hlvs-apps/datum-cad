//! The insertion search withdraws a printed screw along both ways of its axis: out of its
//! hole, and DEEPER through it. Its thread-zone exemption must follow the way it goes — the
//! screw's other material passes the zone below its top going out, above its bottom going
//! deeper.

use std::process::Command;

fn scratch(name: &str) -> std::path::PathBuf {
    let dir = std::env::temp_dir().join(format!("datum_cli_screw_withdrawal_{name}_{}", std::process::id()));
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

/// A printed M6 stud screwed into a through hole of a block, under a bridge of the block 1 mm
/// above it (it cannot come out); `SHANK` is fused onto it above the hole's entry.
const STUD_UNDER_A_BRIDGE: &str = r#"
fn main() {
    process fdm;
    let hole = move(rotate(printed_thread_hole(6mm, 1mm, 12mm), 1, 0, 0, 180deg), 10mm, 10mm, 10mm);
    let posts = fuse(move(box(4mm, 20mm, 6mm), 0mm, 0mm, 10mm), move(box(4mm, 20mm, 6mm), 16mm, 0mm, 10mm));
    let bridge = move(box(20mm, 20mm, 2mm), 0mm, 0mm, 14mm);
    let block = fuse(cut(box(20mm, 20mm, 10mm), hole), posts, bridge);
    let thread = printed_thread(6mm, 1mm, 5mm);
    let stud = SHANK;
    screw(hole, thread);
    let demo = assembly(block, stud);
    emit demo;
}
"#;

// Value: protects=a screw withdrawn DEEPER through its threaded hole is judged with the region
// its other material passes that way: a plain Ø5.3 mm shank (between the hole's minor and the
// thread zone's radius) above the entry cannot follow the thread through the hole, so the stud
// under the bridge has no insertion order; fails_when=the way-out exemption (everything below
// the shank's top) also serves the way deeper, so the shank passes the hole's thread exempted
// and the stud is certified ORDERED, withdrawn down through the block; why_new=screws were only
// withdrawn out of their holes when the exemption was written; seam=none; no_claim=a shank
// wider than the zone (it collides outside the zone either way)
#[test]
fn a_shank_does_not_follow_its_thread_deeper_through_the_hole() {
    let dir = scratch("stud");
    let with_shank = STUD_UNDER_A_BRIDGE.replace("SHANK", "fuse(thread, move(cylinder(5.3mm, 3mm, datum_z()), 0mm, 0mm, -3mm))");
    let f = dir.join("shank.datum");
    std::fs::write(&f, with_shank).expect("write");
    let (code, out) = run(&["assembly", &f.to_string_lossy()]);
    assert!(
        out.contains("PASS: parts #0 / #1 — screwed in"),
        "the stud is seated (its shank above the entry):\n{out}"
    );
    assert!(!out.contains("ORDERED") && out.contains("NO-ORDER"), "the shank cannot pass the thread:\n{out}");
    assert_eq!(code, Some(1), "{out}");
    // The thread alone turns on through the hole and out of its far side.
    let bare = dir.join("bare.datum");
    std::fs::write(&bare, STUD_UNDER_A_BRIDGE.replace("SHANK", "thread")).expect("write");
    let (code, out) = run(&["assembly", &bare.to_string_lossy()]);
    assert!(out.contains("ORDERED: a collision-free insertion order exists"), "{out}");
    assert_eq!(code, Some(0), "{out}");
}
