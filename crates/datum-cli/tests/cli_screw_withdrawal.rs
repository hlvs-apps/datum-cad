//! The insertion search withdraws a printed screw along both ways of its axis: out of its
//! hole, and DEEPER through it. Its thread-zone exemption must follow the way it goes — the
//! screw's other material passes the zone below its top going out, above its bottom going
//! deeper.

use std::process::Command;

fn scratch(name: &str) -> std::path::PathBuf {
    let dir = std::env::temp_dir().join(format!(
        "datum_cli_screw_withdrawal_{name}_{}",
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
    let with_shank = STUD_UNDER_A_BRIDGE.replace(
        "SHANK",
        "fuse(thread, move(cylinder(5.3mm, 3mm, datum_z()), 0mm, 0mm, -3mm))",
    );
    let f = dir.join("shank.datum");
    std::fs::write(&f, with_shank).expect("write");
    let (code, out) = run(&["assembly", &f.to_string_lossy()]);
    assert!(
        out.contains("PASS: parts #0 / #1 — screwed in"),
        "the stud is seated (its shank above the entry):\n{out}"
    );
    assert!(
        !out.contains("ORDERED") && out.contains("NO-ORDER"),
        "the shank cannot pass the thread:\n{out}"
    );
    assert_eq!(code, Some(1), "{out}");
    // The thread alone turns on through the hole and out of its far side.
    let bare = dir.join("bare.datum");
    std::fs::write(&bare, STUD_UNDER_A_BRIDGE.replace("SHANK", "thread")).expect("write");
    let (code, out) = run(&["assembly", &bare.to_string_lossy()]);
    assert!(
        out.contains("ORDERED: a collision-free insertion order exists"),
        "{out}"
    );
    assert_eq!(code, Some(0), "{out}");
}

/// A plate glued on a base and the imported 20 mm cube (`examples/vendor/cube.step`) glued on
/// the plate — a located design with no printed screw and no mechanism joint.
const GLUED_IMPORT: &str = r#"
struct S { d: Length }
import_geometry cube "vendor/cube.step";
fn main() {
    process fdm;
    let base = box(60mm, 40mm, 10mm);
    let plate = box(20mm, 20mm, 4mm);
    provide(base.top, S { d: 1mm }, move(cylinder(1mm, 0.2mm, datum_z()), 20mm, 10mm, 10mm));
    provide(plate.bottom, S { d: 1mm }, cylinder(1mm, 0.2mm, datum_z()));
    provide(plate.top, S { d: 1mm }, move(cylinder(1mm, 0.2mm, datum_z()), 0mm, 0mm, 4mm));
    provide(cube.seat, S { d: 1mm }, cylinder(1mm, 0.2mm, datum_z()));
    glue(base.top, plate.bottom);
    glue(plate.top, cube.seat);
    let demo = assembly(base, plate, cube);
    emit demo;
}
"#;

// Value: protects=a located design without printed screws or mechanism joints keeps its
// insertion search as before them: the glued-in import is a member of the verified order (it
// comes off first: it blocks the plate under it); fails_when=imports are environment geometry
// in every design, so the cube is absent from the search and the order reads "part #0 (ground)
// -> part #1"; why_new=imports became references with the mechanism connectors, ungated;
// seam=none; no_claim=a mechanism design (imports are references there, LANGUAGE.md §9.5)
#[test]
fn a_legacy_design_mounts_its_glued_import() {
    let dir = scratch("import");
    std::fs::create_dir_all(dir.join("vendor")).expect("vendor dir");
    let examples = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples");
    std::fs::copy(
        examples.join("vendor/cube.step"),
        dir.join("vendor/cube.step"),
    )
    .expect("copy the cube fixture");
    let f = dir.join("glued.datum");
    std::fs::write(&f, GLUED_IMPORT).expect("write");
    let (code, out) = run(&["assembly", &f.to_string_lossy()]);
    assert!(
        out.contains("ORDERED: a collision-free insertion order exists"),
        "{out}"
    );
    assert!(
        out.contains("insertion order: part #0 (ground) -> part #1 -> part #2"),
        "the cube is mounted:\n{out}"
    );
    assert_eq!(code, Some(0), "{out}");
}
