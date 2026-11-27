//! Mechanism assemblies with the real kernel (`datum assembly` / `datum export`): the printed
//! screw's thread zone, retention of a hub on its pin, the motion sweep, the mounting
//! instructions written from the verified order, and the grouped export.

use std::process::Command;

fn scratch(name: &str) -> std::path::PathBuf {
    let dir = std::env::temp_dir().join(format!("datum_cli_mechanism_{name}_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("scratch dir");
    dir
}

/// A link turning on the shoulder of a printed M6 screw screwed into a block.
fn pivot_demo(thread_len: &str) -> String {
    format!(
        r#"
struct Axle {{ d: Length }}
fn main() {{
    process fdm;
    let hole = move(rotate(printed_thread_hole(6mm, 1mm, 8mm), 1, 0, 0, 180deg), 10mm, 10mm, 12mm);
    let block = cut(box(20mm, 20mm, 12mm), hole);
    let thread = printed_thread(6mm, 1mm, {thread_len});
    let shoulder = move(cylinder(7mm, 4.2mm, datum_z()), 0mm, 0mm, -4.2mm);
    let bolt = fuse(move(extrude(regular_profile(6, 10mm), 4mm, datum_z()), 0mm, 0mm, -8.2mm), shoulder, thread);
    screw(hole, thread);
    let bore = cylinder(7.4mm, 4mm, datum_z());
    let link = cut(move(box(30mm, 10mm, 4mm), -5mm, -5mm, 0mm), bore);
    pivot(provide(bolt.shoulder, Axle {{ d: 7mm }}, shoulder), provide(link.bore, Axle {{ d: 7.4mm }}, bore));
    let demo = assembly(block, bolt, link);
    emit demo;
}}
"#
    )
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

#[test]
fn a_screwed_link_mounts_in_a_verified_order() {
    let dir = scratch("pivot");
    let f = write(&dir, "pivot.datum", &pivot_demo("5mm"));
    let (code, out) = run(&["assembly", &f]);
    assert_eq!(code, Some(0), "{out}");
    assert!(out.contains("screwed in: overlap only inside the thread zone"), "{out}");
    assert!(out.contains("stopped by part #0") && out.contains("stopped by part #1"), "the link is held by the block and the screw head:\n{out}");
    assert!(out.contains("Mounting instructions (verified order):"), "{out}");
    assert!(out.contains("2. Put `link` in place"), "{out}");
    assert!(out.contains("3. Screw `bolt` into `block` (M6 x 1, about 5 turns, until it seats)"), "{out}");
    assert!(out.contains("`bolt` is also the pivot pin of `link`"), "{out}");
}

#[test]
fn a_thread_running_past_its_blind_hole_collides() {
    let dir = scratch("blind");
    let f = write(&dir, "blind.datum", &pivot_demo("10mm"));
    let (code, out) = run(&["assembly", &f]);
    assert_eq!(code, Some(1), "{out}");
    assert!(out.contains("OUTSIDE the thread zone"), "{out}");
}

const FOURBAR: &str = r#"
struct Pin { d: Length }
fn crank() -> (Solid, Solid, Solid) {
    let bore = move(cylinder(6.4mm, 5mm, datum_z()), 0mm, 0mm, -0.5mm);
    let pin = move(rotate(cylinder(6mm, 4mm, datum_z()), 0, 0, 1, -90deg), 30mm, 0mm, 4mm);
    let bar = cut(move(box(40mm, 10mm, 4mm), -5mm, -5mm, 0mm), bore);
    return (fuse(bar, pin), bore, pin);
}
fn main() {
    process fdm;
    let pin1 = rotate(cylinder(6mm, 9mm, datum_z()), 0, 0, 1, 90deg);
    let pin2 = move(rotate(cylinder(6mm, 9mm, datum_z()), 0, 0, 1, 90deg), 40mm, 0mm, 0mm);
    let base = fuse(move(box(60mm, 20mm, 3mm), -10mm, -10mm, -3mm), pin1, pin2, POST);
    let (k1, b1, p1) = crank();
    let (k2, b2, p2) = crank();
    let c1 = move(cylinder(6.4mm, 5mm, datum_z()), 0mm, 0mm, -0.5mm);
    let c2 = move(cylinder(6.4mm, 5mm, datum_z()), 40mm, 0mm, -0.5mm);
    let koppel = cut(cut(move(box(50mm, 10mm, 4mm), -5mm, -5mm, 0mm), c1), c2);
    pivot(provide(base.pin1, Pin { d: 6mm }, pin1), provide(k1.bore, Pin { d: 6.4mm }, b1), -30deg, 60deg);
    pivot(provide(base.pin2, Pin { d: 6mm }, pin2), provide(k2.bore, Pin { d: 6.4mm }, b2));
    pivot(provide(k1.pin, Pin { d: 6mm }, p1), provide(koppel.b1, Pin { d: 6.4mm }, c1));
    pivot(provide(k2.pin, Pin { d: 6mm }, p2), provide(koppel.b2, Pin { d: 6.4mm }, c2));
    let linkage = assembly(base, k1, k2, koppel);
    emit linkage;
}
"#;

#[test]
fn the_motion_sweep_finds_a_collision_inside_the_range() {
    let dir = scratch("motion");
    // Free over its range.
    let clear = write(&dir, "clear.datum", &FOURBAR.replace(", POST", ""));
    let (_, out) = run(&["assembly", &clear]);
    assert!(out.contains("PASS: motion of pivot #0 from -30.00° to 60.00°"), "{out}");
    // A post the crank only reaches at about 45°.
    let post = write(&dir, "post.datum", &FOURBAR.replace("POST", "move(box(4mm, 4mm, 12mm), -27mm, 16mm, 0mm)"));
    let (code, out) = run(&["assembly", &post]);
    assert_eq!(code, Some(1), "{out}");
    assert!(out.contains("FAIL: motion of pivot #0"), "{out}");
    assert!(out.contains("collide at driver"), "{out}");
}

#[test]
fn the_export_writes_the_global_step_and_each_distinct_part_once() {
    let dir = scratch("export");
    let f = write(&dir, "linkage.datum", &FOURBAR.replace(", POST", ""));
    let outdir = dir.join("out");
    let (code, out) = run(&["export", &f, "-o", outdir.to_str().unwrap()]);
    assert_eq!(code, Some(0), "{out}");
    assert!(out.contains("part `k1` × 2"), "the two identical cranks are one file:\n{out}");
    assert!(out.contains("assembly `linkage`"), "{out}");
    assert!(outdir.join("linkage.step").exists());
    assert!(!outdir.join("k2.step").exists());
}
