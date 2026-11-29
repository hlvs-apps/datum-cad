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

/// A lever whose pin (16 mm, 6 mm of it below the plate) turns in a bore of the BASE plate —
/// the pin is on the moving part. `CAP` / `CAP_MEMBER` add a cap glued to a post of the base,
/// 12 mm above the lever: within the 16 mm the pin can rise before it leaves its bore.
const LEVER_ON_BASE: &str = r#"
struct Axle { d: Length }
struct Seat { d: Length }
fn main() {
    process fdm;
    let bore = move(cylinder(7.8mm, 10mm, datum_z()), 10mm, 15mm, 0mm);
    let base = cut(fuse(box(40mm, 30mm, 10mm), move(box(6mm, 30mm, 16mm), 34mm, 0mm, 10mm)), bore);
    let pin = move(cylinder(7mm, 16mm, datum_z()), 0mm, 0mm, -16mm);
    let axle = fuse(move(cylinder(7mm, 0.2mm, datum_z()), 0mm, 0mm, -10mm), pin);
    let lever = fuse(move(box(25mm, 10mm, 4mm), -5mm, -5mm, 0mm), pin);
    pivot(provide(lever.pin, Axle { d: 7mm }, axle), provide(base.bore, Axle { d: 7.8mm }, bore));
    CAP
    let demo = assembly(base, lever CAP_MEMBER);
    emit demo;
}
"#;

// Value: protects=a part whose PIN turns in a bore of the base is proven against sliding off its
// pin both ways, and the slide-off limit is measured for the pin side moving; fails_when=only the
// bore side gets slide-off claims (the free lever passes with no proof), or the pin side's limit
// is the hub's (the captured lever's stop 12 mm up lies past the swapped 10 mm limit and is
// missed); why_new=every pivot so far had its bore on the moving part; seam=none; no_claim=the
// insertion order and the motion sweep
#[test]
fn a_lever_pinned_in_a_base_bore_must_be_stopped_both_ways() {
    let dir = scratch("lever_on_base");
    let free = write(
        &dir,
        "free.datum",
        &LEVER_ON_BASE.replace("    CAP\n", "").replace(" CAP_MEMBER", ""),
    );
    let (code, out) = run(&["assembly", &free]);
    assert_eq!(code, Some(1), "{out}");
    assert!(
        out.contains("NOT RETAINED: part #1 on its pin / guide slide-off — nothing stops it from sliding off its pin / guide this way"),
        "nothing holds the lever down on its pin:\n{out}"
    );
    let capped = write(
        &dir,
        "capped.datum",
        &LEVER_ON_BASE
            .replace(
                "    CAP\n",
                "    provide(base.cap_seat, Seat { d: 1mm }, move(box(1mm, 1mm, 1mm), 34mm, 0mm, 26mm));
    let cap = box(36mm, 30mm, 4mm);
    glue(base.cap_seat, provide(cap.seat, Seat { d: 1mm }, move(box(1mm, 1mm, 1mm), 30mm, 0mm, 0mm)));
",
            )
            .replace(" CAP_MEMBER", ", cap"),
    );
    let (code, out) = run(&["assembly", &capped]);
    assert!(!out.contains("NOT RETAINED"), "{out}");
    assert!(
        out.contains("RETAINED: part #1 on its pin / guide slide-off — stopped by part #0")
            && out.contains("RETAINED: part #1 on its pin / guide slide-off — stopped by part #2"),
        "the plate holds the lever down, the glued cap holds it on its pin:\n{out}"
    );
    assert_eq!(code, Some(0), "{out}");
}

/// A printed bolt screwed sideways into a wall, under a roof and over a floor, with a pillar
/// beyond each straight way out (−X, +Y, −Y): once out of its thread it only gets clear along
/// a horizontal diagonal.
const UNDER_THE_ROOF: &str = r#"
fn main() {
    process fdm;
    let hole = rotate(printed_thread_hole(6mm, 1mm, 8mm), 0, 1, 0, 90deg);
    let wall = cut(move(box(10mm, 20mm, 24mm), 0mm, -10mm, -12mm), hole);
    let floor = move(box(90mm, 140mm, 4mm), -70mm, -70mm, -12mm);
    let roof = move(box(40mm, 60mm, 4mm), -30mm, -30mm, 8mm);
    let p_x = move(box(5mm, 20mm, 24mm), -55mm, -10mm, -12mm);
    let p_y = move(box(30mm, 5mm, 24mm), -25mm, 45mm, -12mm);
    let p_my = move(box(30mm, 5mm, 24mm), -25mm, -50mm, -12mm);
    let frame = fuse(floor, wall, roof, p_x, p_y, p_my);
    let thread = printed_thread(6mm, 1mm, 6mm);
    let bolt = fuse(move(extrude(regular_profile(6, 10mm), 4mm, datum_z()), 0mm, 0mm, -4mm), thread);
    screw(hole, thread);
    let demo = assembly(frame, bolt);
    emit demo;
}
"#;

#[test]
fn a_screw_under_a_roof_leaves_along_a_diagonal() {
    let dir = scratch("roof");
    let f = write(&dir, "roof.datum", UNDER_THE_ROOF);
    let (code, out) = run(&["assembly", &f]);
    assert_eq!(code, Some(0), "{out}");
    assert!(out.contains("ORDERED: a collision-free insertion order exists"), "{out}");
    assert!(
        out.contains("2. Screw `bolt` into `frame` (M6 x 1, about 6 turns, until it seats), moving diagonally toward +X −Y, then 12 mm toward +X into place."),
        "{out}"
    );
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
