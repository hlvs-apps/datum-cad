//! The working pose alone cannot prove a spring can be installed.

#![cfg(feature = "occt")]

use std::process::Command;

const CAPTURED: &str = r#"
struct Seat { d: Length }
fn main() {
    process fdm;
    let post = move(box(8mm, 24mm, 32mm), 40mm, 0mm, 4mm);
    let pin = move(cylinder(13mm, 34mm, datum_z()), 12mm, 12mm, 4mm);
    let base = fuse(box(48mm, 24mm, 4mm), post, pin);
    let hole = move(cylinder(13.6mm, 5mm, datum_z()), 12mm, 12mm, 0mm);
    let cap = cut(box(48mm, 24mm, 4mm), hole);
    let marker = cylinder(1mm, 1mm, datum_z());
    let deck = move(marker, 44mm, 12mm, 36mm);
    let top = move(marker, 44mm, 12mm, 0mm);
    glue(provide(base.deck, Seat { d: 1mm }, deck), provide(cap.deck, Seat { d: 1mm }, top));
    let a = provide(base.spring_seat, Seat { d: 18mm }, pin);
    let b = provide(cap.spring_seat, Seat { d: 18mm }, hole);
    let rod = provide(base.spring_guide, Seat { d: 13mm }, pin);
    let coil = compression_spring(2mm, 16mm, 38mm, 6, spring_wire_dh);
    spring(a, b, coil, spring_rod(rod, 0.7mm));
    emit assembly(base, cap);
}
"#;

fn assemble(src: &str, expected: i32) -> (String, String) {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("mounting.datum");
    std::fs::write(&path, src).unwrap();
    let run = |cmd| {
        let out = Command::new(env!("CARGO_BIN_EXE_datum"))
            .env("DATUM_GATE_CACHE", "off")
            .arg(cmd)
            .arg(&path)
            .output()
            .unwrap();
        (
            out.status.code(),
            String::from_utf8(out.stdout).unwrap(),
            String::from_utf8(out.stderr).unwrap(),
        )
    };
    let (status, out, err) = run("check");
    assert_eq!(status, Some(0), "{out}\n{err}");
    let (status, out, err) = run("assembly");
    assert_eq!(status, Some(expected), "{out}\n{err}");
    (out, err)
}

#[test]
fn captured_rod_coil_is_seated_compressed_and_released_in_order() {
    let (out, _) = assemble(CAPTURED, 0);
    let seat = out
        .find("Seat the relaxed spring #0 on `base` at (12, 12, 4) mm")
        .unwrap();
    let compress = out
        .find("Compress the spring by 6 mm with ≈ 39.79 N")
        .unwrap();
    let secure = out.find("Bond `cap` to `base` with adhesive").unwrap();
    let release = out.find("Release the preload hold on spring #0").unwrap();
    assert!(
        seat < compress && compress < secure && secure < release,
        "{out}"
    );
}

#[test]
fn lip_obstructs_relaxed_entry_only() {
    // The cap's notch clears the obstruction on its approach. The lip sits
    // above even the relaxed coil's seated height, across its entry path.
    let src = CAPTURED
        .replace(
            "let base = fuse(box(48mm, 24mm, 4mm), post, pin);",
            r#"
    let tower = move(box(2mm, 8mm, 50mm), 0mm, 8mm, 3mm);
    let lip = move(box(5mm, 8mm, 4mm), 1mm, 8mm, 49mm);
    let base = fuse(box(48mm, 24mm, 4mm), post, pin, tower, lip);
"#,
        )
        .replace(
            "let cap = cut(box(48mm, 24mm, 4mm), hole);",
            r#"
    let notch = move(box(8mm, 10mm, 6mm), -1mm, 7mm, -1mm);
    let cap = cut(cut(box(48mm, 24mm, 4mm), hole), notch);
"#,
        );
    let (out, err) = assemble(&src, 1);
    assert!(
        out.contains("NO-ORDER") && out.contains("relaxed spring entry"),
        "{out}"
    );
    assert!(err.contains("E0840") && !err.contains("E0839"), "{err}");
}

#[test]
fn sideways_closure_has_no_bounded_compression_stroke() {
    // The cap clears the shortened rod and slides onto its bond from the side.
    let src = CAPTURED.replace("13mm, 34mm", "13mm, 31mm").replace(
        "let marker = cylinder(1mm, 1mm, datum_z());",
        "let marker = rotate(cylinder(1mm, 1mm, datum_z()), 0, 1, 0, 90deg);",
    );
    let (out, err) = assemble(&src, 3);
    assert!(
        out.contains("the seat path is not a traceable coaxial translation"),
        "{out}"
    );
    assert!(err.contains("W0832") && !err.contains("E0840"), "{err}");
}

#[test]
fn brace_that_would_cross_the_installed_coil_goes_in_first() {
    // The brace approaches from the left to bond onto its tower. Its straight
    // path intersects the loaded coil, although the final poses are separate.
    let src = CAPTURED
        .replace(
            "let base = fuse(box(48mm, 24mm, 4mm), post, pin);",
            r#"
    let tower = move(box(2mm, 1.5mm, 24mm), 25mm, 3mm, 3mm);
    let base = fuse(box(48mm, 24mm, 4mm), post, pin, tower);
    let brace = move(box(3mm, 1.5mm, 10mm), 22mm, 3mm, 14mm);
    let locator = rotate(cylinder(1mm, 1mm, datum_z()), 0, 1, 0, 90deg);
    let side = move(locator, 25mm, 4mm, 20mm);
    glue(provide(base.side, Seat { d: 1mm }, side), provide(brace.side, Seat { d: 1mm }, side));
"#,
        )
        .replace("assembly(base, cap)", "assembly(base, brace, cap)");
    let (out, _) = assemble(&src, 0);
    let brace = out.find("Bond `brace` to `base` with adhesive").unwrap();
    let seat = out.find("Seat the relaxed spring #0").unwrap();
    assert!(brace < seat, "{out}");
}

#[test]
fn spring_mounting_tracks_members_beyond_a_machine_word() {
    // Put the closer after member 64 so its seat and withdrawal still have to
    // be represented in the same search state as the rest of the assembly.
    let src = CAPTURED.replace(
        "emit assembly(base, cap);",
        r#"
    let tabs = [move(box(2mm, 2mm, 2mm), 52mm + i * 4mm, 0mm, 0mm) for i in 0..68];
    for i in 0..68 {
        let locator = move(marker, 52mm + i * 4mm, 0mm, 0mm);
        glue(provide(base.tab, Seat { d: 1mm }, locator),
             provide(tabs[i].mount, Seat { d: 1mm }, locator));
    }
    emit assembly(base, ..tabs, cap);
"#,
    );
    let (out, _) = assemble(&src, 0);
    assert!(
        out.contains("Release the preload hold on spring #0"),
        "{out}"
    );
}

#[test]
fn spring_preload_and_printed_screw_dovetail_mount_in_one_assembly() {
    let lap = include_str!("../../../examples/lap_dovetail_block.datum");
    let extras = lap
        .split_once("fn main() {\n    process fdm;")
        .unwrap()
        .1
        .split_once("    emit assembly")
        .unwrap()
        .0;
    let src = CAPTURED.replace(
        "    emit assembly(base, cap);",
        &format!(
            "{extras}\n
    let floor_side = move(rotate(cylinder(1mm, 1mm, datum_z()), 0, 1, 0, 90deg), 0mm, 12mm, 1mm);
    let lap_side = move(rotate(cylinder(1mm, 1mm, datum_z()), 0, 1, 0, 90deg), 42mm, 12mm, 1mm);
    glue(provide(base.mount, Seat {{ d: 1mm }}, floor_side),
         provide(lower_half.mount, Seat {{ d: 1mm }}, lap_side));
    emit assembly(base, cap, lower_half, upper_half, schraube_1, schraube_2);"
        ),
    );
    let helper = lap
        .split_once("struct Schraube")
        .unwrap()
        .1
        .split_once("fn main()")
        .unwrap()
        .0;
    let src = format!("struct Schraube{helper}{src}");
    let (out, _) = assemble(&src, 0);
    assert!(
        out.contains("ORDERED: a collision-free insertion order exists"),
        "{out}"
    );
    let mounting = out
        .split_once("Mounting instructions (verified order):")
        .unwrap()
        .1;
    let preload = mounting.find("Compress the spring").unwrap();
    let closure = mounting.find("Bond `cap`").unwrap();
    let release = mounting.find("Release the preload hold").unwrap();
    let tail = mounting.find("dovetail tail").unwrap();
    let screw = mounting.find("Screw `schraube_1`").unwrap();
    assert!(
        preload < closure && closure < release && tail < screw,
        "{mounting}"
    );
}

#[test]
fn environment_over_the_closing_member_is_no_obstacle_to_mounting() {
    // A reference drawn right over the cap (as a machine's string is drawn at one pose) is
    // environment: not mounted, so — as in the rigid order search — it is no obstacle either.
    // The cap still closes the spring straight down, and the order is found.
    let src = CAPTURED.replace(
        "emit assembly(base, cap);",
        r#"
    let string = reference(move(box(60mm, 30mm, 2mm), -6mm, -3mm, 41mm));
    let knot = move(marker, 44mm, 12mm, 41mm);
    attach(provide(base.string, Seat { d: 1mm }, knot),
           provide(string.knot, Seat { d: 1mm }, knot));
    emit assembly(base, cap, string);
"#,
    );
    let (out, err) = assemble(&src, 0);
    assert!(!err.contains("W0832"), "{out}\n{err}");
    let mounting = out
        .split_once("Mounting instructions (verified order):")
        .unwrap()
        .1;
    assert!(
        mounting.contains("Release the preload hold on spring #0"),
        "{mounting}"
    );
    assert!(!mounting.contains("`string`"), "{mounting}");
}

// Value: protects=a member inserted after a compression spring, straight down through the coil
// (its round shank clears the coil, its box's corners do not), is no obstacle: the order is found
// with the plug last; fails_when=the general-spring approach check keeps the swept box's verdict
// (no certified sweep, `approach_meets`) and reports "later approach ... meets the spring
// envelope" / no order; why_new=no test withdrew a member through an installed coil; seam=none;
// no_claim=torsion springs' leg-frame path and the approach memo's reuse across orders.
#[test]
fn a_plug_inserted_through_the_installed_coil_is_no_obstacle() {
    let src = CAPTURED
        .replace(
            "let base = fuse(box(48mm, 24mm, 4mm), post, pin);",
            "let base = fuse(box(48mm, 24mm, 4mm), post);",
        )
        .replace(
            "let rod = provide(base.spring_guide, Seat { d: 13mm }, pin);\n",
            "",
        )
        .replace(
            "spring(a, b, coil, spring_rod(rod, 0.7mm));",
            "spring(a, b, coil);",
        )
        .replace(
            "emit assembly(base, cap);",
            r#"
    let shank = move(cylinder(13mm, 30mm, datum_z()), 12mm, 12mm, -26mm);
    let head = move(cylinder(24mm, 3mm, datum_z()), 12mm, 12mm, 4mm);
    let plug = fuse(shank, head);
    let rim = move(marker, 12mm, 3mm, 4mm);
    glue(provide(cap.plug, Seat { d: 1mm }, rim), provide(plug.cap, Seat { d: 1mm }, rim));
    emit assembly(base, cap, plug);
"#,
        );
    assert!(!src.contains("spring_rod"), "{src}");
    // The plug is authored in the cap's frame (both glue locators are `rim`, on the cap's top
    // face): its shank runs from 26 mm below the cap through the cap's hole into the coil. A
    // 20 mm shank there overlaps the spring (E0839), so the plug really is in the coil.
    let (out, err) = assemble(&src, 0);
    assert!(!err.contains("W0832"), "{out}\n{err}");
    assert!(!out.contains("meets the spring envelope"), "{out}");
    let release = out.find("Release the preload hold on spring #0").unwrap();
    let plug = out
        .find("Bond `plug` to `cap` with adhesive, moving down (−Z).")
        .unwrap();
    assert!(release < plug, "{out}");
}

#[test]
fn mounting_sweeps_an_attached_reference_with_its_owner() {
    // The carried claim can only enter along X from the left: the post
    // blocks the other side. The seated claim clears the installed spring,
    // but that spring crosses the claim's approach.
    let src = CAPTURED.replace(
        "emit assembly(base, cap);",
        r#"
    let tab = move(box(2mm, 1mm, 4mm), 24mm, 22.5mm, 14mm);
    let envelope = reference(move(box(2mm, 1mm, 4mm), 24mm, 19.5mm, 14mm));
    let side = move(rotate(marker, 0, 1, 0, 90deg), 24mm, 23mm, 15mm);
    glue(provide(base.side, Seat { d: 1mm }, side),
         provide(tab.side, Seat { d: 1mm }, side));
    attach(provide(tab.claim, Seat { d: 1mm }, side),
           provide(envelope.mount, Seat { d: 1mm }, side));
    emit assembly(base, tab, cap, envelope);
"#,
    );
    let (out, _) = assemble(&src, 0);
    let mounting = out
        .split_once("Mounting instructions (verified order):")
        .unwrap()
        .1;
    let tab = mounting.find("Bond `tab`").unwrap();
    let seat = mounting.find("Seat the relaxed spring").unwrap();
    assert!(tab < seat, "{mounting}");
    assert!(!mounting.contains("`envelope`"), "{mounting}");

    // The same claim stays at its solved pose when attached to the ground.
    // The tab then approaches without it and may go in after the spring.
    let stationary = src.replace("provide(tab.claim", "provide(base.claim");
    let (out, _) = assemble(&stationary, 0);
    let mounting = out
        .split_once("Mounting instructions (verified order):")
        .unwrap()
        .1;
    let tab = mounting.find("Bond `tab`").unwrap();
    let seat = mounting.find("Seat the relaxed spring").unwrap();
    assert!(seat < tab, "{mounting}");
    assert!(!mounting.contains("`envelope`"), "{mounting}");
}

#[test]
fn spring_mounting_uses_a_diagonal_after_a_screw_is_disengaged() {
    // The bolt backs out of the side wall before it can turn the corner.
    // The floor, roof and three pillars stop every straight withdrawal.
    let src = CAPTURED.replace(
        "emit assembly(base, cap);",
        r#"
    let tapped = rotate(printed_thread_hole(6mm, 1mm, 8mm), 0, 1, 0, 90deg);
    let wall = cut(move(box(10mm, 20mm, 24mm), 0mm, -10mm, -12mm), tapped);
    let floor = move(box(90mm, 140mm, 4mm), -70mm, -70mm, -12mm);
    let roof = move(box(40mm, 60mm, 4mm), -30mm, -30mm, 8mm);
    let p_x = move(box(5mm, 20mm, 24mm), -55mm, -10mm, -12mm);
    let p_y = move(box(30mm, 5mm, 24mm), -25mm, 45mm, -12mm);
    let p_my = move(box(30mm, 5mm, 24mm), -25mm, -50mm, -12mm);
    let frame = fuse(floor, wall, roof, p_x, p_y, p_my);
    let thread = printed_thread(6mm, 1mm, 6mm);
    let bolt = fuse(move(extrude(regular_profile(6, 10mm), 4mm, datum_z()), 0mm, 0mm, -4mm), thread);
    screw(tapped, thread);
    let base_side = move(marker, 0mm, 24mm, 2mm);
    let frame_side = move(marker, 0mm, -70mm, -10mm);
    glue(provide(base.frame, Seat { d: 1mm }, base_side),
         provide(frame.base, Seat { d: 1mm }, frame_side));
    emit assembly(base, cap, frame, bolt);
"#,
    );
    let (out, _) = assemble(&src, 0);
    let details = out
        .lines()
        .find(|line| line.contains("Screw `bolt` into `frame`"))
        .unwrap();
    assert!(
        details.contains("moving diagonally") && details.contains("then 12 mm toward +X"),
        "{out}"
    );
}

#[test]
fn spring_mounting_releases_toward_the_lower_limit_of_a_reversed_guide() {
    let source = include_str!("../../../examples/printed_leaf_stem.datum")
        .replace(
            "move(cylinder(5mm, 42mm, datum_z()), 80mm, 12mm, 0mm)",
            "move(rotate(cylinder(5mm, 42mm, datum_z()), 1, 0, 0, 180deg), 80mm, 12mm, 42mm)",
        )
        .replace(
            "move(cylinder(5.5mm, 3mm, datum_z()), 80mm, 12mm, 0mm)",
            "move(rotate(cylinder(5.5mm, 3mm, datum_z()), 1, 0, 0, 180deg), 80mm, 12mm, 3mm)",
        )
        .replace("25.72mm, 35mm, 35mm", "4mm, 13.28mm, 13.28mm");
    let (out, _) = assemble(&source, 0);
    assert!(
        out.contains("verified stop (9.28 mm opening travel)"),
        "{out}"
    );

    // A separate bonded tab goes on the carriage after the main pad. Its
    // mate is absent during pad insertion, and it clears the seated stop.
    let later_mate = source
        .replace("4mm, 13.28mm, 13.28mm", "4mm, 13.28mm, 4mm")
        .replace(
            "emit assembly(base, pad, keeper);",
            r#"
    let tab = move(box(2mm, 3mm, 2mm), 92mm, 10mm, 0mm);
    let edge = move(rotate(cylinder(1mm, 1mm, datum_z()), 0, 1, 0, 90deg), 92mm, 11mm, 1mm);
    glue(provide(pad.tab, Seat { d: 1mm }, edge), provide(tab.pad, Seat { d: 1mm }, edge));
    emit assembly(base, pad, keeper, tab);
"#,
        );
    let (out, _) = assemble(&later_mate, 0);
    assert!(out.contains("verified stop (0 mm opening travel)"), "{out}");
}

#[test]
fn spring_mounting_can_withdraw_a_headless_screw_through_its_hole() {
    // Material below the seated screw blocks backing it out. Its usual
    // thread-zone proof also covers turning it through the open far end.
    let src = CAPTURED.replace(
        "emit assembly(base, cap);",
        r#"
    let tapped = move(printed_thread_hole(6mm, 1mm, 8mm), 12mm, 31mm, 0mm);
    let collar = cut(move(box(12mm, 14mm, 8mm), 6mm, 24mm, 0mm), tapped);
    let stop = move(box(12mm, 14mm, 4mm), 6mm, 24mm, -6mm);
    let web = move(box(2mm, 14mm, 8mm), 6mm, 24mm, -4mm);
    let frame = fuse(collar, stop, web);
    let stud = printed_thread(6mm, 1mm, 6mm);
    screw(tapped, stud);
    let side = move(rotate(marker, 1, 0, 0, 90deg), 12mm, 24mm, 2mm);
    glue(provide(base.frame, Seat { d: 1mm }, side),
         provide(frame.base, Seat { d: 1mm }, side));
    emit assembly(base, cap, frame, stud);
"#,
    );
    let (out, _) = assemble(&src, 0);
    let line = out
        .lines()
        .find(|line| line.contains("Screw `stud` into `frame`"))
        .unwrap();
    assert!(line.contains("moving down (−Z)"), "{out}");

    // Closing the far end traps the same screw in both directions. The
    // deepest stall should report this measured obstruction, rather than
    // the frame's expected refusal to move while its screw is engaged.
    let trapped = src.replace(
        "let frame = fuse(collar, stop, web);",
        "let lid = move(box(12mm, 14mm, 4mm), 6mm, 24mm, 8mm);
    let frame = fuse(collar, stop, web, lid);",
    );
    let (out, _) = assemble(&trapped, 3);
    assert!(
        out.contains("1 of 3 withdrawals verified before the deepest stall")
            && out.contains(
                "thread clearance for `stud` (member #3) in `frame` (member #2) is traced"
            )
            && out.contains("its withdrawal collides with `frame` (member #2)"),
        "{out}",
    );
}

#[test]
fn continuous_second_leg_distinguishes_a_box_overlap_from_a_spring_hit() {
    use datum_core::discharge::Status;
    use datum_core::geom::GeometryBackend;
    use datum_core::insertion::continuous_translation_status;

    let mut backend = datum_occt::OcctBackend::new();
    let screw = backend.cylinder(2.0, 3.0).unwrap();
    // Geometry starts at the bend. The box of the whole diagonal leg would
    // include both springs, but only the thin in-path spring is hit.
    let screw = backend.translate(screw, -10.0, -10.0, 0.0).unwrap();
    let screw_box = backend.measure_bbox_tight(screw).unwrap();
    let h = std::f64::consts::FRAC_1_SQRT_2;
    let axis = [h, h, 0.0];
    let length = 20.0 / h;
    for (x, y, d, expected) in [
        (-5.0, 5.0, 2.0, Status::Pass),
        (-3.125, -3.125, 0.04, Status::Fail),
    ] {
        let spring = backend.cylinder(d, 1.0).unwrap();
        let spring = backend.translate(spring, x, y, 1.0).unwrap();
        let spring_box = backend.measure_bbox_tight(spring).unwrap();
        assert_eq!(
            continuous_translation_status(
                &mut backend,
                screw,
                spring,
                (screw_box, spring_box),
                axis,
                length,
            ),
            expected,
        );
    }
}
