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

// Value: protects=a turning screw under a roof backs out only as far as its thread needs (plus
// 1 mm) and then leaves sideways, so the order is found; fails_when=the bent candidates keep only
// the member's own extent + 2 mm as first leg (the head hits the roof) and the search stalls;
// why_new=no test had room for the unscrewing but not for a full-length first leg; seam=none;
// no_claim=fasteners with several screws, or with a thread that does not turn.
#[test]
fn spring_mounting_backs_a_screw_out_of_its_thread_and_then_aside() {
    let roofed = |roof: &str| {
        CAPTURED.replace(
            "emit assembly(base, cap);",
            &r#"
    let tapped = rotate(printed_thread_hole(6mm, 1mm, 6mm), 1, 0, 0, 180deg);
    let plate = cut(move(box(24mm, 24mm, 6mm), -12mm, -12mm, -6mm), tapped);
    let roof = move(box(16mm, 16mm, 3.5mm), -8mm, -8mm, ROOF);
    let pillar = move(box(6mm, 16mm, 22mm), -14mm, -8mm, -6mm);
    let frame = fuse(plate, roof, pillar);
    let thread = printed_thread(6mm, 1mm, 6mm);
    let bolt = fuse(move(extrude(regular_profile(6, 10mm), 4mm, datum_z()), 0mm, 0mm, -4mm), thread);
    screw(tapped, thread);
    let base_side = move(marker, 24mm, 0mm, 2mm);
    let frame_side = move(marker, 0mm, 12mm, -3mm);
    glue(provide(base.frame, Seat { d: 1mm }, base_side),
         provide(frame.base, Seat { d: 1mm }, frame_side));
    emit assembly(base, cap, frame, bolt);
"#
            .replace("ROOF", roof),
        )
    };
    // The head is 0.5 mm under the roof once the thread is out (+ 1 mm).
    let (out, _) = assemble(&roofed("12.5mm"), 0);
    let line = out
        .lines()
        .find(|line| line.contains("Screw `bolt` into `frame`"))
        .unwrap();
    assert!(
        line.contains("moving toward −X, then 8 mm down (−Z) into place"),
        "{out}"
    );

    // Under a lower roof the thread cannot come out at all: still no order.
    let (out, err) = assemble(&roofed("9.5mm"), 3);
    assert!(
        out.contains("1 of 3 withdrawals verified before the deepest stall")
            && out.contains("its withdrawal collides with `frame` (member #2)"),
        "{out}"
    );
    assert!(err.contains("W0832"), "{err}");
}

// Value: protects=a fastener exit's sideways leg never drags the screw's unthreaded pilot,
// still in the hole once the thread is out, through the hole's thread teeth (whose zone is
// exempt only for the axial unscrewing); a pilot that is out by then still leaves sideways;
// fails_when=the corner leg is swept against the hole part with its thread zone cut away and
// nothing else judges it against the whole part (false ORDERED, "moving toward −X, then 8 mm
// down"); why_new=the fastener-exit test's bolt had no material past its thread; seam=none;
// no_claim=a pilot as wide as the thread (its passage leaves no exempt teeth to cross).
#[test]
fn spring_mounting_fastener_exit_does_not_drag_a_pilot_through_the_thread_teeth() {
    // Under the roof the bolt can only unscrew 8 mm (its thread + 1 mm) and leave sideways.
    // The hole is 16 mm deep and, in its top 8 mm, the frame keeps nothing outside the
    // thread zone but the hole's teeth: only they stand in the pilot's way out.
    let piloted = |pilot: &str| {
        CAPTURED.replace(
            "emit assembly(base, cap);",
            &r#"
    let tapped = rotate(printed_thread_hole(6mm, 1mm, 16mm), 1, 0, 0, 180deg);
    let gap = cut(move(box(24mm, 24mm, 8mm), -12mm, -12mm, -8mm),
                  move(cylinder(5.5mm, 8mm, datum_z()), 0mm, 0mm, -8mm));
    let plate = cut(cut(move(box(24mm, 24mm, 16mm), -12mm, -12mm, -16mm), tapped), gap);
    let roof = move(box(16mm, 16mm, 3.5mm), -8mm, -8mm, 12.5mm);
    let pillar = move(box(6mm, 16mm, 32mm), -14mm, -8mm, -16mm);
    let frame = fuse(plate, roof, pillar);
    let thread = printed_thread(6mm, 1mm, 6mm);
    let pilot = move(cylinder(4.8mm, PILOT, datum_z()), 0mm, 0mm, 6mm);
    let bolt = fuse(move(extrude(regular_profile(6, 10mm), 4mm, datum_z()), 0mm, 0mm, -4mm),
                    thread, pilot);
    screw(tapped, thread);
    let base_side = move(marker, 24mm, 0mm, 2mm);
    let frame_side = move(marker, 0mm, 12mm, -12mm);
    glue(provide(base.frame, Seat { d: 1mm }, base_side),
         provide(frame.base, Seat { d: 1mm }, frame_side));
    emit assembly(base, cap, frame, bolt);
"#
            .replace("PILOT", pilot),
        )
    };
    // A 0.5 mm pilot is out of the hole with the thread: the bolt backs out and leaves.
    let (out, _) = assemble(&piloted("0.5mm"), 0);
    let line = out
        .lines()
        .find(|line| line.contains("Screw `bolt` into `frame`"))
        .unwrap();
    assert!(
        line.contains("moving toward −X, then 8 mm down (−Z) into place"),
        "{out}"
    );

    // A 10 mm pilot is still 8 mm deep in the teeth at the bend: no way out.
    let (out, err) = assemble(&piloted("10mm"), 3);
    assert!(
        !out.contains("ORDERED: a collision-free insertion order exists")
            && !out.contains("Screw `bolt` into `frame`")
            && out.contains("its withdrawal collides with `frame` (member #2)"),
        "{out}"
    );
    assert!(err.contains("W0832"), "{err}");
}

// Value: protects=a split plate screwed together under a roof goes in as ONE pre-assembled unit
// (sideways out of its shelf), its own order (halves, then screws) found on its own;
// fails_when=only single members are withdrawn (no screw can turn out under the roof, no half can
// move while screwed) and the search stalls; why_new=no test needed a subassembly; seam=none;
// no_claim=a unit bound to the ground (it is never a subassembly) or nested units.
#[test]
fn spring_mounting_inserts_a_screwed_split_plate_as_one_unit() {
    let lap = include_str!("../../../examples/lap_dovetail_block.datum");
    let helper = lap
        .split_once("struct Schraube")
        .unwrap()
        .1
        .split_once("fn main()")
        .unwrap()
        .0;
    let body = lap
        .split_once("fn main() {\n    process fdm;")
        .unwrap()
        .1
        .split_once("    emit assembly")
        .unwrap()
        .0;
    let shelf = |walls: &str| {
        format!(
            r#"struct Schraube{helper}
struct Seat {{ d: Length }}
fn main() {{
    process fdm;
    // A shelf beside the spring, under a roof: the split plate lies on its floor, the
    // screws' heads 0.5 mm under the roof (too little to unscrew), open toward -X and -Y.
    let floor = move(box(80mm, 68mm, 4mm), -34mm, -134mm, -4mm);
    let roof = move(box(84mm, 68mm, 4mm), -34mm, -134mm, 14.5mm);
    let wall = move(box(4mm, 68mm, 22.5mm), 46mm, -134mm, -4mm);
    let bridge = move(box(4mm, 67mm, 4mm), 46mm, -66.5mm, 0mm);
    let post = move(box(8mm, 24mm, 32mm), 40mm, 0mm, 4mm);
    let pin = move(cylinder(13mm, 34mm, datum_z()), 12mm, 12mm, 4mm);
    let base = fuse(box(48mm, 24mm, 4mm), post, pin, floor, roof, wall, bridge{walls});
    let hole = move(cylinder(13.6mm, 5mm, datum_z()), 12mm, 12mm, 0mm);
    let cap = cut(box(48mm, 24mm, 4mm), hole);
    let marker = cylinder(1mm, 1mm, datum_z());
    let deck = move(marker, 44mm, 12mm, 36mm);
    let top = move(marker, 44mm, 12mm, 0mm);
    glue(provide(base.deck, Seat {{ d: 1mm }}, deck), provide(cap.deck, Seat {{ d: 1mm }}, top));
    let a = provide(base.spring_seat, Seat {{ d: 18mm }}, pin);
    let b = provide(cap.spring_seat, Seat {{ d: 18mm }}, hole);
    let rod = provide(base.spring_guide, Seat {{ d: 13mm }}, pin);
    let coil = compression_spring(2mm, 16mm, 38mm, 6, spring_wire_dh);
    spring(a, b, coil, spring_rod(rod, 0.7mm));
{body}
    rest(provide(base.shelf, Seat {{ d: 1mm }}, move(marker, 30mm, -100mm, 0mm)),
         provide(lower_half.shelf, Seat {{ d: 1mm }}, move(marker, 30mm, 0mm, 0mm)));
    emit assembly(base, cap, lower_half, upper_half, schraube_1, schraube_2);
}}
"#
        )
    };
    // The plate is free to slide in its shelf, so its statics stay unbounded (W0830, exit 3);
    // the mounting search is decided.
    let (out, err) = assemble(&shelf(""), 3);
    assert!(
        out.contains("ORDERED: a collision-free insertion order exists")
            && out.contains("parts #2, #3, #5, #4 go in pre-assembled"),
        "{out}"
    );
    assert!(!err.contains("W0832"), "{err}");
    let mounting = out
        .split_once("Mounting instructions (verified order):")
        .unwrap()
        .1;
    let pre = mounting
        .find("Pre-assemble `lower_half`, `upper_half`, `schraube_2`, `schraube_1` on their own")
        .unwrap();
    let screw = mounting
        .find("Screw `schraube_1` into `lower_half`")
        .unwrap();
    let unit = mounting
        .find(
            "Insert the pre-assembled group (`lower_half` with 3 more part(s)) as one unit, \
             moving toward +Y.",
        )
        .unwrap();
    let spring = mounting.find("Seat the relaxed spring #0").unwrap();
    assert!(pre < screw && screw < unit && unit < spring, "{mounting}");

    // Walls on the open sides box the plate in: it cannot go in at all, together or not.
    let boxed = shelf(
        ", move(box(88mm, 4mm, 22.5mm), -38mm, -138mm, -4mm), \
         move(box(4mm, 72mm, 22.5mm), -38mm, -138mm, -4mm), \
         move(box(88mm, 4mm, 22.5mm), -38mm, -66mm, -4mm)",
    );
    let (out, err) = assemble(&boxed, 3);
    assert!(
        out.contains("1 of 5 withdrawals verified before the deepest stall")
            && !out.contains("pre-assembled"),
        "{out}"
    );
    assert!(err.contains("W0832"), "{err}");
}

// A printed coil pushes a lid up two guide pins against their heads (the upper end of its
// slides). The pins pass through the lid, so they go in after it.
const HELD_LID: &str = r#"
struct Seat { d: Length }
fn main() {
    process fdm;
    let rod = move(cylinder(16.3mm, 14mm, datum_z()), 15mm, 15mm, 3mm);
    let base = fuse(box(34mm, 30mm, 3mm), rod);
    let bore = move(cylinder(17mm, 4mm, datum_z()), 15mm, 15mm, 0mm);
    let bush1 = move(cylinder(5mm, 4mm, datum_z()), 29mm, 6mm, -0.5mm);
    let bush2 = move(cylinder(5mm, 4mm, datum_z()), 29mm, 24mm, -0.5mm);
    let lid = cut(cut(cut(box(34mm, 30mm, 3mm), bore), bush1), bush2);
    let a = provide(base.spring_seat, Seat { d: 20mm }, rod);
    let b = provide(lid.spring_seat, Seat { d: 20mm }, bore);
    let guide = spring_rod(provide(base.rod, Seat { d: 16.3mm }, rod), 0.6mm);
    let coil = printed_coil(20mm, 3mm, 1.2mm, 14mm, 5, pla, (0, 0, 1));
    spring(a, b, coil, guide);
    let pin1 = move(cylinder(4mm, 16mm, datum_z()), 29mm, 6mm, 3mm);
    let pin2 = move(cylinder(4mm, 16mm, datum_z()), 29mm, 24mm, 3mm);
    let keeper1 = fuse(pin1, move(cylinder(8mm, 4mm, datum_z()), 29mm, 6mm, 18mm));
    let keeper2 = fuse(pin2, move(cylinder(8mm, 4mm, datum_z()), 29mm, 24mm, 18mm));
    let foot1 = move(cylinder(1mm, 1mm, datum_z()), 29mm, 6mm, 3mm);
    let foot2 = move(cylinder(1mm, 1mm, datum_z()), 29mm, 24mm, 3mm);
    glue(provide(base.keeper1, Seat { d: 1mm }, foot1), provide(keeper1.base, Seat { d: 1mm }, foot1));
    glue(provide(base.keeper2, Seat { d: 1mm }, foot2), provide(keeper2.base, Seat { d: 1mm }, foot2));
    let sleeve1 = move(cylinder(5mm, 15.5mm, datum_z()), 29mm, 6mm, -12mm);
    let sleeve2 = move(cylinder(5mm, 15.5mm, datum_z()), 29mm, 24mm, -12mm);
    slide(provide(keeper1.guide, Seat { d: 4mm }, pin1), provide(lid.bush1, Seat { d: 5mm }, sleeve1),
          -2mm, 0mm, 0mm);
    slide(provide(keeper2.guide, Seat { d: 4mm }, pin2), provide(lid.bush2, Seat { d: 5mm }, sleeve2),
          -2mm, 0mm);
    emit assembly(base, lid, keeper1, keeper2);
}
"#;

// Value: protects=a closing member whose end stops arrive after it is HELD in place until the
// last of them is in, and the mounting order says so; fails_when=the closer must be secured when
// it goes in (no hold) and the search stalls with "no secured load path before release", or the
// release step does not say to let the glued keepers' adhesive cure before the push goes onto it;
// why_new=no test had a closer retained only by later parts' end stops; seam=none;
// no_claim=more than one held closer at a time, wire coils (their own rail release).
#[test]
fn spring_mounting_holds_the_closing_member_until_its_end_stops_are_in() {
    let (out, err) = assemble(HELD_LID, 0);
    assert!(
        out.contains("insert parts #1, #2, #3; #1 is held until #3 is in"),
        "{out}"
    );
    assert!(!err.contains("W0832"), "{err}");
    let mounting = out
        .split_once("Mounting instructions (verified order):")
        .unwrap()
        .1;
    let hold = mounting
        .find("HOLD `lid` there until `keeper2` is in (step 5)")
        .unwrap();
    let keeper = mounting.find("5. Push `keeper2` into `lid`").unwrap();
    let release = mounting
        .find(
            "6. Release the hold on `lid`: with `keeper2` in, everything that takes the push of \
             its spring(s) is in place",
        )
        .unwrap();
    assert!(hold < keeper && keeper < release, "{mounting}");
    assert!(!mounting.contains("nothing holds it"), "{mounting}");
    // The keepers are glued to the base: the release puts the spring's push on bonds that
    // must have cured first.
    let release_line = mounting[release..].lines().next().unwrap();
    assert!(
        release_line.contains("allow any adhesive joint carrying the push to cure first"),
        "{mounting}"
    );

    // Heads 0.5 mm above the lid bear on nothing: no measured stop, no hold.
    let open = HELD_LID.replace("18mm));", "18.5mm));");
    assert_ne!(open, HELD_LID);
    let (out, err) = assemble(&open, 3);
    assert!(
        out.contains("2 of 3 withdrawals verified before the deepest stall")
            && out.contains("the closing member has no secured load path before release"),
        "{out}"
    );
    assert!(err.contains("W0832"), "{err}");
}

// One lid on two coils, held down by two headed pins. The first coil stands on the base, the
// second on a loose stand that only the clamp fastens to the base, after the pins are in.
const TWIN_LID: &str = r#"
struct Seat { d: Length }
fn main() {
    process fdm;
    let rod_a = move(cylinder(16.3mm, 14mm, datum_z()), 15mm, 15mm, 3mm);
    let rod_b = move(cylinder(16.3mm, 14mm, datum_z()), 47mm, 15mm, 3mm);
    let base = fuse(move(box(36mm, 40mm, 3mm), 0mm, -10mm, 0mm), rod_a);
    let stand = fuse(move(box(25mm, 40mm, 3mm), 37mm, -10mm, 0mm), rod_b);
    let bore_a = move(cylinder(17mm, 4mm, datum_z()), 15mm, 15mm, 0mm);
    let bore_b = move(cylinder(17mm, 4mm, datum_z()), 47mm, 15mm, 0mm);
    let bush1 = move(cylinder(5mm, 4mm, datum_z()), 31mm, 6mm, -0.5mm);
    let bush2 = move(cylinder(5mm, 4mm, datum_z()), 31mm, 24mm, -0.5mm);
    let lid = cut(cut(cut(cut(box(62mm, 30mm, 3mm), bore_a), bore_b), bush1), bush2);
    let coil = printed_coil(20mm, 3mm, 1.2mm, 14mm, 5, pla, (0, 0, 1));
    spring(provide(base.seat, Seat { d: 20mm }, rod_a), provide(lid.seat_a, Seat { d: 20mm }, bore_a), coil,
           spring_rod(provide(base.rod, Seat { d: 16.3mm }, rod_a), 0.6mm));
    spring(provide(stand.seat, Seat { d: 20mm }, rod_b), provide(lid.seat_b, Seat { d: 20mm }, bore_b), coil,
           spring_rod(provide(stand.rod, Seat { d: 16.3mm }, rod_b), 0.6mm));
    let pin1 = move(cylinder(4mm, 16mm, datum_z()), 31mm, 6mm, 3mm);
    let pin2 = move(cylinder(4mm, 16mm, datum_z()), 31mm, 24mm, 3mm);
    let keeper1 = fuse(pin1, move(cylinder(8mm, 4mm, datum_z()), 31mm, 6mm, 18mm));
    let keeper2 = fuse(pin2, move(cylinder(8mm, 4mm, datum_z()), 31mm, 24mm, 18mm));
    let foot1 = move(cylinder(1mm, 1mm, datum_z()), 31mm, 6mm, 3mm);
    let foot2 = move(cylinder(1mm, 1mm, datum_z()), 31mm, 24mm, 3mm);
    glue(provide(base.keeper1, Seat { d: 1mm }, foot1), provide(keeper1.base, Seat { d: 1mm }, foot1));
    glue(provide(base.keeper2, Seat { d: 1mm }, foot2), provide(keeper2.base, Seat { d: 1mm }, foot2));
    let sleeve1 = move(cylinder(5mm, 15.5mm, datum_z()), 31mm, 6mm, -12mm);
    let sleeve2 = move(cylinder(5mm, 15.5mm, datum_z()), 31mm, 24mm, -12mm);
    slide(provide(keeper1.guide, Seat { d: 4mm }, pin1), provide(lid.bush1, Seat { d: 5mm }, sleeve1),
          -2mm, 0mm, 0mm);
    slide(provide(keeper2.guide, Seat { d: 4mm }, pin2), provide(lid.bush2, Seat { d: 5mm }, sleeve2),
          -2mm, 0mm);
    // the clamp bonds the stand to the base, its arm over the lid and the keepers: it goes in last
    let clamp = fuse(move(box(30mm, 6mm, 3mm), 20mm, -9mm, 3mm), move(box(6mm, 6mm, 20mm), 28mm, -9mm, 3mm),
                     move(box(6mm, 38mm, 3mm), 28mm, -9mm, 23mm));
    let dot1 = move(cylinder(1mm, 1mm, datum_z()), 25mm, -6mm, 3mm);
    let dot2 = move(cylinder(1mm, 1mm, datum_z()), 45mm, -6mm, 3mm);
    glue(provide(base.clamp, Seat { d: 1mm }, dot1), provide(clamp.base, Seat { d: 1mm }, dot1));
    glue(provide(clamp.stand, Seat { d: 1mm }, dot2), provide(stand.clamp, Seat { d: 1mm }, dot2));
    emit assembly(base, stand, lid, keeper1, keeper2, clamp);
}
"#;

/// The mounting instructions of an `assembly` run's output.
fn mounting(out: &str) -> &str {
    out.split_once("Mounting instructions (verified order):")
        .unwrap()
        .1
}

/// The lines of `text` that contain `what`.
fn lines_with<'t>(text: &'t str, what: &str) -> Vec<&'t str> {
    text.lines().filter(|l| l.contains(what)).collect()
}

// Value: protects=a closing member held for two springs is let go ONCE, when the last part that
// either spring waits for is in, and both springs' lines name that part and step; fails_when=each
// spring's own release is printed ("8. Release the hold on `lid`: with `keeper2` in" while the
// second coil still pushes on a loose stand, then again after `clamp`), or a spring whose load path
// is closed at once says "hold until the closure is secured" beside the other's HOLD;
// why_new=every held closer in the tests closed one spring; seam=`mark_holds` on the search's
// releases; no_claim=springs that share a first seat (one release anyway).
#[test]
fn a_closing_member_held_for_two_springs_is_released_once_after_the_last_part() {
    let (out, err) = assemble(TWIN_LID, 0);
    assert!(
        out.contains("insert parts #1, #2, #3, #4, #5; #2 is held until #5 is in\n"),
        "{out}"
    );
    assert!(!err.contains("W0832"), "{err}");
    let steps = mounting(&out);
    let holds = lines_with(steps, "HOLD `lid` there until");
    assert!(
        holds.len() == 2
            && holds[0].starts_with("3. Seat spring #0 on `base`")
            && holds[1].starts_with("4. Seat spring #1 on `stand`")
            && holds
                .iter()
                .all(|l| l.ends_with("HOLD `lid` there until `clamp` is in (step 8).")),
        "{steps}"
    );
    assert!(
        steps.contains("\n7. Push `keeper2` into `lid`")
            && steps.contains("\n8. Bond `clamp` to `base` with adhesive"),
        "{steps}"
    );
    let releases = lines_with(steps, "Release the hold on");
    assert!(
        releases.len() == 1
            && releases[0].starts_with("9. Release the hold on `lid`: with `clamp` in, "),
        "{steps}"
    );

    // The lid bonded to a post of the base instead of pinned: the first spring's load path is
    // closed as the lid goes in, the second's only by the clamp. No end stop is involved.
    let (head, rest) = TWIN_LID.split_once("    let pin1 =").unwrap();
    let (_, tail) = rest.split_once("    // the clamp bonds").unwrap();
    let bonded = format!(
        "{head}    let deck = move(cylinder(1mm, 1mm, datum_z()), 31mm, 4mm, 15mm);
    let under = move(cylinder(1mm, 1mm, datum_z()), 31mm, 4mm, 0mm);
    glue(provide(base.lid, Seat {{ d: 1mm }}, deck), provide(lid.base, Seat {{ d: 1mm }}, under));
    // the clamp bonds{tail}"
    )
    .replace(
        "0mm, -10mm, 0mm), rod_a);",
        "0mm, -10mm, 0mm), rod_a, move(box(4mm, 4mm, 12mm), 29mm, 2mm, 3mm));",
    )
    .replace("lid, keeper1, keeper2, clamp);", "lid, clamp);");
    assert!(bonded.contains("29mm, 2mm, 3mm") && !bonded.contains("keeper1"));
    let (out, _) = assemble(&bonded, 0);
    let steps = mounting(&out);
    assert_eq!(
        lines_with(steps, "HOLD `lid` there until `clamp` is in (step 6).").len(),
        2,
        "{steps}"
    );
    let releases = lines_with(steps, "Release the hold on");
    assert!(
        releases.len() == 1
            && releases[0].starts_with("7. Release the hold on `lid`: with `clamp` in, ")
            && !steps.contains("until the closure is secured")
            && !steps.contains("end stops"),
        "{steps}"
    );
}

// Value: protects=a pad that one leaf pushes against a rail stop only the last part (the keeper)
// brings is held until that part is in, also when the pad's other spring is secured as the pad
// goes in; fails_when=the first declared leaf decides for the pad ("5. Release the preload on
// `pad`" before "6. Bond `keeper`", as printed with exit 0), or a coil beside the leaf says "hold
// until the closure is secured"; why_new=the leaf tests close one leaf per pad, and the kernel-free
// test takes the steps as given; seam=`release_at_stop` in `mark_holds`; no_claim=the other
// declaration order (`springs_on_one_closing_member_are_released_together`).
#[test]
fn a_pad_is_held_for_the_leaf_that_waits_for_its_rail_stop() {
    let example = include_str!("../../../examples/printed_leaf_spring.datum");
    let design = |pad: &str, stand: &str, spring: &str| {
        let src = example
            .replace(
                "cut(cut(move(box(21mm, 20mm, 3mm), 28mm, 0mm, 0mm), bore), slot);",
                &format!(
                    "{pad}
    {stand}
    stand.material = petg;
    stand.print_up = (0, 0, 1);
    glue(provide(stand.pad, Seat {{ d: 1mm }}, move(cylinder(1mm, 1mm, datum_z()), 31.5mm, 39.5mm, 4.5mm)),
         provide(pad.stand, Seat {{ d: 1mm }}, move(cylinder(1mm, 1mm, datum_z()), 31.5mm, 39.5mm, 0mm)));
    {spring}"
                ),
            )
            .replace("assembly(base, pad, keeper)", "assembly(base, stand, pad, keeper)");
        assert!(src.contains(pad) && src.contains("(base, stand, pad"));
        src
    };
    let check = |src: &str, held: &[&str]| {
        let (out, err) = assemble(src, 0);
        assert!(
            out.contains("insert parts #1, #2, #3; #2 is held until #3 is in\n"),
            "{out}"
        );
        assert!(!err.contains("W0832"), "{err}");
        let steps = mounting(&out);
        let keeper = held.len() + 4;
        let until = format!("HOLD `pad` there until `keeper` is in (step {keeper}).");
        let holds = lines_with(steps, &until);
        assert!(
            holds.len() == held.len() && holds.iter().zip(held).all(|(l, h)| l.starts_with(h)),
            "{steps}"
        );
        let releases = lines_with(steps, "elease the ");
        assert!(
            steps.contains(&format!("\n{keeper}. Bond `keeper` to `base`"))
                && releases.len() == 1
                && releases[0].starts_with(&format!(
                    "{}. Release the hold on `pad`: with `keeper` in, ",
                    keeper + 1
                ))
                && !steps.contains("is secured"),
            "{steps}"
        );
    };
    // A second leaf, on a stand bonded to the pad: declared first, so it is spring #0.
    check(
        &design(
            "cut(cut(fuse(move(box(21mm, 60mm, 3mm), 28mm, 0mm, 0mm),
                          move(box(32mm, 30mm, 3mm), 28mm, 30mm, 0mm)), bore), slot);",
            "let leaf2 = move(printed_leaf(18mm, 8mm, 1.2mm, 4mm, 1.5mm, 4mm), 36mm, 45mm, 0mm);
    let stand = fuse(move(box(6mm, 14mm, 8.5mm), 30mm, 38mm, -4mm), leaf2);",
            "let tip2 = move(cylinder(1mm, 1mm, datum_z()), 54mm, 45mm, 0mm);
    leaf_between(leaf2, provide(pad.tip2, Seat { d: 3mm }, tip2));",
        ),
        &["3. Bring `pad` in down (−Z) to preload the integral leaf #0 on `stand` by 1 mm"],
    );
    // A coil on the stand instead: secured with the bond, while the leaf still waits.
    check(
        &design(
            "cut(cut(fuse(move(box(21mm, 60mm, 3mm), 28mm, 0mm, 0mm),
                          move(box(36mm, 32mm, 3mm), 28mm, 29mm, 0mm)), bore), slot);
    let pad = cut(pad, move(cylinder(17mm, 5mm, datum_z()), 50mm, 45mm, -1mm));",
            "let rod = move(cylinder(16.3mm, 13mm, datum_z()), 50mm, 45mm, -7.5mm);
    let stand = fuse(move(box(7mm, 14mm, 15mm), 30mm, 38mm, -10.5mm),
                     move(box(32mm, 32mm, 3mm), 30mm, 29mm, -10.5mm), rod);",
            "let eye = move(cylinder(17mm, 5mm, datum_z()), 50mm, 45mm, 0mm);
    spring(provide(stand.seat, Seat { d: 20mm }, rod), provide(pad.seat, Seat { d: 20mm }, eye),
           printed_coil(20mm, 3mm, 1.2mm, 14mm, 5, pla, (0, 0, 1)),
           spring_rod(provide(stand.rod, Seat { d: 16.3mm }, rod), 0.6mm));",
        ),
        &[
            "3. Seat spring #0 on `stand`",
            "4. Bring `pad` in down (−Z) to preload the integral leaf #1 on `base` by 1 mm",
        ],
    );
}

// Value: protects=a held closing member is released only onto guides that really hold it: the
// finished pin inside its bore (not a declared `slide` between locators) and its spin locked;
// fails_when=`end_stops` accepts a declared slide range end with a bearing face and nothing in
// the bore, or a single round slide; why_new=the hold test had real pins on two slides only;
// seam=none; no_claim=other spin locks than a keyed rail or two slides (they stay unproven).
#[test]
fn a_held_lid_is_released_only_onto_engaged_spin_locked_guides() {
    // The keepers' arms bear on the lid, but no pin is in its bushes: the slides are only
    // declared, so nothing proves the lid stays put sideways once released.
    let pinless = HELD_LID
        .replace(
            "let base = fuse(box(34mm, 30mm, 3mm), rod);",
            "let base = fuse(box(40mm, 30mm, 3mm), rod);",
        )
        .replace(
            "let keeper1 = fuse(pin1, move(cylinder(8mm, 4mm, datum_z()), 29mm, 6mm, 18mm));",
            "let keeper1 = fuse(move(box(4mm, 4mm, 19mm), 35mm, 4mm, 3mm), move(box(14mm, 8mm, 4mm), 25mm, 2mm, 18mm));",
        )
        .replace(
            "let keeper2 = fuse(pin2, move(cylinder(8mm, 4mm, datum_z()), 29mm, 24mm, 18mm));",
            "let keeper2 = fuse(move(box(4mm, 4mm, 19mm), 35mm, 22mm, 3mm), move(box(14mm, 8mm, 4mm), 25mm, 20mm, 18mm));",
        )
        .replace(
            "let foot1 = move(cylinder(1mm, 1mm, datum_z()), 29mm, 6mm, 3mm);",
            "let foot1 = move(cylinder(1mm, 1mm, datum_z()), 37mm, 6mm, 3mm);",
        )
        .replace(
            "let foot2 = move(cylinder(1mm, 1mm, datum_z()), 29mm, 24mm, 3mm);",
            "let foot2 = move(cylinder(1mm, 1mm, datum_z()), 37mm, 24mm, 3mm);",
        );
    assert!(pinless.contains("35mm, 22mm, 3mm") && pinless.contains("37mm, 6mm"));
    let (out, err) = assemble(&pinless, 3);
    assert!(
        !out.contains("ORDERED: a collision-free insertion order exists")
            && out.contains("the closing member has no secured load path before release"),
        "{out}"
    );
    assert!(err.contains("W0832"), "{err}");

    // One slide, the other pin only coaxial: the lid could turn about the slide once released
    // (that design's own motion check fails too, exit 1; the mounting verdict is the point).
    let single = HELD_LID
        .replace(
            "struct Seat { d: Length }",
            "struct Seat { d: Length }\nstruct Bore { d: Length, fit: FitClass }\nstruct Shaft { d: Length, fit: FitClass }",
        )
        .replace(
            "    slide(provide(keeper2.guide, Seat { d: 4mm }, pin2), provide(lid.bush2, Seat { d: 5mm }, sleeve2),\n          -2mm, 0mm);",
            "    connect(provide(lid.bush2, Bore { d: 4mm, fit: H7 }, sleeve2),\n            provide(keeper2.guide, Shaft { d: 4mm, fit: g6 }, pin2));",
        );
    assert!(single.contains("connect(provide(lid.bush2"));
    let (out, _) = assemble(&single, 1);
    assert!(
        !out.contains("ORDERED: a collision-free insertion order exists")
            && out.contains("the closing member has no secured load path before release"),
        "{out}"
    );
}

// A plate under a roof with a socket panel-mounted through it; its nut hangs under the plate.
// Only the two together leave the shelf, toward -Y.
const NUT_SHELF: &str = r#"
struct Seat { d: Length }
struct Panel { d: Length, t: Length }
fn main() {
    process fdm;
    // A shelf under a roof, open toward -Y: two ledges carry a plate, a socket is panel-
    // mounted through it with its nut under the plate.
    let ledge_l = move(box(8mm, 68mm, 4mm), 66mm, -134mm, -4mm);
    let ledge_r = move(box(8mm, 68mm, 4mm), 126mm, -134mm, -4mm);
    let roof = move(box(76mm, 72mm, 3mm), 62mm, -134mm, 7mm);
    let side_l = move(box(4mm, 72mm, 14mm), 62mm, -134mm, -4mm);
    let side_r = move(box(4mm, 72mm, 14mm), 134mm, -134mm, -4mm);
    let back = move(box(76mm, 4mm, 40mm), 62mm, -66mm, -30mm);
    let bridge = move(box(24mm, 8mm, 4mm), 40mm, -66mm, 0mm);
    let arm = move(box(8mm, 62.5mm, 4mm), 40mm, -62mm, 0mm);
    let post = move(box(8mm, 24mm, 32mm), 40mm, 0mm, 4mm);
    let pin = move(cylinder(13mm, 34mm, datum_z()), 12mm, 12mm, 4mm);
    let base = fuse(box(48mm, 24mm, 4mm), post, pin, ledge_l, ledge_r, roof, side_l, side_r,
                    back, bridge, arm RIB);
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

    let plate = cut(move(box(60mm, 60mm, 4mm), 70mm, -130mm, 0mm),
                    move(cylinder(27.8mm, 6mm, datum_z()), 100mm, -100mm, -1mm));
    provide(plate.hole, Panel { d: 27.8mm, t: 4mm }, move(cylinder(2mm, 1mm, datum_z()), 100mm, -100mm, 4mm));
    let socket = fuse(cylinder(34mm, 2.5mm, datum_z()), move(cylinder(27.5mm, 25mm, datum_z()), 0mm, 0mm, -25mm));
    provide(socket.flange, Panel { d: 27.8mm, t: 4mm }, socket);
    let nut = cut(extrude(regular_profile(6, 32mm), 5mm, datum_z()),
                  move(cylinder(27.8mm, 7mm, datum_z()), 0mm, 0mm, -1mm));
    panel_mount(plate.hole, socket.flange, nut);
    rest(provide(base.shelf, Seat { d: 1mm }, move(marker, 72mm, -100mm, 0mm)),
         provide(plate.shelf, Seat { d: 1mm }, move(marker, 72mm, -100mm, 0mm)));
    emit assembly(base, cap, plate, socket);
}
"#;

// Value: protects=the hardware put in while a group is assembled on its own (here a panel nut)
// is swept with the group; fails_when=`withdraw_groups` sweeps only the members, and the group
// is inserted with its nut through a rib that the plate and the socket body clear;
// why_new=the split-plate test's group carries no hardware; seam=none; no_claim=hardware
// carried past an installed general spring (refused, not certified).
#[test]
fn a_pre_assembled_group_carries_its_hardware_through_the_sweep() {
    // The plate rests on its ledges (free to slide: W0830, exit 3); the search is decided.
    let (out, _) = assemble(&NUT_SHELF.replace(" RIB", ""), 3);
    assert!(
        out.contains("ORDERED: a collision-free insertion order exists")
            && out.contains("parts #3, #2 go in pre-assembled"),
        "{out}"
    );
    // Opposed ribs leave the 27.5 mm socket clearance through a 27.6 mm gap.
    // The hex nut is wider in every orientation, even if the group shifts sideways.
    let ribbed = NUT_SHELF.replace(
        " RIB",
        ", move(box(20.2mm, 4mm, 5mm), 66mm, -128mm, -5mm), \
         move(box(20.2mm, 4mm, 5mm), 113.8mm, -128mm, -5mm)",
    );
    let (out, err) = assemble(&ribbed, 3);
    assert!(
        !out.contains("ORDERED: a collision-free insertion order exists")
            && !out.contains("pre-assembled"),
        "{out}"
    );
    assert!(err.contains("W0832"), "{err}");
}

// Value: protects=every bolt of an order is in its steps, where it can go in: two that hold a part of
// a group to a `reference(…)`, which is not on the bench, go in once the group is in its place, through
// holes in the roof; without those holes nothing is ordered; fails_when=the bench search proves their
// way without the reference (ORDERED for bolts nobody can drive) or forgets them (no word of the
// bolts); why_new=in the other groups every piece holds two members; seam=none; no_claim=bolts
// between two parts of the group.
#[test]
fn the_bolts_that_tie_a_group_to_a_reference_go_in_after_it() {
    let bolted = [
        // A shorter socket: the plate is the larger part, so the group starts with it.
        (" RIB", ""),
        (
            "move(cylinder(27.5mm, 25mm, datum_z()), 0mm, 0mm, -25mm)",
            "move(cylinder(27.5mm, 9.5mm, datum_z()), 0mm, 0mm, -9.5mm)",
        ),
        (
            "move(cylinder(27.8mm, 6mm, datum_z()), 100mm, -100mm, -1mm));",
            "fuse(move(cylinder(27.8mm, 6mm, datum_z()), 100mm, -100mm, -1mm), \
             move(cylinder(3.4mm, 6mm, datum_z()), 78mm, -80mm, -1mm), \
             move(cylinder(6.5mm, 3mm, datum_z()), 78mm, -80mm, 2mm), \
             move(cylinder(3.4mm, 6mm, datum_z()), 78mm, -120mm, -1mm), \
             move(cylinder(6.5mm, 3mm, datum_z()), 78mm, -120mm, 2mm)));",
        ),
        (
            "    emit assembly(base, cap, plate, socket);",
            "    let field = reference(cut(move(box(6mm, 60mm, 12mm), 75mm, -130mm, -12mm), \
             fuse(move(cylinder(2.5mm, 14mm, datum_z()), 78mm, -80mm, -13mm), \
             move(cylinder(2.5mm, 14mm, datum_z()), 78mm, -120mm, -13mm))));\n    \
             let at1 = move(marker, 78mm, -80mm, 0mm);\n    \
             let at2 = move(marker, 78mm, -120mm, 0mm);\n    \
             bolt(provide(field.screw1, Seat { d: 3mm }, at1), \
             provide(plate.screw1, Seat { d: 3mm }, at1), cap_screw(M3, 8));\n    \
             bolt(provide(field.screw2, Seat { d: 3mm }, at2), \
             provide(plate.screw2, Seat { d: 3mm }, at2), cap_screw(M3, 8));\n    \
             let stands = move(marker, 78mm, -100mm, -12mm);\n    \
             attach(provide(base.field, Seat { d: 1mm }, stands), \
             provide(field.base, Seat { d: 1mm }, stands));\n    \
             emit assembly(base, cap, plate, socket, field);",
        ),
    ]
    .iter()
    .fold(NUT_SHELF.to_string(), |src, (from, to)| {
        assert_eq!(src.matches(from).count(), 1, "{from}");
        src.replace(from, to)
    });
    let (out, _) = assemble(&bolted, 1);
    assert!(
        !verdict(&out).starts_with("ORDERED:") && out.matches("OBSTRUCTED: fastener").count() == 2,
        "{out}"
    );
    let roof = "move(box(76mm, 72mm, 3mm), 62mm, -134mm, 7mm)";
    assert_eq!(bolted.matches(roof).count(), 1);
    let above = "cylinder(10mm, 5mm, datum_z())";
    let open = format!(
        "cut({roof}, fuse(move({above}, 78mm, -80mm, 6mm), move({above}, 78mm, -120mm, 6mm)))"
    );
    let (out, _) = assemble(&bolted.replace(roof, &open), 0);
    assert!(
        verdict(&out).starts_with("ORDERED:")
            && verdict(&out).contains("parts #2, #3 go in pre-assembled"),
        "{out}"
    );
    let steps = [
        "2. Pre-assemble `plate`, `socket` on their own",
        "3. Mount `socket` through `plate`",
        "5. Insert the pre-assembled group (`plate` with 1 more part(s)) as one unit",
        "6. Put in 2 x ISO 4762 M3x8 and tighten: they hold `plate` to `field`",
    ];
    for step in steps {
        assert!(out.contains(step), "no {step:?}: {out}");
    }
}

// Value: protects=a pre-assembled group's members are certified clear over their WHOLE path,
// not only at its samples (here a 0.4 mm tab on the plate passes under a 0.2 mm rib hanging
// from the roof, midway out of the shelf); fails_when=`withdraw_groups` judges the members on
// the sampled sweeps alone and the tab slips through the rib between two samples (ORDERED);
// why_new=the RIB variant's rib is wider than the sample step; seam=the plate keeps sliding on
// its ledges (the contact split at their plane); no_claim=single-part withdrawals (their own
// sampled sweeps and near-seat refinement) and carried hardware (certified on its own).
#[test]
fn a_pre_assembled_group_cannot_slip_through_a_rib_between_samples() {
    let tabbed = NUT_SHELF.replace(
        "    move(cylinder(27.8mm, 6mm, datum_z()), 100mm, -100mm, -1mm));",
        "    move(cylinder(27.8mm, 6mm, datum_z()), 100mm, -100mm, -1mm));
    let plate = fuse(plate, move(box(11mm, 0.4mm, 2mm), 71mm, -70.4mm, 4mm));",
    );
    assert_ne!(tabbed, NUT_SHELF);
    // The tab alone blocks nothing: the group still slides out on its ledges.
    let (out, _) = assemble(&tabbed.replace(" RIB", ""), 3);
    assert!(
        out.contains("ORDERED: a collision-free insertion order exists")
            && out.contains("parts #3, #2 go in pre-assembled"),
        "{out}"
    );
    // A 0.2 mm rib across the tab's path, at two stations between the sweep's samples.
    for y in ["-100.6mm", "-99.6mm"] {
        let rib = format!(", move(box(12.5mm, 0.2mm, 2.8mm), 70mm, {y}, 4.2mm)");
        let (out, err) = assemble(&tabbed.replace(" RIB", &rib), 3);
        assert!(
            !out.contains("ORDERED: a collision-free insertion order exists")
                && !out.contains("pre-assembled"),
            "rib at {y}: {out}"
        );
        assert!(err.contains("W0832"), "{err}");
    }
}

// Value: protects=a pre-assembled group may slide off a clearance pin of a part that stays: the
// coaxial seat is excused at the seat pose only, as the sampled sweeps excuse it, and the rest
// of that pair's path is still certified continuously (a rib on the pin's part still stalls it);
// fails_when=the continuous group check refuses every coaxially seated pair (W0832 stall), or
// skips the whole pair (the rib slips through between samples); why_new=no group test had a
// coaxial seat on a staying part; seam=`continuous_slide_status`'s seat excuse; no_claim=press
// fits (their overlap persists along the axis) and the pin's own fit (checked at `check`).
#[test]
fn a_pre_assembled_group_slides_off_a_clearance_pin_of_a_staying_part() {
    // The plate hangs on a 3 mm peg of `base` (a 3.4 mm bore, H7/g6) instead of resting on
    // the ledges: free to turn about the peg (loose, exit 1); the mounting verdict is the point.
    let pinned = NUT_SHELF
        .replace(
            "struct Seat { d: Length }\n",
            "struct Seat { d: Length }\nstruct Bore { d: Length, fit: FitClass }\nstruct Shaft { d: Length, fit: FitClass }\n",
        )
        .replace(
            "    let base = fuse(",
            "    let peg = move(rotate(cylinder(3mm, 12mm, datum_z()), 1, 0, 0, 90deg), 110mm, -66mm, 2mm);\n    let base = fuse(",
        )
        .replace("back, bridge, arm RIB);", "back, bridge, arm, peg RIB);")
        .replace(
            "    let plate = cut(move(box(60mm, 60mm, 4mm), 70mm, -130mm, 0mm),\n                    move(cylinder(27.8mm, 6mm, datum_z()), 100mm, -100mm, -1mm));",
            "    let bore = move(rotate(cylinder(3.4mm, 14mm, datum_z()), 1, 0, 0, 90deg), 110mm, -66mm, 2mm);
    let plate = cut(cut(move(box(60mm, 60mm, 4mm), 70mm, -130mm, 0mm),
                        move(cylinder(27.8mm, 6mm, datum_z()), 100mm, -100mm, -1mm)), bore);
    connect(provide(plate.bore, Bore { d: 3mm, fit: H7 }, bore),
            provide(base.peg, Shaft { d: 3mm, fit: g6 }, peg));",
        )
        .replace(
            "    rest(provide(base.shelf, Seat { d: 1mm }, move(marker, 72mm, -100mm, 0mm)),\n         provide(plate.shelf, Seat { d: 1mm }, move(marker, 72mm, -100mm, 0mm)));\n",
            "",
        );
    assert!(pinned.contains("connect(provide(plate.bore") && !pinned.contains("rest("));
    let (out, err) = assemble(&pinned.replace(" RIB", ""), 1);
    assert!(
        out.contains("ORDERED: a collision-free insertion order exists")
            && out.contains("parts #3, #2 go in pre-assembled"),
        "{out}"
    );
    assert!(!err.contains("W0832"), "{err}");
    // A 0.4 mm tab on the plate and a 0.2 mm rib of `base` (the peg's part) across its path,
    // between two samples: still no order.
    let tabbed = pinned.replace(
        "100mm, -100mm, -1mm)), bore);",
        "100mm, -100mm, -1mm)), bore);\n    let plate = fuse(plate, move(box(11mm, 0.4mm, 2mm), 71mm, -70.4mm, 4mm));",
    );
    let rib = ", move(box(12.5mm, 0.2mm, 2.8mm), 70mm, -100.6mm, 4.2mm)";
    let (out, err) = assemble(&tabbed.replace(" RIB", rib), 1);
    assert!(
        !out.contains("ORDERED: a collision-free insertion order exists")
            && !out.contains("pre-assembled"),
        "{out}"
    );
    assert!(err.contains("W0832"), "{err}");
}

// Two lids on their own coils, held down by ONE keeper whose pins go through both.
const TWO_LIDS: &str = r#"
struct Seat { d: Length }
fn main() {
    process fdm;
    let rod_a = move(cylinder(16.3mm, 14mm, datum_z()), 15mm, 15mm, 3mm);
    let rod_b = move(cylinder(16.3mm, 14mm, datum_z()), 50mm, 15mm, 3mm);
    let base = fuse(box(70mm, 30mm, 3mm), rod_a, rod_b);
    let bore_a = move(cylinder(17mm, 4mm, datum_z()), 15mm, 15mm, 0mm);
    let bore_b = move(cylinder(17mm, 4mm, datum_z()), 50mm, 15mm, 0mm);
    let bush1 = move(cylinder(5mm, 4mm, datum_z()), 29mm, 6mm, -0.5mm);
    let bush2 = move(cylinder(5mm, 4mm, datum_z()), 29mm, 24mm, -0.5mm);
    let bush3 = move(cylinder(5mm, 4mm, datum_z()), 64mm, 6mm, -0.5mm);
    let bush4 = move(cylinder(5mm, 4mm, datum_z()), 64mm, 24mm, -0.5mm);
    let lid_a = cut(cut(cut(box(34mm, 30mm, 3mm), bore_a), bush1), bush2);
    let lid_b = cut(cut(cut(move(box(34mm, 30mm, 3mm), 35mm, 0mm, 0mm), bore_b), bush3), bush4);
    let coil = printed_coil(20mm, 3mm, 1.2mm, 14mm, 5, pla, (0, 0, 1));
    spring(provide(base.seat_a, Seat { d: 20mm }, rod_a), provide(lid_a.seat, Seat { d: 20mm }, bore_a), coil,
           spring_rod(provide(base.rod_a, Seat { d: 16.3mm }, rod_a), 0.6mm));
    spring(provide(base.seat_b, Seat { d: 20mm }, rod_b), provide(lid_b.seat, Seat { d: 20mm }, bore_b), coil,
           spring_rod(provide(base.rod_b, Seat { d: 16.3mm }, rod_b), 0.6mm));
    // ONE keeper: four headed pins through both lids, joined by a bar over their heads
    let pin1 = move(cylinder(4mm, 16mm, datum_z()), 29mm, 6mm, 3mm);
    let pin2 = move(cylinder(4mm, 16mm, datum_z()), 29mm, 24mm, 3mm);
    let pin3 = move(cylinder(4mm, 16mm, datum_z()), 64mm, 6mm, 3mm);
    let pin4 = move(cylinder(4mm, 16mm, datum_z()), 64mm, 24mm, 3mm);
    let heads = fuse(move(cylinder(8mm, 4mm, datum_z()), 29mm, 6mm, 18mm),
                     move(cylinder(8mm, 4mm, datum_z()), 29mm, 24mm, 18mm),
                     move(cylinder(8mm, 4mm, datum_z()), 64mm, 6mm, 18mm),
                     move(cylinder(8mm, 4mm, datum_z()), 64mm, 24mm, 18mm));
    let bar = fuse(move(box(4mm, 26mm, 4mm), 27mm, 2mm, 22mm), move(box(4mm, 26mm, 4mm), 62mm, 2mm, 22mm),
                   move(box(39mm, 4mm, 4mm), 27mm, 13mm, 22mm));
    let keeper = fuse(pin1, pin2, pin3, pin4, heads, bar);
    let foot = move(cylinder(1mm, 1mm, datum_z()), 29mm, 6mm, 3mm);
    glue(provide(base.keeper, Seat { d: 1mm }, foot), provide(keeper.base, Seat { d: 1mm }, foot));
    let s1 = move(cylinder(5mm, 15.5mm, datum_z()), 29mm, 6mm, -12mm);
    let s2 = move(cylinder(5mm, 15.5mm, datum_z()), 29mm, 24mm, -12mm);
    let s3 = move(cylinder(5mm, 15.5mm, datum_z()), 64mm, 6mm, -12mm);
    let s4 = move(cylinder(5mm, 15.5mm, datum_z()), 64mm, 24mm, -12mm);
    slide(provide(keeper.g1, Seat { d: 4mm }, pin1), provide(lid_a.b1, Seat { d: 5mm }, s1), -2mm, 0mm, 0mm);
    slide(provide(keeper.g2, Seat { d: 4mm }, pin2), provide(lid_a.b2, Seat { d: 5mm }, s2), -2mm, 0mm);
    slide(provide(keeper.g3, Seat { d: 4mm }, pin3), provide(lid_b.b3, Seat { d: 5mm }, s3), -2mm, 0mm, 0mm);
    slide(provide(keeper.g4, Seat { d: 4mm }, pin4), provide(lid_b.b4, Seat { d: 5mm }, s4), -2mm, 0mm);
    emit assembly(base, lid_a, lid_b, keeper);
}
"#;

// A held lid whose coil guide is its own headed rod, resting on the keeper: it goes in after
// the keeper that releases the lid.
const LATE_GUIDE: &str = r#"
struct Seat { d: Length }
fn main() {
    process fdm;
    let base = box(34mm, 30mm, 3mm);
    // the coil's guide is its own part: a headed rod bonded into the base, its head on the
    // keeper — so it can only go in after the keeper, which releases the held lid
    let shank = move(cylinder(16.3mm, 19mm, datum_z()), 15mm, 15mm, 3mm);
    let rod = fuse(shank, move(cylinder(24mm, 2mm, datum_z()), 15mm, 15mm, 22mm));
    let bore = move(cylinder(17mm, 4mm, datum_z()), 15mm, 15mm, 0mm);
    let bush1 = move(cylinder(5mm, 4mm, datum_z()), 29mm, 6mm, -0.5mm);
    let bush2 = move(cylinder(5mm, 4mm, datum_z()), 29mm, 24mm, -0.5mm);
    let lid = cut(cut(cut(box(34mm, 30mm, 3mm), bore), bush1), bush2);
    let seat = move(cylinder(16.3mm, 1mm, datum_z()), 15mm, 15mm, 3mm);
    let coil = printed_coil(20mm, 3mm, 1.2mm, 14mm, 5, pla, (0, 0, 1));
    spring(provide(base.seat, Seat { d: 20mm }, seat), provide(lid.seat, Seat { d: 20mm }, bore), coil,
           spring_rod(provide(rod.guide, Seat { d: 16.3mm }, shank), 0.6mm));
    // the keeper: two pins through the lid under a plate with a hole for the rod
    let pin1 = move(cylinder(4mm, 16mm, datum_z()), 29mm, 6mm, 3mm);
    let pin2 = move(cylinder(4mm, 16mm, datum_z()), 29mm, 24mm, 3mm);
    let plate = cut(move(box(28mm, 26mm, 4mm), 5mm, 2mm, 18mm), move(cylinder(17mm, 6mm, datum_z()), 15mm, 15mm, 17mm));
    let keeper = fuse(pin1, pin2, plate);
    let foot = move(cylinder(1mm, 1mm, datum_z()), 29mm, 6mm, 3mm);
    glue(provide(base.keeper, Seat { d: 1mm }, foot), provide(keeper.base, Seat { d: 1mm }, foot));
    let rod_foot = move(cylinder(1mm, 1mm, datum_z()), 15mm, 15mm, 3mm);
    glue(provide(base.rod, Seat { d: 1mm }, rod_foot), provide(rod.base, Seat { d: 1mm }, rod_foot));
    let s1 = move(cylinder(5mm, 15.5mm, datum_z()), 29mm, 6mm, -12mm);
    let s2 = move(cylinder(5mm, 15.5mm, datum_z()), 29mm, 24mm, -12mm);
    slide(provide(keeper.g1, Seat { d: 4mm }, pin1), provide(lid.b1, Seat { d: 5mm }, s1), -2mm, 0mm, 0mm);
    slide(provide(keeper.g2, Seat { d: 4mm }, pin2), provide(lid.b2, Seat { d: 5mm }, s2), -2mm, 0mm);
    emit assembly(base, lid, keeper, rod);
}
"#;

// Value: protects=the refusals of a hold: no more than one closing member held at once, and a
// printed coil's guide never put in after its coil's closing member (here: through a keeper
// whose pins go through the lid); fails_when=the two-closer guard in `hold_transition` is
// dropped, or a late guide is certified, and an order is reported; why_new=no test reached
// them; seam=LATE_GUIDE's rod (its head cannot pass the lid) is a proven guide conflict (E0840,
// `a_held_lid_compresses_its_coil_only_on_a_guide_already_in`); in LATE_GUIDE_VIA_KEEPER the
// search no longer withdraws the rod while its coil is installed (the guide prune), so the
// release guard of `hold_transition` is a backstop and the search stalls on the lid;
// no_claim=which part a person could hold instead.
#[test]
fn a_hold_is_refused_for_two_closers_or_a_late_coil_guide() {
    let (out, err) = assemble(TWO_LIDS, 3);
    assert!(
        out.contains("more than 1 closing member would have to be held at once")
            && !out.contains("ORDERED: a collision-free insertion order exists"),
        "{out}"
    );
    assert!(err.contains("W0832"), "{err}");
    // The rod's head passes the lid but not the keeper plate (whose pins go through the lid):
    // the rod comes after the lid through a third part, which no pair proves, so the search
    // runs; it keeps the rod in while its coil is (the guide prune) and stalls on the lid.
    let via_keeper = LATE_GUIDE
        .replace(
            "move(cylinder(24mm, 2mm, datum_z()), 15mm, 15mm, 22mm)",
            "move(cylinder(16.8mm, 2mm, datum_z()), 15mm, 15mm, 22mm)",
        )
        .replace(
            "move(cylinder(17mm, 6mm, datum_z()), 15mm, 15mm, 17mm)",
            "move(cylinder(16.5mm, 6mm, datum_z()), 15mm, 15mm, 17mm)",
        );
    assert!(via_keeper.contains("16.8mm, 2mm") && via_keeper.contains("16.5mm, 6mm"));
    let (out, err) = assemble(&via_keeper, 3);
    assert!(
        out.contains(
            "INDETERMINATE: 0 of 3 withdrawals verified before the deepest stall: the withdrawal \
             of `lid` (member #1) collides with `keeper` (member #2)"
        ) && !out.contains("ORDERED: a collision-free insertion order exists"),
        "{out}"
    );
    assert!(err.contains("W0832") && !err.contains("E0840"), "{err}");
}

// Value: protects=a held closing member compresses its printed coil only with the coil's guide
// already fastened to the first seat, as an unheld one does — and when the guide part can only
// go in after the closing member (LATE_GUIDE: the rod's head cannot pass the lid; with a wider
// keeper hole the rod no longer waits for the keeper), the conflict is proven up front, naming
// the closer, the guide and the part met in each direction, not a stall. The carry is not
// planned: the rod's head stands 0.35 mm above the lid, so no stop of the rod brings it home —
// but the rod might still go in on its own through the lid held one stroke short, a move datum
// does not plan, so the verdict is UNPROVEN (W0832, exit 3), never the determinate NO-ORDER;
// fails_when=the held path skips the guide check (the lid compresses the unguided coil, the rod
// goes in after it: ORDERED), the conflict is not proven up front (a search stall), it names the
// wrong obstacles, or the stand-off is taken as a witnessed refusal (E0840: a false NO-ORDER);
// why_new=the Hochhaus-Verschalung (issue #28: the yoke over its legs) ended INDETERMINATE with
// its search budget spent on unrelated orders; seam=`guide_conflicts` mirrors `withdraw` and
// reads the same guide-first rule as `axial_path`; `carry_rule`'s TOUCH; no_claim=a conflict
// through a third part (left to the search).
#[test]
fn a_held_lid_compresses_its_coil_only_on_a_guide_already_in() {
    let open = LATE_GUIDE.replace(
        "move(cylinder(17mm, 6mm, datum_z()), 15mm, 15mm, 17mm)",
        "move(cylinder(24.5mm, 6mm, datum_z()), 15mm, 15mm, 17mm)",
    );
    assert_ne!(open, LATE_GUIDE);
    let (out, err) = assemble(&open, 3);
    assert!(
        out.contains(
            "INDETERMINATE: no mounting order among single parts and pre-assembled groups: \
             `lid` (member #1) may compress printed coil spring #0 only with its guide `rod` \
             (member #3) already fastened to the first seat `base` (member #0), but with `rod` \
             (member #3) in, `lid` (member #1) cannot go in (going in down (−Z) it meets `rod` \
             (member #3); going in up (+Z) it meets `base` (member #0)); and its guides \
             carrying `lid` (member #1) in (each in through it and its relaxed coil, then all \
             home together through the closing stroke) is not proven: `rod` (member #3) does \
             not touch `lid` (member #1) in the finished assembly (0.35 mm apart), so no stop of \
             it brings `lid` (member #1) home, and datum plans no carry in which it goes in on \
             its own"
        ),
        "{out}"
    );
    assert!(err.contains("W0832") && !err.contains("E0840"), "{err}");
    assert!(
        !out.contains("withdrawals verified before the deepest stall"),
        "{out}"
    );
}

// Value: protects=no guide conflict is claimed where the closing member can still go in past
// its guide (a headless rod: the lid goes down over it); fails_when=`guide_conflicts` judges
// against more than the guide, the closer's first seats and the fixed parts, or ignores a
// clear direction; why_new=the guide conflict is new; seam=none; no_claim=none.
#[test]
fn a_guide_the_closer_can_pass_goes_in_first() {
    let headless = LATE_GUIDE
        .replace(
            "move(cylinder(17mm, 6mm, datum_z()), 15mm, 15mm, 17mm)",
            "move(cylinder(24.5mm, 6mm, datum_z()), 15mm, 15mm, 17mm)",
        )
        .replace(
            "let rod = fuse(shank, move(cylinder(24mm, 2mm, datum_z()), 15mm, 15mm, 22mm));",
            "let rod = shank;",
        );
    assert!(headless.contains("let rod = shank;"));
    let (out, err) = assemble(&headless, 0);
    assert!(
        out.contains("ORDERED: a collision-free insertion order exists")
            && out.contains("is held until"),
        "{out}"
    );
    assert!(!err.contains("E0840") && !err.contains("W0832"), "{err}");
}

// Value: protects=a reference carried by ANOTHER movable part is no permanent obstacle of the
// guide-conflict proof: it leaves with its owner, here the keeper, before the lid in the
// disassembly; fails_when=`guide_conflicts` counts every fixed member (references included) as
// present when the closer leaves, and the reference above the lid makes it claim NO-ORDER
// (E0840) where the search orders the parts; why_new=Gemini review finding #1 of 0784aed;
// seam=`fixed` marks references only as never-withdrawn targets; no_claim=a reference attached
// to the ground (it stays, and is never mounted).
#[test]
fn a_reference_carried_by_another_part_is_no_guide_conflict() {
    let carried = LATE_GUIDE
        .replace(
            "move(cylinder(17mm, 6mm, datum_z()), 15mm, 15mm, 17mm)",
            "move(cylinder(24.5mm, 6mm, datum_z()), 15mm, 15mm, 17mm)",
        )
        .replace(
            "let rod = fuse(shank, move(cylinder(24mm, 2mm, datum_z()), 15mm, 15mm, 22mm));",
            "let rod = shank;",
        )
        .replace(
            "    emit assembly(base, lid, keeper, rod);",
            r#"    // a cover envelope over the lid, carried by the keeper (it goes in with it)
    let cover = reference(move(box(34mm, 30mm, 3mm), 0mm, 0mm, 24mm));
    let tag = move(cylinder(1mm, 1mm, datum_z()), 20mm, 15mm, 22mm);
    attach(provide(keeper.cover, Seat { d: 1mm }, tag), provide(cover.mount, Seat { d: 1mm }, tag));
    emit assembly(base, lid, keeper, rod, cover);"#,
        );
    assert!(carried.contains("let rod = shank;") && carried.contains("attach(provide(keeper"));
    let (out, err) = assemble(&carried, 0);
    assert!(
        out.contains("ORDERED: a collision-free insertion order exists"),
        "{out}"
    );
    assert!(!err.contains("E0840"), "{err}");
}

// A lid on a printed coil, located by a KEYED ball joint on the base (it turns to its
// assembly pose before it can be pulled straight), the coil guided by a headed rod glued in.
const KEYED_LID: &str = r#"
struct Seat { d: Length }
fn main() {
    process fdm;
    let j = ball_joint(10mm, 20deg, 30deg, keyed);
    let sock = move(j.socket, 50mm, 15mm, 3mm + j.receiver_bottom);
    let base = fuse(box(64mm, 30mm, 3mm), sock);
    let shank = move(cylinder(16.3mm, 19mm, datum_z()), 15mm, 15mm, 3mm);
    let rod = fuse(shank, move(cylinder(24mm, 2mm, datum_z()), 15mm, 15mm, 22mm));
    let bore = move(cylinder(17mm, 4mm, datum_z()), 15mm, 15mm, 0mm);
    let ball = move(j.ball, 50mm, 15mm, 0mm - j.mover_top);
    let lid = fuse(cut(box(64mm, 30mm, 3mm), bore), ball);
    let seat = move(cylinder(16.3mm, 1mm, datum_z()), 15mm, 15mm, 3mm);
    let coil = printed_coil(20mm, 3mm, 1.2mm, 14mm, 5, pla, (0, 0, 1));
    spring(provide(base.seat, Seat { d: 20mm }, seat), provide(lid.seat, Seat { d: 20mm }, bore), coil,
           spring_rod(provide(rod.guide, Seat { d: 16.3mm }, shank), 0.6mm));
    joint(sock, ball);
    let rod_foot = move(cylinder(1mm, 1mm, datum_z()), 15mm, 15mm, 3mm);
    glue(provide(base.rod, Seat { d: 1mm }, rod_foot), provide(rod.base, Seat { d: 1mm }, rod_foot));
    emit assembly(base, lid, rod);
}
"#;

// Value: protects=the guide-conflict proof claims nothing for a closing member whose own motion
// the search cannot bound (here a keyed ball joint: turn, then pull): its straight sweep is not
// its motion, so the verdict stays the search's INDETERMINATE "keyed or elastic snap
// transition"; fails_when=`guide_conflicts` sweeps a non-plain (keyed, snap, locked, screwed,
// bayonet-locked) closer straight and reports NO-ORDER (E0840); why_new=Gemini review finding
// #2 of 0784aed; seam=the keyed joint's conditional retention fails its proofs here (exit 1 for
// that, not for the order); no_claim=the turn itself (never swept by the spring search).
#[test]
fn a_keyed_closer_is_no_guide_conflict() {
    let (out, err) = assemble(KEYED_LID, 1);
    assert!(
        out.contains("INDETERMINATE: 0 of 2 withdrawals verified before the deepest stall: a keyed or elastic snap transition could not be bounded")
            && !out.contains("NO-ORDER"),
        "{out}"
    );
    assert!(err.contains("W0832") && !err.contains("E0840"), "{err}");
}

// A lid on two printed coils, each guided by a headed rod bonded into the base: the rods' heads
// are the lid's end stops, so the lid cannot go in past them and they cannot go in before it
// (a coil is compressed only on its guide). A person holds the lid one stroke short, pushes each
// rod in through it and its coil until the head meets the lid, and pushes all three home.
const CARRY: &str = r#"
struct Seat { d: Length }
fn main() {
    process fdm;
    // the base: a socket for each rod's tip
    let sock1 = move(cylinder(16.4mm, 4mm, datum_z()), 15mm, 15mm, -0.5mm);
    let sock2 = move(cylinder(16.4mm, 4mm, datum_z()), 45mm, 15mm, -0.5mm);
    let base = cut(cut(box(60mm, 30mm, 3mm), sock1), sock2);
    // the lid over the two coils, a hole for each rod
    let hole1 = move(cylinder(17mm, 5mm, datum_z()), 15mm, 15mm, 14mm);
    let hole2 = move(cylinder(17mm, 5mm, datum_z()), 45mm, 15mm, 14mm);
    let lid = cut(cut(move(box(60mm, 30mm, 3mm), 0mm, 0mm, 15mm), hole1), hole2);
    // each rod: its shank down through the lid and its coil into the base, its head on the lid
    let shank1 = move(cylinder(16.3mm, 17.5mm, datum_z()), 15mm, 15mm, 0.5mm);
    let shank2 = move(cylinder(16.3mm, 17.5mm, datum_z()), 45mm, 15mm, 0.5mm);
    let rod1 = fuse(shank1, move(cylinder(24mm, 2mm, datum_z()), 15mm, 15mm, 18mm));
    let rod2 = fuse(shank2, move(cylinder(24mm, 2mm, datum_z()), 45mm, 15mm, 18mm));
    let coil = printed_coil(20mm, 3mm, 1.2mm, 14mm, 5, pla, (0, 0, 1));
    let seat1 = move(cylinder(16.3mm, 1mm, datum_z()), 15mm, 15mm, 3mm);
    let seat2 = move(cylinder(16.3mm, 1mm, datum_z()), 45mm, 15mm, 3mm);
    let top1 = move(cylinder(17mm, 1mm, datum_z()), 15mm, 15mm, 15mm);
    let top2 = move(cylinder(17mm, 1mm, datum_z()), 45mm, 15mm, 15mm);
    spring(provide(base.seat1, Seat { d: 20mm }, seat1), provide(lid.seat1, Seat { d: 20mm }, top1), coil,
           spring_rod(provide(rod1.guide, Seat { d: 16.3mm }, shank1), 0.6mm));
    spring(provide(base.seat2, Seat { d: 20mm }, seat2), provide(lid.seat2, Seat { d: 20mm }, top2), coil,
           spring_rod(provide(rod2.guide, Seat { d: 16.3mm }, shank2), 0.6mm));
    // each rod bonded into the base
    let foot1 = move(cylinder(1mm, 1mm, datum_z()), 15mm, 15mm, 3mm);
    let foot2 = move(cylinder(1mm, 1mm, datum_z()), 45mm, 15mm, 3mm);
    glue(provide(base.rod1, Seat { d: 1mm }, foot1), provide(rod1.base, Seat { d: 1mm }, foot1));
    glue(provide(base.rod2, Seat { d: 1mm }, foot2), provide(rod2.base, Seat { d: 1mm }, foot2));
    // the lid slides on the rods, up to their heads
    let s1 = move(cylinder(17mm, 18mm, datum_z()), 15mm, 15mm, 0.5mm);
    let s2 = move(cylinder(17mm, 18mm, datum_z()), 45mm, 15mm, 0.5mm);
    slide(provide(rod1.slide, Seat { d: 16.3mm }, shank1), provide(lid.bush1, Seat { d: 17mm }, s1), -2mm, 0mm, 0mm);
    slide(provide(rod2.slide, Seat { d: 16.3mm }, shank2), provide(lid.bush2, Seat { d: 17mm }, s2), -2mm, 0mm);
    emit assembly(base, lid, rod1, rod2);
}
"#;

/// The verdict line of an `assembly` run.
fn verdict(out: &str) -> &str {
    out.lines()
        .find(|l| {
            l.starts_with("ORDERED:")
                || l.starts_with("NO-ORDER:")
                || l.starts_with("INDETERMINATE:")
        })
        .unwrap_or("")
}

// Value: protects=the CARRY: a closing member that cannot go in past the guides of its coils
// (and they cannot go in before it) is mounted by holding it one stroke short and letting the
// guides bring it home, and the instructions say so step by step; fails_when=the guide conflict
// claims NO-ORDER where the carry exists, the search does not try the carry, or the
// instructions put the lid in without its guides / omit the stroke; why_new=issue #28: the
// owner mounts the Hochhaus-Verschalung yoke this way on its legs; seam=`carry_rule` (once per
// closer) and `withdraw_carry` (per state); no_claim=a carry next to another installed spring,
// a guide that is no end stop of the closer.
#[test]
fn a_closer_held_one_stroke_short_is_carried_home_by_its_guides() {
    let (out, err) = assemble(CARRY, 0);
    assert!(
        verdict(&out).contains("insert parts #1, #2, #3; #1 is carried in on #2, #3"),
        "{out}"
    );
    assert!(!err.contains("E0840") && !err.contains("W0832"), "{err}");
    let mounting = out
        .split_once("Mounting instructions (verified order):")
        .unwrap()
        .1;
    assert!(
        mounting.contains(
            "2. Bring `lid` in, moving down (−Z), to 2 mm short of its place, with the spring(s) \
             #0 on `base` and #1 on `base` standing relaxed between it and their seats, and hold \
             it there: its guides carry it home."
        ) && mounting.contains(
            "3. Push `rod1` in, moving down (−Z), through `lid` and spring #0 until its stop \
             meets `lid`."
        ) && mounting.contains(
            "4. Push `rod2` in, moving down (−Z), through `lid` and spring #1 until its stop \
             meets `lid`. Then push `lid`, `rod1` and `rod2` together 2 mm further, moving down \
             (−Z), into place: the spring(s) compress by 2 mm"
        ),
        "{mounting}"
    );
}

// [`CARRY`] with each coil on its own loose plate, fastened to the base only by its own clamp.
const CARRY_ON_PLATES: &str = r#"
struct Seat { d: Length }
fn main() {
    process fdm;
    let sock1 = move(cylinder(16.4mm, 4mm, datum_z()), 15mm, 15mm, -2mm);
    let sock2 = move(cylinder(16.4mm, 4mm, datum_z()), 45mm, 15mm, -2mm);
    let base = cut(cut(move(box(60mm, 40mm, 4mm), 0mm, -10mm, -3mm), sock1), sock2);
    // each coil stands on its own loose plate
    let eye1 = move(cylinder(16.4mm, 4mm, datum_z()), 15mm, 15mm, 0mm);
    let eye2 = move(cylinder(16.4mm, 4mm, datum_z()), 45mm, 15mm, 0mm);
    let plate1 = cut(move(box(26mm, 40mm, 2mm), 2mm, -10mm, 1mm), eye1);
    let plate2 = cut(move(box(26mm, 40mm, 2mm), 32mm, -10mm, 1mm), eye2);
    let hole1 = move(cylinder(17mm, 5mm, datum_z()), 15mm, 15mm, 14mm);
    let hole2 = move(cylinder(17mm, 5mm, datum_z()), 45mm, 15mm, 14mm);
    let lid = cut(cut(move(box(60mm, 30mm, 3mm), 0mm, 0mm, 15mm), hole1), hole2);
    let shank1 = move(cylinder(16.3mm, 20mm, datum_z()), 15mm, 15mm, -2mm);
    let shank2 = move(cylinder(16.3mm, 20mm, datum_z()), 45mm, 15mm, -2mm);
    let rod1 = fuse(shank1, move(cylinder(24mm, 2mm, datum_z()), 15mm, 15mm, 18mm));
    let rod2 = fuse(shank2, move(cylinder(24mm, 2mm, datum_z()), 45mm, 15mm, 18mm));
    let coil = printed_coil(20mm, 3mm, 1.2mm, 14mm, 5, pla, (0, 0, 1));
    let seat1 = move(cylinder(16.3mm, 1mm, datum_z()), 15mm, 15mm, 3mm);
    let seat2 = move(cylinder(16.3mm, 1mm, datum_z()), 45mm, 15mm, 3mm);
    let top1 = move(cylinder(17mm, 1mm, datum_z()), 15mm, 15mm, 15mm);
    let top2 = move(cylinder(17mm, 1mm, datum_z()), 45mm, 15mm, 15mm);
    spring(provide(plate1.seat, Seat { d: 20mm }, seat1), provide(lid.seat1, Seat { d: 20mm }, top1), coil,
           spring_rod(provide(rod1.guide, Seat { d: 16.3mm }, shank1), 0.6mm));
    spring(provide(plate2.seat, Seat { d: 20mm }, seat2), provide(lid.seat2, Seat { d: 20mm }, top2), coil,
           spring_rod(provide(rod2.guide, Seat { d: 16.3mm }, shank2), 0.6mm));
    let foot1 = move(cylinder(1mm, 1mm, datum_z()), 15mm, 15mm, -2mm);
    let foot2 = move(cylinder(1mm, 1mm, datum_z()), 45mm, 15mm, -2mm);
    glue(provide(base.rod1, Seat { d: 1mm }, foot1), provide(rod1.base, Seat { d: 1mm }, foot1));
    glue(provide(base.rod2, Seat { d: 1mm }, foot2), provide(rod2.base, Seat { d: 1mm }, foot2));
    let s1 = move(cylinder(17mm, 20mm, datum_z()), 15mm, 15mm, -2mm);
    let s2 = move(cylinder(17mm, 20mm, datum_z()), 45mm, 15mm, -2mm);
    slide(provide(rod1.slide, Seat { d: 16.3mm }, shank1), provide(lid.bush1, Seat { d: 17mm }, s1), -2mm, 0mm, 0mm);
    slide(provide(rod2.slide, Seat { d: 16.3mm }, shank2), provide(lid.bush2, Seat { d: 17mm }, s2), -2mm, 0mm);
    // a clamp per plate bonds it to the base, its arm over the lid: both go in after the lid
    let clamp1 = fuse(move(box(8mm, 6mm, 3mm), 20mm, -9mm, 3mm), move(box(1.5mm, 6mm, 5mm), 28mm, -9mm, 1mm),
                      move(box(4mm, 6mm, 21mm), 20mm, -9mm, 3mm), move(box(4mm, 15mm, 3mm), 20mm, -9mm, 21mm));
    let clamp2 = fuse(move(box(8mm, 6mm, 3mm), 32mm, -9mm, 3mm), move(box(1.5mm, 6mm, 5mm), 30.5mm, -9mm, 1mm),
                      move(box(4mm, 6mm, 21mm), 36mm, -9mm, 3mm), move(box(4mm, 15mm, 3mm), 36mm, -9mm, 21mm));
    let dot1 = move(cylinder(1mm, 1mm, datum_z()), 28.7mm, -6mm, 1mm);
    let dot2 = move(cylinder(1mm, 1mm, datum_z()), 31.3mm, -6mm, 1mm);
    let dab1 = move(cylinder(1mm, 1mm, datum_z()), 25mm, -6mm, 3mm);
    let dab2 = move(cylinder(1mm, 1mm, datum_z()), 35mm, -6mm, 3mm);
    glue(provide(base.clamp1, Seat { d: 1mm }, dot1), provide(clamp1.base, Seat { d: 1mm }, dot1));
    glue(provide(base.clamp2, Seat { d: 1mm }, dot2), provide(clamp2.base, Seat { d: 1mm }, dot2));
    glue(provide(clamp1.plate, Seat { d: 1mm }, dab1), provide(plate1.clamp, Seat { d: 1mm }, dab1));
    glue(provide(clamp2.plate, Seat { d: 1mm }, dab2), provide(plate2.clamp, Seat { d: 1mm }, dab2));
    emit assembly(base, plate1, plate2, lid, rod1, rod2, clamp2, clamp1);
}
"#;

// Value: protects=a CARRIED closing member is held until the last part that any of its springs
// waits for is in; fails_when=the home stroke's line takes the first spring's part ("HOLD them
// there until `clamp1` is in", released there) while the second coil still pushes on a loose
// plate; why_new=the carry tests' guides secure every spring in the carry itself;
// seam=`mark_holds` and `carry_home`; no_claim=which clamp the search puts in last.
#[test]
fn a_carried_closer_is_held_until_the_last_of_its_springs_is_secured() {
    let (out, err) = assemble(CARRY_ON_PLATES, 0);
    assert!(
        verdict(&out).ends_with(
            "insert parts #2, #1, #3, #4, #5, #7, #6; #3 is carried in on #4, #5; #3 is held \
             until #6 is in"
        ),
        "{out}"
    );
    assert!(!err.contains("W0832"), "{err}");
    let steps = mounting(&out);
    let home = lines_with(steps, "HOLD them there until");
    let releases = lines_with(steps, "Release the hold on");
    assert!(
        home.len() == 1
            && home[0].starts_with("6. Push `rod2` in")
            && home[0].ends_with("HOLD them there until `clamp2` is in (step 8)."),
        "{steps}"
    );
    assert!(
        steps.contains("\n7. Bond `clamp1` to `base`")
            && steps.contains("\n8. Bond `clamp2` to `base`")
            && releases.len() == 1
            && releases[0].starts_with("9. Release the hold on `lid`: with `clamp2` in, "),
        "{steps}"
    );
}

// Value: protects=a carry's closing member with parts fastened to it that cannot leave it on
// their own (a hanger bonded under the lid, its foot in a pocket of the base) goes in as its
// pre-assembled group, held one stroke short as a whole while the guides come in; fails_when=the
// carry moves only the closer (the hanger left behind: the closer stalls, INDETERMINATE), or the
// instructions bring in the lid without its group; why_new=issue #28: the Hochhaus-Verschalung
// yoke carries its posts; seam=`withdraw_carry`'s closer group and `carry_closer_line`;
// no_claim=a guide that is itself a pre-assembled group (a carrier group).
#[test]
fn a_carried_closer_goes_in_with_the_parts_fastened_to_it() {
    let src = CARRY
        .replace(
            "    let base = cut(cut(box(60mm, 30mm, 3mm), sock1), sock2);",
            "    let pocket = move(box(6mm, 9mm, 3mm), 27mm, 10.5mm, 0.5mm);\n    \
             let base = cut(cut(cut(box(60mm, 30mm, 3mm), sock1), sock2), pocket);",
        )
        .replace(
            "    emit assembly(base, lid, rod1, rod2);",
            "    let hanger = move(box(5mm, 8mm, 12.4mm), 27.5mm, 11mm, 2.6mm);\n    \
             let dot = move(cylinder(1mm, 1mm, datum_z()), 30mm, 15mm, 14mm);\n    \
             glue(provide(lid.hanger, Seat { d: 1mm }, dot), provide(hanger.lid, Seat { d: 1mm }, dot));\n    \
             emit assembly(base, lid, rod1, rod2, hanger);",
        );
    let (out, err) = assemble(&src, 0);
    assert!(
        verdict(&out).contains(
            "insert parts #1, #4, #2, #3; parts #1, #4 go in pre-assembled; #1 is carried in on \
             #2, #3"
        ),
        "{out}"
    );
    assert!(!err.contains("E0840") && !err.contains("W0832"), "{err}");
    let mounting = out
        .split_once("Mounting instructions (verified order):")
        .unwrap()
        .1;
    assert!(
        mounting.contains(
            "2. Pre-assemble `lid`, `hanger` on their own (they go in together later): start \
             with `lid`."
        ) && mounting.contains(
            "4. Bring the pre-assembled group (`lid` with 1 more part(s)) in, moving down (−Z), \
             to 2 mm short of its place, with the spring(s) #0 on `base` and #1 on `base` \
             standing relaxed between `lid` and their seats, and hold it there: its guides carry \
             it home."
        ) && mounting.contains(
            "5. Push `rod1` in, moving down (−Z), through `lid` and spring #0 until its stop \
             meets `lid`."
        ),
        "{mounting}"
    );
}

// Value: protects=the carry is refused, with the reason, for a guide that does not reach the
// coil's active turns at the start of the stroke (the loaded turns would ride on nothing:
// witnessed, the determinate NO-ORDER, E0840), and not planned for a guide that does not touch
// the closer in the finished assembly (no stop of it brings the closer home, but it might go in
// on its own through the closer held one stroke short: UNPROVEN, W0832, never E0840);
// fails_when=the carry is planned for them (ORDERED), the short guide is left unproven, or the
// stand-off is taken as a witnessed refusal (a false NO-ORDER); why_new=the carry is new;
// seam=`carry_rule`'s reach and touch checks; no_claim=a guide that touches the closer but is
// no measured end stop of it (unproven, W0832).
#[test]
fn a_carry_needs_a_guide_through_the_coil_and_a_stop_on_the_closer() {
    let short = CARRY
        .replace(
            "let shank1 = move(cylinder(16.3mm, 17.5mm, datum_z()), 15mm, 15mm, 0.5mm);",
            "let shank1 = move(cylinder(16.3mm, 15.5mm, datum_z()), 15mm, 15mm, 2.5mm);",
        )
        .replace(
            "let shank2 = move(cylinder(16.3mm, 17.5mm, datum_z()), 45mm, 15mm, 0.5mm);",
            "let shank2 = move(cylinder(16.3mm, 15.5mm, datum_z()), 45mm, 15mm, 2.5mm);",
        )
        .replace(
            "let s1 = move(cylinder(17mm, 18mm, datum_z()), 15mm, 15mm, 0.5mm);",
            "let s1 = move(cylinder(17mm, 16mm, datum_z()), 15mm, 15mm, 2.5mm);",
        )
        .replace(
            "let s2 = move(cylinder(17mm, 18mm, datum_z()), 45mm, 15mm, 0.5mm);",
            "let s2 = move(cylinder(17mm, 16mm, datum_z()), 45mm, 15mm, 2.5mm);",
        );
    assert_eq!(short.matches("2.5mm);").count(), 4);
    let (out, err) = assemble(&short, 1);
    assert!(
        verdict(&out).starts_with("NO-ORDER: no mounting order among datum's moves: `lid`")
            && verdict(&out).ends_with(
                "and not by its guides carrying `lid` (member #1) in (each in through it and its \
                 relaxed coil, then all home together through the closing stroke): at the start \
                 of the stroke, 2 mm short of its seat, `rod1` (member #2) ends 1.5 mm from the \
                 first seat, short of spring #0's active turns (they begin 1.2 mm from it): the \
                 loaded turns there would ride on no guide"
            ),
        "{out}"
    );
    assert!(err.contains("E0840") && !err.contains("W0832"), "{err}");

    // The heads 0.5 mm above the lid: the rods stand off it.
    let miss = CARRY
        .replace(
            "cylinder(16.3mm, 17.5mm, datum_z())",
            "cylinder(16.3mm, 18mm, datum_z())",
        )
        .replace(
            "move(cylinder(24mm, 2mm, datum_z()), 15mm, 15mm, 18mm)",
            "move(cylinder(24mm, 2mm, datum_z()), 15mm, 15mm, 18.5mm)",
        )
        .replace(
            "move(cylinder(24mm, 2mm, datum_z()), 45mm, 15mm, 18mm)",
            "move(cylinder(24mm, 2mm, datum_z()), 45mm, 15mm, 18.5mm)",
        );
    assert_eq!(miss.matches("18.5mm)").count(), 2);
    let (out, err) = assemble(&miss, 3);
    assert!(
        verdict(&out).starts_with("INDETERMINATE:")
            && verdict(&out).ends_with(
                "`rod1` (member #2) does not touch `lid` (member #1) in the finished assembly \
                 (0.35 mm apart), so no stop of it brings `lid` (member #1) home, and datum plans \
                 no carry in which it goes in on its own"
            ),
        "{out}"
    );
    assert!(err.contains("W0832") && !err.contains("E0840"), "{err}");
}

// Value: protects=a carry is certified over its whole stroke: a part that only the stroke
// sweeps through (a tab over a thin rod head, between the head's finished pose and its pose one
// stroke out) refuses it, and the stall names that collision instead of the single
// withdrawals the carry stands in for; fails_when=the carry checks only the finished pose and
// the approaches (ORDERED), or the stall reports an unrelated single withdrawal;
// why_new=the carry is new; seam=`withdraw_carry`'s stroke sweep and `carry_refusals`;
// no_claim=which part to move instead.
#[test]
fn a_collision_during_the_carry_stroke_refuses_it() {
    let tab = CARRY
        .replace(
            "let rod1 = fuse(shank1, move(cylinder(24mm, 2mm, datum_z()), 15mm, 15mm, 18mm));",
            "let rod1 = fuse(shank1, move(cylinder(24mm, 1mm, datum_z()), 15mm, 15mm, 18mm));",
        )
        .replace(
            "let base = cut(cut(box(60mm, 30mm, 3mm), sock1), sock2);",
            "let post = fuse(move(box(2.5mm, 6mm, 16.8mm), 0.5mm, 12mm, 3mm), \
             move(box(3.5mm, 6mm, 0.5mm), 0.5mm, 12mm, 19.3mm));\n    \
             let base = fuse(cut(cut(box(60mm, 30mm, 3mm), sock1), sock2), post);",
        )
        .replace(
            "let lid = cut(cut(move(box(60mm, 30mm, 3mm), 0mm, 0mm, 15mm), hole1), hole2);",
            "let notch = move(box(5mm, 10mm, 5mm), -1mm, 10mm, 14mm);\n    \
             let lid = cut(cut(cut(move(box(60mm, 30mm, 3mm), 0mm, 0mm, 15mm), hole1), hole2), notch);",
        );
    assert!(tab.contains("24mm, 1mm") && tab.contains("post") && tab.contains("notch"));
    let (out, err) = assemble(&tab, 3);
    assert!(
        verdict(&out).ends_with(
            "the carry stroke of `rod1` (member #2) (2 mm down (−Z)) collides with `base` \
             (member #0)"
        ),
        "{out}"
    );
    assert!(err.contains("W0832") && !err.contains("E0840"), "{err}");
}

fn stepped_carry() -> String {
    CARRY
        .replace(
            "let shank1 = move(cylinder(16.3mm, 17.5mm, datum_z()), 15mm, 15mm, 0.5mm);",
            "let shank1 = move(cylinder(16.3mm, 14.5mm, datum_z()), 15mm, 15mm, 3.5mm);",
        )
        .replace(
            "let shank2 = move(cylinder(16.3mm, 17.5mm, datum_z()), 45mm, 15mm, 0.5mm);",
            "let shank2 = move(cylinder(16.3mm, 14.5mm, datum_z()), 45mm, 15mm, 3.5mm);",
        )
        .replace(
            "let rod1 = fuse(shank1, ",
            "let rod1 = fuse(shank1, move(cylinder(14mm, 3.01mm, datum_z()), 15mm, 15mm, 0.5mm), ",
        )
        .replace(
            "let rod2 = fuse(shank2, ",
            "let rod2 = fuse(shank2, move(cylinder(14mm, 3.01mm, datum_z()), 45mm, 15mm, 0.5mm), ",
        )
        .replace(
            "let s1 = move(cylinder(17mm, 18mm, datum_z()), 15mm, 15mm, 0.5mm);",
            "let s1 = move(cylinder(17mm, 15mm, datum_z()), 15mm, 15mm, 3.5mm);",
        )
        .replace(
            "let s2 = move(cylinder(17mm, 18mm, datum_z()), 45mm, 15mm, 0.5mm);",
            "let s2 = move(cylinder(17mm, 15mm, datum_z()), 45mm, 15mm, 3.5mm);",
        )
}

// Value: protects=the full stroke of a measured lead-in with the coils centered;
// fails_when=a shallow taper is refused like a square shoulder or a steep one is accepted;
// why_new=issue #28; seam=carry guide profile and swept envelope;
// no_claim=automatic centering or friction under load.
#[test]
fn measured_coil_lead_in_uses_the_centered_path() {
    let taper = |run: &str| {
        let (start, stem) = if run == "1.15mm" {
            ("2.35mm", "1.86mm")
        } else {
            ("3.25mm", "2.76mm")
        };
        stepped_carry()
            .replace(
                "3.01mm, datum_z()), 15mm, 15mm, 0.5mm),",
                &format!("{stem}, datum_z()), 15mm, 15mm, 0.5mm), move(cone(14mm, 16.3mm, {run}, datum_z()), 15mm, 15mm, {start}),"),
            )
            .replace(
                "3.01mm, datum_z()), 45mm, 15mm, 0.5mm),",
                &format!("{stem}, datum_z()), 45mm, 15mm, 0.5mm), move(cone(14mm, 16.3mm, {run}, datum_z()), 45mm, 15mm, {start}),"),
            )
    };
    let shallow = taper("1.15mm");
    let (out, err) = assemble(&shallow, 0);
    assert!(out.contains("Keep each coil centered"), "{out}");
    assert!(!err.contains("W0832"), "{err}");
    let (out, err) = assemble(&taper("0.25mm"), 3);
    assert!(verdict(&out).contains("not proven"), "{out}");
    assert!(err.contains("W0832"), "{err}");
}

// Value: protects=the carry is never certified where a guide's section grows toward the
// closer by a square shoulder that moves into the loaded active turns during the stroke (a turn
// off-centre on the thinner part would catch on it) and nothing at the first seat centres the
// coil that closely — the Hochhaus-Verschalung's Ø16 → Ø18 leg step, with the numbers — and it
// is left UNPROVEN (INDETERMINATE, W0832), not refused: where the turns sit inside their play
// is not measured, so no catch is witnessed; fails_when=the carry is certified on the nominal
// sweep alone (ORDERED), the shoulder is reported without its clearance, or the possible catch
// is reported as a determinate NO-ORDER (E0840); why_new=the carry is new, and the owner's legs
// have this step; seam=`carry_coil_rule`'s shoulder probe; no_claim=measured tapered guides.
#[test]
fn a_square_shoulder_moving_into_the_loaded_turns_leaves_the_carry_unproven() {
    let step = stepped_carry();
    assert_eq!(step.matches("3.5mm);").count(), 4);
    let (out, err) = assemble(&step, 3);
    assert!(
        verdict(&out).starts_with(
            "INDETERMINATE: no mounting order among single parts and pre-assembled groups: `lid`"
        ) && verdict(&out).ends_with(
            "is not proven: the Ø16.3 section of `rod1` (member #2) ends in a square shoulder 0.5 \
             mm from the first seat, inside spring #0's turns for the whole stroke: it moves from \
             2.5 mm to 0.5 mm from that seat, into turns that sat on the thinner section between \
             it and the seat. A turn more than 0.35 mm off-centre there (the coil's Ø17 bore on \
             Ø16.3) would catch on the shoulder under load, and nothing centres the turns closer: \
             nothing at the first seat locates the coil's end; where the turns sit inside that \
             play is not measured"
        ),
        "{out}"
    );
    assert!(err.contains("W0832") && !err.contains("E0840"), "{err}");
}

// Value: protects=NO CATCH is not limited to full coaxial cylinders: a key on a guide (a box
// on the shank, not a cylinder) whose lower face moves into the loaded turns during the stroke
// leaves the carry UNPROVEN (W0832); fails_when=the shoulder probe reads only the guide's full
// coaxial cylindrical spans, finds none ending in the band (the shank's span resumes above the
// key, filled below), and the carry is certified past a face it never examined (ORDERED); or
// the face probe misses a narrow key under a volume cut-off, or a key whose shifted copy lands
// inside another key; why_new=the read-only final review of the carry (a keyed, D-flat,
// polygon, cone or off-axis collar was never examined) and its fix check; seam=
// `carry_coil_rule`'s face probe; no_claim=whether a turn really catches on the key (datum
// does not measure it).
#[test]
fn a_key_on_a_guide_inside_the_loaded_turns_leaves_the_carry_unproven() {
    let keyed = CARRY.replace(
        "let rod1 = fuse(shank1, ",
        "let rod1 = fuse(shank1, move(box(0.5mm, 1mm, 0.9mm), 22.9mm, 14.5mm, 3.2mm), ",
    );
    assert_ne!(keyed, CARRY);
    let (out, err) = assemble(&keyed, 3);
    assert!(
        verdict(&out).starts_with("INDETERMINATE:")
            && verdict(&out).ends_with(
                "`rod1` (member #2) has a face toward the first seat inside spring #0's loaded \
                 turns during the stroke that is no full coaxial cylinder's end (a key, a flat, a \
                 polygon or cone section, an off-axis collar): a turn could catch on it, and datum \
                 does not measure that"
            ),
        "{out}"
    );
    assert!(err.contains("W0832") && !err.contains("E0840"), "{err}");
    let face = "has a face toward the first seat inside spring #0's loaded turns";
    // A key only 0.2 mm wide (a 0.05 mm² face): still a face.
    let narrow = CARRY.replace(
        "let rod1 = fuse(shank1, ",
        "let rod1 = fuse(shank1, move(box(0.5mm, 0.2mm, 0.9mm), 22.9mm, 14.9mm, 3.2mm), ",
    );
    let (out, err) = assemble(&narrow, 3);
    assert!(verdict(&out).contains(face), "{out}");
    assert!(err.contains("W0832") && !err.contains("E0840"), "{err}");
    // A key 0.1 mm wide standing 0.08 mm proud of the shank (a 0.008 mm² face): still a face.
    let tiny = CARRY.replace(
        "let rod1 = fuse(shank1, ",
        "let rod1 = fuse(shank1, move(box(0.33mm, 0.1mm, 0.5mm), 22.9mm, 14.95mm, 3.2mm), ",
    );
    let (out, err) = assemble(&tiny, 3);
    assert!(verdict(&out).contains(face), "{out}");
    assert!(err.contains("W0832") && !err.contains("E0840"), "{err}");
    // A second key one wire thickness lower (in a wider socket of the base): a probe shifted
    // by the wire thickness would land the upper key inside the lower one and miss its face.
    let stacked = CARRY
        .replace(
            "let rod1 = fuse(shank1, ",
            "let rod1 = fuse(shank1, move(box(0.5mm, 1mm, 0.9mm), 22.9mm, 14.5mm, 3.2mm), \
             move(box(0.5mm, 1mm, 0.9mm), 22.9mm, 14.5mm, 2mm), ",
        )
        .replace(
            "let sock1 = move(cylinder(16.4mm, 4mm, datum_z()), 15mm, 15mm, -0.5mm);",
            "let sock1 = move(cylinder(17mm, 4mm, datum_z()), 15mm, 15mm, -0.5mm);",
        );
    assert!(stacked.contains("cylinder(17mm, 4mm"));
    let (out, err) = assemble(&stacked, 3);
    assert!(verdict(&out).contains(face), "{out}");
    assert!(err.contains("W0832") && !err.contains("E0840"), "{err}");
}

// Value: protects=a guide threading in through a carried closer is swept against the hardware
// the closer's group carries in (here a panel nut whose arm reaches over `rod1`'s head), not
// only against members; fails_when=`withdraw_carry` sweeps the guides against members alone and
// the hardware against the parts outside the unit alone, so `rod1` is certified to pass
// through the nut's arm (ORDERED); why_new=the read-only final review of the carry (Codex and
// the carry reader); seam=`withdraw_carry`'s hardware sweep; no_claim=which part to move
// instead.
#[test]
fn a_guide_threading_through_the_carried_hardware_refuses_the_carry() {
    let nutted = CARRY
        .replace(
            "    let lid = cut(cut(move(box(60mm, 30mm, 3mm), 0mm, 0mm, 15mm), hole1), hole2);",
            "    let lid = fuse(cut(cut(move(box(60mm, 30mm, 3mm), 0mm, 0mm, 15mm), hole1), hole2), \
             move(box(20mm, 12mm, 3mm), 6mm, 30mm, 15mm));",
        )
        .replace(
            "    emit assembly(base, lid, rod1, rod2);",
            "    // a bracket bonded on the lid, a socket panel-mounted through its ledge, the nut \
             under it\n    \
             let bracket = cut(fuse(move(box(4mm, 10mm, 10mm), 22mm, 31mm, 18mm), \
             move(box(18mm, 10mm, 2mm), 8mm, 31mm, 26mm)), \
             move(cylinder(6.4mm, 4mm, datum_z()), 15mm, 36mm, 25mm));\n    \
             let dot = move(cylinder(1mm, 1mm, datum_z()), 24mm, 36mm, 17mm);\n    \
             glue(provide(lid.bracket, Seat { d: 1mm }, dot), \
             provide(bracket.lid, Seat { d: 1mm }, dot));\n    \
             provide(bracket.panel, Panel { d: 6.4mm, t: 2mm }, \
             move(cylinder(2mm, 1mm, datum_z()), 15mm, 36mm, 28mm));\n    \
             let socket = fuse(cylinder(12mm, 1mm, datum_z()), \
             move(cylinder(6mm, 6mm, datum_z()), 0mm, 0mm, -6mm));\n    \
             provide(socket.flange, Panel { d: 6.4mm, t: 2mm }, socket);\n    \
             let ring = cut(extrude(regular_profile(6, 10mm), 5mm, datum_z()), \
             move(cylinder(6.4mm, 7mm, datum_z()), 0mm, 0mm, -1mm));\n    \
             let nut = fuse(ring, move(box(6mm, 17mm, 1mm), -3mm, -21mm, 2mm));\n    \
             panel_mount(bracket.panel, socket.flange, nut);\n    \
             emit assembly(base, lid, rod1, rod2, bracket, socket);",
        )
        .replace(
            "struct Seat { d: Length }",
            "struct Seat { d: Length }\nstruct Panel { d: Length, t: Length }",
        );
    assert!(nutted.contains("panel_mount") && nutted.contains("bracket"));
    // Without the arm the lid's group (lid, bracket, socket and the nut) is carried home.
    let (out, _) = assemble(
        &nutted.replace(
            "fuse(ring, move(box(6mm, 17mm, 1mm), -3mm, -21mm, 2mm))",
            "ring",
        ),
        0,
    );
    assert!(
        verdict(&out).starts_with("ORDERED:") && verdict(&out).contains("is carried in on"),
        "{out}"
    );
    // The nut's arm reaches over `rod1`'s head: `rod1` cannot thread in past it.
    let (out, err) = assemble(&nutted, 3);
    assert!(
        verdict(&out).starts_with("INDETERMINATE:")
            && verdict(&out).ends_with(
                "`rod1` (member #2) is not certified clear of the hardware carried in with `lid` \
                 (member #1) during the carry"
            ),
        "{out}"
    );
    assert!(err.contains("W0832") && !err.contains("E0840"), "{err}");
}

// Value: protects=the carry pushes the closing member home only through guides it bears on:
// every carrier must be measured bearing on the closer along the push (the end stops ask that
// of one), so a guide that only touches the closer sideways, in its hole, pushes nothing and
// the carry is unproven (W0832, never E0840); fails_when=one bearing guide stands in for all
// (the carry planned through a guide that does not push); why_new=the Gemini review of the
// carry (the STOP rule took `any` bearing); seam=`carry_rule`'s per-carrier
// `bears_on_stop`; no_claim=whether such a guide could go in another way.
#[test]
fn a_guide_the_closer_does_not_bear_on_leaves_the_carry_unproven() {
    // `rod2`'s head 0.5 mm above the lid, a collar in the lid's hole touching it sideways.
    let src = CARRY
        .replace(
            "let shank2 = move(cylinder(16.3mm, 17.5mm, datum_z()), 45mm, 15mm, 0.5mm);",
            "let shank2 = move(cylinder(16.3mm, 18mm, datum_z()), 45mm, 15mm, 0.5mm);",
        )
        .replace(
            "let rod2 = fuse(shank2, move(cylinder(24mm, 2mm, datum_z()), 45mm, 15mm, 18mm));",
            "let rod2 = fuse(fuse(shank2, move(cylinder(16.999mm, 3mm, datum_z()), 45mm, 15mm, \
             15.5mm)), move(cylinder(24mm, 2mm, datum_z()), 45mm, 15mm, 18.5mm));",
        );
    assert!(src.contains("16.999mm"));
    let (out, err) = assemble(&src, 3);
    assert!(
        verdict(&out).starts_with("INDETERMINATE:")
            && verdict(&out).ends_with(
                "`lid` (member #1) is not measured bearing on `rod2` (member #3) along the \
                 push, so pushing it is not proven to carry `lid` (member #1) home"
            ),
        "{out}"
    );
    assert!(err.contains("W0832") && !err.contains("E0840"), "{err}");
}

// Value: protects=guides fastened together are bench-assembled and threaded in as a unit;
// fails_when=the graph of fastenings keeps the carry unproven or the instructions thread each
// guide separately; why_new=issue #28; seam=carry search and mounting instructions;
// no_claim=other threading directions.
#[test]
fn fastened_guides_go_in_as_a_preassembled_carrier_group() {
    let src = CARRY
        .replace(
            "let rod2 = fuse(shank2, move(cylinder(24mm, 2mm, datum_z()), 45mm, 15mm, 18mm));",
            "let rod2 = fuse(fuse(shank2, move(cylinder(24mm, 2mm, datum_z()), 45mm, 15mm, \
             18mm)), move(box(6mm, 4mm, 2mm), 28mm, 13mm, 18mm));",
        )
        .replace(
            "    emit assembly(base, lid, rod1, rod2);",
            "    let dab = move(cylinder(1mm, 1mm, datum_z()), 27.5mm, 15mm, 18.5mm);\n    \
             glue(provide(rod1.rod2, Seat { d: 1mm }, dab), \
             provide(rod2.rod1, Seat { d: 1mm }, dab));\n    \
             emit assembly(base, lid, rod1, rod2);",
        );
    assert!(src.contains("rod1.rod2"));
    let (out, err) = assemble(&src, 0);
    assert!(verdict(&out).contains("pre-assembled"), "{out}");
    assert!(
        out.contains("Pre-assemble `rod2`, `rod1` on their own"),
        "{out}"
    );
    assert!(
        out.contains("through `lid` and spring #0 and spring #1 until its stops meet `lid`")
            || out.contains("through `lid` and spring #1 and spring #0 until its stops meet `lid`"),
        "{out}"
    );
    assert!(!err.contains("W0832"), "{err}");

    // This post and overhang leave the guides clear in their final pose. The bridge
    // on rod2 nevertheless hits the fixed overhang as the pair threads in.
    let blocked = src
        .replace(
            "let base = cut(cut(box(60mm, 30mm, 3mm), sock1), sock2);",
            "let base = fuse(cut(cut(box(60mm, 30mm, 3mm), sock1), sock2), \
             move(box(2mm, 2mm, 22mm), 29mm, 10mm, 2mm), \
             move(box(2mm, 6mm, 2mm), 29mm, 10mm, 23mm));",
        )
        .replace(
            "let lid = cut(cut(move(box(60mm, 30mm, 3mm), 0mm, 0mm, 15mm), hole1), hole2);",
            "let lid = cut(cut(cut(move(box(60mm, 30mm, 3mm), 0mm, 0mm, 15mm), hole1), hole2), \
             move(box(3mm, 7mm, 6mm), 28.5mm, 9.5mm, 14mm));",
        );
    let (out, err) = assemble(&blocked, 3);
    assert!(verdict(&out).contains("pre-assembled with `rod1`"), "{out}");
    assert!(err.contains("W0832"), "{err}");
}

const TWO_POSES: &str = include_str!("fixtures/spring_two_poses.datum");

/// The pressed pose's slide held to a hair below its height, as a pose whose reference geometry
/// is drawn for one height must be.
fn pinned() -> String {
    let src = TWO_POSES.replace(
        "    } else {\n        slide(guide, bush, -2mm, 0mm, at);",
        "    } else {\n        slide(guide, bush, at, at + 0.001mm, at);",
    );
    assert_ne!(src, TWO_POSES);
    src
}

/// `src` without its resting pose.
fn pressed_alone(src: &str) -> String {
    let alone = src
        .replace("    let resting = machine(0mm);\n", "")
        .replace("    emit resting;\n", "");
    assert!(alone != src && !alone.contains("resting;"));
    alone
}

/// `datum <command>` on `src`: its exit code and output.
fn datum(command: &str, src: &str) -> (Option<i32>, String, String) {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("poses.datum");
    std::fs::write(&path, src).unwrap();
    let mut run = Command::new(env!("CARGO_BIN_EXE_datum"));
    run.env("DATUM_GATE_CACHE", "off").arg(command).arg(&path);
    if command == "export" {
        run.arg("-o").arg(dir.path().join("out"));
    }
    let out = run.output().unwrap();
    (
        out.status.code(),
        String::from_utf8(out.stdout).unwrap(),
        String::from_utf8(out.stderr).unwrap(),
    )
}

// Value: protects=one spring machine emitted at two poses of its slide is proven at BOTH, in
// every command and emit order: the pose off the stops is put together as the resting one and
// moved; fails_when=the mounting search of the pressed pose stands alone, so `verify` exits 3
// and `export` writes nothing (a single-pose test passes meanwhile); why_new=issue #28: the
// Hochhaus-Verschalung's lifted pose, its slide pinned because the string is drawn for that
// height; seam=`mounting_pose::settle` in `Orders` (assembly, verify, export); no_claim=poses
// two slides apart.
#[test]
fn a_spring_machine_emitted_at_two_poses_of_its_slide_is_proven_at_both() {
    let pinned = pinned();
    let order = |resting: usize| {
        format!(
            "put together as emitted pose #{resting}, the same machine, whose insertion order is \
             verified; then #1 moves 1 mm down (−Z) along its guides into this pose (swept by \
             the motion check of emitted pose #{resting})"
        )
    };
    // Pinned to its height, nothing sweeps the pressed pose past its own gauge: that is said.
    let unchecked = "NOT checked on the way: the reference geometry #4, drawn differently for \
                     this pose";
    for (src, caveat) in [(TWO_POSES, false), (&*pinned, true)] {
        let (code, out, err) = datum("verify", src);
        assert_eq!(code, Some(0), "{out}\n{err}");
        assert!(
            out.contains(&format!("mounting order: {}", order(1))),
            "{out}"
        );
        assert_eq!(out.contains(unchecked), caveat, "{out}");
        assert!(!err.contains("W0832"), "{err}");
    }
    let (code, out, err) = datum("export", &pinned);
    assert_eq!(code, Some(0), "{out}\n{err}");

    let (code, out, err) = datum("assembly", &pinned);
    assert_eq!(code, Some(0), "{out}\n{err}");
    assert_eq!(
        out.matches("#1 is carried in on #2, #3").count(),
        1,
        "{out}"
    );
    assert!(out.contains(&format!("ORDERED: {}", order(1))), "{out}");
    assert!(
        out.contains(
            "1. Put the parts together as emitted pose #1: it is the same machine, and its \
             mounting instructions are the verified ones.\n\
             2. Move `lid` 1 mm down (−Z) along its guides, into the emitted pose. NOT checked \
             on the way: the reference geometry `gauge`, drawn differently for this pose.\n"
        ),
        "{out}"
    );

    let reversed = pinned.replace(
        "    emit resting;\n    emit pressed;",
        "    emit pressed;\n    emit resting;",
    );
    assert_ne!(reversed, pinned);
    let (code, out, err) = datum("verify", &reversed);
    assert_eq!(code, Some(0), "{out}\n{err}");
    assert!(out.contains(&order(2)), "{out}");
}

// Value: protects=a machine emitted only OFF its stops is searched on its stops, and the
// instructions end with the motion into the emitted pose; fails_when=the carry is judged at the
// pressed pose (W0832), or the steps leave the lid on its stops; why_new=issue #28 asks for the
// closing member's home pose; seam=`mounting_pose::home` and `mounting::in_mounting_pose`;
// no_claim=stops out of the slide's declared range (the next test).
#[test]
fn a_machine_emitted_off_its_stops_is_put_together_on_them() {
    let (out, err) = assemble(&pressed_alone(TWO_POSES), 0);
    assert!(
        verdict(&out).starts_with("ORDERED: put together with slide #")
            && verdict(&out).contains(" set back to 0 mm, its end stop: ")
            && verdict(&out).contains("#1 is carried in on #2, #3"),
        "{out}"
    );
    let steps = out
        .split_once("Mounting instructions (verified order):")
        .unwrap()
        .1;
    let carried = steps.find("short of its place").unwrap();
    let moved = steps
        .find("Move `lid` 1 mm down (−Z) along its guides, into the emitted pose.")
        .unwrap();
    assert!(carried < moved, "{steps}");
    assert!(!err.contains("W0832"), "{err}");
}

// Value: protects=a pose off its stops passes only on a PROVEN way there; fails_when=a pinned
// pose passes with no resting pose beside it, takes the order of a resting pose that has none,
// or the run passes although the travel between the two poses collides; why_new=issue #28;
// seam=`mounting_pose::settle`, the resting pose's motion sweep; no_claim=which refusal of the
// resting pose's own search is reported.
#[test]
fn a_pose_off_its_stops_needs_a_proven_way_there() {
    let pinned = pinned();
    let (code, out, err) = datum("verify", &pressed_alone(&pinned));
    assert_eq!(code, Some(3), "{out}\n{err}");
    assert!(
        err.contains("W0832") && !out.contains("mounting order:"),
        "{out}\n{err}"
    );

    // A square shoulder in the loaded turns: the resting pose itself has no proven order.
    let shoulder = ["15mm", "45mm"].iter().enumerate().fold(pinned.clone(), |s, (i, x)| {
        let r = i + 1;
        let t = s
            .replace(
                &format!("let shank{r} = move(cylinder(16.3mm, 17.5mm, datum_z()), {x}, 15mm, 0.5mm);"),
                &format!("let shank{r} = move(cylinder(16.3mm, 14.5mm, datum_z()), {x}, 15mm, 3.5mm);"),
            )
            .replace(
                &format!("let rod{r} = fuse(shank{r}, "),
                &format!("let rod{r} = fuse(shank{r}, move(cylinder(14mm, 3.01mm, datum_z()), {x}, 15mm, 0.5mm), "),
            )
            .replace(
                &format!("let s{r} = move(cylinder(17mm, 18mm, datum_z()), {x}, 15mm, 0.5mm);"),
                &format!("let s{r} = move(cylinder(17mm, 15mm, datum_z()), {x}, 15mm, 3.5mm);"),
            );
        assert_ne!(t, s);
        t
    });
    let (code, out, err) = datum("verify", &shoulder);
    assert_eq!(code, Some(3), "{out}\n{err}");
    assert!(
        err.contains("square shoulder") && !out.contains("mounting order:"),
        "{out}\n{err}"
    );

    // The gauge drawn for the resting pose stands 0.4 mm under the lid, in its way down.
    let blocked = pinned.replace("pick(at, 0mm, 2mm)", "pick(at, 8.6mm, 2mm)");
    assert_ne!(blocked, pinned);
    let (code, out, err) = datum("verify", &blocked);
    assert_eq!(code, Some(1), "{out}\n{err}");
    assert!(out.contains("`lid` and `gauge` collide"), "{out}");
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
