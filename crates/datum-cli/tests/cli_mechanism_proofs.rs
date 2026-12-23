//! Mechanism proofs with the real kernel (`datum assembly`) that must never pass on what the
//! finished geometry does not show: a printed screw's thread-zone exemption covers its
//! thread only; a `rest` holds only a part that touches its support.

use std::process::Command;

fn scratch(name: &str) -> std::path::PathBuf {
    let dir = std::env::temp_dir().join(format!(
        "datum_cli_mechanism_proofs_{name}_{}",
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
        assert!(
            out.contains("PASS: parts #0 / #1 — screwed in: overlap only inside the thread zone"),
            "{out}"
        );
        assert!(
            out.contains("ORDERED: a collision-free insertion order exists"),
            "{out}"
        );
    }
}

/// A board set down on a base; `Z` is the height of the support's locator (the base's top
/// face is at 10 mm).
const BOARD_ON_BASE: &str = r#"
struct S { d: Length }
fn main() {
    process fdm;
    let base = box(60mm, 40mm, 10mm);
    let board = move(box(30mm, 20mm, 4mm), -15mm, -10mm, 0mm);
    rest(provide(base.seat, S { d: 1mm }, move(cylinder(1mm, 0.2mm, datum_z()), 30mm, 20mm, Z)), provide(board.foot, S { d: 1mm }, cylinder(1mm, 0.2mm, datum_z())));
    let demo = assembly(base, board);
    emit demo;
}
"#;

/// A bolt hung in a plate's clearance hole by its hex head (a screwed part: the retention view
/// keeps only its turn core), a board screwed onto its thread below the plate.
const HUNG_BOLT: &str = r#"
struct S { d: Length }
fn main() {
    process fdm;
    let plate = cut(box(40mm, 40mm, 5mm), move(cylinder(7.6mm, 5mm, datum_z()), 20mm, 20mm, 0mm));
    let thread = move(printed_thread(6mm, 1mm, 6mm), 0mm, 0mm, 6mm);
    let bolt = fuse(move(extrude(regular_profile(6, 10mm), 4mm, datum_z()), 0mm, 0mm, -4mm), cylinder(7mm, 6mm, datum_z()), thread);
    let hole = rotate(printed_thread_hole(6mm, 1mm, 8mm), 1, 0, 0, 180deg);
    let board = cut(move(box(30mm, 30mm, 8mm), -15mm, -15mm, -8mm), hole);
    screw(hole, thread);
    rest(provide(plate.seat, S { d: 1mm }, move(cylinder(1mm, 0.2mm, datum_z()), 20mm, 20mm, 5mm)), provide(bolt.underside, S { d: 1mm }, rotate(cylinder(1mm, 0.2mm, datum_z()), 1, 0, 0, 180deg)));
    let demo = assembly(plate, bolt, board);
    emit demo;
}
"#;

// Value: protects=a `rest` holds its part only when the solved bodies touch (kernel
// separation within 0.025 mm), reported at the `rest` call; fails_when=only the support's
// orientation is checked (a board whose locator sits 8 mm above the base floats: "no loose
// parts", verified mounting, exit 0), or a screwed part's rest is judged on its thinned turn
// core alone (the hung bolt reads loose / unproven); why_new=no test drew a rest locator off
// the support's face; seam=none; no_claim=a part that touches its support only beside the
// rest (the separation is the closest distance anywhere)
#[test]
fn a_part_set_down_above_its_support_is_loose() {
    let dir = scratch("rest");
    let floating = write(
        &dir,
        "floating.datum",
        &BOARD_ON_BASE.replace("Z)", "18mm)"),
    );
    let (code, out) = run(&["assembly", &floating]);
    assert_eq!(code, Some(1), "{out}");
    assert!(
        out.contains("[E0786]")
            && out.contains("this `rest` does not set part #1 down on part #0: it floats 8mm away from its support"),
        "the gap is reported at the rest:\n{out}"
    );
    assert!(out.contains("LOOSE: part #1"), "{out}");
    assert!(
        !out.contains("no loose parts") && !out.contains("OK: assembly"),
        "{out}"
    );
    for (name, src) in [
        ("touching.datum", BOARD_ON_BASE.replace("Z)", "10mm)")),
        ("hung.datum", HUNG_BOLT.to_string()),
    ] {
        let f = write(&dir, name, &src);
        let (code, out) = run(&["assembly", &f]);
        assert_eq!(code, Some(0), "{name}:\n{out}");
        assert!(
            !out.contains("E0786") && !out.contains("W0786"),
            "{name}:\n{out}"
        );
        assert!(out.contains("no loose parts"), "{name}:\n{out}");
    }
}

/// A link on a pin of the base (`PIN` long, from the plate's top at 10 mm) under a roof of the
/// base 6 mm above the link; the pivot's pin locator is `AXLE` long.
const LINK_UNDER_A_ROOF: &str = r#"
struct Axle { d: Length }
fn main() {
    process fdm;
    let pin = move(cylinder(7mm, PIN, datum_z()), 20mm, 20mm, 10mm);
    let roof = move(box(60mm, 40mm, 4mm), 0mm, 0mm, 20mm);
    let post = move(box(6mm, 40mm, 10mm), 54mm, 0mm, 10mm);
    let base = fuse(box(60mm, 40mm, 10mm), pin, post, roof);
    let axle = move(cylinder(7mm, AXLE, datum_z()), 20mm, 20mm, 10mm);
    let bore = cylinder(7.4mm, 4mm, datum_z());
    let link = cut(move(box(24mm, 10mm, 4mm), -5mm, -5mm, 0mm), bore);
    pivot(provide(base.pin, Axle { d: 7mm }, axle), provide(link.bore, Axle { d: 7.4mm }, bore));
    let demo = assembly(base, link);
    emit demo;
}
"#;

// Value: protects=a pivot's slide-off limit is bounded by its FINISHED pin and bore, not by
// the locators: a stop the hub only meets after it is off the pin (it escapes sideways
// first) does not retain it; fails_when=the limit is the locators' (a 20 mm locator on the
// 4 mm pin lets the roof 6 mm up count: RETAINED, exit 0 — while the same design with the
// real 4 mm pin as locator fails), or the bound also drops a stop met while still on the pin
// (the 8 mm pin); why_new=every pivot test drew its locator as long as its pin; seam=none;
// no_claim=slides and rails (their limits stay the locators': a guide may be a groove, not
// a pin)
#[test]
fn a_hub_off_its_pin_before_the_roof_is_not_retained_by_it() {
    let dir = scratch("roof");
    for axle in ["20mm", "4mm"] {
        let src = LINK_UNDER_A_ROOF
            .replace("PIN", "4mm")
            .replace("AXLE", axle);
        let f = write(&dir, "short_pin.datum", &src);
        let (code, out) = run(&["assembly", &f]);
        assert_eq!(code, Some(1), "locator {axle}:\n{out}");
        assert!(
            out.contains("NOT RETAINED: part #1 on its pin / guide slide-off — nothing stops it from sliding off its pin / guide this way"),
            "locator {axle}: the link leaves the 4 mm pin before it reaches the roof:\n{out}"
        );
        assert!(
            out.contains("[E0366]") && out.contains("LOOSE: part #1"),
            "locator {axle}:\n{out}"
        );
    }
    // A pin reaching to 2 mm below the roof: the roof stops the link while it is on the pin
    // (it is captive — no insertion order — which is not this test's question).
    for axle in ["20mm", "8mm"] {
        let src = LINK_UNDER_A_ROOF
            .replace("PIN", "8mm")
            .replace("AXLE", axle);
        let f = write(&dir, "long_pin.datum", &src);
        let (_, out) = run(&["assembly", &f]);
        assert_eq!(
            out.matches("RETAINED: part #1 on its pin / guide slide-off — stopped by part #0")
                .count(),
            2,
            "locator {axle}: the plate and the roof hold the link on its 8 mm pin:\n{out}"
        );
        assert!(
            !out.contains("NOT RETAINED") && out.contains("no loose parts"),
            "locator {axle}:\n{out}"
        );
    }
}

// Value: protects=the pin a hub is held on is read from the material of a base of several solids
// (a moved `union`, a STEP file's): the void between a short pin and the roof is no pin;
// fails_when=the faces of all solids are counted together along a ray (the plate and the pin on it
// meet in one face, and so do the two sheets of the roof: what is left pairs up the wrong way
// round, and the link that falls off its 4 mm pin is RETAINED by the roof, exit 0) or a sound pin
// of touching solids reads as none; why_new=found in review of issue #53, the same reading as a
// straight groove's; seam=none; no_claim=none
#[test]
fn a_pin_of_touching_solids_ends_where_its_material_does() {
    let dir = scratch("touching");
    let two_sheets = LINK_UNDER_A_ROOF
        .replace("AXLE", "20mm")
        .replace(
            "let roof = move(box(60mm, 40mm, 4mm), 0mm, 0mm, 20mm);",
            "let roof = move(box(60mm, 40mm, 2mm), 0mm, 0mm, 20mm);
    let top = move(box(60mm, 40mm, 2mm), 0mm, 0mm, 22mm);",
        )
        .replace(
            "fuse(box(60mm, 40mm, 10mm), pin, post, roof);",
            "move(union(box(60mm, 40mm, 10mm), pin, post, roof, top), 0mm, 0mm, 0mm);",
        );
    assert!(two_sheets.contains("roof, top)"), "{two_sheets}");
    let f = write(&dir, "short_pin.datum", &two_sheets.replace("PIN", "4mm"));
    let (code, out) = run(&["assembly", &f]);
    assert_eq!(code, Some(1), "{out}");
    assert!(
        out.contains("NOT RETAINED: part #1 on its pin / guide slide-off")
            && out.contains("[E0366]")
            && out.contains("LOOSE: part #1"),
        "the link leaves the 4 mm pin before it reaches the roof:\n{out}"
    );
    for (what, roof) in [("two sheets", true), ("one", false)] {
        let src = two_sheets.replace("PIN", "8mm");
        let src = if roof {
            src
        } else {
            src.replace("roof, top)", "roof)")
        };
        let f = write(&dir, "long_pin.datum", &src);
        let (_, out) = run(&["assembly", &f]);
        assert_eq!(
            out.matches("RETAINED: part #1 on its pin / guide slide-off — stopped by part #0")
                .count(),
            2,
            "a roof of {what}: the link is still on its 8 mm pin when it meets it:\n{out}"
        );
        assert!(!out.contains("NOT RETAINED"), "{out}");
    }
}

/// A link swinging 90° on the shoulder of a printed M6 screw screwed into a block; the
/// screw's Ø10 mm head is `HEAD` (12 Ø1 mm ridges fused around it, or 12 grooves cut into
/// it: a `circular_pattern`, which neither the turn envelope nor the turn core traces).
const KNURLED_SCREW: &str = r#"
struct Axle { d: Length }
fn main() {
    process fdm;
    let hole = move(rotate(printed_thread_hole(6mm, 1mm, 8mm), 1, 0, 0, 180deg), 10mm, 10mm, 12mm);
    let block = cut(box(20mm, 20mm, 12mm), hole);
    let thread = printed_thread(6mm, 1mm, 5mm);
    let shoulder = move(cylinder(7mm, 4.2mm, datum_z()), 0mm, 0mm, -4.2mm);
    let knurl = move(circular_pattern(cylinder(1mm, 4mm, datum_z()), 12, 5mm, datum_z()), 0mm, 0mm, -8.2mm);
    let head = move(cylinder(10mm, 4mm, datum_z()), 0mm, 0mm, -8.2mm);
    let bolt = HEAD;
    screw(hole, thread);
    let bore = cylinder(7.4mm, 4mm, datum_z());
    let link = cut(move(box(30mm, 10mm, 4mm), -5mm, -5mm, 0mm), bore);
    pivot(provide(bolt.shoulder, Axle { d: 7mm }, shoulder), provide(link.bore, Axle { d: 7.4mm }, bore), 0deg, 90deg);
    obligation(clearance(bolt, link) >= 0.1mm, fdm);
    let demo = assembly(block, bolt, link);
    emit demo;
}
"#;

// Value: protects=a screwed part an assembly view cannot turn (W0771: a pattern in it) reaches
// every analysis of that view — its collision, moving and insertion verdicts and the
// obligations read on the check view are INDETERMINATE (named), a slide-off claim it would
// stop is not RETAINED, and W0771 is printed by `assembly` and `build -o` with exit 3;
// fails_when=the lowering drops the untraced list (bolt / link "PASS", the link "RETAINED …
// stopped by part #1", the clearance obligation PASS, no W0771, exit 0 / 1); why_new=W0771 was
// only ever printed by `verify`, and no analysis read it; seam=none; no_claim=the turn
// envelope of a part whose thread frame cannot be derived (no design reaches it)
#[test]
fn a_screwed_part_the_views_cannot_turn_leaves_its_verdicts_indeterminate() {
    let dir = scratch("knurled");
    let ridges = write(
        &dir,
        "ridges.datum",
        &KNURLED_SCREW.replace("HEAD", "fuse(head, knurl, shoulder, thread)"),
    );
    let (code, out) = run(&["assembly", &ridges]);
    assert_eq!(code, Some(3), "{out}");
    assert!(
        out.contains("[W0771]") && out.contains("the turn envelope of screwed part #1 `bolt` cannot be built (it contains a `circularpattern`"),
        "W0771 is printed:\n{out}"
    );
    let untraced = "screwed part #1 `bolt` stands at its modeled angle only (its turn envelope cannot be built";
    assert!(
        out.contains(&format!("INDETERMINATE: parts #1 / #2 — common volume 0mm³ within the intended allowance (1mm³): no collision; but {untraced}")),
        "the bolt / link pair is not passed at the drawn angle:\n{out}"
    );
    assert!(
        out.contains("INDETERMINATE: `bolt` / `link` — ")
            && out.contains("not proven clear at every angle"),
        "the moving pair:\n{out}"
    );
    assert!(
        out.contains(&format!(
            "INDETERMINATE: insertion order is indeterminate: {untraced}"
        )),
        "the insertion order:\n{out}"
    );
    assert!(
        !out.contains("PASS: parts #1 / #2")
            && !out.contains("ORDERED")
            && !out.contains("OK: assembly"),
        "{out}"
    );
    // `build -o`: the clearance obligation is measured on the check view.
    let step = dir.join("ridges.step");
    let (code, out) = run(&["build", &ridges, "-o", &step.to_string_lossy()]);
    assert_eq!(code, Some(3), "{out}");
    assert!(
        out.contains("[W0771]")
            && out.contains("the turn envelope of screwed part #1 `bolt` cannot be built"),
        "{out}"
    );
    assert!(
        out.contains("INDETERMINATE: clearance(bolt, link) >= 0.1mm") && out.contains(untraced),
        "the obligation is not passed at the drawn angle:\n{out}"
    );

    // Grooves cut into the head: the envelope is the head's (a cut only removes), but the
    // retention view's turn core is empty — the head cannot be shown to stop the link.
    let grooves = write(
        &dir,
        "grooves.datum",
        &KNURLED_SCREW.replace("HEAD", "cut(fuse(head, shoulder, thread), knurl)"),
    );
    let (code, out) = run(&["assembly", &grooves]);
    assert_eq!(code, Some(3), "{out}");
    assert!(
        out.contains("[W0771]") && out.contains("the turn core of screwed part #1 `bolt` cannot be built (nothing of it is kept at every angle)"),
        "W0771 is printed:\n{out}"
    );
    assert!(
        out.contains("INDETERMINATE: part #2 on its pin / guide slide-off — screwed part #1 `bolt` stands at its modeled angle only (its turn core cannot be built"),
        "the head is no proven stop:\n{out}"
    );
    assert!(
        out.contains("RETAINED: part #2 on its pin / guide slide-off — stopped by part #0"),
        "{out}"
    );
    assert!(
        !out.contains("stopped by part #1") && !out.contains("no loose parts"),
        "{out}"
    );
}

/// A lid turning on a pin of the base (stopped on it by the plate and a roof) and set down
/// on the base by a `rest`, both frames `LIFT` high; a disc nested in a pocket of the base
/// under the lid, away from the roof.
const LID_OVER_A_DISC: &str = r#"
struct Axle { d: Length }
struct S { d: Length }
struct Seat { d: Length }
fn main() {
    process fdm;
    let pin = move(cylinder(7mm, 8mm, datum_z()), 20mm, 20mm, 10mm);
    let roof = move(box(46mm, 10mm, 4mm), 14mm, 15mm, 20mm);
    let post = move(box(6mm, 10mm, 10mm), 54mm, 15mm, 10mm);
    let pocket = move(cylinder(6mm, 10mm, datum_z()), 30mm, 32mm, 7mm);
    let base = cut(fuse(box(60mm, 40mm, 10mm), pin, post, roof), pocket);
    provide(base.pocket, Seat { d: 6mm }, pocket);
    let axle = move(cylinder(7mm, 8mm, datum_z()), 20mm, 20mm, LIFT);
    let bore = cylinder(7.4mm, 4mm, datum_z());
    let lid = cut(move(box(24mm, 24mm, 4mm), -5mm, -5mm, 0mm), bore);
    pivot(provide(base.pin, Axle { d: 7mm }, axle), provide(lid.bore, Axle { d: 7.4mm }, bore));
    rest(provide(base.seat, S { d: 1mm }, move(cylinder(1mm, 0.2mm, datum_z()), 30mm, 25mm, LIFT)), provide(lid.foot, S { d: 1mm }, move(cylinder(1mm, 0.2mm, datum_z()), 10mm, 5mm, 0mm)));
    let disc = cylinder(5.6mm, 2mm, datum_z());
    provide(disc.seat, Seat { d: 6mm }, disc);
    nest(base.pocket, disc.seat);
    let demo = assembly(base, lid, disc);
    emit demo;
}
"#;

// Value: protects=a part whose `rest` contact is not proven (E0786) is no stop for another
// part's retention claim, even once its own slide-off claims hold; fails_when=the fixpoint
// re-admits the floating lid (its pivot claims are stopped by the base) and the disc reads
// "RETAINED … retained by part #1" next to the lid's E0786; why_new=the rest-contact check only
// kept a floating part out of the base set, and no test had it over another part; seam=none;
// no_claim=an unmeasured rest (W0786) — its blocked claim is INDETERMINATE by construction
#[test]
fn a_lid_that_floats_on_its_rest_holds_nothing_down() {
    let dir = scratch("lid");
    let touching = write(
        &dir,
        "touching.datum",
        &LID_OVER_A_DISC.replace("LIFT", "10mm"),
    );
    let (_, out) = run(&["assembly", &touching]);
    assert!(
        out.contains("RETAINED: part #2 nest lift-out — retained by part #1"),
        "the lid on the base holds the disc:\n{out}"
    );
    assert!(
        !out.contains("E0786") && out.contains("no loose parts"),
        "{out}"
    );
    let floating = write(
        &dir,
        "floating.datum",
        &LID_OVER_A_DISC.replace("LIFT", "11mm"),
    );
    let (code, out) = run(&["assembly", &floating]);
    assert_eq!(code, Some(1), "{out}");
    assert!(
        out.contains("[E0786]") && out.contains("it floats 0.2mm away from its support"),
        "{out}"
    );
    assert!(
        out.contains(
            "NOT RETAINED: part #2 nest lift-out — part #1 is in the way, but its `rest` contact is not \
             proven, so it is not shown where it stands and holds nothing"
        ),
        "the floating lid holds nothing:\n{out}"
    );
    assert!(
        out.contains("LOOSE: part #2") && !out.contains("retained by part #1"),
        "{out}"
    );
}

/// [`KNURLED_SCREW`]'s untraceable bolt and link, plus a second link swinging on a pin of the
/// block 40 mm away from the bolt.
const KNURLED_SCREW_AND_FAR_LINK: &str = r#"
struct Axle { d: Length }
fn main() {
    process fdm;
    let hole = move(rotate(printed_thread_hole(6mm, 1mm, 8mm), 1, 0, 0, 180deg), 10mm, 10mm, 12mm);
    let pin2 = move(cylinder(7mm, 4.2mm, datum_z()), 50mm, 10mm, 12mm);
    let block = cut(fuse(box(60mm, 20mm, 12mm), pin2), hole);
    let thread = printed_thread(6mm, 1mm, 5mm);
    let shoulder = move(cylinder(7mm, 4.2mm, datum_z()), 0mm, 0mm, -4.2mm);
    let knurl = move(circular_pattern(cylinder(1mm, 4mm, datum_z()), 12, 5mm, datum_z()), 0mm, 0mm, -8.2mm);
    let head = move(cylinder(10mm, 4mm, datum_z()), 0mm, 0mm, -8.2mm);
    let bolt = fuse(head, knurl, shoulder, thread);
    screw(hole, thread);
    let bore = cylinder(7.4mm, 4mm, datum_z());
    let link = cut(move(box(30mm, 10mm, 4mm), -5mm, -5mm, 0mm), bore);
    pivot(provide(bolt.shoulder, Axle { d: 7mm }, shoulder), provide(link.bore, Axle { d: 7.4mm }, bore), 0deg, 90deg);
    let bore2 = cylinder(7.4mm, 4mm, datum_z());
    let link2 = cut(move(box(12mm, 10mm, 4mm), -5mm, -5mm, 0mm), bore2);
    pivot(provide(block.pin2, Axle { d: 7mm }, pin2), provide(link2.bore, Axle { d: 7.4mm }, bore2), 0deg, 90deg);
    let demo = assembly(block, bolt, link, link2);
    emit demo;
}
"#;

// Value: protects=a moving pair with a W0771 screwed part is listed INDETERMINATE even when
// its boxes at the modeled angle are apart over the whole sweep, so that motion's line is not
// PASS; fails_when=the box prefilter drops the far bolt / link2 pair unlisted and "PASS: motion
// of pivot #1" prints; why_new=the W0771 fold only reached pairs the sweep measured; seam=none;
// no_claim=how far the untraced part could reach at another angle (it is not bounded at all)
#[test]
fn a_far_moving_pair_of_an_untraced_screwed_part_is_not_passed() {
    let dir = scratch("far_link");
    let f = write(&dir, "far.datum", KNURLED_SCREW_AND_FAR_LINK);
    let (_, out) = run(&["assembly", &f]);
    assert!(
        out.contains(
            "INDETERMINATE: `bolt` / `link2` — apart over the whole sweep at the modeled angle; but screwed \
             part #1 `bolt` stands at its modeled angle only"
        ),
        "the far pair is listed undecided:\n{out}"
    );
    assert!(out.contains("INDETERMINATE: motion of pivot #1"), "{out}");
    assert!(!out.contains("PASS: motion of pivot"), "{out}");
}

/// A printed hex nut turned onto a stud fused onto a block (`turning(hole)`: the NUT turns,
/// so every check of it is swept through every angle — which fills its own thread groove).
/// The block also carries a guide block bounded as an `intersect` whose FIRST operand is a
/// 400 mm helper body, the way a real part is cut out of an unbounded helper: the block
/// itself is 2 mm high, 10 mm below the stud. `SIZEmm` / `PITCHmm` are the thread, `NECKmm`
/// the neck under it, `SWmm` the nut across flats, `FILLER` material fused next to the
/// thread (`""`: nothing).
const NUT_ON_STUD: &str = r#"
fn main() {
    process fdm;
    let thread = printed_thread(SIZEmm, PITCHmm, 5mm);
    let helper = move(box(12mm, 12mm, 400mm), -6mm, -6mm, -200mm);
    let limit = move(box(12mm, 12mm, 2mm), -6mm, -6mm, -12mm);
    let stud = fuse(move(box(20mm, 20mm, 12mm), -10mm, -10mm, -12mm), intersect(helper, limit),
                    move(cylinder(NECKmm, 0.22mm, datum_z()), 0mm, 0mm, -0.21mm), thread FILLER);
    let hole = printed_thread_hole(SIZEmm, PITCHmm, 5mm);
    let nut = cut(extrude(regular_profile(6, SWmm), 4mm, datum_z()), hole);
    screw(hole, thread, turning(hole));
    let demo = assembly(stud, nut);
    emit demo;
}
"#;

// Value: protects=a printed nut seated on its printed stud is SCREWED IN, not a collision, when
// the stud's part also carries a body bounded by an `intersect` — the thread-zone exemption is
// cut by where the screw's other material really is, not by the first operand of an intersect
// alone; and material genuinely fused next to the thread is still caught there;
// fails_when=`intersect` is bounded by its first operand only, so a 400 mm helper body puts the
// stud's "rest" over the whole thread zone, the exemption is cut away to nothing and the engaged
// thread reads as a hard collision of exactly the engagement annulus (M8: 48.1312mm³ of
// 3-BS-A-2049_Pfostenmutter_M8 on its post); why_new=every screw-pair proof test used parts built
// from primitives and cuts only, so a loose `intersect` bound never reached the exemption;
// seam=mechanism::trace_envelope's `K::Intersect`; no_claim=the envelope of an intersection of
// intersections (each operand only bounds the result, it is not intersected exactly)
#[test]
fn a_printed_nut_is_screwed_in_beside_an_intersected_body() {
    let dir = scratch("nut_on_stud");
    // M8 (the plain ISO profile: the crest reaches 0.51 mm past the hole's minor bore) and M6
    // (the tested printed profile: 0.115 mm).
    for (size, pitch, neck, sw, filler) in [
        ("8mm", "1.25mm", "6.6mm", "13mm", "7.6mm"),
        ("6mm", "1mm", "4.8mm", "10mm", "5.5mm"),
    ] {
        let src = |extra: &str| {
            NUT_ON_STUD
                .replace("SIZEmm", size)
                .replace("PITCHmm", pitch)
                .replace("NECKmm", neck)
                .replace("SWmm", sw)
                .replace(" FILLER", extra)
        };
        let f = write(&dir, "seated.datum", &src(""));
        let (code, out) = run(&["assembly", &f]);
        assert_eq!(code, Some(0), "{size}:\n{out}");
        assert!(
            out.contains("PASS: parts #0 / #1 — screwed in: overlap only inside the thread zone"),
            "{size}: the seated thread is the engagement, not a collision:\n{out}"
        );
        assert!(
            out.contains("ORDERED: a collision-free insertion order exists"),
            "{size}:\n{out}"
        );
        // The proof still holds: material fused next to the thread fills the nut's grooves.
        let f = write(
            &dir,
            "filled.datum",
            &src(&format!(", cylinder({filler}, 4mm, datum_z())")),
        );
        let (code, out) = run(&["assembly", &f]);
        assert_eq!(code, Some(1), "{size}:\n{out}");
        assert!(
            out.contains("FAIL: parts #0 / #1")
                && out.contains(
                    "inside the thread zone the screw meets its hole part with more than its thread"
                ),
            "{size}: a filled groove still collides:\n{out}"
        );
    }
}
