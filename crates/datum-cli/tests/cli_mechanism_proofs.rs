//! Mechanism proofs with the real kernel (`datum assembly`) that must never pass on what the
//! finished geometry does not show: a printed screw's thread-zone exemption covers its
//! thread only; a `rest` holds only a part that touches its support.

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
    let floating = write(&dir, "floating.datum", &BOARD_ON_BASE.replace("Z)", "18mm)"));
    let (code, out) = run(&["assembly", &floating]);
    assert_eq!(code, Some(1), "{out}");
    assert!(
        out.contains("[E0786]")
            && out.contains("this `rest` does not set part #1 down on part #0: it floats 8mm away from its support"),
        "the gap is reported at the rest:\n{out}"
    );
    assert!(out.contains("LOOSE: part #1"), "{out}");
    assert!(!out.contains("no loose parts") && !out.contains("OK: assembly"), "{out}");
    for (name, src) in [
        ("touching.datum", BOARD_ON_BASE.replace("Z)", "10mm)")),
        ("hung.datum", HUNG_BOLT.to_string()),
    ] {
        let f = write(&dir, name, &src);
        let (code, out) = run(&["assembly", &f]);
        assert_eq!(code, Some(0), "{name}:\n{out}");
        assert!(!out.contains("E0786") && !out.contains("W0786"), "{name}:\n{out}");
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
        let src = LINK_UNDER_A_ROOF.replace("PIN", "4mm").replace("AXLE", axle);
        let f = write(&dir, "short_pin.datum", &src);
        let (code, out) = run(&["assembly", &f]);
        assert_eq!(code, Some(1), "locator {axle}:\n{out}");
        assert!(
            out.contains("NOT RETAINED: part #1 on its pin / guide slide-off — nothing stops it from sliding off its pin / guide this way"),
            "locator {axle}: the link leaves the 4 mm pin before it reaches the roof:\n{out}"
        );
        assert!(out.contains("[E0366]") && out.contains("LOOSE: part #1"), "locator {axle}:\n{out}");
    }
    // A pin reaching to 2 mm below the roof: the roof stops the link while it is on the pin
    // (it is captive — no insertion order — which is not this test's question).
    for axle in ["20mm", "8mm"] {
        let src = LINK_UNDER_A_ROOF.replace("PIN", "8mm").replace("AXLE", axle);
        let f = write(&dir, "long_pin.datum", &src);
        let (_, out) = run(&["assembly", &f]);
        assert_eq!(
            out.matches("RETAINED: part #1 on its pin / guide slide-off — stopped by part #0").count(),
            2,
            "locator {axle}: the plate and the roof hold the link on its 8 mm pin:\n{out}"
        );
        assert!(!out.contains("NOT RETAINED") && out.contains("no loose parts"), "locator {axle}:\n{out}");
    }
}
