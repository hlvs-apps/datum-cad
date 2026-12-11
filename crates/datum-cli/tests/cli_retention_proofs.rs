//! Retention proofs with the real kernel (`datum assembly`) that may only pass on a proven
//! bound: a stop needs the finished guide to hold the carriage until it is met, and a screwed
//! part the retention view cannot turn (`W0771`) proves neither a stop nor a contact.

use std::process::Command;

fn scratch(name: &str) -> std::path::PathBuf {
    let dir = std::env::temp_dir().join(format!(
        "datum_cli_retention_proofs_{name}_{}",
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

/// A link on a 10 mm pin of the base (from the plate's top at 10 mm), a roof of the base 12 mm
/// above the link; a printed M6 bolt screwed into the link stands 4 mm above it, its Ø10 mm
/// head `HEAD` (`cut(..., knurl)`: 12 grooves of a `circular_pattern` the retention view's
/// turn core cannot trace — `W0771`; `fuse(head, thread)`: a plain round head).
const LINK_WITH_A_SCREW: &str = r#"
struct Axle { d: Length }
fn main() {
    process fdm;
    let pin = move(cylinder(7mm, 10mm, datum_z()), 20mm, 20mm, 10mm);
    let roof = move(box(60mm, 40mm, 4mm), 0mm, 0mm, 30mm);
    let post = move(box(6mm, 40mm, 20mm), 54mm, 0mm, 10mm);
    let base = fuse(box(60mm, 40mm, 10mm), pin, post, roof);
    let axle = move(cylinder(7mm, 10mm, datum_z()), 20mm, 20mm, 10mm);
    let bore = cylinder(7.4mm, 8mm, datum_z());
    let hole = move(rotate(printed_thread_hole(6mm, 1mm, 8mm), 1, 0, 0, 180deg), 20mm, 0mm, 8mm);
    let link = cut(cut(move(box(34mm, 10mm, 8mm), -5mm, -5mm, 0mm), bore), hole);
    pivot(provide(base.pin, Axle { d: 7mm }, axle), provide(link.bore, Axle { d: 7.4mm }, bore));
    let thread = printed_thread(6mm, 1mm, 5mm);
    let head = move(cylinder(10mm, 4mm, datum_z()), 0mm, 0mm, -4mm);
    let knurl = move(circular_pattern(cylinder(1mm, 4mm, datum_z()), 12, 5mm, datum_z()), 0mm, 0mm, -4mm);
    let bolt = HEAD;
    screw(hole, thread);
    let demo = assembly(base, link, bolt);
    emit demo;
}
"#;

// Value: protects=a screwed part the retention view cannot turn (W0771) that RIDES in the
// claimant's rigid cluster proves no stop: the link's slide-off up, met only by the bolt's head
// at its modeled angle (the link itself leaves the pin before the roof), is INDETERMINATE and
// names the bolt, while the link's own stop on the plate still holds; fails_when=the cluster
// is swept with the untraced bolt at its drawn angle and its hit is credited ("RETAINED: part
// #1 … stopped by part #0" twice); why_new=only an untraced claimant or stop was excluded, not
// one moving with the claimant; seam=none; no_claim=a traced head (its turn core) is a stop —
// the plain-head control
#[test]
fn an_untraced_screw_riding_with_the_hub_proves_no_stop() {
    let dir = scratch("rider");
    let grooves = write(
        &dir,
        "grooves.datum",
        &LINK_WITH_A_SCREW.replace("HEAD", "cut(fuse(head, thread), knurl)"),
    );
    // (Exit 1: the roof traps the link — no insertion order, not this test's question.)
    let (_, out) = run(&["assembly", &grooves]);
    assert!(
        out.contains("the turn core of screwed part #2 `bolt` cannot be built (nothing of it is kept at every angle)"),
        "W0771 names the bolt:\n{out}"
    );
    assert!(
        out.contains(
            "INDETERMINATE: part #1 on its pin / guide slide-off — only a part moving with it runs into \
             part #0: screwed part #2 `bolt` stands at its modeled angle only"
        ),
        "the roof is met only by the untraced bolt:\n{out}"
    );
    assert_eq!(
        out.matches("RETAINED: part #1 on its pin / guide slide-off — stopped by part #0")
            .count(),
        1,
        "the plate still stops the link itself:\n{out}"
    );
    // A plain round head is traced (its turn core): the roof stops it while the link is on its pin.
    let plain = write(
        &dir,
        "plain.datum",
        &LINK_WITH_A_SCREW.replace("HEAD", "fuse(head, thread)"),
    );
    let (_, out) = run(&["assembly", &plain]);
    assert!(!out.contains("[W0771]"), "{out}");
    assert_eq!(
        out.matches("RETAINED: part #1 on its pin / guide slide-off — stopped by part #0")
            .count(),
        2,
        "the plate and (by the head) the roof stop the link:\n{out}"
    );
}

/// A cap set down on the head of a printed M6 bolt screwed into a block; the bolt's Ø10 mm head
/// is `HEAD` (as in `LINK_WITH_A_SCREW`), its top face the `rest` support.
const CAP_ON_A_SCREW: &str = r#"
struct S { d: Length }
fn main() {
    process fdm;
    let hole = move(rotate(printed_thread_hole(6mm, 1mm, 8mm), 1, 0, 0, 180deg), 10mm, 10mm, 12mm);
    let block = cut(box(20mm, 20mm, 12mm), hole);
    let thread = printed_thread(6mm, 1mm, 5mm);
    let head = move(cylinder(10mm, 4mm, datum_z()), 0mm, 0mm, -4mm);
    let knurl = move(circular_pattern(cylinder(1mm, 4mm, datum_z()), 12, 5mm, datum_z()), 0mm, 0mm, -4mm);
    let bolt = HEAD;
    screw(hole, thread);
    let top = move(rotate(cylinder(1mm, 0.2mm, datum_z()), 1, 0, 0, 180deg), 0mm, 0mm, -4mm);
    let cap = move(box(8mm, 8mm, 3mm), -4mm, -4mm, 0mm);
    rest(provide(bolt.top, S { d: 1mm }, top), provide(cap.bottom, S { d: 1mm }, cylinder(1mm, 0.2mm, datum_z())));
    let demo = assembly(block, bolt, cap);
    emit demo;
}
"#;

// Value: protects=a `rest` on (or of) a screwed part the retention view cannot turn (W0771) is
// not shown to touch: the gap is measured at the part's modeled angle only, so the contact is
// W0786 (not proven) and names the part; fails_when=the 0 mm gap at the drawn angle passes the
// rest ("no loose parts", no W0786); why_new=`rest_contact` never read the untraced parts;
// seam=none; no_claim=a traced head (its turn core touches the cap) — the plain-head control
#[test]
fn a_rest_on_an_untraced_screw_is_not_shown_to_touch() {
    let dir = scratch("rest");
    let grooves = write(
        &dir,
        "grooves.datum",
        &CAP_ON_A_SCREW.replace("HEAD", "cut(fuse(head, thread), knurl)"),
    );
    let (code, out) = run(&["assembly", &grooves]);
    assert_eq!(code, Some(3), "{out}");
    assert!(
        out.contains("[W0786]")
            && out.contains(
                "the contact of this `rest` (part #2 on part #1) is not proven: a 0mm gap, but screwed \
                 part #1 `bolt` stands at its modeled angle only"
            ),
        "the contact on the untraced bolt is not proven:\n{out}"
    );
    assert!(!out.contains("no loose parts"), "{out}");
    let plain = write(
        &dir,
        "plain.datum",
        &CAP_ON_A_SCREW.replace("HEAD", "fuse(head, thread)"),
    );
    let (_, out) = run(&["assembly", &plain]);
    assert!(
        !out.contains("[W0786]") && !out.contains("[E0786]") && !out.contains("[W0771]"),
        "{out}"
    );
}

/// A carriage on two `ROD` long rods of the base (from the plate's top at 10 mm), joined to
/// each by `KIND` (`slide` / `rail`) with a `GUIDE` long guide locator; a roof of the base
/// 14 mm above the carriage.
const CARRIAGE_UNDER_A_ROOF: &str = r#"
struct S { d: Length }
fn main() {
    process fdm;
    let rod = move(cylinder(10mm, ROD, datum_z()), 20mm, 20mm, 10mm);
    let rod2 = move(cylinder(10mm, ROD, datum_z()), 40mm, 20mm, 10mm);
    let roof = move(box(60mm, 40mm, 4mm), 0mm, 0mm, 30mm);
    let post = move(box(6mm, 40mm, 20mm), 54mm, 0mm, 10mm);
    let base = fuse(box(60mm, 40mm, 10mm), rod, rod2, post, roof);
    let guide = move(cylinder(10mm, GUIDE, datum_z()), 20mm, 20mm, 10mm);
    let guide2 = move(cylinder(10mm, GUIDE, datum_z()), 40mm, 20mm, 10mm);
    let bore = cylinder(10.8mm, 6mm, datum_z());
    let bore2 = move(cylinder(10.8mm, 6mm, datum_z()), 20mm, 0mm, 0mm);
    let carriage = cut(cut(move(box(36mm, 16mm, 6mm), -8mm, -8mm, 0mm), bore), bore2);
    KIND(provide(base.guide, S { d: 10mm }, guide), provide(carriage.bore, S { d: 10.8mm }, bore), 0mm, 4mm);
    KIND(provide(base.guide2, S { d: 10mm }, guide2), provide(carriage.bore2, S { d: 10.8mm }, bore2), 0mm, 4mm);
    let demo = assembly(base, carriage);
    emit demo;
}
"#;

// Value: protects=a slide's / rail's slide-off limit is bounded by its FINISHED guide and bore,
// not by the locators: a roof the carriage only meets after it is off its 4 mm rods (it escapes
// sideways first) does not retain it, while a roof met on 18 mm rods does; fails_when=the limit
// is the locators' (20 mm guide locators on the 4 mm rods let the roof 14 mm up count:
// "RETAINED … stopped by part #0" four times, no E0366); why_new=only a pivot's limit was
// bounded by its finished pin; seam=none; no_claim=a guide the rays cannot see (the groove
// test)
#[test]
fn a_carriage_off_its_guide_before_the_roof_is_not_retained_by_it() {
    let dir = scratch("carriage");
    let stopped = "RETAINED: part #1 on its pin / guide slide-off — stopped by part #0";
    for kind in ["slide", "rail"] {
        for guide in ["20mm", "4mm"] {
            let src = CARRIAGE_UNDER_A_ROOF
                .replace("KIND", kind)
                .replace("ROD", "4mm")
                .replace("GUIDE", guide);
            let f = write(&dir, "short_rods.datum", &src);
            let (_, out) = run(&["assembly", &f]);
            assert_eq!(
                out.matches(
                    "NOT RETAINED: part #1 on its pin / guide slide-off — nothing stops it from sliding off \
                     its pin / guide this way"
                )
                .count(),
                2,
                "{kind}, guide locators {guide}: the carriage leaves the 4 mm rods before the roof:\n{out}"
            );
            assert!(
                out.contains("[E0366]") && out.contains("LOOSE: part #1"),
                "{kind} {guide}:\n{out}"
            );
            assert_eq!(
                out.matches(stopped).count(),
                2,
                "{kind} {guide}: only the plate stops it:\n{out}"
            );
        }
        for guide in ["20mm", "18mm"] {
            let src = CARRIAGE_UNDER_A_ROOF
                .replace("KIND", kind)
                .replace("ROD", "18mm")
                .replace("GUIDE", guide);
            let f = write(&dir, "long_rods.datum", &src);
            let (_, out) = run(&["assembly", &f]);
            assert_eq!(
                out.matches(stopped).count(),
                4,
                "{kind}, guide locators {guide}: the plate and the roof hold the carriage on its 18 mm rods:\n{out}"
            );
            assert!(
                !out.contains("NOT RETAINED") && out.contains("no loose parts"),
                "{kind} {guide}:\n{out}"
            );
        }
    }
}

/// A tenon keyed (`rail`) in a slot of the base, open at x = 0 and closed at x = 50; the rail's
/// frame on the slot's axis, its guide locator spanning the slot. `SLOT` is the slot (a plain
/// box open at its top, or a Ø6 mm channel under a 2 mm neck — a T-slot), `TENON` the carriage
/// (a box in the plain slot, or a Ø5 mm tenon on a 1.4 mm neck under a block above the base),
/// `DG` / `DC` the guide's / carriage's diameters.
const TENON_IN_A_SLOT: &str = r#"
struct S { d: Length }
fn main() {
    process fdm;
    let base = cut(box(60mm, 20mm, 12mm), SLOT);
    let tenon = TENON;
    let along = move(rotate(fuse(cylinder(1mm, 0.2mm, datum_z()), move(cylinder(1mm, 50mm, datum_z()), 0mm, 0mm, -20mm)), 0, 1, 0, 90deg), 20mm, 10mm, 6mm);
    let key = move(rotate(cylinder(1mm, 10mm, datum_z()), 0, 1, 0, 90deg), 20mm, 10mm, 6mm);
    rail(provide(base.slot, S { d: DG }, along), provide(tenon.key, S { d: DC }, key), 0mm, 5mm);
    let demo = assembly(base, tenon);
    emit demo;
}
"#;

/// The plain slot: 6 mm wide, open at the top, its floor 3.5 mm under the rail's axis.
fn plain_slot(dg: &str, dc: &str) -> String {
    TENON_IN_A_SLOT
        .replace("SLOT", "move(box(51mm, 6mm, 10mm), -1mm, 7mm, 2.5mm)")
        .replace("TENON", "move(box(10mm, 5.6mm, 9mm), 20mm, 7.2mm, 3mm)")
        .replace("DG", dg)
        .replace("DC", dc)
}

/// The T-slot: a Ø6 mm channel on the rail's axis under a 2 mm neck; the carriage a Ø5 mm
/// tenon on a 1.4 mm neck under a block 1 mm above the base.
fn t_slot() -> String {
    TENON_IN_A_SLOT
        .replace(
            "SLOT",
            "fuse(move(rotate(cylinder(6mm, 51mm, datum_z()), 0, 1, 0, 90deg), -1mm, 10mm, 6mm), \
             move(box(51mm, 2mm, 7mm), -1mm, 9mm, 6mm))",
        )
        .replace(
            "TENON",
            "fuse(move(rotate(cylinder(5mm, 10mm, datum_z()), 0, 1, 0, 90deg), 20mm, 10mm, 6mm), \
             move(box(10mm, 1.4mm, 7.5mm), 20mm, 9.3mm, 6mm), move(box(10mm, 10mm, 3mm), 20mm, 5mm, 13mm))",
        )
        .replace("DG", "6mm")
        .replace("DC", "5mm")
}

// Value: protects=a rail proves a stop only where its finished groove is measured: the closed end
// of a plain slot (the tenon could lift out of it; or the diameters are 1 mm markers, so no ray
// sees a guide) is INDETERMINATE and says why, while the closed end of a T-slot that holds the
// tenon is RETAINED; the open end, where nothing is in the way, is NOT RETAINED (E0366) either
// way; fails_when=the locators' length alone passes the plain slot's closed end ("RETAINED …
// stopped by part #0"), an unmeasured guide also hides the open end (INDETERMINATE, no E0366), or
// the groove is never measured (the T-slot's closed end INDETERMINATE); why_new=no rail test had
// a groove; seam=none; no_claim=a groove whose neck spans more than one of its 16 rays
#[test]
fn a_stop_in_a_groove_counts_only_where_the_groove_is_measured() {
    let dir = scratch("tenon");
    let slides_off = "NOT RETAINED: part #1 on its pin / guide slide-off — nothing stops it from sliding off its pin \
                      / guide this way";
    for (dg, dc) in [("1mm", "1mm"), ("6mm", "5.6mm")] {
        let f = write(&dir, "plain.datum", &plain_slot(dg, dc));
        let (code, out) = run(&["assembly", &f]);
        assert_eq!(code, Some(1), "{dg} / {dc}:\n{out}");
        assert!(
            out.contains(
                "INDETERMINATE: part #1 on its pin / guide slide-off — it runs into part #0 within the \
                 engaged length its locators declare, but the finished geometry does not show the `rail`'s \
                 guide inside its carriage's bore nor its carriage's tenon held in a groove of its guide"
            ),
            "{dg} / {dc}: the plain slot's closed end is no proven stop:\n{out}"
        );
        assert!(
            out.contains(slides_off) && out.contains("[E0366]"),
            "{dg} / {dc}: the open end:\n{out}"
        );
        assert!(
            !out.contains("RETAINED: part #1 on its pin / guide slide-off — stopped by"),
            "{out}"
        );
    }
    let f = write(&dir, "t_slot.datum", &t_slot());
    let (code, out) = run(&["assembly", &f]);
    assert_eq!(code, Some(1), "{out}");
    assert_eq!(
        out.matches("RETAINED: part #1 on its pin / guide slide-off — stopped by part #0")
            .count(),
        1,
        "the T-slot's closed end holds the tenon:\n{out}"
    );
    assert!(
        out.contains(slides_off) && out.contains("[E0366]"),
        "the open end:\n{out}"
    );
    assert!(!out.contains("INDETERMINATE: part #1"), "{out}");
}

/// A carriage keyed (`rail`) by a round tenon (Ø`TD` on a `TN` wide neck, under a block
/// 0.5 mm above the base) in a keyhole groove of the base (a Ø4.5 mm channel under a `GN`
/// wide neck), open at x = 0 and closed at x = 50 — the fischertechnik motor of issue #28 in
/// its groove. The rail's frame sits `FZ` across the axis from the groove's (9 mm: on the
/// block, as the motor's sits on its own axis) and its interfaces' diameters are `DG` /
/// `DC`.
const KEYHOLE: &str = r#"
struct S { d: Length }
fn main() {
    process fdm;
    let groove = fuse(move(rotate(cylinder(4.5mm, 51mm, datum_z()), 0, 1, 0, 90deg), -1mm, 10mm, 6mm),
                      move(box(51mm, GN, 7mm), -1mm, 10mm - GN / 2.0, 6mm));
    let base = cut(box(60mm, 20mm, 12mm), groove);
    let tenon = fuse(move(rotate(cylinder(TD, 10mm, datum_z()), 0, 1, 0, 90deg), 20mm, 10mm, 6mm),
                     move(box(10mm, TN, 6.6mm), 20mm, 10mm - TN / 2.0, 6mm),
                     move(box(10mm, 20mm, 4.5mm), 20mm, 0mm, 12.5mm));
    let along = move(rotate(fuse(cylinder(1mm, 0.2mm, datum_z()), move(cylinder(1mm, 50mm, datum_z()), 0mm, 0mm, -20mm)), 0, 1, 0, 90deg), 20mm, 10mm, 6mm + FZ);
    let key = move(rotate(cylinder(1mm, 10mm, datum_z()), 0, 1, 0, 90deg), 20mm, 10mm, 6mm + FZ);
    rail(provide(base.slot, S { d: DG }, along), provide(tenon.key, S { d: DC }, key), 0mm, 5mm);
    let demo = assembly(base, tenon);
    emit demo;
}
"#;

fn keyhole(td: &str, tn: &str, gn: &str, fz: &str, dg: &str, dc: &str) -> String {
    KEYHOLE
        .replace("TD", td)
        .replace("TN", tn)
        .replace("GN", gn)
        .replace("FZ", fz)
        .replace("DG", dg)
        .replace("DC", dc)
}

// Value: protects=a rail's tenon captured in a keyhole groove is measured in the section
// wherever the rail's frame sits and whatever its interfaces' `d` say: the closed end holds
// a Ø4 tenon under a 3.4 mm neck (RETAINED, frame 9 mm off on 1 mm markers, and on the axis
// with honest diameters); a Ø3 tenon narrower than the neck, or a 4.2 mm neck wider than the
// Ø4 tenon, proves no stop (INDETERMINATE); the open end is NOT RETAINED (E0366) every
// time; fails_when=the groove is probed on the declared diameters around the frame (issue
// #28 RC5: the motor #217 INDETERMINATE, LOOSE), 16 rays reject a 3.4 mm neck, or a tenon
// that fits through its neck is counted held; why_new=issue #28 RC5; seam=the kernel's
// rays and point classifier; no_claim=a tenon that changes its section between the axial
// samples
#[test]
fn a_tenon_wider_than_its_keyhole_neck_is_held_wherever_the_frame_sits() {
    let dir = scratch("keyhole");
    let slides_off = "NOT RETAINED: part #1 on its pin / guide slide-off — nothing stops it from sliding off its pin \
                      / guide this way";
    let stopped = "RETAINED: part #1 on its pin / guide slide-off — stopped by part #0";
    let unproven = "INDETERMINATE: part #1 on its pin / guide slide-off — it runs into part #0 within the \
                    engaged length its locators declare, but the finished geometry does not show the `rail`'s \
                    guide inside its carriage's bore nor its carriage's tenon held in a groove of its guide";
    for (fz, dg, dc) in [("9mm", "1mm", "1mm"), ("0mm", "4.5mm", "4mm")] {
        let f = write(
            &dir,
            "held.datum",
            &keyhole("4mm", "2.8mm", "3.4mm", fz, dg, dc),
        );
        let (code, out) = run(&["assembly", &f]);
        assert_eq!(code, Some(1), "frame {fz}, d {dg} / {dc}:\n{out}");
        assert_eq!(
            out.matches(stopped).count(),
            1,
            "frame {fz}, d {dg} / {dc}: the closed end holds the tenon:\n{out}"
        );
        assert!(
            out.contains(slides_off) && out.contains("[E0366]"),
            "the open end:\n{out}"
        );
        assert!(!out.contains("INDETERMINATE: part #1"), "{out}");
    }
    for (what, src) in [
        (
            "a Ø3 tenon in the 3.4 mm neck",
            keyhole("3mm", "2mm", "3.4mm", "9mm", "1mm", "1mm"),
        ),
        (
            "the Ø4 tenon in a 4.2 mm neck",
            keyhole("4mm", "2.8mm", "4.2mm", "9mm", "1mm", "1mm"),
        ),
    ] {
        let f = write(&dir, "free.datum", &src);
        let (code, out) = run(&["assembly", &f]);
        assert_eq!(code, Some(1), "{what}:\n{out}");
        assert!(
            out.contains(unproven),
            "{what}: no stop is proven, the tenon can leave the groove sideways:\n{out}"
        );
        assert!(!out.contains(stopped), "{what}:\n{out}");
        assert!(
            out.contains(slides_off) && out.contains("[E0366]"),
            "{what}: the open end:\n{out}"
        );
    }
}

/// The 3.4 mm keyhole groove of [`KEYHOLE`] in a 40 mm long base, open at both ends, a 2 mm
/// floor running on to an end block at x = 49.5..54.5 — 9.5 mm past the groove's end — and
/// the Ø4 tenon (x = 20..30) on its rail, frame on the block.
const KEYHOLE_SHORT: &str = r#"
struct S { d: Length }
fn main() {
    process fdm;
    let groove = fuse(move(rotate(cylinder(4.5mm, 51mm, datum_z()), 0, 1, 0, 90deg), -1mm, 10mm, 6mm),
                      move(box(51mm, 3.4mm, 7mm), -1mm, 10mm - 3.4mm / 2.0, 6mm));
    let base = fuse(cut(box(40mm, 20mm, 12mm), groove), box(54.5mm, 20mm, 2mm),
                    move(box(5mm, 20mm, 20mm), 49.5mm, 0mm, 0mm));
    let tenon = fuse(move(rotate(cylinder(4mm, 10mm, datum_z()), 0, 1, 0, 90deg), 20mm, 10mm, 6mm),
                     move(box(10mm, 2.8mm, 6.6mm), 20mm, 10mm - 2.8mm / 2.0, 6mm),
                     move(box(10mm, 20mm, 4.5mm), 20mm, 0mm, 12.5mm));
    let along = move(rotate(fuse(cylinder(1mm, 0.2mm, datum_z()), move(cylinder(1mm, 50mm, datum_z()), 0mm, 0mm, -20mm)), 0, 1, 0, 90deg), 20mm, 10mm, 15mm);
    let key = move(rotate(cylinder(1mm, 10mm, datum_z()), 0, 1, 0, 90deg), 20mm, 10mm, 15mm);
    rail(provide(base.slot, S { d: 1mm }, along), provide(tenon.key, S { d: 1mm }, key), 0mm, 5mm);
    let demo = assembly(base, tenon);
    emit demo;
}
"#;

// Value: protects=a groove capture holds only while the ONE section it was certified in (the
// carriage's spokes are exact material only there) still faces the guide's walls: the
// rearmost section station of the tenon (x = 21.25) leaves the 40 mm groove after 18.75 mm,
// so the end block 19.5 mm ahead is no proven stop (no RETAINED), but the tenon may still be
// held when it meets it, so that side is no slide-off either (INDETERMINATE, no E0366); the
// open end stays NOT RETAINED, E0366; fails_when=the engagement credits the carriage's other
// sections, known only at sampled points, while they still face the walls (review finding
// outside-voice#5: `(cb - ga, gb - ca)` gives 20 mm, the block counts — RETAINED), or the
// groove's lower bound is read as the slide-off distance (pass-2 outside-voice#2: a second
// NOT RETAINED / E0366 at the block); why_new=outside-voice#5, p2 outside-voice#2;
// seam=the kernel's rays and point classifier; no_claim=this uniform tenon is in fact still
// 0.5 mm deep in the groove at the block — the bound is conservative there, a stop past the
// last certified section's exit is never counted
#[test]
fn a_groove_capture_holds_only_while_its_certified_section_faces_the_walls() {
    let dir = scratch("keyhole_short");
    let f = write(&dir, "short.datum", KEYHOLE_SHORT);
    let (code, out) = run(&["assembly", &f]);
    assert_eq!(code, Some(1), "{out}");
    assert!(
        !out.contains("RETAINED: part #1 on its pin / guide slide-off — stopped by part #0"),
        "the block lies past where the certified section leaves the groove's walls:\n{out}"
    );
    assert!(
        out.contains(
            "NOT RETAINED: part #1 on its pin / guide slide-off — nothing stops it from sliding off \
             its pin / guide this way"
        ) && out.contains("[E0366]"),
        "the open end:\n{out}"
    );
    // The block side: the tenon may still be held there, so neither a stop nor a slide-off.
    assert_eq!(
        out.matches("NOT RETAINED: part #1").count(),
        1,
        "only the open end slides off:\n{out}"
    );
    assert_eq!(out.matches("[E0366]").count(), 1, "{out}");
    assert!(
        out.contains(
            "INDETERMINATE: part #1 on its pin / guide slide-off — it runs into part #0 beyond the \
             length its tenon is proven held in a groove of its guide"
        ),
        "the block side is undecided:\n{out}"
    );
}

/// A Ø6 round tenon (x = 20..30) on a 1.6 mm neck in a Ø6.6 keyhole channel under a 2 mm
/// neck, the rail's frame on the tenon's axis: its section has more distinct candidate
/// centres than the whole budget. The groove ends at x = 40, an end block stands at
/// x = 47..52 — 17 mm ahead of the tenon.
const KEYHOLE_ROUND: &str = r#"
struct S { d: Length }
fn main() {
    process fdm;
    let groove = fuse(move(rotate(cylinder(6.6mm, 51mm, datum_z()), 0, 1, 0, 90deg), -1mm, 10mm, 7mm),
                      move(box(51mm, 2mm, 8mm), -1mm, 9mm, 7mm));
    let base = fuse(cut(box(40mm, 20mm, 14mm), groove), box(52mm, 20mm, 2mm),
                    move(box(5mm, 20mm, 25mm), 47mm, 0mm, 0mm));
    let tenon = fuse(move(rotate(cylinder(6mm, 10mm, datum_z()), 0, 1, 0, 90deg), 20mm, 10mm, 7mm),
                     move(box(10mm, 1.6mm, 8mm), 20mm, 9.2mm, 7mm),
                     move(box(10mm, 20mm, 4.5mm), 20mm, 0mm, 14.5mm));
    let along = move(rotate(fuse(cylinder(1mm, 0.2mm, datum_z()), move(cylinder(1mm, 50mm, datum_z()), 0mm, 0mm, -20mm)), 0, 1, 0, 90deg), 20mm, 10mm, 7mm);
    let key = move(rotate(cylinder(1mm, 10mm, datum_z()), 0, 1, 0, 90deg), 20mm, 10mm, 7mm);
    rail(provide(base.slot, S { d: 6.6mm }, along), provide(tenon.key, S { d: 6mm }, key), 0mm, 5mm);
    let demo = assembly(base, tenon);
    emit demo;
}
"#;

// Value: protects=the groove search's candidate budget is shared by every section station:
// the rearmost station (x = 21.25) proves the tenon held for 18.75 mm, so the end block
// 17 mm ahead stops it (RETAINED) and only the open end slides off (NOT RETAINED, E0366);
// fails_when=the midpoint station uses up all 48 candidates and proves only 15 mm (pass-2
// review outside-voice#3: no stop proven at the block); why_new=p2 outside-voice#3;
// seam=the kernel's rays and point classifier; no_claim=a station whose proving centre
// ranks past its share of the budget
#[test]
fn every_groove_station_gets_a_share_of_the_candidate_budget() {
    let dir = scratch("keyhole_round");
    let f = write(&dir, "round.datum", KEYHOLE_ROUND);
    let (code, out) = run(&["assembly", &f]);
    assert_eq!(code, Some(1), "{out}");
    assert_eq!(
        out.matches("RETAINED: part #1 on its pin / guide slide-off — stopped by part #0")
            .count(),
        1,
        "the end block stops the tenon while a certified section holds it:\n{out}"
    );
    assert!(
        out.contains(
            "NOT RETAINED: part #1 on its pin / guide slide-off — nothing stops it from sliding off \
             its pin / guide this way"
        ) && out.contains("[E0366]"),
        "the open end:\n{out}"
    );
    assert!(!out.contains("INDETERMINATE: part #1"), "{out}");
}

/// The spring plunger of `datum-core`'s statics fixtures: a plate with a 7 mm square hole
/// riding a 6 mm square key of the base (`rail`), a coil between them, a glued cap.
const PLUNGER: &str = include_str!("../../datum-core/tests/fixtures/spring_statics_plunger.datum");

// Value: protects=a carriage's capture in its guide's section is proven against sideways
// TRANSLATION only, so it bounds a `rail`'s engagement (keyed: no spin) but never a
// `slide`'s, whose carriage turns freely (a flat tenon turned a quarter turn leaves through
// the neck it spans): the plunger on its key as a `rail` mounts (ORDERED), the same plunger
// declared a `slide` gets no finished guide engagement for its guide entry (W0832, no
// order); fails_when=the mounting search reads a slide's guide engagement from the
// translation-only groove certificate (review finding #3 of issue #28: ORDERED for the
// slide); why_new=review finding #3; seam=spring_mount's guide entry and rail release;
// no_claim=a rail whose geometry does not key it (the rail's declaration is trusted)
#[test]
fn a_slide_never_takes_its_guide_engagement_from_a_groove_capture() {
    let dir = scratch("plunger");
    let rail = write(&dir, "rail.datum", PLUNGER);
    let (code, out) = run(&["assembly", &rail]);
    assert_eq!(code, Some(0), "{out}");
    assert!(
        out.contains("ORDERED: a collision-free insertion order exists"),
        "{out}"
    );
    let src = PLUNGER.replace("    rail(g, c, 0mm, 8mm);", "    slide(g, c, 0mm, 8mm);");
    assert_ne!(src, PLUNGER);
    let slide = write(&dir, "slide.datum", &src);
    let (_, out) = run(&["assembly", &slide]);
    assert!(
        out.contains("guide entry: finished guide engagement could not be measured")
            && out.contains("[W0832]")
            && !out.contains("ORDERED: a collision-free insertion order exists"),
        "the slide's guide entry has no proven engagement:\n{out}"
    );
}
