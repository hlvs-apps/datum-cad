//! Retention proofs with the real kernel (`datum assembly`) that may only pass on a proven
//! bound: a stop needs the finished guide to hold the carriage until it is met, and a screwed
//! part the retention view cannot turn (`W0771`) proves neither a stop nor a contact.

use std::process::Command;

fn scratch(name: &str) -> std::path::PathBuf {
    let dir = std::env::temp_dir().join(format!("datum_cli_retention_proofs_{name}_{}", std::process::id()));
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
        out.matches("RETAINED: part #1 on its pin / guide slide-off — stopped by part #0").count(),
        1,
        "the plate still stops the link itself:\n{out}"
    );
    // A plain round head is traced (its turn core): the roof stops it while the link is on its pin.
    let plain = write(&dir, "plain.datum", &LINK_WITH_A_SCREW.replace("HEAD", "fuse(head, thread)"));
    let (_, out) = run(&["assembly", &plain]);
    assert!(!out.contains("[W0771]"), "{out}");
    assert_eq!(
        out.matches("RETAINED: part #1 on its pin / guide slide-off — stopped by part #0").count(),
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
    let grooves = write(&dir, "grooves.datum", &CAP_ON_A_SCREW.replace("HEAD", "cut(fuse(head, thread), knurl)"));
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
    let plain = write(&dir, "plain.datum", &CAP_ON_A_SCREW.replace("HEAD", "fuse(head, thread)"));
    let (_, out) = run(&["assembly", &plain]);
    assert!(!out.contains("[W0786]") && !out.contains("[E0786]") && !out.contains("[W0771]"), "{out}");
}
