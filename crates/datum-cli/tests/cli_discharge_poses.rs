//! `datum verify` on a MECHANISM design (printed screws / mechanism joints): which pose and
//! which view an obligation's operands are measured in, and how an `interference(x)` report
//! names them. Requires the default `occt` feature.

use std::process::Command;

fn scratch(name: &str) -> std::path::PathBuf {
    let dir = std::env::temp_dir().join(format!(
        "datum_cli_discharge_poses_{name}_{}",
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
        .env("DATUM_GEOM_CACHE", "off")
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

/// The verdict line of the obligation whose description starts with `what`.
fn verdict<'a>(out: &'a str, what: &str) -> &'a str {
    out.lines()
        .find(|l| {
            ["PASS: ", "FAIL: ", "INDETERMINATE: "]
                .iter()
                .any(|t| l.strip_prefix(t).is_some_and(|r| r.starts_with(what)))
        })
        .unwrap_or_else(|| panic!("no verdict for `{what}` in:\n{out}"))
}

/// A printed M6 screw (hex head, shoulder, 5 mm of thread) screwed into a block, its
/// shoulder seated on the block's top: a mechanism design. `EXTRA` adds statements.
const SCREWED: &str = r#"
fn main() {
    process fdm;
    let hole = move(rotate(printed_thread_hole(6mm, 1mm, 8mm), 1, 0, 0, 180deg), 10mm, 10mm, 12mm);
    let block = cut(box(20mm, 20mm, 12mm), hole);
    let thread = printed_thread(6mm, 1mm, 5mm);
    let shoulder = move(cylinder(7mm, 4.2mm, datum_z()), 0mm, 0mm, -4.2mm);
    let bolt = fuse(move(extrude(regular_profile(6, 10mm), 4mm, datum_z()), 0mm, 0mm, -8.2mm), shoulder, thread);
    screw(hole, thread);
    EXTRA
}
"#;

// Value: protects=an `interference(x)` report on a union of assembly members (measured as the
// flat compound of its leaf members) names each overlapping solid by the members it lies in;
// fails_when=the flat compound's paths are decoded with the NESTED union tree, so the second
// board reads as the group `bretter` and the third as the unnamed root; why_new=no test put
// `interference(x)` on a nested union of a mechanism's members; seam=none; no_claim=the
// verdict (it was right before)
#[test]
fn an_interference_report_on_a_union_of_members_names_its_leaves() {
    let dir = scratch("flat_names");
    let src = SCREWED.replace(
        "EXTRA",
        "let kopf = move(box(5mm, 5mm, 5mm), 40mm, 0mm, 0mm);
    let brett = move(box(5mm, 5mm, 5mm), 60mm, 0mm, 0mm);
    let brett2 = move(box(5mm, 5mm, 5mm), 62mm, 0mm, 0mm);
    let bretter = union(brett, brett2);
    let teile = union(kopf, bretter);
    obligation(interference(teile) <= 0.0, fdm);
    let demo = assembly(block, bolt, kopf, brett, brett2);
    emit demo;",
    );
    let f = write(&dir, "names.datum", &src);
    let (code, out) = run(&["verify", &f]);
    let line = verdict(&out, "interference(teile)");
    assert!(line.starts_with("FAIL: "), "{out}");
    assert!(
        line.contains("bretter/brett <-> bretter/brett2: 75mm³"),
        "{line}"
    );
    assert_eq!(code, Some(1), "{out}");
}

/// A printed M6 screw whose head is a 30 mm LEVER (along x at its modeled angle) screwed
/// into a 20 mm block at (10, 10); a wall 2 mm off the block's +y face, 10 mm from the
/// lever at its modeled angle — but within the lever's reach once it turns (its turn
/// envelope reaches y = 25.1). `EXTRA` adds statements.
const LEVER: &str = r#"
fn main() {
    process fdm;
    let hole = move(rotate(printed_thread_hole(6mm, 1mm, 8mm), 1, 0, 0, 180deg), 10mm, 10mm, 12mm);
    let block = cut(box(20mm, 20mm, 12mm), hole);
    let thread = printed_thread(6mm, 1mm, 5mm);
    let shoulder = move(cylinder(7mm, 4.2mm, datum_z()), 0mm, 0mm, -4.2mm);
    let lever = fuse(move(box(30mm, 4mm, 4mm), -15mm, -2mm, -8.2mm), shoulder, thread);
    screw(hole, thread);
    let wall = move(box(40mm, 5mm, 30mm), -10mm, 22mm, 0mm);
    EXTRA
}
"#;

// Value: protects=an obligation on the emitted ROOT of a mechanism, measured on the check
// view, reads its screwed parts as their turn envelopes; fails_when=the root's compound
// keeps the screwed lever at its modeled angle (only the members' own entries are
// substituted), so `clearance(demo, wall) >= 1mm` PASSES at 2 mm although the lever, turned,
// reaches into the wall; why_new=no test measured an obligation on the emitted root of a
// screwed design; seam=none; no_claim=the measured value of the overlap
#[test]
fn an_obligation_on_the_emitted_root_reads_its_screwed_parts_at_every_angle() {
    let dir = scratch("root_turned");
    let src = LEVER.replace(
        "EXTRA",
        "let demo = union(block, lever);
    obligation(clearance(demo, wall) >= 1mm, fdm);
    obligation(clearance(block, wall) >= 1mm, fdm);
    emit demo;",
    );
    let f = write(&dir, "root.datum", &src);
    let (code, out) = run(&["verify", &f]);
    assert!(
        verdict(&out, "clearance(demo, wall)").starts_with("FAIL: "),
        "{out}"
    );
    // The block alone keeps its 2 mm.
    assert!(
        verdict(&out, "clearance(block, wall)").contains("measured clearance 2mm"),
        "{out}"
    );
    assert_eq!(code, Some(1), "{out}");
}

// Value: protects=an obligation of a mechanism with several emitted deliverables is measured
// within ONE deliverable's placements; fails_when=the first placement stored per shape wins
// across deliverables, so the bolt comes from `two` (where it is the ground, at its built
// pose) and the cap from `one` (where it sits on the bolt's head): `clearance(bolt, cap) >=
// 1mm` PASSES on a pose no deliverable has, although the cap collides with the head in
// `one`, the only deliverable that holds both; why_new=no test emitted two assemblies of
// shared parts with an obligation between them; seam=none; no_claim=which deliverable's
// result is shown when several hold both (the worst is)
#[test]
fn an_obligation_is_measured_within_one_deliverable() {
    let dir = scratch("one_pose");
    for emits in ["emit one; emit two;", "emit two; emit one;"] {
        let src = SCREWED.replace(
            "EXTRA",
            &format!(
                "let cap = move(box(4mm, 4mm, 4mm), 8mm, 8mm, 17mm);
    let one = assembly(block, bolt, cap);
    let two = assembly(bolt, block);
    obligation(clearance(bolt, cap) >= 1mm, fdm);
    {emits}"
            ),
        );
        let f = write(&dir, "poses.datum", &src);
        let (code, out) = run(&["verify", &f]);
        let line = verdict(&out, "clearance(bolt, cap)");
        assert!(
            line.starts_with("FAIL: ") && line.contains("measured clearance 0mm"),
            "{emits}: {out}"
        );
        assert_eq!(code, Some(1), "{emits}: {out}");
    }
}

// Value: protects=`interference(x) <= v` on a mechanism reads its screwed parts at every
// angle (their turn envelopes) and exempts each screw's engaged thread, like `datum
// assembly`'s collision check; fails_when=the layout's interference is measured on the real
// parts at the modeled screw angle (the W0771 rule does not reach it there), so a lever head
// that, turned, sweeps through a wall PASSES — or, sent to the check view without the thread
// exemption, every printed screw FAILS by its envelope cylinder in its hole's minor bore;
// why_new=no test put `interference(x)` on a screwed design; seam=none; no_claim=the swept
// volume's exact value
#[test]
fn a_layout_interference_reads_screwed_parts_at_every_angle() {
    let dir = scratch("within_turned");
    let lever = LEVER.replace(
        "EXTRA",
        "let machine = union(block, lever, wall);
    obligation(interference(machine) <= 0.0, fdm);
    emit machine;",
    );
    let f = write(&dir, "lever.datum", &lever);
    let (code, out) = run(&["verify", &f]);
    let line = verdict(&out, "interference(machine)");
    assert!(line.starts_with("FAIL: "), "{out}");
    assert!(
        line.contains("lever <-> wall") && !line.contains("block <->"),
        "{line}"
    );
    assert_eq!(code, Some(1), "{out}");
    // A round-headed screw with nothing in its reach: the engaged thread is no overlap.
    let hex = SCREWED.replace(
        "EXTRA",
        "let cap = move(box(4mm, 4mm, 4mm), 40mm, 0mm, 0mm);
    let machine = union(block, bolt, cap);
    obligation(interference(machine) <= 0.0, fdm);
    emit machine;",
    );
    let f = write(&dir, "hex.datum", &hex);
    let (code, out) = run(&["verify", &f]);
    let line = verdict(&out, "interference(machine)");
    assert!(
        line.starts_with("PASS: ") && line.contains("measured interference 0mm³"),
        "{out}"
    );
    assert_eq!(code, Some(0), "{out}");
}

/// A 30 mm deep block with a printed M6 hole at (10, 10) and a post on top 12 mm from it;
/// the screw's head is a lever `LEN` long (along x at its modeled angle, clear of the post;
/// a 30 mm one reaches the post once it turns, a 10 mm one never does), its shoulder
/// `SHOULDER` long (4.2 mm seats it on the block, 3.7 mm leaves 0.5 mm).
const POSTED: &str = r#"
fn main() {
    process fdm;
    let hole = move(rotate(printed_thread_hole(6mm, 1mm, 8mm), 1, 0, 0, 180deg), 10mm, 10mm, 12mm);
    let block = cut(fuse(box(20mm, 30mm, 12mm), move(box(4mm, 4mm, 10mm), 8mm, 22mm, 11mm)), hole);
    let thread = printed_thread(6mm, 1mm, 5mm);
    let shoulder = move(cylinder(7mm, SHOULDER, datum_z()), 0mm, 0mm, -4.2mm);
    let lever = fuse(move(box(LEN, 4mm, 4mm), -HALF, -2mm, -8.2mm), shoulder, thread);
    screw(hole, thread);
    let demo = union(block, lever);
    EXTRA
    emit demo;
}
"#;

fn posted(len: f64, shoulder: f64, extra: &str) -> String {
    POSTED
        .replace("SHOULDER", &format!("{shoulder}mm"))
        .replace("LEN", &format!("{len}mm"))
        .replace("HALF", &format!("{}mm", len / 2.0))
        .replace("EXTRA", extra)
}

// Value: protects=an obligation between a `screw`'s hole part and its screwed part reads the
// screwed part at every angle outside the engaged thread; fails_when=it is measured on the
// real parts at the modeled angle only, so a lever head that, turned, hits a post on its own
// hole part PASSES `interference(block, lever) <= 0` and `clearance(block, lever) >= x` (both
// FAIL in `datum assembly`); why_new=the screw-pair test had a round head; seam=none;
// no_claim=the real thread's flank gap value
#[test]
fn a_screw_pair_obligation_reads_the_screwed_part_at_every_angle() {
    let dir = scratch("screw_pair_turned");
    let obligations = "obligation(interference(block, lever) <= 0.0, fdm);
    obligation(clearance(block, lever) >= 0.01mm, fdm);";
    // The long lever reaches the post once it turns.
    let f = write(&dir, "long.datum", &posted(30.0, 3.7, obligations));
    let (code, out) = run(&["verify", &f]);
    assert!(
        verdict(&out, "interference(block, lever)").starts_with("FAIL: "),
        "{out}"
    );
    assert!(
        verdict(&out, "clearance(block, lever)").starts_with("FAIL: "),
        "{out}"
    );
    assert_eq!(code, Some(1), "{out}");
    // A short one never does: the engaged thread is neither an overlap nor a contact.
    let f = write(&dir, "short.datum", &posted(10.0, 3.7, obligations));
    let (code, out) = run(&["verify", &f]);
    assert!(
        verdict(&out, "interference(block, lever)").starts_with("PASS: "),
        "{out}"
    );
    assert!(
        verdict(&out, "clearance(block, lever)").starts_with("PASS: "),
        "{out}"
    );
    assert_eq!(code, Some(0), "{out}");
}
