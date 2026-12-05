//! Which VIEW of a mechanism design each check measures, with the real kernel: the
//! assembly CHECK VIEW (`mechanism::check_view`: printed threads as their major / root
//! cylinders, screwed parts as their turn envelopes) is a SUPERSET of the real parts, so
//! only the checks it is conservative for may read it; everything else reads the real parts.

use std::path::{Path, PathBuf};
use std::process::Command;

fn scratch(name: &str) -> PathBuf {
    let dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR"))
        .join(format!("cli_mechanism_views_{name}_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("scratch dir");
    dir
}

fn write(dir: &Path, name: &str, src: &str) -> String {
    let p = dir.join(name);
    std::fs::write(&p, src).expect("write source");
    p.display().to_string()
}

/// `datum <args>` with the gate cache off (a warm cache would skip proof output): exit code,
/// stdout, stderr.
fn run(args: &[&str]) -> (Option<i32>, String, String) {
    run_cached(args, None)
}

/// `datum <args>` with the gate-verdict cache in `cache` (`None`: `off`).
fn run_cached(args: &[&str], cache: Option<&Path>) -> (Option<i32>, String, String) {
    let mut c = Command::new(env!("CARGO_BIN_EXE_datum"));
    c.args(args).env("NO_COLOR", "1");
    match cache {
        Some(dir) => c.env("DATUM_GATE_CACHE", dir),
        None => c.env("DATUM_GATE_CACHE", "off"),
    };
    let out = c.output().expect("run datum");
    (
        out.status.code(),
        String::from_utf8_lossy(&out.stdout).into_owned(),
        String::from_utf8_lossy(&out.stderr).into_owned(),
    )
}

/// The measured value of the obligation `description` in a `verify` summary
/// (`PASS: <description> [fdm] — measured <metric> <value><unit> …`).
fn measured(stdout: &str, description: &str) -> String {
    let line = stdout
        .lines()
        .find(|l| l.contains(&format!(": {description} [fdm] — measured ")))
        .unwrap_or_else(|| panic!("no summary line for `{description}`:\n{stdout}"));
    let rest = line.split(" — measured ").nth(1).unwrap_or_default();
    rest.split_whitespace()
        .nth(1)
        .unwrap_or_default()
        .to_string()
}

/// One printed hex bolt: a 10 mm (across flats) head over an M6 x 1 thread.
const BOLT: &str =
    "fuse(move(extrude(regular_profile(6, 10mm), 4mm, datum_z()), 0mm, 0mm, -4mm), THREAD)";

/// Two printed bolts screwed into one block, their axes 14 mm apart: the real heads' flats
/// face each other 4 mm apart; their turn envelopes (the across-corners circles) only
/// 2.45 mm. `OBLIGATIONS` is replaced by the obligations under test.
fn two_bolts(obligations: &str) -> String {
    format!(
        r#"
fn main() {{
    process fdm;
    let h1 = move(rotate(printed_thread_hole(6mm, 1mm, 8mm), 1, 0, 0, 180deg), 10mm, 10mm, 12mm);
    let h2 = move(rotate(printed_thread_hole(6mm, 1mm, 8mm), 1, 0, 0, 180deg), 24mm, 10mm, 12mm);
    let block = cut(cut(box(34mm, 20mm, 12mm), h1), h2);
    let t1 = printed_thread(6mm, 1mm, 5mm);
    let b1 = {b1};
    let t2 = printed_thread(6mm, 1mm, 5mm);
    let b2 = {b2};
    screw(h1, t1);
    screw(h2, t2);
    {obligations}
    let demo = assembly(block, b1, b2);
    emit demo;
}}
"#,
        b1 = BOLT.replace("THREAD", "t1"),
        b2 = BOLT.replace("THREAD", "t2"),
    )
}

// Value: protects=a mechanism design's obligations are measured on the view they are sound on
// (lower-bound clearance on the superset check view, volume and every other form on the real
// parts); fails_when=every obligation of a mechanism design is discharged on the check view
// again (the volume reads the thread's major cylinder, the upper-bound clearance the turn
// envelopes); why_new=no test measured a mechanism obligation against the real parts;
// seam=none; no_claim=the FEM obligations' view (same rule, not run here: needs gmsh/ccx)
#[test]
fn a_mechanism_measures_only_the_conservative_forms_on_its_check_view() {
    let dir = scratch("obligations");
    let src = write(
        &dir,
        "two_bolts.datum",
        &two_bolts(
            "obligation(clearance(b1, b2) >= 1mm, fdm);
    obligation(volume(b1) >= 1 * 1mm * 1mm * 1mm, fdm);
    obligation(clearance(b1, b2) <= 100mm, fdm);",
        ),
    );
    let (code, stdout, stderr) = run(&["verify", &src]);
    assert_eq!(code, Some(0), "{stdout}\n{stderr}");
    // One report, in source order.
    let order: Vec<&str> = stdout
        .lines()
        .filter(|l| l.starts_with("PASS: "))
        .map(|l| l.split(" [fdm]").next().unwrap_or_default())
        .collect();
    assert_eq!(
        order,
        [
            "PASS: clearance(b1, b2) >= 1mm",
            "PASS: volume(b1) >= 1 * 1mm * 1mm * 1mm",
            "PASS: clearance(b1, b2) <= 100mm"
        ],
        "{stdout}"
    );
    assert!(
        stdout.contains("obligations: 3 passed, 0 failed, 0 indeterminate"),
        "{stdout}"
    );

    // The lower bound reads the check view: the turn envelopes are closer than the real
    // heads, so it never passes optimistically …
    let lower: f64 = measured(&stdout, "clearance(b1, b2) >= 1mm")
        .trim_end_matches("mm")
        .parse()
        .expect("a clearance");
    // … while the upper bound reads the real heads (on the envelopes it could pass a gap
    // the real parts exceed).
    let upper: f64 = measured(&stdout, "clearance(b1, b2) <= 100mm")
        .trim_end_matches("mm")
        .parse()
        .expect("a clearance");
    assert!(
        (lower - 2.453).abs() < 0.01,
        "the >= clearance is the turn envelopes' gap: {lower}\n{stdout}"
    );
    assert!(
        (upper - 4.0).abs() < 0.01,
        "the <= clearance is the real flats' gap: {upper}\n{stdout}"
    );

    // The volume is the REAL bolt's (helical thread), exactly what the same bolt measures
    // in a design that is no mechanism — not the check view's major-diameter cylinder.
    let alone = write(
        &dir,
        "bolt_alone.datum",
        &format!(
            "fn main() {{
    process fdm;
    let t1 = printed_thread(6mm, 1mm, 5mm);
    let b1 = {};
    obligation(volume(b1) >= 1 * 1mm * 1mm * 1mm, fdm);
    emit b1;
}}",
            BOLT.replace("THREAD", "t1")
        ),
    );
    let (code, alone_out, stderr) = run(&["verify", &alone]);
    assert_eq!(code, Some(0), "{alone_out}\n{stderr}");
    let real = measured(&alone_out, "volume(b1) >= 1 * 1mm * 1mm * 1mm");
    assert_eq!(
        measured(&stdout, "volume(b1) >= 1 * 1mm * 1mm * 1mm"),
        real,
        "the mechanism's volume obligation measures the real bolt\n{stdout}"
    );

    // `build -o` and `export` discharge through the same path: the same report.
    let summary = |out: &str| -> Vec<String> {
        out.lines()
            .filter(|l| l.starts_with("PASS: ") || l.starts_with("obligations: "))
            .map(str::to_string)
            .collect()
    };
    let step = dir.join("demo.step");
    let (code, build_out, stderr) = run(&["build", &src, "-o", step.to_str().unwrap()]);
    assert_eq!(code, Some(0), "{build_out}\n{stderr}");
    assert_eq!(summary(&build_out), summary(&stdout), "build -o");
    let out = dir.join("out");
    let (code, export_out, stderr) = run(&["export", &src, "-o", out.to_str().unwrap()]);
    assert_eq!(code, Some(0), "{export_out}\n{stderr}");
    assert_eq!(summary(&export_out), summary(&stdout), "export");
}

/// A base holding a retained snap ball joint (the `hanger`) and a printed hex bolt screwed
/// into its block — a design the pre-write gate solves the insertion order of. With
/// `wall`, a wall rises 5.3 mm from the bolt's axis: clear of the real head's flats (5 mm)
/// at its modeled angle, inside its turn envelope (5.77 mm, the across-corners circle).
fn joint_and_screw(wall: bool) -> String {
    let wall = if wall {
        "move(box(2mm, 12mm, 6mm), 39.3mm, -6mm, 4mm), "
    } else {
        ""
    };
    format!(
        "fn main() {{
    process fdm;
    let j = ball_joint(10mm, 20deg, 360deg, snap, pla);
    let sock = move(j.socket, 10mm, 0mm, 4mm + j.receiver_bottom);
    let hole = move(rotate(printed_thread_hole(6mm, 1mm, 8mm), 1, 0, 0, 180deg), 34mm, 0mm, 4mm);
    let base = cut(fuse(move(box(42mm, 12mm, 4mm), 0mm, -6mm, 0mm), move(box(12mm, 12mm, 8mm), 28mm, -6mm, -4mm), {wall}sock), hole);
    base.material = pla;
    let ball = move(j.ball, 10mm, 0mm, 4mm + j.receiver_bottom);
    let hanger = fuse(move(box(20mm, 12mm, 3mm), 0mm, -6mm, 4mm + j.receiver_bottom + j.mover_top), ball);
    hanger.material = pla;
    joint(sock, ball);
    let thread = printed_thread(6mm, 1mm, 5mm);
    let bolt = {};
    bolt.material = pla;
    screw(hole, thread);
    emit assembly(base, hanger, bolt);
}}",
        BOLT.replace("THREAD", "thread")
    )
}

/// The mounting-instruction block of a `datum assembly` report.
fn mounting(stdout: &str) -> String {
    stdout
        .split("Mounting instructions (verified order):\n")
        .nth(1)
        .and_then(|rest| rest.split("Joint proofs").next())
        .unwrap_or_else(|| panic!("no mounting instructions:\n{stdout}"))
        .to_string()
}

// Value: protects=the gate's insertion order of a jointed design with a printed screw is
// searched on the check view (the screwed part's turn envelope), like `datum assembly`'s own
// search and its collision check; fails_when=the gate solves it on the real design again (the
// head, clear only at its modeled angle, is reported ORDERED next to the colliding pair);
// why_new=no test had a retained joint and a screw in one design; seam=none; no_claim=the
// joint proofs themselves (cli_joints)
#[test]
fn a_jointed_design_orders_its_screwed_part_by_its_turn_envelope() {
    let dir = scratch("gate_view");
    let src = write(&dir, "wall.datum", &joint_and_screw(true));
    let (code, stdout, stderr) = run(&["assembly", &src]);
    assert_eq!(code, Some(1), "{stdout}\n{stderr}");
    // The collision check sees the envelope reach into the wall …
    assert!(
        stdout.contains("FAIL: parts #0 / #2") && stdout.contains("OUTSIDE the thread zone"),
        "{stdout}"
    );
    // … and so does the insertion search: the bolt cannot be turned in next to it.
    assert!(
        stdout.contains("NO-ORDER: no insertion order: parts #2 are trapped"),
        "{stdout}"
    );
    assert!(!stdout.contains("ORDERED: "), "{stdout}");
}

// Value: protects=the gate-verdict cache replays the check-view order the cold gate computed,
// so a warm `datum assembly` prints the cold run's mounting instructions; fails_when=the
// cached order and the recomputed one come from different views or the key misses;
// why_new=the cache was only tested on a design without a screw; seam=none; no_claim=the
// cache's trust model (cli_gate_cache)
#[test]
fn a_jointed_screw_mounts_identically_cold_and_from_the_gate_cache() {
    let dir = scratch("gate_cache");
    let cache = dir.join("cache");
    let src = write(&dir, "pair.datum", &joint_and_screw(false));
    let (code, cold, stderr) = run_cached(&["assembly", &src], Some(&cache));
    assert_eq!(code, Some(0), "{cold}\n{stderr}");
    assert!(
        !stderr.contains("gate verdict reused from cache"),
        "{stderr}"
    );
    let (code, warm, stderr) = run_cached(&["assembly", &src], Some(&cache));
    assert_eq!(code, Some(0), "{warm}\n{stderr}");
    assert!(
        stderr.contains("gate verdict reused from cache"),
        "{stderr}"
    );
    assert_eq!(mounting(&warm), mounting(&cold));
    assert!(
        mounting(&cold)
            .contains("Screw `bolt` into `base` (M6 x 1, about 5 turns, until it seats)"),
        "{cold}"
    );
    assert_eq!(warm, cold, "the whole report is the cold one");
    // The cache off: the very same report.
    let (code, off, _) = run(&["assembly", &src]);
    assert_eq!(code, Some(0));
    assert_eq!(off, cold);
}

/// A bracket keyed in the square hole of a plate (the ground) by `panel_mount`, an M8 printed
/// stud up, and a printed hex nut (13 across flats: its flat faces +X, 6.5 mm out; its corners
/// 7.5 mm) screwed onto it. `turning` is the screw's optional third argument (with its comma);
/// with `post`, a post rises from the plate 7 mm from the stud: clear of the nut's flat at its
/// modeled angle, inside its turn envelope.
fn nut_on_stud(turning: &str, post: bool) -> String {
    let plate = "cut(box(40mm, 40mm, 2mm), move(box(8.4mm, 8.4mm, 4mm), 15.8mm, 15.8mm, -1mm))";
    let plate = if post {
        format!("fuse({plate}, move(box(2mm, 10mm, 10mm), 27mm, 15mm, 2mm))")
    } else {
        plate.to_string()
    };
    format!(
        "struct Panel {{ d: Length, t: Length }}
fn main() {{
    process fdm;
    let z: Axis = datum_z();
    let plate = {plate};
    provide(plate.hole, Panel {{ d: 8.4mm, t: 2mm }}, move(cylinder(2mm, 1mm, z), 20mm, 20mm, 2mm));
    let stud = move(printed_thread(8mm, 1.25mm, 10mm), 0mm, 0mm, 3mm);
    let bracket = fuse(cylinder(12mm, 3mm, z), move(box(8mm, 8mm, 2mm), -4mm, -4mm, -2mm), stud);
    provide(bracket.flange, Panel {{ d: 8.4mm, t: 2mm }}, cylinder(12mm, 3mm, z));
    panel_mount(plate.hole, bracket.flange);
    let hole = printed_thread_hole(8mm, 1.25mm, 7mm);
    let nut = cut(extrude(regular_profile(6, 13mm), 7mm, z), hole);
    screw(hole, stud{turning});
    emit assembly(plate, bracket, nut);
}}"
    )
}

// Value: protects=the check view turns the part a `screw` declares: `turning(hole)` sweeps the
// nut (its bore kept empty, so the stud inside it is no collision) and leaves the keyed bracket
// at its angle, while the default sweeps the bracket through its square hole and hints at
// `turning(hole)` (W0772); fails_when=the thread side is turned whatever was declared (the
// bracket's key "collides" with the plate, the nut passes the post at its modeled angle), or
// the swept nut fills its own bore (the screw pair fails); why_new=a nut on a stud could not be
// declared; seam=none; no_claim=the retention view's turn core of a nut (same function)
#[test]
fn a_nut_on_a_keyed_stud_is_turned_instead_of_the_stud() {
    let dir = scratch("nut_on_stud");
    // The default: the bracket swept round its stud reaches out of its square hole.
    let src = write(&dir, "default.datum", &nut_on_stud("", false));
    let (code, stdout, stderr) = run(&["assembly", &src]);
    assert_eq!(code, Some(1), "{stdout}\n{stderr}");
    assert!(stdout.contains("FAIL: parts #0 / #1"), "{stdout}");
    assert!(
        format!("{stdout}{stderr}").contains("[W0772]"),
        "the hint is printed:\n{stdout}\n{stderr}"
    );
    // The nut turns: everything is clear and it is screwed on last.
    let src = write(&dir, "nut.datum", &nut_on_stud(", turning(hole)", false));
    let (code, stdout, stderr) = run(&["assembly", &src]);
    assert_eq!(code, Some(0), "{stdout}\n{stderr}");
    assert!(
        !format!("{stdout}{stderr}").contains("W0772"),
        "{stdout}\n{stderr}"
    );
    assert!(stdout.contains("PASS: parts #0 / #1"), "{stdout}");
    assert!(
        stdout.contains("PASS: parts #1 / #2 — screwed in: overlap only inside the thread zone"),
        "{stdout}"
    );
    assert!(
        stdout.contains("Screw `nut` onto the thread of `bracket` (M8 x 1.25"),
        "{stdout}"
    );
    // … and is checked at every angle: its corners reach the post.
    let src = write(&dir, "post.datum", &nut_on_stud(", turning(hole)", true));
    let (code, stdout, stderr) = run(&["assembly", &src]);
    assert_eq!(code, Some(1), "{stdout}\n{stderr}");
    assert!(stdout.contains("FAIL: parts #0 / #2"), "{stdout}");
    assert!(stdout.contains("PASS: parts #0 / #1"), "{stdout}");
    // Either may turn: both are swept, the bracket again out of its hole.
    let src = write(
        &dir,
        "both.datum",
        &nut_on_stud(", turning(hole, stud)", false),
    );
    let (code, stdout, stderr) = run(&["assembly", &src]);
    assert_eq!(code, Some(1), "{stdout}\n{stderr}");
    assert!(stdout.contains("FAIL: parts #0 / #1"), "{stdout}");
    assert!(
        stdout.contains("PASS: parts #1 / #2 — screwed in"),
        "{stdout}"
    );
}
