//! End-to-end tests of the FEM language half (wave W4b, T8): `datum simulate`, the
//! `--fem` discharge on `build` / `verify`, plain `build` exiting 3 "FEM obligations not
//! run" (D5), and the FEM E-codes / INDETERMINATE paths.
//!
//! These run REAL Gmsh + FieldCraft (the `datum-tight-fem` image). Decision D10: without the
//! tools they FAIL with the install hint — they never skip. The missing-tool path is
//! tested by pointing `DATUM_GMSH_LIBRARY` at a nonexistent file.

use std::path::{Path, PathBuf};
use std::process::Command;

/// A process-unique scratch dir under the cargo target dir (never the host's /tmp).
fn scratch(tag: &str) -> PathBuf {
    use std::sync::atomic::{AtomicU64, Ordering};
    static COUNTER: AtomicU64 = AtomicU64::new(0);
    let n = COUNTER.fetch_add(1, Ordering::Relaxed);
    let dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR"))
        .join(format!("cli_simulate_{tag}_{}_{n}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("mk scratch dir");
    dir
}

/// Write `src` into a fresh scratch dir; returns `(dir, file)`.
fn source(tag: &str, src: &str) -> (PathBuf, PathBuf) {
    let dir = scratch(tag);
    let file = dir.join("main.datum");
    std::fs::write(&file, src).expect("write source");
    (dir, file)
}

/// `datum <args>` with the FEM result cache in `cache` (`None` = off) and extra env.
fn run(args: &[&str], cache: Option<&Path>, env: &[(&str, &str)]) -> (Option<i32>, String, String) {
    let mut cmd = Command::new(env!("CARGO_BIN_EXE_datum"));
    cmd.args(args);
    match cache {
        Some(c) => cmd.env("DATUM_FEM_CACHE", c),
        None => cmd.env("DATUM_FEM_CACHE", "off"),
    };
    for (k, v) in env {
        cmd.env(k, v);
    }
    let out = cmd.output().expect("run datum");
    (
        out.status.code(),
        strip_ansi(&String::from_utf8_lossy(&out.stdout)),
        strip_ansi(&String::from_utf8_lossy(&out.stderr)),
    )
}

fn strip_ansi(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    let mut chars = s.chars().peekable();
    while let Some(c) = chars.next() {
        if c == '\u{1b}' && chars.peek() == Some(&'[') {
            for d in chars.by_ref() {
                if d.is_ascii_alphabetic() {
                    break;
                }
            }
        } else {
            out.push(c);
        }
    }
    out
}

/// The 60 × 10 × 10 mm PETG cantilever: clamped at x = 0, 50 N down at x = 60.
fn beam(sf: &str, defl: &str, material: bool, force_region_x: &str) -> String {
    format!(
        r#"
fn main() {{
    process fdm {{ infill: 1.0 }};
    let b = beam();
    {mat}
    emit b;
}}

fn beam() -> Solid {{
    let body = box(60mm, 10mm, 10mm);
    let root = move(box(1mm, 20mm, 20mm), -1mm, -5mm, -5mm);
    let tip = move(box(1mm, 20mm, 20mm), {force_region_x}, -5mm, -5mm);
    let bend = load_case(body, [fixture(root)], [force(tip, (0N, 0N, -50N))]);
    obligation(safety_factor(body, bend) >= {sf}, fdm);
    obligation(max_deflection(body, bend) <= {defl}, fdm);
    return body;
}}
"#,
        mat = if material { "b.material = petg;" } else { "" }
    )
}

const TOOLS: &str = "FEM tests need Gmsh (apt install libgmsh-dev, or the \
                     datum-tight-fem image) — D10: they fail, never skip";

/// The stdout before the (non-deterministic) timings block.
fn deterministic_part(stdout: &str) -> &str {
    stdout.split("timings (wall clock").next().unwrap_or(stdout)
}

#[test]
fn simulate_prints_the_table_writes_a_vtu_and_a_cached_rerun_is_identical() {
    let (dir, file) = source("table", &beam("1.1", "20mm", true, "60mm"));
    let cache = dir.join("cache");
    let vtu = dir.join("vtu");
    let f = file.to_str().unwrap();
    let start = std::time::Instant::now();
    let (code, out, err) = run(
        &["simulate", f, "-o", vtu.to_str().unwrap()],
        Some(&cache),
        &[],
    );
    let first = start.elapsed();
    assert_eq!(code, Some(0), "{TOOLS}\nstdout:\n{out}\nstderr:\n{err}");
    eprintln!(
        "[fem] simulate (computed) wall clock {:.2} s\n{out}",
        first.as_secs_f64()
    );

    // The table: header + one row naming the part (as emitted: `b`), the case
    // (`bend`), the material and the measured columns.
    assert!(out.contains("FEM: 1 load case"), "{out}");
    let header = out
        .lines()
        .find(|l| l.starts_with("part "))
        .unwrap_or_else(|| panic!("no table header:\n{out}"));
    for col in [
        "case",
        "material",
        "max von Mises",
        "max interlayer",
        "safety factor",
        "max deflection",
        "mesh",
        "status",
    ] {
        assert!(header.contains(col), "header lacks `{col}`: {header}");
    }
    let row = out
        .lines()
        .find(|l| l.starts_with("b "))
        .unwrap_or_else(|| panic!("no row for part `b`:\n{out}"));
    assert!(row.contains("| bend "), "{row}");
    assert!(row.contains("PETG"), "{row}");
    assert!(
        row.contains(" MPa") && row.contains(" mm") && row.contains("tets"),
        "{row}"
    );
    assert!(
        out.contains("PASS: safety_factor(body, bend) >= 1.1"),
        "{out}"
    );
    assert!(
        out.contains("PASS: max_deflection(body, bend) <= 20mm"),
        "{out}"
    );
    assert!(
        out.contains("FEM obligations: 2 passed, 0 failed, 0 indeterminate"),
        "{out}"
    );
    // A governing stress next to the clamp's edge is flagged (its zone settled, or the
    // hot-spot stress when the clamp edge is singular); a singular clamp-edge peak is a
    // W0816 note with its location and implied safety factor — never hidden.
    if row.contains("edge") || row.contains("hot spot") {
        assert!(out.contains("; governed at a fixture edge ("), "{out}");
    }
    if row.contains("W0816") {
        assert!(
            out.contains("singular edge peak (W0816, not counted): fixture edge at ("),
            "{out}"
        );
    }
    // Each region's selected area against its exact overlap with the part (the
    // 10 × 10 mm end faces).
    assert!(
        out.contains("fixture `root` selects 100 mm² of an exact 100 mm²"),
        "{out}"
    );
    assert!(
        out.contains("force `tip` selects 100 mm² of an exact 100 mm²"),
        "{out}"
    );
    // One VTU per case.
    let written = vtu.join("b-bend.vtu");
    assert!(written.is_file(), "no VTU at {}:\n{out}", written.display());
    assert!(out.contains("wrote "), "{out}");
    assert!(out.contains("timings (wall clock"), "{out}");

    // A rerun (the result cache) prints the identical deterministic report and says so
    // only in the timings block.
    let start = std::time::Instant::now();
    let (code2, out2, err2) = run(
        &["simulate", f, "-o", vtu.to_str().unwrap()],
        Some(&cache),
        &[],
    );
    eprintln!(
        "[fem] simulate (cached) wall clock {:.2} s",
        start.elapsed().as_secs_f64()
    );
    assert_eq!(code2, Some(0), "stdout:\n{out2}\nstderr:\n{err2}");
    assert_eq!(deterministic_part(&out), deterministic_part(&out2));
    assert!(out2.contains("from the result cache"), "{out2}");

    // Without a cache, a fresh computation gives the same numbers too.
    let (code3, out3, err3) = run(&["simulate", f], None, &[]);
    assert_eq!(code3, Some(0), "stdout:\n{out3}\nstderr:\n{err3}");
    let table = |s: &str| -> String {
        s.lines()
            .filter(|l| l.starts_with("b ") || l.starts_with("PASS"))
            .collect::<Vec<_>>()
            .join("\n")
    };
    assert_eq!(table(&out), table(&out3));
}

#[test]
fn build_discharges_fem_obligations_only_with_fem() {
    let (dir, pass) = source("build_pass", &beam("1.1", "20mm", true, "60mm"));
    let cache = dir.join("cache");
    let step = dir.join("beam.step");
    let p = pass.to_str().unwrap();
    let s = step.to_str().unwrap();

    // Plain build: the STEP is written, the FEM obligations are NOT run → exit 3.
    let (code, out, err) = run(&["build", p, "-o", s], Some(&cache), &[]);
    assert_eq!(code, Some(3), "stdout:\n{out}\nstderr:\n{err}");
    assert!(step.is_file());
    assert!(
        err.contains("FEM obligations not run (datum simulate or --fem)"),
        "{err}"
    );
    assert!(err.contains("[W0800]"), "{err}");
    assert!(
        !out.contains("PASS"),
        "never a pass without measuring:\n{out}"
    );
    // `verify` likewise.
    let (code, _, err) = run(&["verify", p], Some(&cache), &[]);
    assert_eq!(code, Some(3), "{err}");
    assert!(err.contains("FEM obligations not run"), "{err}");

    // --fem: measured and passed → 0.
    let (code, out, err) = run(&["build", p, "-o", s, "--fem"], Some(&cache), &[]);
    assert_eq!(code, Some(0), "{TOOLS}\nstdout:\n{out}\nstderr:\n{err}");
    assert!(
        out.contains("obligations: 2 passed, 0 failed, 0 indeterminate"),
        "{out}"
    );

    // --fem with an unreachable threshold: a measured FAIL → 1 (verify, same cache).
    let (_, fail) = source("build_fail", &beam("100.0", "20mm", true, "60mm"));
    let (code, out, err) = run(
        &["verify", fail.to_str().unwrap(), "--fem"],
        Some(&cache),
        &[],
    );
    assert_eq!(code, Some(1), "{TOOLS}\nstdout:\n{out}\nstderr:\n{err}");
    assert!(
        out.contains("FAIL: safety_factor(body, bend) >= 100"),
        "{out}"
    );
    assert!(err.contains("[D0001]"), "{err}");
}

#[test]
fn a_region_off_the_part_is_an_e_code_never_a_zero_stress_pass() {
    // The force slab sits 20 mm beyond the beam's end: no exact overlap with the part's
    // surface — decided on the geometry before any tool runs.
    let (_, file) = source("empty_region", &beam("1.1", "20mm", true, "80mm"));
    let (code, out, err) = run(&["simulate", file.to_str().unwrap()], None, &[]);
    assert_eq!(code, Some(1), "{TOOLS}\nstdout:\n{out}\nstderr:\n{err}");
    assert!(err.contains("[E0806]"), "{err}");
    assert!(
        err.contains("force region `tip` does not touch the part's surface"),
        "{err}"
    );
    assert!(out.contains("INVALID (E0806)"), "{out}");
    assert!(!out.contains("PASS"), "{out}");
    // --fem reports the same E-code (exit 1).
    let (code, _, err) = run(&["verify", file.to_str().unwrap(), "--fem"], None, &[]);
    assert_eq!(code, Some(1), "{err}");
    assert!(err.contains("[E0806]"), "{err}");
}

#[test]
fn a_loaded_part_without_a_material_is_rejected_at_check_time() {
    let (_, file) = source("no_material", &beam("1.1", "20mm", false, "60mm"));
    let (code, _, err) = run(&["check", file.to_str().unwrap()], None, &[]);
    assert_eq!(code, Some(1), "{err}");
    assert!(err.contains("[E0804]"), "{err}");
    assert!(err.contains("`part.material = petg;`"), "{err}");
    // simulate never runs a material-less case either.
    let (code, _, err) = run(&["simulate", file.to_str().unwrap()], None, &[]);
    assert_eq!(code, Some(1), "{err}");
    assert!(err.contains("[E0804]"), "{err}");
}

#[test]
fn a_missing_gmsh_is_indeterminate_exit_3_with_the_install_hint() {
    let (_, file) = source("no_gmsh", &beam("1.1", "20mm", true, "60mm"));
    let env = [
        ("DATUM_GMSH", ""),
        ("DATUM_GMSH_LIBRARY", "/nonexistent/gmsh"),
    ];
    let (code, out, err) = run(&["simulate", file.to_str().unwrap()], None, &env);
    assert_eq!(code, Some(3), "stdout:\n{out}\nstderr:\n{err}");
    assert!(err.contains("[W0801]"), "{err}");
    assert!(err.contains("`gmsh` not found"), "{err}");
    assert!(err.contains("apt install libgmsh-dev"), "{err}");
    assert!(out.contains("INDETERMINATE (W0801)"), "{out}");
    let (code, _, err) = run(&["verify", file.to_str().unwrap(), "--fem"], None, &env);
    assert_eq!(code, Some(3), "{err}");
    assert!(err.contains("apt install libgmsh-dev"), "{err}");
}

#[test]
fn simulate_without_load_cases_and_a_bad_output_path() {
    let (dir, file) = source("no_cases", "fn main() { emit box(1mm, 1mm, 1mm); }\n");
    let (code, out, _) = run(&["simulate", file.to_str().unwrap()], None, &[]);
    assert_eq!(code, Some(0));
    assert!(out.contains("no FEM load cases"), "{out}");
    // `-o` an existing file is E0811, exit 2, before anything runs.
    let (code, _, err) = run(
        &[
            "simulate",
            file.to_str().unwrap(),
            "-o",
            file.to_str().unwrap(),
        ],
        None,
        &[],
    );
    assert_eq!(code, Some(2), "{err}");
    assert!(err.contains("[E0811]"), "{err}");
    let _ = dir;
}

#[test]
fn opposite_forces_on_coincident_regions_are_never_a_pass() {
    // W4b review finding 2 (A8), the defensive half: two DIFFERENT but coincident region
    // solids pushing against each other pass the check-time E0802 (it compares region
    // solids, not their geometry) but the analysis measures a numerically zero
    // response — INDETERMINATE W0804 (exit 3), never the 1e16 safety factor PASS.
    let src = beam("1.1", "20mm", true, "60mm").replace(
        "[force(tip, (0N, 0N, -50N))]",
        "[force(tip, (0N, 0N, -500N)), force(move(box(1mm, 20mm, 20mm), 60mm, -5mm, -5mm), \
         (0N, 0N, 500N))]",
    );
    let (_, file) = source("coincident", &src);
    let (code, out, err) = run(&["simulate", file.to_str().unwrap()], None, &[]);
    assert_eq!(code, Some(3), "{TOOLS}\nstdout:\n{out}\nstderr:\n{err}");
    assert!(
        err.contains("[W0804]") && err.contains("numerically zero"),
        "{err}"
    );
    assert!(!out.contains("PASS"), "{out}");
    assert!(out.contains("INDETERMINATE (W0804)"), "{out}");
}

#[test]
fn unprovable_directions_and_a_missing_process_are_rejected_by_check() {
    // W4b review findings 1 and 3 through the binary (no tools needed).
    let (_, file) = source(
        "direction",
        &beam("1.1", "20mm", true, "60mm").replace(
            "max_deflection(body, bend) <= 20mm",
            "max_deflection(body, bend) >= 4.1mm",
        ),
    );
    let (code, _, err) = run(&["check", file.to_str().unwrap()], None, &[]);
    assert_eq!(code, Some(1), "{err}");
    assert!(
        err.contains("[E0805]") && err.contains("UPPER bound"),
        "{err}"
    );
    let (_, file) = source(
        "no_process",
        &beam("1.1", "20mm", true, "60mm").replace("process fdm { infill: 1.0 };", ""),
    );
    let (code, _, err) = run(&["check", file.to_str().unwrap()], None, &[]);
    assert_eq!(code, Some(1), "{err}");
    assert!(
        err.contains("[E0812]") && err.contains("`process fdm;`"),
        "{err}"
    );
}

/// A 80 × 20 × 4 mm PETG plate with a Ø8 hole in the middle, clamped at x = 0 and
/// pulled 400 N along +X at x = 80 (the hole concentrates the stress away from the
/// clamp), printed with `orient`.
fn holed_plate(orient: &str) -> String {
    format!(
        r#"
fn main() {{
    process fdm {{ infill: 1.0 }};
    let p = plate();
    p.material = petg;
    {orient}
    emit p;
}}

fn plate() -> Solid {{
    let body = cut(box(80mm, 20mm, 4mm), move(cylinder(8mm, 6mm, datum_z()), 40mm, 10mm, -1mm));
    let root = move(box(1mm, 30mm, 10mm), -1mm, -5mm, -3mm);
    let tip = move(box(1mm, 30mm, 10mm), 80mm, -5mm, -3mm);
    let pull = load_case(body, [fixture(root)], [force(tip, (400N, 0N, 0N))], 2mm);
    obligation(safety_factor(body, pull) >= 1.2, fdm);
    return body;
}}
"#
    )
}

/// `p / pull`'s safety-factor note line.
fn sf_note(stdout: &str) -> String {
    stdout
        .lines()
        .find(|l| l.starts_with("note: p / pull: safety factor"))
        .unwrap_or_else(|| panic!("no safety factor note in:\n{stdout}"))
        .to_string()
}

#[test]
fn the_print_orientation_decides_which_strength_governs() {
    // W7 B7: the build axis of the FEM print model is the part's `print_up`. Printed
    // flat, the pull runs along the layers (the in-plane XY strength governs at the
    // hole); printed standing on its end (`print_up = (1, 0, 0)`), the same stress is
    // NORMAL to the layers and the across-layer Z strength governs. Turned over, the
    // layers are the same planes: the same numbers.
    let flat = source("orient_flat", &holed_plate(""));
    let (code, stdout, stderr) = run(&["simulate", flat.1.to_str().unwrap()], None, &[]);
    assert_eq!(code, Some(0), "{TOOLS}\n{stdout}\n{stderr}");
    let flat_note = sf_note(&stdout);
    assert!(
        flat_note.contains("= 47 MPa /") && flat_note.contains("(xy check)"),
        "{flat_note}"
    );

    let up = source("orient_up", &holed_plate("p.print_up = (1, 0, 0);"));
    let (_, stdout, stderr) = run(&["simulate", up.1.to_str().unwrap()], None, &[]);
    let up_note = sf_note(&stdout);
    assert!(
        up_note.contains("= 30 MPa /") && up_note.contains("(layer-normal check)"),
        "{up_note}\n{stderr}"
    );
    assert!(stdout.contains("printed up (1, 0, 0)"), "{stdout}");
    let sf = |note: &str| -> f64 {
        note.split("safety factor ")
            .nth(1)
            .and_then(|r| r.split_whitespace().next())
            .and_then(|v| v.parse().ok())
            .expect("a safety factor")
    };
    assert!(sf(&up_note) < sf(&flat_note), "{up_note} vs {flat_note}");

    let over = source("orient_over", &holed_plate("p.print_up = (0, 0, -1);"));
    let (code, stdout, _) = run(&["simulate", over.1.to_str().unwrap()], None, &[]);
    assert_eq!(code, Some(0));
    assert_eq!(sf(&sf_note(&stdout)), sf(&flat_note));
}

/// A locked Ø18 SOCKET LINK (the conveyor's A link without its paddle seat) pulled through
/// its two joints by 40 N (`joint_tension`). Its FEM never converged (`W0802`): behind each
/// pawl the notch left a sliver of cup tapering to a knife edge, and the socket's base disc
/// met the link's plate in a re-entrant corner. The builder now opens the notch onto the ball
/// where the sliver would thin below a line width, rounds the cup's rim and the flange's
/// corner, and gives the socket a FOOT (a 1.4 mm concave fillet tangent to the plate). At the
/// 2 mm mesh that fillet was still one element across (`W0802`, +10.7 %); `datum-fem`'s
/// curvature refinement now meshes it at 2π·1.4/12 ≈ 0.73 mm (0.44 mm on the refined level)
/// and the case comes back MEASURED and settled, with no hand-tuned mesh size. `#[ignore]`d
/// for its run time only: real Gmsh + FieldCraft on ≈ 81 k + 241 k tetrahedra (≈ 8 min in a
/// debug build, TODOS.md): run with
/// `cargo test -p datum-cli --test cli_simulate -- --ignored socket_link`.
#[test]
#[ignore]
fn a_locked_socket_links_joint_tension_fem_is_measured() {
    let src = "fn main() {
    process fdm;
    let j = ball_joint(18mm, 25deg, 75deg, snap_locked, pla, 20N, 65N);
    let p = 51.5mm;
    let zb = 0mm - j.receiver_bottom - 5mm;
    let rear = move(j.socket, 0mm, 0mm, 0mm);
    let front = move(j.socket, p, 0mm, 0mm);
    let plate = move(extrude(rounded_rect_profile(p + 14mm, 14mm, 7mm), 5mm, datum_z()), p / 2, 0mm, zb);
    let a = fuse(fuse(plate, rear), front);
    a.process = fdm { infill: 1.0 };
    a.material = pla;
    let pull = joint_tension(a, rear, front, 40N, 2mm);
    obligation(safety_factor(a, pull) >= 1, fdm);
    emit a;
}
";
    let (_dir, file) = source("socket_link", src);
    let (_, stdout, stderr) = run(&["simulate", file.to_str().unwrap()], None, &[]);
    let all = format!("{stdout}\n{stderr}");
    assert!(!all.contains("W0802"), "{all}");
    let row = stdout
        .lines()
        .find(|l| l.contains("| pull "))
        .unwrap_or_else(|| panic!("{all}"));
    assert!(row.contains("settled"), "{row}\n{all}");
}

/// A split cantilever (LANGUAGE.md §9.2, assemblies): block `low` (clamped at x = 0)
/// under block `up`, overlapping on x 40..60, clamped by a printed M6 screw — under
/// contact, tied, and against the one-piece part `whole` with the same supports and load.
const SPLIT: &str = r#"
struct Seat { w: Length }

fn main() {
    process fdm { infill: 1.0 };
    let hole = move(rotate(printed_thread_hole(6mm, 1mm, 8mm), 1, 0, 0, 180deg), 50mm, 10mm, 10mm);
    let low = cut(box(60mm, 20mm, 10mm), hole);
    provide(low.seat, Seat { w: 20mm }, move(box(1mm, 1mm, 1mm), 40mm, 0mm, 10mm));
    let up_body = box(60mm, 20mm, 10mm);
    let up = cut(up_body, move(cylinder(6.6mm, 12mm, datum_z()), 10mm, 10mm, -1mm));
    provide(up.seat, Seat { w: 20mm }, up_body);
    let thread = printed_thread(6mm, 1mm, 8mm);
    let bolt = fuse(
        thread,
        move(cylinder(5.4mm, 10mm, datum_z()), 0mm, 0mm, -10mm),
        move(cylinder(10mm, 4mm, datum_z()), 0mm, 0mm, -14mm)
    );
    rest(low.seat, up.seat);
    screw(hole, thread);
    let joint = assembly(low, up, bolt);
    joint.material = petg;
    let whole = fuse(box(60mm, 20mm, 10mm), move(box(60mm, 20mm, 10mm), 40mm, 0mm, 10mm));
    whole.material = petg;
    let root = move(box(1mm, 30mm, 30mm), -1mm, -5mm, -5mm);
    let tip = move(box(1mm, 30mm, 30mm), 100mm, -5mm, 5mm);
    let bend = load_case(joint, [fixture(root)], [force(tip, (0N, 0N, -20N))], 6mm);
    let upper = load_case(joint, [fixture(root)], [force(tip, (0N, 0N, -20N))], 6mm, tied());
    let one = load_case(whole, [fixture(root)], [force(tip, (0N, 0N, -20N))], 6mm);
    obligation(max_deflection(joint, bend) <= 3 * max_deflection(whole, one), fdm);
    obligation(joint_gap(joint, bend) <= 0.5mm, fdm);
    emit joint;
}
"#;

/// The `max deflection` note of `who` (`part / case`), mm.
fn deflection_note(stdout: &str, who: &str) -> f64 {
    let prefix = format!("note: {who}: max deflection ");
    let line = stdout
        .lines()
        .find(|l| l.starts_with(&prefix))
        .unwrap_or_else(|| panic!("no deflection note for {who}:\n{stdout}"));
    line[prefix.len()..]
        .split_whitespace()
        .next()
        .and_then(|v| v.parse().ok())
        .unwrap_or_else(|| panic!("unparsable: {line}"))
}

// Value: protects=an assembly load case runs the members meshed separately and joined by
// contact / ties / a preloaded printed screw, and the one-piece part is no more compliant
// than the tied split part, which is no more compliant than the contact one; fails_when=the
// halves are fused (contact = tied = one piece), clamped at the joint, the screw is not tied
// or not preloaded, or a comparison / joint-gap obligation is not discharged; why_new=FEM
// took one solid only (an assembly was E0800); seam=datum-fem::assembly ↔ fem_run; no_claim=
// the printed thread's own tooth stresses (the zone is modelled as tied cylinders).
#[test]
fn a_split_part_is_compared_with_its_one_piece_part_contact_tied_and_screw() {
    let (dir, file) = source("split", SPLIT);
    let vtu = dir.join("vtu");
    let start = std::time::Instant::now();
    let (code, stdout, stderr) = run(
        &[
            "simulate",
            file.to_str().unwrap(),
            "-o",
            vtu.to_str().unwrap(),
        ],
        None,
        &[("DATUM_FEM_TIMEOUT", "3000")],
    );
    eprintln!(
        "[fem] split cantilever: {:.1} s",
        start.elapsed().as_secs_f64()
    );
    let all = format!("{stdout}\n{stderr}");
    assert!(!all.contains("not found"), "{TOOLS}:\n{all}");
    let contact = deflection_note(&stdout, "joint / bend");
    let tied = deflection_note(&stdout, "joint / upper");
    // The comparison reads the one-piece part's deflection on its smaller mesh level (the
    // threshold is 3 × that).
    let one = stdout
        .lines()
        .find(|l| l.starts_with("PASS: max_deflection(joint, bend) <= 3 * max_deflection"))
        .and_then(|l| l.split("satisfies required <= ").nth(1))
        .and_then(|t| t.split("mm").next())
        .and_then(|v| v.parse::<f64>().ok())
        .map(|t| t / 3.0)
        .unwrap_or_else(|| panic!("no comparison PASS line:\n{all}"));
    eprintln!("[fem] one piece {one} mm, tied {tied} mm, contact {contact} mm");
    // Tied ≈ one piece (the screw hole and the tied screw change little); contact is softer.
    assert!(
        (tied - one).abs() <= 0.1 * one,
        "tied {tied} vs one piece {one}\n{all}"
    );
    assert!(contact >= tied, "contact {contact} < tied {tied}\n{all}");
    // The per-member, per-joint and screw lines.
    for want in [
        "note: joint / bend: member `low`:",
        "note: joint / bend: member `bolt`:",
        "note: joint / bend: joint `low`–`up`: contact,",
        "note: joint / bend: joint `up`–`bolt`: contact,",
        "note: joint / bend: fastener `screw-1`: preload ",
        "note: joint / upper: joint `low`–`up`: tied,",
        // A tied case measures no gap (a tied face never opens; `joint_gap` on it is E0816).
        "note: joint / upper: joint gap not measured (W0808)",
    ] {
        assert!(stdout.contains(want), "missing `{want}`:\n{all}");
    }
    // Both obligations are measured: the comparison and the contact gap.
    assert!(
        stdout.contains("PASS: max_deflection(joint, bend) <= 3 * max_deflection(whole, one)"),
        "{all}"
    );
    assert!(
        stdout.contains("PASS: joint_gap(joint, bend) <= 0.5mm"),
        "{all}"
    );
    // Singular edge peaks never govern (LANGUAGE.md §9.2). Under contact the screw's
    // stress where its tied thread zone starts and the lap's contact edge grow with every
    // refinement (the bolt read 53 MPa there, safety factor 0.56, before this rule): they
    // are W0816 peaks with member, location and implied safety factor, and the
    // assembly's safety factor is the one away from them (1.42 on this mesh).
    let sf_of = |who: &str| -> f64 {
        let prefix = format!("note: {who}: safety factor ");
        stdout
            .lines()
            .find_map(|l| l.strip_prefix(prefix.as_str()))
            .and_then(|r| r.split_whitespace().next())
            .and_then(|v| v.parse().ok())
            .unwrap_or_else(|| panic!("no safety factor note for {who}:\n{all}"))
    };
    let bend_sf = sf_of("joint / bend");
    assert!(bend_sf > 1.0, "safety factor {bend_sf}\n{all}");
    assert!(
        stdout.contains(
            "note: joint / bend: singular edge peak (W0816, not counted): member `bolt`: joint edge at ("
        ),
        "{all}"
    );
    assert!(stderr.contains("[W0816]"), "{all}");
    for line in stdout
        .lines()
        .filter(|l| l.contains("singular edge peak (W0816"))
    {
        let implied: f64 = line
            .split("implies safety factor ")
            .nth(1)
            .and_then(|r| r.split_whitespace().next())
            .and_then(|v| v.parse().ok())
            .unwrap_or_else(|| panic!("{line}"));
        // Listed only when it would have governed the member … and never counted.
        assert!(line.contains("grew "), "{line}");
        if line.contains("member `bolt`") {
            assert!(implied < bend_sf, "{line}");
        }
    }
    // The one-piece part's sharp step corner and clamp edge no longer leave it NOT
    // CONVERGED: it is measured, its singular clamp-edge peak a W0816.
    let _ = sf_of("whole / one");
    assert!(!all.contains("W0802"), "{all}");
    // One VTU of all members per assembly case.
    let joint_vtu = std::fs::read_to_string(vtu.join("joint-bend.vtu")).expect("the VTU");
    assert!(joint_vtu.contains("UnstructuredGrid"), "{all}");
    // Exit 0: every case measured, every obligation passed (W0816 changes no exit code).
    assert_eq!(code, Some(0), "{all}");
}
