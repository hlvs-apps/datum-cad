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
    let pull = load_case(body, [fixture(root)], [force(tip, (400N, 0N, 0N))], 3mm);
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

/// Two strips on each other (LANGUAGE.md §9.2, assemblies), both clamped at x = 0, the
/// upper one longer and pressed down at its end — under contact, tied, and against the
/// one-piece part `whole` with the same supports and load.
const STRIPS: &str = r#"
struct Seat { w: Length }

fn main() {
    process fdm { infill: 1.0 };
    let low = box(24mm, 8mm, 4mm);
    let up = box(40mm, 8mm, 4mm);
    rest(
        provide(low.seat, Seat { w: 8mm }, move(box(1mm, 1mm, 1mm), 0mm, 0mm, 4mm)),
        provide(up.seat, Seat { w: 8mm }, up)
    );
    let joint = assembly(low, up);
    joint.material = petg;
    let whole = fuse(low, move(up, 0mm, 0mm, 4mm));
    whole.material = petg;
    let root = move(box(1mm, 18mm, 30mm), -1mm, -5mm, -5mm);
    let tip = move(box(1mm, 18mm, 30mm), 40mm, -5mm, -5mm);
    let down = (0N, 0N, -6N);
    let bend = load_case(joint, [fixture(root)], [force(tip, down)], 4mm);
    let upper = load_case(joint, [fixture(root)], [force(tip, down)], 4mm, tied());
    let one = load_case(whole, [fixture(root)], [force(tip, down)], 4mm);
    obligation(max_deflection(joint, bend) <= 3 * max_deflection(whole, one), fdm);
    obligation(joint_gap(joint, bend) <= 0.5mm, fdm);
    emit joint;
}
"#;

/// A split cantilever: block `low` (clamped at x = 0) under block `up`, overlapping on
/// x 26..40, clamped by a printed M6 screw, with the load cases and obligations `cases`;
/// `whole` is the one-piece part.
fn screwed_lap(cases: &str) -> String {
    format!(
        r#"
struct Seat {{ w: Length }}

fn main() {{
    process fdm {{ infill: 1.0 }};
    let hole = move(rotate(printed_thread_hole(6mm, 1mm, 12mm), 1, 0, 0, 180deg), 33mm, 7mm, 14mm);
    let low = cut(box(40mm, 14mm, 14mm), hole);
    provide(low.seat, Seat {{ w: 14mm }}, move(box(1mm, 1mm, 1mm), 26mm, 0mm, 14mm));
    let up_body = box(40mm, 14mm, 8mm);
    let up = cut(up_body, move(cylinder(6.6mm, 10mm, datum_z()), 7mm, 7mm, -1mm));
    provide(up.seat, Seat {{ w: 14mm }}, up_body);
    let thread = printed_thread(6mm, 1mm, 12mm);
    let bolt = fuse(
        thread,
        move(cylinder(5.4mm, 8mm, datum_z()), 0mm, 0mm, -8mm),
        move(cylinder(10mm, 4mm, datum_z()), 0mm, 0mm, -12mm)
    );
    rest(low.seat, up.seat);
    screw(hole, thread);
    let joint = assembly(low, up, bolt);
    joint.material = petg;
    let whole = fuse(box(40mm, 14mm, 14mm), move(box(40mm, 14mm, 8mm), 26mm, 0mm, 14mm));
    whole.material = petg;
    let root = move(box(1mm, 24mm, 30mm), -1mm, -5mm, -5mm);
    let tip = move(box(1mm, 24mm, 30mm), 66mm, -5mm, 7mm);
    let down = (0N, 0N, -2N);
    let one = load_case(whole, [fixture(root)], [force(tip, down)], 6mm);
{cases}
    emit joint;
}}
"#
    )
}

/// `datum simulate` on `src`, every case measured and every obligation passed (exit 0):
/// stdout, everything printed, and the directory of the VTU files.
fn simulate_passes(tag: &str, src: &str) -> (String, String, PathBuf) {
    let (dir, file) = source(tag, src);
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
    eprintln!("[fem] {tag}: {:.1} s", start.elapsed().as_secs_f64());
    let all = format!("{stdout}\n{stderr}");
    assert!(!all.contains("not found"), "{TOOLS}:\n{all}");
    assert!(!all.contains("W0802"), "{all}");
    assert_eq!(code, Some(0), "{all}");
    (stdout, all, vtu)
}

/// The first number after `prefix` on the line that starts with it.
fn number_after(stdout: &str, prefix: &str) -> f64 {
    stdout
        .lines()
        .find_map(|l| l.strip_prefix(prefix))
        .and_then(|rest| rest.split_whitespace().next())
        .and_then(|v| v.trim_end_matches("mm").parse().ok())
        .unwrap_or_else(|| panic!("no number after `{prefix}`:\n{stdout}"))
}

/// The `max deflection` note of `who` (`part / case`), mm.
fn deflection_note(stdout: &str, who: &str) -> f64 {
    number_after(stdout, &format!("note: {who}: max deflection "))
}

/// The `safety factor` note of `who` (`part / case`).
fn safety_factor_note(stdout: &str, who: &str) -> f64 {
    number_after(stdout, &format!("note: {who}: safety factor "))
}

/// The safety factors that the W0816 lines of `who` starting with `edge` imply; each grew
/// under refinement.
fn implied_by_edge_peaks(stdout: &str, who: &str, edge: &str) -> Vec<f64> {
    let prefix = format!("note: {who}: singular edge peak (W0816, not counted): {edge}");
    stdout
        .lines()
        .filter(|l| l.starts_with(&prefix))
        .map(|line| {
            assert!(line.contains("grew "), "{line}");
            line.split("implies safety factor ")
                .nth(1)
                .and_then(|r| r.split_whitespace().next())
                .and_then(|v| v.parse().ok())
                .unwrap_or_else(|| panic!("{line}"))
        })
        .collect()
}

// Value: protects=an assembly load case runs the members meshed separately and joined by
// contact or ties: the tied halves are as stiff as the one-piece part, and under contact
// they slide on each other and are far softer; fails_when=the halves are fused or tied
// under contact, loose or clamped at the joint when tied, or a comparison / joint-gap
// obligation is not discharged; seam=datum-fem::assembly ↔ fem_run; no_claim=screws (the
// next tests).
#[test]
fn a_split_part_is_compared_with_its_one_piece_part_contact_and_tied() {
    let (stdout, all, vtu) = simulate_passes("strips", STRIPS);
    let contact = deflection_note(&stdout, "joint / bend");
    let tied = deflection_note(&stdout, "joint / upper");
    let one = deflection_note(&stdout, "whole / one");
    eprintln!("[fem] one piece {one} mm, tied {tied} mm, contact {contact} mm");
    assert!(
        (tied - one).abs() <= 0.1 * one,
        "tied {tied} vs one piece {one}\n{all}"
    );
    // Two strips that slide bend up to four times as far as one of twice the height; here
    // that is so over the clamped part of the length.
    assert!(
        contact >= 2.0 * tied,
        "contact {contact}, tied {tied}\n{all}"
    );
    for want in [
        "note: joint / bend: member `low`:",
        "note: joint / bend: member `up`:",
        "note: joint / bend: joint `low`–`up`: contact,",
        "note: joint / upper: joint `low`–`up`: tied,",
        // A tied case measures no gap (a tied face never opens; `joint_gap` on it is E0816).
        "note: joint / upper: joint gap not measured (W0808)",
        // Both obligations are measured: the comparison and the contact gap.
        "PASS: max_deflection(joint, bend) <= 3 * max_deflection(whole, one)",
        "PASS: joint_gap(joint, bend) <= 0.5mm",
    ] {
        assert!(stdout.contains(want), "missing `{want}`:\n{all}");
    }
    // The limit it is held against is three times the one-piece part's deflection, the smaller
    // one of its two mesh levels.
    let limit: f64 = stdout
        .lines()
        .find(|l| l.starts_with("PASS: max_deflection(joint, bend) <= 3 * max_deflection"))
        .and_then(|l| l.split("satisfies required <= ").nth(1))
        .and_then(|l| l.split(|c: char| c.is_whitespace() || c == 'm').next())
        .and_then(|l| l.parse().ok())
        .unwrap_or_else(|| panic!("no limit:\n{all}"));
    assert!(
        (0.95..=1.0).contains(&(limit / (3.0 * one))),
        "limit {limit}, one piece {one}\n{all}"
    );
    let gap = number_after(&stdout, "note: joint / bend: joint gap ");
    assert!(gap > 0.0, "the bent strips open a gap\n{all}");
    // The one-piece part's sharp step corner and clamp edge do not leave it NOT CONVERGED.
    let _ = safety_factor_note(&stdout, "whole / one");
    // One VTU of all members per assembly case.
    let joint_vtu = std::fs::read_to_string(vtu.join("joint-bend.vtu")).expect("the VTU");
    assert!(joint_vtu.contains("UnstructuredGrid"), "{all}");
}

// Value: protects=a printed screw clamps an assembly under contact: preloaded, its thread
// tied to the hole, and its stress where the thread zone starts, which grows with every
// refinement (LANGUAGE.md §9.2), listed as W0816 and never the safety factor;
// fails_when=the screw is not tied (the loaded half tips off), not preloaded or not
// reported, a singular edge peak governs, or an obligation of the case is not discharged;
// seam=datum-fem::assembly ↔ fem_run; no_claim=the printed thread's own tooth stresses
// (the zone is modelled as tied cylinders).
#[test]
fn a_printed_screw_clamps_a_split_part_under_contact() {
    let (stdout, all, vtu) = simulate_passes(
        "screw_contact",
        &screwed_lap(
            "    let bend = load_case(joint, [fixture(root)], [force(tip, down)], 10mm);
    obligation(max_deflection(joint, bend) <= 3 * max_deflection(whole, one), fdm);
    obligation(joint_gap(joint, bend) <= 0.5mm, fdm);",
        ),
    );
    let contact = deflection_note(&stdout, "joint / bend");
    let one = deflection_note(&stdout, "whole / one");
    assert!(contact >= one, "contact {contact} < one piece {one}\n{all}");
    for want in [
        "note: joint / bend: member `low`:",
        "note: joint / bend: member `bolt`:",
        "note: joint / bend: joint `low`–`up`: contact,",
        "note: joint / bend: joint `up`–`bolt`: contact,",
        "PASS: max_deflection(joint, bend) <= 3 * max_deflection(whole, one)",
        "PASS: joint_gap(joint, bend) <= 0.5mm",
        "[W0816]",
    ] {
        assert!(all.contains(want), "missing `{want}`:\n{all}");
    }
    let screw = "note: joint / bend: fastener `screw-1`: preload ";
    let preload = number_after(&stdout, screw);
    let target = number_after(&stdout, &format!("{screw}{preload} N (target "));
    assert!(
        (0.5..=1.5).contains(&(preload / target)),
        "preload {preload} N, target {target} N\n{all}"
    );
    // Listed only when it would have governed the member … and never counted.
    let safety_factor = safety_factor_note(&stdout, "joint / bend");
    assert!(safety_factor > 1.0, "{safety_factor}\n{all}");
    let peaks = implied_by_edge_peaks(&stdout, "joint / bend", "member `bolt`: joint edge at (");
    assert!(!peaks.is_empty(), "{all}");
    assert!(
        peaks.iter().all(|implied| *implied < safety_factor),
        "{peaks:?} vs {safety_factor}\n{all}"
    );
    let joint_vtu = std::fs::read_to_string(vtu.join("joint-bend.vtu")).expect("the VTU");
    assert!(joint_vtu.contains("UnstructuredGrid"), "{all}");
}

// Value: protects=`tied()` on an assembly with a printed screw: the screw hole and the tied
// screw change the one-piece part's stiffness little, and the screw is reported without a
// preload; fails_when=the screw's case is refused under tied(), a half is not held by the
// tie, or a preload is applied; seam=datum-fem::assembly ↔ fem_run; no_claim=the stresses.
#[test]
fn a_tied_split_part_with_its_screw_is_as_stiff_as_one_piece() {
    let (stdout, all, _) = simulate_passes(
        "screw_tied",
        &screwed_lap(
            "    let upper = load_case(joint, [fixture(root)], [force(tip, down)], 10mm, tied());",
        ),
    );
    let tied = deflection_note(&stdout, "joint / upper");
    let one = deflection_note(&stdout, "whole / one");
    assert!(
        (tied - one).abs() <= 0.1 * one,
        "tied {tied} vs one piece {one}\n{all}"
    );
    for want in [
        "note: joint / upper: joint `low`–`up`: tied,",
        "note: joint / upper: joint `up`–`bolt`: tied,",
        "note: joint / upper: fastener `screw-1`: preload - ",
        "tied interfaces: no preload",
    ] {
        assert!(stdout.contains(want), "missing `{want}`:\n{all}");
    }
}
