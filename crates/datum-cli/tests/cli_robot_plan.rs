//! CLI-level tests for `datum robot-plan <FILE> -o <DIR>`: drive the binary end to end
//! on a two-part bayonet mount. Requires the default `occt` feature (cargo test builds it
//! on) — the command MEASURES each part's grasp, so without OCCT it is exit 3.

use std::path::PathBuf;
use std::process::Command;

/// A process-unique temp DIRECTORY `datum_cli_robotplan_<pid>_<counter>` in the system
/// temp dir. A UNIQUE dir per test (never a shared basename) keeps parallel test threads —
/// and concurrent `cargo test` runs — from racing a read-back (the known flaky race). The
/// path is never observed by an assertion (only file contents / the exit code are).
fn unique_dir() -> PathBuf {
    use std::sync::atomic::{AtomicU64, Ordering};
    static COUNTER: AtomicU64 = AtomicU64::new(0);
    let n = COUNTER.fetch_add(1, Ordering::Relaxed);
    std::env::temp_dir().join(format!("datum_cli_robotplan_{}_{n}", std::process::id()))
}

/// A minimal 2-part bayonet mount: a socket (ground) + a plug locked by a 30° bayonet.
/// Written inline so the test is hermetic (the shared `examples/bayonet_mount.datum` is a
/// later stage); the plug therefore assembles with an insert-then-TWIST, the socket without.
const BAYONET_MOUNT: &str = r#"
struct Bore { d: Length, fit: FitClass }
fn main() {
    process cnc_mill;
    emit joined();
}
fn plate() -> Solid {
    let axis: Axis = datum_z();
    let blank = cylinder(24.0mm, 6.0mm, axis);
    let body  = bore_hole(blank, 8.0mm, axis);
    provide(body.inner, Bore { d: 8.0mm, fit: H12 });
    return body;
}
fn joined() -> Solid {
    let a = plate();
    let b = plate();
    bayonet(a.inner, b.inner, 30deg);
    return union(a, b);
}
"#;

/// Write `BAYONET_MOUNT` into a fresh temp dir and return the .datum path.
fn write_source() -> (PathBuf, PathBuf) {
    let dir = unique_dir();
    std::fs::create_dir_all(&dir).expect("make source dir");
    let file = dir.join("bayonet_mount.datum");
    std::fs::write(&file, BAYONET_MOUNT).expect("write source");
    (dir, file)
}

/// Whether a plan part's motion `path` carries a `Twist` step (the bayonet lock).
fn has_twist(part: &serde_json::Value) -> bool {
    part["path"]
        .as_array()
        .expect("path is an array")
        .iter()
        .any(|s| s["type"] == "Twist")
}

// ---- assembly-motion INFERENCE (`robot-plan --infer`) end-to-end fixtures -----------------
//
// Each fixture is authored as a datum source that `build`s to a 2-solid COMPOUND STEP (a `union`
// of two separable solids), which an `import_assembly` re-imports as a multi-body assembly —
// exactly the `--infer` target. The geometry is a ROOMY synthetic bayonet / slip fit (generous
// clearances), so the honest conservative inference can actually recover the motion (the tight
// shipped `bayonet_mount.datum` is deliberately not the fixture: its snug lock is near-contact,
// which the soundness bar rightly refuses to call a confident motion).

/// A roomy ENCLOSED bayonet: a socket cup (floor + lug chamber + notched roof) with a plug
/// (shaft + one radial lug, head standing proud) seated inside. The lug is trapped under the
/// solid roof; twisting to the entry notch frees it — so `--infer` recovers `[Insert, Twist]`.
const INFER_BAYONET_SRC: &str = r#"
fn socket() -> Solid {
    let z = datum_z();
    let body    = cylinder(50.0mm, 24.0mm, z);
    let bore    = cylinder(26.0mm, 24.0mm, z);
    let bore    = move(bore, 0.0mm, 0.0mm, 4.0mm);
    let chamber = cylinder(42.0mm, 11.0mm, z);
    let chamber = move(chamber, 0.0mm, 0.0mm, 4.0mm);
    let s = cut(body, bore);
    let s = cut(s, chamber);
    let notch = box(24.0mm, 12.0mm, 22.0mm);
    let notch = move(notch, 11.0mm, -6.0mm, 4.0mm);
    let notch = rotate(notch, 0.0, 0.0, 1.0, 30deg);
    return cut(s, notch);
}
fn plug() -> Solid {
    let z = datum_z();
    let shaft = cylinder(24.0mm, 26.0mm, z);
    let shaft = move(shaft, 0.0mm, 0.0mm, 4.0mm);
    let lug   = box(10.0mm, 6.0mm, 5.0mm);
    let lug   = move(lug, 10.0mm, -3.0mm, 8.0mm);
    return fuse(shaft, lug);
}
fn main() { process cnc_mill; emit union(socket(), plug()); }
"#;

/// A coaxial SLIP fit: a bored plate with a capped peg resting in it. A straight pull frees the
/// peg — so `--infer` recovers a single `[Insert]`, no twist.
const INFER_SLIP_SRC: &str = r#"
fn plate() -> Solid {
    let z = datum_z();
    let blank = cylinder(30.0mm, 4.0mm, z);
    return bore_hole(blank, 8.0mm, z);
}
fn peg() -> Solid {
    let z = datum_z();
    let shaft = cylinder(6.0mm, 20.0mm, z);
    let cap   = cylinder(12.0mm, 2.0mm, z);
    let cap   = move(cap, 0.0mm, 0.0mm, 4.0mm);
    return fuse(shaft, cap);
}
fn main() { process cnc_mill; emit union(plate(), peg()); }
"#;

/// The SAME socket but with a CLOSED roof (no entry notch): the plug lug is permanently trapped,
/// so NO twist unlocks a straight extraction — the search confidently finds nothing (E0604). An
/// un-inferrable assembly: `--infer` is INDETERMINATE (exit 3), never a fabricated plan.
const INFER_CLOSED_ROOF_SRC: &str = r#"
fn socket() -> Solid {
    let z = datum_z();
    let body    = cylinder(50.0mm, 24.0mm, z);
    let bore    = cylinder(26.0mm, 24.0mm, z);
    let bore    = move(bore, 0.0mm, 0.0mm, 4.0mm);
    let chamber = cylinder(42.0mm, 11.0mm, z);
    let chamber = move(chamber, 0.0mm, 0.0mm, 4.0mm);
    let s = cut(body, bore);
    return cut(s, chamber);
}
fn plug() -> Solid {
    let z = datum_z();
    let shaft = cylinder(24.0mm, 26.0mm, z);
    let shaft = move(shaft, 0.0mm, 0.0mm, 4.0mm);
    let lug   = box(10.0mm, 6.0mm, 5.0mm);
    let lug   = move(lug, 10.0mm, -3.0mm, 8.0mm);
    return fuse(shaft, lug);
}
fn main() { process cnc_mill; emit union(socket(), plug()); }
"#;

/// Stage an inference fixture: write `source` into a fresh temp dir, `build` it to a 2-solid
/// compound `assembly.step` there, and write the `import_assembly` wrapper `infer.datum` that
/// re-imports it (both in the SAME dir so the asset stays inside the sandbox root). Returns
/// `(dir, infer_datum_path)`. Asserts the build produced exactly two separable solids.
fn stage_infer_fixture(source: &str) -> (PathBuf, PathBuf) {
    let dir = unique_dir();
    std::fs::create_dir_all(&dir).expect("make fixture dir");
    let src = dir.join("mk.datum");
    std::fs::write(&src, source).expect("write fixture source");
    let step = dir.join("assembly.step");
    let status = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(["build", src.to_str().unwrap(), "-o", step.to_str().unwrap()])
        .status()
        .expect("run datum build");
    assert!(
        status.success(),
        "building the inference fixture STEP should exit 0"
    );
    let text = std::fs::read_to_string(&step).expect("fixture STEP written");
    let solids = text.matches("MANIFOLD_SOLID_BREP").count();
    assert_eq!(
        solids, 2,
        "the fixture must export exactly two separable solids, saw {solids}"
    );

    let infer = dir.join("infer.datum");
    std::fs::write(
        &infer,
        "import_assembly asm \"assembly.step\";\nfn main() { process cnc_mill; emit asm; }\n",
    )
    .expect("write infer wrapper");
    (dir, infer)
}

/// Run `robot-plan --infer <infer> -o <out>`, returning `(exit_code, stdout, stderr)`.
fn run_infer(infer: &Path, out: &Path) -> (Option<i32>, String, String) {
    let output = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args([
            "robot-plan",
            infer.to_str().unwrap(),
            "-o",
            out.to_str().unwrap(),
            "--infer",
        ])
        .output()
        .expect("run datum robot-plan --infer");
    (
        output.status.code(),
        String::from_utf8_lossy(&output.stdout).into_owned(),
        String::from_utf8_lossy(&output.stderr).into_owned(),
    )
}

use std::path::Path;

#[test]
fn infer_bayonet_recovers_an_insert_then_twist_manifest() {
    // `--infer` on a multi-body imported bayonet reproduces the declared `[Insert, Twist]`: two
    // parts, one seated with a single insert (ground), the other inserted then twisted to lock.
    let (dir, infer) = stage_infer_fixture(INFER_BAYONET_SRC);
    let out = unique_dir();
    let (code, _stdout, stderr) = run_infer(&infer, &out);
    assert_eq!(
        code,
        Some(0),
        "infer bayonet should exit 0; stderr:\n{stderr}"
    );

    let bytes = std::fs::read(out.join("plan.json")).expect("plan.json written");
    let plan: serde_json::Value = serde_json::from_slice(&bytes).expect("plan.json parses");
    let parts = plan["parts"].as_array().expect("parts is an array");
    assert_eq!(parts.len(), 2, "the socket + plug are two members");

    // Exactly one part is ground (a single Insert); the other is the moving part with the
    // recovered lock Twist.
    let twisted: Vec<bool> = parts.iter().map(has_twist).collect();
    assert_eq!(
        twisted.iter().filter(|&&t| t).count(),
        1,
        "exactly one part carries the bayonet-lock Twist, got {twisted:?}"
    );
    // The moving part's path is Insert then Twist, and the recovered lock angle is in the valid
    // ~30° unlock window (magnitude — the physical sign is fixture-specific).
    let moving = parts
        .iter()
        .find(|p| has_twist(p))
        .expect("a twisting part");
    let path = moving["path"].as_array().expect("path");
    assert_eq!(path.len(), 2, "the moving path is Insert then Twist");
    assert_eq!(path[0]["type"], "Insert");
    assert_eq!(path[1]["type"], "Twist");
    let angle = path[1]["angle_deg"].as_f64().expect("twist angle").abs();
    assert!(
        (18.0..=42.0).contains(&angle),
        "the recovered lock twist lands in the ~30° unlock window, got {angle}°"
    );

    // Every part sheet + the build-sequence images are written and non-empty.
    for part in parts {
        let img = part["image"].as_str().expect("image filename");
        let png = std::fs::read(out.join(img)).expect("part sheet written");
        assert!(!png.is_empty(), "part sheet {img} is non-empty");
    }
    let start = std::fs::read(out.join("start.png")).expect("start.png written");
    assert!(!start.is_empty(), "start.png is non-empty");

    let _ = std::fs::remove_dir_all(&dir);
    let _ = std::fs::remove_dir_all(&out);
}

#[test]
fn infer_slip_fit_recovers_a_single_insert() {
    // `--infer` on a coaxial SLIP assembly recovers a single straight [Insert] — NO twist (the
    // parts pull apart without a lock).
    let (dir, infer) = stage_infer_fixture(INFER_SLIP_SRC);
    let out = unique_dir();
    let (code, _stdout, stderr) = run_infer(&infer, &out);
    assert_eq!(code, Some(0), "infer slip should exit 0; stderr:\n{stderr}");

    let bytes = std::fs::read(out.join("plan.json")).expect("plan.json written");
    let plan: serde_json::Value = serde_json::from_slice(&bytes).expect("plan.json parses");
    let parts = plan["parts"].as_array().expect("parts is an array");
    assert_eq!(parts.len(), 2, "plate + peg are two members");
    for part in parts {
        assert!(
            !has_twist(part),
            "a slip fit has NO twist, got {:?}",
            part["path"]
        );
    }
    // No twist anywhere ⇒ every build step is an insert.
    for step in plan["steps"].as_array().expect("steps") {
        assert_eq!(
            step["motion"], "insert",
            "a slip fit's steps are all inserts"
        );
    }

    let _ = std::fs::remove_dir_all(&dir);
    let _ = std::fs::remove_dir_all(&out);
}

#[test]
fn infer_an_un_inferrable_assembly_is_indeterminate_exit_3() {
    // A permanently-trapped (closed-roof) bayonet: no twist unlocks a straight extraction, so the
    // search confidently finds nothing — an INDETERMINATE (exit 3) with the localized E06xx twist-
    // search code, never a fabricated plan and never a hang.
    let (dir, infer) = stage_infer_fixture(INFER_CLOSED_ROOF_SRC);
    let out = unique_dir();
    let (code, _stdout, stderr) = run_infer(&infer, &out);
    assert_eq!(
        code,
        Some(3),
        "an un-inferrable assembly is Indeterminate (exit 3); stderr:\n{stderr}"
    );
    assert!(
        stderr.contains("E0604"),
        "the give-up carries the localized 'no unlocking twist' E06xx code; stderr:\n{stderr}"
    );
    // No plan was produced (never a fabricated one).
    assert!(
        !out.join("plan.json").exists(),
        "no plan.json is written on an Indeterminate infer"
    );

    let _ = std::fs::remove_dir_all(&dir);
    let _ = std::fs::remove_dir_all(&out);
}

#[test]
fn inferred_bayonet_manifest_structurally_matches_the_declared_bayonet() {
    // EQUIVALENCE: the INFERRED bayonet manifest has the SAME shape as a DECLARED bayonet's — two
    // parts, one ground [Insert] and one moving [Insert, Twist], with the twist about +Z and its
    // angle in the valid unlock interval. (The inference reproduces the declared path's structure
    // from geometry alone; the exact solved poses differ, so this compares STRUCTURE, not bytes.)
    let (idir, infer) = stage_infer_fixture(INFER_BAYONET_SRC);
    let iout = unique_dir();
    let (icode, _o, ierr) = run_infer(&infer, &iout);
    assert_eq!(icode, Some(0), "infer exit 0; stderr:\n{ierr}");
    let inferred: serde_json::Value =
        serde_json::from_slice(&std::fs::read(iout.join("plan.json")).expect("inferred plan"))
            .expect("parses");

    // The declared reference: the inline minimal bayonet the other tests use.
    let (ddir, dfile) = write_source();
    let dout = unique_dir();
    let status = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args([
            "robot-plan",
            dfile.to_str().unwrap(),
            "-o",
            dout.to_str().unwrap(),
        ])
        .status()
        .expect("run declared robot-plan");
    assert!(status.success(), "declared robot-plan exit 0");
    let declared: serde_json::Value =
        serde_json::from_slice(&std::fs::read(dout.join("plan.json")).expect("declared plan"))
            .expect("parses");

    // Same shape: a Twist-step summary (types + twist axis) for each. Both must be
    // [ [Insert], [Insert, Twist@+Z] ] with the twist angle in the valid unlock interval.
    let summarize = |plan: &serde_json::Value| -> (usize, usize, f64) {
        let parts = plan["parts"].as_array().expect("parts");
        let twisting = parts.iter().filter(|p| has_twist(p)).count();
        let moving = parts
            .iter()
            .find(|p| has_twist(p))
            .expect("a twisting part");
        let path = moving["path"].as_array().expect("path");
        assert_eq!(path[0]["type"], "Insert", "the moving part inserts first");
        assert_eq!(path[1]["type"], "Twist", "then twists to lock");
        assert_eq!(
            path[1]["axis"],
            serde_json::json!([0.0, 0.0, 1.0]),
            "twist about +Z"
        );
        (
            parts.len(),
            twisting,
            path[1]["angle_deg"].as_f64().expect("angle").abs(),
        )
    };
    let (dp, dt, dang) = summarize(&declared);
    let (ip, it, iang) = summarize(&inferred);
    assert_eq!(
        (ip, it),
        (dp, dt),
        "same part count + same number of twisting parts"
    );
    assert_eq!((ip, it), (2, 1), "two parts, exactly one twisting");
    assert!(
        (18.0..=42.0).contains(&dang) && (18.0..=42.0).contains(&iang),
        "both lock twists are in the valid ~30° unlock interval (declared {dang}, inferred {iang})"
    );

    let _ = std::fs::remove_dir_all(&idir);
    let _ = std::fs::remove_dir_all(&iout);
    let _ = std::fs::remove_dir_all(&ddir);
    let _ = std::fs::remove_dir_all(&dout);
}

#[test]
fn inferred_plan_json_is_byte_identical_across_two_runs() {
    // Determinism end to end: the inferred `plan.json` is a deterministic function of the imported
    // geometry — byte-identical across two `--infer` runs on the same fixture.
    let (dir, infer) = stage_infer_fixture(INFER_BAYONET_SRC);
    let out1 = unique_dir();
    let out2 = unique_dir();
    for out in [&out1, &out2] {
        let (code, _o, err) = run_infer(&infer, out);
        assert_eq!(code, Some(0), "infer exit 0; stderr:\n{err}");
    }
    let a = std::fs::read(out1.join("plan.json")).expect("plan.json #1");
    let b = std::fs::read(out2.join("plan.json")).expect("plan.json #2");
    assert_eq!(
        a, b,
        "the inferred plan.json must be byte-identical across runs"
    );

    let _ = std::fs::remove_dir_all(&dir);
    let _ = std::fs::remove_dir_all(&out1);
    let _ = std::fs::remove_dir_all(&out2);
}

#[test]
fn robot_plan_bayonet_writes_manifest_and_two_part_sheets() {
    let (src_dir, file) = write_source();
    let out = unique_dir();

    let status = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args([
            "robot-plan",
            file.to_str().unwrap(),
            "-o",
            out.to_str().unwrap(),
        ])
        .status()
        .expect("run datum robot-plan");
    assert!(status.success(), "robot-plan should exit 0");

    // plan.json parses and has exactly two parts.
    let bytes = std::fs::read(out.join("plan.json")).expect("plan.json written");
    let plan: serde_json::Value = serde_json::from_slice(&bytes).expect("plan.json parses");
    let parts = plan["parts"].as_array().expect("parts is an array");
    assert_eq!(parts.len(), 2, "two sub-parts");

    // The socket (member 0, ground) assembles with NO twist; the plug (member 1, bayonet)
    // adds the locking Twist.
    assert!(!has_twist(&parts[0]), "the socket path has no Twist");
    assert!(
        has_twist(&parts[1]),
        "the plug path has a Twist (the bayonet lock)"
    );

    // Each part's declared image is written and non-empty (the shaded sheets are per-machine
    // GPU renders — NOT byte-gated — so we assert only that they exist and carry bytes).
    for part in parts {
        let img = part["image"].as_str().expect("image filename");
        let png = std::fs::read(out.join(img)).expect("part sheet written");
        assert!(!png.is_empty(), "part sheet {img} is non-empty");
    }

    let _ = std::fs::remove_dir_all(&src_dir);
    let _ = std::fs::remove_dir_all(&out);
}

#[test]
fn robot_plan_writes_a_grab_sheet_per_part_with_a_gripper() {
    // Each part gets a `grab-<part>.png` "how to grab" sheet (the own-frame shaded part plus a
    // two-jaw gripper straddling the measured grasp), separate from its plain `part-N.png`.
    let file = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../examples/bayonet_mount.datum");
    let out = unique_dir();

    let status = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args([
            "robot-plan",
            file.to_str().unwrap(),
            "-o",
            out.to_str().unwrap(),
        ])
        .status()
        .expect("run datum robot-plan");
    assert!(status.success(), "robot-plan should exit 0");

    let bytes = std::fs::read(out.join("plan.json")).expect("plan.json written");
    let plan: serde_json::Value = serde_json::from_slice(&bytes).expect("plan.json parses");
    let parts = plan["parts"].as_array().expect("parts is an array");
    assert_eq!(parts.len(), 2, "two sub-parts");

    for part in parts {
        // plan.json carries a grab_image distinct from the plain image.
        let grab = part["grab_image"].as_str().expect("grab_image filename");
        let img = part["image"].as_str().expect("image filename");
        assert_ne!(
            grab, img,
            "the grab sheet is separate from the plain part sheet"
        );
        assert!(
            grab.starts_with("grab-"),
            "grab image named grab-<part>.png: {grab}"
        );
        // The grab sheet is written and non-empty (shaded GPU render — not byte-gated).
        let png = std::fs::read(out.join(grab)).expect("grab sheet written");
        assert!(!png.is_empty(), "grab sheet {grab} is non-empty");
    }

    let _ = std::fs::remove_dir_all(&out);
}

#[test]
fn robot_plan_writes_the_build_sequence_images_start_then_insert_then_twist() {
    // The whole-assembly build sequence: `start.png` (retracted) + one image after each motion
    // step. The two-part bayonet's plug animates Insert then Twist ⇒ exactly two step images,
    // with the locking twist LAST; the socket (ground) contributes none.
    let (src_dir, file) = write_source();
    let out = unique_dir();

    let status = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args([
            "robot-plan",
            file.to_str().unwrap(),
            "-o",
            out.to_str().unwrap(),
        ])
        .status()
        .expect("run datum robot-plan");
    assert!(status.success(), "robot-plan should exit 0");

    let bytes = std::fs::read(out.join("plan.json")).expect("plan.json written");
    let plan: serde_json::Value = serde_json::from_slice(&bytes).expect("plan.json parses");

    // The manifest declares a start image + exactly two build steps, twist last.
    assert_eq!(plan["start_image"], "start.png");
    let steps = plan["steps"].as_array().expect("steps is an array");
    assert_eq!(steps.len(), 2, "the plug's Insert + Twist are two steps");
    assert_eq!(steps[0]["motion"], "insert", "first step seats the plug");
    assert_eq!(
        steps[1]["motion"], "twist",
        "the sequence ends on the locking twist"
    );

    // start.png and every declared step image are written and non-empty (shaded GPU renders,
    // so NOT byte-gated — only existence + non-emptiness).
    let start = std::fs::read(out.join("start.png")).expect("start.png written");
    assert!(!start.is_empty(), "start.png is non-empty");
    for step in steps {
        let img = step["image"].as_str().expect("step image filename");
        let png = std::fs::read(out.join(img)).expect("step image written");
        assert!(!png.is_empty(), "step image {img} is non-empty");
    }

    let _ = std::fs::remove_dir_all(&src_dir);
    let _ = std::fs::remove_dir_all(&out);
}

#[test]
fn robot_plan_on_the_shipped_bayonet_mount_example_writes_a_two_part_twist_manifest() {
    // Drive the SHIPPED `examples/bayonet_mount.datum` (a socket cut with entry slots +
    // a plug with circular_pattern lugs, joined by a bayonet) end to end — the real
    // hackathon deliverable, not the inline minimal source above.
    let file = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../examples/bayonet_mount.datum");
    let out = unique_dir();

    let status = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args([
            "robot-plan",
            file.to_str().unwrap(),
            "-o",
            out.to_str().unwrap(),
        ])
        .status()
        .expect("run datum robot-plan on the shipped example");
    assert!(
        status.success(),
        "robot-plan on bayonet_mount.datum should exit 0"
    );

    let bytes = std::fs::read(out.join("plan.json")).expect("plan.json written");
    let plan: serde_json::Value = serde_json::from_slice(&bytes).expect("plan.json parses");
    let parts = plan["parts"].as_array().expect("parts is an array");
    assert_eq!(parts.len(), 2, "the socket + plug are two sub-parts");

    // The socket (member 0, ground) has no twist; the plug (member 1, bayonet) locks
    // with a Twist. One shaded grip sheet per part is written and non-empty.
    assert!(!has_twist(&parts[0]), "the socket path has no Twist");
    assert!(
        has_twist(&parts[1]),
        "the plug path has the bayonet-lock Twist"
    );
    for part in parts {
        let img = part["image"].as_str().expect("image filename");
        let png = std::fs::read(out.join(img)).expect("part sheet written");
        assert!(!png.is_empty(), "part sheet {img} is non-empty");
    }

    let _ = std::fs::remove_dir_all(&out);
}

#[test]
fn robot_plan_shipped_bayonet_declared_motion_is_unchanged() {
    // REGRESSION (assembly-motion inference M1): widening `measure_mate` to also return the
    // mating AXIS must NOT change the DECLARED bayonet's `robot-plan` output — the declared
    // path derives the motion from the connector, not from `measure_mate`. Pin the shipped
    // example's declared motion manifest (insert distance, lock angle, socket-has-no-twist)
    // so a regression in the widening (or anything that perturbs the declared plan) is caught.
    let file = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../examples/bayonet_mount.datum");
    let out = unique_dir();

    let status = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args([
            "robot-plan",
            file.to_str().unwrap(),
            "-o",
            out.to_str().unwrap(),
        ])
        .status()
        .expect("run datum robot-plan on the shipped example");
    assert!(
        status.success(),
        "robot-plan on bayonet_mount.datum should exit 0"
    );

    let bytes = std::fs::read(out.join("plan.json")).expect("plan.json written");
    let plan: serde_json::Value = serde_json::from_slice(&bytes).expect("plan.json parses");
    assert_eq!(
        plan["order"],
        serde_json::json!(["part-0", "part-1"]),
        "solved order"
    );

    let parts = plan["parts"].as_array().expect("parts is an array");
    assert_eq!(parts.len(), 2, "socket + plug");

    // Socket (member 0, ground): a single straight −Z Insert of 25 mm, no twist.
    let socket = &parts[0]["path"].as_array().expect("socket path");
    assert_eq!(socket.len(), 1, "socket path is a single Insert");
    assert_eq!(socket[0]["type"], "Insert");
    assert_eq!(socket[0]["axis"], serde_json::json!([0.0, 0.0, -1.0]));
    assert_eq!(socket[0]["distance_mm"], 25.0);

    // Plug (member 1, bayonet): Insert 25 mm, then the locking Twist of the declared 30° about
    // +Z through the origin — the ground-truth motion the future INFERENCE must reproduce.
    let plug = &parts[1]["path"].as_array().expect("plug path");
    assert_eq!(plug.len(), 2, "plug path is Insert then Twist");
    assert_eq!(plug[0]["type"], "Insert");
    assert_eq!(plug[0]["distance_mm"], 25.0);
    assert_eq!(plug[1]["type"], "Twist");
    assert_eq!(plug[1]["axis"], serde_json::json!([0.0, 0.0, 1.0]));
    assert_eq!(plug[1]["center"], serde_json::json!([0.0, 0.0, 0.0]));
    let angle = plug[1]["angle_deg"].as_f64().expect("twist angle");
    assert!(
        (angle - 30.0).abs() < 1e-6,
        "the declared bayonet lock is 30°, got {angle}"
    );

    let _ = std::fs::remove_dir_all(&out);
}

#[test]
fn robot_plan_manifest_is_byte_identical_across_two_runs() {
    let (src_dir, file) = write_source();
    let out1 = unique_dir();
    let out2 = unique_dir();

    for out in [&out1, &out2] {
        let status = Command::new(env!("CARGO_BIN_EXE_datum"))
            .args([
                "robot-plan",
                file.to_str().unwrap(),
                "-o",
                out.to_str().unwrap(),
            ])
            .status()
            .expect("run datum robot-plan");
        assert!(status.success(), "robot-plan should exit 0");
    }

    // plan.json is a deterministic function of the design — byte-identical across runs.
    let a = std::fs::read(out1.join("plan.json")).expect("plan.json #1");
    let b = std::fs::read(out2.join("plan.json")).expect("plan.json #2");
    assert_eq!(a, b, "plan.json must be byte-identical across two runs");

    let _ = std::fs::remove_dir_all(&src_dir);
    let _ = std::fs::remove_dir_all(&out1);
    let _ = std::fs::remove_dir_all(&out2);
}
