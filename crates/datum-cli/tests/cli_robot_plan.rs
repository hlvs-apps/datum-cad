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

#[test]
fn robot_plan_bayonet_writes_manifest_and_two_part_sheets() {
    let (src_dir, file) = write_source();
    let out = unique_dir();

    let status = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(["robot-plan", file.to_str().unwrap(), "-o", out.to_str().unwrap()])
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
    assert!(has_twist(&parts[1]), "the plug path has a Twist (the bayonet lock)");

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
        .args(["robot-plan", file.to_str().unwrap(), "-o", out.to_str().unwrap()])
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
        assert_ne!(grab, img, "the grab sheet is separate from the plain part sheet");
        assert!(grab.starts_with("grab-"), "grab image named grab-<part>.png: {grab}");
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
        .args(["robot-plan", file.to_str().unwrap(), "-o", out.to_str().unwrap()])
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
    assert_eq!(steps[1]["motion"], "twist", "the sequence ends on the locking twist");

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
        .args(["robot-plan", file.to_str().unwrap(), "-o", out.to_str().unwrap()])
        .status()
        .expect("run datum robot-plan on the shipped example");
    assert!(status.success(), "robot-plan on bayonet_mount.datum should exit 0");

    let bytes = std::fs::read(out.join("plan.json")).expect("plan.json written");
    let plan: serde_json::Value = serde_json::from_slice(&bytes).expect("plan.json parses");
    let parts = plan["parts"].as_array().expect("parts is an array");
    assert_eq!(parts.len(), 2, "the socket + plug are two sub-parts");

    // The socket (member 0, ground) has no twist; the plug (member 1, bayonet) locks
    // with a Twist. One shaded grip sheet per part is written and non-empty.
    assert!(!has_twist(&parts[0]), "the socket path has no Twist");
    assert!(has_twist(&parts[1]), "the plug path has the bayonet-lock Twist");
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
        .args(["robot-plan", file.to_str().unwrap(), "-o", out.to_str().unwrap()])
        .status()
        .expect("run datum robot-plan on the shipped example");
    assert!(status.success(), "robot-plan on bayonet_mount.datum should exit 0");

    let bytes = std::fs::read(out.join("plan.json")).expect("plan.json written");
    let plan: serde_json::Value = serde_json::from_slice(&bytes).expect("plan.json parses");
    assert_eq!(plan["order"], serde_json::json!(["part-0", "part-1"]), "solved order");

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
    assert!((angle - 30.0).abs() < 1e-6, "the declared bayonet lock is 30°, got {angle}");

    let _ = std::fs::remove_dir_all(&out);
}

#[test]
fn robot_plan_manifest_is_byte_identical_across_two_runs() {
    let (src_dir, file) = write_source();
    let out1 = unique_dir();
    let out2 = unique_dir();

    for out in [&out1, &out2] {
        let status = Command::new(env!("CARGO_BIN_EXE_datum"))
            .args(["robot-plan", file.to_str().unwrap(), "-o", out.to_str().unwrap()])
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
