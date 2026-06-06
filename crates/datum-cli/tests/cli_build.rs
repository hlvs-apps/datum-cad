//! CLI-level M1 tests: drive the `datum` binary's `build -o` end to end.
//! Requires the default `occt` feature (cargo test builds it on).

use std::process::Command;

fn example(name: &str) -> String {
    format!("{}/../../examples/{name}", env!("CARGO_MANIFEST_DIR"))
}

#[test]
fn build_bushing_to_stl_exits_zero_and_writes_solid() {
    let out = std::env::temp_dir().join("datum_cli_bushing.stl");
    let _ = std::fs::remove_file(&out);
    let status = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(["build", &example("bushing.datum"), "-o", out.to_str().unwrap()])
        .status()
        .expect("run datum");
    assert!(status.success(), "datum build should exit 0");
    let bytes = std::fs::read(&out).expect("stl written");
    assert!(bytes.starts_with(b"solid"), "STL should start with `solid`");
    let _ = std::fs::remove_file(&out);
}

#[test]
fn build_bushing_to_step_exits_zero() {
    let out = std::env::temp_dir().join("datum_cli_bushing.step");
    let _ = std::fs::remove_file(&out);
    let status = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(["build", &example("bushing.datum"), "-o", out.to_str().unwrap()])
        .status()
        .expect("run datum");
    assert!(status.success());
    let text = std::fs::read_to_string(&out).expect("step written");
    assert!(text.contains("ISO-10303-21"));
    let _ = std::fs::remove_file(&out);
}

#[test]
fn build_rejected_program_exits_one_and_writes_nothing() {
    let out = std::env::temp_dir().join("datum_cli_should_not_exist.stl");
    let _ = std::fs::remove_file(&out);
    let status = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(["build", &example("bad_module.datum"), "-o", out.to_str().unwrap()])
        .status()
        .expect("run datum");
    assert!(!status.success(), "a rejected program must not exit 0");
    assert!(!out.exists(), "no geometry file should be written on rejection");
}

// ---- Milestone 2: obligation discharge through the CLI -------------------

/// Run `datum <args...>` and return (success, stdout).
fn run(args: &[&str]) -> (bool, String) {
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(args)
        .output()
        .expect("run datum");
    (out.status.success(), String::from_utf8_lossy(&out.stdout).into_owned())
}

#[test]
fn verify_passing_clearance_exits_zero_and_reports_pass() {
    // spaced_gears: ~6mm clearance satisfies >= 0.2mm => PASS, exit 0.
    let (ok, stdout) = run(&["verify", &example("spaced_gears.datum")]);
    assert!(ok, "a passing obligation must exit 0");
    assert!(
        stdout.contains("PASS: clearance"),
        "expected a PASS line, got:\n{stdout}"
    );
}

#[test]
fn verify_real_gear_pair_meshes_without_interference() {
    // gear_pair now uses REAL involute teeth: meshed at the true centre distance the
    // conjugate flanks contact but do NOT interpenetrate, so interference(g1, g2) <= 0
    // PASSES and verify exits 0 — a genuine gear pair.
    let (ok, stdout) = run(&["verify", &example("gear_pair")]);
    assert!(
        ok,
        "a real meshing gear pair must pass its interference obligation, got:\n{stdout}"
    );
    assert!(
        stdout.contains("PASS: interference"),
        "expected a PASS interference line, got:\n{stdout}"
    );
}

#[test]
fn verify_interference_demo_exits_nonzero_and_catches_overlap() {
    // interference_demo: oversized blanks overlap => positive common volume =>
    // FAIL, exit nonzero.
    let (ok, stdout) = run(&["verify", &example("interference_demo.datum")]);
    assert!(!ok, "a caught interference must exit nonzero");
    assert!(
        stdout.contains("FAIL: interference"),
        "expected a FAIL line, got:\n{stdout}"
    );
}

#[test]
fn build_passing_example_discharges_and_keeps_the_export() {
    // `build -o` must STILL write the STL even while it discharges obligations,
    // and a passing obligation keeps exit 0.
    let out = std::env::temp_dir().join("datum_cli_spaced.stl");
    let _ = std::fs::remove_file(&out);
    let status = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(["build", &example("spaced_gears.datum"), "-o", out.to_str().unwrap()])
        .status()
        .expect("run datum");
    assert!(status.success(), "passing build should exit 0");
    let bytes = std::fs::read(&out).expect("stl written");
    assert!(bytes.starts_with(b"solid"), "STL should start with `solid`");
    let _ = std::fs::remove_file(&out);
}

#[test]
fn build_failing_obligation_exits_nonzero_but_still_exports() {
    // A hard-failing obligation flips the exit code, but the export still happens
    // (a real, built solid that violates the obligation — the instructive case).
    // interference_demo's oversized blanks overlap => a caught interference FAIL.
    let out = std::env::temp_dir().join("datum_cli_interf_fail.stl");
    let _ = std::fs::remove_file(&out);
    let status = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(["build", &example("interference_demo.datum"), "-o", out.to_str().unwrap()])
        .status()
        .expect("run datum");
    assert!(!status.success(), "a hard-failing obligation must exit nonzero");
    let bytes = std::fs::read(&out).expect("stl still written despite the failed obligation");
    assert!(bytes.starts_with(b"solid"), "STL should still be exported");
    let _ = std::fs::remove_file(&out);
}

// ---- Milestone 3: norm-referenced standard (purchased) parts ----------

#[test]
fn check_cap_screw_example_exits_zero() {
    // A standalone norm part compiles (no made geometry, no obligations).
    let (ok, stdout) = run(&["check", &example("cap_screw.datum")]);
    assert!(ok, "the cap_screw example must check OK, got:\n{stdout}");
    // A purchased part is emitted with the synthetic `purchased` process.
    assert!(
        stdout.contains("OK: purchased_bolt [purchased] compiled"),
        "got:\n{stdout}"
    );
}

#[test]
fn check_ball_bearing_example_exits_zero() {
    let (ok, stdout) = run(&["check", &example("ball_bearing.datum")]);
    assert!(ok, "the ball_bearing example must check OK, got:\n{stdout}");
    assert!(
        stdout.contains("OK: bearing [purchased] compiled"),
        "got:\n{stdout}"
    );
}

#[test]
fn build_bolted_plate_to_stl_exits_zero_and_writes_solid() {
    // The made-part-paired-with-a-norm-part example builds: the made plate has real
    // geometry the kernel exports, while the cap screw is a purchased part.
    let out = std::env::temp_dir().join("datum_cli_bolted_plate.stl");
    let _ = std::fs::remove_file(&out);
    let status = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(["build", &example("bolted_plate.datum"), "-o", out.to_str().unwrap()])
        .status()
        .expect("run datum");
    assert!(status.success(), "bolted_plate build should exit 0");
    let bytes = std::fs::read(&out).expect("stl written");
    assert!(bytes.starts_with(b"solid"), "STL should start with `solid`");
    let _ = std::fs::remove_file(&out);
}

#[test]
fn build_with_no_check_obligations_skips_discharge_and_exits_zero() {
    // --no-check-obligations exports without discharging, so even gear_pair (which
    // would fail) exits 0.
    let out = std::env::temp_dir().join("datum_cli_gearpair_nocheck.stl");
    let _ = std::fs::remove_file(&out);
    let status = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args([
            "build",
            &example("gear_pair"),
            "-o",
            out.to_str().unwrap(),
            "--no-check-obligations",
        ])
        .status()
        .expect("run datum");
    assert!(
        status.success(),
        "skipping discharge must not fail the build"
    );
    let _ = std::fs::remove_file(&out);
}

// ---- Milestone 6: per-part process + multiple emits surfaced by the CLI ----

#[test]
fn check_reports_every_emit_with_its_effective_process() {
    // A `main` with TWO emits whose parts carry DIFFERENT processes: the default is
    // `fdm`, but `cover.process = cnc_mill;` overrides one part. `datum check` must
    // report BOTH deliverables with their correct EFFECTIVE process (the per-part
    // override where set, else the default), not just the first emit.
    let src = r#"
        fn gearbox() -> Solid {
            let axis: Axis = datum_z();
            return cylinder(40.0mm, 20.0mm, axis);
        }
        fn cover() -> Solid {
            let axis: Axis = datum_z();
            return cylinder(40.0mm, 4.0mm, axis);
        }
        fn main() {
            process fdm;
            let body = cover();
            body.process = cnc_mill;
            emit gearbox();
            emit body;
        }
    "#;
    let path = std::env::temp_dir().join("datum_cli_two_emits.datum");
    std::fs::write(&path, src).expect("write fixture");
    let (ok, stdout) = run(&["check", path.to_str().unwrap()]);
    let _ = std::fs::remove_file(&path);
    assert!(ok, "a two-emit program must check OK, got:\n{stdout}");
    assert!(
        stdout.contains("compiled 2 deliverables"),
        "both deliverables must be reported, got:\n{stdout}"
    );
    // gearbox keeps the default process; the `body` (emitted as `body`) is CNC.
    assert!(
        stdout.contains("gearbox [fdm]"),
        "gearbox must report the default process fdm, got:\n{stdout}"
    );
    assert!(
        stdout.contains("body [cnc_mill]"),
        "the overridden part must report cnc_mill, got:\n{stdout}"
    );
    assert!(
        stdout.contains("default process fdm"),
        "the build default process must be reported, got:\n{stdout}"
    );
}

// ---- Milestone 4: the `datum assembly` subcommand ------------------------

#[test]
fn assembly_bolted_example_prints_instructions_and_no_loose_parts_exits_zero() {
    // The fully-constrained two-bolt assembly: instructions are printed, no loose
    // parts, no collision => exit 0.
    let (ok, stdout) = run(&["assembly", &example("bolted_assembly")]);
    assert!(ok, "a fully-constrained assembly must exit 0, got:\n{stdout}");
    assert!(
        stdout.contains("Assembly instructions:"),
        "expected instructions, got:\n{stdout}"
    );
    assert!(stdout.contains("(ground)"), "step 1 must place the ground");
    assert!(
        stdout.contains("Fasten with ISO 4762 M8x40"),
        "a bolted step must name the ISO fastener, got:\n{stdout}"
    );
    assert!(
        stdout.contains("no loose parts"),
        "a fully-constrained assembly reports no loose parts, got:\n{stdout}"
    );
}

#[test]
fn assembly_loose_example_is_flagged_and_exits_nonzero() {
    // The loose example has a floating part with no path to ground => flagged LOOSE,
    // exit nonzero.
    let (ok, stdout) = run(&["assembly", &example("loose_bracket.datum")]);
    assert!(!ok, "a loose assembly must exit nonzero");
    assert!(
        stdout.contains("NOT constrained"),
        "the loose part must appear in the instructions, got:\n{stdout}"
    );
}

#[test]
fn assembly_colliding_example_is_caught_and_exits_nonzero() {
    // The colliding example overlaps in the solved positions => collision FAIL,
    // exit nonzero.
    let (ok, stdout) = run(&["assembly", &example("colliding_gears.datum")]);
    assert!(!ok, "a colliding assembly must exit nonzero");
    assert!(
        stdout.contains("FAIL: parts"),
        "a collision must be reported, got:\n{stdout}"
    );
    assert!(
        stdout.contains("collide"),
        "the collision detail must say the parts collide, got:\n{stdout}"
    );
}

#[test]
fn assembly_gear_pair_is_constrained_with_intentional_spin() {
    // gear_pair: a correctly-meshed gear's spin is intentional => NOT loose; the
    // tangent blanks touch but do not overlap => no collision => exit 0.
    let (ok, stdout) = run(&["assembly", &example("gear_pair")]);
    assert!(ok, "a meshed gear pair must not be loose, got:\n{stdout}");
    assert!(stdout.contains("no loose parts"), "got:\n{stdout}");
    assert!(stdout.contains("gear-mesh"), "the mate kind is named, got:\n{stdout}");
}

// ---- M4-CHECKS: fastener ACCESSIBILITY + INSERTION ORDER through the CLI ----

#[test]
fn assembly_bolted_example_reports_reachable_fasteners_and_an_order_exits_zero() {
    // The accessible+orderable case: the two bolted fasteners are REACHABLE (nothing
    // sits above their heads) and a collision-free insertion order exists (the plate
    // slides straight down onto the ground), so the assembly passes (exit 0).
    let (ok, stdout) = run(&["assembly", &example("bolted_assembly")]);
    assert!(ok, "an accessible, orderable assembly must exit 0, got:\n{stdout}");
    assert!(
        stdout.contains("REACHABLE: fastener"),
        "each fastener must be reported REACHABLE, got:\n{stdout}"
    );
    assert!(
        stdout.contains("fastener(s) reachable"),
        "the accessibility summary must appear, got:\n{stdout}"
    );
    assert!(
        stdout.contains("ORDERED:") && stdout.contains("insertion order:"),
        "a collision-free insertion order must be reported, got:\n{stdout}"
    );
    assert!(
        stdout.contains("part #0 (ground) -> part #1"),
        "the found insertion order must be printed, got:\n{stdout}"
    );
}

#[test]
fn assembly_blocked_screw_example_reports_obstruction_and_exits_nonzero() {
    // The accessibility-fail case: the top plate covers the inner (a-b) screw heads,
    // so a tool cannot reach them along the screw axis. The fasteners are reported
    // OBSTRUCTED (naming the blocking part) and the command exits nonzero — even
    // though there are NO loose parts and NO collisions (the obstruction alone fails
    // the build).
    let (ok, stdout) = run(&["assembly", &example("blocked_screw.datum")]);
    assert!(!ok, "an obstructed fastener must exit nonzero, got:\n{stdout}");
    assert!(
        stdout.contains("no loose parts"),
        "the blocked-screw assembly is fully constrained, got:\n{stdout}"
    );
    assert!(
        stdout.contains("OBSTRUCTED: fastener"),
        "the obstructed fastener must be reported, got:\n{stdout}"
    );
    assert!(
        stdout.contains("blocked by part #2"),
        "the obstruction must name the blocking part, got:\n{stdout}"
    );
    assert!(
        stdout.contains("fastener(s) reachable") && stdout.contains("obstructed"),
        "the accessibility summary must appear, got:\n{stdout}"
    );
}

#[test]
fn assembly_colliding_example_also_reports_no_insertion_order() {
    // The interpenetrating gears not only collide (already asserted above) but also
    // have NO collision-free insertion order: the second gear cannot be slid into a
    // position it already overlaps the first. The CLI reports both; the collision
    // alone already makes it exit nonzero.
    let (ok, stdout) = run(&["assembly", &example("colliding_gears.datum")]);
    assert!(!ok, "a colliding assembly must exit nonzero, got:\n{stdout}");
    assert!(
        stdout.contains("NO-ORDER:"),
        "an interpenetrating assembly has no insertion order, got:\n{stdout}"
    );
}

// ---- Multi-file module entry via the entry FILE (M7 Commit 2) ------------

#[test]
fn check_multifile_module_via_entry_file_resolves_siblings() {
    // The README quick-start form: passing `<module>/main.datum` (the entry FILE)
    // must load the sibling `gears.datum` so `gear_pair` resolves — previously this
    // failed with E0100 unknown function. Equivalent to passing the directory.
    let (ok, stdout) = run(&["check", &example("gear_pair/main.datum")]);
    assert!(
        ok,
        "checking a multi-file module via its entry file must exit 0, got:\n{stdout}"
    );
    assert!(
        stdout.contains("gear_pair"),
        "expected the gear_pair deliverable to be reported, got:\n{stdout}"
    );
}

#[test]
fn assembly_multifile_module_via_entry_file_resolves_siblings() {
    // `datum assembly examples/bolted_assembly/main.datum` (the entry FILE) must
    // load the sibling `plates.datum` and solve the connector graph, exit 0.
    let (ok, stdout) = run(&["assembly", &example("bolted_assembly/main.datum")]);
    assert!(
        ok,
        "assembly via the entry file must exit 0 (siblings resolved), got:\n{stdout}"
    );
    assert!(
        stdout.contains("no loose parts"),
        "expected the fully-constrained verdict, got:\n{stdout}"
    );
}

// ---- M8/M-E/M-F: real involute teeth, sub-assemblies, gear trains, per-part process ---

#[test]
fn check_gear_train_compiles_and_all_meshes_are_interference_free() {
    // A 3-gear idler train (M-F): input → idler → output, all with real involute
    // teeth. The verify command exercises the idler-chain gear_train.datum and all
    // three inter-gear interference obligations must PASS (conjugate teeth contact
    // without interpenetrating).
    let (ok, stdout) = run(&["verify", &example("gear_train.datum")]);
    assert!(
        ok,
        "gear_train verify must exit 0 (all meshes interference-free), got:\n{stdout}"
    );
    assert!(
        stdout.contains("PASS"),
        "all interference obligations must pass, got:\n{stdout}"
    );
}

#[test]
fn check_helical_gear_compiles_exit_zero() {
    // A helical gear (M8): involute teeth cut along a helix. The check command must
    // compile the example and exit 0 — geometry compiles, no constraint violations.
    let (ok, stdout) = run(&["check", &example("helical_gear.datum")]);
    assert!(
        ok,
        "helical_gear check must exit 0, got:\n{stdout}"
    );
    assert!(
        stdout.contains("helical_gear") || stdout.contains("spur") || stdout.contains("OK"),
        "helical_gear must be reported as a deliverable, got:\n{stdout}"
    );
}

#[test]
fn check_sub_assembly_exposes_open_interfaces_exit_zero() {
    // Cross-function sub-assembly (M-E): bracket() builds a composite Part with
    // exposed faces; product() mates a lid onto those exposed faces. check must
    // resolve all connectors and exit 0 — no dangling interfaces.
    let (ok, stdout) = run(&["check", &example("sub_assembly.datum")]);
    assert!(
        ok,
        "sub_assembly check must exit 0 (all interfaces resolved), got:\n{stdout}"
    );
}

#[test]
fn check_per_part_process_reports_two_deliverables_with_distinct_processes() {
    // Per-part process override: per_part_process.datum emits machined_housing
    // [cnc_mill] and printed_cover [fdm]. check must report BOTH with their
    // effective process labels — the override on one part must not affect the other.
    let (ok, stdout) = run(&["check", &example("per_part_process.datum")]);
    assert!(
        ok,
        "per_part_process check must exit 0, got:\n{stdout}"
    );
    assert!(
        stdout.contains("cnc_mill"),
        "machined_housing must report process cnc_mill, got:\n{stdout}"
    );
    assert!(
        stdout.contains("fdm"),
        "printed_cover must report process fdm, got:\n{stdout}"
    );
}

// ---- Milestone 10: static manufacturability through the CLI -------------

#[test]
fn manufacture_turned_profile_reports_manufacturable_turning_exit_zero() {
    // The turned flanged bushing is a full solid of revolution => turnable. `datum
    // manufacture` must report it MANUFACTURABLE for turning and exit 0.
    let (ok, stdout) = run(&["manufacture", &example("turned_profile.datum")]);
    assert!(ok, "a turnable axisymmetric part must exit 0, got:\n{stdout}");
    assert!(
        stdout.contains("MANUFACTURABLE") && stdout.contains("turning"),
        "must report MANUFACTURABLE turning, got:\n{stdout}"
    );
    assert!(
        stdout.contains("Axisymmetric"),
        "must classify it Axisymmetric, got:\n{stdout}"
    );
}

#[test]
fn manufacture_not_millable_reports_e0503_with_fix_and_exits_nonzero() {
    // The L-bracket's 0.5mm concave inner fillet < the 1mm cnc_mill tool radius.
    // `datum manufacture` must report NOT MANUFACTURABLE (E0503) with a concrete fix
    // and exit nonzero.
    let (ok, stdout) = run(&["manufacture", &example("not_millable.datum")]);
    assert!(!ok, "a sub-tool-radius fillet must exit nonzero, got:\n{stdout}");
    assert!(
        stdout.contains("NOT MANUFACTURABLE") && stdout.contains("E0503"),
        "must report NOT MANUFACTURABLE E0503, got:\n{stdout}"
    );
    assert!(stdout.contains("fix:"), "a NOT line must carry a fix, got:\n{stdout}");
}

#[test]
fn verify_manufacturability_is_non_fatal_by_default() {
    // The not_millable part is NOT MANUFACTURABLE, but `verify` reports it as a
    // NON-FATAL block by default: the exit code is unaffected (no obligations to
    // hard-fail, so exit 0). The block must still be printed loudly.
    let (ok, stdout) = run(&["verify", &example("not_millable.datum")]);
    assert!(
        ok,
        "manufacturability is non-fatal by default; verify must exit 0, got:\n{stdout}"
    );
    assert!(
        stdout.contains("NOT MANUFACTURABLE"),
        "the non-fatal manufacturability block must still be printed, got:\n{stdout}"
    );
}

#[test]
fn verify_fail_on_unmanufacturable_flips_the_exit_code() {
    // With --fail-on-unmanufacturable, a NOT MANUFACTURABLE part flips verify to a
    // nonzero exit.
    let (ok, stdout) =
        run(&["verify", &example("not_millable.datum"), "--fail-on-unmanufacturable"]);
    assert!(
        !ok,
        "--fail-on-unmanufacturable must flip the exit code, got:\n{stdout}"
    );
}

// ---- Milestone 11: build/verify HONOR route(...) plans (no false-fail) -----

#[test]
fn verify_routed_part_is_not_false_failed_under_fail_on_unmanufacturable() {
    // A correctly-routed turn->mill part (multi_step_part: a turnable cylinder unioned
    // with a millable prismatic boss) must NOT be failed by
    // --fail-on-unmanufacturable. Previously the manufacturability BLOCK ignored the
    // route(...) plan and ran a single-process verdict against the whole union, which
    // false-failed it. The block must now run route_report per step (like `datum
    // manufacture`) and fold the route verdict in => exit 0.
    let (ok, stdout) = run(&[
        "verify",
        &example("multi_step_part.datum"),
        "--fail-on-unmanufacturable",
    ]);
    assert!(
        ok,
        "a correctly-routed turn->mill part must NOT be false-failed, got:\n{stdout}"
    );
    // The block now reports the ROUTING (a route verdict), not a single-process one.
    assert!(
        stdout.contains("route: turning -> cnc_mill") || stdout.contains("MANUFACTURABLE"),
        "the manufacturability block must reflect the routing, got:\n{stdout}"
    );
}

#[test]
fn build_routed_part_is_not_false_failed_under_fail_on_unmanufacturable() {
    // The same routed part through `build -o`: a correct routing must keep exit 0 even
    // under --fail-on-unmanufacturable, and still export the STL.
    let out = std::env::temp_dir().join("datum_cli_routed_ok.stl");
    let _ = std::fs::remove_file(&out);
    let code = run_code(&[
        "build",
        &example("multi_step_part.datum"),
        "-o",
        out.to_str().unwrap(),
        "--fail-on-unmanufacturable",
    ]);
    assert_eq!(
        code,
        Some(0),
        "a correctly-routed part must build with exit 0 under the flag, got {code:?}"
    );
    let bytes = std::fs::read(&out).expect("stl written for the routed part");
    assert!(bytes.starts_with(b"solid"), "STL should start with `solid`");
    let _ = std::fs::remove_file(&out);
}

#[test]
fn build_genuinely_unmanufacturable_single_process_still_fails_under_flag() {
    // The guard against over-relaxing: a genuinely-unmanufacturable single-process
    // part (not_millable's sub-tool-radius fillet on cnc_mill) MUST still fail under
    // --fail-on-unmanufacturable. The route-aware block must not let a real NOT slip.
    let out = std::env::temp_dir().join("datum_cli_notmillable_flag.stl");
    let _ = std::fs::remove_file(&out);
    let code = run_code(&[
        "build",
        &example("not_millable.datum"),
        "-o",
        out.to_str().unwrap(),
        "--fail-on-unmanufacturable",
    ]);
    assert_ne!(
        code,
        Some(0),
        "a genuinely-unmanufacturable single-process part must still fail under the flag, got {code:?}"
    );
    let _ = std::fs::remove_file(&out);
}

// ---- Milestone 13: --strict exit code for INDETERMINATE obligations -------

/// Run `datum <args...>` and return its EXIT CODE (None if killed by a signal).
fn run_code(args: &[&str]) -> Option<i32> {
    Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(args)
        .output()
        .expect("run datum")
        .status
        .code()
}

#[test]
fn verify_indeterminate_exits_zero_by_default() {
    // near_boundary_clearance: a tangent gear pair whose clearance measures ~0mm
    // against a 0.00005mm threshold (inside the determinism band) => INDETERMINATE.
    // By default that is a SOFT fail: reported loudly, but exit 0 (export succeeded,
    // nothing confidently violated).
    let (ok, stdout) = run(&["verify", &example("near_boundary_clearance.datum")]);
    assert!(
        ok,
        "an indeterminate obligation is a soft fail; default exit must be 0, got:\n{stdout}"
    );
    assert!(
        stdout.contains("INDETERMINATE: clearance"),
        "expected an INDETERMINATE line, got:\n{stdout}"
    );
}

#[test]
fn verify_strict_escalates_indeterminate_to_exit_two() {
    // The SAME indeterminate obligation, with --strict, must exit 2 — a DISTINCT
    // code from a hard FAIL (exit 1) — so CI can tell "unmeasured" from "violated".
    let code = run_code(&["verify", &example("near_boundary_clearance.datum"), "--strict"]);
    assert_eq!(
        code,
        Some(2),
        "--strict must escalate an indeterminate obligation to exit 2, got {code:?}"
    );
}

#[test]
fn verify_hard_fail_is_exit_one_with_or_without_strict() {
    // A hard FAIL (interference_demo's overlapping blanks) is exit 1 in BOTH modes:
    // --strict only changes the INDETERMINATE outcome, never the hard-fail code.
    let plain = run_code(&["verify", &example("interference_demo.datum")]);
    let strict = run_code(&["verify", &example("interference_demo.datum"), "--strict"]);
    assert_eq!(plain, Some(1), "a hard fail is exit 1 by default, got {plain:?}");
    assert_eq!(
        strict,
        Some(1),
        "a hard fail stays exit 1 under --strict (distinct from indeterminate's 2), got {strict:?}"
    );
}

#[test]
fn build_strict_escalates_indeterminate_to_exit_two_but_still_exports() {
    // `build --strict` on the indeterminate example: the STL is still written (the
    // export succeeded), but the exit code escalates to 2.
    let out = std::env::temp_dir().join("datum_cli_m13_strict.stl");
    let _ = std::fs::remove_file(&out);
    let code = run_code(&[
        "build",
        &example("near_boundary_clearance.datum"),
        "-o",
        out.to_str().unwrap(),
        "--strict",
    ]);
    assert_eq!(code, Some(2), "build --strict must exit 2 on indeterminate, got {code:?}");
    let bytes = std::fs::read(&out).expect("the STL is still exported under --strict");
    assert!(bytes.starts_with(b"solid"), "the export still happens under --strict");
    let _ = std::fs::remove_file(&out);
}

// ---- Milestone 13: -o extension validation (E0560) -----------------------

#[test]
fn build_with_a_bogus_output_extension_is_a_usage_error_exit_two() {
    // An unknown `-o` extension must be a clean USAGE error (exit 2, E0560) caught
    // BEFORE building — never a confusing kernel error and never a written file.
    let out = std::env::temp_dir().join("datum_cli_m13_bogus.xyz");
    let _ = std::fs::remove_file(&out);
    let result = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(["build", &example("bushing.datum"), "-o", out.to_str().unwrap()])
        .output()
        .expect("run datum");
    assert_eq!(
        result.status.code(),
        Some(2),
        "a bogus -o extension must be a usage error (exit 2)"
    );
    let stderr = String::from_utf8_lossy(&result.stderr);
    assert!(
        stderr.contains("E0560"),
        "the usage error must carry code E0560, got:\n{stderr}"
    );
    assert!(!out.exists(), "no file should be written for a bogus extension");
}

// ---- Milestone 13: emit export control (first emit is the deliverable) ----

#[test]
fn build_exports_the_first_emit_not_the_trailing_shape() {
    // A two-emit program: the FIRST emit is the small (8mm/4mm) cylinder, the second
    // a much larger one. `build -o` must export the FIRST emit's shape (the
    // documented default deliverable) — NOT the last un-consumed shape the old
    // assembly-root heuristic picked. We assert by matching the exported STL against
    // a build of the small cylinder ALONE (same triangle count / size).
    let dir = std::env::temp_dir();
    let two = dir.join("datum_cli_m13_two_emit.datum");
    std::fs::write(
        &two,
        "fn small() -> Solid { let axis: Axis = datum_z(); return cylinder(8.0mm, 4.0mm, axis); }\n\
         fn big() -> Solid { let axis: Axis = datum_z(); return cylinder(40.0mm, 30.0mm, axis); }\n\
         fn main() { process fdm; emit small(); emit big(); }\n",
    )
    .expect("write two-emit fixture");
    let small = dir.join("datum_cli_m13_small_only.datum");
    std::fs::write(
        &small,
        "fn small() -> Solid { let axis: Axis = datum_z(); return cylinder(8.0mm, 4.0mm, axis); }\n\
         fn main() { process fdm; emit small(); }\n",
    )
    .expect("write small-only fixture");

    let two_out = dir.join("datum_cli_m13_two_emit.stl");
    let small_out = dir.join("datum_cli_m13_small_only.stl");
    let _ = std::fs::remove_file(&two_out);
    let _ = std::fs::remove_file(&small_out);

    let (ok1, _) = run(&["build", two.to_str().unwrap(), "-o", two_out.to_str().unwrap()]);
    let (ok2, _) = run(&["build", small.to_str().unwrap(), "-o", small_out.to_str().unwrap()]);
    assert!(ok1 && ok2, "both builds must succeed");

    let two_bytes = std::fs::read(&two_out).expect("two-emit STL written");
    let small_bytes = std::fs::read(&small_out).expect("small-only STL written");
    // The first emit (small) is exported, so the two-emit export equals the small
    // cylinder built alone (same mesh), NOT the larger trailing shape.
    assert_eq!(
        two_bytes.len(),
        small_bytes.len(),
        "the two-emit build must export the FIRST emit (small cylinder), not the trailing big one"
    );

    for p in [&two, &small, &two_out, &small_out] {
        let _ = std::fs::remove_file(p);
    }
}
