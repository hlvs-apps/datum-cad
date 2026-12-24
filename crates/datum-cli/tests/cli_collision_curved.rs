//! The collision check against a CURVED wall through the real CLI: a square bar turned 45 deg
//! whose edge presses `depth` mm into the bulge of an extruded ellipse (semi-axes 100 x 50 mm)
//! turned 11.14 deg. There the wall's x-extreme falls midway between two of the 33 x 33
//! samples BRepBndLib boxes a surface of extrusion by, so that box ends ~0.47 mm short of the
//! wall: a decision that trusts it proves the two parts apart and passes a real collision. The
//! common volume of the 90 deg edge is `depth² x 48 mm`; `datum assembly` must report it, with
//! the meshes on and with every pair measured by the kernel. Requires the default `occt`
//! feature.

use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::atomic::{AtomicUsize, Ordering};

/// A process-unique scratch directory in the system temp dir.
fn scratch() -> PathBuf {
    static N: AtomicUsize = AtomicUsize::new(0);
    let dir = std::env::temp_dir().join(format!(
        "datum_cli_collision_curved_{}_{}",
        std::process::id(),
        N.fetch_add(1, Ordering::Relaxed)
    ));
    std::fs::create_dir_all(&dir).expect("scratch dir");
    dir
}

/// The design: the ellipse and the bar with its inner edge `depth` mm inside the wall's
/// x-extreme (5 x 5 x 48 mm, corner at the origin, turned 45 deg: its -X edge at
/// `(-5/√2, 5/√2)`).
fn design(depth: f64) -> String {
    let theta = 11.14_f64.to_radians();
    // x(t) = 100 cos t cos θ - 50 sin t sin θ is largest at tan t = -(50 / 100) tan θ.
    let t = (-0.5 * theta.tan()).atan();
    let (x, y) = (100.0 * t.cos(), 50.0 * t.sin());
    let (ex, ey) = (
        x * theta.cos() - y * theta.sin(),
        x * theta.sin() + y * theta.cos(),
    );
    let c = 5.0 / 2f64.sqrt();
    format!(
        r#"fn main() {{
    let a = rotate(extrude(ellipse_profile(200mm, 100mm), 50mm, datum_z()), 0, 0, 1, 11.14deg);
    let b = move(rotate(box(5mm, 5mm, 48mm), 0, 0, 1, 45deg), {:.6}mm, {:.6}mm, 1mm);
    let demo = assembly(a, b);
    emit demo;
}}
"#,
        ex - depth + c,
        ey - c
    )
}

/// `datum assembly <path>` with the meshes on or off: its stdout.
fn assemble(path: &Path, meshes: bool) -> String {
    let mut c = Command::new(env!("CARGO_BIN_EXE_datum"));
    c.arg("assembly").arg(path);
    c.env("DATUM_GATE_CACHE", "off");
    c.env_remove("DATUM_ASSEMBLY_PROFILE");
    c.env_remove("DATUM_MESH_DEBUG");
    c.env("DATUM_MESH_COLLISION", if meshes { "on" } else { "off" });
    let out = c.output().expect("run datum assembly");
    String::from_utf8_lossy(&out.stdout).into_owned()
}

/// The common volume (mm³) the report's row of parts #0 / #1 prints.
fn reported_volume(stdout: &str) -> f64 {
    let line = stdout
        .lines()
        .find(|l| l.contains("parts #0 / #1 — common volume "))
        .unwrap_or_else(|| panic!("no collision row:\n{stdout}"));
    let rest = line
        .split("common volume ")
        .nth(1)
        .expect("the volume follows");
    rest.split("mm³")
        .next()
        .and_then(|v| v.parse().ok())
        .unwrap_or_else(|| panic!("no volume in {line}"))
}

#[test]
fn a_bar_pressed_into_a_curved_wall_reports_its_common_volume() {
    let dir = scratch();
    for (depth, collides) in [(0.25, true), (0.16, true), (0.1, false)] {
        let path = dir.join(format!("bulge_{depth}.datum"));
        std::fs::write(&path, design(depth)).expect("write the design");
        let want = depth * depth * 48.0;
        for meshes in [true, false] {
            let out = assemble(&path, meshes);
            let v = reported_volume(&out);
            assert!(
                (v - want).abs() < 0.05 * want,
                "{depth} mm deep (meshes {meshes}): reported {v} mm³, the edge shares {want}:\n{out}"
            );
            let verdict = if collides {
                "FAIL: parts #0 / #1"
            } else {
                "PASS: parts #0 / #1"
            };
            assert!(
                out.contains(verdict),
                "{depth} mm deep (meshes {meshes}):\n{out}"
            );
        }
    }
    // The case the review reproduced, byte for byte as before the local decision.
    let out = assemble(&dir.join("bulge_0.25.datum"), true);
    assert!(
        out.contains(
            "FAIL: parts #0 / #1 — common volume 2.99049mm³ exceeds the intended allowance \
             (1mm³): parts collide"
        ),
        "{out}"
    );
    let _ = std::fs::remove_dir_all(&dir);
}

// Value: protects=two parts whose curved faces cross in lines that meet no edge collide, in every way
// the check decides a pair; fails_when=the kernel's empty common is believed: it loses both lines in which
// the rings cross, and the report says "common volume 0mm³ … no collision"; why_new=issue #66;
// seam=none; no_claim=the volume itself (`lost_overlaps.rs` of the kernel crate)
#[test]
fn two_rings_one_a_little_tilted_collide() {
    let dir = scratch();
    let path = dir.join("rings.datum");
    std::fs::write(
        &path,
        "fn ring() -> Solid { return revolve(circle_profile(6mm), 360deg, 8mm); }\n\
         fn main() {\n    let a = ring();\n    \
         let b = move(rotate(ring(), 1.0, 0.0, 0.0, 1deg), 0mm, 0mm, 4mm);\n    \
         let demo = assembly(a, b);\n    emit demo;\n}\n",
    )
    .expect("write the design");
    for meshes in [true, false] {
        let out = assemble(&path, meshes);
        let v = reported_volume(&out);
        assert!((v - 311.646).abs() < 0.1, "meshes {meshes}: {v} mm³\n{out}");
        assert!(out.contains("FAIL: parts #0 / #1"), "{out}");
    }
    let _ = std::fs::remove_dir_all(&dir);
}

// Value: protects=a rounded pin that stands askew and dips into a plate collides, also where the boxes of
// the two decide whether they are looked at at all; fails_when=the box of the round ends 0.96 mm too soon:
// "bounding boxes 0.958mm apart … no collision", and interference(machine) <= 0 passes on 16.3 mm³;
// why_new=issue #66; the rings above lie within their boxes; seam=none; no_claim=other shapes
// (`lost_overlaps.rs` of the kernel crate)
#[test]
fn a_rounded_pin_that_stands_askew_collides() {
    let dir = scratch();
    let path = dir.join("pin.datum");
    let parts = "    let pin = rotate(fillet(cylinder(20mm, 30mm, datum_z()), 6mm), 0.0, 1.0, 0.0, 45deg);\n    \
                 let plate = move(box(40mm, 40mm, 10mm), -3mm, -20mm, 25mm);\n";
    std::fs::write(
        &path,
        format!("fn main() {{\n{parts}    let demo = assembly(pin, plate);\n    emit demo;\n}}\n"),
    )
    .expect("write the design");
    for meshes in [true, false] {
        let out = assemble(&path, meshes);
        let v = reported_volume(&out);
        assert!((v - 16.279).abs() < 0.01, "meshes {meshes}: {v} mm³\n{out}");
        assert!(out.contains("FAIL: parts #0 / #1"), "{out}");
    }
    std::fs::write(
        &path,
        format!(
            "fn main() {{\n    process fdm;\n{parts}    let machine = union(pin, plate);\n    \
             obligation(interference(machine) <= 0.0, fdm);\n    emit machine;\n}}\n"
        ),
    )
    .expect("write the design");
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .arg("verify")
        .arg(&path)
        .output()
        .expect("run datum");
    let text = String::from_utf8_lossy(&out.stdout).into_owned();
    assert_eq!(out.status.code(), Some(1), "{text}");
    assert!(text.contains("measured interference 16.279"), "{text}");
    let _ = std::fs::remove_dir_all(&dir);
}

// Value: protects=two curved parts in one place collide, in every way the check decides a pair; fails_when=an
// empty common is believed because no two of their faces cross: "common volume 0mm³ … no collision" for two
// bars that share all of the 424 mm³ they have; why_new=issue #66; the parts above cross; seam=none;
// no_claim=other shapes (`lost_overlaps.rs` of the kernel crate)
#[test]
fn two_equal_parts_in_one_place_collide() {
    let dir = scratch();
    let path = dir.join("bars.datum");
    std::fs::write(
        &path,
        "fn bar() -> Solid { return extrude(ellipse_profile(6mm, 9mm), 10mm, datum_z()); }\n\
         fn main() {\n    let a = bar();\n    let b = bar();\n    \
         let demo = assembly(a, b);\n    emit demo;\n}\n",
    )
    .expect("write the design");
    for meshes in [true, false] {
        let out = assemble(&path, meshes);
        let v = reported_volume(&out);
        assert!(
            (v - 424.115).abs() < 0.01,
            "meshes {meshes}: {v} mm³\n{out}"
        );
        assert!(out.contains("FAIL: parts #0 / #1"), "{out}");
    }
    let _ = std::fs::remove_dir_all(&dir);
}
