//! The motion sweep (`datum_core::motion_check`) through the real CLI: what it may and may
//! not certify between its samples. Requires the default `occt` feature.

use std::process::Command;

fn scratch(name: &str) -> std::path::PathBuf {
    let dir = std::env::temp_dir().join(format!(
        "datum_cli_motion_sweep_{name}_{}",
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

/// A sleeve on a 2.1 m rod, keyed (`rail`) over 0..2000 mm, stopped by the rod's top bar and
/// a cap glued under it. A 1 mm lug on the sleeve passes a 1 mm plate hung from the top bar:
/// they overlap while the rail is between about 1502 and 1504 mm (`at 1503mm` collides). The
/// sweep's 400 samples are 3.9 to 7.8 mm apart, none of them inside that window.
const LONG_RAIL: &str = r#"
struct S { d: Length }
struct Cap { d: Length }
fn main() {
    process fdm;
    let rod = cylinder(10mm, 2100mm, datum_z());
    let top = move(box(50mm, 6mm, 10mm), -45mm, -3mm, 2100mm);
    let post = move(box(5mm, 20mm, 610mm), -45mm, -3mm, 1500mm);
    let arm = move(box(70mm, 5mm, 1mm), -45mm, 12mm, 1507.5mm);
    let plate = move(box(10mm, 27mm, 1mm), 15mm, -10mm, 1507.5mm);
    let base = fuse(rod, top, post, arm, plate);
    let foot = cylinder(10mm, 0.2mm, datum_z());
    let cap = move(cylinder(30mm, 3mm, datum_z()), 0mm, 0mm, -3mm);
    let seat = cylinder(30mm, 0.2mm, datum_z());
    let ring = cut(cylinder(20mm, 10mm, datum_z()), cylinder(10.8mm, 30mm, datum_z()));
    let lug = move(box(20mm, 4mm, 1mm), 10mm, -2mm, 4.5mm);
    let sleeve = fuse(ring, lug);
    let g = provide(base.guide, S { d: 10mm }, fuse(cylinder(10mm, 0.2mm, datum_z()), cylinder(10mm, 2100mm, datum_z())));
    let c = provide(sleeve.bore, S { d: 10.8mm }, cylinder(10.8mm, 10mm, datum_z()));
    rail(g, c, 0mm, 2000mm, AT);
    glue(provide(base.foot, Cap { d: 10mm }, foot), provide(cap.top, Cap { d: 10mm }, seat));
    let demo = assembly(base, sleeve, cap);
    emit demo;
}
"#;

// Value: protects=a sweep whose refinement stops at its sample cap never passes a pair it cannot certify between samples; fails_when=a pair uncertified across a coarse (capped) interval reads as a sampled PASS, so the lug crossing the plate between two samples exits 0; why_new=no test swept a motion long enough to reach MAX_SAMPLES; seam=none; no_claim=does not pin the driver value beyond the window the lug and plate overlap in
#[test]
fn a_capped_sweep_never_passes_a_pair_it_cannot_certify() {
    let dir = scratch("long_rail");
    // The collision is real: at 1503 mm the build pose itself collides.
    let at = write(&dir, "at.datum", &LONG_RAIL.replace("AT", "1503mm"));
    let (code, out) = run(&["assembly", &at]);
    assert_eq!(code, Some(1), "{out}");
    assert!(out.contains("FAIL: parts #0 / #1"), "{out}");
    // Swept from its 25 mm pose, the samples miss it: never a pass — the coarse intervals
    // are halved for the pair until the collision between two samples is found.
    let f = write(&dir, "long.datum", &LONG_RAIL.replace("AT", "25mm"));
    let (code, out) = run(&["assembly", &f]);
    assert!(!out.contains("PASS: motion of rail #0"), "{out}");
    assert!(
        out.contains("FAIL: motion of rail #0 from 0.000mm to 2000.000mm (400 samples"),
        "{out}"
    );
    assert!(
        out.contains("FAIL: `base` / `sleeve` — `base` and `sleeve` collide at driver 150"),
        "{out}"
    );
    assert_eq!(code, Some(1), "{out}");
}

/// The long rail with a 2 mm sleeve and the plate a part of its own, glued to the post: at
/// the two samples around the crossing (1500 and 1507.8 mm) the sleeve's box is 2 and 2.8 mm
/// from the plate's — apart, but not by the 7.8 mm the sleeve travels between them. They
/// overlap while the rail is between about 1502.5 and 1504.5 mm.
const PLATE_RAIL: &str = r#"
struct S { d: Length }
struct Cap { d: Length }
fn main() {
    process fdm;
    let rod = cylinder(10mm, 2100mm, datum_z());
    let top = move(box(50mm, 6mm, 10mm), -45mm, -3mm, 2100mm);
    let post = move(box(5mm, 20mm, 610mm), -45mm, -3mm, 1500mm);
    let base = fuse(rod, top, post);
    let plate = fuse(move(box(65mm, 5mm, 1mm), -40mm, 12mm, 1504mm), move(box(10mm, 27mm, 1mm), 15mm, -10mm, 1504mm));
    let mark = move(rotate(cylinder(4mm, 0.2mm, datum_z()), 0, 1, 0, 90deg), -40mm, 14.5mm, 1504.5mm);
    let foot = cylinder(10mm, 0.2mm, datum_z());
    let cap = move(cylinder(30mm, 3mm, datum_z()), 0mm, 0mm, -3mm);
    let seat = cylinder(30mm, 0.2mm, datum_z());
    let ring = cut(cylinder(20mm, 2mm, datum_z()), cylinder(10.8mm, 30mm, datum_z()));
    let lug = move(box(20mm, 4mm, 1mm), 10mm, -2mm, 0.5mm);
    let sleeve = fuse(ring, lug);
    let g = provide(base.guide, S { d: 10mm }, fuse(cylinder(10mm, 0.2mm, datum_z()), cylinder(10mm, 2100mm, datum_z())));
    let c = provide(sleeve.bore, S { d: 10.8mm }, cylinder(10.8mm, 2mm, datum_z()));
    rail(g, c, 0mm, 2000mm, AT);
    glue(provide(base.foot, Cap { d: 10mm }, foot), provide(cap.top, Cap { d: 10mm }, seat));
    glue(provide(base.side, Cap { d: 4mm }, mark), provide(plate.side, Cap { d: 4mm }, mark));
    let demo = assembly(base, sleeve, cap, plate);
    emit demo;
}
"#;

// Value: protects=a sample whose boxes are apart bounds the separation by their finite gap, so two apart samples the body travels further between are never certified clear; fails_when=a box-apart sample counts as an infinite separation and the interval certification passes the lug through the plate (the pair "certified clear"); why_new=no test had a crossing between two box-apart samples; seam=none; no_claim=does not pin the subdivision's sample count
#[test]
fn two_apart_samples_never_certify_a_crossing_between_them() {
    let dir = scratch("plate_rail");
    let at = write(&dir, "at.datum", &PLATE_RAIL.replace("AT", "1503.5mm"));
    let (code, out) = run(&["assembly", &at]);
    assert_eq!(code, Some(1), "{out}");
    assert!(
        out.contains("FAIL: parts #1 / #3"),
        "the build pose at 1503.5 mm collides:\n{out}"
    );
    let f = write(&dir, "plate.datum", &PLATE_RAIL.replace("AT", "25mm"));
    let (code, out) = run(&["assembly", &f]);
    assert!(
        out.contains("collision: 6 pair(s) clear, 0 colliding"),
        "{out}"
    );
    assert!(
        out.contains("FAIL: motion of rail #0 from 0.000mm to 2000.000mm (400 samples"),
        "{out}"
    );
    assert!(
        out.contains("FAIL: `sleeve` / `plate` — `sleeve` and `plate` collide at driver 150"),
        "{out}"
    );
    assert_eq!(code, Some(1), "{out}");
}

/// A sleeve keyed (`rail`) on a rod over 0..40 mm (built at 5 mm, started on a glued cap),
/// with an arm whose face rides FLUSH on a wall of the base: the pair touches at every
/// sample. A 0.02 mm fin on the arm (also flush on the wall) passes a 0.03 mm ledge standing
/// 1.5 mm off the wall (LEDGE_Y its y range): with the ledge in the fin's path they overlap
/// while the rail is between 20.03 and 20.08 mm — between two of the sweep's samples
/// (0.15625 mm apart: 20.0 and 20.15625).
const FLUSH_RAIL: &str = r#"
struct S { d: Length }
struct Cap { d: Length }
fn main() {
    process fdm;
    let rod = cylinder(10mm, 100mm, datum_z());
    let top = move(box(50mm, 6mm, 10mm), -45mm, -3mm, 100mm);
    let wall = move(box(10mm, 40mm, 100mm), -45mm, -20mm, 0mm);
    let ledge = move(box(1.5mm, 4mm, 0.03mm), -35mm, LEDGE_Y, 24.05mm);
    let base = fuse(rod, top, wall, ledge);
    let foot = cylinder(10mm, 0.2mm, datum_z());
    let cap = move(cylinder(30mm, 3mm, datum_z()), 0mm, 0mm, -3mm);
    let seat = cylinder(30mm, 0.2mm, datum_z());
    let ring = cut(cylinder(20mm, 10mm, datum_z()), cylinder(10.8mm, 30mm, datum_z()));
    let arm = move(box(27mm, 10mm, 10mm), -35mm, -5mm, 0mm);
    let fin = move(box(2mm, 4.5mm, 0.02mm), -35mm, 4.5mm, 4mm);
    let sleeve = fuse(ring, arm, fin);
    let g = provide(base.guide, S { d: 10mm }, fuse(cylinder(10mm, 0.2mm, datum_z()), cylinder(10mm, 100mm, datum_z())));
    let c = provide(sleeve.bore, S { d: 10.8mm }, cylinder(10.8mm, 10mm, datum_z()));
    rail(g, c, 0mm, 40mm, 5mm);
    glue(provide(base.foot, Cap { d: 10mm }, foot), provide(cap.top, Cap { d: 10mm }, seat));
    let demo = assembly(base, sleeve, cap);
    emit demo;
}
"#;

// Value: protects=a carriage riding FLUSH on its guide (touching at every sample) is certified only by splitting the contact at the plane it rides on, so a narrow stop between two samples is found and a clear ride is certified; fails_when=an interval whose two ends touch is a sampled PASS without subdivision, so the fin passing through the ledge between the samples at 20.0 and 20.15625 mm exits PASS ("clear at every sample"); why_new=no test had a sliding contact with a collision between two samples; seam=collide::contact_plane finds the wall's plane, the kernel cuts the base above it; no_claim=does not pin the subdivision's sample count
#[test]
fn a_stop_between_two_samples_of_a_flush_carriage_is_found() {
    let dir = scratch("flush_rail");
    let f = write(&dir, "flush.datum", &FLUSH_RAIL.replace("LEDGE_Y", "6mm"));
    let (code, out) = run(&["assembly", &f]);
    assert!(
        out.contains("FAIL: motion of rail #0 from 0.000mm to 40.000mm (257 samples"),
        "{out}"
    );
    assert!(
        out.contains("FAIL: `base` / `sleeve` — `base` and `sleeve` collide at driver 20.0"),
        "{out}"
    );
    assert_eq!(code, Some(1), "{out}");
    // The ledge out of the fin's way: the flush ride is certified clear on both sides of the
    // wall's plane — with the mesh judge switched off too (the plane found on the meshes,
    // both sides measured by the kernel).
    let f = write(&dir, "clear.datum", &FLUSH_RAIL.replace("LEDGE_Y", "12mm"));
    for meshes in ["on", "off"] {
        let out = Command::new(env!("CARGO_BIN_EXE_datum"))
            .args(["assembly", &f])
            .env("NO_COLOR", "1")
            .env("DATUM_MESH_COLLISION", meshes)
            .output()
            .expect("run datum");
        let out = String::from_utf8_lossy(&out.stdout).to_string();
        assert!(
            out.contains("PASS: motion of rail #0 from 0.000mm to 40.000mm (257 samples, 1 joint(s) moving with it): 2 moving pair(s) certified clear, 0 clear at every sample"),
            "meshes {meshes}:\n{out}"
        );
    }
}

// Value: protects=a carriage riding flush on TWO planes of its guide (a key on its tunnel's floor that also meets the tunnel's wall) is certified by splitting the contact again on the side that still touches; fails_when=the split stops after one plane, so the side holding the second wall reads "they touch on a side of its plane too" and the ride is INDETERMINATE; why_new=no test had a carriage touching its guide on two planes at once; seam=collide::contact_plane finds each plane on the clipped body's mesh; no_claim=does not pin which plane is split first
#[test]
fn a_carriage_flush_on_two_planes_is_certified_by_splitting_twice() {
    let dir = scratch("flush_two_planes");
    let two = FLUSH_RAIL.replace("LEDGE_Y", "12mm").replace(
        "let base = fuse(rod, top, wall, ledge);",
        "let floor = move(box(23mm, 10mm, 100mm), -35mm, -15mm, 0mm);\n    let base = fuse(rod, top, wall, floor, ledge);",
    );
    let f = write(&dir, "two.datum", &two);
    let (code, out) = run(&["assembly", &f]);
    assert!(
        !out.contains("they touch on a side of its plane too"),
        "{out}"
    );
    assert!(
        out.contains("PASS: motion of rail #0 from 0.000mm to 40.000mm"),
        "{out}"
    );
    assert_eq!(code, Some(0), "{out}");
}

/// A T-slide: a sleeve keyed (`rail`) on a rod over 0..40 mm (built at 5 mm, started on a
/// glued cap) carries a 2.4 mm stem through a 2.9 mm slot 10 mm deep in a guide block, and on
/// the stem a 5 mm key in a 5.5 mm tunnel behind the slot (0.25 mm play per side, 0.3 mm
/// under the roof). The key rests FLUSH on the tunnel's floor (the two strips beside the
/// slot): the pair touches at every sample, and the slot's tall walls meet the key's underside
/// along their edges only. A 0.25 mm fin on the key's top passes a 0.25 mm ledge on the
/// tunnel's roof (LEDGE_Z its z): at 24.05 mm they overlap while the rail is between 20.02 and
/// 20.08 mm — between two samples (20.0 and 20.15625); at 60 mm the fin never reaches it.
const T_KEY_RAIL: &str = r#"
struct S { d: Length }
struct Cap { d: Length }
fn main() {
    process fdm;
    let rod = cylinder(10mm, 100mm, datum_z());
    let top = move(box(52mm, 6mm, 10mm), -47mm, -3mm, 100mm);
    let block = move(box(20mm, 12mm, 100mm), -47mm, -6mm, 0mm);
    let slot = move(box(11mm, 2.9mm, 102mm), -37mm, -1.45mm, -1mm);
    let tunnel = move(box(2.6mm, 5.5mm, 102mm), -39.6mm, -2.75mm, -1mm);
    let guide = cut(block, fuse(slot, tunnel));
    let ledge = move(box(0.25mm, 5.5mm, 0.03mm), -39.6mm, -2.75mm, LEDGE_Z);
    let base = fuse(rod, top, guide, ledge);
    let foot = cylinder(10mm, 0.2mm, datum_z());
    let cap = move(cylinder(30mm, 3mm, datum_z()), 0mm, 0mm, -3mm);
    let seat = cylinder(30mm, 0.2mm, datum_z());
    let ring = cut(cylinder(20mm, 10mm, datum_z()), cylinder(10.8mm, 30mm, datum_z()));
    let arm = move(box(18mm, 10mm, 10mm), -26mm, -5mm, 0mm);
    let stem = move(box(12mm, 2.4mm, 10mm), -37mm, -1.2mm, 0mm);
    let key = move(box(2.3mm, 5mm, 10mm), -39.3mm, -2.5mm, 0mm);
    let fin = move(box(0.25mm, 5mm, 0.03mm), -39.55mm, -2.5mm, 4mm);
    let sleeve = fuse(ring, arm, stem, key, fin);
    let g = provide(base.guide, S { d: 10mm }, fuse(cylinder(10mm, 0.2mm, datum_z()), cylinder(10mm, 100mm, datum_z())));
    let c = provide(sleeve.bore, S { d: 10.8mm }, cylinder(10.8mm, 10mm, datum_z()));
    rail(g, c, 0mm, 40mm, 5mm);
    glue(provide(base.foot, Cap { d: 10mm }, foot), provide(cap.top, Cap { d: 10mm }, seat));
    let demo = assembly(base, sleeve, cap);
    emit demo;
}
"#;

// Value: protects=a T-key resting flush on its tunnel's floor, whose slot walls meet the key only along their top edges, is certified by splitting at the floor (the plane the key lies flush on), not at a tall slot wall whose cut face the next split finds again; fails_when=contact_plane ranks the still planes by their near triangles' whole area (the slot walls win) or a split may pick a plane it was already cut at, so the ride ends INDETERMINATE "they touch on a side of its plane too"; why_new=issue #28: the board keys of the Hochhaus-Verschalung stayed INDETERMINATE that way; seam=collide::contact_plane prefers planes the moving body lies flush in and skips every plane split before; no_claim=does not pin the split depth or the subdivision's sample count
#[test]
fn a_t_key_flush_on_its_tunnel_floor_is_certified() {
    let dir = scratch("t_key");
    let f = write(&dir, "clear.datum", &T_KEY_RAIL.replace("LEDGE_Z", "60mm"));
    for meshes in ["on", "off"] {
        let out = Command::new(env!("CARGO_BIN_EXE_datum"))
            .args(["assembly", &f])
            .env("NO_COLOR", "1")
            .env("DATUM_MESH_COLLISION", meshes)
            .output()
            .expect("run datum");
        let code = out.status.code();
        let mut text = String::from_utf8_lossy(&out.stdout).to_string();
        text.push_str(&String::from_utf8_lossy(&out.stderr));
        let out = text;
        assert!(
            !out.contains("they touch on a side of its plane too"),
            "meshes {meshes}:\n{out}"
        );
        assert!(
            out.contains("PASS: motion of rail #0 from 0.000mm to 40.000mm (257 samples, 1 joint(s) moving with it): 2 moving pair(s) certified clear, 0 clear at every sample"),
            "meshes {meshes}:\n{out}"
        );
        assert_eq!(code, Some(0), "meshes {meshes}:\n{out}");
    }
}

// Value: protects=the plane a contact split picks only chooses which certificate is attempted: a T-key whose fin really hits a ledge on the tunnel's roof between two samples is never certified, whichever plane the touching pair is split at; fails_when=preferring the floor's plane (or skipping planes split before) weakens a side's certificate, so the fin passing through the ledge between the samples at 20.0 and 20.15625 mm exits PASS; why_new=the T-key fixture had no collision variant; seam=split_contacts certifies the side above the floor (the tunnel's roof and walls) with subdivision; no_claim=does not pin the exact driver of the collision beyond the overlap window
#[test]
fn a_t_key_hitting_its_tunnel_roof_between_samples_fails() {
    let dir = scratch("t_key_ledge");
    let f = write(
        &dir,
        "ledge.datum",
        &T_KEY_RAIL.replace("LEDGE_Z", "24.05mm"),
    );
    let (code, out) = run(&["assembly", &f]);
    assert!(
        out.contains("FAIL: motion of rail #0 from 0.000mm to 40.000mm (257 samples"),
        "{out}"
    );
    assert!(
        out.contains("FAIL: `base` / `sleeve` — `base` and `sleeve` collide at driver 20.0"),
        "{out}"
    );
    assert_eq!(code, Some(1), "{out}");
}

/// A stud `panel_mount`ed through the base's plate with an M8 hex nut under it, and a sleeve
/// on a rod under the plate, keyed over 0..130 mm (built at 10 mm, stopped by a post and a
/// glued cap). A finger on the sleeve passes 1.5 mm beside the stud's shank but through the
/// nut (at 63 mm the build pose collides with the nut).
const NUT_RAIL: &str = r#"
struct S { d: Length }
struct Cap { d: Length }
struct Panel { d: Length, t: Length }
fn main() {
    process fdm;
    let z: Axis = datum_z();
    let plate = cut(move(box(160mm, 40mm, 2mm), -60mm, 0mm, 0mm), move(cylinder(8.4mm, 4mm, z), 20mm, 20mm, -1mm));
    let rod = move(rotate(cylinder(10mm, 160mm, z), 0, 1, 0, 90deg), -60mm, 26mm, -30mm);
    let post = move(box(4mm, 12mm, 30mm), -60mm, 20mm, -30mm);
    let base = fuse(plate, rod, post);
    provide(base.hole, Panel { d: 8.4mm, t: 2mm }, move(cylinder(8.4mm, 1mm, z), 20mm, 20mm, 2mm));
    let stud = fuse(cylinder(14mm, 1.5mm, z), move(cylinder(8mm, 15mm, z), 0mm, 0mm, -15mm));
    provide(stud.flange, Panel { d: 8.4mm, t: 2mm }, cylinder(14mm, 1.5mm, z));
    panel_mount(base.hole, stud.flange, hex_nut(M8));
    let ring = cut(move(rotate(cylinder(20mm, 10mm, z), 0, 1, 0, 90deg), -40mm, 26mm, -30mm), move(rotate(cylinder(10.8mm, 30mm, z), 0, 1, 0, 90deg), -50mm, 26mm, -30mm));
    let finger = move(box(2mm, 1mm, 17mm), -36mm, 25.5mm, -20mm);
    let sleeve = fuse(ring, finger);
    let g = provide(base.guide, S { d: 10mm }, move(rotate(fuse(cylinder(10mm, 0.2mm, z), cylinder(10mm, 150mm, z)), 0, 1, 0, 90deg), -50mm, 26mm, -30mm));
    let c = provide(sleeve.bore, S { d: 10.8mm }, move(rotate(cylinder(10.8mm, 10mm, z), 0, 1, 0, 90deg), -40mm, 26mm, -30mm));
    rail(g, c, 0mm, 130mm, AT);
    let foot = move(rotate(cylinder(10mm, 0.2mm, z), 0, 1, 0, 90deg), 100mm, 26mm, -30mm);
    let cap = move(rotate(cylinder(30mm, 3mm, z), 0, 1, 0, 90deg), 100mm, 26mm, -30mm);
    glue(provide(base.foot, Cap { d: 10mm }, foot), provide(cap.seat, Cap { d: 10mm }, foot));
    let demo = assembly(base, stud, sleeve, cap);
    emit demo;
}
"#;

// Value: protects=a panel nut is swept with its panel, so a carriage that clears it at the build pose but runs into it along the stroke fails the motion; fails_when=the motion check sweeps only the assembly members, so the nut (checked only at the build pose) is passed through and the rail exits 0; why_new=no test moved a part past a panel nut; seam=none; no_claim=does not pin the driver value beyond the stroke the finger crosses the nut in
#[test]
fn a_carriage_running_into_a_panel_nut_fails_the_motion() {
    let dir = scratch("nut_rail");
    let at = write(&dir, "at.datum", &NUT_RAIL.replace("AT", "63mm"));
    let (code, out) = run(&["assembly", &at]);
    assert_eq!(code, Some(1), "{out}");
    assert!(
        out.contains("FAIL: panel nut of part #1 / part #2"),
        "the build pose at 63 mm hits the nut:\n{out}"
    );
    let f = write(&dir, "nut.datum", &NUT_RAIL.replace("AT", "10mm"));
    let (code, out) = run(&["assembly", &f]);
    assert!(
        out.contains("collision: 9 pair(s) clear, 0 colliding"),
        "{out}"
    );
    assert!(
        out.contains("FAIL: motion of rail #0 from 0.000mm to 130.000mm"),
        "{out}"
    );
    assert!(
        out.contains("FAIL: `base` / `sleeve` — `base` and `sleeve` collide at driver 5")
            && out.contains("`base` with its panel nut)"),
        "{out}"
    );
    assert_eq!(code, Some(1), "{out}");
}
