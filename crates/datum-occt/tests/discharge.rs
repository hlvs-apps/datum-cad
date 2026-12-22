//! End-to-end M2 discharge tests against the REAL OCCT kernel.
//!
//! The discharge engine itself ([`datum_core::discharge`]) is unit-tested in
//! `datum-core` with a scripted fake backend (no OCCT). These tests close the loop
//! with the actual b-rep kernel: compile a shipped `.datum` example, build the
//! geometry with [`OcctBackend`], MEASURE it, and assert the obligation
//! discharges to the expected lattice value with a sane measured value.
//!
//! Per the design doc's determinism caveat, every measured-value assertion uses a
//! TOLERANCE BAND, never bit-exact equality — OCCT geometry is not guaranteed
//! bit-reproducible across platforms.

use datum_core::discharge::{discharge, discharge_with, DischargeOptions, Status};
use datum_core::pipeline::{compile, compile_path};
use datum_occt::OcctBackend;
use std::path::PathBuf;

/// Compile a shipped example ENTRY (a single `.datum` FILE or a v2 module DIRECTORY)
/// through the module-aware pipeline and return its IR design. `gear_pair/` is a
/// multi-file module in v2, so we load by PATH (not `include_str!`).
fn design_of(name: &str) -> datum_core::ir::Design {
    let path = PathBuf::from(format!(
        "{}/../../examples/{}",
        env!("CARGO_MANIFEST_DIR"),
        name
    ));
    let result = compile_path(&path);
    assert!(
        result.accepted(),
        "front end rejected `{name}`: {:?}",
        result.diagnostics
    );
    result.design.expect("a compiled program yields an IR")
}

const SPACED_GEARS: &str = "spaced_gears.datum";
const GEAR_PAIR: &str = "gear_pair";
const INTERFERENCE_DEMO: &str = "interference_demo.datum";

#[test]
fn passing_clearance_obligation_discharges_to_pass_with_measured_value() {
    // spaced_gears: REAL involute gears (tip radii 19mm + 33mm) placed at an explicit
    // 56mm centre distance — 8mm beyond the nominal 48mm meshing distance — so their
    // tips clear with ~4.5mm of surface clearance, satisfying >= 0.2mm. Must PASS,
    // with a comfortably-positive measured value (tolerance band — never bit-exact).
    let design = design_of(SPACED_GEARS);
    let mut backend = OcctBackend::new();
    let report = discharge(&design, &mut backend);

    assert_eq!(report.results.len(), 1, "one clearance obligation");
    let r = &report.results[0];
    assert_eq!(
        r.status,
        Status::Pass,
        "spaced gears must pass: {}",
        r.detail
    );
    let measured = r.measured.expect("a measured clearance");
    assert!(
        measured > 3.0 && measured < 6.0,
        "expected ~4.5mm clearance (56mm centre distance, tips at 52mm), got {measured}"
    );
    assert!(report.is_all_pass());
    assert!(!report.has_hard_failure());
}

#[test]
fn real_gear_pair_meshes_without_interference() {
    // gear_pair now uses REAL involute teeth (Milestone 8). Meshed at the true centre
    // distance the conjugate flanks CONTACT along the line of action but do NOT
    // interpenetrate, so the deferred obligation `interference(g1, g2) <= 0` measures
    // ~0mm³ against the real toothed geometry => PASS. (The discretized involute
    // polygon leaves only kernel-float noise, far below any real interference.)
    let design = design_of(GEAR_PAIR);
    let mut backend = OcctBackend::new();
    let report = discharge(&design, &mut backend);

    let r = &report.results[0];
    assert_eq!(
        r.status,
        Status::Pass,
        "real meshing involute teeth must not interfere, got {}",
        r.detail
    );
    let measured = r.measured.expect("a measured interference volume");
    assert!(
        measured.abs() < 1.0,
        "meshing-teeth interference should be ~0mm³, got {measured}"
    );
    assert!(!report.has_hard_failure());
}

#[test]
fn an_even_tooth_count_pair_meshes_after_phasing() {
    // The gear-mesh placement phase-rotates the driven gear so a tooth seats into the
    // mate's GAP. Before phasing, an EVEN mated tooth count rammed teeth head-on
    // (~100mm³ interference — a false FAIL on a valid design); now ANY valid pair
    // meshes (interference ~0). Discharged against the real OCCT kernel.
    let src = r#"
        struct GearMesh { module: Length, pa: Angle, teeth: Count }
        fn gear(teeth: Count) -> Solid {
            let axis: Axis = datum_z();
            let body = bore_hole(spur_gear(2.0mm, teeth, 20deg, 6.0mm), 8.0mm, axis);
            provide(body.axis, GearMesh { module: 2.0mm, pa: 20deg, teeth: teeth });
            return body;
        }
        fn pair() -> Part {
            let g1 = gear(20);
            let g2 = gear(20);
            connect(mesh(g1), mesh(g2));
            obligation(interference(g1, g2) <= 0.0, fdm);
            return assembly(g1, g2);
        }
        fn main() { process fdm; emit pair(); }
    "#;
    let result = compile(src);
    assert!(
        result.accepted(),
        "even pair compiles: {:?}",
        result.diagnostics
    );
    let design = result.design.expect("a compiled program yields an IR");
    let mut backend = OcctBackend::new();
    let report = discharge(&design, &mut backend);
    let r = &report.results[0];
    assert_eq!(
        r.status,
        Status::Pass,
        "an even (20,20) pair must mesh after phasing, got: {}",
        r.detail
    );
    let measured = r.measured.expect("a measured interference volume");
    assert!(
        measured.abs() < 1.0,
        "phased even pair interference ~0, got {measured}"
    );
}

#[test]
fn interference_obligation_is_caught_against_built_geometry() {
    // interference_demo: oversized blanks overlap at the mesh center distance =>
    // positive common volume => interference(g1,g2) <= 0 FAILS.
    let design = design_of(INTERFERENCE_DEMO);
    let mut backend = OcctBackend::new();
    let report = discharge(&design, &mut backend);

    let r = &report.results[0];
    assert_eq!(
        r.status,
        Status::Fail,
        "overlapping blanks must fail no-interference: {}",
        r.detail
    );
    let measured = r.measured.expect("a measured interference volume");
    assert!(
        measured > 1.0,
        "overlapping solids must have a positive common volume, got {measured}"
    );
    assert!(report.has_hard_failure());
}

#[test]
fn discharge_is_deterministic_within_a_tolerance_band() {
    // Two independent discharges of the same design must agree on the lattice
    // value and produce measured values within a tolerance band of each other —
    // NEVER asserted bit-exact (the determinism caveat).
    let design = design_of(SPACED_GEARS);

    let mut b1 = OcctBackend::new();
    let r1 = discharge(&design, &mut b1);
    let mut b2 = OcctBackend::new();
    let r2 = discharge(&design, &mut b2);

    assert_eq!(r1.results.len(), r2.results.len());
    let m1 = r1.results[0].measured.expect("measured 1");
    let m2 = r2.results[0].measured.expect("measured 2");
    assert_eq!(r1.results[0].status, r2.results[0].status);
    assert!(
        (m1 - m2).abs() < 1e-6,
        "two runs should agree within a band, got {m1} and {m2}"
    );
}

/// B14: compile an inline source (asserting it is accepted).
fn design_of_src(src: &str) -> datum_core::ir::Design {
    let result = compile(src);
    assert!(
        result.accepted(),
        "front end rejected: {:?}",
        result.diagnostics
    );
    result.design.expect("a compiled program yields an IR")
}

#[test]
fn volume_mass_and_weight_are_measured_on_the_exact_kernel_volume() {
    // A 10 × 20 × 30 mm PLA box (6000 mm³), a Ø10 × 20 mm cylinder bored out of a
    // 30 × 30 × 20 mm PETG block (18000 − 500π mm³), assembled. PLA 1.24 g/cm³,
    // PETG 1.27 g/cm³; g₀ = 9806.65 mm/s².
    let d = design_of_src(
        "fn main() {
            process fdm { infill: 1.0 };
            let a = box(10mm, 20mm, 30mm);
            a.material = pla;
            let b = cut(box(30mm, 30mm, 20mm), move(cylinder(10mm, 20mm, datum_z()), 15mm, 15mm, 0mm));
            b.material = petg;
            let pair = assembly(a, b);
            let hold = 26N;
            obligation(volume(a) >= 5999 * 1mm * 1mm * 1mm, fdm);
            obligation(mass(a) <= hold / standard_gravity(), fdm);
            obligation(weight(b) <= hold, fdm);
            obligation(2 * weight(pair) <= hold, fdm);
            emit pair;
        }",
    );
    let report = discharge(&d, &mut OcctBackend::new());
    let r = &report.results;
    assert_eq!(r.len(), 4);
    assert!(report.is_all_pass(), "{report:?}");
    let rel = |got: f64, want: f64| (got - want).abs() <= 1e-6 * want;
    let va = 6000.0;
    let vb = 18000.0 - 500.0 * std::f64::consts::PI;
    assert!(rel(r[0].measured.unwrap(), va), "{:?}", r[0]);
    let ma = va * 1.24e-9;
    assert!(rel(r[1].measured.unwrap(), ma), "{:?}", r[1]);
    assert!(
        r[1].detail.contains("measured mass 7.44g"),
        "{}",
        r[1].detail
    );
    let g = datum_core::units::STANDARD_GRAVITY;
    assert!(rel(r[2].measured.unwrap(), vb * 1.27e-9 * g), "{:?}", r[2]);
    // The assembly: Σ ρᵢ Vᵢ g over its members; `2 · weight <= 26N` is `weight <= 13N`.
    assert!(
        rel(r[3].measured.unwrap(), (ma + vb * 1.27e-9) * g),
        "{:?}",
        r[3]
    );
    assert_eq!(r[3].threshold, Some(13.0));
    // Deterministic: a second run reads the same numbers.
    let again = discharge(&d, &mut OcctBackend::new());
    let m: Vec<Option<f64>> = again.results.iter().map(|x| x.measured).collect();
    assert_eq!(m, r.iter().map(|x| x.measured).collect::<Vec<_>>());
}

// Value: protects=a volume, mass or weight obligation on an import with an open surface is INDETERMINATE; fails_when=the flux through a sheet or an open mesh, which changes with the point it is taken about, decides the obligation (8000 mm^3 and a sheet read 10998 or 12712: `>= 9000` passed); why_new=the test above measures solids; seam=none; no_claim=`volume` itself, which still returns that number.
#[test]
fn a_volume_obligation_on_an_open_surface_is_not_decided() {
    let verdict = |file: &str, at_least: &str| {
        let dir = tempfile::tempdir().expect("tempdir");
        std::fs::create_dir(dir.path().join(".git")).expect("mkdir");
        let from = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join(file);
        std::fs::copy(from, dir.path().join("part.step")).expect("copy");
        let main = dir.path().join("main.datum");
        let src = format!(
            "import_geometry part \"part.step\";
            fn main() {{
                process fdm {{ infill: 1.0 }};
                obligation(volume(part) >= {at_least}, fdm);
                emit part;
            }}"
        );
        std::fs::write(&main, src).expect("write");
        let d = compile_path(&main).design.expect("design");
        discharge(&d, &mut OcctBackend::new()).results.remove(0)
    };
    let sheet = verdict("tests/fixtures/solid_and_sheet.step", "9mm * 10mm * 100mm");
    assert_eq!(sheet.status, Status::Indeterminate, "{sheet:?}");
    assert!(sheet.detail.contains("open surface"), "{sheet:?}");
    let solid = verdict(
        "tests/fixtures/periodic_bspline_cylinder.step",
        "600mm * 1mm * 1mm",
    );
    assert_eq!(solid.status, Status::Pass, "{solid:?}");
}

// Value: protects=the volume of a part whose solids overlap is what they hold together, and that of
// solids which only touch, or whose boxes alone meet, stays their sum; fails_when=the solids are
// added up (two 10 mm boxes that overlap by half read 2000 mm^3 and `>= 1900` passed), a contact
// counts as an overlap, or the members of a union inside a part or an assembly are not looked at;
// why_new=no other test measures a part whose solids share material; seam=GeometryBackend::
// volume_overlaps, counted_once; no_claim=imports and meshes (below)
#[test]
fn the_volume_of_a_part_counts_what_its_solids_share_once() {
    let cube = "box(10mm, 10mm, 10mm)";
    let hollow = format!("cut(box(20mm, 20mm, 20mm), move({cube}, 5mm, 5mm, 5mm))");
    let cylinder = "cylinder(20mm, 10mm, datum_z())";
    let tall = std::f64::consts::PI * 1000.0;
    let cases = [
        (
            format!("union({cube}, move({cube}, 5mm, 0mm, 0mm))"),
            1500.0,
        ),
        (format!("fuse({cube}, move({cube}, 5mm, 0mm, 0mm))"), 1500.0),
        // A face, an edge, a corner, a part of a face, a line along two cylinders.
        (
            format!("union({cube}, move({cube}, 10mm, 0mm, 0mm))"),
            2000.0,
        ),
        (
            format!("union({cube}, move({cube}, 10mm, 10mm, 0mm))"),
            2000.0,
        ),
        (
            format!("union({cube}, move({cube}, 10mm, 10mm, 10mm))"),
            2000.0,
        ),
        (
            format!("union({cube}, move({cube}, 10mm, 3mm, 4mm))"),
            2000.0,
        ),
        (
            format!("union({cylinder}, move({cylinder}, 20mm, 0mm, 0mm))"),
            2.0 * tall,
        ),
        // Only their boxes meet.
        (
            format!("union({cylinder}, move({cylinder}, 15mm, 15mm, 0mm))"),
            2.0 * tall,
        ),
        // One inside the other, in the hollow of the other, filling that hollow.
        (
            format!("union({cube}, move(box(4mm, 4mm, 4mm), 3mm, 3mm, 3mm))"),
            1000.0,
        ),
        (
            format!("union({hollow}, move(box(4mm, 4mm, 4mm), 8mm, 8mm, 8mm))"),
            7064.0,
        ),
        (
            format!("union({hollow}, move({cube}, 5mm, 5mm, 5mm))"),
            8000.0,
        ),
        // Twice in one place: two solids, and one named twice.
        (format!("union({cube}, {cube})"), 1000.0),
        ("union(b, b)".to_string(), 1000.0),
        // A ring: every solid overlaps two others, no three meet.
        (
            "union(box(50mm, 10mm, 10mm), box(10mm, 50mm, 10mm), \
             move(box(50mm, 10mm, 10mm), 0mm, 40mm, 0mm), \
             move(box(10mm, 50mm, 10mm), 40mm, 0mm, 0mm))"
                .to_string(),
            16000.0,
        ),
        // Below a move, below another union, in an assembly, in a pattern.
        (
            format!("move(union({cube}, move({cube}, 5mm, 0mm, 0mm)), 7mm, 0mm, 0mm)"),
            1500.0,
        ),
        (
            format!(
                "union(union({cube}, move({cube}, 5mm, 0mm, 0mm)), move({cube}, 40mm, 0mm, 0mm))"
            ),
            2500.0,
        ),
        (
            format!("assembly(union(b, move({cube}, 5mm, 0mm, 0mm)), move({cube}, 2mm, 0mm, 0mm))"),
            2500.0,
        ),
        (format!("assembly(b, move({cube}, 5mm, 0mm, 0mm))"), 2000.0),
        (format!("linear_pattern({cube}, 5, 5mm, datum_z())"), 3000.0),
    ];
    let mut src = format!(
        "fn main() {{ process fdm {{ infill: 1.0 }}; let mm3 = 1mm * 1mm * 1mm; let b = {cube};\n"
    );
    for (i, (part, volume)) in cases.iter().enumerate() {
        src += &format!(
            "let p{i} = {part};
             obligation(volume(p{i}) == {volume} * mm3, fdm);
             obligation(volume(p{i}) >= {} * mm3, fdm);
             obligation(volume(p{i}) <= {} * mm3, fdm);\n",
            volume * 1.00001,
            volume * 0.99999,
        );
    }
    src += "emit b; }";
    let report = discharge(&design_of_src(&src), &mut OcctBackend::new());
    assert_eq!(report.results.len(), 3 * cases.len());
    for (r, (part, volume)) in report.results.chunks(3).zip(&cases) {
        let status = [r[0].status, r[1].status, r[2].status];
        let want = [Status::Pass, Status::Fail, Status::Fail];
        assert_eq!(status, want, "{part} holds {volume}: {}", r[0].detail);
    }
}

/// Blanks that connectors can set apart, and `body` with obligations on them.
fn gears(body: &str) -> datum_core::ir::Design {
    design_of_src(&format!(
        "struct GearMesh {{ module: Length, pa: Angle, teeth: Count }}
        fn gear(teeth: Count) -> Solid {{
            let blank = cylinder(2mm * teeth, 6mm, datum_z());
            provide(blank.axis, GearMesh {{ module: 2mm, pa: 20deg, teeth: teeth }});
            return blank;
        }}
        fn main() {{
            process fdm {{ infill: 1.0 }};
            let mm3 = 1mm * 1mm * 1mm;
            {body}
        }}"
    ))
}

// Value: protects=two parts written alike are measured once only where nothing moves their members;
// fails_when=a part whose members a connector sets apart lends its volume to its twin, whose
// members lie in one another (18114 mm^3 read 23562: `>= 23000` passed); why_new=identical parts
// were told by how they are written alone; seam=geom::part_measurement_digests; no_claim=how often
// identical parts are measured
#[test]
fn a_part_with_moved_members_does_not_lend_its_volume_to_its_twin() {
    let d = gears(
        "let g1 = gear(17);
        let g2 = gear(31);
        connect(mesh(g1), mesh(g2), 60mm);
        let h1 = gear(17);
        let h2 = gear(31);
        let welded = fuse(g1, g2);
        let welded_twin = fuse(h1, h2);
        let kept = move(union(g1, g2), 0mm, 0mm, 50mm);
        let kept_twin = move(union(h1, h2), 0mm, 0mm, 100mm);
        obligation(volume(welded) >= 23000 * mm3, fdm);
        obligation(volume(welded_twin) >= 23000 * mm3, fdm);
        obligation(volume(kept) >= 23000 * mm3, fdm);
        obligation(volume(kept_twin) >= 23000 * mm3, fdm);
        emit assembly(g1, g2, kept, kept_twin);",
    );
    let r = discharge(&d, &mut OcctBackend::new()).results;
    let status: Vec<Status> = r.iter().map(|r| r.status).collect();
    use Status::{Fail, Pass};
    assert_eq!(status, [Pass, Fail, Pass, Fail], "{r:#?}");
}

// Value: protects=a union of parts that connectors place is measured where the emitted deliverables
// place them; fails_when=it is measured with its members as built, all in one place (two blanks of
// 5448 mm^3 read as one: `<= 6000` passed), or one of two deliverables that place them differently
// answers for both; why_new=in every other test the members stand where they were built;
// seam=measure_between_leaves; no_claim=joints with several poses
#[test]
fn a_union_of_placed_parts_is_measured_where_they_are_placed() {
    let d = gears(
        "let g1 = gear(17);
        let g2 = gear(31);
        let g3 = gear(17);
        connect(mesh(g1), mesh(g2), 60mm);
        connect(mesh(g2), mesh(g3), 60mm);
        let outer = union(g1, g3);
        obligation(volume(outer) <= 6000 * mm3, fdm);
        obligation(volume(outer) >= 5000 * mm3, fdm);
        obligation(volume(outer) <= 11000 * mm3, fdm);
        let apart = assembly(g1, g2, g3);
        let as_built = assembly(g1, g3);
        emit apart;
        emit as_built;",
    );
    let emitted: Vec<_> = d.manufacturing.assemblies.iter().copied().collect();
    assert_eq!(emitted.len(), 2);
    let status = |roots: &[datum_core::ir::ShapeId]| {
        let opts = DischargeOptions {
            roots: roots.to_vec(),
            ..DischargeOptions::default()
        };
        let r = discharge_with(&d, &mut OcctBackend::new(), &opts).results;
        r.iter().map(|r| r.status).collect::<Vec<_>>()
    };
    use Status::{Fail, Indeterminate, Pass};
    assert_eq!(status(&emitted[..1]), [Fail, Pass, Pass]);
    assert_eq!(status(&emitted[1..]), [Pass, Pass, Pass]);
    assert_eq!(status(&emitted), [Indeterminate, Pass, Pass]);
}

/// `volume(part) >= 1` of the file `write` makes in a folder of its own.
fn volume_of_import(
    file: &str,
    write: impl FnOnce(&mut OcctBackend, &std::path::Path),
) -> datum_core::discharge::ObligationResult {
    let dir = tempfile::tempdir().expect("tempdir");
    std::fs::create_dir(dir.path().join(".git")).expect("mkdir");
    write(&mut OcctBackend::new(), &dir.path().join(file));
    let main = dir.path().join("main.datum");
    let src = format!(
        "import_geometry part \"{file}\";
        fn main() {{
            process fdm {{ infill: 1.0 }};
            obligation(volume(part) >= 1mm * 1mm * 1mm, fdm);
            emit part;
        }}"
    );
    std::fs::write(&main, src).expect("write");
    let d = compile_path(&main).design.expect("design");
    discharge(&d, &mut OcctBackend::new()).results.remove(0)
}

// Value: protects=the volume of an import whose bodies overlap is what they hold together, whether
// they are solids (STEP) or closed surfaces of one mesh (STL); fails_when=the bodies are added up
// (2000 mm^3), or a mesh passes for one body because its faces lie outside every solid;
// why_new=the parts above are built, and `interference` takes a mesh for one body; seam=
// add_mesh_pieces; no_claim=which meshes are refused (common_volume_overlap.rs)
#[test]
fn the_volume_of_an_import_counts_what_its_bodies_share_once() {
    use datum_core::geom::GeometryBackend;
    let two = |b: &mut OcctBackend, dx: f64| {
        let left = b.box3(10.0, 10.0, 10.0).expect("box");
        let right = b.translate(left, dx, 1.0, 1.0).expect("move");
        b.compound(&[left, right]).expect("compound")
    };
    for (dx, volume) in [(5.0, 1595.0), (20.0, 2000.0), (10.0, 2000.0)] {
        let step = volume_of_import("part.step", |b, path| {
            let h = two(b, dx);
            b.write_step(h, path).expect("write");
        });
        let stl = volume_of_import("part.stl", |b, path| {
            let h = two(b, dx);
            b.write_stl(h, path, 0.1).expect("write");
        });
        for r in [step, stl] {
            assert_eq!(r.status, Status::Pass, "{r:?}");
            let measured = r.measured.expect("measured");
            assert!((measured - volume).abs() < 1e-3, "{dx}: {r:?}");
            assert_eq!(r.detail.contains("overlapping pair"), dx == 5.0, "{r:?}");
        }
    }
}

/// A body wholly INSIDE another has NO clearance: the `clearance` obligation measures the
/// kernel SEPARATION (0 for nested solids), never the boundary gap (here 4 mm — a pin
/// buried in a block's material would otherwise PASS `clearance >= 1mm`). The control,
/// the same pin 2 mm above the block, measures its 2 mm.
#[test]
fn a_pin_buried_in_a_block_has_no_clearance() {
    let src = |z: &str| {
        format!(
            "fn main() {{
                process fdm;
                let block = cut(box(40mm, 40mm, 20mm), move(cylinder(6mm, 30mm, datum_z()), 30mm, 30mm, -5mm));
                block.material = pla;
                let pin = move(cylinder(4mm, 8mm, datum_z()), 10mm, 10mm, {z});
                pin.material = pla;
                obligation(clearance(block, pin) >= 1mm, fdm);
                emit assembly(block, pin);
            }}"
        )
    };
    let report = discharge(&design_of_src(&src("6mm")), &mut OcctBackend::new());
    let r = &report.results[0];
    assert_eq!(r.status, Status::Fail, "{}", r.detail);
    assert_eq!(r.measured, Some(0.0), "{}", r.detail);
    let report = discharge(&design_of_src(&src("22mm")), &mut OcctBackend::new());
    let r = &report.results[0];
    assert_eq!(r.status, Status::Pass, "{}", r.detail);
    let m = r.measured.expect("measured");
    assert!((m - 2.0).abs() < 1e-6, "2 mm above the block: {m}");
}
