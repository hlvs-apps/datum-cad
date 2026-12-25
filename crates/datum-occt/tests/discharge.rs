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
// volume_overlaps, counted_twice; no_claim=imports and meshes (below)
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
             obligation(volume(p{i}) <= {} * mm3, fdm);
             emit p{i};\n",
            volume * 1.00001,
            volume * 0.99999,
        );
    }
    src += "}";
    let d = compile(&src);
    let opts = DischargeOptions::on_emitted(d.emits.iter().filter_map(|e| e.shape).collect());
    let design = d.design.as_ref().expect("design");
    let report = discharge_with(design, &mut OcctBackend::new(), &opts);
    assert_eq!(report.results.len(), 3 * cases.len());
    for (r, (part, volume)) in report.results.chunks(3).zip(&cases) {
        let status = [r[0].status, r[1].status, r[2].status];
        let want = [Status::Pass, Status::Fail, Status::Fail];
        assert_eq!(status, want, "{part} holds {volume}: {}", r[0].detail);
    }
}

/// Blanks that connectors can set apart, and `body` with obligations on them.
fn gears(body: &str) -> datum_core::pipeline::CompileResult {
    let result = compile(&format!(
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
    ));
    assert!(result.accepted(), "{body}: {:?}", result.diagnostics);
    result
}

/// The obligations of `d`, measured with all that it emits.
fn verdicts(d: &datum_core::pipeline::CompileResult) -> Vec<Status> {
    let opts = DischargeOptions {
        roots: d.emits.iter().filter_map(|e| e.shape).collect(),
        ..DischargeOptions::default()
    };
    let design = d.design.as_ref().expect("design");
    let report = discharge_with(design, &mut OcctBackend::new(), &opts);
    report.results.iter().map(|r| r.status).collect()
}

// Value: protects=two parts written alike are measured once only where nothing moves their members;
// fails_when=a part whose members a connector sets apart lends its volume to its twin, whose
// members lie in one another (18114 mm^3 read 23562: `>= 23000` passed); why_new=identical parts
// were told by how they are written alone; seam=same_geometry; no_claim=how often identical parts
// are measured (datum-core discharge.rs)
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
        emit assembly(g1, g2, kept, kept_twin);
        emit welded;
        emit welded_twin;",
    );
    use Status::{Fail, Pass};
    assert_eq!(verdicts(&d), [Pass, Fail, Pass, Fail]);
}

// Value: protects=the members of a union are measured where the deliverables that hold all of them
// put them, whatever else is emitted and in which order; fails_when=they are measured as built, all in
// one place (two blanks of 5448 mm^3 read as one: `<= 6000` passed), a part or a sub-assembly that
// holds only some of them says where they stand (the others as built: an arrangement that is nowhere),
// a union below a `move` is measured by its own solve and not as it is emitted, or one of two
// deliverables that place them differently answers for both; why_new=in every other test the members
// stand where they were built; seam=VolumeMemo::arrangements; no_claim=joints with several poses
#[test]
fn a_union_of_placed_parts_is_measured_where_they_are_placed() {
    use Status::{Fail, Indeterminate, Pass};
    let (one, two, open) = (
        [Pass, Fail, Pass],
        [Fail, Pass, Pass],
        [Indeterminate, Indeterminate, Pass],
    );
    let train = "let g1 = gear(17); let g2 = gear(31); let g3 = gear(17);
        connect(mesh(g1), mesh(g2), 60mm);
        connect(mesh(g2), mesh(g3), 60mm);
        let u = union(g1, g3);";
    // The blanks g2 and g3 come to stand in one place.
    let folded = "let g1 = gear(31); let g2 = gear(17);
        let blank = move(cylinder(34mm, 6mm, datum_z()), -60mm, 0mm, 0mm);
        provide(blank.axis, GearMesh { module: 2mm, pa: 20deg, teeth: 17 });
        let g3 = blank;
        connect(mesh(g1), mesh(g2), 60mm);
        connect(mesh(g2), mesh(g3), 60mm);
        let u = union(g2, g3);";
    let machine = "let m = assembly(g1, g2, g3);";
    for (parts, rest, want) in [
        (train, format!("{machine} emit m;"), two),
        (train, format!("{machine} emit g1; emit g3; emit m;"), two),
        (train, format!("{machine} emit m; emit g1; emit g3;"), two),
        (folded, format!("{machine} emit m;"), one),
        (folded, format!("{machine} emit g2; emit m;"), one),
        (folded, format!("{machine} emit m; emit g2;"), one),
        // Only the machine holds both.
        (
            train,
            format!("{machine} let s = assembly(g1, g2); emit m; emit s;"),
            two,
        ),
        (
            train,
            format!("let s = assembly(g1, g2); {machine} emit s; emit m;"),
            two,
        ),
        // Nothing holds both: as the union places them.
        (train, "emit assembly(g1, g2); emit g3;".to_string(), one),
        // Below a `move` no connector places them.
        (train, "emit move(u, 0mm, 0mm, 9mm);".to_string(), one),
        (
            folded,
            "emit move(union(g1, g2, g3), 0mm, 0mm, 9mm);".to_string(),
            two,
        ),
        // Two deliverables that place them differently, in either order.
        (
            train,
            format!("{machine} let s = assembly(g1, g3); emit m; emit s;"),
            open,
        ),
        (
            train,
            format!("{machine} let s = assembly(g1, g3); emit s; emit m;"),
            open,
        ),
    ] {
        let d = gears(&format!(
            "{parts}
            obligation(volume(u) <= 6000 * mm3, fdm);
            obligation(volume(u) >= 10000 * mm3, fdm);
            obligation(volume(u) >= 5000 * mm3, fdm);
            {rest}"
        ));
        assert_eq!(verdicts(&d), want, "{rest}");
    }
    // A blank in the machine and a boss in no deliverable: nobody emits a union of the two.
    let d = gears(
        "let g1 = gear(17); let g2 = gear(31);
        connect(mesh(g1), mesh(g2), 60mm);
        let u = union(g2, cylinder(50mm, 6mm, datum_z()));
        obligation(volume(u) >= 20000 * mm3, fdm);
        emit assembly(g1, g2);",
    );
    assert_eq!(verdicts(&d), [Indeterminate]);
    // The report names the overlap where it stands, not where the two were built.
    let design = gears(&format!(
        "{folded} {} obligation(volume(u) <= 6000 * mm3, fdm); emit m;",
        "let m = assembly(g1, g2, g3);"
    ))
    .design
    .expect("design");
    let opts = DischargeOptions {
        roots: vec![datum_core::ir::ShapeId(design.shapes.len() - 1)],
        ..DischargeOptions::default()
    };
    let r = &discharge_with(&design, &mut OcctBackend::new(), &opts).results[0];
    assert!(r.detail.contains("mm³ at (60, 0, 3)"), "{}", r.detail);
}

// Value: protects=a part that is measured as it is lowered by itself is so measured only when the
// deliverable that holds it is lowered alike; fails_when=the connectors of one deliverable set the
// members of a union inside the part apart (its volume reads twice), which stand in one place in the
// other one; why_new=above the union itself is asked about; seam=VolumeMemo::settled;
// no_claim=measuring it as that deliverable holds it
#[test]
fn a_part_that_a_deliverable_builds_differently_is_not_decided() {
    let measured = |rest: &str| {
        verdicts(&gears(&format!(
            "let g1 = gear(17); let g2 = gear(17);
            connect(mesh(g1), mesh(g2), 60mm);
            let kept = move(union(g1, g2), 0mm, 0mm, 50mm);
            obligation(volume(kept) >= 10000 * mm3, fdm);
            {rest}"
        )))
    };
    let plate = "let first = assembly(kept, box(1mm, 1mm, 1mm));";
    assert_eq!(measured(&format!("{plate} emit first;")), [Status::Fail]);
    assert_eq!(
        measured(&format!(
            "{plate} let last = assembly(g1, g2); emit first; emit last;"
        )),
        [Status::Indeterminate]
    );
}

// Value: protects=how close the volume of many overlapping solids is told: a frame whose bars overlap
// at three corners is exact, and a row of cubes holds at least one of them and at most what each adds
// to the one before; fails_when=three pairs always leave a place of three open (30800 was not decided
// for 30314 mm^3), or closely spaced solids go down to nothing (`>= 900` of 1300 mm^3 was no longer
// decided); why_new=the cases above overlap two by two; seam=SolidOverlap::within and ::of,
// counted_twice; no_claim=an exact volume where three share a place
#[test]
fn the_volume_of_many_overlapping_solids_is_told_closely() {
    use Status::{Indeterminate, Pass};
    let d = gears(
        "let bar = box(141.42mm, 10mm, 10mm);
        let frame = union(box(100mm, 10mm, 10mm), box(10mm, 100mm, 10mm),
                          move(rotate(bar, 0.0, 0.0, 1.0, 135deg), 100mm, 0mm, 0mm));
        obligation(volume(frame) <= 30320 * mm3, fdm);
        obligation(volume(frame) >= 30310 * mm3, fdm);
        let cube = box(10mm, 10mm, 10mm);
        let row = union(cube, move(cube, 1mm, 0mm, 0mm), move(cube, 2mm, 0mm, 0mm),
                        move(cube, 3mm, 0mm, 0mm));
        obligation(volume(row) >= 999 * mm3, fdm);
        obligation(volume(row) <= 1301 * mm3, fdm);
        obligation(volume(row) >= 1200 * mm3, fdm);
        let pattern = linear_pattern(cube, 4, 1mm, datum_z());
        obligation(volume(pattern) >= 999 * mm3, fdm);
        obligation(volume(pattern) <= 1301 * mm3, fdm);
        emit frame;
        emit row;
        emit pattern;",
    );
    assert_eq!(
        verdicts(&d),
        [Pass, Pass, Pass, Pass, Indeterminate, Pass, Pass]
    );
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

// Value: protects=no volume is decided wrongly where the kernel loses the line in which two solids
// cross: not where it returns nothing, a part, too much or a negative volume, nor where the place
// is small beside the parts, lies askew, or is between two meshes; fails_when=a common is held against
// less than all of its surface (rings of 16 mm on brackets of 80 mm: `volume >= 4500` passed at
// 4710 mm^3, 4398 are there), its volume is believed because its faces fit (two tubes: -115.8 mm^3
// read 0), or flat faces are left out (an STL and its copy counted twice), and a right common is
// refused for a worse one (two cones); why_new=the pairs of common_volume_overlap.rs are small,
// upright and lose all they share; seam=Overlap in solid_common; no_claim=that such a volume can be
// measured (most are INDETERMINATE), `interference` and `clearance` of such solids
#[test]
fn what_the_kernel_loses_decides_no_volume_wrongly() {
    use Status::{Fail, Pass};
    let parts = "
        fn tube(d: Length, inner: Length, r: Length) -> Solid {
            return cut(revolve(circle_profile(d), 360deg, r), revolve(circle_profile(inner), 360deg, r));
        }
        fn bored() -> Solid {
            return move(cut(cone(8mm, 4.8mm, 20mm, datum_z()),
                            move(cylinder(3.2mm, 22mm, datum_z()), 0mm, 0mm, -1mm)), 0mm, 0mm, -10mm);
        }
        fn cup() -> Solid {
            return move(cut(cylinder(6mm, 6mm, datum_z()),
                            move(cylinder(3mm, 6mm, datum_z()), 0mm, 0mm, 3mm)), 0mm, 0mm, -3mm);
        }
        fn frustum() -> Solid { return move(cone(6mm, 3mm, 6mm, datum_z()), 0mm, 0mm, -3mm); }
        fn bracket(y: Length, back: Length) -> Solid {
            return fuse(revolve(circle_profile(6mm), 360deg, 8mm),
                        move(box(80mm, 2mm, 2mm), 8mm, y - 1mm, -1mm),
                        move(box(2mm, 80mm, 2mm), 86mm - back, y - 79mm, -1mm),
                        move(box(2mm, 2mm, 80mm), 86mm - back, y - 79mm, -1mm));
        }
        fn arm(body: Solid, y: Length, x: Length) -> Solid {
            return fuse(body, move(box(x, 2mm, 2mm), 0mm, y, -1mm),
                        move(box(2mm, 100mm, 2mm), x - 2mm, y - 98mm, -1mm),
                        move(box(2mm, 2mm, 100mm), x - 2mm, y - 98mm, -1mm));
        }
        fn askew(body: Solid) -> Solid { return rotate(body, 1.0, 1.0, 0.0, 45deg); }";
    // The name, the two solids, what they share and what they hold together (mm^3): integrated over
    // 4 to 8 million points of the shapes' own equations.
    let cases = [
        (
            "tubes",
            "tube(2mm, 1.6mm, 20mm)",
            "move(rotate(a, 1.0, 0.0, 0.0, 1deg), 0.1mm, 0mm, 0.6mm)",
            19.84,
            264.4,
        ),
        (
            "hollow balls",
            "cut(sphere(20mm), sphere(12mm))",
            "move(rotate(a, 0.0, 0.0, 1.0, 0.003deg), 0mm, 0.002mm, 0mm)",
            3283.1,
            3284.9,
        ),
        (
            "bored cones",
            "bored()",
            "move(rotate(a, 1.0, 0.0, 0.0, -1deg), 0mm, 0.0065mm, 0mm)",
            478.44,
            513.46,
        ),
        (
            "rings on brackets",
            "bracket(0mm, 0mm)",
            "move(rotate(bracket(4mm, 4mm), 1.0, 0.0, 0.0, 1deg), 0mm, 0mm, 4mm)",
            311.64,
            4398.4,
        ),
        (
            "thin rings askew",
            "rotate(revolve(circle_profile(2mm), 360deg, 80mm), 1.0, 0.0, 0.0, 45deg)",
            "rotate(move(rotate(revolve(circle_profile(2mm), 360deg, 80mm),
                                1.0, 0.0, 0.0, 0.1deg), 0mm, 0mm, 1.2mm), 1.0, 0.0, 0.0, 45deg)",
            451.53,
            2706.7,
        ),
        (
            "taper pins askew",
            "askew(cone(2mm, 1mm, 100mm, datum_z()))",
            "askew(rotate(cone(2mm, 1mm, 100mm, datum_z()), 0.0, 1.0, 0.0, 0.02deg))",
            180.94,
            185.58,
        ),
        (
            "a ball on a post, on arms",
            "arm(sphere(8mm), -1mm, 100mm)",
            "arm(move(cylinder(10mm, 10mm, datum_z()), 0.1mm, 5mm, -5mm), 5mm, 90mm)",
            121.607,
            3224.36,
        ),
        (
            "cups",
            "rotate(cup(), -0.843266, -0.537173, -0.465493, 129.108626deg)",
            "rotate(move(rotate(cup(), 1.0, 0.0, 0.0, -0.154187deg),
                         -0.26659mm, 0.943372mm, -0.165926mm),
                    -0.843266, -0.537173, -0.465493, 129.108626deg)",
            101.378,
            195.503,
        ),
        (
            "cones",
            "rotate(frustum(), 0.059084, -0.870047, -2.847819, 97.751896deg)",
            "rotate(rotate(frustum(), 0.306141, 0.111137, -0.486958, -0.002364deg),
                    0.059084, -0.870047, -2.847819, 97.751896deg)",
            98.9585,
            98.962,
        ),
        // (The file: a frustum with 24 sides, 10 to 6 mm wide and 12 mm high.)
        (
            "a mesh and its copy",
            "part",
            "rotate(part, 0.0, 1.0, 0.0, 0.01deg)",
            608.66,
            608.83,
        ),
    ];
    let dir = tempfile::tempdir().expect("tempdir");
    std::fs::create_dir(dir.path().join(".git")).expect("mkdir");
    std::fs::write(dir.path().join("part.stl"), frustum_askew()).expect("write");
    let verdicts = |name: &str, a: &str, b: &str, shared: f64, together: f64| {
        let main = dir
            .path()
            .join(format!("{}.datum", name.replace([' ', ','], "_")));
        let import = if a == "part" {
            "import_geometry part \"part.stl\";"
        } else {
            ""
        };
        let (less, more) = (0.998, 1.002);
        let src = format!(
            "{import}
            {parts}
            fn main() {{
                process fdm {{ infill: 1.0 }};
                let mm3 = 1mm * 1mm * 1mm;
                let a = {a};
                let b = {b};
                let u = union(a, b);
                obligation(volume(u) >= {} * mm3, fdm);
                obligation(volume(u) <= {} * mm3, fdm);
                obligation(volume(u) >= {} * mm3, fdm);
                obligation(volume(u) <= {} * mm3, fdm);
                emit u;
            }}",
            together * more,
            together * less,
            together * less,
            together * more,
        );
        std::fs::write(&main, src).expect("write");
        let d = compile_path(&main);
        assert!(d.accepted(), "{name}: {:?}", d.diagnostics);
        let r = discharge(&d.design.expect("design"), &mut OcctBackend::new()).results;
        // Two that are false, two that are true.
        for (r, wrong) in r.iter().zip([Pass, Pass, Fail, Fail]) {
            assert_ne!(
                r.status, wrong,
                "{name} share {shared}, hold {together}: {r:?}"
            );
        }
        r.iter().map(|r| r.status).collect::<Vec<_>>()
    };
    std::thread::scope(|s| {
        let verdicts = &verdicts;
        for (name, a, b, shared, together) in cases {
            s.spawn(move || {
                let seen = verdicts(name, a, b, shared, together);
                // The kernel gets these right, and what it measures stays decided.
                if name == "cones" {
                    assert_eq!(seen, [Fail, Fail, Pass, Pass], "{name}");
                }
            });
        }
    });
}

// Value: protects=round parts a small gap away from others stay decided: their clearance, that they do
// not interfere, and their volume; fails_when=the second measurement of a volume lays the bulge of a
// steep triangle across the gap and is taken at its word (a pin 0.2 mm from a wall had a clearance
// of 0 mm), or is too coarse to say anything and the volume is not told (two rings above each
// other); why_new=every other gap is between flat faces or wide; seam=none; no_claim=gaps the faces'
// own tolerances reach
#[test]
fn round_parts_beside_a_small_gap_stay_decided() {
    for (a, b, gap, sum) in [
        (
            "cylinder(20mm, 20mm, datum_z())",
            "cut(move(box(26mm, 26mm, 26mm), -13mm, -13mm, -3mm),
                 move(box(20.4mm, 20.4mm, 24mm), -10.2mm, -10.2mm, -0.2mm))",
            0.2,
            2000.0 * std::f64::consts::PI + 26f64.powi(3) - 20.4 * 20.4 * 23.2,
        ),
        (
            "rotate(cut(cylinder(30mm, 10mm, datum_z()), cylinder(18mm, 10mm, datum_z())),
                    1.0, 0.0, 0.0, 10deg)",
            "rotate(move(cut(cylinder(30mm, 10mm, datum_z()), cylinder(18mm, 10mm, datum_z())),
                         0mm, 0mm, 10.1mm), 1.0, 0.0, 0.0, 10deg)",
            0.1,
            2880.0 * std::f64::consts::PI,
        ),
    ] {
        let r = datum_core::pipeline::compile(&format!(
            "fn main() {{
                process fdm {{ infill: 1.0 }};
                let mm3 = 1mm * 1mm * 1mm;
                let a = {a};
                let b = {b};
                let u = union(a, b);
                obligation(clearance(a, b) >= {}mm, fdm);
                obligation(interference(a, b) <= 0.0, fdm);
                obligation(interference(u) <= 0.0, fdm);
                obligation(volume(u) >= {} * mm3, fdm);
                obligation(volume(u) <= {} * mm3, fdm);
                emit u;
            }}",
            0.9 * gap,
            0.9999 * sum,
            1.0001 * sum,
        ));
        assert!(r.accepted(), "{:?}", r.diagnostics);
        for r in discharge(&r.design.expect("design"), &mut OcctBackend::new()).results {
            assert_eq!(r.status, Status::Pass, "{r:?}");
        }
    }
}

/// An STL of a frustum with 24 sides, 10 to 6 mm wide and 12 mm high, its axis at 45 degrees.
fn frustum_askew() -> String {
    let at = |r: f64, k: usize, z: f64| {
        let turn = std::f64::consts::TAU * k as f64 / 24.0;
        let (x, y) = (r * turn.cos(), r * turn.sin());
        // Turned by 45 degrees about (1, 1, 0).
        let (c, s) = (0.5f64.sqrt(), 0.5);
        let along = (x + y) * 0.5 * (1.0 - c);
        [
            c * x + along + s * z,
            c * y + along - s * z,
            c * z + s * (y - x),
        ]
        .map(|v| v as f32)
    };
    let mut text = String::from("solid frustum\n");
    let mut facet = |corners: [[f32; 3]; 3]| {
        text += "facet normal 0 0 0\nouter loop\n";
        for [x, y, z] in corners {
            text += &format!("vertex {x} {y} {z}\n");
        }
        text += "endloop\nendfacet\n";
    };
    for k in 0..24 {
        let (a, b) = (at(5.0, k, 0.0), at(5.0, k + 1, 0.0));
        let (c, d) = (at(3.0, k + 1, 12.0), at(3.0, k, 12.0));
        facet([at(0.0, 0, 0.0), b, a]);
        facet([a, b, c]);
        facet([a, c, d]);
        facet([at(0.0, 0, 12.0), d, c]);
    }
    text + "endsolid frustum\n"
}

// Value: protects=the volume of an import whose bodies overlap is what they hold together, whether
// they are solids (STEP) or closed surfaces of one mesh (STL); fails_when=the bodies are added up
// (2000 mm^3), or a mesh passes for one body because its faces lie outside every solid;
// why_new=the parts above are built; seam=add_mesh_pieces; no_claim=which meshes are refused (common_volume_overlap.rs)
#[test]
fn the_volume_of_an_import_counts_what_its_bodies_share_once() {
    use datum_core::geom::GeometryBackend;
    let two = |b: &mut OcctBackend, [dx, side]: [f64; 2]| {
        let left = b.box3(10.0, 10.0, 10.0).expect("box");
        let right = b.translate(left, dx, side, side).expect("move");
        b.compound(&[left, right]).expect("compound")
    };
    // (Face to face, with the same triangles in the STL, last.)
    for (dx, volume) in [
        ([5.0, 1.0], 1595.0),
        ([20.0, 1.0], 2000.0),
        ([10.0, 1.0], 2000.0),
        ([10.0, 0.0], 2000.0),
    ] {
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
            assert!((measured - volume).abs() < 1e-3, "{dx:?}: {r:?}");
            assert_eq!(
                r.detail.contains("overlapping pair"),
                volume < 2000.0,
                "{r:?}"
            );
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

// Value: protects=a design whose obligations are all on springs is not verified either while a deliverable
// cannot be built; fails_when=nothing builds the other deliverables for them, and `verify` ends with 0;
// why_new=the unbuilt deliverables of the CLI tests stand beside obligations on geometry; seam=
// discharge_with; no_claim=the force
#[test]
fn a_deliverable_beside_a_spring_has_to_be_built() {
    let coil = include_str!("../../../examples/printed_coil_spring.datum");
    let end = coil.rfind('}').expect("a body");
    let hollow = "emit cut(box(1mm, 1mm, 1mm), box(9mm, 9mm, 9mm)); }";
    let d = datum_core::pipeline::compile(&format!("{}{hollow}", &coil[..end]));
    assert!(d.accepted(), "{:?}", d.diagnostics);
    let roots = d.emits.iter().filter_map(|e| e.shape).collect();
    let opts = DischargeOptions::on_emitted(roots);
    let report = discharge_with(
        d.design.as_ref().expect("design"),
        &mut OcctBackend::new(),
        &opts,
    );
    assert_eq!(
        (report.passed(), report.unbuilt.len()),
        (1, 1),
        "{report:?}"
    );
    assert_eq!(report.status(), Status::Indeterminate, "{report:?}");
}
