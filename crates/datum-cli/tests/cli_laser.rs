//! Exercise the real compiler, kernel and both fabrication writers together.
#![cfg(feature = "occt")]

use std::fs;
use std::path::Path;
use std::process::Command;

fn run(dir: &Path, args: &[&str], expected: i32) -> String {
    let output = Command::new(env!("CARGO_BIN_EXE_datum"))
        .current_dir(dir)
        .args(args)
        .output()
        .unwrap();
    let text = format!(
        "{}{}",
        String::from_utf8_lossy(&output.stdout),
        String::from_utf8_lossy(&output.stderr)
    );
    assert_eq!(output.status.code(), Some(expected), "{args:?}\n{text}");
    text
}

#[test]
fn mixed_processes_inherit_settings_and_export_local_cut_paths() {
    let dir = tempfile::tempdir().unwrap();
    let dir = dir.path();
    fs::write(
        dir.join("part.datum"),
        r#"
        fn main() {
            process laser_cut { kerf: 0.2mm };
            let settings = laser_cut { kerf: 0.4mm };
            require(settings.kerf > laser_cut.kerf);
            let plate = cut(box(20mm,10mm,3mm), move(cylinder(4mm,5mm,datum_z()),6mm,7mm,-1mm));
            plate.process = settings;
            let block = box(5mm,5mm,5mm);
            block.process = fdm;
            emit assembly(plate,block);
        }
    "#,
    )
    .unwrap();
    run(dir, &["export", "part.datum", "-o", "parts"], 0);
    let read = |file: &str| fs::read_to_string(dir.join(file)).unwrap();
    let svg = read("parts/plate.svg");
    for (attr, expected) in [("width", 20.4), ("height", 10.4)] {
        let marker = format!("{attr}=\"");
        let value: f64 = svg
            .split_once(&marker)
            .unwrap()
            .1
            .split_once("mm")
            .unwrap()
            .0
            .parse()
            .unwrap();
        assert!((value - expected).abs() < 1e-8, "{svg}");
    }
    assert_eq!(svg.matches("<path ").count(), 2);
    let dxf = read("parts/plate.dxf");
    assert!(svg.contains("data-kerf-mm=\"0.4\""));
    assert!(dxf.contains("applied kerf 0.4 mm"));
    let entities: Vec<_> = dxf.split("0\nLWPOLYLINE\n").collect();
    assert_eq!(entities.len(), 3);
    // Hole is first. A 4 mm hole cut by a 0.4 mm beam follows a 3.6 mm
    // circle through (4.2, 7) and (7.8, 7) in the unmirrored DXF frame.
    let groups: Vec<_> = entities[1].lines().collect();
    let xs: Vec<f64> = groups
        .as_chunks::<2>()
        .0
        .iter()
        .filter(|p| p[0] == "10")
        .map(|p| p[1].parse().unwrap())
        .collect();
    for x in [4.2, 7.8] {
        assert!(xs.iter().any(|v| (v - x).abs() < 1e-8), "{xs:?}");
    }
    assert!(dir.join("parts/block.stl").is_file());
    assert!(!dir.join("parts/block.svg").exists());
    run(dir, &["export", "part.datum", "-o", "parts"], 0);
    assert_eq!(read("parts/plate.dxf"), dxf);
}

#[test]
fn oriented_single_plate_build_matches_per_part_export() {
    let dir = tempfile::tempdir().unwrap();
    let dir = dir.path();
    fs::write(dir.join("part.datum"), "fn main() {process laser_cut; let plate=box(3mm,20mm,10mm); plate.print_up=(1,0,0); emit plate;}").unwrap();
    let log = run(dir, &["export", "part.datum", "-o", "out"], 0);
    let thickness: f64 = log
        .split_once("laser cut (")
        .unwrap()
        .1
        .split_once(" mm stock")
        .unwrap()
        .0
        .parse()
        .unwrap();
    assert!((thickness - 3.0).abs() < 1e-8);
    for extension in ["svg", "dxf"] {
        let file = format!("plate.{extension}");
        run(dir, &["build", "part.datum", "-o", &file], 0);
        assert_eq!(
            fs::read(dir.join(&file)).unwrap(),
            fs::read(dir.join("out").join(file)).unwrap()
        );
    }
}

#[test]
fn invalid_stock_and_lost_features_refuse_the_whole_transaction() {
    let dir = tempfile::tempdir().unwrap();
    let dir = dir.path();
    fs::create_dir(dir.join("out")).unwrap();
    fs::write(dir.join("out/base.svg"), "previous").unwrap();
    for tool in [
        "move(box(2mm,2mm,1mm),3mm,3mm,1mm)", // enclosed cavity
        "move(cylinder(4mm,3mm,datum_z()),5mm,5mm,1mm)", // blind pocket
        "move(cylinder(0.1mm,5mm,datum_z()),5mm,5mm,-1mm)", // collapsed hole
        "move(box(0.1mm,10mm,5mm),5mm,4mm,-1mm)", // deep open slot
    ] {
        fs::write(dir.join("part.datum"), format!("fn main() {{process laser_cut {{kerf: 0.2mm}}; let base=box(10mm,10mm,3mm); let panel=cut(box(10mm,10mm,3mm),{tool}); emit base; emit panel;}}")).unwrap();
        for args in [
            vec!["verify", "part.datum"],
            vec!["export", "part.datum", "-o", "out"],
        ] {
            assert!(run(dir, &args, 1).contains("E0512"));
        }
        assert_eq!(
            fs::read_to_string(dir.join("out/base.svg")).unwrap(),
            "previous"
        );
        assert_eq!(fs::read_dir(dir.join("out")).unwrap().count(), 1);
    }
}

#[test]
fn tapered_slot_must_remain_reachable_along_its_whole_depth() {
    let dir = tempfile::tempdir().unwrap();
    let dir = dir.path();
    // The slot's two long edge midpoints remain reachable, but a 0.8 mm
    // beam cannot reach the last 35 mm of its 90 mm depth.
    fs::write(dir.join("part.datum"), "fn main() {process laser_cut {kerf: 0.8mm}; emit extrude(polygon_profile([(0mm,0mm),(20mm,0mm),(20mm,100mm),(11mm,100mm),(10mm,10mm),(9mm,100mm),(0mm,100mm)]),3mm,datum_z());}").unwrap();
    assert!(run(dir, &["verify", "part.datum"], 1).contains("E0512"));
    assert!(run(dir, &["build", "part.datum", "-o", "plate.dxf"], 1).contains("E0512"));
    assert!(!dir.join("plate.dxf").exists());
}

#[test]
fn fine_kerf_preserves_the_compensated_dimensions_of_a_thin_ring() {
    let dir = tempfile::tempdir().unwrap();
    let dir = dir.path();
    for kerf in [0.0, 0.00001] {
        fs::write(dir.join("part.datum"), format!("fn main() {{process laser_cut {{kerf: {kerf}mm}}; emit cut(cylinder(20mm,0.1mm,datum_z()),move(cylinder(19.8mm,2mm,datum_z()),0mm,0mm,-1mm));}}")).unwrap();
        run(dir, &["build", "part.datum", "-o", "ring.dxf"], 0);
        let dxf = fs::read_to_string(dir.join("ring.dxf")).unwrap();
        let loops: Vec<_> = dxf.split("0\nLWPOLYLINE\n").skip(1).collect();
        assert_eq!(loops.len(), 2);
        for (contour, diameter) in loops.into_iter().zip([19.8 - kerf, 20.0 + kerf]) {
            let groups: Vec<_> = contour.lines().collect();
            let x: Vec<f64> = groups
                .as_chunks::<2>()
                .0
                .iter()
                .filter(|pair| pair[0] == "10")
                .map(|pair| pair[1].parse().unwrap())
                .collect();
            assert_eq!(x.len(), 2);
            assert!(((x[0] - x[1]).abs() - diameter).abs() < 1e-9, "{dxf}");
        }
    }
}

#[test]
fn parametric_plate_stack_assembles_and_exports_to_fusion() {
    let dir = tempfile::tempdir().unwrap();
    let dir = dir.path();
    let example = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../examples/laser_plate_stack.datum"
    );
    let report = run(dir, &["assembly", example, "-o", "stack.step"], 0);
    assert!(report.contains("no loose parts"));
    run(
        dir,
        &[
            "export",
            example,
            "--target",
            "fusion",
            "--strict",
            "--readable",
            "--set",
            "stock=4mm",
            "-o",
            "cad",
        ],
        0,
    );
    let script = fs::read_to_string(dir.join("cad/window_plate_stack.fusion.ts")).unwrap();
    assert_eq!(script.matches("'process', 'laser_cut'").count(), 2);
    assert_eq!(script.matches("'kerf_mm', '0.16'").count(), 2);
}

#[test]
fn export_cuts_only_members_emitted_for_the_laser() {
    let dir = tempfile::tempdir().unwrap();
    let dir = dir.path();
    for (first, last) in [("laser_cut", "fdm"), ("fdm", "laser_cut")] {
        let source = format!(
            "fn main() {{
                process {first}; let early = box(10mm, 9mm, 3mm); emit early;
                process {last}; let late = box(7mm, 8mm, 3mm); late.process = {last}; emit late;
            }}"
        );
        fs::write(dir.join("part.datum"), source).unwrap();
        run(dir, &["export", "part.datum", "-o", first], 0);
        let report = run(dir, &["verify", "part.datum"], 0);
        assert!(report.contains("verified 1 plate(s)"), "{report}");
        for (name, process) in [("early", first), ("late", last)] {
            for ext in ["svg", "dxf"] {
                assert_eq!(
                    dir.join(first).join(format!("{name}.{ext}")).exists(),
                    process == "laser_cut"
                );
            }
        }
    }
    let invalid = "fn main() {
        process laser_cut;
        let panel = cut(box(20mm,10mm,3mm), move(box(2mm,2mm,2mm), 5mm, 5mm, 2mm));
        emit panel; process fdm;
    }";
    fs::write(dir.join("part.datum"), invalid).unwrap();
    assert!(run(dir, &["verify", "part.datum"], 1).contains("E0512"));
    assert!(run(dir, &["export", "part.datum", "-o", "invalid"], 1).contains("E0512"));
    assert!(!dir.join("invalid").exists());
}

#[test]
fn spring_assembly_exports_plate_paths_and_a_relaxed_printed_coil() {
    let dir = tempfile::tempdir().unwrap();
    let dir = dir.path();
    let source = include_str!("../../../examples/printed_coil_spring.datum").replace(
        "emit assembly(base, lid);",
        "lid.process = laser_cut { kerf: 0.2mm };
         emit assembly(base, lid);
         lid.process = fdm;",
    );
    fs::write(dir.join("part.datum"), source).unwrap();
    let report = run(dir, &["build", "part.datum", "-o", "working.step"], 0);
    assert!(report.contains("verified 1 plate(s)"), "{report}");
    assert!(report.contains("spring force"), "{report}");
    run(dir, &["export", "part.datum", "-o", "out"], 0);
    assert!(dir.join("out/printed-coil-1.stl").is_file());
    assert!(dir.join("out/printed-coil-1.step").is_file());
    assert!(!dir.join("out/printed-coil-1.svg").exists());
    assert!(!dir.join("out/printed-coil-1.dxf").exists());
    assert!(!dir.join("out/base.svg").exists());
    let svg = fs::read_to_string(dir.join("out/lid.svg")).unwrap();
    assert!(svg.contains("data-kerf-mm=\"0.2\""), "{svg}");
    assert!(dir.join("out/lid.dxf").is_file());
}

#[test]
fn cut_files_keep_emitted_kerf_and_conflicting_reemits_are_localized() {
    let dir = tempfile::tempdir().unwrap();
    let dir = dir.path();
    let source = "fn main() {
        let plate = box(10mm, 9mm, 3mm); plate.process = laser_cut { kerf: 0.2mm };
        emit plate; plate.process = laser_cut { kerf: 0.4mm };
    }";
    fs::write(dir.join("part.datum"), source).unwrap();
    run(dir, &["build", "part.datum", "-o", "plate.svg"], 0);
    assert!(fs::read_to_string(dir.join("plate.svg"))
        .unwrap()
        .contains("data-kerf-mm=\"0.2\""));
    let repeated = source.replace("0.4mm };", "0.4mm }; emit plate;");
    fs::write(dir.join("part.datum"), &repeated).unwrap();
    let report = run(dir, &["export", "part.datum", "-o", "parts"], 1);
    assert!(
        report.contains("E0707") && report.contains("first emitted here"),
        "{report}"
    );
    assert!(!dir.join("parts").exists());
    fs::write(dir.join("part.datum"), repeated.replace("0.4mm", "0.2mm")).unwrap();
    run(dir, &["export", "part.datum", "-o", "parts"], 0);
    assert_eq!(fs::read_dir(dir.join("parts")).unwrap().count(), 4);
}
