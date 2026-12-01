//! Manufacturing-file and CLI contracts at the kernel-backed export boundary.
#![cfg(feature = "occt")]

use std::{fs, path::Path, process::Command};

fn run(dir: &Path, args: &[&str], code: i32) -> String {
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
    assert_eq!(output.status.code(), Some(code), "{args:?}\n{text}");
    text
}

fn read(dir: &Path, path: &str) -> String {
    fs::read_to_string(dir.join(path)).unwrap()
}

fn close(actual: f64, expected: f64) {
    assert!(
        (actual - expected).abs() < 1e-7,
        "expected {expected}, got {actual}"
    );
}

fn svg_attribute(svg: &str, name: &str) -> f64 {
    svg.split_once(&format!("{name}=\""))
        .unwrap()
        .1
        .split('"')
        .next()
        .unwrap()
        .trim_end_matches("mm")
        .parse()
        .unwrap()
}

#[derive(Default)]
struct Vertex {
    x: f64,
    y: f64,
    bulge: f64,
}

// Decode the DXF group pairs independently of the cutter writer. Check each
// polyline's closure flag and the drawing's physical unit when reading it.
fn polylines(dxf: &str) -> Vec<Vec<Vertex>> {
    let lines: Vec<_> = dxf.lines().collect();
    let (pairs, remainder) = lines.as_chunks::<2>();
    assert!(remainder.is_empty());
    assert!(pairs
        .windows(2)
        .any(|p| p == [["9", "$INSUNITS"], ["70", "4"]]));
    pairs
        .split(|p| *p == ["0", "LWPOLYLINE"])
        .skip(1)
        .map(|entity| {
            let entity = &entity[..entity
                .iter()
                .position(|p| p[0] == "0")
                .unwrap_or(entity.len())];
            assert!(entity
                .iter()
                .any(|p| p[0] == "70" && p[1].parse::<u32>().unwrap() & 1 == 1));
            let mut vertices: Vec<Vertex> = Vec::new();
            for [code, value] in entity {
                match *code {
                    "10" => vertices.push(Vertex {
                        x: value.parse().unwrap(),
                        ..Vertex::default()
                    }),
                    "20" => vertices.last_mut().unwrap().y = value.parse().unwrap(),
                    "42" => vertices.last_mut().unwrap().bulge = value.parse().unwrap(),
                    _ => {}
                }
            }
            vertices
        })
        .collect()
}

fn segments(contour: &[Vertex]) -> impl Iterator<Item = (&Vertex, &Vertex)> {
    contour.iter().zip(contour.iter().cycle().skip(1))
}

fn extent(values: impl Iterator<Item = f64>) -> f64 {
    let (lo, hi) = values.fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), v| {
        (lo.min(v), hi.max(v))
    });
    hi - lo
}

// Check endpoints and the curved midpoint against the known lower half of the
// 2 mm circle at (8,10), regardless of how the writer splits or winds the arc.
fn notch_angle((ax, ay): (f64, f64), (bx, by): (f64, f64), bulge: f64) -> f64 {
    let mx = (ax + bx + bulge * (by - ay)) / 2.0;
    let my = (ay + by - bulge * (bx - ax)) / 2.0;
    for (x, y) in [(ax, ay), (mx, my), (bx, by)] {
        close((x - 8.0).hypot(y - 10.0), 2.0);
        assert!(y <= 10.0 + 1e-7, "notch exits the sheet at ({x},{y})");
    }
    4.0 * bulge.abs().atan()
}

// Value: protects=zero-kerf cutter files place a semicircular edge notch on the material side in physical millimetres;
// fails_when=SVG reflection or sweep, DXF signed bulge or either format's scale is wrong;
// why_new=a round hole's X extrema cannot distinguish a reversed arc; seam=none; no_claim=CAM software import.
#[test]
fn nominal_semicircle_cuts_into_the_top_edge_in_both_coordinate_systems() {
    let tmp = tempfile::tempdir().unwrap();
    let dir = tmp.path();
    fs::write(dir.join("part.datum"), "fn main() {process laser_cut; emit cut(box(20mm,10mm,3mm),move(cylinder(4mm,5mm,datum_z()),8mm,10mm,-1mm));}").unwrap();
    for file in ["notch.svg", "notch.dxf"] {
        run(dir, &["build", "part.datum", "-o", file], 0);
    }
    let svg = read(dir, "notch.svg");
    close(svg_attribute(&svg, "width"), 20.0);
    close(svg_attribute(&svg, "height"), 10.0);
    let path = svg
        .split_once("<path d=\"")
        .unwrap()
        .1
        .split('"')
        .next()
        .unwrap();
    assert!(path.ends_with('Z'));
    let mut fields = path.split_whitespace();
    let number =
        |fields: &mut std::str::SplitWhitespace<'_>| fields.next().unwrap().parse::<f64>().unwrap();
    let mut point = (0.0, 0.0);
    let mut svg_angle = 0.0;
    while let Some(command) = fields.next() {
        match command {
            "M" | "L" => point = (number(&mut fields), -number(&mut fields)),
            "A" => {
                let (rx, ry) = (number(&mut fields), number(&mut fields));
                close(rx, 2.0);
                close(ry, 2.0);
                let _rotation = number(&mut fields);
                let large = number(&mut fields);
                let sweep = number(&mut fields);
                let end = (number(&mut fields), -number(&mut fields));
                let chord = (end.0 - point.0).hypot(end.1 - point.1);
                let minor_angle = 2.0 * (chord / (2.0 * rx)).min(1.0).asin();
                let angle = if large == 0.0 {
                    minor_angle
                } else {
                    std::f64::consts::TAU - minor_angle
                };
                // Converting downward SVG y to upward model Y reverses the signed sweep.
                let bulge = (1.0 - 2.0 * sweep) * (angle / 4.0).tan();
                svg_angle += notch_angle(point, end, bulge);
                point = end;
            }
            "Z" => {}
            other => panic!("unexpected cutter command: {other}"),
        }
    }
    close(svg_angle, std::f64::consts::PI);

    let contours = polylines(&read(dir, "notch.dxf"));
    assert_eq!(contours.len(), 1);
    let dxf_angle = segments(&contours[0])
        .filter(|(p, _)| p.bulge != 0.0)
        .map(|(a, b)| notch_angle((a.x, a.y), (b.x, b.y), a.bulge))
        .sum();
    close(dxf_angle, std::f64::consts::PI);
}

// Value: protects=the closest declared kerf drives each nested leaf's physical cutter width;
// fails_when=a leaf override leaks to a sibling or a nested assembly loses its override;
// why_new=the existing mixed-process fixture overrides only one leaf; seam=none; no_claim=assembly placement.
#[test]
fn nested_siblings_inherit_distinct_kerfs_in_their_cut_paths() {
    let tmp = tempfile::tempdir().unwrap();
    let dir = tmp.path();
    fs::write(
        dir.join("part.datum"),
        r#"
        fn main() {
            process laser_cut {kerf: 0.1mm};
            let a = box(6mm,10mm,3mm);
            let b = box(8mm,6mm,3mm);
            b.process = laser_cut {kerf: 0.4mm};
            let sub = assembly(a,b);
            sub.process = laser_cut {kerf: 0.3mm};
            let c = box(11mm,6mm,3mm);
            emit assembly(sub,c);
        }"#,
    )
    .unwrap();
    run(dir, &["export", "part.datum", "-o", "out"], 0);
    for (file, width, kerf) in [
        ("out/sub_a.svg", 6., 0.3),
        ("out/sub_b.svg", 8., 0.4),
        ("out/c.svg", 11., 0.1),
    ] {
        let svg = read(dir, file);
        close(svg_attribute(&svg, "data-kerf-mm"), kerf);
        close(svg_attribute(&svg, "width"), width + kerf);
    }
}

// Value: protects=stock verification follows the selected deliverable and Fusion stamps its actual sheet normal;
// fails_when=a bad sibling blocks a valid selection, passes verification in scope, or sets attributes on the wrong component;
// why_new=the existing Fusion fixture has only valid +Z plates; seam=none; no_claim=execution inside Autodesk Fusion.
#[test]
fn invalid_stock_is_rejected_only_where_in_scope_and_the_selected_normal_reaches_fusion() {
    let tmp = tempfile::tempdir().unwrap();
    let dir = tmp.path();
    fs::write(
        dir.join("part.datum"),
        r#"
        struct Bond { width:Length }
        fn main() {process laser_cut {kerf: 0.21mm}; emit pair();}
        fn pair() -> Part {
            let a=box(4mm,20mm,10mm);
            a.print_up=(1,0,0);
            let b=cut(box(20mm,15mm,4mm),move(cylinder(4mm,4mm,datum_z()),5mm,8mm,1mm));
            provide(a.top, Bond {width: 4mm}, move(box(1mm,1mm,1mm),0mm,0mm,10mm));
            provide(b.bottom, Bond {width: 4mm}, box(1mm,1mm,1mm));
            glue(a.top,b.bottom);
            return assembly(a,b);
        }"#,
    )
    .unwrap();
    for cmd in ["assembly", "build"] {
        let out = "previous.step";
        fs::write(dir.join(out), "previous assembly").unwrap();
        assert!(run(dir, &[cmd, "part.datum", "-o", out], 1).contains("E0512"));
        assert_eq!(read(dir, out), "previous assembly");
    }
    fs::create_dir(dir.join("out")).unwrap();
    for selection in [&[][..], &["--part", "b"][..]] {
        let mut args = vec!["export", "part.datum", "--target", "fusion", "-o", "out"];
        args.extend_from_slice(selection);
        assert!(run(dir, &args, 1).contains("E0512"));
        assert_eq!(fs::read_dir(dir.join("out")).unwrap().count(), 0);
    }
    run(
        dir,
        &[
            "export",
            "part.datum",
            "--target",
            "fusion",
            "--part",
            "a",
            "-o",
            "out",
        ],
        0,
    );
    let ts = read(dir, "out/pair.a.fusion.ts");
    for attr in [
        "'process', 'laser_cut'",
        "'kerf_mm', '0.21'",
        "'sheet_normal', '[1,0,0]'",
    ] {
        assert!(
            ts.contains(&format!("root.attributes.add('datum', {attr})")),
            "{attr}"
        );
    }
}

// Value: protects=the actual tab and slot have the specified per-side clearance after accounting for the beam;
// fails_when=stock thickness, fit allowance or half-kerf is applied on the wrong side of either path;
// why_new=the example IR and successful kernel export do not measure fabricated fit; seam=none; no_claim=physical beam calibration.
#[test]
fn slot_stand_clearance_survives_stock_and_allowance_changes() {
    let tmp = tempfile::tempdir().unwrap();
    let dir = tmp.path();
    let example = include_str!("../../../examples/laser_slot_stand.datum");
    let kerf = 0.18;
    for (stock, tab, allowance) in [(3.0, 16.0, 0.0), (4.0, 20.0, 0.35)] {
        let call = format!("emit slot_stand({stock}mm,{tab}mm,{allowance}mm);");
        fs::write(
            dir.join("stand.datum"),
            example.replace("emit slot_stand();", &call),
        )
        .unwrap();
        run(dir, &["export", "stand.datum", "-o", "parts"], 0);
        let base = polylines(&read(dir, "parts/base.dxf"));
        let [slot, _] = &base[..] else {
            panic!("expected slot before outline");
        };
        let slot_width = extent(slot.iter().map(|p| p.x)) + kerf;
        let slot_depth = extent(slot.iter().map(|p| p.y)) + kerf;

        let upright = polylines(&read(dir, "parts/upright.dxf"));
        let [tab_outline] = &upright[..] else {
            panic!("expected an upright");
        };
        let mid_tab_y = -stock / 2.0;
        let mut sides = Vec::new();
        for (a, b) in segments(tab_outline) {
            if (a.y > mid_tab_y) != (b.y > mid_tab_y) {
                close(a.bulge, 0.0);
                sides.push(a.x + (mid_tab_y - a.y) * (b.x - a.x) / (b.y - a.y));
            }
        }
        assert_eq!(sides.len(), 2);
        let tab_width = (sides[0] - sides[1]).abs() - kerf;
        let upright_stock = svg_attribute(&read(dir, "parts/upright.svg"), "data-stock-mm");
        close(tab_width, tab);
        close(upright_stock, stock);
        close((slot_width - tab_width) / 2.0, allowance);
        close((slot_depth - upright_stock) / 2.0, allowance);
    }
}

// Value: protects=laser kerf accepts the closed 0..5mm range and diagnoses invalid values, dimensions and process aliases;
// fails_when=negative or excessive kerf passes, unitless values pass, or an FDM alias exposes a laser setting;
// why_new=FDM checker tests do not bind the new setting to its catalog entry; seam=none; no_claim=geometric manufacturability.
#[test]
fn kernel_independent_kerf_type_and_bounds_have_specific_diagnostics() {
    let tmp = tempfile::tempdir().unwrap();
    let dir = tmp.path();
    for (code, diag) in [
        ("process laser_cut {kerf:0mm};", None),
        ("process laser_cut {kerf:5mm};", None),
        ("process laser_cut {kerf:-0.01mm};", Some("E0702")),
        ("process laser_cut {kerf:5.01mm};", Some("E0702")),
        ("process laser_cut {kerf:0.2};", Some("E0701")),
        (
            "let s=fdm {infill:0.3}; require(s.kerf > 0mm);",
            Some("E0700"),
        ),
    ] {
        fs::write(
            dir.join("part.datum"),
            format!("fn main() {{ {code} emit box(1mm,1mm,1mm); }}"),
        )
        .unwrap();
        let log = run(dir, &["check", "part.datum"], i32::from(diag.is_some()));
        if let Some(expected) = diag {
            assert!(log.contains(expected), "{log}");
        }
    }
}
