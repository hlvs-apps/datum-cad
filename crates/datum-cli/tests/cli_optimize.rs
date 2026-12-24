//! What `datum optimize` tells a script by its exit code.

use std::process::Command;

const CUBE: &str = "\
fn main() { process fdm { infill: 0.2 }; emit cube(w: 10mm); }
fn cube(w: Length) -> Solid { return box(w, 10mm, 10mm); }
";

/// The exit code of `datum optimize` on `source`, and all it said.
fn optimize(source: &str, args: &[&str]) -> (Option<i32>, String) {
    let dir = tempfile::tempdir().unwrap();
    std::fs::write(dir.path().join("cube.datum"), source).unwrap();
    // One triangle: a mesh that is open.
    let sheet =
        "solid s\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 9 0 0\nvertex 0 9 0\n\
                 endloop\nendfacet\nendsolid s\n";
    std::fs::write(dir.path().join("sheet.stl"), sheet).unwrap();
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(["optimize", "cube.datum"])
        .args(args)
        .current_dir(dir.path())
        .env("NO_COLOR", "1")
        .output()
        .expect("run datum");
    let said = [out.stdout, out.stderr].map(|b| String::from_utf8(b).unwrap());
    (out.status.code(), said.concat())
}

// Value: protects=a script can tell "it does not fit" (1) from "that is not known" (3), and reads why;
// fails_when=a mass that is not known ends as a failed search or as a wrong configuration, or one that
// is known does not; why_new=no test ran the command for a mass; seam=run_optimize; no_claim=the masses
// (datum-occt shared_volume.rs)
#[test]
fn what_is_not_known_ends_with_exit_3() {
    // 1.04 g of the lightest material if the cube were solid.
    let (code, said) = optimize(CUBE, &["--material", "1"]);
    assert_eq!(code, Some(3), "{said}");
    assert!(said.contains("printed with 20 % infill"), "{said}");
    let (code, said) = optimize(CUBE, &["--material", "1.1"]);
    assert_eq!(code, Some(0), "{said}");
    let solid = CUBE.replace("0.2", "1.0");
    let (code, said) = optimize(&solid, &["--material", "1"]);
    assert_eq!(code, Some(1), "{said}");

    let mass = ["--var", "w", "--range", "5..20", "--minimize", "mass"];
    let mass = [&mass[..], &["--material-name", "ABS"]].concat();
    let (code, said) = optimize(CUBE, &mass);
    assert_eq!(code, Some(0), "{said}");
    assert!(said.contains("optimal w = 5mm"), "{said}");
    let open = CUBE.replace(
        "box(w, 10mm, 10mm)",
        "union(sheet, move(box(w, 10mm, 10mm), 20mm, 0mm, 0mm))",
    );
    let open = format!("import_geometry sheet \"sheet.stl\";\n{open}");
    let (code, said) = optimize(&open, &mass);
    assert_eq!(code, Some(3), "{said}");
    assert!(said.contains("open surface"), "{said}");
}

// Value: protects=a mass that is known only between two bounds is told with both of them, for the best
// value of a parameter and for a chosen material; fails_when=one of the bounds, or their middle, is
// told as the mass, or `(not measured)`; why_new=the masses above are one number; seam=
// report_optimize_outcome, run_material_selection; no_claim=as above
#[test]
fn a_mass_between_two_bounds_is_told_with_both() {
    // Three boxes in one place hold 2000 to 3000 mm³, as far as it is known, and the one beside
    // them 900 mm³ for each mm of `w`.
    let part = "fn main() { emit part(w: 10mm); }
        fn part(w: Length) -> Solid {
            let long = box(20mm, 10mm, 10mm);
            return union(long, move(box(20mm, 10mm, 10mm), 5mm, 0mm, 0mm),
                move(box(20mm, 10mm, 10mm), 10mm, 0mm, 0mm),
                move(box(w, 30mm, 30mm), 50mm, 0mm, 0mm));
        }";
    // The two numbers of `… between <low> and <high> g…`.
    let bounds = |said: &str| -> Vec<f64> {
        let told = said
            .split_once("between ")
            .unwrap_or_else(|| panic!("{said}"))
            .1;
        let told = told.split_once(" g").unwrap().0;
        told.split(" and ").map(|n| n.parse().unwrap()).collect()
    };
    let near = |told: &[f64], want: [f64; 2]| {
        told.len() == 2 && told.iter().zip(want).all(|(a, b)| (a - b).abs() < 1e-6)
    };
    let mass = ["--var", "w", "--range", "5..20", "--minimize", "mass"];
    let (code, said) = optimize(part, &[&mass[..], &["--material-name", "ABS"]].concat());
    assert_eq!(code, Some(0), "{said}");
    assert!(said.contains("optimal w = 5mm"), "{said}");
    assert!(near(&bounds(&said), [6.76, 7.8]), "{said}");

    let (code, said) = optimize(part, &["--material", "13"]);
    assert_eq!(code, Some(0), "{said}");
    assert!(said.contains("material = ABS"), "{said}");
    assert!(near(&bounds(&said), [11.44, 12.48]), "{said}");
    assert!(!said.contains("relative cost ="), "{said}");
}

// Value: protects=the best value of a parameter is told as what it is, also below zero; fails_when=a
// negative number is told as `between -5 and -5 g`, or a parameter in grams; why_new=every other
// parameter is a length above zero; seam=report_optimize_outcome, shown_as_one; no_claim=-
#[test]
fn a_negative_optimum_is_told_with_its_unit() {
    let shifted = "fn main() { emit part(s: 1mm); }
        fn part(s: Length) -> Solid { return move(box(10mm, 10mm, 10mm), s, 0mm, 0mm); }";
    let least = ["--var", "s", "--range=-5..20", "--minimize", "param"];
    let (code, said) = optimize(shifted, &least);
    assert_eq!(code, Some(0), "{said}");
    assert!(said.contains("optimal s = -5mm"), "{said}");
    assert!(said.contains("param value = -5mm\n"), "{said}");
    assert!(!said.contains("between") && !said.contains(" g"), "{said}");
}
