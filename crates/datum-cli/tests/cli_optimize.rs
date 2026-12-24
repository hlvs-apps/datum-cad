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
