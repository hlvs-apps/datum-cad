//! A file datum writes holds what the design is, on every way out of datum; and where that cannot
//! be, there is an error at the part and no file. Requires the default `occt` feature.

use std::path::Path;
use std::process::Command;

/// A plate and a lid on it. Their walls are extruded from the offset of an ellipse, which the
/// kernel's STEP writer has no word for.
const LID_ON_PLATE: &str = "struct Seat { d: Length }
fn main() { process fdm; emit box_with_lid(); }
fn marker(z: Length) -> Solid { return move(cylinder(2mm, 1mm, datum_z()), 0mm, 0mm, z); }
fn wall(grown: Length, h: Length) -> Solid {
    return extrude(offset_profile(ellipse_profile(40mm, 24mm), grown), h, datum_z());
}
fn plate() -> Solid {
    let p = wall(2mm, 10mm);
    provide(p.top, Seat { d: 2mm }, marker(10mm));
    return p;
}
fn lid() -> Solid {
    let l = wall(3mm, 4mm);
    provide(l.under, Seat { d: 2mm }, marker(0mm));
    return l;
}
fn box_with_lid() -> Part {
    let plate = plate();
    let lid = lid();
    glue(plate.top, lid.under);
    return assembly(plate, lid);
}
";

/// Runs datum in `dir`: the exit code, and everything it said.
fn datum(dir: &Path, args: &[&str]) -> (Option<i32>, String) {
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(args)
        .current_dir(dir)
        .env("NO_COLOR", "1")
        .env("DATUM_GATE_CACHE", "off")
        .output()
        .expect("run datum");
    let said = [out.stdout, out.stderr].concat();
    (
        out.status.code(),
        String::from_utf8_lossy(&said).into_owned(),
    )
}

fn design(source: &str) -> tempfile::TempDir {
    let dir = tempfile::tempdir().expect("a directory");
    std::fs::write(dir.path().join("d.datum"), source).expect("write the design");
    dir
}

/// How many solids and faces the STEP `file` holds, each written copy once.
fn bodies(file: &Path) -> (usize, usize) {
    let text = std::fs::read_to_string(file).unwrap_or_else(|e| panic!("{file:?}: {e}"));
    let count = |word: &str| text.matches(word).count();
    (count("MANIFOLD_SOLID_BREP("), count("ADVANCED_FACE("))
}

// Value: protects=each way a STEP leaves datum (`build -o`, `assembly -o`, the parts of `export`) has every body with every wall; fails_when=one of the three writers hands the kernel an offset curve; why_new=`build -o` wrote a file without a solid and exited 0; seam=none; no_claim=the shape of the walls (datum-occt's step_holds_the_part).
#[test]
fn every_way_out_writes_the_extruded_offset_of_an_ellipse() {
    let dir = design(LID_ON_PLATE);
    let parts = vec![("parts/plate.step", 1), ("parts/lid.step", 1)];
    let runs = [
        (["build", "whole.step"], vec![("whole.step", 2)]),
        (["assembly", "machine.step"], vec![("machine.step", 2)]),
        (["export", "parts"], parts),
    ];
    for ([command, to], files) in runs {
        let (code, said) = datum(dir.path(), &[command, "d.datum", "-o", to]);
        assert_eq!(code, Some(0), "{command}:\n{said}");
        for (file, solids) in files {
            // The kernel offsets an ellipse in four pieces: a wall each, and the two ends.
            let holds = bodies(&dir.path().join(file));
            assert_eq!(holds, (solids, 6 * solids), "{file}");
        }
    }
}

/// A STEP file with a line in it, and nothing else.
const ONLY_A_LINE: &str = "ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('a line'),'2;1');
FILE_NAME('line','2026-12-23T00:00:00',(''),(''),'','','');
FILE_SCHEMA(('AUTOMOTIVE_DESIGN { 1 0 10303 214 1 1 1 1 }'));
ENDSEC;
DATA;
#1 = APPLICATION_CONTEXT('automotive design');
#2 = PRODUCT_CONTEXT('',#1,'mechanical');
#3 = PRODUCT('line','line','',(#2));
#4 = PRODUCT_DEFINITION_FORMATION('','',#3);
#5 = PRODUCT_DEFINITION_CONTEXT('part definition',#1,'design');
#6 = PRODUCT_DEFINITION('design','',#4,#5);
#7 = PRODUCT_DEFINITION_SHAPE('','',#6);
#8 = SHAPE_DEFINITION_REPRESENTATION(#7,#9);
#9 = GEOMETRICALLY_BOUNDED_WIREFRAME_SHAPE_REPRESENTATION('',(#10),#14);
#10 = GEOMETRIC_CURVE_SET('',(#11));
#11 = POLYLINE('',(#12,#13));
#12 = CARTESIAN_POINT('',(0.,0.,0.));
#13 = CARTESIAN_POINT('',(10.,0.,0.));
#14 = ( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#18))
  GLOBAL_UNIT_ASSIGNED_CONTEXT((#15,#16,#17)) REPRESENTATION_CONTEXT('','') );
#15 = ( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );
#16 = ( NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.) );
#17 = ( NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT() );
#18 = UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-07),#15,'','');
ENDSEC;
END-ISO-10303-21;
";

/// A machine of a plate and that line, joined by glue.
const LINE_ON_PLATE: &str = "import_geometry line \"line.step\";
struct Seat { d: Length }
fn main() { process fdm; emit machine(); }
fn marker(z: Length) -> Solid { return move(cylinder(2mm, 1mm, datum_z()), 0mm, 0mm, z); }
fn plate() -> Solid {
    let p = box(20mm, 20mm, 5mm);
    provide(p.top, Seat { d: 2mm }, marker(5mm));
    return p;
}
fn lid() -> Solid {
    let l = move(line, 0mm, 0mm, 0mm);
    provide(l.under, Seat { d: 2mm }, marker(0mm));
    return l;
}
fn machine() -> Part {
    let plate = plate();
    let lid = lid();
    glue(plate.top, lid.under);
    return assembly(plate, lid);
}
";

/// A design with the box of triangles as `t`: `body`, and `main` that emits `p()`.
fn triangles(body: &str) -> tempfile::TempDir {
    let dir = design(&format!(
        "import_geometry t \"t.step\";\nfn main() {{ process fdm; emit p(); }}\n{body}"
    ));
    let file = include_str!("../../datum-occt/tests/fixtures/triangles_only_box.step");
    std::fs::write(dir.path().join("t.step"), file).expect("write the box");
    dir
}

// Value: protects=checks, booleans and the mounting order see a body of triangles as they see the exact one; fails_when=a part wholly inside such a body is clear of it, a cut with it is not made, or a part beside it is trapped because nothing could be measured; why_new=each was a PASS with 0 mm³ or a file with W0491, and with the body refused instead a good machine had NO-ORDER; seam=none; no_claim=what else the kernel is asked (datum-occt's facets).
#[test]
fn a_body_of_triangles_is_checked_and_cut_like_the_exact_one() {
    let inside = "move(box(4mm, 4mm, 4mm), 3mm, 5mm, 5mm)";
    let check = |of: &str, claim: &str| {
        format!("fn p() -> Solid {{ let a = {of}; let b = {inside}; obligation({claim}, fdm); return union(a, b); }}\n")
    };
    for (body, exit) in [
        (check("t", "interference(a, b) <= 0.0"), 1),
        (
            check(
                "move(mirror(t, 1, 0, 0), 10mm, 0mm, 0mm)",
                "interference(a, b) <= 0.0",
            ),
            1,
        ),
        (
            check(
                "union(t, move(box(4mm, 4mm, 4mm), 100mm, 0mm, 0mm))",
                "clearance(a, b) >= 5mm",
            ),
            1,
        ),
        (
            check("move(t, 40mm, 0mm, 0mm)", "interference(a, b) <= 0.0"),
            0,
        ),
    ] {
        let (code, said) = datum(triangles(&body).path(), &["verify", "d.datum"]);
        assert_eq!(code, Some(exit), "{body}\n{said}");
    }
    for (made, volume) in [
        (format!("cut(t, {inside})"), "5936.0000"),
        (format!("fuse({inside}, t)"), "6000.0000"),
        (format!("intersect(t, {inside})"), "64.0000"),
        // (every edge of it is rounded, as those of `box(10mm, 20mm, 30mm)` are)
        ("fillet(t, 1mm)".to_string(), "5949.8348"),
    ] {
        let dir = triangles(&format!("fn p() -> Solid {{ return {made}; }}\n"));
        let (code, said) = datum(dir.path(), &["build", "d.datum", "-o", "new.step"]);
        assert_eq!(code, Some(0), "{made}\n{said}");
        for file in ["d.datum", "new.step"] {
            let (_, said) = datum(dir.path(), &["inspect", file]);
            let volume = format!("volume {volume} mm³");
            assert!(said.contains(&volume), "{made}, {file}\n{said}");
        }
    }
    let machine = "struct Seat { d: Length }
fn cube() -> Solid {
    let c = box(4mm, 4mm, 4mm);
    provide(c.top, Seat { d: 2mm }, move(cylinder(2mm, 1mm, datum_z()), 2mm, 2mm, 4mm));
    return c;
}
fn casing() -> Solid {
    let s = move(t, 0mm, 0mm, 0mm);
    provide(s.middle, Seat { d: 2mm }, move(cylinder(2mm, 1mm, datum_z()), 5mm, 10mm, 15mm));
    return s;
}
fn p() -> Part {
    let cube = cube();
    let casing = casing();
    glue(cube.top, casing.middle);
    return assembly(cube, casing);
}
";
    let (_, said) = datum(triangles(machine).path(), &["assembly", "d.datum"]);
    assert!(said.contains("1 colliding"), "{said}");
    // The box stands above the plate, which only comes out with a turn in its way.
    let machine = "struct Seat { d: Length }
fn seat() -> Solid { return move(cylinder(4mm, 1mm, datum_z()), 0mm, 0mm, -30mm); }
fn p() -> Part {
    let base = fuse(move(box(20mm, 20mm, 10mm), -10mm, -10mm, -40mm), t);
    let plate = move(box(20mm, 20mm, 5mm), -10mm, -10mm, -30mm);
    glue(provide(base.top, Seat { d: 4mm }, seat()), provide(plate.under, Seat { d: 4mm }, seat()));
    return assembly(base, plate);
}
";
    let (code, said) = datum(triangles(machine).path(), &["assembly", "d.datum"]);
    assert!(said.contains("ORDERED: a collision-free"), "{said}");
    assert_eq!(code, Some(0), "{said}");
}

// Value: protects=a STEP of nothing but curves is no part, alone, beside others and in a machine, in every format, with no file left behind and the old one unchanged; fails_when=such a part is dropped without a word and the file reported OK; why_new=the kernel's writer passes over it; seam=none; no_claim=files that hold curves beside a solid.
#[test]
fn a_file_of_curves_is_no_part_and_leaves_no_file() {
    let one = |body: &str| {
        format!("import_geometry line \"line.step\";\nfn main() {{ process fdm; emit p(); }}\nfn p() -> Solid {{ return {body}; }}\n")
    };
    let alone = one("move(line, 5mm, 0mm, 0mm)");
    let beside = one("union(line, box(10mm, 10mm, 10mm))");
    for source in [&alone, &beside, LINE_ON_PLATE] {
        no_part_and_no_file(source, source == LINE_ON_PLATE);
    }
    // Taken apart into members, it is a file without any.
    let dir = design("import_assembly a \"line.step\";\nfn main() { process fdm; emit a; }\n");
    std::fs::write(dir.path().join("line.step"), ONLY_A_LINE).expect("write the line");
    let (code, said) = datum(dir.path(), &["build", "d.datum", "-o", "new.step"]);
    assert_eq!(code, Some(1), "{said}");
    assert!(said.contains("[E0448]"), "{said}");
}

// Value: protects=letters are cut into a body of triangles, and onto it, like into the exact one, and the file holds each; fails_when=the check of a boolean with such a body, or the count of what is written, takes a group of small solids for a wrong one; why_new=each came from a branch of its own; seam=none; no_claim=letters on a round body.
#[test]
fn letters_are_cut_into_a_body_of_triangles() {
    let letters = "move(extrude(text_profile(\"M6:i\", 4mm), 2mm, datum_z()), 5mm, 10mm, 29mm)";
    let volume = |body: &str| {
        let dir = triangles(body);
        let (code, said) = datum(dir.path(), &["build", "d.datum", "-o", "new.step"]);
        assert_eq!(code, Some(0), "{body}:\n{said}");
        let (_, said) = datum(dir.path(), &["inspect", "new.step"]);
        let sizes = said
            .lines()
            .filter_map(|l| l.trim().strip_prefix("volume "));
        sizes
            .map(|l| l.split(' ').next().unwrap().parse::<f64>().unwrap())
            .sum::<f64>()
    };
    for join in ["cut", "fuse", "intersect"] {
        let of = |t: &str| {
            volume(&format!(
                "fn p() -> Solid {{ return {join}({t}, {letters}); }}"
            ))
        };
        let (is, should) = (of("t"), of("box(10mm, 20mm, 30mm)"));
        assert!((is - should).abs() < 1e-3, "{join}: {is}, not {should}");
        assert!((should - 6000.0).abs() > 5.0, "{join}: {should}");
    }
}

// Value: protects=a supplier's assembly with a surface left over beside its solid is read, and every command that reads it says that the surface is left out and is no obstacle; fails_when=the surface is an error, or goes without a word, as it did; why_new=files of other programs often hold such surfaces; seam=none; no_claim=what the surface is there for.
#[test]
fn a_surface_beside_the_solids_of_an_assembly_is_left_out_and_named() {
    let dir = design("import_assembly a \"a.step\";\nfn main() { process fdm; emit a; }\n");
    let file = include_str!("../../datum-occt/tests/fixtures/solid_and_sheet.step");
    let product = "Open CASCADE STEP translator 7.9 1.2";
    assert!(file.contains(product));
    std::fs::write(dir.path().join("a.step"), file).expect("write the file");
    for (args, exit) in [
        (vec!["build", "d.datum", "-o", "new.step"], 0),
        (vec!["export", "d.datum", "-o", "parts"], 0),
        (vec!["inspect", "d.datum"], 0),
        (vec!["assembly", "d.datum"], 0),
        // (It needs two solids, and there is one.)
        (vec!["robot-plan", "d.datum", "-o", "plan", "--infer"], 3),
    ] {
        let (code, said) = datum(dir.path(), &args);
        assert_eq!(code, Some(exit), "{args:?}:\n{said}");
        let once = said.matches("[W0448]").count() == 1;
        assert!(
            once && said.contains(&format!("in `{product}`")),
            "{args:?}:\n{said}"
        );
        assert!(
            said.contains("d.datum:1:1"),
            "{args:?}: not at the import:\n{said}"
        );
    }
    assert_eq!(bodies(&dir.path().join("new.step")), (1, 6));
    // This one reads no file.
    let (code, said) = datum(dir.path(), &["check", "d.datum"]);
    assert_eq!((code, said.contains("W0448")), (Some(0), false), "{said}");
}

fn no_part_and_no_file(source: &str, machine: bool) {
    let dir = design(source);
    std::fs::write(dir.path().join("line.step"), ONLY_A_LINE).expect("write the line");
    std::fs::write(dir.path().join("old.step"), "before").expect("write the old file");
    let before = || {
        let entries = std::fs::read_dir(dir.path()).expect("list");
        let mut names: Vec<_> = entries.map(|e| e.expect("entry").file_name()).collect();
        names.sort();
        names
    };
    let files = before();
    let mut runs = vec![
        ["build", "d.datum", "-o", "new.step"],
        ["build", "d.datum", "-o", "new.stl"],
        ["build", "d.datum", "-o", "old.step"],
        ["export", "d.datum", "-o", "parts"],
    ];
    if machine {
        runs.push(["assembly", "d.datum", "-o", "new.step"]);
    }
    for args in runs {
        let (code, said) = datum(dir.path(), &args);
        assert_eq!(code, Some(1), "{args:?}:\n{said}");
        assert!(said.contains("[E0446]"), "{args:?}:\n{said}");
        assert!(
            said.contains("d.datum:1:1"),
            "{args:?}: not at the import:\n{said}"
        );
        assert_eq!(files, before(), "{args:?} left something behind");
    }
    let old = std::fs::read_to_string(dir.path().join("old.step")).expect("the old file");
    assert_eq!(old, "before");
}
