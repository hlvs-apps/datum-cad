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

// Value: protects=a search that found nothing since candidates could not be decided ends with 3, for
// every objective, and one in which every candidate violates an obligation with 1; fails_when=a script
// takes "not known" for "no" (issue #107); why_new=the candidates of the searches above are all
// feasible; seam=report_optimize_outcome; no_claim=as above
#[test]
fn candidates_that_are_not_known_end_with_exit_3() {
    let open = "import_geometry sheet \"sheet.stl\";
        fn main() { emit part(w: 10mm); }
        fn part(w: Length) -> Solid {
            let p = union(sheet, move(box(w, 10mm, 10mm), 20mm, 0mm, 0mm));
            obligation(volume(p) >= 100 * 1mm * 1mm * 1mm, fdm);
            return p;
        }";
    // 0.0051 N and more of ABS if it were solid. Printed with 20 % infill it may weigh 0.003 N.
    let sparse = "fn main() { process fdm { infill: 0.2 }; emit part(w: 10mm); }
        fn part(w: Length) -> Solid {
            let p = box(w, 10mm, 10mm);
            p.material = abs;
            obligation(weight(p) <= 0.003N, fdm);
            return p;
        }";
    let solid = sparse.replace("0.2", "1.0");
    let objectives = [
        ["--minimize", "param"],
        ["--maximize", "param"],
        ["--minimize", "mass"],
        ["--maximize", "mass"],
    ];
    for objective in objectives {
        let search = [&["--var", "w", "--range", "5..20"][..], &objective].concat();
        for (source, exit, why) in [
            (open, 3, "not a confident violation"),
            (sparse, 3, "not a confident violation"),
            (&solid, 1, "every candidate FAILED"),
        ] {
            let (code, said) = optimize(source, &search);
            assert_eq!(code, Some(exit), "{objective:?}\n{source}\n{said}");
            assert!(said.contains(why), "{said}");
        }
    }
}

// Value: protects=everything a design emits is weighed, and nothing else: two parts together, a part
// whatever else the source or its function builds before or after the `emit`, an assembly with each part
// once; and what was weighed is told where there are several; fails_when=the last shape of the source is
// weighed (issue #93: 0.13 g for two parts of 1.17 g, a pass); why_new=the other designs build one shape;
// seam=optimize::emitted; no_claim=what the parts of a union share (datum-occt shared_volume.rs)
#[test]
fn what_is_emitted_is_weighed() {
    let main = |body: &str| format!("fn main() {{ process fdm {{ infill: 1.0 }}; {body} }}");
    let cube = "box(10mm, 10mm, 10mm)";
    let huge = "box(100mm, 100mm, 100mm)";
    let two = main(&format!(
        "let a = {cube}; emit a; let b = box(5mm, 5mm, 5mm); emit b;"
    ));
    let (code, said) = optimize(&two, &["--material", "0.5"]);
    assert_eq!(code, Some(1), "{said}");
    assert!(said.contains("weighed together: `a`, `b`"), "{said}");
    let (code, said) = optimize(&two, &["--material", "1.17"]);
    assert_eq!(code, Some(0), "{said}");
    assert!(said.contains("weighed together: `a`, `b`\n"), "{said}");

    let function = format!(
        "{}\nfn part(w: Length) -> Solid {{ let p = box(w, 10mm, 10mm); let l = {huge}; return p; }}",
        main("emit part(w: 10mm);")
    );
    for one in [
        main(&format!("let b = {cube}; let extra = {huge}; emit b;")),
        main(&format!("emit {cube}; let _ = {huge};")),
        function.clone(),
    ] {
        // (Exactly its mass: issue #100.)
        for (budget, exit) in [("1.04", 0), ("1.0399", 1)] {
            let (code, said) = optimize(&one, &["--material", budget]);
            assert_eq!(code, Some(exit), "{budget}\n{one}\n{said}");
            assert!(!said.contains("weighed"), "{said}");
        }
    }
    let mass = ["--var", "w", "--range", "5..20", "--minimize", "mass"];
    let (code, said) = optimize(&function, &mass);
    assert_eq!(code, Some(0), "{said}");
    assert!(said.contains("optimal w = 5mm"), "{said}");
    assert!(said.contains("mass = 0.62"), "{said}");

    let assembly = main(&format!(
        "let a = {cube}; let b = move({cube}, 20mm, 0mm, 0mm); emit assembly(a, b, a); emit a;
         let _ = box(1mm, 1mm, 1mm);"
    ));
    for (budget, exit) in [("2.08", 0), ("2.07", 1)] {
        let (code, said) = optimize(&assembly, &["--material", budget]);
        assert_eq!(code, Some(exit), "{said}");
    }
}

// Value: protects=the bought parts of a design weigh nothing beside one that is made, which is said, and
// their envelopes are weighed where there is nothing else; fails_when=a shape that nobody emits is weighed
// for them, or a screw in the material of the print counts; why_new=no other design here emits a bought
// part; seam=optimize::emitted; no_claim=what a screw weighs
#[test]
fn a_bought_part_counts_only_by_itself() {
    let bought = "fn main() { process fdm { infill: 1.0 }; emit hex_nut(M8);";
    let unused = "let unused = box(100mm, 100mm, 100mm); }";
    let with_cube = format!("{bought} let b = box(10mm, 10mm, 10mm); emit b; {unused}");
    let (code, said) = optimize(&with_cube, &["--material", "1.04"]);
    assert_eq!(code, Some(0), "{said}");
    let told = said.lines().last().unwrap_or_default();
    assert!(
        told.starts_with("weighed together: `b`; not weighed: `") && told.ends_with("(bought)"),
        "{said}"
    );
    let (code, said) = optimize(&format!("{bought} {unused}"), &["--material", "1.3"]);
    assert_eq!(code, Some(0), "{said}");
    assert!(said.contains("mass = 1.25"), "{said}");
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

// Value: protects=the value at which a design is the lightest or the heaviest is found between the ends
// of the range, with the mass there and among how many values it is the best; and a mass that rises or
// falls all the way still has an end for its answer; fails_when=an end is called optimal although a
// value between weighs less (issue #97: 1.56 g for 1.04 g); why_new=every other mass here only rises;
// seam=optimize::mass, report_optimize_outcome; no_claim=every other shape of a mass (its unit tests)
#[test]
fn the_best_mass_may_lie_inside_the_range() {
    let one = |part: &str| {
        format!(
            "fn main() {{ process fdm {{ infill: 1.0 }}; emit part(w: 8mm); }}
             fn part(w: Length) -> Solid {{ return {part}; }}"
        )
    };
    let bars = one("union(box(w, 10mm, 10mm), box(20mm - w, 10mm, 10mm))");
    let two = "fn main() { process fdm { infill: 1.0 };
                   let a = square(w: 8mm); let b = rest(w: 8mm); emit a; emit b; }
        fn square(w: Length) -> Solid { return box(w, w, 10mm); }
        fn rest(w: Length) -> Solid { return box(24mm - w, 24mm - w, 10mm); }";
    let area = one("box(w, 24mm - w, 10mm)");
    let block = one("box(w, 10mm, 10mm)");
    let number = |said: &str, before: &str| -> f64 {
        let told = said
            .split_once(before)
            .unwrap_or_else(|| panic!("{said}"))
            .1;
        let end = told
            .find(|c: char| !c.is_ascii_digit() && c != '.')
            .unwrap();
        told[..end].parse().unwrap()
    };
    // (A box of 1 cm³ of ABS weighs 1.04 g.)
    for (source, range, best, w, mass) in [
        (bars.as_str(), "5..15", "--minimize", 10.0, 1.04),
        (two, "5..20", "--minimize", 12.0, 2.88 * 1.04),
        (&area, "5..20", "--maximize", 12.0, 1.44 * 1.04),
        (&bars, "5..15", "--maximize", 5.0, 1.56),
        (&block, "5..20", "--minimize", 5.0, 0.52),
        (&block, "5..20", "--maximize", 20.0, 2.08),
    ] {
        let args = [
            "--var",
            "w",
            "--range",
            range,
            best,
            "mass",
            "--material-name",
            "ABS",
        ];
        let (code, said) = optimize(source, &args);
        assert_eq!(code, Some(0), "{said}");
        assert_eq!(number(&said, "optimal w = "), w, "{said}");
        assert!((number(&said, "mass = ") - mass).abs() < 1e-6, "{said}");
        assert!(said.contains("searched: 16 value(s) of w"), "{said}");
    }
}

// Value: protects=a budget that no mass can be held against is a mistake in the command, not an answer;
// fails_when=`-inf` g is met by every part, since it equals any mass, or `inf`, `nan` and a negative one
// are judged; why_new=the budgets above are numbers of grams; seam=parse_mass_budget; no_claim=-
#[test]
fn a_budget_that_is_no_mass_is_refused() {
    for budget in ["-inf", "inf", "nan", "-3", "1e999", "much"] {
        let (code, said) = optimize(CUBE, &[&format!("--material={budget}")]);
        assert_eq!(code, Some(2), "{budget}: {said}");
        assert!(said.contains("error: invalid value"), "{said}");
    }
    let (code, said) = optimize(&CUBE.replace("0.2", "1.0"), &["--material=0"]);
    assert_eq!(code, Some(1), "{said}");
}

// Value: protects=`reference(…)` geometry, which nobody makes, weighs nothing, and that is said, while a
// part that is also made counts; fails_when=the field a part stands on is held against the budget of the
// part, or the output does not name what it left out; why_new=no design here has any; seam=
// Emitted::counted; no_claim=what counts as reference (part_plan.rs)
#[test]
fn reference_geometry_is_not_weighed() {
    let design = |body: &str| {
        format!(
            "import_geometry sheet \"sheet.stl\";
             fn main() {{ process fdm {{ infill: 1.0 }}; emit rig(w: 10mm); }}
             fn rig(w: Length) -> Part {{ let part = box(w, 10mm, 10mm); {body} }}"
        )
    };
    let field = "let field = reference(box(100mm, 100mm, 1mm));";
    let not = "; not weighed: `field` (reference geometry)";
    let rig = "weighed together: `rig`";
    let cases = [
        (format!("{field} return assembly(part, field);"), 1.04, not),
        // It takes nothing from a part that it shares a place with.
        (format!("{field} return union(part, field);"), 1.04, not),
        (
            "let field = reference(sheet); return assembly(part, move(field, 0mm, 0mm, -5mm));"
                .into(),
            1.04,
            "; not weighed: `",
        ),
        // The part is made, wherever it stands as a reference, too.
        (
            "let both = reference(union(part, box(5mm, 5mm, 50mm)));
             return assembly(part, both);"
                .into(),
            1.04,
            "; not weighed: `",
        ),
    ];
    for (body, mass, left) in &cases {
        for (budget, exit) in [(*mass, 0), (*mass - 0.001, 1)] {
            let (code, said) = optimize(&design(body), &["--material", &budget.to_string()]);
            assert_eq!(code, Some(exit), "{budget}\n{body}\n{said}");
            assert!(said.contains(&format!("{rig}{left}")), "{body}\n{said}");
        }
    }
    let mass = ["--var", "w", "--range", "5..20", "--minimize", "mass"];
    let (code, said) = optimize(&design(&cases[0].0), &mass);
    assert_eq!(code, Some(0), "{said}");
    assert!(
        said.contains("optimal w = 5mm") && said.contains(not),
        "{said}"
    );

    // Nothing is made: that is no part of 0 g.
    let alone = design(&format!("{field} return field;"));
    let (code, said) = optimize(&alone, &["--material", "500"]);
    assert_eq!(code, Some(3), "{said}");
    assert!(said.contains("reference(…)"), "{said}");
    let beside = alone.replace("emit rig(w: 10mm);", "emit rig(w: 10mm); emit hex_nut(M8);");
    let (code, said) = optimize(&beside, &["--material", "1.3"]);
    assert_eq!(code, Some(0), "{said}");
    assert!(
        said.contains("(bought); not weighed: `rig` (reference geometry)"),
        "{said}"
    );
}
