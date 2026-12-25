//! `datum optimize` calls a value feasible when `datum verify` passes the design with that value written
//! in, and both measure what is emitted.
#![cfg(feature = "occt")]

use std::process::Command;

/// The exit code of `datum <args>` on `source`, and all it said.
fn datum(source: &str, args: &[&str]) -> (Option<i32>, String) {
    let dir = tempfile::tempdir().unwrap();
    std::fs::write(dir.path().join("main.datum"), source).unwrap();
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args([args[0], "main.datum"])
        .args(&args[1..])
        .current_dir(dir.path())
        .env("NO_COLOR", "1")
        .env("DATUM_GATE_CACHE", "off")
        .env("DATUM_GEOM_CACHE", "off")
        .output()
        .expect("run datum");
    let said = [out.stdout, out.stderr].map(|b| String::from_utf8(b).unwrap());
    (out.status.code(), said.concat())
}

fn verify(source: &str) -> (Option<i32>, String) {
    datum(source, &["verify"])
}

/// `datum optimize` on the range of a parameter, `best` being `--minimize` or `--maximize`.
fn optimize(source: &str, var: &str, range: &str, best: [&str; 2]) -> (Option<i32>, String) {
    let args = ["optimize", "--var", var, "--range", range, best[0], best[1]];
    match best[1] {
        "mass" => datum(source, &[&args[..], &["--material-name", "PLA"]].concat()),
        _ => datum(source, &args),
    }
}

/// The number after `before` in what was said.
fn number(said: &str, before: &str) -> f64 {
    let told = said
        .split_once(before)
        .unwrap_or_else(|| panic!("no `{before}` in {said}"))
        .1;
    let end = told
        .find(|c: char| !c.is_ascii_digit() && c != '.' && c != '-')
        .unwrap_or(told.len());
    told[..end].parse().unwrap()
}

/// Two printed screws with hex heads of 10 mm across the flats, `gap` apart: 11.547 mm across the corners.
const SCREWS: &str = "fn screws(gap: Length, s: Length) -> Part {
    let h1 = move(rotate(printed_thread_hole(6mm, 1mm, 8mm), 1, 0, 0, 180deg), 10mm, 10mm, 12mm);
    let h2 = move(rotate(printed_thread_hole(6mm, 1mm, 8mm), 1, 0, 0, 180deg), 10mm + gap + s, 10mm, 12mm);
    let block = cut(cut(box(60mm, 20mm, 12mm), h1), h2);
    let t1 = printed_thread(6mm, 1mm, 5mm);
    let b1 = fuse(move(extrude(regular_profile(6, 10mm), 4mm, datum_z()), 0mm, 0mm, -4mm), t1);
    let t2 = printed_thread(6mm, 1mm, 5mm);
    let b2 = fuse(move(extrude(regular_profile(6, 10mm), 4mm, datum_z()), 0mm, 0mm, -4mm), t2);
    screw(h1, t1);
    screw(h2, t2);
    obligation(clearance(b1, b2) >= 3mm, fdm);
    return assembly(block, b1, b2);
}
";

// Value: protects=the best value `optimize` gives holds when it is verified, also where a printed screw
// may stop at any angle; fails_when=`optimize` measures the screws as they are drawn and calls 14 mm
// feasible, where two heads come as near as 2.45 mm when they turn (issue #144); why_new=no test ran
// `optimize` on a mechanism; seam=Emitted::discharge; no_claim=the turn envelope itself
#[test]
fn a_feasible_value_holds_when_the_screws_turn() {
    let source = |gap: f64| {
        format!("{SCREWS} fn main() {{ process fdm; emit screws(gap: {gap}mm, s: 0mm); }}")
    };
    let search = [
        "optimize",
        "--var",
        "gap",
        "--range",
        "14..16",
        "--minimize",
        "param",
    ];
    let (code, said) = datum(&source(14.0), &search);
    assert_eq!(code, Some(0), "{said}");
    let best = number(&said, "optimal gap = ");
    assert!((best - 14.547).abs() < 1e-3, "{said}");
    let (code, said) = verify(&source(best));
    assert_eq!(code, Some(0), "{said}");
    let (code, said) = verify(&source(best - 0.01));
    assert_eq!(code, Some(1), "{said}");
}

// Value: protects=what `verify` proves beside the obligations has to hold as well where `optimize` calls a
// value feasible, and the search goes on where the best value of the obligations does not pass; fails_when=
// a laser-cut plate that a beam cannot cut comes out as FEASIBLE; why_new=as above; seam=verify_design,
// OptimizeConfig::verify; no_claim=every one of those checks
#[test]
fn a_feasible_value_passes_every_check_of_verify() {
    // The kerf of 0.2 mm closes a slot that is no wider.
    let source = |slot: f64| {
        format!(
            "fn main() {{ process laser_cut {{ kerf: 0.2mm }}; emit plate(slot: {slot}mm); }}
             fn plate(slot: Length) -> Solid {{
                 return cut(box(40mm, 20mm, 3mm), move(box(slot, 10mm, 9mm), 10mm, 5mm, -3mm));
             }}"
        )
    };
    assert_eq!(
        verify(&source(1.0)).0,
        Some(0),
        "{}",
        verify(&source(1.0)).1
    );
    assert_eq!(
        verify(&source(0.1)).0,
        Some(1),
        "{}",
        verify(&source(0.1)).1
    );
    let search = [
        "optimize",
        "--var",
        "slot",
        "--range",
        "0.1..3",
        "--minimize",
        "param",
    ];
    let (code, said) = datum(&source(1.0), &search);
    assert_eq!(code, Some(0), "{said}");
    let best = number(&said, "optimal slot = ");
    let (code, said) = verify(&source(best));
    assert_eq!(code, Some(0), "{best}: {said}");
}

// Value: protects=an obligation is measured on what is emitted, whatever else stands in the source;
// fails_when=a shape after the `emit` that cannot be built leaves it INDETERMINATE (issue #145), or an
// assembly that nobody emits places the parts otherwise and passes what the emitted one violates;
// why_new=no test had a shape after the `emit`; seam=scoped_to_emitted; no_claim=-
#[test]
fn a_shape_that_nobody_emits_changes_no_verdict() {
    let glued = |unused: &str| {
        format!(
            "struct Seat {{ d: Length }}
            fn main() {{
                process fdm;
                let base = box(10mm, 10mm, 10mm);
                let b = box(10mm, 10mm, 10mm);
                let c = move(box(10mm, 10mm, 10mm), 0mm, 0mm, 40mm);
                let top = move(cylinder(1mm, 1mm, datum_z()), 5mm, 5mm, 10mm);
                let foot = move(cylinder(1mm, 1mm, datum_z()), 5mm, 5mm, 0mm);
                glue(provide(base.top, Seat {{ d: 1mm }}, top), provide(b.foot, Seat {{ d: 1mm }}, foot));
                obligation(clearance(b, c) >= 25mm, fdm);
                obligation(clearance(b, c) >= 15mm, fdm);
                emit assembly(base, b, c);
                {unused}
            }}"
        )
    };
    let plain = |unused: &str| {
        format!(
            "fn main() {{
                process fdm;
                let a = box(10mm, 10mm, 10mm);
                let b = move(box(10mm, 10mm, 10mm), 20mm, 0mm, 0mm);
                obligation(clearance(a, b) >= 15mm, fdm);
                obligation(clearance(a, b) >= 5mm, fdm);
                emit assembly(a, b);
                {unused}
            }}"
        )
    };
    for unused in [
        "",
        "let _ = box(1mm, 1mm, 1mm);",
        "let _ = cut(box(1mm, 1mm, 1mm), box(9mm, 9mm, 9mm));",
        "let _ = assembly(b, box(1mm, 1mm, 1mm));",
    ] {
        for (source, gap) in [(glued(unused), 20), (plain(unused), 10)] {
            let (code, said) = verify(&source);
            let measured = format!("measured clearance {gap}mm");
            assert!(said.contains(&measured), "{unused}\n{said}");
            assert!(
                said.contains("1 passed, 1 failed, 0 indeterminate"),
                "{said}"
            );
            assert_eq!(code, Some(1), "{said}");
        }
    }
    // A bought part is no shape, so nothing that is one is emitted then.
    let hollow = "let _ = cut(box(1mm, 1mm, 1mm), box(9mm, 9mm, 9mm));";
    let (_, said) = verify(&plain(hollow).replace("emit assembly(a, b);", "emit hex_nut(M8);"));
    assert!(
        said.contains("1 passed, 1 failed, 0 indeterminate"),
        "{said}"
    );
    // (Without connectors both parts stay where they were built, in that assembly too.)
    let (_, said) = verify(&glued("let _ = assembly(b, c);"));
    assert!(
        said.contains("1 passed, 1 failed, 0 indeterminate"),
        "{said}"
    );
}

// Value: protects=the obligations of every emitted deliverable are measured, each in its own; fails_when=
// the parts are looked up in the last one alone (issue #146: INDETERMINATE for the others), one that
// cannot be built takes the verdicts of the others with it, or is not told; why_new=no design without
// screws emitted two assemblies; seam=Poses; no_claim=-
#[test]
fn every_emitted_deliverable_is_measured() {
    let rigs = "fn rig(gap: Length, s: Length) -> Part {
            let a = box(10mm, 10mm, 10mm);
            let b = move(box(10mm, 10mm, 10mm), 10mm + gap + s, 0mm, 0mm);
            obligation(clearance(a, b) >= 0.5mm, fdm);
            return assembly(a, b);
        }";
    let main = |emits: &str| format!("{rigs} fn main() {{ process fdm; {emits} }}");
    let (one, two) = ("emit rig(gap: 1mm, s: 0mm);", "emit rig(gap: 1mm, s: 1mm);");
    let (code, said) = verify(&main(&format!("{one} {two}")));
    assert_eq!(code, Some(0), "{said}");
    assert!(said.contains("measured clearance 1mm") && said.contains("measured clearance 2mm"));
    let search = [
        "optimize",
        "--var",
        "gap",
        "--range",
        "0..5",
        "--minimize",
        "param",
    ];
    let (code, said) = datum(&main(&format!("{one} {two}")), &search);
    assert_eq!(code, Some(0), "{said}");
    assert!(
        (number(&said, "optimal gap = ") - 0.5).abs() < 1e-3,
        "{said}"
    );

    let hollow = "emit cut(box(1mm, 1mm, 1mm), box(9mm, 9mm, 9mm));";
    for emits in [format!("{one} {hollow}"), format!("{hollow} {one}")] {
        let (code, said) = verify(&main(&emits));
        assert!(
            said.contains("1 passed, 0 failed, 0 indeterminate"),
            "{said}"
        );
        assert!(said.contains("cut removed all material"), "{said}");
        assert!(said.contains("could NOT be built"), "{said}");
        assert!(!said.contains("OK: all obligations"), "{said}");
        assert_eq!(code, Some(3), "{said}");
    }
}

// Value: protects=two parts that an assembly moves differently are not measured where they are not;
// fails_when=a part of a union below a `move` is measured as if the `move` were not there: a pass at
// 40 mm for two parts that lie in one another; why_new=the tests of it had a `union` for the deliverable
// and no connector; seam=Pose::frame; no_claim=measuring them where the `move` puts them
#[test]
fn a_part_that_a_move_carries_is_not_measured_where_it_was_built() {
    let glue = "let base = move(box(10mm, 10mm, 10mm), 0mm, 0mm, 90mm);
        let lid = move(box(10mm, 10mm, 10mm), 0mm, 0mm, 100mm);
        let at = move(cylinder(1mm, 1mm, datum_z()), 5mm, 5mm, 100mm);
        glue(provide(base.top, Seat { d: 1mm }, at), provide(lid.foot, Seat { d: 1mm }, at));";
    for (glue, more) in [("", ""), (glue, "base, lid,")] {
        let source = format!(
            "struct Seat {{ d: Length }}
            fn main() {{
                process fdm;
                {glue}
                let a = box(10mm, 10mm, 10mm);
                let b = move(box(10mm, 10mm, 10mm), 0mm, 20mm, 0mm);
                let c = move(box(10mm, 10mm, 10mm), 50mm, 0mm, 0mm);
                obligation(clearance(a, c) >= 5mm, fdm);
                obligation(clearance(a, b) >= 5mm, fdm);
                emit assembly({more} move(union(a, b), 45mm, 0mm, 0mm), c);
            }}"
        );
        let (code, said) = verify(&source);
        assert!(said.contains("INDETERMINATE: clearance(a, c)"), "{said}");
        assert!(said.contains("PASS: clearance(a, b)"), "{said}");
        assert_eq!(code, Some(3), "{said}");
    }
}

// Value: protects=the weight of a part that holds reference geometry is told without it and with it, and
// passes or fails only where both do; fails_when=a field that is not made carries `>=` (issue #177), or
// hides that `<=` is exceeded; why_new=no obligation measured any; seam=discharge_physical; no_claim=
// which of the two a design means
#[test]
fn a_weight_with_reference_geometry_is_told_without_and_with_it() {
    // 1 cm³ of PLA weighs 0.01216 N, the field of 10 cm³ ten times that.
    let (_, said) = verify(
        "fn main() {
            process fdm { infill: 1.0 };
            let cube = box(10mm, 10mm, 10mm);
            let field = reference(move(box(100mm, 100mm, 1mm), 0mm, 0mm, -1mm));
            cube.material = pla;
            field.material = pla;
            let both = assembly(cube, field);
            obligation(weight(both) <= 0.01N, fdm);
            obligation(weight(both) <= 0.05N, fdm);
            obligation(weight(both) <= 0.2N, fdm);
            obligation(weight(both) >= 0.01N, fdm);
            obligation(weight(both) > 0.05N, fdm);
            obligation(weight(both) > 0.2N, fdm);
            obligation(weight(field) >= 0.1N, fdm);
            emit both;
        }",
    );
    for told in [
        "FAIL: weight(both) <= 0.01N",
        "INDETERMINATE: weight(both) <= 0.05N",
        "PASS: weight(both) <= 0.2N",
        "PASS: weight(both) >= 0.01N",
        "INDETERMINATE: weight(both) > 0.05N",
        "FAIL: weight(both) > 0.2N",
        "PASS: weight(field) >= 0.1N",
    ] {
        assert!(said.contains(told), "{told}\n{said}");
    }
    let line = said
        .lines()
        .find(|l| l.starts_with("INDETERMINATE: "))
        .unwrap();
    assert!(
        line.contains("0.0121602N") && line.contains("0.133763N"),
        "{line}"
    );
    assert!(line.contains("`field`"), "{line}");
}

// Value: protects=reference geometry stays that when it is moved, mirrored or copied after it was marked,
// alone or with the part in one group; fails_when=the field counts as made without a word, and `>=` passes
// on it, or `optimize` weighs it; why_new=the field above is moved before it is marked, or not at all;
// seam=Design::is_environment, groups_as_made; no_claim=how the group is exported
#[test]
fn reference_geometry_that_is_moved_is_not_made() {
    let mm3 = "1mm * 1mm * 1mm";
    let field = "let field = reference(move(box(10mm, 10mm, 10mm), 50mm, 0mm, 0mm));";
    let source = |all: &str| {
        format!(
            "fn part(w: Length) -> Part {{
                let a = box(w, 10mm, 10mm); {field} let all = {all};
                obligation(volume(all) >= 1500.0 * {mm3}, fdm);
                obligation(volume(all) >= 900.0 * {mm3}, fdm);
                return all;
            }}
            fn main() {{ process fdm {{ infill: 1.0 }}; emit part(w: 10mm); }}"
        )
    };
    for all in [
        "assembly(a, field)",
        "assembly(a, move(field, 60mm, 0mm, 5mm))",
        "assembly(a, mirror(field, 1, 0, 0))",
        "assembly(a, linear_pattern(field, 1, 5mm, datum_z()))",
        "move(union(a, field), 0mm, 0mm, 5mm)",
        "assembly(move(union(a, move(field, 60mm, 0mm, 5mm)), 0mm, 0mm, 40mm), box(1mm, 1mm, 1mm))",
    ] {
        let (code, said) = verify(&source(all));
        assert!(
            said.contains("1 passed, 0 failed, 1 indeterminate")
                && said.contains("without its reference geometry (`"),
            "{all}\n{said}"
        );
        assert_eq!(code, Some(3), "{all}\n{said}");
    }
    let light = source("move(union(a, field), 0mm, 0mm, 5mm)");
    let light = light.replace(
        "obligation(volume(all) >= 1500.0",
        "obligation(volume(a) <= 2500.0",
    );
    let light = light.replace("volume(a)", "volume(all)");
    let (code, said) = optimize(&light, "w", "9.5..20", ["--minimize", "mass"]);
    assert_eq!(code, Some(0), "{said}");
    // 950 mm³ of PLA, without the field.
    assert!((number(&said, "mass = ") - 1.178).abs() < 1e-3, "{said}");
    assert!(
        said.contains("not weighed: `field` (reference geometry)"),
        "{said}"
    );
}

// Value: protects=a search that the compiler stops says so, with the error and its place, and one whose
// better values are only not known does not call its answer the best; fails_when=the reader looks for a
// tight obligation while a semicolon is missing (issue #99), or takes 8.39 mm for the largest width
// (issue #147); why_new=every design above compiles, or is open everywhere; seam=
// NoFeasibleReason::NoneCompiles, OptimumPoint::open; no_claim=-
#[test]
fn what_the_answer_does_not_cover_is_said() {
    let search = [
        "optimize",
        "--var",
        "w",
        "--range",
        "5..20",
        "--maximize",
        "param",
    ];
    let (code, said) = datum(
        "fn part(w: Length) -> Solid { return box(w, 10mm, 10mm) }
        fn main() { process fdm; emit part(w: 10mm); }",
        &search,
    );
    assert_eq!(code, Some(1), "{said}");
    assert!(
        said.contains("E0002") && said.contains("main.datum:1:"),
        "{said}"
    );
    assert!(
        said.contains("does not compile at any of the 16") && !said.contains("obligation"),
        "{said}"
    );

    let light = |infill: &str| {
        format!(
            "fn part(w: Length) -> Solid {{
                let p = box(w, 10mm, 10mm);
                p.material = pla;
                obligation(weight(p) <= 0.0102N, fdm);
                return p;
            }}
            fn main() {{ process fdm {{ infill: {infill} }}; emit part(w: 8mm); }}"
        )
    };
    let (code, said) = datum(&light("0.2"), &search);
    assert_eq!(code, Some(0), "{said}");
    assert!(
        (number(&said, "best known w = ") - 8.388).abs() < 1e-3,
        "{said}"
    );
    assert!(
        said.contains("not known: w = ") && !said.contains("optimal"),
        "{said}"
    );
    // Printed solid it is known: the next one is too heavy.
    let (code, said) = datum(&light("1.0"), &search);
    assert_eq!(code, Some(0), "{said}");
    assert!(
        (number(&said, "optimal w = ") - 8.388).abs() < 1e-3,
        "{said}"
    );
    assert!(!said.contains("not known"), "{said}");
}

// Value: protects=the lightest value is found where the feasible ones end just beside an end of the range,
// and the heaviest where two solids just touch; fails_when=the look beside the end falls into the gap and
// the end is told (issue #174: 2.600 g for 2.548 g), or the micrometre before the contact, where the shared
// volume is only bounded, leaves all open (issue #175); why_new=the masses of the other tests are known at
// every value, and feasible; seam=optimize::mass::closer; no_claim=a gap within a sixteenth of a step
#[test]
fn the_best_mass_beside_a_gap_and_at_a_contact_is_found() {
    let best = |part: &str, range: &str, best: &str| {
        let source = format!("{part} fn main() {{ process fdm; emit part(w: 8mm); }}");
        let args = ["optimize", "--var", "w", "--range", range, best, "mass"];
        let (code, said) = datum(&source, &[&args[..], &["--material-name", "ABS"]].concat());
        assert_eq!(code, Some(0), "{said}");
        (number(&said, "optimal w = "), number(&said, "mass = "))
    };
    let gap = "fn part(w: Length) -> Solid {
        require(max(5.5mm - w, w - 16mm) > 0mm);
        return box(max(30mm - w, 12.05mm + 1.2 * w), 10mm, 10mm);
    }";
    let (at, mass) = best(&gap.replace("8mm", "5mm"), "5..20", "--minimize");
    assert!(
        (at - 5.5).abs() < 1e-3 && (mass - 2.548).abs() < 1e-3,
        "{at} {mass}"
    );
    let touch = "fn part(w: Length) -> Solid {
        let next = box(15mm - 0.5 * w, 10mm, 10mm);
        return union(box(10mm, 10mm, 10mm), move(next, w, 0mm, 0mm));
    }";
    let (at, mass) = best(touch, "5..15", "--maximize");
    assert!(
        (at - 10.0).abs() < 1e-9 && (mass - 2.08).abs() < 1e-6,
        "{at} {mass}"
    );
}

// Value: protects=a part and a moved copy of it are two parts, each measured where it is, and a pass that
// leaves out a third one says so; fails_when=`clearance(a, b)` with `b = move(a, …)` is INDETERMINATE since
// `a` is also below the `move`; why_new=no test measured a part against its copy; seam=Frame::Member;
// no_claim=the copies nobody names
#[test]
fn a_part_and_its_moved_copy_are_measured() {
    for (join, base) in [("union", ""), ("assembly", ""), ("assembly", "base, lid,")] {
        let source = |more: &str| {
            format!(
                "struct Seat {{ d: Length }}
                fn main() {{
                    process fdm;
                    let base = move(box(10mm, 10mm, 10mm), 0mm, 0mm, 80mm);
                    let lid = move(box(10mm, 10mm, 10mm), 0mm, 0mm, 90mm);
                    let at = move(cylinder(1mm, 1mm, datum_z()), 5mm, 5mm, 90mm);
                    {}
                    let a = box(10mm, 10mm, 10mm);
                    let b = move(a, 25mm, 0mm, 0mm);
                    obligation(clearance(a, b) >= 5mm, fdm);
                    obligation(clearance(b, a) >= 20mm, fdm);
                    emit {join}({base} a, b{more});
                }}",
                match base {
                    "" => "",
                    _ => "glue(provide(base.top, Seat { d: 1mm }, at), provide(lid.foot, Seat { d: 1mm }, at));",
                }
            )
        };
        let copied = "also holds a copy of an operand";
        let (code, said) = verify(&source(""));
        assert_eq!(code, Some(1), "{said}");
        assert!(
            said.contains("1 passed, 1 failed, 0 indeterminate"),
            "{said}"
        );
        assert!(
            said.contains("measured clearance 15mm") && !said.contains(copied),
            "{said}"
        );
        let (_, said) = verify(&source(", move(a, 12mm, 0mm, 0mm)"));
        assert!(
            said.contains("1 passed, 1 failed, 0 indeterminate"),
            "{said}"
        );
        assert!(said.contains(copied), "{said}");
    }
}

// Value: protects=what one deliverable violates FAILS whatever another one leaves open, and what one
// leaves open is no pass; fails_when=the first deliverable that moves the two operands apart ends the
// measuring (exit 3 for two boxes that enter each other), or is left out; why_new=no design had both kinds
// of deliverables; seam=Poses::pose_by_pose; no_claim=-
#[test]
fn a_violation_in_one_deliverable_is_told_whatever_is_open_in_another() {
    for swapped in [false, true] {
        let mut emits = [
            "emit assembly(a, b);",
            "emit assembly(move(union(a, c), 45mm, 0mm, 0mm), b);",
        ];
        if swapped {
            emits.reverse();
        }
        let (code, said) = verify(&format!(
            "fn main() {{
                process fdm;
                let a = box(10mm, 10mm, 10mm);
                let b = move(box(10mm, 10mm, 10mm), 12mm, 0mm, 0mm);
                let c = move(box(10mm, 10mm, 10mm), 0mm, 0mm, 60mm);
                obligation(clearance(a, b) >= 5mm, fdm);
                obligation(clearance(a, b) >= 1mm, fdm);
                {}
            }}",
            emits.concat()
        ));
        for told in [
            "FAIL: clearance(a, b) >= 5mm",
            "INDETERMINATE: clearance(a, b) >= 1mm",
        ] {
            assert!(said.contains(told), "{told}\n{said}");
        }
        assert_eq!(code, Some(1), "{said}");
    }
}

/// Boxes of 10 mm: `q` at 0 to 10, `c` at 15 to 25, `far` well away from both.
const BOXES: &str = "let q = box(10mm, 10mm, 10mm);
    let c = move(box(10mm, 10mm, 10mm), 15mm, 0mm, 0mm);
    let far = move(box(10mm, 10mm, 10mm), 0mm, 0mm, 70mm);";

// Value: protects=an obligation is measured only on what is emitted as it is: no pass on a copy that nobody
// emits, on a blank from which the deliverable was cut, or on a union whose parts the deliverable moves
// apart, and the report says which operand it is and what to name; fails_when=such an operand is measured
// where it was built: 5 mm for two boxes that lie in one another; why_new=every operand of the tests above
// was a member of a deliverable; seam=deliverable_frames, Poses::standing; no_claim=measuring the emitted
// shape instead
#[test]
fn a_shape_that_is_not_emitted_as_it_is_is_not_measured() {
    let moved = [
        "assembly(move(q, 10mm, 0mm, 0mm), c)",
        "union(move(q, 10mm, 0mm, 0mm), c)",
    ];
    let mut designs: Vec<(String, &str, &str)> = Vec::new();
    for copy in [
        "cut(q, move(box(2mm, 2mm, 2mm), 4mm, 4mm, 8mm))",
        "intersect(q, box(10mm, 10mm, 9mm))",
        "fuse(q, move(box(2mm, 2mm, 2mm), 4mm, 4mm, 9mm))",
        "fillet(q, 1mm)",
        "chamfer(q, 1mm)",
        "move(q, 0mm, 0mm, 1mm)",
        "rotate(q, 0, 0, 1, 90deg)",
        "union(q, far)",
        "union(far, fillet(q, 1mm))",
    ] {
        for emit in moved {
            designs.push((format!("let x = {copy};"), "clearance(x, c) >= 1mm", emit));
        }
    }
    for blank in [
        "cut(q, move(box(9mm, 20mm, 20mm), 5mm, -5mm, -5mm))",
        "intersect(q, box(5mm, 50mm, 50mm))",
    ] {
        for emit in ["assembly(finished, c)", "union(finished, c)"] {
            let made = format!("let finished = {blank};");
            designs.push((made.clone(), "clearance(q, c) <= 6mm", emit));
            designs.push((made, "volume(q) >= 900.0 * 1mm * 1mm * 1mm", emit));
        }
    }
    for emit in [
        "assembly(q, move(c, -10mm, 0mm, 0mm))",
        "union(q, move(c, -10mm, 0mm, 0mm))",
    ] {
        designs.push((
            "let x = union(q, c);".into(),
            "interference(x) <= 0.0",
            emit,
        ));
        designs.push((
            "let x = union(c, fillet(q, 1mm));".into(),
            "interference(x) <= 0.0",
            emit,
        ));
        designs.push((
            "let x = union(q, c);".into(),
            "volume(x) >= 1900.0 * 1mm * 1mm * 1mm",
            emit,
        ));
    }
    for (made, claim, emit) in designs {
        let source = format!(
            "fn main() {{ process fdm; {BOXES} {made} obligation({claim}, fdm); emit {emit}; }}"
        );
        let (code, said) = verify(&source);
        let open = format!("INDETERMINATE: {})", claim.split(')').next().unwrap());
        assert!(said.contains(&open), "{source}\n{said}");
        assert_eq!(code, Some(3), "{source}\n{said}");
    }
    // A piece of a part that a connector moves: built at 15 mm, emitted on top of `q`.
    let seated = "let nub = move(box(2mm, 2mm, 2mm), 24mm, 4mm, 4mm); let lid = fuse(c, nub);
        glue(provide(q.top, Seat { d: 1mm }, move(cylinder(1mm, 1mm, datum_z()), 5mm, 5mm, 10mm)),
            provide(lid.foot, Seat { d: 1mm }, move(cylinder(1mm, 1mm, datum_z()), 20mm, 5mm, 0mm)));
        let both = union(c, far);";
    for claim in [
        "clearance(c, q) >= 4mm",
        "clearance(nub, q) >= 9mm",
        "clearance(both, q) >= 4mm",
    ] {
        let (code, said) = verify(&format!(
            "struct Seat {{ d: Length }}
            fn main() {{ process fdm; {BOXES} {seated} obligation({claim}, fdm); emit assembly(q, lid, far); }}"
        ));
        assert!(
            said.contains("0 passed, 0 failed, 1 indeterminate"),
            "{claim}\n{said}"
        );
        assert_eq!(code, Some(3), "{claim}\n{said}");
    }
    let (_, said) = verify(&format!(
        "fn main() {{ process fdm; {BOXES}
            let finished = cut(q, move(box(2mm, 2mm, 2mm), 4mm, 4mm, 8mm));
            obligation(clearance(q, c) >= 1mm, fdm);
            emit assembly(finished, c); }}"
    ));
    assert!(
        said.contains("`q` is not in the emitted deliverable as it is")
            && said.contains("name `finished`, which is emitted, instead"),
        "{said}"
    );
}

// Value: protects=what is emitted as it is stays measured: below a `move`, as a union of members that
// nobody emits, a body of its own beside the deliverable, and a part and its copy, which may be emitted by
// itself as well; fails_when=the rule above takes them for something else, as a pair whose copy is also
// emitted alone; why_new=as above; seam=beside, Poses::is_free;
// no_claim=-
#[test]
fn what_is_emitted_as_it_is_is_measured() {
    for (made, claim, emit) in [
        (
            "let x = union(q, far);",
            "clearance(x, c)",
            "assembly(q, c, far)",
        ),
        (
            "let x = union(q, far);",
            "clearance(x, c)",
            "union(move(union(c, x), 0mm, 9mm, 0mm), box(1mm, 1mm, 1mm))",
        ),
        (
            "let x = union(q, c);",
            "clearance(q, c)",
            "union(far, move(x, 0mm, 9mm, 0mm))",
        ),
        // A keep-out body, in a design in which nothing is put together.
        ("let room = c;", "clearance(q, room)", "q"),
        (
            "let x = move(q, -15mm, 0mm, 0mm);",
            "clearance(q, x)",
            "assembly(q, x); emit x",
        ),
        (
            "let x = move(q, -15mm, 0mm, 0mm);",
            "clearance(q, x)",
            "assembly(q, x); emit q; emit x",
        ),
        (
            "let x = move(q, -15mm, 0mm, 0mm);",
            "clearance(q, x)",
            "q; emit x",
        ),
        // Made with an impression of both.
        (
            "let jig = cut(cut(box(60mm, 30mm, 5mm), q), c);",
            "clearance(q, c)",
            "assembly(q, c); emit jig",
        ),
    ] {
        let source = format!(
            "fn main() {{ process fdm; {BOXES} {made}
                obligation({claim} >= 4mm, fdm); obligation({claim} >= 6mm, fdm);
                emit {emit}; }}"
        );
        let (code, said) = verify(&source);
        assert!(
            said.contains("1 passed, 1 failed, 0 indeterminate")
                && said.contains("measured clearance 5mm"),
            "{source}\n{said}"
        );
        assert_eq!(code, Some(1), "{source}\n{said}");
    }
}

// Value: protects=only the part that a pocket is made for is seated in it: any other one is measured where it
// is emitted, whichever of the two is named first; fails_when=a box beside the tray is taken where the plug
// goes, and `>= 5mm` passes for one that is moved into the tray; why_new=no test held a pocket against
// anything but its plug; seam=Design::is_fit_pair; no_claim=the seat itself (cli_build)
#[test]
fn only_its_own_part_is_seated_in_a_pocket() {
    let dir = tempfile::tempdir().unwrap();
    let plug = "fn main() { emit cylinder(20mm, 15mm, datum_z()); }";
    std::fs::write(dir.path().join("plug.datum"), plug).unwrap();
    let run = |args: &[&str]| {
        let mut datum = Command::new(env!("CARGO_BIN_EXE_datum"));
        let datum = datum.args(args).current_dir(dir.path());
        let out = datum.env("DATUM_GATE_CACHE", "off").output().unwrap();
        String::from_utf8(out.stdout).unwrap() + &String::from_utf8(out.stderr).unwrap()
    };
    let said = run(&["build", "plug.datum", "-o", "plug.step"]);
    assert!(dir.path().join("plug.step").exists(), "{said}");
    for (emit, told) in [
        // 20 mm beside the tray. (Two of the obligations are the pocket's own.)
        ("assembly(pocket, c)", "6 passed, 2 failed, 0 indeterminate"),
        ("pocket; emit c", "6 passed, 2 failed, 0 indeterminate"),
        (
            "assembly(pocket, move(c, -25mm, 0mm, 0mm))",
            "4 passed, 0 failed, 4 indeterminate",
        ),
    ] {
        let source = format!(
            "import_geometry plug \"plug.step\";
            fn main() {{
                process fdm;
                let pocket = pocket_to_fit(box(60mm, 40mm, 25mm), plug.mate_outer, g6);
                let c = move(box(10mm, 10mm, 10mm), 80mm, 0mm, 0mm);
                obligation(clearance(pocket, c) >= 5mm, fdm);
                obligation(clearance(c, pocket) >= 5mm, fdm);
                obligation(clearance(pocket, c) >= 30mm, fdm);
                obligation(clearance(c, pocket) >= 30mm, fdm);
                obligation(clearance(pocket, plug) >= 0mm, fdm);
                obligation(clearance(pocket, plug) <= 5mm, fdm);
                emit {emit};
            }}"
        );
        std::fs::write(dir.path().join("main.datum"), source).unwrap();
        let said = run(&["verify", "main.datum"]);
        assert!(said.contains(told), "{emit}\n{said}");
    }
}

// Value: protects=a part, or some of the parts, of a machine that is emitted by itself as well says nothing of
// what the whole machine has to keep; fails_when=`emit machine; emit lid;` leaves the obligations on the machine
// INDETERMINATE since the second deliverable has only one member of it; why_new=the operands above are single
// parts; seam=Held::standing_in; no_claim=-
#[test]
fn a_part_of_a_machine_may_be_emitted_by_itself_as_well() {
    let glue = "glue(provide(base.top, Seat { d: 1mm }, move(cylinder(1mm, 1mm, datum_z()), 5mm, 5mm, 10mm)),
        provide(lid.foot, Seat { d: 1mm }, move(cylinder(1mm, 1mm, datum_z()), 5mm, 5mm, 0mm)));";
    for glue in ["", glue] {
        for more in [
            "emit lid;",
            "emit post; emit base;",
            "emit move(cut(lid, move(post, 0mm, -20mm, 5mm)), 0mm, 0mm, 1mm);",
        ] {
            let source = format!(
                "struct Seat {{ d: Length }}
                fn main() {{
                    process fdm;
                    let base = box(10mm, 10mm, 10mm);
                    let lid = move(box(10mm, 10mm, 10mm), 0mm, 0mm, 0mm);
                    let post = move(box(10mm, 10mm, 20mm), 0mm, 25mm, 0mm);
                    {glue}
                    let machine = union(base, lid, post);
                    let feet = union(base, post);
                    obligation(interference(feet) <= 0.5, fdm);
                    obligation(interference(machine) <= 1000.5, fdm);
                    obligation(interference(machine) >= 1000.5, fdm);
                    emit machine;
                    {more}
                }}"
            );
            let (code, said) = verify(&source);
            assert!(
                said.contains("2 passed, 1 failed, 0 indeterminate"),
                "{source}\n{said}"
            );
            assert_eq!(code, Some(1), "{source}\n{said}");
        }
    }
}

// Value: protects=the first line says `best known` exactly where a better value is INDETERMINATE: also one
// that only the search for the end of the feasible values comes by, none on the other side of the answer,
// and none that another check of `verify` proves wrong; fails_when=8.388 mm is `optimal` although 8.39 mm
// is open, 7 mm is not the best since 14 mm is open, or a slot is open that the kerf closes; why_new=the
// open values of the other tests are many, and larger; seam=optimize::is_open; no_claim=an open value that
// no search comes by
#[test]
fn a_better_value_is_open_only_where_it_is() {
    let narrow = "fn part(w: Length) -> Solid {
            require(w < 8.394mm);
            let p = box(w, 10mm, 10mm);
            p.material = pla;
            obligation(weight(p) <= 0.0102N, fdm);
            return p;
        }
        fn main() { process fdm { infill: 0.2 }; emit part(w: 8mm); }";
    for what in ["param", "mass"] {
        let (code, said) = optimize(narrow, "w", "5..20", ["--maximize", what]);
        assert_eq!(code, Some(0), "{said}");
        assert!(
            (number(&said, "best known w = ") - 8.388).abs() < 1e-3,
            "{said}"
        );
        let open = number(&said, "not known: w = ");
        assert!(
            8.388 < open && open < 8.394 && said.contains("would be better"),
            "{said}"
        );
    }

    // Open at 14 mm alone, where the gap is as large as the bound.
    let gap = "fn rig(w: Length) -> Part {
            let a = box(10mm, 10mm, 10mm);
            let b = move(box(10mm, 10mm, 10mm), 10mm + max(w - 9mm, 1mm), 0mm, 0mm);
            obligation(clearance(a, b) <= 5mm, fdm);
            return assembly(a, b);
        }
        fn main() { process fdm; emit rig(w: 8mm); }";
    let (code, said) = optimize(gap, "w", "7..22", ["--minimize", "param"]);
    assert_eq!(code, Some(0), "{said}");
    assert!(
        said.contains("optimal w = 7mm") && !said.contains("not known"),
        "{said}"
    );
    let (code, said) = optimize(gap, "w", "7..22", ["--maximize", "param"]);
    assert_eq!(code, Some(0), "{said}");
    assert!(
        (number(&said, "optimal w = ") - 14.0).abs() < 1e-3,
        "{said}"
    );

    // The kerf closes the slot below w = 1 mm, whatever the obligation says there.
    let slot = "fn plate(w: Length) -> Part {
            let p = cut(box(40mm, 20mm, 3mm), move(box(w * 0.2, 10mm, 9mm), 10mm, 5mm, -3mm));
            let all = assembly(p, reference(move(box(5mm, 2mm, 3mm), 100mm, 0mm, 0mm)));
            obligation(volume(all) <= 2424.0 * 1mm * 1mm * 1mm, laser_cut);
            return all;
        }
        fn main() { process laser_cut { kerf: 0.2mm }; emit plate(w: 1.5mm); }";
    let (code, said) = optimize(slot, "w", "0.1..4", ["--minimize", "param"]);
    assert_eq!(code, Some(0), "{said}");
    assert!((number(&said, "optimal w = ") - 1.0).abs() < 1e-3, "{said}");
    assert!(!said.contains("not known"), "{said}");
    // One of the 16 values is the bound itself.
    for (op, range, best) in [(">=", "0..15", "--minimize"), ("<=", "1..16", "--maximize")] {
        let rig = format!(
            "fn rig(gap: Length) -> Part {{
                let a = box(10mm, 10mm, 10mm);
                let b = move(box(10mm, 10mm, 10mm), 10mm + gap, 0mm, 0mm);
                obligation(clearance(a, b) {op} 5mm, fdm);
                return assembly(a, b);
            }}
            fn main() {{ process fdm; emit rig(gap: 6mm); }}"
        );
        let (code, said) = optimize(&rig, "gap", range, [best, "param"]);
        assert_eq!(code, Some(0), "{said}");
        assert!(
            (number(&said, "optimal gap = ") - 5.0).abs() < 1e-3,
            "{said}"
        );
        assert!(!said.contains("not known"), "{said}");
    }
    // At none of these values does `verify` leave it open.
    let (code, said) = optimize(slot, "w", "0.1..0.9", ["--minimize", "param"]);
    assert_eq!(code, Some(1), "{said}");
}

// Value: protects=what is said of values that were not tried, or of a mass that is known only between two
// bounds, is no more than is known; fails_when=`no value of the range compiles` of a range in which 5.5 mm
// does, or `would be better` of a mass that may be larger; why_new=no other design has either; seam=
// NoFeasibleReason::describe, OpenValue::better; no_claim=-
#[test]
fn no_more_is_said_than_is_known() {
    let between = "fn part(w: Length) -> Solid {
            require(w > 5.2mm);
            require(w < 5.8mm);
            return box(w, 10mm, 10mm);
        }
        fn main() { process fdm; emit part(w: 5.5mm); }";
    let (code, said) = optimize(between, "w", "5..20", ["--maximize", "param"]);
    assert_eq!(code, Some(1), "{said}");
    assert!(
        said.contains("E0402")
            && said.contains("does not compile at any of the 16 evenly spaced values of the range"),
        "{said}"
    );
    // Three boxes in one place: 2000 to 3000 mm³. Above 10 mm the beam `long` is open, too: it is as long as
    // it may be.
    let bounds = "fn part(w: Length) -> Part {
            let long = box(20mm, 10mm, 10mm);
            let a = union(long, move(box(20mm, 10mm, 10mm), 5mm, 0mm, 0mm),
                move(box(20mm, 10mm, 10mm), 10mm, 0mm, 0mm),
                move(box(30mm - w, 30mm, 30mm), 50mm, 0mm, 0mm));
            let b = move(box(10mm, 10mm, 10mm), 0mm, 0mm, 10mm + max(12mm - w, 2mm));
            obligation(clearance(long, b) >= 2mm, fdm);
            return assembly(a, b);
        }
        fn main() { process fdm; emit part(w: 5mm); }";
    let (code, said) = optimize(bounds, "w", "5..20", ["--minimize", "mass"]);
    assert_eq!(code, Some(0), "{said}");
    assert!(
        said.contains("best known w = ") && said.contains("could be better"),
        "{said}"
    );
}

/// Numbers that are the same in every run.
struct Random(u64);

impl Random {
    fn below(&mut self, n: usize) -> usize {
        self.0 = self
            .0
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        ((self.0 >> 33) % n as u64) as usize
    }

    fn of<T: Copy>(&mut self, all: &[T]) -> T {
        all[self.below(all.len())]
    }
}

/// What an obligation comes to whose value lies between `low` and `high`: its place in [`Tally`].
fn decided(low: f64, high: f64, at_most: bool, bound: f64) -> usize {
    let holds = |v: f64| (v < bound) == at_most;
    match (holds(low), holds(high)) {
        (true, true) => 0,
        (false, false) => 1,
        _ => 2,
    }
}

/// How many obligations pass, fail and are not decided.
type Tally = [usize; 3];

/// The weight of 1 mm³ of PLA, in N.
const PLA: f64 = 1.24e-9 * 9806.65;

/// A design with one to three deliverables, each in its own place and pose, and shapes that nobody emits.
struct Made {
    source: String,
    /// What its obligations come to; `None` where the compiler rejects it.
    tally: Option<Tally>,
    /// Whether everything it emits can be built.
    built: bool,
}

/// The design of this number with its parameter `gap`.
fn random_design(seed: usize, gap: f64) -> Made {
    let mut random = Random(seed as u64 * 7919 + 13);
    let r = &mut random;
    let infill = r.of(&[0.2, 1.0]);
    let mut main = format!("process fdm {{ infill: {infill:.1} }};\n");
    let mut functions = String::from("struct Seat { d: Length }\n");
    let mut tally = Tally::default();
    let mut accepted = true;
    let unused = [
        "",
        "let _ = box(3mm, 3mm, 3mm);",
        "let _ = cut(box(1mm, 1mm, 1mm), box(9mm, 9mm, 9mm));",
        "let _ = assembly(box(3mm, 3mm, 3mm), move(box(4mm, 4mm, 4mm), 1mm, 1mm, 1mm));",
        "let _ = reference(move(cylinder(9mm, 9mm, datum_z()), 90mm, 0mm, 0mm));",
    ];
    let hollow = "emit cut(box(1mm, 1mm, 1mm), box(9mm, 9mm, 9mm));\n";
    let (hollow_first, hollow_last) = (r.below(16) == 0, r.below(16) == 0);
    if hollow_first {
        main += hollow;
    }
    for i in 0..1 + r.below(3) {
        let s = r.below(4) as f64;
        let mut limits = String::new();
        let apart = gap + s;
        // Mostly bounds that hold; none is met within less than 0.2 mm.
        let (at_least, at_most) = match r.below(6) {
            0 => (r.below(9) as f64 + 0.3, 90.3),
            1 => (0.3, r.below(9) as f64 + 0.3),
            _ => (0.3, 90.3),
        };
        let clearance = |a: &str, b: &str, tally: &mut Tally| {
            tally[decided(apart, apart, false, at_least)] += 1;
            tally[decided(apart, apart, true, at_most)] += 1;
            format!(
                "obligation(clearance({a}, {b}) >= {at_least:.1}mm, fdm);
                obligation(clearance({b}, {a}) <= {at_most:.1}mm, fdm);\n"
            )
        };
        let (shapes, obligations, result) = match r.below(8) {
            // Two parts as they were built, the second one as wide as the gap; and what they weigh.
            0..=2 => {
                let (field, solid) = (r.below(3) == 0, r.below(3) == 0);
                let (a, b) = (1000.0, 100.0 * (2.0 + apart));
                let made = |v: f64, solid: bool| if solid || infill == 1.0 { v } else { 0.0 };
                let weight = r.of(&[0.0132, 0.0165, 0.0189, 0.0301, 0.4]);
                let at_most = r.below(3) > 0;
                // Sometimes the compiler rejects what is a little more than so heavy.
                let limit = (weight / PLA - a) / 100.0 - 2.0 + r.of(&[0.003, 0.02, 0.7]);
                if r.below(2) == 0 && limit > 1.0 {
                    limits += &format!("require(gap + s < {limit:.4}mm);\n");
                    accepted &= apart < (limit * 1e4).round() / 1e4;
                }
                let low = made(a, solid) + made(b, false);
                let with = |more: f64| {
                    let (low, high) = (low + made(more, false), a + b + more);
                    decided(low * PLA, high * PLA, at_most, weight)
                };
                let both = [with(0.0), with(if field { 9000.0 } else { 0.0 })];
                let mut told = clearance("a", "b", &mut tally);
                tally[if both[0] == both[1] { both[0] } else { 2 }] += 1;
                let op = if at_most { "<=" } else { ">=" };
                told += &format!("obligation(weight(all) {op} {weight}N, fdm);");
                let mut shapes = "let a = box(10mm, 10mm, 10mm);
                    let b = move(box(2mm + gap + s, 10mm, 10mm), 10mm + gap + s, 0mm, 0mm);
                    let field = reference(move(box(30mm, 30mm, 10mm), 0mm, 0mm, -20mm));
                    a.material = pla; b.material = pla; field.material = pla;\n"
                    .to_string();
                if solid {
                    shapes += "a.process = fdm { infill: 1.0 };\n";
                }
                shapes += match field {
                    true => "let all = assembly(a, b, field);",
                    false => "let all = assembly(a, b);",
                };
                (shapes, told, "all".to_string())
            }
            // A part that a connector sets on another one, below a third.
            3 => (
                "let base = box(10mm, 10mm, 10mm);
                let a = box(10mm, 10mm, 10mm);
                let b = move(box(10mm, 10mm, 10mm), 0mm, 0mm, 20mm + gap + s);
                let top = move(cylinder(1mm, 1mm, datum_z()), 5mm, 5mm, 10mm);
                let foot = move(cylinder(1mm, 1mm, datum_z()), 5mm, 5mm, 0mm);
                glue(provide(base.top, Seat { d: 1mm }, top), provide(a.foot, Seat { d: 1mm }, foot));
                let both = union(base, a);"
                    .to_string(),
                clearance(r.of(&["a", "both"]), "b", &mut tally),
                "assembly(base, a, b)".to_string(),
            ),
            // Two parts that are moved together, and one that is not.
            4 => {
                let mut told = clearance("a", "b", &mut tally);
                if r.below(2) == 0 {
                    tally[2] += 1;
                    told += "obligation(clearance(a, c) >= 5mm, fdm);";
                }
                (
                    "let a = box(10mm, 10mm, 10mm);
                    let b = move(box(10mm, 10mm, 10mm), 10mm + gap + s, 0mm, 0mm);
                    let c = move(box(10mm, 10mm, 10mm), 0mm, 0mm, 60mm);"
                        .to_string(),
                    told,
                    "assembly(move(union(a, b), 0mm, 0mm, 55mm), c)".to_string(),
                )
            }
            // A part and its copy, joined in two ways.
            5 | 6 => (
                "let a = box(10mm, 10mm, 10mm);
                let b = move(a, 0mm, 10mm + gap + s, 0mm);"
                    .to_string(),
                clearance("a", "b", &mut tally),
                r.of(&["assembly(a, b)", "assembly(union(a, b), box(1mm, 1mm, 1mm))"])
                    .to_string(),
            ),
            // One that the compiler rejects up to 2.5 mm.
            _ => {
                accepted &= apart > 2.5;
                (
                    "require(gap + s > 2.5mm);
                    let a = cylinder(10mm, 10mm, datum_z());
                    let b = move(cylinder(10mm, 10mm, datum_z()), 0mm, 0mm, 10mm + gap + s);"
                        .to_string(),
                    clearance("a", "b", &mut tally),
                    "assembly(a, b)".to_string(),
                )
            }
        };
        functions += &format!(
            "fn rig{i}(gap: Length, s: Length) -> Part {{
                {limits}{shapes}\n{obligations}\n{}\nlet made = {result};\n{}\nreturn made;\n}}\n",
            r.of(&unused),
            r.of(&unused)
        );
        main += &format!(
            "{}\nemit rig{i}(gap: {gap}mm, s: {s:.0}mm);\n",
            r.of(&unused)
        );
    }
    main += r.of(&unused);
    let glued = functions.contains("glue(");
    // Sometimes nothing in the design is put together, only grouped.
    let grouped = !glued && r.below(3) == 0;
    if grouped {
        functions = functions.replace("assembly(", "union(");
        main = main.replace("assembly(", "union(");
    }
    if r.below(2) == 0 {
        main += &random_parts(r, glued, grouped, &mut tally);
    }
    if hollow_last {
        main += hollow;
    }
    Made {
        source: format!("{functions}fn main() {{\n{main}\n}}\n"),
        tally: accepted.then_some(tally),
        built: !(hollow_first || hollow_last),
    }
}

/// What a deliverable does with one of the parts `p`, `q`, `r`.
#[derive(Clone, Copy, PartialEq)]
enum Use {
    /// It has nothing of it.
    Nothing,
    /// It has it where it was built.
    Plain,
    /// It has it, moved: with all others of the same number.
    Moved(usize),
    /// It has something made from it.
    Changed,
}

/// Three boxes 4 mm apart, one to three deliverables that hold them as they are, moved, cut or not at all,
/// and obligations on two of them, on one alone, on a union or a copy that nobody emits. `glued`: a connector
/// places something in the design; `grouped`: neither that nor an `assembly`.
fn random_parts(r: &mut Random, glued: bool, grouped: bool, tally: &mut Tally) -> String {
    const PARTS: [&str; 3] = ["p", "q", "r"];
    let mut deliverables: Vec<[Use; 3]> = Vec::new();
    let mut emits = String::new();
    // (A solid that touches none of the others, so that there are two of them.)
    let nub = "move(box(1mm, 1mm, 1mm), 0mm, 0mm, 90mm)";
    for _ in 0..1 + r.below(3) {
        let mut uses = [Use::Nothing; 3];
        for part in &mut uses {
            *part = match r.below(8) {
                0..=3 => Use::Plain,
                4 => Use::Moved(0),
                5 => Use::Moved(1),
                6 => Use::Changed,
                _ => Use::Nothing,
            };
        }
        let mut members = vec![nub.to_string()];
        for (part, name) in uses.iter().zip(PARTS) {
            match part {
                Use::Plain => members.push(name.to_string()),
                Use::Changed => members.push(match r.below(3) {
                    0 => format!("cut({name}, drill)"),
                    1 => format!("fillet({name}, 1mm)"),
                    _ => format!("move(intersect({name}, room), 0mm, 0mm, 1mm)"),
                }),
                _ => {}
            }
        }
        for group in 0..2 {
            let moved = uses.iter().zip(PARTS);
            let moved = moved.filter(|(part, _)| **part == Use::Moved(group));
            let moved: Vec<&str> = moved.map(|(_, name)| name).collect();
            match moved[..] {
                [] => {}
                [one] => members.push(format!("move({one}, 0mm, 0mm, {}mm)", 20 + 15 * group)),
                _ => members.push(format!(
                    "move(union({}), 0mm, 0mm, {}mm)",
                    moved.join(", "),
                    20 + 15 * group
                )),
            }
        }
        // A copy beside the part is one more part.
        if uses[0] == Use::Plain && r.below(4) == 0 {
            members.push("move(p, 0mm, 0mm, 60mm)".to_string());
        }
        let join = match grouped {
            true => "union",
            false => r.of(&["assembly", "union"]),
        };
        emits += &format!("emit {join}({});\n", members.join(", "));
        deliverables.push(uses);
    }
    let mut told = "let p = box(10mm, 10mm, 10mm);
        let q = move(box(10mm, 10mm, 10mm), 0mm, 14mm, 0mm);
        let r = move(box(10mm, 10mm, 10mm), 0mm, 28mm, 0mm);
        let drill = move(box(2mm, 40mm, 2mm), 4mm, -1mm, 8mm);
        let room = box(9mm, 60mm, 60mm);
        let group = union(p, q);
        let copy = move(p, 0mm, 0mm, 1mm);\n"
        .to_string();
    // The operands, the parts each is of, whether it is emitted as it is where these are, and the distance.
    let (a, b, of, whole, apart): (_, _, &[usize], _, f64) = r.of(&[
        ("p", "q", &[0, 1][..], true, 4.0),
        ("q", "r", &[1, 2], true, 4.0),
        ("p", "r", &[0, 2], true, 18.0),
        ("group", "r", &[0, 1, 2], true, 4.0),
        ("copy", "q", &[0, 1], false, 4.0),
        ("p", "p", &[0], true, 0.0),
        ("group", "group", &[0, 1], true, 0.0),
    ]);
    // (An operand is of the parts that come before the other one's.)
    let first: &[usize] = match a {
        "group" => &[0, 1],
        "q" => &[1],
        _ => &[0],
    };
    let second: &[usize] = match b {
        "group" => &[0, 1],
        "p" => &[0],
        "q" => &[1],
        _ => &[2],
    };
    let used = |part: usize| deliverables.iter().any(|d| d[part] != Use::Nothing);
    // One that no deliverable has anything to do with stands where it was built, if all of them do.
    let free = |part: usize| grouped && !used(part);
    let all_free = |parts: &[usize]| parts.iter().all(|&part| free(part));
    // Whether the parts stand to each other as they were built, where each of them stands like this.
    let decided_by = |uses: &dyn Fn(usize) -> Use| {
        let stand: Vec<Use> = of.iter().map(|&part| uses(part)).collect();
        let kept = |u: &Use| matches!(u, Use::Plain | Use::Moved(_));
        (whole || all_free(first)) && stand.iter().all(kept) && stand.iter().all(|u| *u == stand[0])
    };
    let mut verdicts: Vec<bool> = Vec::new();
    for uses in &deliverables {
        let has = |parts: &[usize]| {
            all_free(parts) || parts.iter().any(|&part| uses[part] != Use::Nothing)
        };
        let nothing_there = all_free(first) && all_free(second);
        if !has(first) || !has(second) || nothing_there {
            continue;
        }
        let used = |part: usize| match free(part) {
            true => Use::Plain,
            false => uses[part],
        };
        let there: Vec<Use> = of.iter().map(|&part| used(part)).collect();
        let there: Vec<Use> = there.into_iter().filter(|u| *u != Use::Nothing).collect();
        if there.len() == of.len() {
            verdicts.push(decided_by(&used));
        } else if there.len() > 1 {
            // Some of the parts of a union. It says nothing if they stand as they were built.
            let alike = there[0] != Use::Changed && there.iter().all(|u| *u == there[0]);
            if !alike || glued {
                verdicts.push(false);
            }
        }
    }
    if verdicts.is_empty() {
        // Parts of different deliverables, or of none. (Where a connector places a part, two deliverables say
        // nothing of where one stands to the other.)
        let plain = |part: usize| free(part) || deliverables.iter().any(|d| d[part] == Use::Plain);
        verdicts.push(!glued && (whole || all_free(first)) && of.iter().all(|&part| plain(part)));
    }
    if (a, b) == ("p", "p") && used(0) {
        // One solid is the same wherever it is emitted as it is. (With connectors nothing says where one is that
        // is moved by itself.)
        let told = deliverables.iter().any(|d| match d[0] {
            Use::Plain => true,
            Use::Moved(_) => !glued || d[0] == d[1] || d[0] == d[2],
            _ => false,
        });
        verdicts = vec![told];
    }
    let open = usize::from(verdicts.contains(&false));
    let decided = verdicts.contains(&true);
    let (holds, fails) = match a == b {
        true => (
            format!("interference({a}) <= 0.5"),
            format!("interference({a}) >= 0.5"),
        ),
        false => (
            format!("clearance({a}, {b}) >= {:.1}mm", apart - 1.0),
            format!("clearance({a}, {b}) <= {:.1}mm", apart - 1.0),
        ),
    };
    told += &format!("obligation({holds}, fdm);\n");
    tally[2 * open] += 1;
    if r.below(3) == 0 {
        told += &format!("obligation({fails}, fdm);\n");
        tally[if decided { 1 } else { 2 }] += 1;
    }
    told + &emits
}

/// What `verify` has to say of it.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Verdict {
    Passes,
    Fails,
    Rejected,
    Open,
}

impl Made {
    fn verdict(&self) -> Verdict {
        match self.tally {
            None => Verdict::Rejected,
            Some([_, 0, 0]) if self.built => Verdict::Passes,
            Some([_, 0, _]) => Verdict::Open,
            Some(_) => Verdict::Fails,
        }
    }
}

/// What `optimize` says wrongly of the best value of `gap` in this range, if it does.
fn wrong_search(seed: usize, [low, high]: [f64; 2], minimize: bool) -> Option<String> {
    let at = |gap: f64| random_design(seed, gap).verdict();
    let source = random_design(seed, 4.0).source;
    let best = if minimize { "--minimize" } else { "--maximize" };
    let (code, said) = optimize(&source, "gap", &format!("{low}..{high}"), [best, "param"]);
    let wrong = |why: String| Some(format!("{best} {low}..{high}: {why}\n{source}\n{said}"));
    let step = (high - low) / 15.0;
    let samples: Vec<f64> = (0..16).map(|i| low + step * f64::from(i)).collect();
    let verdicts: Vec<Verdict> = samples.iter().map(|&gap| at(gap)).collect();
    let towards = if minimize { -1.0 } else { 1.0 };
    let better = |a: f64, b: f64| (a - b) * towards > 1e-9;
    let passes = (0..16).filter(|&i| verdicts[i] == Verdict::Passes);
    let Some(sample) = passes.reduce(|a, b| if better(samples[b], samples[a]) { b } else { a })
    else {
        let want = 1 + 2 * i32::from(verdicts.contains(&Verdict::Open));
        if code == Some(want) {
            return None;
        }
        return wrong(format!("not exit {want}"));
    };
    if code != Some(0) {
        return wrong("not exit 0".to_string());
    }
    let open = said.contains("OK: best known");
    let told = number(
        &said,
        if open {
            "best known gap = "
        } else {
            "optimal gap = "
        },
    );
    // (Within 0.0001 mm of a bound nothing is decided, and to as much the search is exact.)
    let near = 4e-4;
    if at(told) != Verdict::Passes || better(samples[sample], told) {
        return wrong("this value is not the best".to_string());
    }
    let range = low..=high;
    if range.contains(&(told + near * towards)) && at(told + near * towards) == Verdict::Passes {
        return wrong("a little further is better".to_string());
    }
    if open {
        let named = number(&said, "not known: gap = ");
        if at(named) != Verdict::Open || !better(named, told) {
            return wrong(format!("{named} is not open, or no better"));
        }
        return None;
    }
    let beside = [near, 2.0 * near].map(|d| told + d * towards);
    let hidden = beside
        .iter()
        .all(|gap| range.contains(gap) && at(*gap) == Verdict::Open);
    let sampled =
        (0..16).any(|i| verdicts[i] == Verdict::Open && better(samples[i], told + near * towards));
    if hidden || sampled {
        return wrong("a better value is open".to_string());
    }
    None
}

// Value: protects=for every value of a parameter `optimize` says what `verify` says of the design with that
// value written in, and both say what is so: over one to six deliverables, unused shapes, connectors,
// parts moved together or apart, blanks, copies and unions that nobody emits, reference geometry and sparse
// infill; and over a range it gives the best value, and says whether a better one is open; fails_when=one of
// the two measures other shapes, in other places or by another rule than the other (issues #144, #145, #146,
// #177), or the search loses a value that it could not decide; why_new=each had its own tests; seam=
// discharge_with_check_view, verify_design, optimize::search; no_claim=printed screws and joints (above), what
// the kernel measures (boxes)
#[test]
fn optimize_and_verify_say_the_same_of_every_value() {
    let more = std::env::var("DATUM_OPTIMIZE_ROUNDS").ok();
    let rounds = more.and_then(|n| n.parse().ok()).unwrap_or(48);
    let next = std::sync::atomic::AtomicUsize::new(0);
    let wrong = std::sync::Mutex::new(Vec::new());
    let counts = std::sync::Mutex::new(std::collections::BTreeMap::new());
    let check = |round: usize| {
        if round % 4 == 3 {
            let range = [[0.5, 8.0], [2.0, 17.0], [0.15, 1.65]][round / 4 % 3];
            // Designs that pass at some of the values and not at others, most of them open there.
            let telling = |seed: &usize| {
                let step = (range[1] - range[0]) / 15.0;
                let at = |i: i32| random_design(*seed, range[0] + step * f64::from(i)).verdict();
                let verdicts: Vec<Verdict> = (0..16).map(at).collect();
                let other = match round % 16 {
                    3 => Verdict::Fails,
                    _ => Verdict::Open,
                };
                verdicts.contains(&Verdict::Passes) && verdicts.contains(&other)
            };
            let mut seeds = round * 1000..round * 1000 + 1000;
            let seed = seeds.find(telling).unwrap_or(round);
            if let Some(why) = wrong_search(seed, range, round / 4 % 2 == 0) {
                wrong.lock().unwrap().push(format!("round {round}: {why}"));
            }
            *counts
                .lock()
                .unwrap()
                .entry("search".to_string())
                .or_insert(0) += 1;
            return;
        }
        let gap = [0.5, 1.0, 2.0, 3.0, 5.0, 8.0][round % 6];
        let made = random_design(round / 6 * 7 + round % 6, gap);
        let (want, obligations) = match made.tally {
            None => (1, "rejected with".to_string()),
            Some([passed, failed, open]) => (
                match (failed, open) {
                    (0, 0) if made.built => 0,
                    (0, _) => 3,
                    _ => 1,
                },
                format!("obligations: {passed} passed, {failed} failed, {open} indeterminate"),
            ),
        };
        let (verified, said) = verify(&made.source);
        // The search over this one value, from the design with another one.
        let other = random_design(round / 6 * 7 + round % 6, 4.0).source;
        let range = format!("{gap}..{gap}");
        let search = [
            "optimize",
            "--var",
            "gap",
            "--range",
            &range,
            "--minimize",
            "param",
        ];
        let (found, told) = datum(&other, &search);
        let what = if made.tally.is_none() {
            "rejected".to_string()
        } else {
            want.to_string()
        };
        *counts.lock().unwrap().entry(what).or_insert(0) += 1;
        if (verified, found) != (Some(want), Some(want)) || !said.contains(&obligations) {
            wrong.lock().unwrap().push(format!(
                "round {round}: exit {want}, {obligations}\nverify {verified:?}, optimize {found:?}\n\
                 {}\n{said}\n{told}",
                made.source
            ));
        }
    };
    std::thread::scope(|scope| {
        for _ in 0..4 {
            scope.spawn(|| loop {
                let round = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                if round >= rounds {
                    return;
                }
                check(round);
            });
        }
    });
    println!("exit codes: {:?}", counts.into_inner().unwrap());
    let wrong = wrong.into_inner().unwrap();
    assert!(
        wrong.is_empty(),
        "{} of {rounds}\n{}",
        wrong.len(),
        wrong.join("\n\n")
    );
}
