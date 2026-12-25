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
    // A hole that is made with the field is there, also where a connector puts the group that cuts it.
    let jig = "struct Seat { d: Length }
        fn rig(w: Length) -> Part {
            let base = box(10mm, 10mm, 10mm);
            let field = reference(move(box(10mm, 10mm, 10mm), 0mm, 20mm, 0mm));
            let m = move(union(box(10mm, 10mm, 10mm), field), 0mm, 0mm, 40mm);
            let z = move(box(2mm, 2mm, 2mm), 90mm, 0mm, 0mm);
            let jig = cut(box(w, 40mm, 25mm), union(m, z));
            glue(provide(base.top, Seat { d: 1mm }, move(cylinder(1mm, 1mm, datum_z()), 5mm, 5mm, 10mm)),
                provide(m.foot, Seat { d: 1mm }, move(cylinder(1mm, 1mm, datum_z()), 5mm, 5mm, 40mm)));
            let all = assembly(base, m, z, jig);
            obligation(volume(all) <= 20008.5 * 1mm * 1mm * 1mm, fdm);
            obligation(volume(all) >= 20007.5 * 1mm * 1mm * 1mm, fdm);
            return all;
        }
        fn main() { process fdm { infill: 1.0 }; emit rig(w: 20mm); }";
    // The base, the box of `m`, `z`, and 20000 mm³ less the holes of 10 mm: 20008 mm³ made, and the field.
    let (code, said) = verify(jig);
    assert!(
        said.contains("measured volume 20008mm³") && said.contains("measured volume 21008mm³"),
        "{said}"
    );
    assert_eq!(code, Some(3), "{said}");
    let jig = jig.replace("<= 20008.5", "<= 30000.0");
    let (code, said) = optimize(&jig, "w", "20..20", ["--minimize", "mass"]);
    assert_eq!(code, Some(0), "{said}");
    assert!((number(&said, "mass = ") - 24.81).abs() < 1e-3, "{said}");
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
    for (made, told) in [
        (
            "cut(q, move(box(2mm, 2mm, 2mm), 4mm, 4mm, 8mm))",
            "that is `q` as it was before the cut",
        ),
        (
            "fillet(q, 1mm)",
            "`q` is not in the emitted deliverable as it is",
        ),
    ] {
        let (_, said) = verify(&format!(
            "fn main() {{ process fdm; {BOXES} let finished = {made};
                obligation(clearance(q, c) <= 6mm, fdm);
                emit assembly(finished, c); }}"
        ));
        assert!(
            said.contains(told) && said.contains("name `finished`, which is emitted, instead"),
            "{said}"
        );
    }
}

// Value: protects=one deliverable tells which shapes are measured and where, whatever else the design does with an
// operand: with a part that a connector moves, one that is emitted by itself as well, and a union of members that
// also cuts another part, or is cut in a section view; fails_when=what the operand is in one deliverable, or as a
// tool, decides where it is measured in another, and it is taken where it was built: 5 mm for two that touch, 80 mm
// for 2 mm, no overlap for 400 mm³; why_new=no operand was used in two ways where a connector moved it; seam=
// Held::told_in, Told; no_claim=-
#[test]
fn an_operand_that_is_used_twice_is_measured_where_each_deliverable_has_it() {
    let set = |part: &str, at: [i32; 3]| {
        let [x, y, z] = at;
        format!(
            "glue(provide(base.top, Seat {{ d: 1mm }}, move(cylinder(1mm, 1mm, datum_z()), 5mm, 5mm, 10mm)),
                provide({part}.foot, Seat {{ d: 1mm }}, move(cylinder(1mm, 1mm, datum_z()), {x}mm, {y}mm, {z}mm)));"
        )
    };
    let shapes = "let base = box(10mm, 10mm, 10mm);
        let c = move(box(10mm, 10mm, 10mm), 15mm, 0mm, 0mm);
        let cap = fuse(c, move(box(2mm, 2mm, 2mm), 24mm, 4mm, 4mm));
        let shaft = move(box(4mm, 10mm, 10mm), 100mm, 0mm, 0mm);
        let gear = move(box(10mm, 10mm, 10mm), 0mm, 0mm, 10mm);
        let lid = move(box(10mm, 10mm, 10mm), 0mm, 0mm, 22mm);
        let parts = union(shaft, gear);
        let slab = move(box(130mm, 30mm, 5mm), -2mm, -2mm, 9mm);
        let half = move(box(200mm, 5mm, 200mm), -10mm, -1mm, -10mm);";
    let (cap, shaft) = (set("cap", [20, 5, 0]), set("shaft", [102, 5, 0]));
    // (The cap on the base: a piece of it is where nothing tells. Beside it, where it was built, are 5 mm.)
    let carried = [
        ("clearance(c, base) >= 4mm", "INDETERMINATE"),
        ("clearance(cap, base) >= 4mm", "FAIL"),
    ];
    // (The shaft on the base stands in the gear and 2 mm below the lid, as the gear does.)
    let placed = [
        ("interference(parts) <= 0.5", "FAIL"),
        ("interference(parts) >= 399.5", "PASS"),
        ("clearance(parts, lid) >= 5mm", "FAIL"),
        ("clearance(shaft, lid) >= 5mm", "FAIL"),
        ("clearance(lid, shaft) <= 5mm", "PASS"),
    ];
    type Claims<'a> = &'a [(&'a str, &'a str)];
    let mut designs: Vec<(&str, String, Claims)> = Vec::new();
    for also in ["", "emit c;", "emit assembly(c, cut(slab, c));"] {
        designs.push((&cap, format!("emit assembly(base, cap); {also}"), &carried));
    }
    for more in [
        "",
        ", cut_opt(slab, parts)",
        ", cut_opt(slab, shaft)",
        ", cut(union(shaft, lid), half)",
        ", cut(shaft, half)",
    ] {
        for also in [
            "",
            "emit shaft;",
            "emit cut(slab, parts);",
            "emit lid; emit gear;",
        ] {
            let emit = format!("emit assembly(base, shaft, gear, lid{more}); {also}");
            designs.push((&shaft, emit, &placed));
        }
        designs.push((
            &shaft,
            format!("emit assembly(base, parts, lid{more});"),
            &placed,
        ));
    }
    for (glue, emit, claims) in designs {
        let told: String = claims
            .iter()
            .map(|(claim, _)| format!("obligation({claim}, fdm);\n"))
            .collect();
        let source = format!(
            "struct Seat {{ d: Length }}
            fn main() {{ process fdm; {shapes} {glue} {told} {emit} }}"
        );
        let (_, said) = verify(&source);
        for (claim, verdict) in claims {
            let line = format!("{verdict}: {}", claim.split(')').next().unwrap());
            let line = said
                .lines()
                .find(|l| l.starts_with(&line) && l.contains(claim));
            assert!(line.is_some(), "{verdict}: {claim}\n{source}\n{said}");
        }
    }
}

// Value: protects=what fails for a blank fails for what is cut from it, which is no nearer, shares no more and
// holds no more; fails_when=such a violation is INDETERMINATE, or an `==` that the cut may still come to fails;
// why_new=the table below has no `==` and no `interference`; seam=Poses::as_sure; no_claim=-
#[test]
fn what_fails_for_a_blank_fails_for_what_is_cut_from_it() {
    let mm3 = "* 1mm * 1mm * 1mm";
    // `q` and `c` are 5 mm apart, `q` and `low` share 200 mm³. Emitted are 9 mm, and 100 mm³ at the most.
    for (claim, verdict) in [
        ("clearance(q, c) <= 4mm".to_string(), "FAIL"),
        ("clearance(q, c) == 4mm".to_string(), "FAIL"),
        ("clearance(q, c) == 6mm".to_string(), "INDETERMINATE"),
        ("clearance(q, c) == 5mm".to_string(), "INDETERMINATE"),
        ("clearance(q, c) >= 6mm".to_string(), "INDETERMINATE"),
        ("clearance(q, c) >= 4mm".to_string(), "PASS"),
        ("interference(q, low) >= 250.0".to_string(), "FAIL"),
        ("interference(q, low) >= 150.0".to_string(), "INDETERMINATE"),
        ("interference(q, low) == 250.0".to_string(), "FAIL"),
        ("interference(q, low) == 150.0".to_string(), "INDETERMINATE"),
        ("interference(q, low) <= 250.0".to_string(), "PASS"),
        (format!("volume(q) >= 1100.0 {mm3}"), "FAIL"),
        (format!("volume(q) == 1100.0 {mm3}"), "FAIL"),
        (format!("volume(q) == 900.0 {mm3}"), "INDETERMINATE"),
        (format!("volume(q) <= 900.0 {mm3}"), "INDETERMINATE"),
    ] {
        let source = format!(
            "fn main() {{ process fdm; {BOXES}
                let low = move(box(10mm, 10mm, 10mm), 0mm, 0mm, -8mm);
                let made = cut(q, move(box(20mm, 20mm, 20mm), 6mm, -5mm, -5mm));
                obligation({claim}, fdm);
                emit union(made, c, low); }}"
        );
        let (code, said) = verify(&source);
        assert!(said.contains(&format!("{verdict}: ")), "{claim}\n{said}");
        let exit = match verdict {
            "FAIL" => 1,
            "PASS" => 0,
            _ => 3,
        };
        assert_eq!(code, Some(exit), "{claim}\n{said}");
    }
}

// Value: protects=a volume, too, is one of what is emitted: in a deliverable that cannot be built it is not known,
// and what another deliverable proves wrong stays wrong; fails_when=the part of the broken deliverable is weighed
// by itself, and its volume passes or fails; why_new=only a clearance was asked for beside a broken part; seam=
// Poses::physical; no_claim=-
#[test]
fn a_volume_in_a_deliverable_that_cannot_be_built_is_not_known() {
    let broken =
        "cut(move(box(1mm, 1mm, 1mm), 30mm, 0mm, 0mm), move(box(9mm, 9mm, 9mm), 28mm, -2mm, -2mm))";
    for (emit, tally, exit) in [
        ("union(q, broken)", "0 passed, 0 failed, 2 indeterminate", 3),
        (
            "union(q, broken); emit q",
            "0 passed, 1 failed, 1 indeterminate",
            1,
        ),
        ("q; emit broken", "1 passed, 1 failed, 0 indeterminate", 1),
    ] {
        let source = format!(
            "fn main() {{ process fdm; {BOXES} let broken = {broken};
                obligation(volume(q) <= 900.0 * 1mm * 1mm * 1mm, fdm);
                obligation(volume(q) <= 1900.0 * 1mm * 1mm * 1mm, fdm);
                emit {emit}; }}"
        );
        let (code, said) = verify(&source);
        assert!(said.contains(tally), "{emit}\n{said}");
        assert_eq!(code, Some(exit), "{emit}\n{said}");
    }
}

// Value: protects=a hole and a piece of a `fuse` are measured with every verdict, and of a body that something is cut
// from only what is so the more the less there is of it is told, with connectors in the design as well; fails_when=
// the distance of two holes is INDETERMINATE, `clearance <= x` or `volume >= x` passes for a blank although what is
// emitted is smaller, or is open where it fails for the blank already; why_new=above nothing of this is decided; seam=Kept, Poses::as_sure; no_claim=
// where a connector puts a piece
#[test]
fn a_hole_a_piece_and_a_blank_are_measured_as_far_as_that_is_sure() {
    // Two holes 6 mm apart in a plate, a rib on it, and a lid 2 mm above the rib, 7 mm above the plate.
    let parts = "let h1 = move(cylinder(4mm, 10mm, datum_z()), 10mm, 10mm, -2mm);
        let h2 = move(cylinder(4mm, 10mm, datum_z()), 20mm, 10mm, -2mm);
        let block = box(30mm, 20mm, 5mm);
        let plate = cut(cut(block, h1), h2);
        let rib = box(3mm, 20mm, 10mm);
        let body = fuse(plate, rib);
        let lid = move(box(10mm, 10mm, 10mm), 0mm, 0mm, 12mm);
        let half = move(box(40mm, 40mm, 40mm), 15mm, -10mm, -10mm);
        let machine = union(body, lid);";
    let glue = "let base = move(box(10mm, 10mm, 10mm), 0mm, 0mm, 80mm);
        let cap = move(box(10mm, 10mm, 10mm), 0mm, 0mm, 70mm);
        glue(provide(base.top, Seat { d: 1mm }, move(cylinder(1mm, 1mm, datum_z()), 5mm, 5mm, 90mm)),
            provide(cap.foot, Seat { d: 1mm }, move(cylinder(1mm, 1mm, datum_z()), 5mm, 5mm, 70mm)));";
    // `P`, `F`, `?`: what `>=` and `<=` come to of a value that is larger than the bound, then of one that is smaller.
    let (all, less, none) = ("P F F P", "P F ? ?", "? ? ? ?");
    let less_volume = "? ? F P";
    let is = |metric: &'static str, value: f64, unit: &'static str| (metric, value, unit);
    let holes = is("clearance(h1, h2)", 6.0, "mm");
    let rib = is("clearance(rib, lid)", 2.0, "mm");
    let block = is("clearance(block, lid)", 7.0, "mm");
    let edge = is("clearance(h1, lid)", 4.0, "mm");
    let hole = is(
        "volume(h1)",
        40.0 * std::f64::consts::PI,
        " * 1mm * 1mm * 1mm",
    );
    let ribs = is("volume(rib)", 600.0, " * 1mm * 1mm * 1mm");
    let blank = is("volume(block)", 3000.0, " * 1mm * 1mm * 1mm");
    let whole = is("clearance(body, lid)", 2.0, "mm");
    let cases = [
        (
            "union(body, lid)",
            vec![
                (holes, all),
                (rib, all),
                (edge, all),
                (hole, all),
                (ribs, all),
                (block, less),
                (blank, less_volume),
                (whole, all),
            ],
        ),
        (
            "union(move(union(body, lid), 0mm, 0mm, 50mm), box(1mm, 1mm, 1mm))",
            vec![(holes, all), (rib, all), (edge, all), (block, less)],
        ),
        (
            "union(move(body, 0mm, 0mm, -5mm), lid)",
            vec![
                (holes, all),
                (rib, none),
                (edge, none),
                (hole, all),
                (block, none),
                (blank, less_volume),
            ],
        ),
        // A section view alone, and beside the machine.
        (
            "cut(machine, half)",
            vec![(holes, all), (rib, less), (block, less), (whole, less)],
        ),
        (
            "machine; emit cut(machine, half)",
            vec![
                (holes, all),
                (rib, "P F F ?"),
                (whole, "P F F ?"),
                (block, less),
                (ribs, all),
            ],
        ),
        (
            "union(fillet(cut(block, h1), 0.5mm), lid)",
            vec![(block, none), (edge, none), (hole, none)],
        ),
    ];
    for (glue, base) in [("", ""), (glue, "base, cap, ")] {
        for (emit, claims) in &cases {
            let mut told = String::new();
            let mut want: Vec<&str> = Vec::new();
            for ((metric, value, unit), verdicts) in claims {
                // (Of the four claims the third and the fourth have the larger bound.)
                for (op, bound) in [(">=", 0.9), ("<=", 0.9), (">=", 1.1), ("<=", 1.1)] {
                    told += &format!(
                        "obligation({metric} {op} {:.3}{unit}, fdm);\n",
                        bound * value
                    );
                }
                want.extend(verdicts.split(' '));
            }
            let emit = match emit.strip_prefix("union(") {
                Some(rest) => format!("assembly({base}{rest}"),
                None => emit.to_string(),
            };
            let also = if glue.is_empty() {
                ""
            } else {
                "emit assembly(base, cap);"
            };
            let source = format!(
                "struct Seat {{ d: Length }}
                fn main() {{ process fdm; {parts} {glue} {told} emit {emit}; {also} }}"
            );
            let (_, said) = verify(&source);
            let got = said
                .lines()
                .filter_map(|line| match line.split_once(": ")?.0 {
                    "PASS" => Some("P"),
                    "FAIL" => Some("F"),
                    "INDETERMINATE" => Some("?"),
                    _ => None,
                });
            assert_eq!(got.collect::<Vec<_>>(), want, "{source}\n{said}");
        }
    }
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
// anything but its plug; seam=Design::fit_pair; no_claim=the seat itself (cli_build)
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
    // The plug goes where the pocket goes, also with a connector, and another part has to be moved with it.
    for (glue, emit, told) in [
        ("", "union(pocket, c)", "2 passed, 2 failed, 0 indeterminate"),
        ("", "union(move(pocket, 0mm, 0mm, 50mm), c)", "1 passed, 1 failed, 2 indeterminate"),
        (
            "glue(provide(base.top, Seat { d: 1mm }, move(cylinder(1mm, 1mm, datum_z()), 105mm, 5mm, 10mm)),
                provide(pocket.foot, Seat { d: 1mm }, move(cylinder(1mm, 1mm, datum_z()), 5mm, 5mm, 0mm)));",
            "assembly(base, pocket, c)",
            "1 passed, 1 failed, 2 indeterminate",
        ),
    ] {
        let source = format!(
            "import_geometry plug \"plug.step\";
            struct Seat {{ d: Length }}
            fn main() {{
                process fdm;
                let pocket = pocket_to_fit(box(60mm, 40mm, 25mm), plug.mate_outer, g6);
                let base = box(10mm, 10mm, 10mm);
                let c = move(box(10mm, 10mm, 10mm), 26mm, 16mm, 30mm);
                {glue}
                obligation(clearance(pocket, plug) >= 1mm, fdm);
                obligation(clearance(pocket, plug) <= 1mm, fdm);
                obligation(clearance(plug, c) >= 4mm, fdm);
                obligation(clearance(plug, c) <= 4mm, fdm);
                emit {emit};
            }}"
        );
        std::fs::write(dir.path().join("main.datum"), source).unwrap();
        let said = run(&["verify", "main.datum"]);
        let mut tally = [0; 3];
        for line in said.lines().filter(|line| !line.contains("(auto: ")) {
            for (i, verdict) in ["PASS: ", "FAIL: ", "INDETERMINATE: "].into_iter().enumerate() {
                tally[i] += usize::from(line.starts_with(verdict));
            }
        }
        let [passed, failed, open] = tally;
        let tally = format!("{passed} passed, {failed} failed, {open} indeterminate");
        assert_eq!(tally, told, "{emit}\n{said}");
    }
}

/// Assert that `verify` says these verdicts of these claims.
fn assert_says(source: &str, claims: &[(&str, &str)]) {
    assert_said(source, &verify(source).1, claims);
}

/// [`assert_says`] where it `said` that of the `source`.
fn assert_said(source: &str, said: &str, claims: &[(&str, &str)]) {
    for (claim, verdict) in claims {
        let line = format!("{verdict}: {claim} [");
        let line = said.lines().find(|l| l.starts_with(&line));
        assert!(line.is_some(), "{verdict}: {claim}\n{source}\n{said}");
    }
}

/// The obligations of these claims.
fn obligations(claims: &[(&str, &str)]) -> String {
    let told = claims.iter();
    told.map(|(claim, _)| format!("obligation({claim}, fdm);\n"))
        .collect()
}

// Value: protects=of a deliverable that has some members of a union only what these violate counts: else one with all of
// them decides, and where there is none the members have to stand to each other as they are measured; fails_when=two
// members that lie in one another in a deliverable of their own pass as the machine has them, a
// clearance of 10 mm passes for a part that is emitted where the other one stands (one of the members is cut, moved
// and without the third), or a machine is INDETERMINATE since a subassembly of it is emitted as well; why_new=the
// designs above hold a union as a whole or one member of it; seam=counts_of_some; no_claim=-
#[test]
fn some_members_of_a_union_only_violate_what_is_asked_of_it() {
    let boxes = "let a = box(10mm, 10mm, 10mm);
        let c = move(box(10mm, 10mm, 10mm), 20mm, 0mm, 0mm);
        let b = move(box(10mm, 10mm, 10mm), 120mm, 0mm, 0mm);
        let made = cut(a, box(1mm, 1mm, 1mm));
        let both = union(a, b);";
    let [open, sure] = [["INDETERMINATE", "INDETERMINATE"], ["PASS", "FAIL"]];
    for (emit, [near, far]) in [
        // `b` stands in `c`, or nowhere.
        ("move(union(made, c), 100mm, 0mm, 0mm); emit b", open),
        ("union(made, c); emit move(b, -100mm, 0mm, 0mm)", open),
        ("assembly(made, c)", open),
        ("union(made, c); emit b", sure),
        ("union(made, b, c)", sure),
        (
            "move(union(a, b, c), 0mm, 9mm, 0mm); emit union(made, c)",
            sure,
        ),
    ] {
        let claims = [
            ("clearance(both, c) >= 1mm", near),
            ("clearance(both, c) <= 4mm", far),
        ];
        let told = obligations(&claims);
        let source = format!("fn main() {{ process fdm; {boxes} {told} emit {emit}; }}");
        assert_says(&source, &claims);
    }
    // Three boxes, which connectors set on each other.
    let set = |on: &str, part: &str| {
        format!(
            "glue(provide({on}.top, Seat {{ d: 1mm }}, move(cylinder(1mm, 1mm, datum_z()), 5mm, 5mm, 5mm)),
                provide({part}.foot, Seat {{ d: 1mm }}, move(cylinder(1mm, 1mm, datum_z()), 5mm, 5mm, 0mm)));"
        )
    };
    let machine = format!(
        "let base = box(20mm, 20mm, 5mm);
        let lid = box(20mm, 20mm, 5mm);
        let knob = box(10mm, 10mm, 5mm);
        {} {}
        let unit = union(lid, knob);
        let machine = union(base, unit);",
        set("base", "lid"),
        set("lid", "knob")
    );
    for (emit, [passes, fails]) in [
        ("machine; emit unit", sure),
        ("unit; emit machine", sure),
        ("assembly(base, lid, knob); emit unit; emit lid", sure),
        ("unit; emit base", open),
        // Without the lid nothing sets the knob on it: it stands in the base.
        ("machine; emit assembly(base, knob)", ["FAIL", "FAIL"]),
        ("assembly(base, knob); emit machine", ["FAIL", "FAIL"]),
        (
            "machine; emit assembly(base, move(knob, 0mm, 0mm, 5mm))",
            ["INDETERMINATE", "FAIL"],
        ),
        ("machine; emit base; emit move(knob, 0mm, 0mm, 3mm)", sure),
    ] {
        let claims = [
            ("interference(machine) <= 0", passes),
            ("interference(machine) >= 5", fails),
            ("clearance(knob, lid) >= 1mm", "FAIL"),
        ];
        let told = obligations(&claims);
        let source = format!(
            "struct Seat {{ d: Length }} fn main() {{ process fdm; {machine} {told} emit {emit}; }}"
        );
        assert_says(&source, &claims);
        let (_, said) = verify(&source);
        let named = said.contains("in emitted deliverable #2, which has only `base`, `knob`");
        assert_eq!(
            named,
            emit.starts_with("machine; emit assembly(base,"),
            "{said}"
        );
    }
}

// Value: protects=a group that is moved as one part is measured in every deliverable that has it, since connectors may
// put its members somewhere else in another one; fails_when=it passes as the machine has it although it is emitted by
// itself as well, where the two boxes in it are one in the other; why_new=every part above is the same in each
// deliverable; seam=Poses::pose_by_pose; no_claim=-
#[test]
fn a_moved_group_is_measured_in_every_deliverable() {
    for (emit, verdict) in [
        ("assembly(a, b, group)", "PASS"),
        ("group", "FAIL"),
        ("assembly(a, b, group); emit group", "FAIL"),
        ("group; emit assembly(a, b, group)", "FAIL"),
    ] {
        let claims = [("interference(group) <= 0", verdict)];
        let told = obligations(&claims);
        let source = format!(
            "struct Seat {{ d: Length }}
            fn main() {{
                process fdm;
                let a = box(10mm, 10mm, 10mm);
                let b = box(10mm, 10mm, 10mm);
                glue(provide(a.top, Seat {{ d: 1mm }}, move(cylinder(1mm, 1mm, datum_z()), 5mm, 5mm, 10mm)),
                    provide(b.foot, Seat {{ d: 1mm }}, move(cylinder(1mm, 1mm, datum_z()), 5mm, 5mm, 0mm)));
                let group = move(union(a, b), 0mm, 0mm, 5mm);
                {told}
                emit {emit};
            }}"
        );
        assert_says(&source, &claims);
    }
}

// Value: protects=of a part and its copy the one that is not moved is measured, also for a piece of it, what it was cut
// from and its holes, and of a linear pattern the first; fails_when=they are INDETERMINATE since the deliverable has
// them at two places; why_new=the copies above are of whole parts; seam=Frame::of; no_claim=a circular pattern, of
// which no copy is where the part was built
#[test]
fn a_piece_a_blank_and_a_hole_are_measured_in_the_part_and_not_in_its_copy() {
    let parts = "let blank = box(60mm, 20mm, 4mm);
        let h1 = move(cylinder(4mm, 8mm, datum_z()), 10mm, 10mm, -2mm);
        let h2 = move(cylinder(4mm, 8mm, datum_z()), 50mm, 10mm, -2mm);
        let rib = move(box(60mm, 2mm, 5mm), 0mm, 0mm, 3mm);
        let plate = cut(cut(fuse(blank, rib), h1), h2);
        let lid = move(box(60mm, 20mm, 3mm), 0mm, 0mm, 20mm);";
    // 36 mm between the holes, 16 mm from the blank and 12 mm from the rib to the lid.
    let claims = [
        ("clearance(h1, h2) >= 30mm", "PASS"),
        ("clearance(h1, h2) >= 37mm", "FAIL"),
        ("clearance(blank, lid) >= 10mm", "PASS"),
        ("clearance(blank, lid) <= 10mm", "FAIL"),
        ("clearance(blank, lid) <= 17mm", "INDETERMINATE"),
        ("clearance(rib, lid) >= 11mm", "PASS"),
        ("clearance(rib, lid) >= 13mm", "INDETERMINATE"),
        ("interference(rib, lid) <= 0", "PASS"),
        ("interference(rib, lid) >= 5", "FAIL"),
    ];
    let told = obligations(&claims);
    for emit in [
        "assembly(plate, lid, move(plate, 0mm, 0mm, 40mm))",
        "assembly(move(plate, 0mm, 0mm, 40mm), lid, plate)",
        "union(linear_pattern(plate, 2, 40mm, datum_z()), lid)",
        "assembly(plate, lid); emit move(plate, 0mm, 0mm, 40mm)",
        "linear_pattern(move(union(lid, plate), 0mm, 0mm, 9mm), 2, 40mm, datum_z())",
    ] {
        let source = format!("fn main() {{ process fdm; {parts} {told} emit {emit}; }}");
        assert_says(&source, &claims);
        let (_, said) = verify(&source);
        let passes = said.lines().filter(|l| l.starts_with("PASS: "));
        let copy = passes
            .filter(|l| l.contains("also holds a copy of an operand"))
            .count();
        assert_eq!(copy, if emit.contains("lid);") { 0 } else { 4 }, "{said}");
    }
}

// Value: protects=an obligation that is not measured says what to name instead, and that is measured; fails_when=it
// names nothing, a function (`move`) or the shape that it was asked for; why_new=one such text was looked at above, and
// nobody did what it says; seam=Held::explain, Held::emitted_instead; no_claim=a shape without a name of its own
#[test]
fn what_an_open_verdict_says_to_name_instead_is_measured() {
    let glue = "let base = move(box(10mm, 10mm, 10mm), 0mm, 0mm, 90mm);
        glue(provide(base.top, Seat { d: 1mm }, move(cylinder(1mm, 1mm, datum_z()), 5mm, 5mm, 100mm)),
            provide(made.foot, Seat { d: 1mm }, move(cylinder(1mm, 1mm, datum_z()), 5mm, 5mm, 0mm)));";
    for (made, glue, emit, claim) in [
        (
            "move(a, 0mm, 0mm, 40mm)",
            "",
            "assembly(made, b)",
            "clearance(a, b) >= 1mm",
        ),
        (
            "move(a, 0mm, 0mm, 40mm)",
            "",
            "union(made, b)",
            "clearance(a, b) >= 1mm",
        ),
        (
            "move(a, 0mm, 0mm, 40mm)",
            "",
            "union(b, made)",
            "clearance(b, a) >= 1mm",
        ),
        (
            "fillet(a, 1mm)",
            "",
            "assembly(made, b)",
            "clearance(a, b) >= 1mm",
        ),
        (
            "cut(a, box(1mm, 1mm, 1mm))",
            "",
            "union(made, b)",
            "clearance(a, b) <= 11mm",
        ),
        (
            "fuse(a, move(box(1mm, 1mm, 1mm), 10mm, 0mm, 0mm))",
            glue,
            "assembly(base, made, b)",
            "clearance(a, base) <= 11mm",
        ),
        (
            "cut(a, box(1mm, 1mm, 1mm))",
            "made.material = abs;",
            "union(made, b)",
            "weight(a) <= 9N",
        ),
    ] {
        let verify = |claim: &str| {
            let source = format!(
                "struct Seat {{ d: Length }}
                fn main() {{ process fdm;
                    let a = box(10mm, 10mm, 10mm);
                    let b = move(box(10mm, 10mm, 10mm), 20mm, 0mm, 0mm);
                    let made = {made};
                    a.material = pla; b.material = pla;
                    {glue}
                    obligation({claim}, fdm);
                    emit {emit}; }}"
            );
            verify(&source).1
        };
        let said = verify(claim);
        let open = said.lines().find(|l| l.starts_with("INDETERMINATE: "));
        let told = open.is_some_and(|l| l.contains("name `made`, which is emitted, instead"));
        assert!(told, "{emit}\n{said}");
        let named = claim.replace("(a", "(made").replace(", a)", ", made)");
        let said = verify(&named);
        assert!(!said.contains("INDETERMINATE: "), "{emit}\n{said}");
    }
}

// Value: protects=the mass of a blank, a piece or a copy says nothing of a part that is made of another material, its
// volume does, and by any process and with any infill the solid part is an upper bound; fails_when=the weight of the
// blank passes for a denser part or fails for one, a copy without a process of its own leaves it open, or a copy with
// sparse infill weighs as much as the solid part; why_new=every part above is of one material;
// seam=held::emitted_of; no_claim=the mass of the part itself
#[test]
fn a_mass_says_nothing_of_a_part_of_another_material() {
    let open = ["INDETERMINATE"; 4];
    let bound = ["PASS", "FAIL", "INDETERMINATE", "INDETERMINATE"];
    let known = ["PASS", "FAIL", "FAIL", "PASS"];
    let moved = "move(x, 5mm, 0mm, 0mm)";
    // The blank weighs 0.0102 N in ABS, 0.0122 N in PLA and 0.0265 N in aluminium.
    for (made, blank, part, [light, heavy, lighter, heavier]) in [
        ("cut(x, tool)", "abs", "y.material = pla;", open),
        ("cut(x, tool)", "pla", "y.material = abs;", open),
        ("cut(x, tool)", "pla", "y.material = pla;", bound),
        ("fuse(x, more)", "abs", "y.material = pla;", open),
        ("fuse(x, more)", "pla", "y.material = pla;", known),
        (moved, "abs", "y.material = pla;", open),
        (moved, "pla", "", known),
        (moved, "pla; x.process = cnc_mill", "", known),
        (
            moved,
            "pla; x.process = cnc_mill",
            "y.process = fdm { infill: 0.2 };",
            bound,
        ),
        (
            moved,
            "pla; x.process = fdm { infill: 0.2 }",
            "y.process = cnc_mill;",
            known,
        ),
        (
            "cut(x, tool)",
            "pla",
            "y.material = pla; y.process = fdm { infill: 0.2 };",
            bound,
        ),
        (
            "cut(x, tool)",
            "pla",
            "y.material = aluminium_6061; y.process = cnc_mill;",
            open,
        ),
    ] {
        let claims = [
            ("weight(x) <= 0.013N", light),
            ("weight(x) >= 0.013N", heavy),
            ("weight(x) <= 0.011N", lighter),
            ("weight(x) >= 0.011N", heavier),
            ("volume(x) <= 1100 * 1mm * 1mm * 1mm", "PASS"),
            ("volume(x) >= 1100 * 1mm * 1mm * 1mm", "FAIL"),
        ];
        let told = obligations(&claims);
        let source = format!(
            "fn main() {{ process fdm {{ infill: 1.0 }};
                let x = box(10mm, 10mm, 10mm); let tool = box(1mm, 1mm, 10mm);
                let more = move(box(10mm, 10mm, 10mm), 5mm, 0mm, 0mm);
                let y = {made}; x.material = {blank}; {part}
                {told} emit y; }}"
        );
        assert_says(&source, &claims);
    }
}

/// Assert what `verify` says of these claims on a pocket, the tray that is cut from it, its plug and a lid. The plug is a
/// cylinder of 12 mm, 18 mm high; `seated` it stands at (30, 20, 7) with 0.0085 mm of clearance, 35 mm below the lid.
fn assert_fit(fit: &str, glue: &str, emit: &str, claims: &[(&str, &str)]) {
    let dir = tempfile::tempdir().unwrap();
    let plug = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../examples/vendor/plug.step"
    );
    std::fs::copy(plug, dir.path().join("plug.step")).unwrap();
    let told = obligations(claims);
    let source = format!(
        "import_geometry plug \"plug.step\";
        struct Seat {{ d: Length }}
        fn main() {{
            process fdm;
            let pocket = pocket_to_fit(box(60mm, 40mm, 25mm), plug.mate_outer, {fit});
            let hole = move(cylinder(4mm, 40mm, datum_z()), 5mm, 5mm, -5mm);
            let tray = cut(pocket, hole);
            let rib = move(box(4mm, 40mm, 5mm), 58mm, 0mm, 0mm);
            let ribs = cut(fuse(pocket, rib), hole);
            let seated = move(plug, 30mm, 20mm, 7mm);
            let pin = move(cylinder(3mm, 30mm, datum_z()), 0mm, 0mm, 9mm);
            let slab = move(box(90mm, 90mm, 5mm), -9mm, -9mm, 15mm);
            let far = move(box(4mm, 4mm, 90mm), 70mm, 70mm, 0mm);
            let base = box(80mm, 80mm, 10mm);
            let lid = move(box(60mm, 40mm, 3mm), 0mm, 0mm, 60mm);
            {glue}
            {told}
            emit {emit};
        }}"
    );
    std::fs::write(dir.path().join("main.datum"), &source).unwrap();
    let mut datum = Command::new(env!("CARGO_BIN_EXE_datum"));
    let datum = datum.args(["verify", "main.datum"]).current_dir(dir.path());
    let out = datum.env("DATUM_GATE_CACHE", "off").output().unwrap();
    let said = String::from_utf8(out.stdout).unwrap() + &String::from_utf8(out.stderr).unwrap();
    assert_said(&source, &said, claims);
}

// Value: protects=for each deliverable by itself: one that has the pocket and not the part has the part seated in it,
// where it puts the pocket, one that has the part has it where it puts it, and one that has neither says nothing; in
// either order of the operands; fails_when=a plug that is emitted by itself as well is measured where it was imported,
// one in a tray that is moved below the lid, or stands there once more, passes as if it were in the tray at home, or
// `clearance(plug, pocket)` is open; why_new=the designs below have one deliverable, with the tray at home;
// seam=held::seat_parts; no_claim=where a plug stands in a tray that is moved (open)
#[test]
fn each_deliverable_has_the_part_of_a_pocket_by_itself() {
    let (yes, no, open) = ("PASS", "FAIL", "INDETERMINATE");
    let (home, up) = ("tray", "move(tray, 0mm, 0mm, 30mm)");
    let mut designs: Vec<(String, [[&'static str; 2]; 3])> = Vec::new();
    for (trays, at) in [(vec![home], 0), (vec![up], 30), (vec![home, up], 0)] {
        // Where it belongs, in the wall, only by itself, and not at all.
        for part in ["there", "wall", "itself", "absent"] {
            let x = if part == "wall" { 33 } else { 30 };
            let plug = format!("move(plug, {x}mm, 20mm, {}mm)", 7 + at);
            let has_part = matches!(part, "there" | "wall");
            let plugs = if has_part { vec![&plug[..]] } else { vec![] };
            let in_pocket = [if part == "wall" { no } else { yes }, no];
            // (A plug that a `move` puts there has another name.)
            let mut in_tray = if has_part { [open; 2] } else { [yes, no] };
            // (One in the tray that is moved is not measured, one by itself is 42 mm away.)
            let is_known = trays == [home] && !has_part;
            let to_lid = if is_known { [yes, no] } else { [open; 2] };
            let itself = if part == "itself" { "; emit plug" } else { "" };
            let all = [&trays[..], &plugs[..], &["lid"]].concat().join(", ");
            for form in ["assembly", "union"] {
                let emit = format!("{form}({all}){itself}");
                designs.push((emit, [in_pocket, in_tray, to_lid]));
            }
            let first = [&trays[..1], &plugs[..]].concat().join(", ");
            let mut several = vec![format!("union({first})")];
            several.extend(trays[1..].iter().map(|tray| tray.to_string()));
            several.push(format!("lid{itself}"));
            // (The other tray has its own plug.)
            if has_part && trays.len() > 1 {
                in_tray[1] = no;
            }
            designs.push((several.join("; emit "), [in_pocket, in_tray, to_lid]));
        }
    }
    let seated = [yes, no];
    for (emit, told) in [
        // The lid with the tray that is not at home, and a machine with a spare tray.
        ("tray; emit union(move(tray, 0mm, 0mm, 30mm), lid)", [seated, seated, [open; 2]]),
        ("tray; emit assembly(move(tray, 0mm, 0mm, 30mm), lid)", [seated, seated, [open; 2]]),
        ("union(tray, lid); emit linear_pattern(tray, 3, 30mm, datum_z())", [seated; 3]),
        ("union(linear_pattern(tray, 3, 30mm, datum_z()), lid)", [seated, seated, [open; 2]]),
        // Nothing but a jig that is cut with the plug or the tray.
        ("assembly(tray, lid, cut(slab, plug))", [seated; 3]),
        ("tray; emit lid; emit cut(slab, move(tray, 0mm, 0mm, 5mm))", [seated; 3]),
        // As many plugs as trays, both in patterns.
        (
            "union(linear_pattern(tray, 3, 30mm, datum_z()), linear_pattern(seated, 3, 30mm, datum_z()))",
            [seated, [open; 2], [open; 2]],
        ),
        (
            // (The second one is in the wall.)
            "union(tray, linear_pattern(move(plug, 33mm, 20mm, -21mm), 3, 27mm, datum_z()))",
            [[no; 2], [open; 2], [open; 2]],
        ),
    ] {
        designs.push((emit.to_string(), told));
    }
    let verify = |(emit, [in_pocket, in_tray, to_lid]): &(String, [[&'static str; 2]; 3])| {
        let shared = ["interference(AB) <= 0.5", "clearance(AB) >= 1mm"];
        let apart = ["clearance(AB) >= 10mm", "clearance(AB) >= 40mm"];
        let mut claims: Vec<(String, &str)> = Vec::new();
        for (of, what, told) in [
            ("pocket", shared, in_pocket),
            ("tray", shared, in_tray),
            ("lid", apart, to_lid),
        ] {
            for pair in [format!("{of}, plug"), format!("plug, {of}")] {
                let what = what.iter().map(|claim| claim.replace("AB", &pair));
                claims.extend(what.zip(told.iter().copied()));
            }
        }
        let claims: Vec<(&str, &str)> = claims.iter().map(|(c, told)| (&c[..], *told)).collect();
        assert_fit("g6", "", emit, &claims);
    };
    std::thread::scope(|scope| {
        for some in designs.chunks(designs.len().div_ceil(4)) {
            scope.spawn(move || some.iter().for_each(verify));
        }
    });
    // What of a bought part lies under two washers: it is moved in the same way twice, and emitted as a reference.
    let under = "let below = intersect(move(plug, 30mm, 20mm, 7mm), move(box(40mm, 40mm, 3mm), 10mm, 0mm, 20mm));
        let washers = union(move(pin, 30mm, 20mm, 18mm), move(pin, 40mm, 20mm, 18mm));";
    for (emit, told) in [
        ("assembly(reference(seated), washers)", [yes, no]),
        (
            "union(washers, reference(move(plug, 30mm, 20mm, 7mm)))",
            [yes, no],
        ),
        (
            "assembly(move(reference(seated), 0mm, 0mm, 50mm), washers)",
            [open; 2],
        ),
    ] {
        let claims = [
            ("clearance(washers, below) >= 3.9mm", told[0]),
            ("clearance(below, washers) >= 4.1mm", told[1]),
            ("volume(below) >= 339 * 1mm * 1mm * 1mm", yes),
            ("volume(below) >= 340 * 1mm * 1mm * 1mm", no),
        ];
        assert_fit("g6", under, emit, &claims);
    }
    // Two pockets for one part: each has it seated, and the second one is 0.02 mm too tight, by 4.07 mm³.
    let tight = "let tight = pocket_to_fit(box(70mm, 40mm, 25mm), plug.mate_outer, p6);
        let other = move(tight, 0mm, 100mm, 0mm);";
    for (emit, to_lid) in [
        ("assembly(tray, other, lid)", open),
        ("other; emit union(tray, lid)", yes),
    ] {
        let claims = [
            ("interference(pocket, plug) <= 0.5", yes),
            ("interference(plug, tray) <= 0.5", yes),
            ("interference(tight, plug) <= 0.5", no),
            ("interference(plug, tight) <= 5", yes),
            ("clearance(plug, lid) >= 10mm", to_lid),
        ];
        assert_fit("g6", tight, emit, &claims);
    }
}

// Value: protects=a pocket and the part that it is made for are measured as the deliverable makes them and where it
// puts them, and the part is seated in the pocket only where the deliverable does not have it; fails_when=a part that
// stands in the wall of its tray, or far above it, passes as if it were seated, a jig that is cut with the part
// decides where it is, or a tray whose wall is cut away is as near to the part as the whole one; why_new=the part was
// never a member of the deliverable; seam=Held::fit_in; no_claim=the seat itself (cli_build)
#[test]
fn a_part_is_measured_where_the_deliverable_puts_it_and_else_in_its_pocket() {
    let on = |x: i32| {
        format!(
            "glue(provide(base.top, Seat {{ d: 1mm }}, move(cylinder(1mm, 1mm, datum_z()), 5mm, 5mm, 10mm)),
                provide(tray.foot, Seat {{ d: 1mm }}, move(cylinder(1mm, 1mm, datum_z()), 5mm, 5mm, 0mm)));
            glue(provide(base.lid, Seat {{ d: 2mm }}, move(cylinder(1mm, 1mm, datum_z()), {x}mm, 20mm, 17mm)),
                provide(plug.foot, Seat {{ d: 2mm }}, cylinder(1mm, 1mm, datum_z())));"
        )
    };
    let (straight, shifted) = (on(30), on(33));
    // What `interference <= 0.5` and `clearance <= 5mm` come to: seated, in the wall, and far from it.
    let (seated, wall, far) = (["PASS", "PASS"], ["FAIL", "PASS"], ["PASS", "FAIL"]);
    for (fit, glue, emit, verdicts) in [
        // Where the deliverable puts it.
        (
            "g6",
            "",
            "assembly(plug, move(pocket, 1mm, 0mm, 0mm))",
            wall,
        ),
        ("g6", "", "union(move(pocket, 0mm, 0mm, 100mm), plug)", far),
        ("g6", "", "assembly(pocket, seated)", seated),
        (
            "g6",
            "",
            "assembly(tray, move(plug, 33mm, 20mm, 7mm))",
            wall,
        ),
        (
            "g6",
            "",
            "assembly(pocket, move(seated, 0mm, 0mm, 90mm))",
            far,
        ),
        ("g6", &straight, "assembly(base, plug, tray)", seated),
        ("g6", &shifted, "assembly(base, plug, tray)", wall),
        // In a group that is moved, and in one body with something else.
        (
            "g6",
            "",
            "union(move(union(tray, seated), 0mm, 9mm, 50mm), far)",
            seated,
        ),
        (
            "g6",
            "",
            "linear_pattern(union(tray, seated), 2, 90mm, datum_z())",
            seated,
        ),
        (
            "g6",
            "",
            "union(move(ribs, 9mm, 0mm, 0mm), move(seated, 9mm, 0mm, 0mm))",
            ["PASS", "INDETERMINATE"],
        ),
        (
            "g6",
            "",
            "union(move(ribs, 9mm, 0mm, 0mm), seated)",
            ["FAIL", "INDETERMINATE"],
        ),
        (
            "g6",
            "",
            "union(move(fuse(pocket, rib), 9mm, 0mm, 0mm), move(fuse(plug, pin), 39mm, 20mm, 7mm))",
            seated,
        ),
        // Two trays, one of them with the part in its wall.
        (
            "g6",
            "",
            "union(tray, seated, move(tray, 90mm, 0mm, 0mm), move(seated, 90mm, 0mm, 0mm))",
            ["PASS", "INDETERMINATE"],
        ),
        (
            "g6",
            "",
            "union(tray, seated, move(tray, 90mm, 0mm, 0mm), move(seated, 93mm, 0mm, 0mm))",
            ["FAIL", "INDETERMINATE"],
        ),
        // In the pocket.
        ("g6", "", "assembly(tray)", seated),
        ("p6", "", "move(tray, 9mm, 0mm, 0mm)", wall),
        (
            "p6",
            "",
            "assembly(pocket, cut(slab, union(plug, far)))",
            wall,
        ),
        (
            "g6",
            "",
            "assembly(pocket, cut(slab, fuse(plug, pin)))",
            seated,
        ),
        ("p6", "", "assembly(ribs)", ["FAIL", "INDETERMINATE"]),
        (
            "g6",
            "",
            "union(cut(pocket, move(box(70mm, 40mm, 60mm), -5mm, -5mm, -5mm)), far)",
            far,
        ),
        // Nobody emits the pocket.
        (
            "g6",
            "",
            "assembly(box(60mm, 40mm, 25mm))",
            ["INDETERMINATE"; 2],
        ),
    ] {
        let claims = [
            ("interference(pocket, plug) <= 0.5", verdicts[0]),
            ("clearance(pocket, plug) <= 5mm", verdicts[1]),
        ];
        assert_fit(fit, glue, emit, &claims);
    }
    // The tray that is cut from the pocket, and a third body, whatever they are put together with.
    let of_others = [
        ("interference(tray, plug) <= 0.1", "PASS"),
        ("interference(tray, plug) >= 5", "FAIL"),
        ("clearance(plug, lid) >= 10mm", "PASS"),
        ("clearance(plug, lid) >= 40mm", "FAIL"),
    ];
    for emit in ["assembly(tray, lid)", "union(lid, tray)", "tray; emit lid"] {
        assert_fit("g6", "", emit, &of_others);
    }
    assert_fit("g6", "", "assembly(tray)", &of_others[..2]);
}

// Value: protects=a piece that is cut out of an emitted part, or of several, to measure it is told as exactly as a piece
// of a `fuse`: where the deliverable has the part, whoever called the function that makes it, and its volume
// anywhere; fails_when=the slice under a leg is INDETERMINATE since nobody emits it, or passes where it was built
// although the leg is emitted 50 mm higher or a connector puts it there; why_new=no operand above was cut out of a
// part for nothing but to measure it; seam=held::add_pieces; no_claim=a piece of a part that is moved (open)
#[test]
fn a_piece_that_is_cut_out_is_measured_where_the_part_is() {
    let (yes, no, open) = ("PASS", "FAIL", "INDETERMINATE");
    let (known, unknown) = ([yes, no], [open; 2]);
    // The leg stands on 30 x 30 mm, 3 mm above the floor and 6 mm below the plate.
    let parts = "let left = leg(30mm); let plate = move(box(60mm, 60mm, 5mm), -10mm, -10mm, 40mm);
        let floor = move(box(60mm, 60mm, 5mm), 0mm, 0mm, -8mm); let slice = box(99mm, 99mm, 0.1mm);
        let half = move(box(99mm, 99mm, 99mm), 10mm, -20mm, -20mm); let on = cylinder(1mm, 1mm, datum_z());
        let sole = intersect(leg(30mm), slice); let foot = cut(left, move(half, -30mm, 0mm, 20.1mm));
        let rest = cut(union(left, plate), half); let longer = intersect(leg(31mm), slice);
        let copy = intersect(move(left, 0mm, 0mm, 1mm), half); let round = intersect(fillet(left, 1mm), half);";
    // The second one is put on the first, where the leg ends and the plate begins.
    let glue = |a: &str, from: i32, b: &str, to: i32| {
        format!(
            "glue(provide({a}.on, Seat {{ d: 1mm }}, move(on, 15mm, 15mm, {from}mm)),
                provide({b}.at, Seat {{ d: 1mm }}, move(on, 15mm, 15mm, {to}mm)));"
        )
    };
    let plate_on_leg = glue("left", 34, "plate", 40);
    let leg_on_plate = glue("plate", 40, "left", 34);
    let pinned = "assembly(fuse(left, move(on, 15mm, 15mm, 33.5mm)), plate, floor)";
    let all_moved = "move(union(left, plate, floor), 0mm, 0mm, 50mm)";
    let moved = "assembly(move(left, 0mm, 0mm, 50mm), plate, floor)";
    let again_moved = "union(move(leg(30mm), 0mm, 0mm, 50mm), plate, floor)";
    for (glue, emit, of_leg, of_both) in [
        ("", "assembly(left, plate, floor)", known, known),
        ("", "union(plate, leg(30mm), floor)", known, known),
        ("", "left; emit plate; emit floor", known, known),
        ("", pinned, known, known),
        ("", all_moved, known, known),
        ("", moved, unknown, unknown),
        ("", again_moved, unknown, unknown),
        (
            &plate_on_leg,
            "assembly(left, plate, floor)",
            known,
            unknown,
        ),
        (
            &leg_on_plate,
            "assembly(plate, left, floor)",
            unknown,
            unknown,
        ),
    ] {
        let mut claims = vec![
            ("volume(sole) >= 80 * 1mm * 1mm * 1mm", yes),
            ("volume(sole) >= 100 * 1mm * 1mm * 1mm", no),
            ("volume(foot) >= 80 * 1mm * 1mm * 1mm", yes),
            ("volume(rest) >= 11000 * 1mm * 1mm * 1mm", no),
            ("volume(longer) <= 100 * 1mm * 1mm * 1mm", yes),
            ("clearance(sole, floor) >= 2.9mm", of_leg[0]),
            ("clearance(floor, sole) <= 2.9mm", of_leg[1]),
            ("clearance(foot, floor) <= 3.1mm", of_leg[0]),
            ("clearance(floor, foot) >= 3.1mm", of_leg[1]),
            ("clearance(rest, floor) >= 2.9mm", of_both[0]),
            ("clearance(rest, floor) >= 3.1mm", of_both[1]),
        ];
        // (Of `leg(30mm)` they are bodies of their own.)
        if emit.contains("left") {
            claims.push(("clearance(copy, floor) >= 1mm", open));
            claims.push(("clearance(round, floor) >= 1mm", open));
        }
        let told = obligations(&claims);
        let source = format!(
            "struct Seat {{ d: Length }}
            fn leg(h: Length) -> Solid {{
                return fuse(box(30mm, 30mm, 4mm), move(box(20mm, 20mm, h), 5mm, 5mm, 4mm));
            }}
            fn main() {{ process fdm; {parts} {glue} {told} emit {emit}; }}"
        );
        let (_, said) = verify(&source);
        assert_said(&source, &said, &claims);
        let alone = said
            .lines()
            .filter(|l| l.contains("which no deliverable holds"));
        let alone: Vec<&str> = alone.filter(|l| l.starts_with("PASS: ")).collect();
        assert!(
            matches!(alone[..], [one] if one.contains("volume(longer)")),
            "{said}"
        );
    }
}

// Value: protects=in a design with a printed screw and a pivot a piece of a part that stands where it was built is
// measured there, and one of a part that turns or is moved is not; fails_when=the head without the face that it
// touches is INDETERMINATE since the design is a mechanism, or a slice of the screw passes at one angle;
// why_new=the pieces above are in designs without printed screws; seam=held::turned; no_claim=the parts themselves
// (cli_mechanism_proofs)
#[test]
fn a_piece_in_a_mechanism_is_measured_where_its_part_stands_still() {
    let parts = "let hole = move(rotate(printed_thread_hole(6mm, 1mm, 8mm), 1, 0, 0, 180deg), 10mm, 10mm, 12mm);
        let block = cut(box(20mm, 20mm, 12mm), hole); let beside = move(box(20mm, 20mm, 12mm), 20mm, 0mm, 0mm);
        let thread = printed_thread(6mm, 1mm, 5mm);
        let shoulder = move(cylinder(7mm, 4.2mm, datum_z()), 0mm, 0mm, -4.2mm);
        let head = move(extrude(regular_profile(6, 10mm), 4mm, datum_z()), 0mm, 0mm, -8.2mm);
        let turns = fuse(head, shoulder, thread); screw(hole, thread);
        let bore = cylinder(7.4mm, 4mm, datum_z());
        let link = cut(move(box(30mm, 10mm, 4mm), -5mm, -5mm, 0mm), bore);
        pivot(provide(turns.shoulder, Axle { d: 7mm }, shoulder), provide(link.bore, Axle { d: 7.4mm }, bore));
        let floor = move(box(60mm, 60mm, 5mm), -10mm, -10mm, -6mm);
        let wide = move(box(99mm, 99mm, 1mm), -40mm, -40mm, 0mm);
        let free = cut(union(block, beside), wide); let under = intersect(beside, wide);
        let of_turning = intersect(turns, move(wide, 0mm, 0mm, -8.2mm)); let of_link = intersect(link, wide);";
    // The blocks stand 1 mm above the floor.
    let claims = [
        ("clearance(free, floor) >= 1.9mm", "PASS"),
        ("clearance(free, floor) >= 2.1mm", "FAIL"),
        ("clearance(floor, free) <= 2.1mm", "PASS"),
        ("interference(under, floor) <= 0.1", "PASS"),
        ("clearance(under, floor) <= 0.9mm", "FAIL"),
        ("volume(under) >= 399 * 1mm * 1mm * 1mm", "PASS"),
        ("volume(under) >= 401 * 1mm * 1mm * 1mm", "FAIL"),
        ("volume(of_turning) >= 1 * 1mm * 1mm * 1mm", "PASS"),
        ("clearance(of_turning, floor) >= 1mm", "INDETERMINATE"),
        ("clearance(of_link, floor) >= 1mm", "INDETERMINATE"),
    ];
    let told = obligations(&claims);
    for emit in [
        "assembly(block, beside, turns, link, floor)",
        "union(block, turns, link, beside, floor)",
    ] {
        let source = format!(
            "struct Axle {{ d: Length }}
            fn main() {{ process fdm; {parts} {told} emit {emit}; }}"
        );
        assert_says(&source, &claims);
    }
    let moved = "assembly(block, move(beside, 0mm, 0mm, 30mm), turns, link, floor)";
    let open = [
        ("clearance(free, floor) >= 1.9mm", "INDETERMINATE"),
        ("clearance(under, floor) >= 0.9mm", "INDETERMINATE"),
        ("volume(under) >= 399 * 1mm * 1mm * 1mm", "PASS"),
    ];
    let told = obligations(&open);
    let source = format!(
        "struct Axle {{ d: Length }}
        fn main() {{ process fdm; {parts} {told} emit {moved}; }}"
    );
    assert_says(&source, &open);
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

// Value: protects=a part that a connector places is measured there, whatever pattern of it stands where it was built;
// fails_when=the obligations on the machine are INDETERMINATE since the deliverable has the part in a pattern as well;
// why_new=the patterns above are in designs without connectors; seam=Frame::of_own; no_claim=the copies of the pattern
#[test]
fn a_member_that_a_connector_places_goes_before_its_pattern() {
    // The knob stands on the lid, the lid on the base: 5 mm between knob and base, 10 mm from the base to the post.
    let parts = "let base = box(40mm, 40mm, 5mm); let lid = box(40mm, 40mm, 5mm);
        let knob = move(box(10mm, 10mm, 10mm), 60mm, 20mm, 0mm);
        let post = move(box(5mm, 5mm, 40mm), 50mm, 0mm, 0mm);
        let on = cylinder(1mm, 1mm, datum_z());
        glue(provide(base.top, Seat { d: 1mm }, move(on, 5mm, 5mm, 5mm)),
            provide(lid.foot, Seat { d: 1mm }, move(on, 5mm, 5mm, 0mm)));
        glue(provide(lid.top, Seat { d: 1mm }, move(on, 5mm, 5mm, 5mm)),
            provide(knob.foot, Seat { d: 1mm }, move(on, 65mm, 25mm, 0mm)));
        let machine = union(base, union(lid, knob));";
    let claims = [
        ("interference(machine) <= 0", "PASS"),
        ("interference(machine) >= 1", "FAIL"),
        ("clearance(base, knob) >= 4mm", "PASS"),
        ("clearance(knob, base) >= 6mm", "FAIL"),
        ("clearance(machine, post) >= 9mm", "PASS"),
        ("clearance(post, machine) >= 11mm", "FAIL"),
    ];
    let told = obligations(&claims);
    for emit in [
        "assembly(base, lid, knob, post, linear_pattern(knob, 3, 15mm, datum_z()))",
        "union(base, knob, linear_pattern(knob, 2, 100mm, datum_z()), post, lid)",
    ] {
        let source = format!(
            "struct Seat {{ d: Length }}
            fn main() {{ process fdm; {parts} {told} emit {emit}; }}"
        );
        assert_says(&source, &claims);
    }
    // In a section view the connectors put nothing together, as they do with the union by itself: 20 mm between the two.
    let claims = [
        ("interference(machine) <= 0", "INDETERMINATE"),
        ("clearance(base, knob) >= 19mm", "PASS"),
    ];
    let told = obligations(&claims);
    let source = format!(
        "struct Seat {{ d: Length }}
        fn main() {{ process fdm; {parts} {told}
            emit cut(union(machine, post), move(box(99mm, 99mm, 99mm), 20mm, -1mm, -1mm)); }}"
    );
    assert_says(&source, &claims);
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
    // Nothing is left of the box from 10 mm on: no obligation is near its threshold there, or not that alone.
    for told in ["", "obligation(clearance(p, far) <= 20mm, fdm);"] {
        let cut = format!(
            "fn part(w: Length) -> Part {{
                let p = cut(box(10mm, 10mm, 10mm), move(box(w, 12mm, 12mm), 0mm, -1mm, -1mm));
                let far = move(box(10mm, 10mm, 10mm), 20mm + w, 0mm, 0mm);
                {told}
                return assembly(p, far);
            }}
            fn main() {{ process fdm; emit part(w: 9mm); }}"
        );
        let (code, said) = optimize(&cut, "w", "9.998..10.002", ["--maximize", "param"]);
        assert_eq!(code, Some(0), "{said}");
        let best = number(&said, "best known w = ");
        let open = number(&said, "not known: w = ");
        assert!(best < 10.0 && open > best, "{said}");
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

/// What a deliverable makes of one of the boxes `p`, `q`, `r`.
#[derive(Clone, Copy, Debug, PartialEq)]
enum How {
    Itself,
    /// Fused with a bar that goes through all three places.
    Fused,
    /// 2 mm cut off on either side towards its neighbours.
    Shaved,
    /// One half cut off.
    Halved,
    /// A slab is cut with it.
    Tool,
    Rounded,
    /// A slab is cut with something made from it.
    RoundedTool,
}

/// What a measurement of a box as it was built says of what is emitted.
#[derive(Clone, Copy, Debug, PartialEq, PartialOrd)]
enum Says {
    All,
    /// What holds the more the less there is of it.
    Less,
    Nothing,
    /// Of some members of an operand alone: what `Less` would leave open is open, and nothing is decided.
    Open,
    /// The same as they are: what these violate is violated, a distance that is too small or a volume that is too large.
    Some,
    /// The same of a part of them, or of members whose places nothing tells: such a violation is open.
    SomeLess,
    SomeNothing,
}

/// One box in one deliverable, moved by the `move` of this number or where it was built.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Has {
    how: How,
    moved: Option<usize>,
    /// Where a connector sets it, or the body that it is a piece of.
    seat: Option<[f64; 3]>,
}

impl Has {
    /// As it is where it was built.
    const ITSELF: Has = Has {
        how: How::Itself,
        moved: None,
        seat: None,
    };

    /// Whether it is a piece of a body that a connector moves. It is measured as it was built.
    fn is_carried(&self) -> bool {
        self.seat.is_some() && self.how != How::Itself
    }

    /// Where the deliverable has these `corners`.
    fn place(&self, corners: [[f64; 3]; 2]) -> [[f64; 3]; 2] {
        let seat = self.seat.unwrap_or_default();
        let up = 20.0 * self.moved.unwrap_or(0) as f64;
        corners.map(|[x, y, z]| [x + seat[0], y + seat[1], z + seat[2] + up])
    }
}

impl How {
    fn says(self) -> Says {
        match self {
            How::Itself | How::Fused | How::Tool => Says::All,
            How::Shaved | How::Halved => Says::Less,
            How::Rounded | How::RoundedTool => Says::Nothing,
        }
    }

    fn is_tool(self) -> bool {
        matches!(self, How::Tool | How::RoundedTool)
    }

    /// What there is of the `part` then, relative to where it is moved to: its lower and its upper corner.
    fn emitted(self, part: usize) -> [[f64; 3]; 2] {
        let y = 14.0 * part as f64;
        match self {
            How::Shaved => [[0.0, y + 2.0, 0.0], [10.0, y + 8.0, 10.0]],
            How::Halved => [[0.0, y, 0.0], [5.0, y + 10.0, 10.0]],
            _ => [[0.0, y, 0.0], [10.0, y + 10.0, 10.0]],
        }
    }
}

/// An operand: its name, the boxes it is made of, and whether it is they (and no copy of one).
type Operand = (&'static str, &'static [usize], bool);

/// The three boxes, 4 mm apart, and one to three deliverables that have something of them.
struct Boxes {
    deliverables: Vec<[Option<Has>; 3]>,
    /// A connector places something in the design.
    glued: bool,
    /// Neither that nor an `assembly`.
    grouped: bool,
}

impl Boxes {
    fn uses(&self, part: usize) -> impl Iterator<Item = Has> + '_ {
        self.deliverables.iter().filter_map(move |d| d[part])
    }

    /// Whether no deliverable has anything to do with the box, and it stands where it was built.
    fn is_free(&self, part: usize) -> bool {
        self.grouped && self.uses(part).next().is_none()
    }

    /// What deliverable `d` has of the box. One that is only cut with it says nothing of a box that is emitted.
    fn has(&self, d: &[Option<Has>; 3], part: usize) -> Option<Has> {
        let emitted = self.uses(part).any(|has| !has.how.is_tool());
        match d[part] {
            None => self.is_free(part).then_some(Has::ITSELF),
            Some(has) if has.how == How::RoundedTool || emitted && has.how.is_tool() => None,
            has => has,
        }
    }

    /// What all the deliverables together say of the box, and how it is there (`None`: at several places).
    fn anywhere(&self, part: usize) -> (Says, Option<Has>) {
        if self.is_free(part) {
            return (Says::All, Some(Has::ITSELF));
        }
        let all: Vec<Has> = self.uses(part).collect();
        let emitted = all.iter().any(|has| !has.how.is_tool());
        let member = |has: &&Has| has.how == How::Itself && has.moved.is_none();
        let members = || all.iter().filter(member);
        if let Some(first) = members().next() {
            // (Where a connector sets it in one of them it is not where it was built.)
            let set = members().find(|has| has.seat.is_some());
            return (Says::All, Some(*set.unwrap_or(first)));
        }
        let whole = |has: &&Has| matches!(has.how, How::Itself | How::Fused);
        let mut home = all.iter().filter(|has| whole(has) && has.moved.is_none());
        if let Some(first) = home.next() {
            let one = home.all(|has| has.seat == first.seat);
            return (Says::All, one.then_some(*first));
        }
        // A part of it that is not moved, or the hole of it.
        let rounded = |has: &Has| has.how == How::Rounded && has.moved.is_none();
        let open = emitted && all.iter().any(rounded);
        let less = |has: &&Has| {
            has.moved.is_none()
                && match emitted {
                    true => has.how.says() == Says::Less,
                    false => has.how == How::Tool,
                }
        };
        let mut home = all.iter().filter(|has| !open && less(has));
        if let Some(first) = home.next() {
            let one = home.all(|has| has.seat == first.seat);
            return (first.how.says(), one.then_some(*first));
        }
        let moved = all.iter().any(|has| whole(&has));
        let counts = |has: &&Has| match (emitted, moved) {
            (true, true) => has.how.says() != Says::Nothing && !has.how.is_tool(),
            (true, false) => !has.how.is_tool(),
            (false, _) => has.how == How::Tool,
        };
        let told: Vec<&Has> = all.iter().filter(counts).collect();
        let Some(first) = told.first() else {
            return (Says::Nothing, None);
        };
        let says = told.iter().map(|has| has.how.says());
        let says = says.fold(Says::All, |a, b| if a > b { a } else { b });
        let one = told
            .iter()
            .all(|has| (has.moved, has.seat) == (first.moved, first.seat));
        (says, one.then_some(**first))
    }

    /// Whether these stand to each other as they were built, or where connectors set them as members of a union.
    fn is_one_body<'a>(mut there: impl Iterator<Item = &'a Has> + Clone) -> bool {
        let members = there.clone().all(|has| has.how == How::Itself);
        let Some(first) = there.next() else {
            return true;
        };
        there.all(|has| has.moved == first.moved && (members || has.seat == first.seat))
    }

    /// What each deliverable, or all of them together, say of how two operands stand to each other, and what
    /// `measure` gives there.
    fn told(&self, a: Operand, b: Operand, measure: &dyn Fn(&At) -> f64) -> Vec<(Says, f64)> {
        let built = |part: usize| Some(How::Itself.emitted(part));
        let as_built = measure(&built);
        let of: Vec<usize> = a.1.iter().chain(b.1).copied().collect();
        let itself = [a, b].iter().all(|operand| {
            let free = operand.1.iter().all(|&part| self.is_free(part));
            operand.2 || free
        });
        if !itself {
            return vec![(Says::Nothing, as_built)];
        }
        let all_free = of.iter().all(|&part| self.is_free(part));
        if a == b && a.1.len() == 1 && !all_free {
            // One solid is the same wherever it is.
            let all = self.deliverables.iter();
            let known = all.filter_map(|d| Some(self.has(d, a.1[0])?.how.says()));
            let best = known.fold(Says::Nothing, |a, b| if a < b { a } else { b });
            return vec![(best, as_built)];
        }
        let (mut told, mut some_told, mut whole) = (Vec::new(), Vec::new(), false);
        for d in self.deliverables.iter().filter(|_| !all_free) {
            let some = |parts: &[usize]| parts.iter().any(|&part| self.has(d, part).is_some());
            if !some(a.1) || !some(b.1) {
                continue;
            }
            let mut there: Vec<(usize, Has)> = Vec::new();
            for &part in &of {
                there.extend(self.has(d, part).map(|has| (part, has)));
            }
            let says = there.iter().map(|(_, has)| has.how.says());
            let mut says = says.fold(Says::All, |a, b| if a > b { a } else { b });
            if there.iter().any(|(_, has)| has.moved != there[0].1.moved) {
                says = Says::Nothing;
            }
            // (Of a piece of a body that a connector moves it is only known how it stands to the rest of that.)
            let carried = there.iter().filter(|(_, has)| has.is_carried()).count();
            if ![0, there.len()].contains(&carried) {
                says = Says::Nothing;
            }
            let at = |part: usize| {
                let (_, has) = there.iter().find(|(there, _)| *there == part)?;
                Some(has.place(How::Itself.emitted(part)))
            };
            if there.len() == of.len() {
                whole = true;
                told.push((says, measure(&at)));
            } else if there.iter().any(|(part, _)| *part != there[0].0) {
                // Some of the members of a union. As they were built they say nothing else than the rest.
                match says {
                    Says::All if !self.glued => {}
                    Says::All | Says::Less if self.glued => some_told.push((says, measure(&at))),
                    _ => some_told.push((says, as_built)),
                }
            }
        }
        // (Where none has all of them, and what each has is known, all together are asked.)
        let known = some_told.iter().all(|(says, _)| *says != Says::Nothing);
        if !whole && known {
            // Parts of different deliverables. (Where a connector places a part, two deliverables say nothing of
            // where one stands to the other.)
            let says = match self.glued {
                true => Says::Nothing,
                false => self.together(&of),
            };
            told.push((says, as_built));
        }
        told.extend(some_told.into_iter().map(|(says, value)| {
            let says = match says {
                Says::All => Says::Some,
                Says::Less if whole || self.glued => Says::SomeLess,
                Says::Less => Says::Open,
                _ if whole => Says::SomeNothing,
                _ => Says::Nothing,
            };
            (says, value)
        }));
        told
    }

    /// What all the deliverables together say of these boxes.
    fn together(&self, of: &[usize]) -> Says {
        let all: Vec<_> = of.iter().map(|&part| self.anywhere(part)).collect();
        let says = all.iter().map(|(says, _)| *says);
        let says = says.fold(Says::All, |a, b| if a > b { a } else { b });
        let there: Option<Vec<Has>> = all.iter().map(|(_, at)| *at).collect();
        let one = there.is_some_and(|there| Boxes::is_one_body(there.iter()));
        match one || of.iter().all(|part| *part == of[0]) {
            true => says,
            false => Says::Nothing,
        }
    }

    /// What they say of the volume of an operand: it is the same wherever each part of it stands, and where two of
    /// them stand to each other as they were built. That of a part that nobody emits is told of itself.
    fn told_of_volume(&self, (_, of, itself): Operand) -> Says {
        let emitted = of.iter().filter(|&&part| self.uses(part).next().is_some());
        let less = |a: Says, b: Says| if a > b { a } else { b };
        let all: Vec<_> = emitted.map(|&part| self.anywhere(part)).collect();
        let says = all.iter().map(|(says, _)| *says).fold(Says::All, less);
        if !itself && !all.is_empty() {
            return Says::Nothing;
        }
        if all.is_empty() || of.len() == 1 || says == Says::Nothing {
            return says;
        }
        let there: Option<Vec<Has>> = all.iter().map(|(_, at)| *at).collect();
        let mut apart = !there.is_some_and(|there| Boxes::is_one_body(there.iter()));
        // (Where one deliverable has both of them, that is what is asked for.)
        let mut at_once: Option<Says> = None;
        for d in &self.deliverables {
            let there = of.iter().filter_map(|&part| self.has(d, part));
            let tells = |has: &Has| has.how.says() != Says::Nothing;
            let there: Vec<Has> = there.filter(tells).collect();
            apart |= !Boxes::is_one_body(there.iter());
            if there.len() == of.len() {
                let says = there.iter().map(|has| has.how.says());
                let says = says.fold(Says::All, less);
                at_once = Some(at_once.map_or(says, |best| if says < best { says } else { best }));
            }
        }
        // (Two that nothing says of what they share hold no more than both, and no less than one.)
        match at_once.unwrap_or(says) {
            Says::All if apart => Says::Less,
            says => says,
        }
    }
}

/// What there is of each box.
type At<'a> = dyn Fn(usize) -> Option<[[f64; 3]; 2]> + 'a;

/// The metric, its unit and how far from its value the bounds are, how it is measured, what the deliverables say
/// and the value there, and whether it is a lower bound that holds the more the less there is.
type Claim<'a> = (
    String,
    &'a str,
    f64,
    &'a dyn Fn(&At) -> f64,
    Vec<(Says, f64)>,
    bool,
);

/// How far two boxes are from each other.
fn distance([a, b]: [[[f64; 3]; 2]; 2]) -> f64 {
    let apart = (0..3).map(|k| (a[0][k] - b[1][k]).max(b[0][k] - a[1][k]).max(0.0));
    apart.map(|d| d * d).sum::<f64>().sqrt()
}

/// How much two boxes share.
fn shared([a, b]: [[[f64; 3]; 2]; 2]) -> f64 {
    let sides = (0..3).map(|k| (a[1][k].min(b[1][k]) - a[0][k].max(b[0][k])).max(0.0));
    sides.product()
}

/// Three boxes 4 mm apart, one to four deliverables that hold them as they are, fused, cut, as holes, rounded, moved
/// or not at all, some of them also in a second way, and obligations on two of them, on one alone, on a union or a
/// copy that nobody emits. `glued`: a connector places something else in the design (and here half the time one of the
/// boxes or a body with some of them); `grouped`: neither that nor an `assembly`.
fn random_parts(r: &mut Random, glued: bool, grouped: bool, tally: &mut Tally) -> String {
    const PARTS: [&str; 3] = ["p", "q", "r"];
    let mut emits = String::new();
    let mut moves = 0;
    // What a connector sets on `seat` (where a deliverable has both): its text, what it has of the boxes, and how far
    // that is.
    let seated = (!grouped && r.below(2) == 0).then(|| {
        let (text, how, parts): (&str, How, &[usize]) = r.of(&[
            ("p", How::Itself, &[0]),
            ("p", How::Itself, &[0]),
            ("q", How::Itself, &[1]),
            ("fuse(p, bar)", How::Fused, &[0]),
            ("fuse(p, q, bar)", How::Fused, &[0, 1]),
            ("cut(fuse(p, q, bar), shave)", How::Shaved, &[0, 1]),
            ("cut(p, half)", How::Halved, &[0]),
            ("cut(slab, both)", How::Tool, &[0, 1]),
            ("fillet(p, 1mm)", How::Rounded, &[0]),
        ]);
        let by = r.of(&[
            [0.0, 0.0, -30.0],
            [0.0, 7.0, 0.0],
            [0.0, -9.0, 0.0],
            [35.0, 0.0, 0.0],
        ]);
        (text, how, parts, by)
    });
    let glued = glued || seated.is_some();
    let mut boxes = Boxes {
        deliverables: Vec::new(),
        glued,
        grouped,
    };
    for _ in 0..1 + r.below(3) {
        // (A solid that touches none of the others, so that there are two of them.)
        let mut members = vec!["move(box(1mm, 1mm, 1mm), 0mm, 0mm, 90mm)".to_string()];
        let seated = seated.filter(|_| r.below(4) > 0);
        let is_set = seated.is_some() && r.below(4) > 0;
        let hows = [
            How::Itself,
            How::Fused,
            How::Shaved,
            How::Halved,
            How::Tool,
            How::Rounded,
            How::RoundedTool,
        ];
        let chosen = PARTS.map(|_| {
            let how = hows[[0, 0, 0, 1, 1, 2, 3, 4, 4, 5, 6][r.below(11)]];
            (r.below(8) > 0).then_some((how, r.below(3) == 0))
        });
        let mut has: [Option<Has>; 3] = [None; 3];
        let mut chosen = chosen;
        if let Some((_, how, parts, by)) = seated {
            if is_set {
                members.insert(0, "seat".to_string());
            }
            members.push("set".to_string());
            for &part in parts {
                chosen[part] = None;
                has[part] = Some(Has {
                    how,
                    seat: is_set.then_some(by),
                    ..Has::ITSELF
                });
            }
        }
        for how in hows {
            for is_moved in [false, true] {
                let mut parts: Vec<usize> = Vec::new();
                parts.extend((0..3).filter(|&part| chosen[part] == Some((how, is_moved))));
                // Each by itself, or all in one body.
                let by_itself = matches!(how, How::Rounded | How::RoundedTool)
                    || how == How::Itself && !is_moved;
                let size = if by_itself { 1 } else { 3 };
                for body in parts.chunks(size) {
                    let names: Vec<&str> = body.iter().map(|&part| PARTS[part]).collect();
                    let all = match names[..] {
                        [one] => one.to_string(),
                        ["p", "q"] if r.below(2) == 0 => "both".to_string(),
                        _ => format!("union({})", names.join(", ")),
                    };
                    let fused = format!("fuse({}, bar)", names.join(", "));
                    let mut body_text = match (how, r.below(2)) {
                        (How::Itself, _) => all,
                        (How::Fused, _) => fused,
                        (How::Shaved, 0) => format!("cut({fused}, shave)"),
                        (How::Shaved, _) => format!("cut({all}, shave)"),
                        (How::Halved, 0) => format!("cut({all}, half)"),
                        (How::Halved, _) => format!("intersect({all}, left)"),
                        (How::Tool, 0) => format!("cut(slab, {all})"),
                        (How::Tool, _) => {
                            let cut = |of: String, name: &&str| format!("cut({of}, {name})");
                            names.iter().fold("slab".to_string(), cut)
                        }
                        (How::Rounded, _) => format!("fillet({all}, 1mm)"),
                        (How::RoundedTool, _) => format!("cut(slab, fillet({all}, 1mm))"),
                    };
                    let mut moved = None;
                    if is_moved {
                        moves += 1;
                        moved = Some(moves);
                        body_text = format!("move({body_text}, 0mm, 0mm, {}mm)", 20 * moves);
                    }
                    members.push(body_text);
                    for &part in body {
                        has[part] = Some(Has {
                            how,
                            moved,
                            seat: None,
                        });
                    }
                }
            }
        }
        // A union of two members, and what is made with members besides, change nothing.
        let as_it_is =
            |part: usize| has[part].is_some_and(|x| (x.how, x.moved) == (How::Itself, None));
        if as_it_is(0) && as_it_is(1) && r.below(2) == 0 {
            let is_box =
                |text: &str| matches!(text, "p" | "q") || text == "set" && seated.is_some();
            let one_box = seated.is_none_or(|(text, ..)| matches!(text, "p" | "q"));
            if one_box {
                members.retain(|text| !is_box(text));
                members.push("both".to_string());
            }
        }
        for (part, uses) in [
            (0, ["cut(plank, p)", "cut(plank, both)", "cut(p, half)"]),
            (1, ["cut(plank, q)", "cut(plank, group)", "cut(both, half)"]),
        ] {
            // (Boxes that a connector sets into one another are no tool.)
            let into = seated.is_some_and(|(.., by)| by[1] == 7.0);
            let others = uses.map(|text| {
                let two = text.contains("both") || text.contains("group");
                !two || as_it_is(1 - part) && !into
            });
            let k = r.below(6);
            if as_it_is(part) && k < 3 && others[k] {
                members.push(uses[k].to_string());
            }
        }
        // So is a copy of a piece, of what is left of a part or of a hole, also as the second of a pattern.
        for at in 0..members.len() {
            let text = &members[at];
            let made = text.starts_with("fuse(")
                || text.starts_with("cut(")
                || text.starts_with("intersect(");
            if made && r.below(5) == 0 {
                match r.below(2) {
                    0 => members.push(format!("move({text}, 0mm, 0mm, 300mm)")),
                    _ => members[at] = format!("linear_pattern({text}, 2, 300mm, datum_z())"),
                }
            }
        }
        // A copy beside the part is one more part.
        if has[0] == Some(Has::ITSELF) && r.below(4) == 0 {
            members.push("move(p, 0mm, 0mm, 200mm)".to_string());
        }
        let join = match grouped {
            true => "union",
            // (Something has to be put together then.)
            false if boxes.deliverables.is_empty() => "assembly",
            false => r.of(&["assembly", "union"]),
        };
        emits += &format!("emit {join}({});\n", members.join(", "));
        boxes.deliverables.push(has);
    }
    // (The two parts of a connector have to be in some deliverable.)
    let is_set = |d: &[Option<Has>; 3]| d.iter().flatten().any(|has| has.seat.is_some());
    if let Some((_, how, parts, by)) = seated.filter(|_| !boxes.deliverables.iter().any(is_set)) {
        emits += "emit assembly(seat, set);\n";
        let seat = Some(by);
        let has = |part: usize| {
            parts.contains(&part).then_some(Has {
                how,
                moved: None,
                seat,
            })
        };
        boxes.deliverables.push([0, 1, 2].map(has));
    }
    // And one of them, or two, by themselves.
    let alone: (&str, &[usize]) = r.of(&[("", &[]), ("", &[]), ("p", &[0]), ("both", &[0, 1])]);
    if !alone.0.is_empty() {
        emits += &format!("emit {};\n", alone.0);
        let has = |part: usize| alone.1.contains(&part).then_some(Has::ITSELF);
        boxes.deliverables.push([0, 1, 2].map(has));
    }
    let mut told = "let p = box(10mm, 10mm, 10mm);
        let q = move(box(10mm, 10mm, 10mm), 0mm, 14mm, 0mm);
        let r = move(box(10mm, 10mm, 10mm), 0mm, 28mm, 0mm);
        let bar = move(box(2mm, 42mm, 2mm), 4mm, -2mm, 4mm);
        let slice = box(14mm, 8mm, 14mm);
        let shave = union(move(slice, -2mm, -6mm, -2mm), move(slice, -2mm, 8mm, -2mm),
            move(slice, -2mm, 22mm, -2mm), move(slice, -2mm, 36mm, -2mm));
        let half = move(box(20mm, 60mm, 60mm), 5mm, -10mm, -10mm);
        let left = move(box(7mm, 60mm, 60mm), -2mm, -10mm, -10mm);
        let slab = move(box(30mm, 60mm, 5mm), -10mm, -10mm, -2mm);
        let both = union(p, q);
        let group = union(p, q);
        let copy = move(p, 0mm, 0mm, 1mm);
        let plank = move(box(30mm, 60mm, 5mm), -10mm, -10mm, 7mm);\n"
        .to_string();
    if let Some((text, _, _, [x, y, z])) = seated {
        told += &format!(
            "let seat = move(box(10mm, 10mm, 10mm), 200mm, 0mm, 0mm);
            let set = {text};
            glue(provide(seat.top, Seat {{ d: 1mm }}, move(cylinder(1mm, 1mm, datum_z()), 205mm, 5mm, 10mm)),
                provide(set.foot, Seat {{ d: 1mm }},
                    move(cylinder(1mm, 1mm, datum_z()), {:.0}mm, {:.0}mm, {:.0}mm)));\n",
            205.0 - x,
            5.0 - y,
            10.0 - z
        );
    }
    let (p, q, r3): (Operand, Operand, Operand) =
        (("p", &[0], true), ("q", &[1], true), ("r", &[2], true));
    let group: Operand = ("group", &[0, 1], true);
    let copy: Operand = ("copy", &[0], false);
    let mut operands = vec![
        (p, q),
        (q, r3),
        (p, r3),
        (group, r3),
        (r3, group),
        (copy, q),
        (p, p),
        (group, group),
    ];
    // (Without connectors a union that some deliverable has as such is where that has it, whatever the others do
    // with its members.)
    let both: Operand = ("both", &[0, 1], true);
    if glued {
        operands.extend([(p, q), (both, r3), (r3, both), (both, both)]);
    }
    for (a, b) in [(); 3].map(|()| r.of(&operands)) {
        // Of the boxes as they were built, and of what a deliverable has of them.
        let built = |part: usize| Some(How::Itself.emitted(part));
        let clearance = |at: &At| {
            let pairs = a.1.iter().flat_map(|&x| b.1.iter().map(move |&y| [x, y]));
            let pairs = pairs.filter_map(|[x, y]| Some(distance([at(x)?, at(y)?])));
            pairs.fold(f64::INFINITY, f64::min)
        };
        let volume = |at: &At| {
            let boxes = a.1.iter().filter_map(|&part| at(part));
            let sides = boxes.map(|[low, high]| (0..3).map(|k| high[k] - low[k]).product::<f64>());
            sides.sum::<f64>()
        };
        let within = |at: &At| match a.1[..] {
            [x, y] => at(x).zip(at(y)).map_or(0.0, |(x, y)| shared([x, y])),
            _ => 0.0,
        };
        let mut claims: Vec<Claim> = Vec::new();
        claims.push(match a == b {
            true => (
                format!("interference({})", a.0),
                "",
                0.5,
                &within,
                boxes.told(a, b, &within),
                false,
            ),
            false => (
                format!("clearance({}, {})", a.0, b.0),
                "mm",
                1.0,
                &clearance,
                boxes.told(a, b, &clearance),
                true,
            ),
        });
        // (Boxes that a connector sets into one another hold less, and where deliverables place them differently that is
        // known between two bounds.)
        let into = seated.is_some_and(|(_, how, _, by)| how == How::Itself && by[1] == 7.0);
        if r.below(2) == 0 && a != both && !(into && a.1.len() > 1) {
            let says = vec![(boxes.told_of_volume(a), volume(&built))];
            let name = format!("volume({})", a.0);
            claims.push((name, " * 1mm * 1mm * 1mm", 100.0, &volume, says, false));
        }
        for (metric, unit, step, measure, says, lower) in claims {
            let told_there = says.iter().find(|(says, _)| *says != Says::Nothing);
            let value = told_there.map_or(measure(&built), |(_, value)| *value);
            for (at_least, holds) in [(true, true), (false, true), (true, false), (false, false)] {
                // (One that holds and may be proven of a part is always there.)
                let sure = holds && at_least == lower;
                if !sure && r.below(4) > 0 {
                    continue;
                }
                let bound = if at_least == holds {
                    value - step
                } else {
                    value + step
                };
                // (None is near the value of another deliverable.)
                if bound < 0.0 || says.iter().any(|(_, value)| (value - bound).abs() < 0.2) {
                    continue;
                }
                let op = if at_least { ">=" } else { "<=" };
                told += &format!("obligation({metric} {op} {bound:.1}{unit}, fdm);\n");
                // (Of a part of the box the value is no smaller where it is a distance, and else no larger.)
                let verdict =
                    |(says, value): &(Says, f64)| match (says, (*value >= bound) == at_least) {
                        (Says::All, true) => 0,
                        (Says::All, false) => 1,
                        (Says::Less, true) if at_least == lower => 0,
                        (Says::Less, false) if at_least != lower => 1,
                        // (What decides nothing changes nothing: the others are asked, too.)
                        (Says::Open, holds) if holds == (at_least == lower) => 0,
                        (Says::Some, false) if at_least == lower => 1,
                        (Says::SomeLess, holds) if holds || at_least != lower => 0,
                        (Says::Some, _) => 0,
                        (Says::SomeNothing, _) if at_least != lower => 0,
                        _ => 2,
                    };
                let verdicts: Vec<usize> = says.iter().map(verdict).collect();
                let worst = [1, 2, 0]
                    .into_iter()
                    .find(|v| verdicts.contains(v))
                    .unwrap();
                tally[worst] += 1;
                // And it is so: a pass holds for what every deliverable has of the operands, and a failure is one of what
                // some deliverable has. (A volume is that of the part as one of them has all of it.)
                let of_volume = metric.starts_with("volume");
                let of: Vec<usize> = match of_volume {
                    true => a.1.to_vec(),
                    false => a.1.iter().chain(b.1).copied().collect(),
                };
                // (One that has only something else made from a part says nothing of that.)
                let tells = |has: Has| has.how.says() != Says::Nothing;
                let all_of = |d: &[Option<Has>; 3]| {
                    of.iter().all(|&part| boxes.has(d, part).is_some_and(tells))
                };
                let at_once = boxes.deliverables.iter().any(all_of);
                let so = |d: &[Option<Has>; 3]| {
                    let at = |part: usize| {
                        let has = boxes.has(d, part)?;
                        Some(has.place(has.how.emitted(part)))
                    };
                    let there = |of: &[usize]| of.iter().any(|&part| at(part).is_some());
                    let there = there(a.1) && (of_volume || there(b.1));
                    there.then(|| (measure(&at) >= bound) == at_least)
                };
                let so: Vec<bool> = boxes.deliverables.iter().filter_map(so).collect();
                let wrong = match worst {
                    // (Some members of a union are no more than the rest of it: they may be further away.)
                    0 if at_least == lower => so.contains(&false),
                    0 if a.1.len() + b.1.len() > 2 || so.is_empty() => false,
                    0 if of_volume => !so.contains(&true),
                    0 => so.contains(&false),
                    // (Else parts of different deliverables are measured where they were built.)
                    1 => at_once && !so.contains(&false),
                    _ => false,
                };
                assert!(
                    !wrong,
                    "{metric} {op} {bound}: {worst} {verdicts:?}\n{:?}",
                    boxes.deliverables
                );
            }
        }
    }
    told + &emits
}

/// The design of this number with nothing in it but [`random_parts`], and what its obligations come to.
fn random_uses(seed: usize) -> (String, Tally) {
    let mut random = Random(seed as u64 * 104729 + 7);
    let grouped = random.below(4) == 0;
    let mut tally = Tally::default();
    let parts = random_parts(&mut random, false, grouped, &mut tally);
    let head = "struct Seat { d: Length }\nfn main() {\nprocess fdm { infill: 1.0 };";
    (format!("{head}\n{parts}\n}}\n"), tally)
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
// parts moved together or apart, pieces of a `fuse`, holes, blanks, copies and unions that nobody emits,
// reference geometry and sparse infill; and over a range it gives the best value, and says whether a better one is open; fails_when=one of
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
        for seed in 4 * round..4 * round + 4 {
            let (source, [passed, failed, open]) = random_uses(seed);
            let tally = format!("{passed} passed, {failed} failed, {open} indeterminate");
            let (_, said) = verify(&source);
            if !said.contains(&tally) {
                let why = format!("uses {seed}: not {tally}\n{source}\n{said}");
                wrong.lock().unwrap().push(why);
            }
        }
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
            if let Some(why) = wrong_search(seed, range, round % 8 == 3) {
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
