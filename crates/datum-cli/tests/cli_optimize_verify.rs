//! `datum optimize` calls a value feasible when `datum verify` passes the design with that value written
//! in, and both measure what is emitted. Requires the default `occt` feature.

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
        said.contains("does not compile") && !said.contains("obligation"),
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
    let (mut accepted, mut glued) = (true, false);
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
                let weight = r.of(&[0.0052, 0.0092, 0.0189, 0.0301, 0.4]);
                let at_most = r.below(3) > 0;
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
                glue(provide(base.top, Seat { d: 1mm }, top), provide(a.foot, Seat { d: 1mm }, foot));"
                    .to_string(),
                clearance("a", "b", &mut tally),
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
        glued |= shapes.contains("glue(");
        functions += &format!(
            "fn rig{i}(gap: Length, s: Length) -> Part {{
                {shapes}\n{obligations}\n{}\nlet made = {result};\n{}\nreturn made;\n}}\n",
            r.of(&unused),
            r.of(&unused)
        );
        main += &format!(
            "{}\nemit rig{i}(gap: {gap}mm, s: {s:.0}mm);\n",
            r.of(&unused)
        );
    }
    // Two parts that several deliverables share, 4 mm from each other where they were built.
    if r.below(2) == 0 {
        main += "let p = box(10mm, 10mm, 10mm);
            let q = move(box(10mm, 10mm, 10mm), 0mm, 14mm, 0mm);
            obligation(clearance(p, q) >= 3mm, fdm);\n";
        // (Whether they stand together as they were built. Where a connector places a part of the design,
        // two deliverables say nothing of where one stands to the other.)
        let (emits, known) = r.of(&[
            ("emit assembly(p, q);", true),
            ("emit p; emit q;", !glued),
            ("emit q; emit union(p, q); emit p;", true),
            ("emit p; emit move(q, 0mm, 0mm, 9mm);", false),
            ("emit assembly(q, move(p, 0mm, 0mm, 50mm));", false),
            (
                "emit assembly(p, q); emit assembly(q, move(p, 0mm, 0mm, 50mm));",
                false,
            ),
            (
                "emit assembly(p, q); emit move(union(q, p), 0mm, 0mm, 50mm);",
                true,
            ),
            ("emit assembly(p, q, move(p, 0mm, 0mm, 50mm));", true),
        ]);
        main += emits;
        tally[if known { 0 } else { 2 }] += 1;
    }
    if hollow_last {
        main += hollow;
    }
    main += r.of(&unused);
    Made {
        source: format!("{functions}fn main() {{\n{main}\n}}\n"),
        tally: accepted.then_some(tally),
        built: !(hollow_first || hollow_last),
    }
}

// Value: protects=for every value of a parameter `optimize` says what `verify` says of the design with that
// value written in, and both say what is so: over one to three deliverables, unused shapes, connectors,
// parts moved together, reference geometry and sparse infill; fails_when=one of the two measures other
// shapes, in other places or by another rule than the other (issues #144, #145, #146, #177); why_new=each
// had its own tests; seam=discharge_with_check_view, verify_design; no_claim=printed screws and joints
// (above), what the kernel measures (boxes)
#[test]
fn optimize_and_verify_say_the_same_of_every_value() {
    let more = std::env::var("DATUM_OPTIMIZE_ROUNDS").ok();
    let rounds = more.and_then(|n| n.parse().ok()).unwrap_or(40);
    let next = std::sync::atomic::AtomicUsize::new(0);
    let wrong = std::sync::Mutex::new(Vec::new());
    let counts = std::sync::Mutex::new(std::collections::BTreeMap::new());
    let check = |round: usize| {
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
