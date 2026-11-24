//! Table-driven, whole-pipeline tests for the GENERAL UNIT ALGEBRA (plan W1, D6/D9).
//!
//! Every case is a complete program run through [`datum_core::compile`] (lex → parse →
//! typeck → eval → check), so the static rule (typeck) and the runtime value (eval)
//! are both exercised:
//!
//! - **accepted** cases bind derived dimensions through type annotations (`Force`,
//!   `Stress`, `Area`, …) and pin their VALUES with `require(...)` (every requirement
//!   must hold, so a mis-scaled `kN`/`GPa` or a wrong `N/mm²` fails);
//! - **rejected** cases pin the E-code and the message naming the dimensions.
//!
//! The preserved pre-W1 rules (`2.0mm + 20deg`, Count preservation, the ratio→Count
//! coercion) are covered here too; the byte-level contract for every existing example
//! and negative fixture is the golden snapshot (`crates/datum-cli/tests/golden_check.rs`).

use datum_core::compile;
use datum_core::diag::Severity;

/// A complete program whose `part()` runs `body` before returning a unit box.
fn program(body: &str) -> String {
    format!(
        "fn main() {{\n    process fdm;\n    emit part();\n}}\n\n\
         fn part() -> Solid {{\n{body}\n    return box(1.0mm, 1.0mm, 1.0mm);\n}}\n"
    )
}

/// Compile `src`; assert it is accepted and every `require`/`ensure` holds.
fn assert_accepted(name: &str, src: &str) {
    let r = compile(src);
    let errors: Vec<_> = r
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Error)
        .map(|d| (d.code.clone(), d.message.clone()))
        .collect();
    assert!(
        errors.is_empty(),
        "[{name}] must be accepted, got {errors:?}\n{src}"
    );
    let design = r.design.as_ref().expect("an accepted program has a design");
    assert!(
        !design.requirements.is_empty() || !design.ensures.is_empty(),
        "[{name}] pins no value"
    );
    for (i, req) in design.requirements.iter().enumerate() {
        assert!(req.holds, "[{name}] require #{i} does not hold\n{src}");
    }
    for (i, e) in design.ensures.iter().enumerate() {
        assert!(e.holds, "[{name}] ensure #{i} does not hold\n{src}");
    }
}

/// Compile `src`; assert an error with `code` whose message contains `needle`.
fn assert_rejected(name: &str, src: &str, code: &str, needle: &str) {
    let r = compile(src);
    let hit = r.diagnostics.iter().any(|d| {
        d.severity == Severity::Error
            && d.code.as_deref() == Some(code)
            && d.message.contains(needle)
    });
    assert!(
        hit,
        "[{name}] must be rejected with {code} containing {needle:?}, got {:?}\n{src}",
        r.diagnostics
            .iter()
            .map(|d| (d.code.clone(), d.message.clone()))
            .collect::<Vec<_>>()
    );
}

#[test]
fn derived_dimensions_are_accepted_with_the_right_values() {
    let cases: &[(&str, &str)] = &[
        ("force literal", "let f: Force = 20N; require(f == 20N);"),
        (
            "kN converts to N",
            "let f: Force = 2.5kN; require(f == 2500N);",
        ),
        (
            "GPa converts to MPa",
            "let e: Stress = 2.1GPa; require(e == 2100MPa);",
        ),
        (
            "mm*mm is an Area",
            "let a: Area = 2mm * 3mm; require(a == 6mm * 1mm);",
        ),
        (
            "mm*mm*mm is a Volume",
            "let v: Volume = 2mm * 3mm * 4mm; require(v / (1mm * 1mm * 1mm) == 24);",
        ),
        (
            "N/mm² is MPa",
            "let s: Stress = 50N / (10mm * 10mm); require(s == 0.5MPa);",
        ),
        (
            "N*mm is a Torque",
            "let t: Torque = 20N * 10mm; require(t == 200N * 1mm);",
        ),
        (
            "N/mm is a Stiffness",
            "let k: Stiffness = 20N / 4mm; require(k * 2mm == 10N);",
        ),
        (
            "MPa*mm² is a Force",
            "let f: Force = 30MPa * (2mm * 5mm); require(f == 300N);",
        ),
        (
            "N/N is a ratio",
            "let r: Dimensionless = 20N / 4N; require(r == 5);",
        ),
        (
            "safety factor is a ratio",
            "let sf = 30MPa / (50N / (10mm * 10mm)); require(sf == 60);",
        ),
        (
            "Count preserves a Force",
            "let f: Force = 3 * 20N / 2; require(f == 30N);",
        ),
        (
            "unary minus keeps the dimension",
            "let f: Force = -20N; require(f < 0N);",
        ),
        (
            "an Area divided back to a Length",
            "let l: Length = (6mm * 4mm) / 3mm; require(l == 8mm);",
        ),
        (
            "sqrt of an Area is a Length",
            "let l: Length = sqrt(9mm * 4mm); require(l == 6mm);",
        ),
        (
            "sqrt of mm⁴ is an Area",
            "let a: Area = sqrt(2mm * 2mm * 2mm * 2mm); require(a == 4mm * 1mm);",
        ),
        (
            "Count over a Length is an inverse length",
            "let inv = 1 / 4mm; require(inv * 2mm == 0.5);",
        ),
        (
            "torque per angle (anonymous dimension)",
            "let kt = 20N * 10mm / 2rad; require(kt * 1rad == 100N * 1mm);",
        ),
        (
            "comparisons across suffixes",
            "require(1kN > 999N); require(1GPa >= 1000MPa); require(0.5MPa < 1N / (1mm * 1mm));",
        ),
        // Preserved pre-W1 rules.
        (
            "Length + Length",
            "let l: Length = 2mm + 3mm; require(l == 5mm);",
        ),
        (
            "deg and rad",
            "let a: Angle = 90deg + 0.5rad; require(a > 2rad);",
        ),
        (
            "ratio -> Count coercion kept",
            "let n: Count = 4.0mm / 2.0mm; require(n == 2);",
        ),
        (
            "ratio range bound kept",
            "for i in 0..(4mm / 2mm) { require(i < 2); }",
        ),
        (
            "Count * Length",
            "let teeth: Count = 17; let p: Length = 2mm * teeth; require(p == 34mm);",
        ),
    ];
    for (name, body) in cases {
        assert_accepted(name, &program(body));
    }
}

#[test]
fn derived_dimensions_in_signatures_structs_and_lists() {
    let src = r#"
        struct Load { force: Force, limit: Stress, arm: Length }

        fn main() {
            process fdm;
            emit part();
        }

        fn stress(f: Force, w: Length, t: Length) -> Stress {
            return f / (w * t);
        }

        fn torque(l: Load) -> Torque {
            return 2 * 1N * 1mm;
        }

        fn part(load: Force = 40N, w: Length = 4mm, t: Length = 2mm,
                limit: Stress = 30MPa) -> Solid {
            let s = stress(load, w, t);
            let spec = Load { force: load, limit: limit, arm: w };
            let tq: Torque = torque(spec);
            let forces: [Force] = [load, 2kN, 0.5kN];
            let (a, b): (Area, Volume) = (w * t, w * t * t);
            require(s == 5MPa);
            require(limit / s == 6);
            require(tq == 2N * 1mm);
            require(len(forces) == 3);
            require(a * t == b);
            ensure(s < limit);
            return box(w, t, w);
        }
    "#;
    assert_accepted("signatures/structs/lists/tuples", src);
}

#[test]
fn dimension_errors_name_the_derived_dimensions() {
    let overflow_chain = vec!["1mm"; 65].join(" * ");
    let overflow_body = format!("let x = {overflow_chain};");
    let huge = format!("1{}", "0".repeat(307));
    let huge_body = format!("let f: Force = {huge}kN;");
    let cases: Vec<(&str, String, &str, &str)> = vec![
        (
            "Force + Length",
            "let x = 20N + 2mm;".into(),
            "E0100",
            "incompatible dimensions for `+`: `Force` and `Length`",
        ),
        (
            "Stress - Force",
            "let x = 30MPa - 30N;".into(),
            "E0100",
            "incompatible dimensions for `-`: `Stress` and `Force`",
        ),
        (
            "Stress == Force",
            "require(30MPa == 30N);".into(),
            "E0100",
            "incompatible dimensions for `==`: `Stress` and `Force`",
        ),
        (
            "Area > Length",
            "require(1mm * 1mm > 1mm);".into(),
            "E0100",
            "incompatible dimensions for `>`: `Area` and `Length`",
        ),
        (
            "Force + Count",
            "let x = 20N + 2;".into(),
            "E0100",
            "incompatible dimensions for `+`: `Force` and `Count`",
        ),
        (
            "a Stress is not a Force",
            "let f: Force = 20MPa;".into(),
            "E0100",
            "expected `Force`, found `Stress`",
        ),
        (
            "N/mm is not a Stress",
            "let s: Stress = 20N / 4mm;".into(),
            "E0100",
            "expected `Stress`, found `Stiffness`",
        ),
        (
            "an Area is not a Length",
            "let l: Length = 2mm * 3mm;".into(),
            "E0100",
            "expected `Length`, found `Area`",
        ),
        (
            "anonymous torque/angle",
            "let l: Length = 20N * 1mm / 1rad;".into(),
            "E0100",
            "expected `Length`, found `N·mm/rad`",
        ),
        (
            "inverse length",
            "let l: Length = 1 / 2mm;".into(),
            "E0100",
            "expected `Length`, found `1/mm`",
        ),
        (
            "length times angle",
            "let l: Length = 2mm * 30deg;".into(),
            "E0100",
            "expected `Length`, found `mm·rad`",
        ),
        (
            "a ratio is not an Angle",
            "let a: Angle = 20N / 20N;".into(),
            "E0100",
            "expected `Angle`, found `Dimensionless`",
        ),
        (
            "a Force is not a box side",
            "let b = box(20N, 1mm, 1mm);".into(),
            "E0100",
            "argument 1 of `box` expects `Length`, found `Force`",
        ),
        (
            "sqrt of a Force",
            "let r = sqrt(20N);".into(),
            "E0100",
            "argument 1 of `sqrt` expects `Dimensionless` or a dimension with a square root (e.g. `Area`), found `Force`",
        ),
        (
            "sqrt result keeps its dimension",
            "let l: Length = sqrt(16mm * 1mm * 1mm * 1mm);".into(),
            "E0100",
            "expected `Length`, found `Area`",
        ),
        (
            "preserved: Length + Angle",
            "let x = 2.0mm + 20deg;".into(),
            "E0100",
            "incompatible dimensions for `+`: `Length` and `Angle`",
        ),
        (
            "exponent beyond the bound",
            overflow_body,
            "E0100",
            "dimension out of range for `*`",
        ),
        ("canonical conversion overflow", huge_body, "E0004", "out of range"),
    ];
    for (name, body, code, needle) in &cases {
        assert_rejected(name, &program(body), code, needle);
    }
}

#[test]
fn derived_values_format_with_their_canonical_unit() {
    use datum_core::ir::format_quantity;
    use datum_core::units::{Dimension, Quantity};
    let cases = [
        (Quantity::mm(2.5), "2.5mm"),
        (Quantity::newton(20.0), "20N"),
        (Quantity::mpa(0.5), "0.5MPa"),
        (Quantity::new(200.0, Dimension::Torque), "200 N·mm"),
        (Quantity::new(6.0, Dimension::Area), "6 mm²"),
        (Quantity::new(5.0, Dimension::Stiffness), "5 N/mm"),
        (
            Quantity::new(0.25, Dimension::from_exponents(0, -1, 0, 0)),
            "0.25 1/mm",
        ),
        (
            Quantity::new(4.0, Dimension::from_exponents(1, 2, -2, -1)),
            "4 N·mm/rad",
        ),
        (Quantity::count(3.0), "3"),
        (Quantity::ratio(0.5), "0.5"),
    ];
    for (q, want) in cases {
        assert_eq!(format_quantity(&q), want, "{q:?}");
    }
}
