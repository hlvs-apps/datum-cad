//! The parametric shadow, end to end: expressions reproduce the evaluator's numbers at
//! the run's point AND predict a re-run at another point; guards and structural
//! parameters; the size cap; mode off / mode on leave every IR value unchanged.

use super::*;
use crate::pipeline::CompileInput;
use std::path::{Path, PathBuf};

fn pins(p: &[(&str, Quantity)]) -> BTreeMap<String, Quantity> {
    p.iter().map(|(n, q)| (n.to_string(), *q)).collect()
}

/// A parametric compile of `f` in `src` at the pins `p` — whose design, but for its
/// record, is exactly the configure evaluation's at the same pins.
fn run(src: &str, f: &str, p: &[(&str, Quantity)]) -> ParametricCompile {
    let r = compile_parametric(CompileInput::Source(src), Some(f), &pins(p));
    assert!(!r.has_errors(), "{:#?}", r.diagnostics);
    assert!(r.record().is_some());
    let parsed = crate::pipeline::compile_up_to(src, crate::pipeline::Phase::Parse);
    let mut c = crate::eval::evaluate_for_configure(&parsed.program, f, &r.pinned);
    c.design.dim_provenance.clear();
    let mut d = r.design.clone().unwrap();
    d.param = None;
    assert!(d == c.design, "the shadow changed the IR");
    assert_eq!(r.resolved_args, c.resolved_args);
    r
}

fn same(a: Quantity, b: Quantity) -> bool {
    expr::same_quantity(a, b)
}

/// The tracking of every returned number, checked against the record: a tracked one's
/// expression reproduces it BIT FOR BIT at the run's point. `const` / `untracked` / the
/// printed expression, in order.
fn tracked(r: &ParametricCompile) -> Vec<String> {
    let rec = r.record().expect("a record");
    assert_eq!(rec.dropped, 0, "the safety net fired");
    let point = rec.point();
    let mut ev = ExprEval::new(&rec.arena, &point);
    r.returned
        .iter()
        .map(|(q, s)| match s {
            Sym::Tracked(e) => {
                let v = ev.value(*e).expect("evaluates at the run's point");
                assert!(
                    same(v, *q),
                    "{} = {v:?}, evaluator {q:?}",
                    rec.arena.display(*e)
                );
                rec.arena.display(*e)
            }
            Sym::Const => "const".to_string(),
            Sym::Untracked | Sym::WithLetters(_) => "untracked".to_string(),
        })
        .collect()
}

/// Run at `base` and at `moved`: every guard of the base run holds at `moved` with its
/// recorded outcome, and every expression the base run recorded predicts the re-run's
/// number bit for bit (a constant stays the same; the tracking kind is stable).
fn predicts(src: &str, f: &str, base: &[(&str, Quantity)], moved: &[(&str, Quantity)]) {
    let r0 = run(src, f, base);
    let r1 = run(src, f, moved);
    tracked(&r0);
    tracked(&r1);
    let rec0 = r0.record().unwrap();
    let p1 = r1.record().unwrap().point();
    let mut ev = ExprEval::new(&rec0.arena, &p1);
    for g in &rec0.guards {
        if let Some(c) = g.cond {
            assert_eq!(c.evaluate(&mut ev), Ok(g.outcome), "guard {g:?} flips");
        }
    }
    assert_eq!(r0.returned.len(), r1.returned.len());
    for ((q0, s0), (q1, s1)) in r0.returned.iter().zip(&r1.returned) {
        assert_eq!(
            std::mem::discriminant(s0),
            std::mem::discriminant(s1),
            "tracking kind changed"
        );
        match s0 {
            Sym::Tracked(e) => {
                let v = ev.value(*e).expect("evaluates at the moved point");
                assert!(
                    same(v, *q1),
                    "{} predicts {v:?}, the re-run computed {q1:?}",
                    rec0.arena.display(*e)
                );
                assert!(!same(*q0, *q1), "the moved point should move this value");
            }
            Sym::Const => assert!(same(*q0, *q1)),
            Sym::Untracked | Sym::WithLetters(_) => {}
        }
    }
}

const LET_CHAIN: &str = "
fn probe(w: Length = 10mm, h: Length = 4mm) -> (Length, Length, Length) {
    let a = w * 2 + 3mm;
    let b = a - h / 2;
    let c = -b;
    return (a, b, c);
}
";

#[test]
fn let_chains_and_negation_are_tracked() {
    let r = run(LET_CHAIN, "probe", &[]);
    assert_eq!(
        tracked(&r),
        [
            "w * 2 + 3mm",
            "w * 2 + 3mm - h / 2",
            "-(w * 2 + 3mm - h / 2)"
        ]
    );
    predicts(
        LET_CHAIN,
        "probe",
        &[],
        &[("w", Quantity::mm(12.5)), ("h", Quantity::mm(0.3))],
    );
}

const CALLS: &str = "
fn inner(x: Length, k: Count = 3) -> Length {
    return x * k + 1mm;
}
fn mid(x: Length) -> Length {
    return inner(x) / 2;
}
fn probe(w: Length = 10mm) -> (Length, Length) {
    return (mid(w + 1mm), inner(w, 5));
}
";

#[test]
fn nested_calls_bind_arguments_defaults_and_returns() {
    let r = run(CALLS, "probe", &[]);
    assert_eq!(tracked(&r), ["((w + 1mm) * 3 + 1mm) / 2", "w * 5 + 1mm"]);
    predicts(CALLS, "probe", &[], &[("w", Quantity::mm(7.25))]);
}

const STRUCTS: &str = "
struct Seat { d: Length, h: Length }
fn seat(w: Length) -> Seat {
    return Seat { d: w / 2, h: 5mm };
}
fn probe(w: Length = 10mm) -> (Length, Length, Length) {
    let s = seat(w);
    return (s.d * 3, s.h, s.h + s.d);
}
";

#[test]
fn struct_fields_carry_their_expressions() {
    let r = run(STRUCTS, "probe", &[]);
    assert_eq!(tracked(&r), ["w / 2 * 3", "const", "5mm + w / 2"]);
    predicts(STRUCTS, "probe", &[], &[("w", Quantity::mm(3.0))]);
}

const COLLECTIONS: &str = "
fn pair(a: Length, b: Length) -> (Length, Length) {
    return (b, a + b);
}
fn probe(w: Length = 10mm, h: Length = 3mm) -> (Length, Length, Length) {
    let xs = [w, h, w + h];
    let (p, q) = pair(xs[2], w);
    return (xs[0] + xs[2], p * 2, q - h);
}
";

#[test]
fn lists_tuples_and_constant_indices_are_tracked() {
    let r = run(COLLECTIONS, "probe", &[]);
    assert_eq!(tracked(&r), ["w + (w + h)", "w * 2", "w + h + w - h"]);
    // A constant index records no guard.
    assert!(r.record().unwrap().guards.is_empty());
    predicts(
        COLLECTIONS,
        "probe",
        &[],
        &[("w", Quantity::mm(1.5)), ("h", Quantity::mm(8.0))],
    );
}

const COMPREHENSIONS: &str = "
fn probe(s: Length = 2mm, o: Length = 1mm) -> (Length, Length, Length, Count) {
    let xs = [s * i + o for i in 0..4];
    let ys = [x * 2 for x in xs];
    return (xs[1], xs[3], ys[2], len(ys));
}
";

#[test]
fn comprehension_elements_are_tracked_per_element() {
    let r = run(COMPREHENSIONS, "probe", &[]);
    assert_eq!(
        tracked(&r),
        ["s * 1 + o", "s * 3 + o", "(s * 2 + o) * 2", "const"]
    );
    predicts(
        COMPREHENSIONS,
        "probe",
        &[],
        &[("s", Quantity::mm(0.7)), ("o", Quantity::mm(-2.0))],
    );
}

const FOR_LOOP: &str = "
fn probe(s: Length = 2mm) -> Length {
    for i in 0..5 {
        let x = s * i + 1mm;
        if i == 3 {
            return x;
        }
    }
    return 0mm;
}
";

#[test]
fn a_for_loop_variable_is_a_constant_per_iteration() {
    let r = run(FOR_LOOP, "probe", &[]);
    assert_eq!(tracked(&r), ["s * 3 + 1mm"]);
    // Constant bounds and a constant condition decide nothing parametric.
    assert!(r.record().unwrap().guards.is_empty());
    predicts(FOR_LOOP, "probe", &[], &[("s", Quantity::mm(9.0))]);
}

const MATH: &str = "
fn probe(a: Angle = 30deg, w: Length = 10mm, r: Dimensionless = 0.5) -> (Length, Length, Length, Angle, Angle, Length, Length, Length, Angle, Length, Angle) {
    return (w * sin(a), w * cos(a), w * tan(a), asin(r), acos(r), sqrt(w * w), min(w, 30mm), max(w, 3mm), atan2(w, 3mm), hypot(w, 3mm), atan2(3mm, 4mm));
}
";

#[test]
fn each_supported_math_function_is_a_node_and_the_others_are_untracked() {
    let r = run(MATH, "probe", &[]);
    assert_eq!(
        tracked(&r),
        [
            "w * sin(a)",
            "w * cos(a)",
            "w * tan(a)",
            "asin(r)",
            "acos(r)",
            "sqrt(w * w)",
            "min(w, 30mm)",
            "max(w, 3mm)",
            "untracked",
            "untracked",
            "const",
        ]
    );
    // The declared dimension; the bare-number default runs as its scalar twin.
    let r_decl = r.record().unwrap().param("r").unwrap().clone();
    assert_eq!(r_decl.dim, Dimension::Dimensionless);
    assert_eq!(r_decl.value, Quantity::count(0.5));
    predicts(
        MATH,
        "probe",
        &[],
        &[
            ("a", Quantity::rad(40f64.to_radians())),
            ("w", Quantity::mm(7.0)),
            ("r", Quantity::ratio(-0.25)),
        ],
    );
}

/// A segment written out as a tuple is a line while its turn and bend are 0: a parameter that
/// moves them makes another shape, even where no single one shows it (`a * b` stays 0).
#[test]
fn a_segments_zeros_are_structural_where_a_parameter_makes_them() {
    let shown = |segment: &str| -> Vec<(GuardKind, String)> {
        let src = format!(
            "fn probe(a: Dimensionless = 0.0, b: Dimensionless = 0.0, r: Length = 20mm) -> Solid {{
               return sweep(circle_profile(2mm), segment_path((0mm, 0mm, 0mm), 0deg, [{segment}])); }}"
        );
        let r = run(&src, "probe", &[]);
        let rec = r.record().unwrap();
        let cond = |g: &Guard| g.cond.expect("tracked").display(&rec.arena);
        rec.guards.iter().map(|g| (g.kind, cond(g))).collect()
    };
    let got = shown("(r, a * b * 90deg, 0deg, 0mm)");
    assert_eq!(got.len(), 1, "{got:?}");
    assert_eq!(got[0].0, GuardKind::SegmentShape);
    assert!(
        got[0].1.contains("a * b") && got[0].1.contains("=== 0"),
        "{got:?}"
    );
    // A turn's own angle and transition are no zeros of its shape; its bend is.
    let got = shown("(r, 30deg, a * 1deg, a * 1mm)");
    assert_eq!(got.len(), 1, "{got:?}");
    // What the builders fill in is constant.
    assert_eq!(
        shown("path_line(r), path_turn(r, 30deg), path_bend(r, 5deg)"),
        []
    );
}

const GUARDS: &str = "
fn probe(w: Length = 10mm, n: Count = 3, k: Count = 1) -> Solid {
    require(w > 2mm);
    ensure(w < 100mm);
    let xs = [w * i for i in 0..n];
    let pick = xs[k];
    if pick > 5mm {
        return box(pick, w, 1mm);
    }
    return box(w, w, 1mm);
}
";

#[test]
fn decisions_on_parameters_are_guards_and_bounds_are_structural() {
    let r = run(GUARDS, "probe", &[]);
    let rec = r.record().unwrap();
    assert_eq!(rec.dropped, 0);
    let shown: Vec<(GuardKind, String, bool)> = rec
        .guards
        .iter()
        .map(|g| {
            let c = g.cond.expect("every operand is tracked");
            (g.kind, c.display(&rec.arena), g.outcome)
        })
        .collect();
    assert_eq!(
        shown,
        [
            (GuardKind::Require, "w > 2mm".to_string(), true),
            (GuardKind::Ensure, "w < 100mm".to_string(), true),
            (GuardKind::ComprehensionBound, "n === 3".to_string(), true),
            (GuardKind::Index, "k === 1".to_string(), true),
            (GuardKind::IfBranch, "w * 1 > 5mm".to_string(), true),
        ]
    );
    let structural: Vec<(&str, bool)> = rec
        .params
        .iter()
        .map(|p| (p.name.as_str(), p.structural))
        .collect();
    assert_eq!(structural, [("w", false), ("n", true), ("k", true)]);
    // The record's guards hold at the run's point; the defaults are the declared ones.
    let point = rec.point();
    let mut ev = ExprEval::new(&rec.arena, &point);
    for g in &rec.guards {
        assert_eq!(g.cond.unwrap().evaluate(&mut ev), Ok(g.outcome));
    }
    assert_eq!(rec.param("n").unwrap().default, Some(Quantity::count(3.0)));
    // The other branch: a guard with the other outcome.
    let r = run(GUARDS, "probe", &[("w", Quantity::mm(4.0))]);
    let rec = r.record().unwrap();
    let g = rec
        .guards
        .iter()
        .find(|g| g.kind == GuardKind::IfBranch)
        .unwrap();
    assert!(!g.outcome);
}

const LOOP_BOUND: &str = "
fn probe(w: Length = 20mm, h: Length = 2mm) -> Solid {
    for i in 0..(w / 5mm) {
        require(h * i < w);
    }
    return box(w, w, h);
}
";

#[test]
fn a_parameter_reaching_a_for_bound_through_a_ratio_is_structural() {
    let r = run(LOOP_BOUND, "probe", &[]);
    let rec = r.record().unwrap();
    let bound = rec
        .guards
        .iter()
        .find(|g| g.kind == GuardKind::LoopBound)
        .expect("the bound is a guard");
    assert_eq!(bound.cond.unwrap().display(&rec.arena), "w / 5mm === 4");
    assert!(rec.param("w").unwrap().structural);
    assert!(!rec.param("h").unwrap().structural);
    // One `require` guard per iteration (each a different constraint).
    let requires = rec
        .guards
        .iter()
        .filter(|g| g.kind == GuardKind::Require)
        .count();
    assert_eq!(requires, 4);
}

const DERIVED: &str = "
fn probe(w: Length = 10mm, h: Length = w * 2 + 1mm) -> (Length, Length) {
    return (h, h - w);
}
";

#[test]
fn an_unpinned_derived_default_is_its_formula_over_the_earlier_parameters() {
    let r = run(DERIVED, "probe", &[]);
    assert_eq!(tracked(&r), ["w * 2 + 1mm", "w * 2 + 1mm - w"]);
    let rec = r.record().unwrap();
    let h = rec.param("h").unwrap();
    let ParamKind::Derived {
        expr: Sym::Tracked(e),
    } = h.kind
    else {
        panic!("{:?}", h.kind);
    };
    assert_eq!(rec.arena.display(e), "w * 2 + 1mm");
    assert!(matches!(
        rec.param("w").unwrap().kind,
        ParamKind::Free { .. }
    ));
    assert_eq!(rec.point().keys().collect::<Vec<_>>(), ["w"]);
    predicts(DERIVED, "probe", &[], &[("w", Quantity::mm(2.5))]);
    // Pinned, it is a free parameter of its own.
    let r = run(DERIVED, "probe", &[("h", Quantity::mm(7.0))]);
    assert_eq!(tracked(&r), ["h", "h - w"]);
}

#[test]
fn an_exploding_expression_is_e0901_not_a_hang() {
    let src = "
fn probe(w: Length = 1mm) -> Count {
    let xs = [w + i * 1mm for i in 0..90000];
    return len(xs);
}
";
    let r = compile_parametric(CompileInput::Source(src), Some("probe"), &BTreeMap::new());
    let codes: Vec<&str> = r
        .diagnostics
        .iter()
        .filter_map(|d| d.code.as_deref())
        .collect();
    assert_eq!(codes, ["E0901"], "{:#?}", r.diagnostics);
    assert!(r.design.is_none());
    // The ordinary evaluation of the same function is fine: tracking costs nothing there.
    let parsed = crate::pipeline::compile_up_to(src, crate::pipeline::Phase::Parse);
    let c = crate::eval::evaluate_for_configure(
        &parsed.program,
        "probe",
        &pins(&[("w", Quantity::mm(1.0))]),
    );
    assert!(c.diagnostics.is_empty(), "{:#?}", c.diagnostics);
}

#[test]
fn a_direct_run_gets_the_tracking_headroom_too() {
    // A function `main` does not emit is run DIRECTLY (`--fn`): the shadow's nodes are
    // charged to fuel there as well, so it needs the same headroom as the emitted call —
    // a design `datum configure` evaluates within its fuel never runs out because of it.
    // Each element costs fuel (the inner list) but creates only a few nodes.
    let src = |k: usize| {
        format!(
            "fn probe(w: Length = 1mm) -> Count {{\n    let xs = [w + (i + len([j for j in 0..24])) * 1mm for i in 0..{k}];\n    return len(xs);\n}}\n"
        )
    };
    let fits = |k: usize| {
        let s = src(k);
        let parsed = crate::pipeline::compile_up_to(&s, crate::pipeline::Phase::Parse);
        let c = crate::eval::evaluate_for_configure(
            &parsed.program,
            "probe",
            &pins(&[("w", Quantity::mm(1.0))]),
        );
        c.diagnostics.is_empty()
    };
    // The largest element count the ordinary evaluation affords.
    let (mut lo, mut hi) = (1usize, 200_000usize);
    assert!(fits(lo) && !fits(hi));
    while hi - lo > 1 {
        let mid = (lo + hi) / 2;
        if fits(mid) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    let r = compile_parametric(
        CompileInput::Source(&src(lo)),
        Some("probe"),
        &BTreeMap::new(),
    );
    assert!(!r.has_errors(), "k = {lo}: {:#?}", r.diagnostics);
}

#[test]
fn a_doubling_chain_stays_a_small_dag() {
    let mut src = String::from("fn probe(w: Length = 1mm) -> Length {\n    let a0 = w;\n");
    for i in 1..=50 {
        src.push_str(&format!("    let a{i} = a{p} + a{p};\n", p = i - 1));
    }
    src.push_str("    return a50 / 1000000000000;\n}\n");
    let r = run(&src, "probe", &[]);
    let rec = r.record().unwrap();
    assert!(rec.arena.len() < 60, "{}", rec.arena.len());
    let [(q, Sym::Tracked(e))] = r.returned.as_slice() else {
        panic!("{:?}", r.returned);
    };
    let v = rec
        .arena
        .evaluate(*e, &pins(&[("w", Quantity::mm(3.0))]))
        .unwrap();
    assert_eq!(v.value, q.value * 3.0);
    assert!(rec.arena.display(*e).ends_with('…'));
}

#[test]
fn usage_errors_are_the_configure_codes() {
    let codes = |target: Option<&str>, p: &[(&str, Quantity)]| -> Vec<String> {
        let r = compile_parametric(CompileInput::Source(LET_CHAIN), target, &pins(p));
        r.diagnostics
            .iter()
            .filter_map(|d| d.code.clone())
            .collect()
    };
    assert_eq!(codes(Some("nope"), &[]), ["E0473"]);
    assert_eq!(codes(Some("probe"), &[("x", Quantity::mm(1.0))]), ["E0477"]);
    assert_eq!(
        codes(Some("probe"), &[("w", Quantity::rad(1.0))]),
        ["E0477"]
    );
    let required = "fn probe(w: Length) -> Length { return w; }";
    let r = compile_parametric(
        CompileInput::Source(required),
        Some("probe"),
        &BTreeMap::new(),
    );
    let c: Vec<String> = r
        .diagnostics
        .iter()
        .filter_map(|d| d.code.clone())
        .collect();
    assert_eq!(c, ["E0478"]);
    let solid = "fn probe(s: Solid) -> Solid { return s; }";
    let r = compile_parametric(CompileInput::Source(solid), Some("probe"), &BTreeMap::new());
    let c: Vec<String> = r
        .diagnostics
        .iter()
        .filter_map(|d| d.code.clone())
        .collect();
    assert_eq!(c, ["E0475"]);
}

#[test]
fn a_text_argument_keeps_its_value() {
    let src = r#"
        struct Cfg { d: Length, name: Text }
        fn cfg(d: Length = 3mm, name: Text) -> Cfg { return Cfg { d: d, name: name }; }
        fn lines(s: Text) -> Count { if 1 > 2 { return 0; } return 2; }
        fn post(w: Length = 10mm, name: Text = "A", size: Text = label(w), c: Cfg = cfg(name: "B"))
            -> (Length, Text) {
            return (w * lines(name), label(name, size, c.name, c.d));
        }
    "#;
    let r = run(src, "post", &[("w", Quantity::mm(12.5))]);
    // The numbers of the returned text follow: `w` through a default, `d` through a struct.
    assert_eq!(tracked(&r), ["w * 2", "w", "c.d"]);
    let names: Vec<&str> = r
        .record()
        .unwrap()
        .params
        .iter()
        .map(|p| p.name.as_str())
        .collect();
    assert_eq!(names, ["w", "c.d"]);

    let refused = |target: &str, src: &str, p: &[(&str, Quantity)], only: Option<&str>| {
        let only = only.map(|n| BTreeSet::from([n.to_string()]));
        let input = CompileInput::Source(src);
        let r = compile_parametric_only(input, Some(target), &pins(p), only.as_ref());
        let d = r.diagnostics.into_iter().next().expect("an error");
        format!("{} {}", d.code.unwrap_or_default(), d.message)
    };
    for message in [
        refused("post", src, &[("name", Quantity::count(1.0))], None),
        refused("post", src, &[], Some("name")),
    ] {
        assert!(
            message.starts_with("E0477 `name` of `post` is a Text"),
            "{message}"
        );
    }
    let required = src.replace("name: Text = \"A\"", "name: Text");
    let message = refused("post", &required, &[], None);
    assert!(
        message.starts_with("E0478 required parameter `name` of `post`"),
        "{message}"
    );
}

#[test]
fn the_text_of_the_exported_call_is_held() {
    // `name` has no default: the call passes it, as it passes `w`.
    let src = r#"
        fn post(name: Text, w: Length = 10mm, note: Text = label("w", w)) -> Solid {
            return box(w, 1mm, 1mm);
        }
        fn main() { process fdm; let n = 7; emit post(label("P", n), w: 20mm); }
    "#;
    let r = compile_parametric(CompileInput::Source(src), None, &BTreeMap::new());
    assert!(!r.has_errors(), "{:#?}", r.diagnostics);
    assert!(r.entry.is_some());
    assert_eq!(r.pinned, pins(&[("w", Quantity::mm(20.0))]));
    let (design, root) = reference_build(&r).expect("the reference builds");
    let mut ours = r.design.clone().unwrap();
    ours.param = None;
    assert!(
        (ours, r.root) == (design, root),
        "the shadow changed the design"
    );
}

#[test]
fn the_record_is_deterministic() {
    let a = run(GUARDS, "probe", &[]);
    let b = run(GUARDS, "probe", &[]);
    assert_eq!(a.design, b.design);
    assert_eq!(format!("{:?}", a.design), format!("{:?}", b.design));
}

// ---------------------------------------------------------------------------
// Mode off / mode on over the example corpus
// ---------------------------------------------------------------------------

fn examples_dir() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples")
}

/// Every `.datum` file under `examples/` (recursively) and every directory there,
/// sorted.
fn example_inputs() -> Vec<PathBuf> {
    let mut out = Vec::new();
    let mut work = vec![examples_dir()];
    while let Some(dir) = work.pop() {
        let Ok(rd) = std::fs::read_dir(&dir) else {
            continue;
        };
        for e in rd.flatten() {
            let p = e.path();
            if p.is_dir() {
                out.push(p.clone());
                work.push(p);
            } else if p.extension().is_some_and(|x| x == "datum") {
                out.push(p);
            }
        }
    }
    out.sort();
    out
}

#[test]
fn an_ordinary_compile_records_nothing() {
    let mut compiled = 0;
    for path in example_inputs() {
        let r = crate::pipeline::compile_path(&path);
        if let Some(d) = &r.design {
            assert!(d.param.is_none(), "{}", path.display());
            assert!(!format!("{d:?}").contains("param:"), "{}", path.display());
            compiled += 1;
        }
    }
    assert!(compiled > 30, "only {compiled} examples compiled");
}

// Value: protects=the export builds exactly what datum builds — every example's emitted
// deliverable compiles parametrically to the ordinary compile's IR and passes the build
// check (E0924); fails_when=the parametric compile stops running `fn main` (its emitted
// arguments, its `process` settings) or the shadow changes a number; why_new=the old check
// compared against `datum configure`'s defaults, which is not what datum builds;
// seam=compile_parametric + check_against_build; no_claim=geometry (param_lower.rs)
#[test]
fn every_example_s_emitted_deliverable_is_datum_s_build() {
    let mut checked = 0;
    for path in example_inputs() {
        let loaded = crate::module::load(&path);
        if loaded.has_errors() {
            continue;
        }
        let Ok(target) =
            crate::configure::resolve_target(&loaded.program, &loaded.entry_imports, None)
        else {
            continue;
        };
        if crate::configure::discover_args(&loaded.program, &target.symbol).is_err() {
            continue;
        }
        let r = compile_parametric(CompileInput::Path(&path), None, &BTreeMap::new());
        // The ordinary entry compile's evaluation (what `datum build` builds).
        let ordinary =
            crate::eval::evaluate_entry_with_overrides(&loaded.program, &BTreeMap::new());
        let Some(mut design) = r.design.clone() else {
            // A design the ordinary compile rejects too (a negative example).
            assert!(
                ordinary.has_errors(),
                "{}: {:#?}",
                path.display(),
                r.diagnostics
            );
            continue;
        };
        assert!(
            r.entry.is_some(),
            "{}: not the emitted call",
            path.display()
        );
        if let Err(d) = check_against_build(&r) {
            panic!("{}: {:#?}", path.display(), d);
        }
        let rec = design.param.take().expect("a record");
        // Exactly the ordinary compile's IR (the shadow changed nothing, `main` ran).
        assert!(!ordinary.has_errors(), "{}", path.display());
        let built = &ordinary.design;
        assert!(
            &design == built,
            "{}: the export is not datum's build",
            path.display()
        );
        assert_eq!(format!("{design:?}"), format!("{built:?}"));
        let emitted: Vec<crate::ir::ShapeId> =
            ordinary.emits.iter().filter_map(|e| e.shape).collect();
        assert_eq!(r.deliverables, emitted, "{}", path.display());
        assert!(
            r.root.is_none_or(|root| emitted.contains(&root)),
            "{}: root {:?}, emitted {emitted:?}",
            path.display(),
            r.root
        );
        // Every node reproduces its recorded value; every guard its outcome.
        assert_eq!(rec.dropped, 0, "{}", path.display());
        let point = rec.point();
        let mut ev = ExprEval::new(&rec.arena, &point);
        for (id, n) in rec.arena.ids().zip(rec.arena.nodes()) {
            let v = ev.value(id).expect("evaluates");
            assert!(same(v, n.value), "{}: node {id:?}", path.display());
        }
        for g in &rec.guards {
            if let Some(c) = g.cond {
                assert_eq!(c.evaluate(&mut ev), Ok(g.outcome), "{}", path.display());
            }
        }
        checked += 1;
    }
    assert!(
        checked >= 20,
        "only {checked} examples have a configurable part"
    );
}

#[test]
fn bolt_circle_holes_are_structural() {
    let path = examples_dir().join("bolt_circle.datum");
    let r = compile_parametric(CompileInput::Path(&path), None, &BTreeMap::new());
    assert!(!r.has_errors(), "{:#?}", r.diagnostics);
    let rec = r.record().unwrap();
    assert!(rec.param("holes").unwrap().structural);
    assert!(!rec.param("flange_d").unwrap().structural);
    let kinds: Vec<GuardKind> = rec.guards.iter().map(|g| g.kind).collect();
    assert_eq!(
        kinds,
        [GuardKind::Require, GuardKind::Require, GuardKind::LoopBound]
    );
}

#[test]
fn an_imported_part_function_runs_through_the_module_loader() {
    let path = examples_dir().join("gearbox");
    let p = pins(&[
        ("module", Quantity::mm(2.0)),
        ("z1", Quantity::count(17.0)),
        ("z2", Quantity::count(31.0)),
        ("pa", Quantity::rad(20f64.to_radians())),
    ]);
    let r = compile_parametric(CompileInput::Path(&path), Some("drivetrain::gear_pair"), &p);
    assert!(!r.has_errors(), "{:#?}", r.diagnostics);
    let target = r.target.as_ref().unwrap();
    assert_eq!(target.callee, "drivetrain::gear_pair");
    let rec = r.record().unwrap();
    assert_eq!(rec.function, target.symbol);
    assert_eq!(rec.dropped, 0);
    assert!(rec
        .params
        .iter()
        .all(|p| matches!(p.kind, ParamKind::Free { .. }) && !p.structural));
    // The two `require`s of each gear (the bore one over the gear's own pitch diameter);
    // the `ensure` reads `center_distance` (untracked), so it has no condition.
    let shown: Vec<(GuardKind, Option<String>)> = rec
        .guards
        .iter()
        .map(|g| (g.kind, g.cond.map(|c| c.display(&rec.arena))))
        .collect();
    assert_eq!(
        shown,
        [
            (GuardKind::Require, Some("z1 >= 8".to_string())),
            (
                GuardKind::Require,
                Some("8mm < module * z1 - 4 * module".to_string())
            ),
            (GuardKind::Require, Some("z2 >= 8".to_string())),
            (
                GuardKind::Require,
                Some("8mm < module * z2 - 4 * module".to_string())
            ),
            (GuardKind::Ensure, None),
        ]
    );
    // `main` emits it: the build ran `main`, every pin replacing the emitted argument —
    // exactly datum's build with those values as overrides of that call.
    assert!(r.entry.is_some());
    assert!(rec.params.iter().all(|p| p.origin == ParamOrigin::Pinned));
    check_against_build(&r).expect("datum's build");
}

#[test]
fn derived_defaults_of_a_real_part_predict_a_perturbed_rerun() {
    let path = examples_dir().join("cabinet_hinge_mount.datum");
    let base = compile_parametric(CompileInput::Path(&path), None, &BTreeMap::new());
    assert!(!base.has_errors(), "{:#?}", base.diagnostics);
    let rec = base.record().unwrap();
    assert_eq!(rec.dropped, 0);
    let derived: Vec<(&str, ExprId)> = rec
        .params
        .iter()
        .filter_map(|p| match p.kind {
            ParamKind::Derived {
                expr: Sym::Tracked(e),
            } => Some((p.name.as_str(), e)),
            _ => None,
        })
        .collect();
    let names: Vec<&str> = derived.iter().map(|d| d.0).collect();
    assert_eq!(
        names,
        [
            "cav_w",
            "mouth_width",
            "rib_width",
            "plate_width",
            "cs_depth"
        ]
    );
    let moved = pins(&[
        ("bp_width", Quantity::mm(25.3)),
        ("side_wall", Quantity::mm(2.8)),
        ("head_d", Quantity::mm(8.5)),
    ]);
    let rerun = compile_parametric(CompileInput::Path(&path), None, &moved);
    assert!(!rerun.has_errors(), "{:#?}", rerun.diagnostics);
    let point = rerun.record().unwrap().point();
    let mut ev = ExprEval::new(&rec.arena, &point);
    for g in &rec.guards {
        if let Some(c) = g.cond {
            assert_eq!(
                c.evaluate(&mut ev),
                Ok(g.outcome),
                "{}",
                c.display(&rec.arena)
            );
        }
    }
    for (name, e) in derived {
        let predicted = ev.value(e).unwrap();
        let actual = rerun.resolved_args[name];
        assert!(
            same(predicted, actual),
            "{name}: {predicted:?} vs {actual:?}"
        );
        assert!(
            !same(predicted, base.resolved_args[name]),
            "{name} did not move"
        );
    }
}

// ---- the exported call is the build's ------------------------------------------------

const EMITTED: &str = r#"
fn main() {
    process fdm { running_clearance: 0.6mm };
    let base = 40mm;
    emit plate(2 * base, t: 4mm);
    emit plate(100mm);
}
fn plate(w: Length = 60mm, d: Length = w / 2, t: Length = 5mm) -> Solid {
    return box(w, d, t + fdm.running_clearance);
}
"#;

/// The box the deliverable root is (dx, dy, dz).
fn root_box(r: &ParametricCompile) -> (Quantity, Quantity, Quantity) {
    let d = r.design.as_ref().expect("a design");
    match &d.shapes[r.root.expect("a root").0].kind {
        crate::ir::ShapeKind::Box { dx, dy, dz } => (*dx, *dy, *dz),
        k => panic!("not a box: {k:?}"),
    }
}

// Value: protects=the export builds what `datum build` builds — the emitted call's
// arguments (a computed one by its value) and `main`'s settings block, not the defaults;
// fails_when=the parametric compile runs the function with its defaults again (an 80 mm
// plate exported as 60 mm) or without `main`'s `process … { … }`; why_new=that was a silent
// wrong output; seam=compile_parametric; no_claim=the Fusion script (cli_param_export.rs)
#[test]
fn the_emitted_call_s_arguments_and_main_s_settings_are_the_export_s() {
    let r = compile_parametric(CompileInput::Source(EMITTED), None, &BTreeMap::new());
    assert!(!r.has_errors(), "{:#?}", r.diagnostics);
    let rec = r.record().unwrap();
    let w = rec.param("w").unwrap();
    assert!(same(w.value, Quantity::mm(80.0)));
    assert!(matches!(w.kind, ParamKind::Free { .. }));
    assert_eq!(
        w.origin,
        ParamOrigin::Emitted {
            computed: Some("2 * base".to_string())
        }
    );
    let t = rec.param("t").unwrap();
    assert_eq!(t.origin, ParamOrigin::Emitted { computed: None });
    let d = rec.param("d").unwrap();
    assert_eq!(d.origin, ParamOrigin::Derived);
    assert_eq!(
        r.pinned,
        pins(&[("t", Quantity::mm(4.0)), ("w", Quantity::mm(80.0))])
    );
    // 80 × 40 × (4 + 0.6): the build's plate, `main`'s running clearance included.
    let (dx, dy, dz) = root_box(&r);
    assert!(same(dx, Quantity::mm(80.0)) && same(dy, Quantity::mm(40.0)));
    assert!((dz.value - 4.6).abs() < 1e-12, "{dz:?}");
    // The first emit is exported; the second is another deliverable of the build.
    let entry = r.entry.as_ref().expect("the emitted call");
    assert_eq!(entry.others.len(), 1);
    assert_eq!(
        &EMITTED[entry.span.start..entry.span.end],
        "plate(2 * base, t: 4mm)"
    );
    assert_eq!(r.deliverables.len(), 2);
    check_against_build(&r).expect("datum's build");
}

const EMITTED_BY_LET: &str = r#"
struct Kit { plate: Solid, peg: Solid }
fn main() {
    process fdm;
    let kit = parts(70mm, 1);
    let plate = kit.plate;
    plate.material = petg;
    emit plate;
}
fn parts(w: Length = 60mm, n: Count = 2) -> Kit {
    return Kit { plate: box(w, w / 2, 5mm * n), peg: box(3mm, 3mm, 10mm) };
}
"#;

// Value: protects=a design whose `fn main` binds the builder's result with `let` and emits
// it (or a part of a returned struct, `let kit = parts(…); let plate = kit.plate;`), after a
// field assignment, exports like `emit parts(…)` — the call's arguments, the emitted part as
// the root, datum's build; fails_when=only `emit f(…)` written in the `emit` is found (E0473
// "no configurable function `main`"), or the root is the call's struct (no root) or the
// reference build finds no emit; why_new=the Zentrifuge (`let z = lib::zentrifuge_t(1);
// let zentrifuge = z.zentrifuge; … emit zentrifuge;`) could not be exported to Fusion;
// seam=compile_parametric + check_against_build; no_claim=the Fusion scripts
#[test]
fn an_emitted_let_binding_or_a_field_of_it_is_the_exported_call() {
    let r = compile_parametric(CompileInput::Source(EMITTED_BY_LET), None, &BTreeMap::new());
    assert!(!r.has_errors(), "{:#?}", r.diagnostics);
    let entry = r.entry.as_ref().expect("the emitted call");
    assert_eq!(
        &EMITTED_BY_LET[entry.span.start..entry.span.end],
        "parts(70mm, 1)"
    );
    assert!(entry.others.is_empty());
    let rec = r.record().unwrap();
    assert_eq!(
        rec.param("w").unwrap().origin,
        ParamOrigin::Emitted { computed: None }
    );
    // The root is the emitted part of the struct, at the call's arguments.
    let (dx, dy, dz) = root_box(&r);
    assert!(same(dx, Quantity::mm(70.0)) && same(dy, Quantity::mm(35.0)));
    assert!(same(dz, Quantity::mm(5.0)), "{dz:?}");
    assert_eq!(r.deliverables, vec![r.root.unwrap()]);
    check_against_build(&r).expect("datum's build");
    // `--set` moves the bound call like an emitted one.
    let r = compile_parametric(
        CompileInput::Source(EMITTED_BY_LET),
        None,
        &pins(&[("w", Quantity::mm(90.0))]),
    );
    assert!(!r.has_errors(), "{:#?}", r.diagnostics);
    let (dx, _, _) = root_box(&r);
    assert!(same(dx, Quantity::mm(90.0)));
    check_against_build(&r).expect("datum's build at w = 90mm");
}

// Value: protects=`--set` still overrides the emitted argument, and the result is datum's
// build with that value (the build check's override reference); a function `main` does not
// emit sees the build's settings block; fails_when=a pin is ignored for a passed argument,
// or the direct run misses `main`'s `process`; why_new=the emitted arguments now seed the
// parameters; seam=compile_parametric + check_against_build; no_claim=the CLI's `--set`
#[test]
fn a_pin_overrides_the_emitted_argument() {
    let set = pins(&[("w", Quantity::mm(90.0))]);
    let r = compile_parametric(CompileInput::Source(EMITTED), None, &set);
    assert!(!r.has_errors(), "{:#?}", r.diagnostics);
    let rec = r.record().unwrap();
    assert_eq!(rec.param("w").unwrap().origin, ParamOrigin::Pinned);
    let (dx, dy, _) = root_box(&r);
    assert!(same(dx, Quantity::mm(90.0)) && same(dy, Quantity::mm(45.0)));
    check_against_build(&r).expect("datum's build at w = 90mm");
    // A function `main` does not emit runs directly, with the build's settings block.
    let direct = r#"
fn main() { process fdm { running_clearance: 0.6mm }; emit lid(); }
fn lid() -> Solid { return box(10mm, 10mm, 1mm); }
fn plate(t: Length = 5mm) -> Solid { return box(10mm, 10mm, t + fdm.running_clearance); }
"#;
    let r = compile_parametric(
        CompileInput::Source(direct),
        Some("plate"),
        &BTreeMap::new(),
    );
    assert!(!r.has_errors(), "{:#?}", r.diagnostics);
    assert!(r.entry.is_none());
    let (_, _, dz) = root_box(&r);
    assert!((dz.value - 5.6).abs() < 1e-12, "{dz:?}");
    assert_eq!(
        r.record().unwrap().param("t").unwrap().origin,
        ParamOrigin::Default
    );
    check_against_build(&r).expect("the direct run untracked");
}

// Value: protects=the build check makes a wrong export impossible to miss — a design that
// is not datum's build (the plate run alone at its defaults, the pre-fix behaviour; a
// changed number; a lost settings block) is E0924 naming the first difference and its
// likely cause; fails_when=the check compares against the compile's own way of running the
// function; why_new=the export wrote a 60 mm plate for `emit plate(80mm)` without a word;
// seam=check_against_build; no_claim=structure differences of real designs (none known)
#[test]
fn a_design_that_is_not_datum_s_build_is_e0924() {
    let mut r = compile_parametric(CompileInput::Source(EMITTED), None, &BTreeMap::new());
    assert!(!r.has_errors(), "{:#?}", r.diagnostics);
    // The old export: the function alone, at its defaults, without `main`.
    let mut spec = r.spec.clone().unwrap();
    spec.call = None;
    spec.build_process = None;
    let old = crate::eval::evaluate_entry_point(&r.program, &spec, true);
    r.root = old.root;
    r.design = Some(old.design);
    let errs = check_against_build(&r).expect_err("not datum's build");
    assert_eq!(errs.len(), 1);
    let e = &errs[0];
    assert_eq!(e.code.as_deref(), Some("E0924"));
    assert!(
        e.message.contains("does not build what datum builds")
            && e.message
                .contains("the export has 1 shape, datum's build 2"),
        "{}",
        e.message
    );
    // The same root, the default width: the first number names its parameter.
    let mut r = compile_parametric(CompileInput::Source(EMITTED), None, &BTreeMap::new());
    let root = r.root.unwrap();
    let d = r.design.as_mut().unwrap();
    if let crate::ir::ShapeKind::Box { dx, .. } = &mut d.shapes[root.0].kind {
        *dx = Quantity::mm(60.0);
    }
    let e = &check_against_build(&r).expect_err("60 mm is not the build's")[0];
    assert_eq!(e.code.as_deref(), Some("E0924"));
    assert!(
        e.message
            .contains("box #0 dx is 60mm in the export but 80mm in datum's build")
            && e.message.contains("parameter `w` = 80mm"),
        "{}",
        e.message
    );
    // A settings block the export did not see.
    let mut r = compile_parametric(CompileInput::Source(EMITTED), None, &BTreeMap::new());
    r.design
        .as_mut()
        .unwrap()
        .manufacturing
        .default_settings
        .clear();
    let e = &check_against_build(&r).expect_err("the settings block")[0];
    assert!(
        e.message.contains("process settings block"),
        "{}",
        e.message
    );
}

// ---- struct arguments and module contexts, flattened through their constructor ----

const CTX: &str = "struct Cfg { tb: Length, wb: Length, half: Length }\n\
    fn cfg(tb: Length = 3mm, wb: Length = 16mm, half: Length = wb / 2.0) -> Cfg {\n\
        return Cfg { tb: tb, wb: wb, half: half };\n\
    }\n\
    context c: Cfg = cfg(wb: 18mm);\n\
    fn board(len: Length = 40mm) -> Solid { return box(c.wb, len, c.tb + c.half); }\n\
    fn main() { process fdm; emit board(); }\n";

#[test]
fn a_context_flattens_into_one_parameter_per_constructor_field() {
    let r = compile_parametric(CompileInput::Source(CTX), None, &BTreeMap::new());
    assert!(!r.has_errors(), "{:#?}", r.diagnostics);
    let rec = r.record().unwrap();
    let names: Vec<(&str, bool)> = rec
        .params
        .iter()
        .map(|p| (p.name.as_str(), matches!(p.kind, ParamKind::Free { .. })))
        .collect();
    // the default call's own argument (wb) and the constant default (tb) are free, the
    // constructor's formula (half) derived; then the written parameter
    assert_eq!(
        names,
        vec![
            ("c.tb", true),
            ("c.wb", true),
            ("c.half", false),
            ("len", true)
        ]
    );
    assert_eq!(rec.param("c.wb").unwrap().value, Quantity::mm(18.0));
    assert_eq!(rec.param("c.half").unwrap().value, Quantity::mm(9.0));
    // the bindings follow every field: moved, the re-run is predicted exactly
    let report = check_bindings(CompileInput::Source(CTX), None, &BTreeMap::new());
    assert!(report.mismatches.is_empty(), "{:#?}", report.mismatches);
    assert!(report.frozen.is_empty(), "{:#?}", report.frozen);
    assert!(check_against_build(&r).is_ok());
}

#[test]
fn the_record_carries_each_parameters_description() {
    // `///` on the struct field (trailing), on the constructor parameter (leading, it wins
    // over the field's), on the context (the group) and on a written parameter; a plain `//`
    // never counts.
    let src = "struct Cfg {\n  tb: Length, /// Brettdicke (Feld)\n  wb: Length, // a plain note\n  half: Length,\n}\n\
        fn cfg(\n  tb: Length = 3mm,\n  /// Brettbreite\n  wb: Length = 16mm,\n  half: Length = wb / 2.0,\n) -> Cfg {\n\
            return Cfg { tb: tb, wb: wb, half: half };\n\
        }\n\
        /// Maschinenkonfiguration\n\
        context c: Cfg = cfg(wb: 18mm);\n\
        fn board(\n  /// Länge des Bretts → überall\n  len: Length = 40mm,\n) -> Solid { return box(c.wb, len, c.tb + c.half); }\n\
        fn main() { process fdm; emit board(); }\n";
    let r = compile_parametric(CompileInput::Source(src), None, &BTreeMap::new());
    assert!(!r.has_errors(), "{:#?}", r.diagnostics);
    let got: Vec<(&str, Option<&str>, Option<&str>)> = r
        .record()
        .unwrap()
        .params
        .iter()
        .map(|p| {
            (
                p.name.as_str(),
                p.description.as_deref(),
                p.group.as_deref(),
            )
        })
        .collect();
    let g = Some("Maschinenkonfiguration");
    assert_eq!(
        got,
        vec![
            ("c.tb", Some("Brettdicke (Feld)"), g),
            ("c.wb", Some("Brettbreite"), g),
            ("c.half", None, g),
            ("len", Some("Länge des Bretts → überall"), None),
        ]
    );
    // each is declared where the description belongs: the constructor parameter for `c.tb`
    let rec = r.record().unwrap();
    let at = rec.param("c.tb").unwrap().declared_at.unwrap();
    assert!(r.source[at.start..at.end].starts_with("tb: Length = 3mm"));
}

#[test]
fn a_pinned_field_is_the_build_with_that_constructor_argument() {
    let p = pins(&[("c.tb", Quantity::mm(4.5))]);
    let r = compile_parametric(CompileInput::Source(CTX), None, &p);
    assert!(!r.has_errors(), "{:#?}", r.diagnostics);
    assert_eq!(
        r.record().unwrap().param("c.tb").unwrap().value,
        Quantity::mm(4.5)
    );
    // the reference build applies the pin as an override of the emitted call's context
    assert!(
        check_against_build(&r).is_ok(),
        "{:#?}",
        check_against_build(&r).err()
    );
    // the same as writing it in source
    let written = CTX.replace("emit board();", "emit board(c: cfg(tb: 4.5mm, wb: 18mm));");
    let w = compile_parametric(CompileInput::Source(&written), None, &BTreeMap::new());
    let (mut a, mut b) = (r.design.unwrap(), w.design.unwrap());
    a.param = None;
    b.param = None;
    assert_eq!(a.shapes, b.shapes);
}

/// `cfg`'s context default sets `n: 4` and `w: 30mm`; the emitted call passes its OWN
/// constructor call `cfg(tb: 4mm)`, which leaves `n` and `w` out — so, exactly as the
/// ordinary call binds them, `n` is `cfg`'s constant default 2 and `w` its formula
/// `tb * 2.0`, never the default call's 4 / 30 mm.
const PASSED_CALL: &str = "struct Cfg { tb: Length, n: Count, w: Length }\n\
    fn cfg(tb: Length = 3mm, n: Count = 2, w: Length = tb * 2.0) -> Cfg {\n\
        return Cfg { tb: tb, n: n, w: w };\n\
    }\n\
    context c: Cfg = cfg(n: 4, w: 30mm);\n\
    fn board() -> Solid { return box(c.w, 10mm * c.n, c.tb); }\n\
    fn main() { process fdm; emit board(c: cfg(tb: 4mm)); }\n";

/// The kernel-free shape list of a design (each shape's builder and inputs, spans and
/// ids aside) — what two builds of the same model agree on.
fn shape_kinds(d: &Design) -> Vec<(crate::ir::ShapeKind, Vec<ShapeId>)> {
    d.shapes
        .iter()
        .map(|s| (s.kind.clone(), s.inputs.clone()))
        .collect()
}

/// The ordinary compile's design of `src` (no parametric machinery at all).
fn plain_build(src: &str) -> Design {
    let r = crate::pipeline::compile(src);
    assert!(r.accepted(), "{:#?}", r.diagnostics);
    r.design.expect("a design")
}

// claim=a field the emitted call's OWN constructor call leaves out is the constructor's own
// default (constant → free, formula → derived), as in the ordinary build — never the context's
// / parameter's default call's argument; fails_when=eval_flat_struct reads the default call's
// arguments although a constructor call was passed (E0924 at the emitted values, a silently
// different model under `--set`); seam=compile_parametric + check_against_build + plain compile
#[test]
fn a_passed_constructor_call_replaces_the_default_call() {
    let param = PASSED_CALL
        .replace("context c: Cfg = cfg(n: 4, w: 30mm);\n", "")
        .replace(
            "fn board() -> Solid",
            "fn board(c: Cfg = cfg(n: 4, w: 30mm)) -> Solid",
        );
    for src in [PASSED_CALL.to_string(), param] {
        let r = compile_parametric(CompileInput::Source(&src), None, &BTreeMap::new());
        assert!(!r.has_errors(), "{src}\n{:#?}", r.diagnostics);
        let rec = r.record().unwrap();
        let kinds: Vec<(&str, bool, Quantity)> = rec
            .params
            .iter()
            .map(|p| {
                (
                    p.name.as_str(),
                    matches!(p.kind, ParamKind::Free { .. }),
                    p.value,
                )
            })
            .collect();
        assert_eq!(
            kinds,
            vec![
                ("c.tb", true, Quantity::mm(4.0)),
                ("c.n", true, Quantity::count(2.0)),
                ("c.w", false, Quantity::mm(8.0)),
            ],
            "{src}"
        );
        assert!(
            check_against_build(&r).is_ok(),
            "{src}\n{:#?}",
            check_against_build(&r).err()
        );
        let report = check_bindings(CompileInput::Source(&src), None, &BTreeMap::new());
        assert!(
            report.mismatches.is_empty(),
            "{src}\n{:#?}",
            report.mismatches
        );
        let mut d = r.design.clone().unwrap();
        d.param = None;
        assert_eq!(shape_kinds(&d), shape_kinds(&plain_build(&src)), "{src}");

        // `--set c.tb=5mm` builds what writing `cfg(tb: 5mm)` in the source builds.
        let p = pins(&[("c.tb", Quantity::mm(5.0))]);
        let r = compile_parametric(CompileInput::Source(&src), None, &p);
        assert!(!r.has_errors(), "{src}\n{:#?}", r.diagnostics);
        assert!(
            check_against_build(&r).is_ok(),
            "{src}\n{:#?}",
            check_against_build(&r).err()
        );
        let rec = r.record().unwrap();
        assert_eq!(
            rec.param("c.n").unwrap().value,
            Quantity::count(2.0),
            "{src}"
        );
        assert_eq!(rec.param("c.w").unwrap().value, Quantity::mm(10.0), "{src}");
        let written = src.replace(
            "emit board(c: cfg(tb: 4mm));",
            "emit board(c: cfg(tb: 5mm));",
        );
        let mut d = r.design.unwrap();
        d.param = None;
        assert_eq!(
            shape_kinds(&d),
            shape_kinds(&plain_build(&written)),
            "{src}"
        );
    }
}

#[test]
fn only_the_selected_parameters_are_exported() {
    let only: BTreeSet<String> = ["c.tb".to_string()].into_iter().collect();
    let r = compile_parametric_only(
        CompileInput::Source(CTX),
        None,
        &BTreeMap::new(),
        Some(&only),
    );
    assert!(!r.has_errors(), "{:#?}", r.diagnostics);
    let names: Vec<&str> = r
        .record()
        .unwrap()
        .params
        .iter()
        .map(|p| p.name.as_str())
        .collect();
    assert_eq!(names, vec!["c.tb"]);
    let bad: BTreeSet<String> = ["c.zz".to_string()].into_iter().collect();
    let e = compile_parametric_only(
        CompileInput::Source(CTX),
        None,
        &BTreeMap::new(),
        Some(&bad),
    );
    assert!(e
        .diagnostics
        .iter()
        .any(|d| d.code.as_deref() == Some("E0477") && d.message.contains("c.zz")));
}

#[test]
fn reevaluating_pins_matches_a_fresh_compile_after_a_rejected_pin() {
    let source = CompileInput::Source(CTX);
    let initial = compile_parametric(source, None, &BTreeMap::new());
    let bad = BTreeMap::from([("c.typo".to_owned(), Quantity::mm(1.0))]);
    let rejected = initial.at_pins(&bad, None);
    assert!(rejected.has_errors());
    let pins = BTreeMap::from([("c.tb".to_owned(), Quantity::mm(4.0))]);
    let repeated = rejected.at_pins(&pins, None);
    let fresh = compile_parametric(source, None, &pins);
    assert!(!fresh.has_errors());
    assert_eq!(repeated.design, fresh.design);
    assert_eq!(repeated.diagnostics, fresh.diagnostics);
    assert_eq!(repeated.root, fresh.root);
    assert_eq!(repeated.resolved_args, fresh.resolved_args);
}

#[test]
fn a_struct_without_a_constructor_default_is_e0474_and_a_non_number_field_e0491() {
    let lit = CTX.replace(
        "context c: Cfg = cfg(wb: 18mm);",
        "context c: Cfg = Cfg { tb: 3mm, wb: 18mm, half: 9mm };",
    );
    let r = compile_parametric(CompileInput::Source(&lit), None, &BTreeMap::new());
    assert!(
        r.diagnostics
            .iter()
            .any(|d| d.code.as_deref() == Some("E0474")),
        "{:#?}",
        r.diagnostics
    );
    let solid = "struct S { b: Solid }\n\
        fn mk(b: Solid = box(1mm, 1mm, 1mm)) -> S { return S { b: b }; }\n\
        fn part(s: S = mk()) -> Solid { return s.b; }\n\
        fn main() { process fdm; emit part(); }\n";
    let r = compile_parametric(CompileInput::Source(solid), None, &BTreeMap::new());
    assert!(
        r.diagnostics
            .iter()
            .any(|d| d.code.as_deref() == Some("E0491")),
        "{:#?}",
        r.diagnostics
    );
}

#[test]
fn rack_mesh_keeps_the_checked_pinion_phase_when_parameters_move() {
    let source = include_str!("../../../../examples/path_rail_drive.datum");
    let r = compile_parametric(CompileInput::Source(source), None, &BTreeMap::new());
    let rec = r.record().expect("parametric drive");
    let cond = rec
        .guards
        .iter()
        .find(|g| g.kind == GuardKind::RackPhase)
        .and_then(|g| g.cond)
        .expect("pinion angle is guarded");
    let mut point = rec.point();
    assert_eq!(
        cond.evaluate(&mut ExprEval::new(&rec.arena, &point)),
        Ok(true)
    );
    point.get_mut("phase").unwrap().value *= 1.25;
    assert_eq!(
        cond.evaluate(&mut ExprEval::new(&rec.arena, &point)),
        Ok(false)
    );
}

// Value: protects=a parameter whose default reads no other one is free however the default is
// written, and every number made from it follows; fails_when=its formula's constant stands for it:
// Fusion then changes the box and leaves the hole; why_new=only literal defaults were free;
// seam=compile_parametric + check_compiled_bindings; no_claim=the scripts
#[test]
fn a_default_that_reads_no_parameter_is_a_free_one() {
    let body = "-> Solid {
        return cut(box(w, 12mm, 3mm), move(cylinder(2mm, 3mm, datum_z()), w - 4mm, 6mm, 0mm)); }";
    let helper = "fn five() -> Length { return 5mm; }\n";
    let given = "w: Length = five() + 25mm";
    let text = "name: Text = \"Pump 3\", w: Length = text_width(name, 5mm) + 14mm";
    let main = "fn main() { process fdm; emit p(); }\n";
    let config = "struct Cfg { w: Length }
        fn cfg(w: Length = five() + 25mm) -> Cfg { return Cfg { w: w }; }
        context c: Cfg = cfg();\n";
    let in_context = body.replace("(w", "(c.w").replace(" w ", " c.w ");
    for (src, name) in [
        (format!("{helper}{main}fn p({given}) {body}"), "w"),
        (format!("{helper}fn p({given}) {body}"), "w"),
        (format!("{main}fn p({text}) {body}"), "w"),
        (format!("{helper}{config}{main}fn p() {in_context}"), "c.w"),
    ] {
        let r = compile_parametric(CompileInput::Source(&src), Some("p"), &BTreeMap::new());
        assert!(!r.has_errors(), "{src}\n{:#?}", r.diagnostics);
        let rec = r.record().unwrap();
        let w = rec.param(name).expect("the parameter");
        assert!(matches!(w.kind, ParamKind::Free { .. }), "{src}\n{w:?}");
        assert_eq!(r.pinned.get(name), Some(&w.value), "{src}");
        let shown: Vec<String> = (rec.bindings.iter())
            .filter_map(|b| b.sym.tracked())
            .map(|e| rec.arena.display(e))
            .collect();
        assert_eq!(shown, [name.to_string(), format!("{name} - 4mm")], "{src}");
        // Moved, the re-run is what the expressions say.
        let report = check::check_compiled_bindings(&r, None);
        assert_eq!(report.params.len(), 1);
        assert!(report.params[0].step.is_some() && report.frozen.is_empty());
        assert!(report.diagnostics.is_empty(), "{:#?}", report.diagnostics);
        check_against_build(&r).expect("datum's build");
        // Not exported, it stays a constant.
        let none = BTreeSet::new();
        let r = r.at_pins(&BTreeMap::new(), Some(&none));
        let rec = r.record().unwrap();
        assert!(rec.params.is_empty() && rec.arena.is_empty(), "{src}");
    }
}

// Value: protects=calls that pass another text are told from calls that differ in numbers, by the
// text itself; fails_when=the call as written is compared, or a text in a struct is missed;
// seam=ParametricCompile::other_texts; no_claim=the note of the export
#[test]
fn a_call_with_another_text_is_known() {
    let src = r#"
struct Look { name: Text, h: Length }
fn look(name: Text = "A", h: Length = 5mm) -> Look { return Look { name: name, h: h }; }
fn main() {
    process fdm;
    let a = "A";
    emit plate();
    emit plate(30mm, a);
    emit plate(30mm, "B");
    emit plate(c: look("B", 6mm));
}
fn plate(d: Length = 6mm, name: Text = "A", c: Look = look()) -> Solid {
    return extrude(text_profile(label(name, c.name), c.h), d, datum_z());
}
"#;
    let r = compile_parametric(CompileInput::Source(src), None, &BTreeMap::new());
    assert!(!r.has_errors(), "{:#?}", r.diagnostics);
    let texts = r.other_texts();
    let shown: Vec<(&str, String)> = texts
        .iter()
        .map(|(at, names)| (&src[at.start..at.end], names.join(", ")))
        .collect();
    let want = [
        (r#"plate(30mm, "B")"#, "name".to_string()),
        (r#"plate(c: look("B", 6mm))"#, "c.name".to_string()),
    ];
    assert_eq!(shown, want);
}
