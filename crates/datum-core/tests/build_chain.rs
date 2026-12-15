//! `Design::build_chain`: which call and which loop pass built a shape, read back through
//! the spans, so a test names the source text a reader of the chain is sent to.

use std::collections::BTreeMap;

use datum_core::build_chain::BuildStep;
use datum_core::ir::{Design, ShapeId, ShapeKind};
use datum_core::param::compile_parametric;
use datum_core::pipeline::{
    compile, compile_path, compile_up_to, compile_with_overrides, CompileInput, CompileResult,
    Phase,
};
use datum_core::span::Span;
use datum_core::units::Quantity;

/// Every cylinder in build order: its diameter in mm and its chain, a step written as
/// `i#2=2 of <loop>` or `name at <call>`, each with the text its span covers.
fn cylinders(design: &Design, source: &str) -> Vec<(f64, Vec<String>)> {
    let step = |s: BuildStep| match s {
        BuildStep::Call { function, span } => format!("{function} at {}", text(source, span)),
        BuildStep::Loop {
            var,
            pass,
            value,
            span,
        } => format!(
            "{var}#{pass}{} of {}",
            value.map_or(String::new(), |v| format!("={v}")),
            text(source, span)
        ),
    };
    design
        .shapes
        .iter()
        .filter_map(|s| match &s.kind {
            ShapeKind::Cylinder { diameter, .. } => Some((
                diameter.value,
                design.build_chain(s.id).into_iter().map(step).collect(),
            )),
            _ => None,
        })
        .collect()
}

/// The first 24 bytes or so of what `span` covers: enough to tell the constructs apart.
fn text(source: &str, span: Span) -> String {
    let full = source
        .get(span.start..span.end)
        .expect("a span of the source");
    full.lines()
        .next()
        .unwrap_or("")
        .trim_end_matches(" {")
        .into()
}

fn accepted(r: CompileResult) -> Design {
    assert!(r.accepted(), "{:?}", r.diagnostics);
    let design = r.design.expect("an accepted design");
    // Asking whether two chains are the same is comparing them, without writing them out.
    let written: Vec<_> = (design.shapes.iter())
        .map(|s| (s.id, design.build_chain(s.id)))
        .collect();
    for (a, of_a) in &written {
        for (b, of_b) in &written {
            assert_eq!(design.same_build_chain(*a, *b), of_a == of_b, "{a:?} {b:?}");
        }
    }
    design
}

fn chains(src: &str) -> Vec<(f64, Vec<String>)> {
    cylinders(&accepted(compile(src)), src)
}

fn built(d: f64, chain: &[&str]) -> (f64, Vec<String>) {
    (d, chain.iter().map(|s| s.to_string()).collect())
}

// value: protects=two bores of one helper, equal in kind, size and span, are told apart by the
// call site and the pass that built them; fails_when=the chain names the callee instead of the
// call, or the passes share one snapshot
#[test]
fn a_helper_in_a_loop_names_its_call_and_the_pass() {
    let src = "fn bore() -> Solid { return cylinder(3mm, 9mm, datum_z()); }
         fn plate() -> Solid {
             let body = box(40mm, 40mm, 5mm);
             for i in 2..4 { let b = bore(); }
             return cut(body, bore());
         }
         fn main() { process fdm; emit plate(); }";
    let design = accepted(compile(src));
    assert_eq!(
        cylinders(&design, src),
        [
            built(
                3.0,
                &[
                    "plate at plate()",
                    "i#0=2 of for i in 2..4 { let b = bore(); }",
                    "bore at bore()"
                ]
            ),
            built(
                3.0,
                &[
                    "plate at plate()",
                    "i#1=3 of for i in 2..4 { let b = bore(); }",
                    "bore at bore()"
                ]
            ),
            built(3.0, &["plate at plate()", "bore at bore()"]),
        ]
    );
    let shapes: Vec<_> = design
        .shapes
        .iter()
        .filter(|s| matches!(s.kind, ShapeKind::Cylinder { .. }))
        .collect();
    assert_eq!(
        (&shapes[0].kind, shapes[0].span),
        (&shapes[1].kind, shapes[1].span)
    );
}

#[test]
fn nested_helpers_and_loops_read_outermost_first() {
    let src = "fn bore(d: Length) -> Solid { return cylinder(d, 9mm, datum_z()); }
         fn row(d: Length) -> Solid {
             for k in 0..1 { let b = bore(d); }
             return box(4mm, 4mm, 4mm);
         }
         fn main() {
             process fdm;
             for d in [2mm, 2.5mm] { let r = row(d); }
             emit row(3mm);
         }";
    let outer = "of for d in [2mm, 2.5mm] { let r = row(d); }";
    let inner = "k#0=0 of for k in 0..1 { let b = bore(d); }";
    assert_eq!(
        chains(src),
        [
            built(
                2.0,
                &[
                    &format!("d#0=2mm {outer}"),
                    "row at row(d)",
                    inner,
                    "bore at bore(d)"
                ]
            ),
            built(
                2.5,
                &[
                    &format!("d#1=2.5mm {outer}"),
                    "row at row(d)",
                    inner,
                    "bore at bore(d)"
                ]
            ),
            built(3.0, &["row at row(3mm)", inner, "bore at bore(d)"]),
        ]
    );
}

#[test]
fn a_comprehension_pass_is_a_step_and_its_list_is_built_outside_it() {
    assert_eq!(
        chains(
            "fn main() {
                 process fdm;
                 let made = [move(s, 9mm, 0mm, 0mm) for s in [cylinder(1mm, 2mm, datum_z())]];
                 let rods = [cylinder(1mm * (i + 2), 2mm, datum_z()) for i in 0..2];
                 emit box(1mm, 1mm, 1mm);
             }"
        ),
        [
            built(1.0, &[]),
            built(
                2.0,
                &["i#0=0 of [cylinder(1mm * (i + 2), 2mm, datum_z()) for i in 0..2]"]
            ),
            built(
                3.0,
                &["i#1=1 of [cylinder(1mm * (i + 2), 2mm, datum_z()) for i in 0..2]"]
            ),
        ]
    );
}

// value: protects=the value is the source's own number, and only a number; fails_when=an angle
// shows its radian round trip (29.999999999999996deg) or a solid gets a made-up value
#[test]
fn a_pass_has_a_value_only_for_a_number() {
    assert_eq!(
        chains(
            "fn main() {
                 process fdm;
                 for a in [30deg, 0.1deg] { let c = cylinder(1mm, 1mm, datum_z()); }
                 for s in [box(1mm, 1mm, 1mm)] { let c = cylinder(2mm, 1mm, datum_z()); }
                 emit box(1mm, 1mm, 1mm);
             }"
        )
        .into_iter()
        .map(|(d, c)| (d, c[0].split(" of ").next().unwrap_or("").to_string()))
        .collect::<Vec<_>>(),
        [
            (1.0, "a#0=30deg".to_string()),
            (1.0, "a#1=0.1deg".to_string()),
            (2.0, "s#0".to_string()),
        ]
    );
}

// value: protects=a `return` out of two nested loops leaves neither on the chain of what is
// built next; fails_when=the early exit skips the restore
#[test]
fn an_early_return_leaves_no_step_behind() {
    assert_eq!(
        chains(
            "fn first() -> Solid {
                 for i in 0..3 {
                     for k in 0..3 { if k >= 1 { return cylinder(2mm, 1mm, datum_z()); } }
                 }
                 return box(1mm, 1mm, 1mm);
             }
             fn main() {
                 process fdm;
                 let a = first();
                 let direct = cylinder(3mm, 1mm, datum_z());
                 emit box(1mm, 1mm, 1mm);
             }"
        )[1],
        built(3.0, &[])
    );
}

// value: protects=an argument belongs to the caller, a default to the call that left it out;
// fails_when=two calls of `stud()` give their default rods the same chain
#[test]
fn an_argument_is_the_callers_and_a_default_the_calls() {
    assert_eq!(
        chains(
            "fn rod(d: Length) -> Solid { return cylinder(d, 2mm, datum_z()); }
             fn stud(r: Solid = rod(1mm), n: Count = 1) -> Solid { return r; }
             fn main() {
                 process fdm;
                 let a = stud(rod(2mm));
                 let b = stud();
                 emit stud(n: 2);
             }"
        ),
        [
            built(2.0, &["rod at rod(2mm)"]),
            built(1.0, &["stud at stud()", "rod at rod(1mm)"]),
            built(1.0, &["stud at stud(n: 2)", "rod at rod(1mm)"]),
        ]
    );
}

#[test]
fn an_imported_function_is_named_as_each_module_writes_it() {
    let dir = std::env::temp_dir().join(format!("datum_build_chain_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    for (file, src) in [
        (
            "lib/lib.datum",
            "fn rod(d: Length) -> Solid { return cylinder(d, 2mm, datum_z()); }
             pub fn head(d: Length) -> Solid { return rod(d); }",
        ),
        (
            "app/main.datum",
            "import \"../lib\";
             fn head() -> Solid { return lib::head(2mm); }
             fn main() { process fdm; let h = head(); emit lib::head(3mm); }",
        ),
        ("datum.toml", ""),
    ] {
        let path = dir.join(file);
        std::fs::create_dir_all(path.parent().expect("a parent")).expect("create the module");
        std::fs::write(path, src).expect("write the module");
    }
    let r = compile_path(&dir.join("app/main.datum"));
    let _ = std::fs::remove_dir_all(&dir);
    let source = r.source.clone();
    assert_eq!(
        cylinders(&accepted(r), &source),
        [
            built(
                2.0,
                &[
                    "head at head()",
                    "lib::head at lib::head(2mm)",
                    "rod at rod(d)"
                ]
            ),
            built(3.0, &["lib::head at lib::head(3mm)", "rod at rod(d)"]),
        ]
    );
}

/// A design whose context's constructor, another struct's default and a loop all build
/// shapes: every way `datum configure`, `--set` and the parametric export bind a call.
const CONSTRUCTED: &str = "struct Cfg { tb: Length }
     struct Opt { w: Length }
     fn cfg(tb: Length = 4mm) -> Cfg {
         let probe = cylinder(1mm, tb, datum_z());
         return Cfg { tb: tb };
     }
     fn opt(w: Length = 6mm) -> Opt {
         let probe = cylinder(2mm, w, datum_z());
         return Opt { w: w };
     }
     context c: Cfg = cfg();
     fn part(h: Length = 5mm, o: Opt = opt()) -> Solid {
         for i in 0..2 { let b = cylinder(3mm, h, datum_z()); }
         return box(c.tb, o.w, h);
     }
     fn main() { process fdm; emit part(h: 7mm); }";

// value: protects=a parametric export and a `--set` build name the same calls as the ordinary
// compile although they bind the call and its struct parameters on their own paths;
// fails_when=the constructor of a flattened struct runs outside its call
#[test]
fn every_way_to_bind_a_call_gives_the_ordinary_chain() {
    let want = chains(CONSTRUCTED);
    let pass = "of for i in 0..2 { let b = cylinder(3mm, h, datum_z()); }";
    assert_eq!(
        want,
        [
            built(1.0, &["part at part(h: 7mm)", "cfg at cfg()"]),
            built(2.0, &["part at part(h: 7mm)", "opt at opt()"]),
            built(3.0, &["part at part(h: 7mm)", &format!("i#0=0 {pass}")]),
            built(3.0, &["part at part(h: 7mm)", &format!("i#1=1 {pass}")]),
        ]
    );
    let set = BTreeMap::from([
        ("c.tb".to_string(), Quantity::mm(8.0)),
        ("o.w".to_string(), Quantity::mm(9.0)),
    ]);
    let over = accepted(compile_with_overrides(CONSTRUCTED, &set));
    assert_eq!(cylinders(&over, CONSTRUCTED), want);
    let param = compile_parametric(CompileInput::Source(CONSTRUCTED), None, &set);
    let design = param.design.expect("the parametric design");
    assert_eq!(cylinders(&design, CONSTRUCTED), want);
}

#[test]
fn configure_runs_the_part_itself_so_no_call_of_it_is_a_step() {
    let program = compile(CONSTRUCTED).program;
    let c = datum_core::eval::evaluate_for_configure(&program, "part", &BTreeMap::new());
    assert!(c.diagnostics.is_empty(), "{:?}", c.diagnostics);
    let steps: Vec<_> = cylinders(&c.design, CONSTRUCTED)
        .into_iter()
        .map(|(d, c)| (d, c.len(), c[0].split(' ').next().unwrap_or("").to_string()))
        .collect();
    assert_eq!(
        steps,
        [
            (1.0, 1, "cfg".to_string()),
            (2.0, 1, "opt".to_string()),
            (3.0, 1, "i#0=0".to_string()),
            (3.0, 1, "i#1=1".to_string()),
        ]
    );
}

// value: protects=the passes after evaluation (spring poses, scoped copies) add shapes to a
// design without giving them, or the shapes before them, a foreign chain; fails_when=an abort
// deep in a call leaves its steps running, or the table shifts against `shapes`
#[test]
fn a_shape_added_after_evaluation_has_no_chain_and_moves_no_other() {
    let add = |d: &mut Design| d.add_shape(ShapeKind::Union, Span::new(0, 0), Vec::new());
    let aborted = compile_up_to(
        "fn bad(n: Count) -> Solid {
             let c = cylinder(2mm, 1mm, datum_z());
             for i in 0..3 { let xs = [cylinder(3mm, 1mm / (n - k), datum_z()) for k in 0..3]; }
             return c;
         }
         fn main() { process fdm; emit bad(2); }",
        Phase::Typeck,
    );
    assert!(aborted.accepted(), "{:?}", aborted.diagnostics);
    let aborted = datum_core::eval::evaluate(&aborted.program);
    assert!(aborted.has_errors());
    let mut d = aborted.design;
    let before = d.build_chain(ShapeId(d.shapes.len() - 1));
    assert_eq!(before.len(), 3, "{before:?}");
    let late = add(&mut d);
    assert_eq!(d.build_chain(late), []);

    let done = compile(
        "fn f() -> Solid { return cylinder(2mm, 1mm, datum_z()); }
         fn main() { process fdm; emit f(); }",
    );
    let root = done.emits[0].shape.expect("a shape");
    let done = accepted(done);
    let chain = done.build_chain(root);
    assert_eq!(chain.len(), 1);
    let mut scoped = done.scoped_to(root);
    // Pushed past `add_shape`, then removed again: the table follows `shapes`.
    let forged = scoped.shapes[root.0].clone();
    scoped.shapes.push(forged);
    let late = add(&mut scoped);
    assert_eq!(scoped.build_chain(late), []);
    assert_eq!(scoped.build_chain(root), chain);
    assert_eq!(scoped.build_chain(ShapeId(99)), []);
}

#[test]
fn equality_sees_the_chain_and_the_printed_form_does_not() {
    let src = |body: &str| {
        format!("fn rod() -> Solid {{ return cylinder(2mm, 1mm, datum_z()); }} fn main() {{ process fdm; {body} emit box(1mm, 1mm, 1mm); }}")
    };
    // The same shapes at the same spans, once by a call in a loop and once by a bare call.
    let looped = accepted(compile(&src("for i in 0..1 { let a = rod(); }")));
    let again = accepted(compile(&src("for i in 0..1 { let a = rod(); }")));
    let single = accepted(compile(&src("if  1 >=  0   { let a = rod(); }")));
    assert!(looped == again);
    assert_eq!(looped.shapes, single.shapes);
    assert!(looped != single);
    assert_eq!(format!("{looped:?}"), format!("{single:?}"));
}
