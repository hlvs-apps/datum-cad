//! Regression tests for the independent review of W3a (+ the W2 fix pass): each test
//! reproduces one review probe through the public `compile` pipeline.
//!
//! The timing bounds are generous for a DEBUG build on a loaded CI box; the probes they
//! guard took minutes (or exhausted memory) before the fixes.

use datum_core::{compile, CompileResult};
use std::time::{Duration, Instant};

/// Compile `src`, returning the result and how long it took.
fn timed(src: &str) -> (CompileResult, Duration) {
    let t = Instant::now();
    let r = compile(src);
    (r, t.elapsed())
}

/// The diagnostic codes of `r`, in production order.
fn codes(r: &CompileResult) -> Vec<String> {
    r.diagnostics
        .iter()
        .filter_map(|d| d.code.clone())
        .collect()
}

fn accepted(src: &str) -> CompileResult {
    let r = compile(src);
    assert!(r.accepted(), "{src}\n{:#?}", r.diagnostics);
    r
}

/// A `fn main` emitting a unit box after `body`.
fn main_with(body: &str) -> String {
    format!("fn main() {{\n process fdm;\n {body}\n emit box(1mm, 1mm, 1mm);\n}}\n")
}

// ---------------------------------------------------------------------------------------
// Finding 1 (CRITICAL, sandbox): copying a list is work — it is charged to fuel.
// ---------------------------------------------------------------------------------------

#[test]
fn copying_a_list_per_element_is_e0300_fast_not_n_squared_memory() {
    // `ys` would hold n² = 64M values (≈ 3.6 GB) at < 5 % of the fuel budget when each
    // read of `xs` copied it for free.
    let src = main_with("let xs = [i for i in 0..8000]; let ys = [xs for x in xs];");
    let (r, took) = timed(&src);
    assert_eq!(codes(&r), vec!["E0300".to_string()], "{:#?}", r.diagnostics);
    assert!(took < Duration::from_secs(2), "took {took:?}");
    // A copy made by passing the list to a function is charged the same way.
    let src = format!(
        "{}fn first(v: [Count]) -> Count {{ return v[0]; }}\n",
        main_with("let xs = [i for i in 0..8000]; let ys = [first(xs) for i in 0..8000];")
    );
    let (r, took) = timed(&src);
    assert_eq!(codes(&r), vec!["E0300".to_string()], "{:#?}", r.diagnostics);
    assert!(took < Duration::from_secs(2), "took {took:?}");
}

#[test]
fn indexing_and_len_read_a_bound_list_in_place() {
    // `[xs[i] for i in 0..n]` copied the whole of `xs` per element (≈ 220 s at the
    // 100 000 cap). Indexing a bound list reads in place: linear, well within fuel.
    let src = main_with(
        "let xs = [i for i in 0..100000]; let ys = [xs[i] for i in 0..len(xs)]; \
         require(len(ys) == 100000); require(ys[12345] == 12345);",
    );
    let (r, took) = timed(&src);
    assert!(r.accepted(), "{:#?}", r.diagnostics);
    assert!(took < Duration::from_secs(5), "took {took:?}");
    // `len(xs)` inside the element is in place too.
    let src = main_with(
        "let xs = [i for i in 0..20000]; \
         let ys = [xs[i] + xs[len(xs) - 1 - i] for i in 0..len(xs)]; \
         require(ys[12345] == 19999);",
    );
    let (r, took) = timed(&src);
    assert!(r.accepted(), "{:#?}", r.diagnostics);
    assert!(took < Duration::from_secs(5), "took {took:?}");
    // A nested index chain reads in place too, and selects the right element.
    accepted(&main_with(
        "let g = [[i * 10 + j for j in 0..10] for i in 0..10]; \
         let t = [[g[j][i] for j in 0..10] for i in 0..10]; \
         require(t[7][3] == 37); require(len(g[3]) == 10);",
    ));
}

#[test]
fn in_place_indexing_keeps_its_diagnostics() {
    for (body, code) in [
        ("let xs = [1, 2]; let y = xs[2];", "E0398"),
        ("let xs = [[1, 2], [3]]; let y = xs[1][1];", "E0398"),
    ] {
        let r = compile(&main_with(body));
        assert_eq!(
            codes(&r),
            vec![code.to_string()],
            "{body}: {:#?}",
            r.diagnostics
        );
    }
}

// ---------------------------------------------------------------------------------------
// Finding 2 (HIGH): the manufacturing resolver was quadratic in a part's parent count.
// ---------------------------------------------------------------------------------------

#[test]
fn a_part_in_many_assemblies_resolves_in_linear_time() {
    // One part reused in 40 000 assemblies: the parent de-duplication scanned every
    // earlier parent (0.53 / 2.0 s at 20k / 40k in a debug build — quadratic).
    let src = main_with(
        "let a = box(1mm, 1mm, 1mm); a.material = petg; \
         let asms = [assembly(a) for i in 0..40000];",
    );
    let (r, took) = timed(&src);
    assert!(r.accepted(), "{:#?}", r.diagnostics);
    let d = r.design.as_ref().expect("design");
    let t = Instant::now();
    let resolver = d.manufacturing_resolver();
    let resolve_took = t.elapsed();
    assert!(resolver.conflicts().is_empty());
    assert_eq!(
        resolver
            .part(datum_core::ir::ShapeId(0))
            .material
            .map(|m| m.ident),
        Some("petg")
    );
    // Before the fix the resolve alone took ~1.5 s here (debug); now ~35 ms.
    assert!(
        resolve_took < Duration::from_millis(500),
        "resolve took {resolve_took:?}"
    );
    assert!(took < Duration::from_secs(3), "compile took {took:?}");
}

// ---------------------------------------------------------------------------------------
// Finding 3 (HIGH): E0707 compared only the LAST writer, by binding NAME.
// ---------------------------------------------------------------------------------------

/// The single E0707 of `src`, asserting it is the only diagnostic.
fn e0707(src: &str) -> String {
    let r = compile(src);
    assert_eq!(
        codes(&r),
        vec!["E0707".to_string()],
        "{src}\n{:#?}",
        r.diagnostics
    );
    r.diagnostics[0].message.clone()
}

#[test]
fn every_binding_that_writes_a_field_must_agree_not_just_the_last() {
    // `a` asserted petg; `b` agreed, then switched to pla — silently pla before.
    let m = e0707(&main_with(
        "let a = box(1mm, 1mm, 1mm); let b = a; \
         a.material = petg; b.material = petg; b.material = pla; emit a;",
    ));
    assert!(
        m.contains("`pla` here") && m.contains("bound to `a`") && m.contains("`petg`"),
        "{m}"
    );
    // The same with settings.
    let m = e0707(&main_with(
        "let a = box(1mm, 1mm, 1mm); let b = a; a.process = fdm { infill: 0.5 }; \
         b.process = fdm { infill: 0.5 }; b.process = fdm { infill: 0.2 }; emit a;",
    ));
    assert!(
        m.contains("`fdm { infill: 0.2 }` here") && m.contains("bound to `a`"),
        "{m}"
    );
}

#[test]
fn e0707_does_not_depend_on_binding_names() {
    // Two functions writing different materials to one part: silent when both
    // parameters were named `p`, E0707 when one was renamed `q`. Now E0707 either way.
    for second in ["p", "q"] {
        let src = format!(
            "fn main() {{ process fdm; let a = box(1mm, 1mm, 1mm); \
               let x = make_petg(a); let y = make_pla(a); emit a; }}\n\
             fn make_petg(p: Solid) -> Solid {{ p.material = petg; return p; }}\n\
             fn make_pla({second}: Solid) -> Solid {{ {second}.material = pla; return {second}; }}\n"
        );
        let m = e0707(&src);
        assert!(m.contains("`pla` here") && m.contains("`petg`"), "{m}");
        if second == "p" {
            assert!(m.contains("another binding also named `p`"), "{m}");
        }
    }
    // One function called twice with different values: two bindings of `p`.
    let src = "fn main() { process fdm; let a = box(1mm, 1mm, 1mm); \
                 let x = paint(a, petg); let y = paint(a, pla); emit a; }\n\
               fn paint(p: Solid, m: Material) -> Solid { p.material = m; return p; }\n";
    e0707(src);
    // ... and a loop writing a different process through a fresh binding each pass.
    e0707(&main_with(
        "let a = box(1mm, 1mm, 1mm); \
         for i in 0..2 { let p = a; if i == 0 { p.process = fdm; } else { p.process = sla; } } \
         emit a;",
    ));
}

#[test]
fn agreeing_writers_and_rewrites_through_one_binding_stay_accepted() {
    // Every binding writes the same value: fine (also across calls).
    accepted(&main_with(
        "let a = box(1mm, 1mm, 1mm); let b = a; a.material = petg; b.material = petg; \
         a.process = fdm { infill: 0.5 }; b.process = fdm { infill: 0.5 }; emit a;",
    ));
    accepted(
        "fn main() { process fdm; let a = box(1mm, 1mm, 1mm); \
           let x = paint(a, petg); let y = paint(a, petg); emit a; }\n\
         fn paint(p: Solid, m: Material) -> Solid { p.material = m; return p; }\n",
    );
    // One binding re-writing its own value is a plain update (nobody else wrote).
    accepted(&main_with(
        "let a = box(1mm, 1mm, 1mm); a.material = petg; a.material = pla; \
         a.process = fdm { infill: 1.0 }; a.process = fdm { infill: 0.1 }; emit a;",
    ));
}
