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
