//! A `printed_thread` / `printed_thread_hole` is an FDM feature: it is judged by the process
//! of the PART it ends up in, not by the process in force when the builder ran.

use std::collections::BTreeMap;

use datum_core::eval::{evaluate_for_configure, evaluate_for_configure_in_build};
use datum_core::lexer::lex;
use datum_core::parser::parse;
use datum_core::pipeline::compile;

/// The `E0499` messages of compiling `src`.
fn e0499(src: &str) -> Vec<String> {
    compile(src)
        .diagnostics
        .iter()
        .filter(|d| d.code.as_deref() == Some("E0499"))
        .map(|d| d.message.clone())
        .collect()
}

fn accepted(src: &str) -> bool {
    let r = compile(src);
    assert!(
        r.diagnostics
            .iter()
            .all(|d| d.code.as_deref() != Some("E0499")),
        "{src}: {:?}",
        r.diagnostics
    );
    r.accepted()
}

// Value: protects=a printed thread passes wherever the part it ends up in is made by `fdm`
// — a thread built before `process fdm;`, a part given `.process = fdm` in a design whose
// default is another process, a part function evaluated by `datum configure` (which never
// runs `main`) — while a thread in a part made by another process stays E0499;
// fails_when=the builder judges the build default in force when it runs (false E0499 in the
// first three, or a `.process = cnc_mill` part passing); why_new=every test built the thread
// after `process fdm;` in a part without its own process; seam=none; no_claim=a thread shared
// by an fdm and a non-fdm part (judged E0499 by the non-fdm one, not tested here)
#[test]
fn a_printed_thread_is_judged_by_the_part_it_ends_up_in() {
    // Built before the `process` statement.
    assert!(accepted(
        "fn main() { let t = printed_thread(6mm, 1mm, 10mm); process fdm; emit t; }"
    ));
    // A part made by `fdm` in a design whose default is another process (or none).
    for default in ["process cnc_mill;", ""] {
        let src = format!(
            "fn main() {{ {default} let t = printed_thread(6mm, 1mm, 10mm); t.process = fdm; emit t; }}"
        );
        assert!(accepted(&src), "{src}");
    }
    // A part made by another process: E0499, naming it.
    for (src, process) in [
        (
            "fn main() { process fdm; let t = printed_thread(6mm, 1mm, 10mm); t.process = cnc_mill; emit t; }",
            "cnc_mill",
        ),
        (
            "fn main() { process cnc_mill; let b = cut(box(20mm, 20mm, 10mm), printed_thread_hole(6mm, 1mm, 8mm)); emit b; }",
            "cnc_mill",
        ),
        (
            "fn main() { let t = printed_thread(6mm, 1mm, 10mm); emit t; }",
            "not set",
        ),
    ] {
        let msgs = e0499(src);
        assert_eq!(msgs.len(), 1, "{src}: {msgs:?}");
        assert!(
            msgs[0].contains("3D-printed (FDM) thread") && msgs[0].contains(&format!("`{process}`")),
            "{src}: {msgs:?}"
        );
    }

    // `datum configure` evaluates the part function alone: judged by the process `main`
    // declares.
    let configure = |src: &str| {
        let lexed = lex(src);
        assert!(lexed.errors.is_empty(), "{:?}", lexed.errors);
        let parsed = parse(lexed.tokens, src.len());
        assert!(parsed.errors.is_empty(), "{:?}", parsed.errors);
        let c = evaluate_for_configure(&parsed.program, "bolt", &BTreeMap::new());
        c.diagnostics
            .iter()
            .filter(|d| d.code.as_deref() == Some("E0499"))
            .count()
    };
    let part = "fn bolt(l: Length = 10mm) -> Solid { return printed_thread(6mm, 1mm, l); }";
    assert_eq!(
        configure(&format!(
            "fn main() {{ process fdm; emit bolt(); }}\n{part}"
        )),
        0
    );
    assert_eq!(
        configure(&format!(
            "fn main() {{ process cnc_mill; emit bolt(); }}\n{part}"
        )),
        1
    );
}

/// The `E0499` count of `datum configure` evaluating `fn_name` of `src` alone.
fn configure_e0499(src: &str, fn_name: &str) -> usize {
    let lexed = lex(src);
    assert!(lexed.errors.is_empty(), "{:?}", lexed.errors);
    let parsed = parse(lexed.tokens, src.len());
    assert!(parsed.errors.is_empty(), "{:?}", parsed.errors);
    let c = evaluate_for_configure(&parsed.program, fn_name, &BTreeMap::new());
    c.diagnostics
        .iter()
        .filter(|d| d.code.as_deref() == Some("E0499"))
        .count()
}

// Value: protects=`datum configure` raises no E0499 that `datum build` does not: a part
// function whose thread `main` (or a function it calls) makes `fdm` with `.process = fdm`
// is not judged by `main`'s `process` statement, which configure reads without running
// `main`; fails_when=configure judges the part by `main`'s declared process (none, or
// `cnc_mill`) although `main` assigns `fdm` to it (a false E0499 in configure only);
// why_new=the configure test only covered `main`'s `process` statement; seam=none;
// no_claim=a program that assigns a process somewhere is not judged by configure for a
// part whose process the configured function does not name (build still judges it)
#[test]
fn configure_does_not_judge_a_part_main_makes_fdm() {
    let part = "fn stud(l: Length = 10mm) -> Solid { return printed_thread(6mm, 1mm, l); }";
    for main in [
        "fn main() { let b = stud(); b.process = fdm; emit b; }",
        "fn main() { process cnc_mill; let b = stud(); b.process = fdm; emit b; }",
        "fn printed(s: Solid) -> Solid { s.process = fdm; return s; }\nfn main() { emit printed(stud()); }",
    ] {
        let src = format!("{main}\n{part}");
        assert!(accepted(&src), "{src}");
        assert_eq!(configure_e0499(&src, "stud"), 0, "{src}");
    }
    // Nothing assigns a process: still judged by `main`'s statement.
    assert_eq!(
        configure_e0499(
            &format!("fn main() {{ process cnc_mill; emit stud(); }}\n{part}"),
            "stud"
        ),
        1
    );
    // The configured function's own `.process` still judges its part.
    let own = "fn stud(l: Length = 10mm) -> Solid { let t = printed_thread(6mm, 1mm, l); t.process = cnc_mill; return t; }";
    assert_eq!(
        configure_e0499(
            &format!("fn main() {{ process fdm; emit stud(); }}\n{own}"),
            "stud"
        ),
        1
    );
}

// Value: protects=`datum configure`'s wrapper check (main's process settings seeded) still
// skips a part `main` may make `fdm`, as plain configure does; fails_when=the seeded build
// default judges the part's thread (a false E0499 that only the wrapper check raises);
// why_new=the in-build evaluation is new; seam=none; no_claim=none beyond protects
#[test]
fn configure_in_the_build_context_does_not_judge_a_part_main_makes_fdm() {
    let e0499 = |src: &str| {
        let lexed = lex(src);
        assert!(lexed.errors.is_empty(), "{:?}", lexed.errors);
        let parsed = parse(lexed.tokens, src.len());
        assert!(parsed.errors.is_empty(), "{:?}", parsed.errors);
        let c = evaluate_for_configure_in_build(&parsed.program, "stud", &BTreeMap::new());
        c.diagnostics
            .iter()
            .filter(|d| d.code.as_deref() == Some("E0499"))
            .count()
    };
    let part = "fn stud(l: Length = 10mm) -> Solid { return printed_thread(6mm, 1mm, l); }";
    let src = format!(
        "fn main() {{ process cnc_mill; let b = stud(); b.process = fdm; emit b; }}\n{part}"
    );
    assert!(accepted(&src), "{src}");
    assert_eq!(e0499(&src), 0, "{src}");
    assert_eq!(
        e0499(&format!(
            "fn main() {{ process cnc_mill; emit stud(); }}\n{part}"
        )),
        1
    );
}

// Value: protects=the printed-thread process check after `main` is linear in the IR, so a
// short design within its fuel cannot stall `datum check` (the sandbox property);
// fails_when=each thread walks up through every shared ancestor with its own visited
// vector (`O(threads × shapes)` outside the fuel budget — here 50 000 threads under 50 000
// copies of their union, 2.5e9 steps); why_new=no test had many threads under shared
// ancestors; seam=none; no_claim=does not bound the evaluator's own time (fuel does)
#[test]
fn many_threads_under_shared_ancestors_are_judged_in_linear_time() {
    let src = "fn main() {
        process fdm;
        let hs = [printed_thread_hole(6mm, 1mm, 8mm + i * 0.0001mm) for i in 0..50000];
        let u = union(..hs);
        let ms = [move(u, i * 1mm, 0mm, 0mm) for i in 0..50000];
        emit box(10mm, 10mm, 10mm);
    }";
    let t = std::time::Instant::now();
    let r = compile(src);
    assert!(r.accepted(), "{:?}", r.diagnostics);
    // Generous: the linear pass takes milliseconds; the quadratic one took minutes in a
    // debug build.
    assert!(t.elapsed().as_secs() < 60, "took {:?}", t.elapsed());
}
