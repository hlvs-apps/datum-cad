//! A `printed_thread` / `printed_thread_hole` is an FDM feature: it is judged by the process
//! of the PART it ends up in, not by the process in force when the builder ran.

use std::collections::BTreeMap;

use datum_core::eval::evaluate_for_configure;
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
        r.diagnostics.iter().all(|d| d.code.as_deref() != Some("E0499")),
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
    assert_eq!(configure(&format!("fn main() {{ process fdm; emit bolt(); }}\n{part}")), 0);
    assert_eq!(configure(&format!("fn main() {{ process cnc_mill; emit bolt(); }}\n{part}")), 1);
}
