//! A deeply nested source is a clean diagnostic, never a crash: `datum check` on
//! thousands of nested terms used to abort with a stack overflow (exit 134). The parser
//! now refuses input nested beyond `parser::MAX_PARSE_NESTING` with `E0005` (exit 1), and
//! the CLI compiles on a large-stack thread.

use std::path::PathBuf;
use std::process::Command;

/// Write `src` to a fresh process-unique temp file and return its path.
fn source(tag: &str, src: &str) -> PathBuf {
    use std::sync::atomic::{AtomicU64, Ordering};
    static COUNTER: AtomicU64 = AtomicU64::new(0);
    let n = COUNTER.fetch_add(1, Ordering::Relaxed);
    let path = std::env::temp_dir().join(format!(
        "datum_cli_deep_{tag}_{}_{n}.datum",
        std::process::id()
    ));
    std::fs::write(&path, src).expect("write source");
    path
}

/// `datum check <src>`: (exit code, stderr).
fn check(tag: &str, src: &str) -> (Option<i32>, String) {
    let path = source(tag, src);
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(["check", path.to_str().expect("utf-8")])
        .output()
        .expect("run datum");
    let _ = std::fs::remove_file(&path);
    (
        out.status.code(),
        String::from_utf8_lossy(&out.stderr).into_owned(),
    )
}

/// `fn main` binding `x` to `expr`, then emitting a cylinder of that length.
fn program(expr: &str) -> String {
    format!(
        "fn main() {{ let a: Axis = datum_z(); let x: Length = {expr}; \
         emit cylinder(x, 1.0mm, a); }}\n"
    )
}

#[test]
fn thousands_of_nested_terms_are_e0005_not_a_stack_overflow() {
    let n = 5000;
    let cases = [
        ("sum", vec!["1.0mm"; n].join(" + ")),
        ("neg", format!("{}1.0mm", "-".repeat(n))),
        (
            "rsum",
            format!("{}1.0mm{}", "1.0mm + (".repeat(n), ")".repeat(n)),
        ),
        ("paren", format!("{}1.0mm{}", "(".repeat(n), ")".repeat(n))),
    ];
    for (tag, expr) in cases {
        let (code, stderr) = check(tag, &program(&expr));
        assert_eq!(
            code,
            Some(1),
            "{tag}: a rejection, not a crash; stderr:\n{stderr}"
        );
        assert!(stderr.contains("[E0005]"), "{tag}: {stderr}");
        assert!(!stderr.contains("overflow"), "{tag}: {stderr}");
    }
    // Deeply nested BLOCKS too.
    let nest = format!("{}{}", "if 1 > 0 { ".repeat(3000), "}".repeat(3000));
    let blocks = format!(
        "fn main() {{ let a: Axis = datum_z(); {nest} emit cylinder(1.0mm, 1.0mm, a); }}\n"
    );
    let (code, stderr) = check("blocks", &blocks);
    assert_eq!(code, Some(1), "blocks: {stderr}");
    assert!(stderr.contains("[E0005]"), "blocks: {stderr}");
}

#[test]
fn ordinary_long_expressions_still_compile() {
    // 200 terms: well inside both the parser's nesting limit and the type checker's
    // expression-depth limit — accepted exactly as before.
    let expr = vec!["0.1mm"; 200].join(" + ");
    let (code, stderr) = check("ok200", &program(&expr));
    assert_eq!(code, Some(0), "{stderr}");
    // Between the type checker's depth limit (256) and the parser's: the type checker's
    // own `nested too deeply` diagnostic, as before — not E0005.
    let expr = vec!["0.1mm"; 400].join(" + ");
    let (code, stderr) = check("tc400", &program(&expr));
    assert_eq!(code, Some(1), "{stderr}");
    assert!(stderr.contains("nested too deeply"), "{stderr}");
    assert!(!stderr.contains("[E0005]"), "{stderr}");
}
