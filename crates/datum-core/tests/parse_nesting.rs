//! The parser's nesting guard (`E0005`): pathologically deep input is refused before an
//! AST is built, so no recursive pass (module rewriting, type checking, `Drop`) can
//! overflow the stack — in process, on an ordinary test thread — while every shipped
//! example stays far below the limit.

use datum_core::parser::{nesting_bound, MAX_PARSE_NESTING};
use std::path::{Path, PathBuf};

fn examples_dir() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples")
}

/// Every `.datum` file under `examples/`, recursively, sorted.
fn example_files() -> Vec<PathBuf> {
    fn walk(dir: &Path, out: &mut Vec<PathBuf>) {
        let mut entries: Vec<PathBuf> = std::fs::read_dir(dir)
            .expect("read examples")
            .map(|e| e.expect("entry").path())
            .collect();
        entries.sort();
        for p in entries {
            if p.is_dir() {
                walk(&p, out);
            } else if p.extension().is_some_and(|e| e == "datum") {
                out.push(p);
            }
        }
    }
    let mut out = Vec::new();
    walk(&examples_dir(), &mut out);
    out
}

#[test]
fn every_example_is_far_below_the_nesting_limit() {
    let files = example_files();
    assert!(files.len() > 20, "examples found: {}", files.len());
    for path in files {
        let src = std::fs::read_to_string(&path).expect("read example");
        let (bound, _) = nesting_bound(&datum_core::lexer::lex(&src).tokens);
        assert!(
            bound * 4 <= MAX_PARSE_NESTING,
            "{}: nesting bound {bound} is within 4x of the limit {MAX_PARSE_NESTING}",
            path.display()
        );
    }
}

#[test]
fn a_deeply_nested_module_compiles_to_e0005_in_process() {
    // The module loader path (`compile_path`) used to overflow at ~5000 nested terms
    // even before the type checker's depth guard could run.
    let dir = std::env::temp_dir().join(format!("datum_parse_nesting_{}", std::process::id()));
    std::fs::create_dir_all(&dir).expect("mk dir");
    let file = dir.join("deep.datum");
    let expr = vec!["1.0mm"; 5000].join(" + ");
    std::fs::write(
        &file,
        format!(
            "fn main() {{ let a: Axis = datum_z(); let x: Length = {expr}; \
             emit cylinder(x, 1.0mm, a); }}\n"
        ),
    )
    .expect("write");
    let result = datum_core::pipeline::compile_path(&file);
    let _ = std::fs::remove_dir_all(&dir);
    assert!(!result.accepted());
    let codes: Vec<&str> = result
        .diagnostics
        .iter()
        .filter_map(|d| d.code.as_deref())
        .collect();
    assert_eq!(codes, ["E0005"], "{:?}", result.diagnostics);
}

#[test]
fn the_bound_covers_brackets_chains_and_resets_at_separators() {
    let bound = |src: &str| nesting_bound(&datum_core::lexer::lex(src).tokens).0;
    // Separators reset: a long flat list is shallow.
    let flat = format!("[{}]", vec!["1"; 3000].join(", "));
    assert!(bound(&flat) < 10, "flat list bound {}", bound(&flat));
    // Nested brackets and long operator chains are deep.
    assert!(bound(&format!("{}1{}", "(".repeat(600), ")".repeat(600))) >= 600);
    assert!(bound(&vec!["1"; 600].join(" + ")) >= 600);
}

#[test]
fn a_brace_inside_a_top_level_expression_is_no_item_boundary() {
    // Value: protects=E0005 bounds a top-level `context` default whose chain closes struct
    // literals between its terms; fails_when=a top-level `}` restarts the root count, so the
    // chain's depth is never counted and a deep enough one overflows the stack;
    // why_new=the sibling-item reset only had positive cases; seam=none
    let terms = vec!["S { a: 1mm }.a"; 600].join(" + ");
    let chain = format!("struct S {{ a: Length }}\ncontext k: Length = {terms};\n");
    let (bound, _) = nesting_bound(&datum_core::lexer::lex(&chain).tokens);
    assert!(bound >= 600, "a 600-term chain bounds at {bound}");
    let items = (0..1000)
        .map(|i| format!("context c{i}: Length = S {{ a: 1mm }}.a;\n"))
        .collect::<String>();
    let (bound, _) = nesting_bound(&datum_core::lexer::lex(&items).tokens);
    assert!(bound < 32, "1000 sibling contexts bound at {bound}");
}

#[test]
fn a_deep_context_default_of_struct_literals_compiles_to_e0005_in_process() {
    let dir = std::env::temp_dir().join(format!("datum_parse_ctx_{}", std::process::id()));
    std::fs::create_dir_all(&dir).expect("mk dir");
    let file = dir.join("deep_ctx.datum");
    let terms = vec!["S { a: 1mm }.a"; 5000].join(" + ");
    std::fs::write(
        &file,
        format!(
            "struct S {{ a: Length }}\ncontext k: Length = {terms};\n\
             fn main() {{ emit cylinder(1mm, 1mm, datum_z()); }}\n"
        ),
    )
    .expect("write");
    let result = datum_core::pipeline::compile_path(&file);
    let _ = std::fs::remove_dir_all(&dir);
    assert!(!result.accepted());
    let codes: Vec<&str> = result
        .diagnostics
        .iter()
        .filter_map(|d| d.code.as_deref())
        .collect();
    assert_eq!(codes, ["E0005"], "{:?}", result.diagnostics);
}

#[test]
fn sibling_declarations_do_not_deepen_a_module() {
    let source = (0..1000)
        .map(|i| format!("pub fn f{i}(x: Length) -> Length {{ return x + 1mm; }}\n"))
        .collect::<String>();
    let (bound, _) = nesting_bound(&datum_core::lexer::lex(&source).tokens);
    assert!(bound < 32);
    let parsed = datum_core::parser::parse_source(&source);
    assert!(parsed.errors.is_empty(), "{:?}", parsed.errors);
}
