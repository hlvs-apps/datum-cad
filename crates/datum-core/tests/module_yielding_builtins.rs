//! The forms added after user programs existed (`screw`, `pivot`, `rest`, `reference`, …)
//! yield to a user function of their name — inside the module that declares it only.

use datum_core::pipeline::compile_path;

// Value: protects=an entry module's `fn reference(s: Solid) -> Solid` replaces the builtin
// in the ENTRY only: an imported library's own `reference(…)` call stays the builtin (its
// shape is marked environment geometry), while the entry's call runs the entry's function;
// fails_when=the yield rule reads the flattened program (the library's call runs the entry's
// function — with a matching signature silently: nothing is marked, no error); why_new=every
// yield test was single-module; seam=none; no_claim=the connector forms (`rest`, `pivot`, …)
// take located faces, which no user signature can name — the same rule, not tested here
#[test]
fn a_user_function_shadows_a_yielding_builtin_only_in_its_own_module() {
    let dir = std::env::temp_dir().join(format!("datum_yield_module_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(dir.join("lib")).expect("scratch dir");
    std::fs::write(
        dir.join("lib").join("parts.datum"),
        "pub fn fixture() -> Solid {\n    return reference(move(box(5mm, 5mm, 5mm), 20mm, 0mm, 0mm));\n}\n",
    )
    .expect("write the library");
    let entry = dir.join("main.datum");
    std::fs::write(
        &entry,
        "import \"lib/parts.datum\";\n\
         fn reference(s: Solid) -> Solid { return s; }\n\
         fn main() {\n    process fdm;\n    let mine = reference(box(10mm, 10mm, 10mm));\n    \
         emit union(mine, parts::fixture());\n}\n",
    )
    .expect("write the entry");
    let r = compile_path(&entry);
    assert!(r.accepted(), "{:?}", r.diagnostics);
    let design = r.design.expect("a design");
    assert_eq!(
        design.references.len(),
        1,
        "the library's `reference` is the builtin, the entry's its own function: {:?}",
        design.references
    );
    let marked = design.references[0];
    let kind = design.shapes.get(marked.0).map(|s| format!("{:?}", s.kind));
    assert!(
        kind.as_deref().is_some_and(|k| k.starts_with("Translate")),
        "the marked shape is the library's moved box: {kind:?}"
    );
    let _ = std::fs::remove_dir_all(&dir);
}
