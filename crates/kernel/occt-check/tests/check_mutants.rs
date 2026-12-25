// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepCheck_Analyzer on bodies broken at random (oracle/check_mutants.cpp): every status list, IsValid, Tolerance()
//! and edge deviation against OCCT, with the approximate and the exact method. Where OCCT itself crashes or answers
//! by the addresses of the shapes in memory, the port must not call the body valid.
mod common;
use occt_check::Analyzer;
use occt_testkit::golden;
use serde_json::Value;

/// The .brep text of a mutant: some lines of its body's text replaced.
fn mutant(base: &[&str], c: &Value) -> String {
    let (from, to) = (c["from"].as_u64().unwrap() as usize, c["to"].as_u64().unwrap() as usize);
    let mut t: String = base[..from].iter().flat_map(|l| [*l, "\n"]).collect();
    t += c["text"].as_str().unwrap();
    t.extend(base[to..].iter().flat_map(|l| [*l, "\n"]));
    t
}

fn run(name: &str) {
    let mut st = common::Stats::default();
    let (mut crashes, mut wrong) = (0, Vec::new());
    let mut base = String::new();
    for mut c in golden(name) {
        if let Some(b) = c.get("base") {
            base = b.as_str().unwrap().to_string();
            continue;
        }
        let lines: Vec<&str> = base.lines().collect();
        let text = mutant(&lines, &c);
        if c.get("crash").is_some() || c.get("random").is_some() {
            crashes += 1;
            let shape = occt_topo::brep_tools::read(&text).expect("read .brep").shape;
            let v = Analyzer::with_options(&shape, true, c.get("exact").is_some()).and_then(|a| a.is_valid_shape());
            if v != Ok(false) {
                wrong.push(format!("{}: OCCT crashes or guesses, the port says {v:?}", c["name"]));
            }
            continue;
        }
        c["brep"] = Value::String(text);
        common::compare_case(&c, &mut st);
    }
    common::report(name, &st);
    eprintln!("{name}: {crashes} cases crash OCCT or make it guess, {} of them not called invalid", wrong.len());
    wrong.iter().take(20).for_each(|w| eprintln!("  {w}"));
    assert!(st.mismatches.is_empty(), "{name}: {} mismatches", st.mismatches.len());
    assert!(st.skipped.is_empty() && wrong.is_empty(), "{name}: refused or not called invalid");
    st.agree.assert_within(name, 0);
}

#[test]
fn few() {
    run("check_mutants_few");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn many() {
    run("check_mutants");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn exact_method() {
    run("check_mutants_exact");
}
