// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! What comes out when a file is read and written again: the same text as from OCCT, byte by byte.
//!
//! The inputs come from `oracle/step_inputs.py`, the outputs from `oracle/step_rewrite.cpp`, which was run with
//! `MALLOC_PERTURB_=255`: after some errors in a file OCCT works with memory that it never wrote, and this makes it always
//! the same.

use occt_step::destep::Parameters;
use occt_step::step_data::{StepModel, StepWriter};
use occt_step::step_file::step_file_read;
use occt_step::{Result, StepError};
use occt_testkit::golden;
use serde_json::Value;

fn rewrite(text: Vec<u8>) -> Result<Vec<u8>> {
    let mut model = StepModel::new(Parameters::from_static());
    step_file_read(text, &mut model)?;
    let mut w = StepWriter::new(&model);
    w.send_model()?;
    Ok(w.finish().0)
}

/// The golden holds each byte as the character of the same number.
fn bytes(v: &Value) -> Option<Vec<u8>> {
    v.as_str().map(|s| s.chars().map(|c| c as u8).collect())
}

/// How many files come out differently, with the first difference of the first few.
fn compare(name: &str) -> Vec<String> {
    let mut wrong = Vec::new();
    for (i, case) in golden(name).iter().enumerate().filter(|(_, c)| !c.is_null()) {
        let (rust, occt) = (rewrite(bytes(&case["input"]).unwrap()).ok(), bytes(&case["output"]));
        if rust == occt {
            continue;
        }
        let (rust, occt) = (rust.unwrap_or_default(), occt.unwrap_or_default());
        let at = rust.iter().zip(&occt).position(|(a, b)| a != b).unwrap_or(rust.len().min(occt.len()));
        let part = |t: &[u8]| String::from_utf8_lossy(&t[at.saturating_sub(40).min(t.len())..(at + 40).min(t.len())]).into_owned();
        wrong.push(format!("case {i} at {at}: {:?} instead of {:?}", part(&rust), part(&occt)));
    }
    wrong
}

#[test]
fn same_text_as_occt() {
    let wrong = compare("step_rewrite");
    assert!(wrong.is_empty(), "{} differ: {:#?}", wrong.len(), &wrong[..wrong.len().min(5)]);
}

/// Thousands of files, most of them damaged. Those that differ do so where OCCT reads beyond the end of its memory (a
/// character of several bytes cut off by the end of a string, normals of a face in a grid that is not square) or gives up:
/// at a string that is longer than 16 kB, and at a character 0 in a string.
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn same_text_as_occt_for_many_files() {
    let wrong = compare("step_rewrite_all");
    assert!(wrong.len() <= 1, "{} differ: {:#?}", wrong.len(), &wrong[..wrong.len().min(20)]);
}

/// A file may say anything. Each of these once was a way to use up the stack, the memory or the day.
#[test]
fn hostile_files() {
    let file = |data: &str| format!("ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n{data}ENDSEC;\nEND-ISO-10303-21;\n").into_bytes();
    let n = 100_000;
    let deep = file(&format!("#1=A({}{});\n", "(".repeat(n), ")".repeat(n)));
    assert!(matches!(rewrite(deep), Err(StepError::Limit(_))));
    let types = file(&format!("#1=A({}1{});\n", "B(".repeat(n), ")".repeat(n)));
    assert!(matches!(rewrite(types), Err(StepError::Limit(_))));
    let parts = file(&format!("#1=({});\n", "A()".repeat(n)));
    assert!(rewrite(parts).is_ok());
    let chain: String = (1..n).map(|i| format!("#{i}=LINE('',#{},#{});\n", i + 1, i + 1)).collect();
    assert!(rewrite(file(&chain)).is_ok());
    let ring = file("#1=ORIENTED_EDGE('',*,*,#1,.F.);\n#2=(A((#2))B(#2));\n");
    assert!(rewrite(ring).is_ok());
    let same = file(&format!("{}#2=A(#1);\n", "#1=A(#2);\n".repeat(2000)));
    assert!(rewrite(same).is_ok());
    let wide = format!("#1=B_SPLINE_SURFACE('',1,1,(({}#1){}),.F.,.F.,.F.,.F.);\n", "#1,".repeat(n), ",()".repeat(n));
    assert!(rewrite(file(&wide)).is_ok());
    assert!(rewrite(file(&format!("#1=A({});\n", "?".repeat(n)))).is_err());
    assert!(rewrite(Vec::new()).is_err());
    assert!(rewrite(file("#1='open")).is_err());
    // A number of more than 32 bits, which is that of a list in what is left of it.
    assert!(rewrite(file("#1=A(#3567587329);\n#3567587329=B((1),(2));\n")).is_ok());
}
