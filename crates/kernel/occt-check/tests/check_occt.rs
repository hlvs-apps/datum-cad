// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepCheck_Analyzer on shapes made by OCCT algorithms (goldens/check_occt.json from oracle/check_occt.cpp): every
//! status list, IsValid, Tolerance() and edge deviation against OCCT.
mod common;

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn occt_made() {
    let name = "check_occt";
    let st = common::run(name);
    common::report(name, &st);
    assert!(st.skipped.is_empty(), "{name}: {} refused", st.skipped.len());
    assert!(st.mismatches.is_empty(), "{name}: {} mismatches", st.mismatches.len());
    st.agree.assert_within(name, 0);
}
