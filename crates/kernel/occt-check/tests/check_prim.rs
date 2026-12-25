// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepCheck_Analyzer on every shape of the occt-prim oracles (goldens/check_prim_*.json from
//! oracle/check_prim_*.cpp): status lists, IsValid, Tolerance() and edge deviations against OCCT.
mod common;

fn check(name: &str) {
    let st = common::run(name);
    common::report(name, &st);
    assert!(st.skipped.is_empty(), "{name}: {} refused", st.skipped.len());
    assert!(st.mismatches.is_empty(), "{name}: {} mismatches", st.mismatches.len());
    st.agree.assert_within(name, 0);
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn prim_wedge() {
    check("check_prim_wedge");
}
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn prim_oneaxis() {
    check("check_prim_oneaxis");
}
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn prim_prism() {
    check("check_prim_prism");
}
