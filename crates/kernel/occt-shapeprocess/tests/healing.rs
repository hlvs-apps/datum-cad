// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The operations of TKShHealing on sound and on broken bodies, against what `oracle/bin/heal_ops --json` wrote.

mod ops;

use occt_testkit::golden;

/// A ball that has nothing but its poles as borders. OCCT gives it no seam, and it has no area. A ball whose seam is two edges
/// at one place is the same to it.
const BALL_WITHOUT_SEAM: &str = "in-shape sphere_noseam";

/// `better`: where the port repairs what OCCT does not.
fn replay(name: &str, better: &[&str]) {
    ops::replay(&golden(name), |op, on| !better.contains(&format!("{op} {on}").as_str()));
}

/// ShapeAnalysis, ShapeFix and ShapeConstruct.
#[test]
fn analysis_and_fixes() {
    replay("heal_fix", &[BALL_WITHOUT_SEAM]);
}

/// ShapeUpgrade.
#[test]
fn upgrades() {
    replay("heal_upgrade", &[]);
}

/// ShapeCustom, ShapeProcess and ShapeAlgo.
#[test]
fn custom_and_process() {
    replay("heal_process", &[]);
}

/// All operations on many bodies, also such that come from STEP files.
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn many_bodies() {
    replay("heal_many", &["messages-step spherecorner_copyedges", BALL_WITHOUT_SEAM]);
}
