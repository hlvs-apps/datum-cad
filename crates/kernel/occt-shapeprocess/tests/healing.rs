// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The operations of TKShHealing on sound and on broken bodies, against what `oracle/bin/heal_ops --json` wrote.

mod ops;

use occt_testkit::golden;

fn replay(name: &str) {
    ops::replay(&golden(name), |_, _| true);
}

/// ShapeAnalysis, ShapeFix and ShapeConstruct.
#[test]
fn analysis_and_fixes() {
    replay("heal_fix");
}

/// ShapeUpgrade.
#[test]
fn upgrades() {
    replay("heal_upgrade");
}

/// ShapeCustom, ShapeProcess and ShapeAlgo.
#[test]
fn custom_and_process() {
    replay("heal_process");
}

/// All operations on many bodies, also such that come from STEP files.
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn many_bodies() {
    replay("heal_many");
}
