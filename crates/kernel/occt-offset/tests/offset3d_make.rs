// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Whole offsets of the bodies of `oracle/offset3d_make.cpp` and `offset3d_splits.cpp`: see `offset3d_whole`.

mod offset3d;
mod offset3d_whole;

use offset3d_whole::compare;

#[test]
fn some_offsets() {
    compare("offset3d_make_small");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn offsets_as_occt() {
    compare("offset3d_make_ordered");
}

/// Bodies of plane faces with the join by intersection: the pieces of enlarged faces, and rebuilding the invalid ones.
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn splits_as_occt() {
    compare("offset3d_splits_ordered");
}
