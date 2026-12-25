// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Whole offsets of random designs and of parts of real ones (`oracle/offset3d_bodies.cpp`): see `offset3d_whole`.

mod offset3d;
mod offset3d_whole;

use offset3d_whole::compare;

/// Random bodies of the kinds that a design has, hollow or larger as datum makes them.
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn bodies_as_occt() {
    compare(&std::env::var("OFFSET_GOLDEN").unwrap_or_else(|_| "offset3d_bodies".to_string()));
}

/// Random bodies with all joins and options.
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn bodies_in_all_ways() {
    compare("offset3d_bodies_all");
}

/// Parts of real designs, hollow or larger. Their answers were made from a folder of .brep files.
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn parts_as_occt() {
    compare("offset3d_parts");
}
