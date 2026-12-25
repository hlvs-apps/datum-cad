// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! What the reader makes of whole files: the same roots, shapes and messages as OCCT (`oracle/step_read.cpp`).

mod common;

use common::read_golden;

#[test]
fn same_shapes_as_occt() {
    read_golden("step_read", 0);
}

/// The files that the names in a golden lead to, for a look at a folder of files:
/// `STEP_READ_GOLDEN=file.json cargo test ... --ignored files_of_a_folder`.
#[test]
#[ignore = "needs STEP_READ_GOLDEN"]
fn files_of_a_folder() {
    if let Ok(path) = std::env::var("STEP_READ_GOLDEN") {
        read_golden(&path, usize::MAX);
    }
}
