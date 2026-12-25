// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `StepFile`: from the text of a file to its records.

mod parser;
mod read;
mod read_data;
mod scanner;

pub use read::step_file_read;
