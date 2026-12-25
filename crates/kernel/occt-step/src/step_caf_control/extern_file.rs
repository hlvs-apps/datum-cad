// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `STEPCAFControl_ExternFile`: another file in which the shape of a product is.
//!
//! Such files are not opened: this crate reads and writes only what the caller gives it. The product stays without a shape
//! and knows the name of the file, and whoever needs the shape says that it is missing.

use crate::step_control::{ReturnStatus, WorkSession};

#[derive(Default)]
pub struct ExternFile {
    /// What goes into the file when it is written.
    pub ws: WorkSession,
    pub name: String,
    /// The product whose shape is in the file.
    pub product: Option<usize>,
    pub load_status: ReturnStatus,
    pub transfer_status: bool,
    pub write_status: ReturnStatus,
}
