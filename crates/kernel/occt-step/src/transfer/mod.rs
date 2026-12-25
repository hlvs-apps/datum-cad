// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! What is needed of the packages `Transfer` and `TransferBRep`: what became of each entity while a file is read, and of
//! each shape while one is written.

mod binder;
mod process;
mod shape_processor;
mod sides;

pub use binder::{Binder, BinderResult, StatusExec};
pub use process::{FinderProcess, Process, ProcessKey, TransientProcess};
pub use shape_processor::{ShapeFixParameters, ShapeOperations, ShapeProcessor};
pub use sides::{CurvedFace, Sides};
