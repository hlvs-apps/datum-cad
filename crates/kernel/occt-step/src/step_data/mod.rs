// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `StepData`: the model, and how it is read from records and written as text.
//!
//! The late binding of the package (`ESDescr`, `ECDescr`, `Simple`, `Plex`, `FieldList`) is not ported: no protocol of
//! OCCT describes an entity that way. Nor are `FreeFormEntity`, `FileProtocol` and `StepDumper`.

mod code_pages;
mod factors;
mod select_member;
mod step_model;
mod step_reader_data;
mod step_reader_tool;
mod step_writer;
mod text;
mod undefined_entity;

pub use factors::StepFactors;
pub use select_member::{MemberClass, MemberKind, SelectMember};
pub use step_model::StepModel;
pub use step_reader_data::{ParamType, ReadCx, StepReaderData};
pub(crate) use step_reader_data::Slice;
pub(crate) use step_reader_tool::StepReaderTool;
pub use step_writer::StepWriter;
pub use text::CodePage;
pub use undefined_entity::{UndefinedEntity, UndefinedParam, UndefinedRecord};
