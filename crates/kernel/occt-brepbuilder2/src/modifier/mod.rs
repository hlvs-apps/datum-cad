// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepTools_Modifier and the modifications built on it, with the BRepBuilderAPI commands over them.

pub mod api;
pub mod gtransform;
pub mod gtrsf;
pub mod modification;
#[allow(clippy::module_inception)]
pub mod modifier;
pub mod nurbs_convert;

pub use api::{Copy, Transform};
pub use modification::{CopyModification, Modification, NewSurface, TrsfModification};
pub use modifier::Modifier;
