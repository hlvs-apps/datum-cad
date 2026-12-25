// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Surfaces between three or four borders that may prescribe a tangent plane: `GeomFill_Boundary` and its kinds,
//! `GeomFill_CoonsAlgPatch`, `GeomFill_TgtOnCoons`, `GeomFill_CornerState`, `GeomFill_ConstrainedFilling`.

mod boundary;
mod constrained_filling;
mod patch;

pub use boundary::Boundary;
pub use constrained_filling::{BorderDeviation, ConstrainedFilling, CornerState};
pub use patch::{CoonsAlgPatch, TgtOnCoons};
