// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of OCCT 8.0.2 TKTopAlgo/{MAT, MAT2d, Bisector, BRepMAT2d}: the bisecting locus (medial axis) of the contours
//! of a planar face, which BRepFill_OffsetWire cuts its parallels with.
//!
//! What these packages need and no other crate has is here as well: [`gcc_ana`] (the bisectors of TKGeomAlgo/GccAna),
//! [`cur_and_inf2d`] (GeomLProp_CurAndInf2d) and [`offset_adaptor`] (Adaptor2d_OffsetCurve).

pub mod bisector;
pub mod brep_mat2d;
pub mod cur_and_inf2d;
pub mod error;
pub mod gcc_ana;
pub mod mat;
pub mod mat2d;
pub mod offset_adaptor;

pub use bisector::{JoinType, Rules};
pub use error::{Error, Result};
