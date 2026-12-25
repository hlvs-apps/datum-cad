// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `TKOffset/Draft`: tilts faces about the line in which they meet a neutral plane.
//!
//! Licensed under LGPL-2.1-only WITH OCCT-exception-1.0.

pub mod draft;
pub mod edge_info;
pub mod face_info;
pub mod modification;
pub mod modification_1;
pub mod vertex_info;

pub use draft::angle;
pub use edge_info::EdgeInfo;
pub use face_info::FaceInfo;
pub use modification::DraftModification;
pub use vertex_info::VertexInfo;

/// `Draft_ErrorStatus`
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum DraftErrorStatus {
    #[default]
    NoError,
    FaceRecomputation,
    EdgeRecomputation,
    VertexRecomputation,
}
