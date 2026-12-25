// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `TKOffset/BRepOffsetAPI`: the classes a program calls. `MakePipe`, `MakePipeShell` and `ThruSections` are in
//! `occt-brepfill`.
//!
//! Licensed under LGPL-2.1-only WITH OCCT-exception-1.0.

pub mod draft_angle;
pub mod find_contigous_edges;
pub mod make_draft;
pub mod make_offset;
pub mod make_offset_shape;
pub mod make_thick_solid;
pub mod middle_path;
pub mod normal_projection;

pub use draft_angle::DraftAngle;
pub use find_contigous_edges::FindContigousEdges;
pub use make_draft::MakeDraft;
pub use make_offset::MakeWireOffset;
pub use make_offset_shape::MakeOffsetShape;
pub use make_thick_solid::MakeThickSolid;
pub use middle_path::MiddlePath;
pub use normal_projection::NormalProjection;
