// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of OCCT 8.0.2 `ModelingAlgorithms/TKBool/BRepFill` (sweeps & lofts) and
//! `ModelingAlgorithms/TKOffset/BRepOffsetAPI/{MakePipe, MakePipeShell, ThruSections, MakeFilling}`.
//!
//! SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0
//!
//! Keeps OCCT's operation order, branches, tolerances, and iteration limits for
//! bit-for-bit agreement with OCCT 8.0.2 where the algorithm permits.

#![allow(
    clippy::too_many_arguments,
    clippy::needless_range_loop,
    clippy::many_single_char_names,
    clippy::explicit_counter_loop,
    clippy::manual_memcpy,
    clippy::type_complexity,
    clippy::needless_late_init,
    clippy::collapsible_else_if,
    clippy::neg_cmp_op_on_partial_ord
)]

pub mod advanced_evolved;
pub mod api;
pub mod arcs_segments;
pub mod brep_fill;
pub mod compatible_wires;
pub mod convert_wire;
pub mod draft;
pub mod enums;
pub mod error;
pub mod evolved;
pub mod filling;
pub mod generator;
pub(crate) mod helpers;
pub mod location_law;
pub mod offset_ancestors;
pub mod offset_wire;
pub mod pipe;
pub mod pipe_shell;
pub mod section;
pub mod section_law;
pub mod section_placement;
pub mod sweep;
pub mod trim_shell_corner;
mod spine_distance;
pub mod wire_crossings;
pub mod trim_edge_tool;
pub mod wire_to_face;

pub use enums::{BRepPipeError, PipeError, ThruSectionErrorStatus, TransitionMode, TransitionStyle, TrihedronKind, TypeOfContact};
pub use error::{Error, Result};
