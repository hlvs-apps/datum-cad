// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of OCCT 8.0.2 `ModelingAlgorithms/TKBO/BOPAlgo` splitters, builders,
//! Boolean operations, section, splitter, and cells builder.
//! Licensed under LGPL-2.1-only WITH OCCT-exception-1.0.

pub mod argument_analyzer;
pub mod bop;
pub mod builder;
pub mod builder_area;
pub mod builder_face;
pub mod builder_shape;
pub mod builder_solid;
pub mod cells_builder;
pub mod checker_si;
pub mod edges_to_wires;
pub mod make_connected;
pub mod make_periodic;
pub mod maker_volume;
pub mod operation;
mod proof;
pub mod remove_features;
pub mod section;
pub mod shell_splitter;
pub mod splitter;
pub mod tools_provider;
pub mod wire_edge_set;
pub mod wire_splitter;

pub use argument_analyzer::{ArgumentAnalyzer, CheckResult, CheckStatus};
pub use bop::Bop;
pub use builder::Builder;
pub use builder_area::BuilderAreaState;
pub use builder_face::BuilderFace;
pub use builder_shape::BuilderShapeState;
pub use builder_solid::BuilderSolid;
pub use cells_builder::CellsBuilder;
pub use checker_si::CheckerSI;
pub use edges_to_wires::{edges_to_wires, wires_to_faces};
pub use make_connected::MakeConnected;
pub use make_periodic::{MakePeriodic, PeriodicityParams};
pub use maker_volume::MakerVolume;
pub use operation::Operation;
pub use remove_features::RemoveFeatures;
pub use section::Section;
pub use shell_splitter::ShellSplitter;
pub use splitter::Splitter;
pub use tools_provider::ToolsProvider;
pub use wire_edge_set::WireEdgeSet;
pub use wire_splitter::{EdgeInfo, WireSplitter};
