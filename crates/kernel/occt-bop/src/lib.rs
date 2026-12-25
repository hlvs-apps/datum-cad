// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `ModelingAlgorithms/TKBO/{BOPAlgo, BRepAlgoAPI}` of OCCT 8.0.2: what is built from the intersections that occt-bopds
//! finds, that is, booleans, sections, splits, cells, volumes, features taken away and periodic shapes.

#![allow(
    clippy::neg_cmp_op_on_partial_ord,
    clippy::needless_range_loop,
    clippy::too_many_arguments,
    clippy::collapsible_else_if,
    clippy::collapsible_if,
    clippy::type_complexity,
    clippy::many_single_char_names,
    clippy::mutable_key_type
)]

pub mod bopalgo;
pub mod brepalgoapi;
pub mod correct_tolerances;
pub mod error;
pub mod history;
pub mod shape_ext;
pub mod tools;

pub use bopalgo::{
    ArgumentAnalyzer, CheckResult, CheckStatus, CheckerSI,
    Bop, Builder, BuilderAreaState, BuilderFace, BuilderShapeState, BuilderSolid, CellsBuilder,
    EdgeInfo, MakeConnected, MakePeriodic, MakerVolume, Operation, PeriodicityParams, RemoveFeatures, Section, ShellSplitter, Splitter,
    ToolsProvider, WireEdgeSet, WireSplitter,
};
pub use brepalgoapi::{
    BooleanOperation, BuilderAlgo, Check, Common, Cut, Defeaturing, Fuse, SectionApi,
    SplitterApi,
};
pub use error::{BopAlert, BopAlertKind, BopReport, Error, Result};
pub use history::{History, RelationType};
pub use shape_ext::{IndexedDataMap, IndexedSet, OrientedShapeKey, ShapeKey};
