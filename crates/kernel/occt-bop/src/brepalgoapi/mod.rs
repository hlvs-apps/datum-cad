// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of OCCT 8.0.2 `ModelingAlgorithms/TKBO/BRepAlgoAPI` public wrappers.
//! Licensed under LGPL-2.1-only WITH OCCT-exception-1.0.

pub mod algo;
pub mod boolean_op;
pub mod builder_algo;
pub mod check;
pub mod common;
pub mod cut;
pub mod defeaturing;
pub mod fuse;
pub mod section;
pub mod splitter;

pub use algo::AlgoState;
pub use boolean_op::BooleanOperation;
pub use builder_algo::BuilderAlgo;
pub use check::Check;
pub use common::Common;
pub use cut::Cut;
pub use defeaturing::Defeaturing;
pub use fuse::Fuse;
pub use section::SectionApi;
pub use splitter::SplitterApi;
