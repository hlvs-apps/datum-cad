// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `ModelingAlgorithms/TKBO/BRepAlgoAPI`: the operations as they are called.

mod algo;
pub mod boolean_op;
pub mod builder_algo;
pub mod check;
pub mod defeaturing;
pub mod splitter;

pub use boolean_op::{BooleanOperation, Common, Cut, Fuse, SectionApi};
pub use builder_algo::BuilderAlgo;
pub use check::Check;
pub use defeaturing::Defeaturing;
pub use splitter::SplitterApi;
