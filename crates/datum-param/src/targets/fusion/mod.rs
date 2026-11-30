//! The Fusion 360 target: an inline TypeScript script for the Fusion MCP's
//! `MCP.ExecuteTypeScript` (recipes: docs/targets/FUSION.md).

mod expr;
mod names;
mod prelude;
pub mod writer;

pub use writer::{capabilities, set_parameters_script, FusionTarget};
