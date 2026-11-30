//! Autodesk Fusion: a TypeScript script for `MCP.ExecuteTypeScript` (the contract in
//! `docs/targets/FUSION.md` §2 — no top-level `import` / `export`, `adsk` ambient, the result
//! in `adsk.result`, never the `fs` global). Internal units are cm / rad.
//!
//! [`writer`] turns a whole [`crate::model::ParamModel`] into one parametric script; its
//! frozen bodies come from [`brep`].

pub mod brep;
mod expr;
mod names;
mod prelude;
pub mod writer;

pub use writer::{
    capabilities, emit_calls, set_parameters_script, FusionCallsTarget, FusionTarget,
    MAX_CALL_BYTES,
};
