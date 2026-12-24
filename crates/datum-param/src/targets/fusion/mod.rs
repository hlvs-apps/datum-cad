//! Autodesk Fusion: a TypeScript script for `MCP.ExecuteTypeScript` (the contract in
//! `docs/targets/FUSION.md` §2 — no top-level `import` / `export`, `adsk` ambient, the result
//! in `adsk.result`, never the `fs` global). Internal units are cm / rad.
//!
//! [`writer`] turns a whole [`crate::model::ParamModel`] into one parametric script; its
//! frozen bodies come from [`brep`].

pub mod brep;
pub mod describe;
pub mod documents;
mod expr;
mod fold;
mod letters;
pub mod minify;
mod names;
mod prelude;
pub mod stages;
pub mod sync;
pub mod writer;

pub use writer::{
    capabilities, data_script_name, emit_calls, emit_calls_with, export_identity, resume_script,
    set_parameters_script, stage_script_name, unchecked_guards, FusionCallsTarget,
    FusionDocumentsPreflight, FusionTarget, MAX_CALL_BYTES, THREADS_LINE,
};
