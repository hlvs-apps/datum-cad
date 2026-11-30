//! # datum-param
//!
//! PARAMETRIC export of datum designs to other CAD programs (OCCT-free).
//!
//! - [`model`]: the target-NEUTRAL parametric model ([`model::ParamModel`]) — parameters
//!   with expressions over datum's [`datum_core::param::ExprArena`], components with an
//!   ordered feature list, geometric references, occurrences — and its evaluation at a
//!   parameter point ([`model::ParamModel::evaluate`]).
//! - [`target`]: the [`target::ParamTarget`] trait every CAD writer implements.
//! - [`targets`]: the writers (Fusion 360 TypeScript first).
//!
//! The contract and the per-target capability table: `docs/targets/MODEL.md`.

pub mod model;
pub mod target;
pub mod targets;
