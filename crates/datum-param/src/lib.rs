//! datum cad's PARAMETRIC export to other CAD programs: a design becomes a script for the
//! target that rebuilds it with the design's parameters as the target's own (user
//! parameters + a feature timeline). Fusion 360 is the first target
//! ([`targets::fusion`], recipes in `docs/targets/FUSION.md`).
//!
//! - [`model`]: the target-NEUTRAL parametric model ([`model::ParamModel`]) — parameters
//!   with expressions over datum's [`datum_core::param::ExprArena`], components with an
//!   ordered feature list, geometric references, occurrences, connectors — and its
//!   evaluation at a parameter point ([`model::ParamModel::evaluate`]).
//! - [`target`]: the [`target::ParamTarget`] trait every CAD writer implements.
//! - [`targets`]: the writers (Fusion 360 TypeScript first).
//! - [`lower`] + [`export`]: a datum design → the model (`export::lower_design`) → a
//!   target's files (`export::emit`), the pipeline of `datum export --target`.
//! - [`replay`]: a model built through a [`datum_core::geom::GeometryBackend`] at a
//!   parameter point, and the check that it reproduces datum's own build
//!   ([`replay::compare_with_datum`]).
//!
//! Geometry that cannot be parametric — gears, printed threads, helix sweeps, imported
//! parts — is exported FROZEN: the exact B-rep datum built
//! ([`datum_core::geom::BrepDesc`], from `GeometryBackend::describe_brep`), rebuilt in the
//! target ([`targets::fusion::brep`]).
//!
//! The contract and the per-target capability table: `docs/targets/MODEL.md`. The crate
//! depends on `datum-core` only: no geometry kernel.

pub mod export;
pub mod lower;
pub mod model;
pub mod replay;
pub mod target;
pub mod targets;
