//! datum cad's PARAMETRIC export to other CAD programs: a design becomes a script for the
//! target that rebuilds it with the design's parameters as the target's own (user
//! parameters + a feature timeline). Fusion 360 is the first target
//! ([`targets::fusion`], recipes in `docs/targets/FUSION.md`).
//!
//! Geometry that cannot be parametric — gears, printed threads, helix sweeps, imported
//! parts — is exported FROZEN: the exact B-rep datum built
//! ([`datum_core::geom::BrepDesc`], from `GeometryBackend::describe_brep`), rebuilt in the
//! target ([`targets::fusion::brep`]).
//!
//! The crate depends on `datum-core` only: no OpenCascade.

pub mod targets;
