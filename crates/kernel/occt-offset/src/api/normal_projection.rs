// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepOffsetAPI_NormalProjection.{hxx,cxx}`: projects wires onto a shape along its normals.
//!
//! The class adds nothing to `BRepAlgo_NormalProjection` but `Build()` of `BRepBuilderAPI_MakeShape`, whose `Shape()`
//! is
//! `projection()`.

pub use occt_brepalgo::NormalProjection;
