// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `ModelingAlgorithms/TKBool/BRepAlgo`: the bookkeeping of shapes that replace each other, and faces built from loose
//! edges and wires. The 3D offset, the offset of wires, evolved shapes and drafts are built on it.
//!
//! How C++ is mapped: see the module note of `occt-offset`, which holds for this crate too.
//!
//! Licensed under LGPL-2.1-only WITH OCCT-exception-1.0.

#![allow(
    clippy::too_many_arguments,
    clippy::type_complexity,
    // A shape is hashed and compared by its address, location and orientation, which do not change.
    clippy::mutable_key_type
)]

pub mod as_des;
pub mod brep_algo;
pub mod brep_algo_1;
pub mod error;
pub mod face_restrictor;
pub mod image;
pub mod loop_;
pub mod normal_projection;

pub use as_des::{AsDes, HAsDes};
pub use error::{Error, Result};
pub use face_restrictor::FaceRestrictor;
pub use image::Image;
pub use loop_::Loop;
pub use normal_projection::NormalProjection;
