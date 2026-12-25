// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! The part of OCCT 8.0.2 `TKBool` that `ChFi3d` puts its solids together with: `TopOpeBRepDS` ([`ds`]),
//! `TopOpeBRepBuild` ([`build`]) and what they reach of `TopOpeBRepTool` ([`tool`]).
//!
//! # How the C++ is mapped
//!
//! These rules hold in this crate, in `occt_blend::{chfids, chfikpart}` and in `occt_fillet::chfi3d`.
//!
//! **Handles.**
//! - Geometry (`occ::handle<Geom_Curve>`, `Geom_Surface`, `Geom2d_Curve`) is `HCurve`, `HSurface`, `HCurve2d`: an `Arc` to
//!   something that never changes. What the C++ changes in place is a new object here (`Arc::make_mut`).
//! - An object that several owners share and that changes is a [`Handle`]: `HInterference`, `HLoop`, `HSurfData`,
//!   `HElSpine`, `HSpine`, `HStripe`. It is read as a snapshot (`h.get()`) and changed in a closure (`h.change(|x| ..)`);
//!   `Handle::is_same` is the comparison of two C++ handles.
//! - `TopOpeBRepDS_HDataStructure` is `Rc<HDataStructure>`, and the functions of the data structure take `&self`: a
//!   `DataStructure&` of the C++ is a `&DataStructure`, also where the C++ changes it.
//! - A handle that may be null is an `Option`.
//!
//! **Lists and maps.** `NCollection_List` and `NCollection_Sequence` are a `Vec` (their indices start at 1 in the C++); an
//! iterator into one is an index. Maps with `TopTools_ShapeMapHasher` are those of `occt_topo`; maps of shapes without
//! it compare with `IsEqual`: [`maps`]. No map goes through its entries in the order of a hash.
//!
//! **Arguments.** Each function has the arguments of the C++ in the same order. `const T&` is `&T` or, for numbers and
//! enums, a value; `T&` is `&mut T`, so an out parameter stays an argument. An argument for a trace or a `void*` that is
//! only used for one is left out. Rust has no default arguments: the comment names those of the C++. Small accessors
//! return their out parameters instead.
//!
//! **Overloads.** One name each, with an ending that says what differs.
//!
//! **Errors.** What the C++ throws is an `Err`. Status flags (`IsDone`, `ChFiDS_ErrorStatus`, a `bool` result) stay what
//! they are: `Ok(false)` is not an `Err`. A function without a port returns `Error::NotImplemented` with its C++ name.
//!
//! **Globals.** Trace flags and what only a build with `OCCT_DEBUG` does are left out.

#![allow(
    clippy::too_many_arguments,
    clippy::needless_range_loop,
    clippy::type_complexity,
    clippy::neg_cmp_op_on_partial_ord,
    clippy::should_implement_trait
)]
// For the functions without a body yet: it goes with the last of them.
#![allow(dead_code, unused_variables)]

pub mod build;
pub mod ds;
pub mod error;
pub mod handle;
pub mod maps;
pub mod tool;
pub mod top_trans;

pub use build::HBuilder;
pub use error::{Error, Result};
pub use handle::Handle;
