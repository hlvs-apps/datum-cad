// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `ChFi3d`: the builder of fillets and chamfers, one file for each C++ file.
//!
//! # How the classes map.
//!
//! `ChFi3d_Builder` is the struct [`Builder`] with all members; [`BuilderKind`] says which of the C++ classes below it
//! it is and holds the member that class adds. [`FilBuilder`] and [`ChBuilder`] (and `FilletSurf_InternalBuilder`) wrap
//! it and give the functions that only they have; they deref to [`Builder`]. A virtual function `X` is `Builder::x`
//! in `builder_not_imp.rs`, which calls `fil_x`, `ch_x` or `fillet_surf_x`. The versions of `SimulSurf` and
//! `PerformSurf` that differ in their arguments are `_rst1` (the first support is a curve on a face), `_rst2` (the
//! second one) and `_rst_rst` (both); `ComputeData`, `SimulData` and `CompleteData` are named the same way.
//!
//! # How the C++ types map.
//!
//! The rules are those of `occt_topopebrep`. For this module they mean:
//! - `ChFiDS_SurfData`, `ChFiDS_ElSpine`, `ChFiDS_Spine` and `ChFiDS_Stripe` are changed through more than one handle:
//!   they are `occt_topopebrep::Handle`. `h.get()` gives the object as it is now, `h.change(|x| ..)` changes it for all
//!   who hold the handle. `Handle::is_same` is `==` of two C++ handles. A handle that the C++ makes anew in place
//!   (`Data = new ChFiDS_SurfData`) is an assignment to the `&mut` argument.
//! - `DStr` is `&DataStructure`. It changes through `&self`, so it can be read and changed in one loop. `myDS` is an
//!   `Rc`: take a clone of it before you call a function that needs `&mut self`.
//! - The adaptors of surfaces and curves are values. `const occ::handle<BRepAdaptor_Surface>&` is
//!   `&BRepAdaptorSurface`; where the C++ changes the adaptor or puts in another one it is `&mut`; where it may be null
//!   it is an `Option`. `Adaptor3d_Surface` is `SurfaceAdaptor`; it remembers its face, so the C++ casts to
//!   `BRepAdaptor_Surface` are `BRepAdaptorSurface::from_surface` and `SurfaceAdaptor::brep_face`.
//! - `BRepTopAdaptor_TopolTool` and `Adaptor3d_TopolTool` are `brep_blend::HDomain`; `Initialize` is a new domain in the
//!   `&mut` argument. The handles of `BRepAdaptor_Curve2d` and those of `Adaptor2d_Curve2d` that a walk gets are
//!   `brep_blend::HArc`, which `Arc::ptr_eq` compares.
//! - Geometry is `HCurve`, `HSurface` and `HCurve2d`; an `occ::handle<Geom_Curve>&` that is filled is
//!   `&mut Option<HCurve>`. The C++ never changes such an object that others hold, but for a pcurve that it makes itself.
//! - `Blend_Function` and its kin are `&mut dyn` traits, `math_Vector` is `occt_math::Vector`.
//! - The other out arguments are `&mut`, in the order of the C++, which leaves them as they are when it gives up early.
//! - What the C++ throws is an `Err`. Where it catches and goes on, the port matches on the `Err`; which kinds may be
//!   caught there is for the port of that function to say. [`crate::Error::NotImplemented`] is never caught.
//! - `false` as a status stays a `bool`.
//!
//! `ChFi3d_Debug.cxx` and the `ChFi3d_Get..`/`ChFi3d_Set..` functions only trace and time: they have no port.

// For the functions that are not ported yet.
#![allow(dead_code, unused_variables)]

pub mod builder;
pub mod builder_0;
mod builder_1;
pub mod builder_2;
pub(crate) mod builder_6;
pub mod builder_c1;
mod builder_c2;
mod builder_cn_crn;
mod builder_not_imp;
mod builder_sp_kp;
pub mod ch_builder;
mod ch_builder_c2;
mod ch_builder_c3;
pub mod ch_fi3d;
pub mod fil_builder;
mod fil_builder_c2;
mod fil_builder_c3;
pub mod fillet_shape;
pub mod search_sing;
pub(crate) mod unchecked;

pub use builder::{Builder, BuilderKind};
pub use ch_builder::ChBuilder;
pub use fil_builder::FilBuilder;
pub use fillet_shape::FilletShape;
pub use search_sing::SearchSing;

#[cfg(test)]
#[path = "../../tests/chfi3d_walk/unit.rs"]
mod walk_tests;

#[cfg(test)]
#[path = "../../tests/chfi3d_surf/unit.rs"]
mod surf_tests;

#[cfg(test)]
#[path = "../../tests/chfi3d_corner/unit.rs"]
mod corner_tests;

#[cfg(test)]
#[path = "../../tests/chfi3d_chamfer/unit.rs"]
mod chamfer_tests;
