// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! Port of OCCT 8.0.2 `ModelingAlgorithms/TKFillet/BRepBlend/`: the walkers that compute a blend section by section, the
//! functions they solve, and the approximation of the sections by a surface.
//!
//! | C++ | here |
//! |---|---|
//! | `BRepBlend_Line`, `BRepBlend_Extremity`, `BRepBlend_PointOnRst` | `line` |
//! | `BRepBlend_BlendTool`, `BRepBlend_HCurveTool`, `BRepBlend_HCurve2dTool` | `tools` |
//! | `BRepTopAdaptor_TopolTool`, `Adaptor3d_TopolTool`, their vertices | `domain` |
//! | `BRepBlend_ConstRad`, `BRepBlend_Chamfer` and the other names for classes of `BlendFunc` | `occt_blend::blend_func` |

pub mod app_func;
pub mod app_surf;
pub mod app_surface;
pub mod cs_walking;
pub mod curv_point_rad_inv;
pub mod domain;
pub mod line;
pub mod rst_rst_const_rad;
pub mod rst_rst_evol_rad;
pub mod rst_rst_line_builder;
pub mod surf_curv_const_rad_inv;
pub mod surf_curv_evol_rad_inv;
pub mod surf_point_const_rad_inv;
pub mod surf_point_evol_rad_inv;
pub mod surf_rst_const_rad;
pub mod surf_rst_evol_rad;
pub mod surf_rst_line_builder;
pub mod tools;
mod walk_common;
pub mod walking;

pub use app_func::{AppFunc, AppFuncRst, AppFuncRstRst};
pub use app_surf::AppSurf;
pub use app_surface::AppSurface;
pub use cs_walking::CSWalking;
pub use curv_point_rad_inv::CurvPointRadInv;
pub use domain::{Domain, DomainArc, HArc, HDomain, HVertex};
pub use line::{Extremity, Line, PointOnRst};
pub use rst_rst_const_rad::RstRstConstRad;
pub use rst_rst_evol_rad::RstRstEvolRad;
pub use rst_rst_line_builder::RstRstLineBuilder;
pub use surf_curv_const_rad_inv::SurfCurvConstRadInv;
pub use surf_curv_evol_rad_inv::SurfCurvEvolRadInv;
pub use surf_point_const_rad_inv::SurfPointConstRadInv;
pub use surf_point_evol_rad_inv::SurfPointEvolRadInv;
pub use surf_rst_const_rad::SurfRstConstRad;
pub use surf_rst_evol_rad::SurfRstEvolRad;
pub use surf_rst_line_builder::SurfRstLineBuilder;
pub use tools::{BlendTool, HCurve2dTool, HCurveTool};

pub use walking::Walking;

pub use occt_intss::intsurf::transition::{Situation, Transition, TypeTrans};

/// An error of another crate as the error of this layer.
pub(crate) fn ext<E: std::fmt::Display>(e: E) -> occt_blend::Error {
    occt_blend::Error::Other(e.to_string())
}
