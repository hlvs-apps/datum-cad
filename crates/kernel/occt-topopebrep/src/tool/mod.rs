// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepTool`: the tools that `ds` and `build` reach, one file for each C++ file.
//!
//! Dead for `ChFi3d`: `AncestorsTool`, `BoxSort`, `CLASSI`, `FuseEdges`, `KRO`, `PURGE`, `PurgeInternalEdges`, `REGUS`,
//! `REGUW`, `RegularizeS`, `RegularizeW`, `STATE`, `connexity`, `face`, `faulty`, `makeTransition`, `matter`,
//! `mkTondgE`, `trace`. `TopOpeBRepTool_2d.cxx` is `curves_2d.rs`, `TopOpeBRepTool_TOOL.cxx` is `tool_functions.rs`.

pub mod c2df;
pub mod corriso;
pub mod curve_tool;
pub mod curves_2d;
pub mod geom_tool;
pub mod geometry;
pub mod h_box_tool;
pub mod out_curve_type;
pub mod project;
pub mod sc;
pub mod shape_classifier;
pub mod shape_explorer;
pub mod shape_tool;
pub mod solid_classifier;
pub mod tol;
pub mod tool_functions;
pub mod topology;

pub use c2df::C2DF;
pub use corriso::Corriso;
pub use curve_tool::{make_bspline1_from_pnt, make_bspline1_from_pnt2d, make_pcurve, CurveTool};
pub use curves_2d::{
    fc2d_add_new_curve_on_surface, fc2d_curve_on_surface, fc2d_curve_on_surface_beside, fc2d_editable_curve_on_surface,
    fc2d_has_c3d, fc2d_has_curve_on_surface, fc2d_has_new_curve_on_surface, fc2d_has_new_curve_on_surface_of,
    fc2d_has_old_curve_on_surface, fc2d_has_old_curve_on_surface_of, fc2d_make_curve_on_surface, fc2d_prepare,
};
pub use geom_tool::GeomTool;
pub use geometry::{basis_curve2d, fun_tool_closed, fun_tool_ng_s};
pub use h_box_tool::HBoxTool;
pub use out_curve_type::OutCurveType;
pub use project::{
    fun_tool_bounds, fun_tool_getindex, fun_tool_proj_pon_bounded_f, fun_tool_proj_pon_c, fun_tool_proj_pon_c_in_range,
    fun_tool_proj_pon_e, fun_tool_proj_pon_e_with_tol, fun_tool_proj_pon_f, fun_tool_proj_pon_s,
};
pub use sc::{fsc_get_psc, fsc_get_psc_of, fsc_state_pon_face};
pub use shape_classifier::ShapeClassifier;
pub use shape_explorer::ShapeExplorer;
pub use shape_tool::{
    adjust_on_periodic, basis_curve, basis_curve_of_edge, basis_surface, basis_surface_of_face, curves_same_oriented,
    edge_data, edge_data_of_edge, edges_same_oriented, faces_same_oriented, pnt, resolution3d, resolution3d_of_face,
    resolution3d_u, resolution3d_v, shapes_same_oriented, surfaces_same_oriented, tolerance,
};
pub use solid_classifier::SolidClassifier;
pub use tol::{ftol_face_tolerances, ftol_face_tolerances3d};
pub use tool_functions::{
    closed_e, closed_s, is_closing_e, min_duv, nggeom_f, nt, oriin_sor, par_e, split_e, tg_inside, tggeom_e,
    tggeom_e_on_curve, trsl_uv_modif_e, uviso, vertices, CLOSING, EXTERNAL, FORWARD, INTERNAL, REVERSED,
};
pub use topology::{
    fun_ds_copy_edge, fun_ds_parameter, fun_tool_closed_s, fun_tool_closed_s_periods, fun_tool_curves_so,
    fun_tool_curves_so_at, fun_tool_curves_so_near, fun_tool_e_shared, fun_tool_find_pin_bac, fun_tool_find_pin_e,
    fun_tool_findpar_in_bac, fun_tool_maxtol, fun_tool_maxtol_of_type, fun_tool_nggeom_f, fun_tool_nggeom_f_at_edge,
    fun_tool_nggeom_f_at_edge_with_tol, fun_tool_orient_e_in_f, fun_tool_orient_e_in_f_forward, fun_tool_orient_vin_e,
    fun_tool_par_e, fun_tool_par_e_with_tol, fun_tool_par_f, fun_tool_par_f_with_tol, fun_tool_par_von_e,
    fun_tool_paron_ef, fun_tool_paron_ef_with_tol, fun_tool_pcurveon_f, fun_tool_plane, fun_tool_value_on_edge,
    fun_tool_value_on_face,
};
