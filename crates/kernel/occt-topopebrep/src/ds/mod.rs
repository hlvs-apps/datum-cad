// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS`: the data structure that holds the new geometry of an operation and how it meets the old shapes, and
//! the tools that reduce it.
//!
//! One file for each C++ file. Needed for `HBuilder::Perform(HDS)`, `MergeSolid` and what `ChFi3d` calls itself (from
//! the relocations of the compiled C++, virtual calls followed): the files below. Dead for `ChFi3d`: `Association`,
//! `Check`, `Dumper`, `Edge3dInterferenceTool`, `EdgeInterferenceTool`, `FilterCurveInterferences`,
//! `FilterEdgeInterferences`, `GapFiller`, `GapTool`, `Marker`, `ProcessEdgeInterferences`, `TOOL`, `repvg`, `samdom`.
//! `Explorer`, `PointExplorer`, `SurfaceExplorer`, `FaceEdgeInterference` and `ShapeWithState` are ported although
//! nothing reaches them.
//!
//! In fillets and chamfers of some hundred bodies only these of the tools ran: `BuildTool`, `FIR`, `Filter`,
//! `FilterFaceInterferences`, `ProcessFaceInterferences`, `ProcessInterferencesTool`, `Reducer`, `EXPORT`
//! (`FDS_copy`, `FDS_assign`).

pub mod build_tool;
pub mod config;
pub mod connex;
pub mod curve;
pub mod curve_data;
pub mod curve_explorer;
pub mod curve_iterator;
pub mod curve_point_interference;
pub mod data_structure;
pub mod edge_vertex_interference;
pub mod eir;
pub mod explorer;
pub mod export;
pub mod face_edge_interference;
pub mod face_interference_tool;
pub mod filter;
pub mod filter_face_interferences;
pub mod fir;
pub mod funk;
pub mod geometry_data;
pub mod h_data_structure;
pub mod interference;
pub mod interference_iterator;
pub mod interference_tool;
pub mod kind;
pub mod list_of_shape_on1_state;
pub mod point;
pub mod point_data;
pub mod point_explorer;
pub mod point_iterator;
pub mod process_face_interferences;
pub mod process_interferences_tool;
pub mod redu;
pub mod reducer;
pub mod shape_data;
pub mod shape_shape_interference;
pub mod shape_with_state;
pub mod solid_surface_interference;
pub mod surface;
pub mod surface_curve_interference;
pub mod surface_data;
pub mod surface_explorer;
pub mod surface_iterator;
pub mod tki;
pub mod top_ope_brep_ds;
pub mod transition;

pub use build_tool::{fun_get_uv, fun_make_uiso_line_on_sphe, fun_uiso_line_on_sphe, set_the_pcurve, BuildTool};
pub use config::Config;
pub use connex::{fdscnx_edge_connexity_same_shape, fdscnx_edge_connexity_shape_index, fdscnx_has_connex_face};
pub use curve::Curve;
pub use curve_data::CurveData;
pub use curve_explorer::CurveExplorer;
pub use curve_iterator::CurveIterator;
pub use curve_point_interference::CurvePointInterference;
pub use data_structure::{DataStructure, IndexedDataMapOfShapeWithState};
pub use edge_vertex_interference::EdgeVertexInterference;
pub use explorer::Explorer;
pub use export::{
    fds_assign, fds_config3d, fds_copy, fds_data, fds_has_same_domain2d, fds_has_same_domain3d, fds_idata,
    fds_parameter, fds_tdata, fun_ds_getoov, fun_ds_getoov_in_hds, fun_ds_has_i2d,
};
pub use face_edge_interference::FaceEdgeInterference;
pub use face_interference_tool::{fun_compute_geom_data, fun_compute_normal, fun_parameters, FaceInterferenceTool};
pub use filter::Filter;
pub use fir::{
    fun_find_pon_f, fun_gmap_s, fun_is_pon_f, fun_reduce_edg_egeometry, fun_reduce_edg_egeometry1, fun_stateedgeface,
    Fir,
};
pub use funk::fun_unk_fstasta;
pub use geometry_data::GeometryData;
pub use h_data_structure::{fun_ds_sort_on_parameter, fun_hds_faces_interfer, HDataStructure};
pub use interference::{HInterference, Interference, InterferenceClass, ListOfInterference};
pub use interference_iterator::InterferenceIterator;
pub use interference_tool::{make_edge_interference, make_edge_vertex_interference};
pub use kind::Kind;
pub use list_of_shape_on1_state::{DataMapOfShapeListOfShapeOn1State, ListOfShapeOn1State};
pub use point::Point;
pub use point_data::PointData;
pub use point_explorer::PointExplorer;
pub use point_iterator::PointIterator;
pub use process_face_interferences::{fun_mk_ton_f, fun_resolve_funknown};
pub use process_interferences_tool::{
    fun_reducedoublons, fun_select_g_kinterference, fun_select_s_kinterference, fun_select_traor_iinterference,
    fun_select_trash_ainterference, fun_select_traun_kinterference, fun_transition_indexequal,
    fun_transition_shapeequal, fun_transition_stateequal, fun_unkeep_unknown, make_epv_interference,
};
pub use redu::{fun_ds_get_tr, fun_scanloi};
pub use reducer::Reducer;
pub use shape_data::ShapeData;
pub use shape_shape_interference::ShapeShapeInterference;
pub use shape_with_state::ShapeWithState;
pub use solid_surface_interference::SolidSurfaceInterference;
pub use surface::Surface;
pub use surface_curve_interference::SurfaceCurveInterference;
pub use surface_data::SurfaceData;
pub use surface_explorer::SurfaceExplorer;
pub use surface_iterator::SurfaceIterator;
pub use tki::Tki;
pub use top_ope_brep_ds::{
    is_geometry, is_topology, kind_to_shape, shape_to_kind, sprint_config, sprint_kind, sprint_kind_index,
    sprint_orientation, sprint_shape_enum, sprint_shape_enum_index, sprint_state,
};
pub use transition::Transition;
