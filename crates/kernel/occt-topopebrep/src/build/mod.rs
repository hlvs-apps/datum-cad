// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepBuild`: splits the old shapes at the new geometry and puts the parts together.
//!
//! One file for each C++ file; a file of the C++ that adds functions to `TopOpeBRepBuild_Builder` adds an `impl Builder`
//! here. `ChFi3d` calls `HBuilder::Perform(HDS)` (not the one with two shapes), `MergeSolid`, `IsSplit`, `Splits`,
//! `Merged`, `NewFaces` and `NewEdges`. They reach the files below, and of `Grid`, `GridEE`, `GridFF`, `GridSS`, `GTool`,
//! `KPart`, `Section` and `makeedges` a few functions. Dead for `ChFi3d`, because only `Perform(HDS, S1, S2)`,
//! `MergeKPart` and `MergeShapes` of two bodies lead there: `BuilderON`, `BuilderON2d`, `Builder1_1`, `Builder1_2`,
//! `CorrectFace2d`, `End`, `FREGU`, `FuseFace`, `GIter`, `KPart`, `SREGU`, `ShellToSolid`, `Tools`, `Tools_1`,
//! `Tools2d`, `VertexInfo`, `fctwes`, `ffsfs`, `ffwesk`, `keep`, `kpkole`, `makefaces`, `makesolids`, `on`,
//! `Griddump`, `trace`.
//!
//! `loops.rs` is `TopOpeBRepBuild_Loop.cxx`.

pub mod area1d_builder;
pub mod area2d_builder;
pub mod area3d_builder;
pub mod area_builder;
pub mod block_builder;
pub mod block_iterator;
pub mod build_edges;
pub mod build_faces;
pub mod build_vertices;
pub mod builder;
pub mod builder1;
pub mod composite_classifier;
pub mod edge_builder;
pub mod face_area_builder;
pub mod face_builder;
pub mod g_tool;
pub mod g_topo;
pub mod grid;
pub mod grid_ee;
pub mod grid_ff;
pub mod grid_ss;
pub mod h_builder;
pub mod loop_classifier;
pub mod loop_enum;
pub mod loop_set;
pub mod loops;
pub mod makeedges;
pub mod merge;
pub mod pave;
pub mod pave_classifier;
pub mod pave_set;
pub mod section;
pub mod shape_list_of_shape;
pub mod shape_set;
pub mod shell_face_classifier;
pub mod shell_face_set;
pub mod solid_area_builder;
pub mod solid_builder;
pub mod wire_edge_classifier;
pub mod wire_edge_set;
pub mod wire_to_face;

pub use area1d_builder::Area1dBuilder;
pub use area2d_builder::Area2dBuilder;
pub use area3d_builder::Area3dBuilder;
pub use area_builder::AreaBuilder;
pub use block_builder::BlockBuilder;
pub use block_iterator::BlockIterator;
pub use builder::{contains, orient, reverse, top_type, Builder};
pub use builder1::Builder1;
pub use composite_classifier::{composite_compare, CompositeClassifier};
pub use edge_builder::EdgeBuilder;
pub use face_area_builder::FaceAreaBuilder;
pub use face_builder::FaceBuilder;
pub use g_tool::{g_com_unsh, g_cut_unsh};
pub use g_topo::GTopo;
pub use grid_ff::top_ope_b_rep_build_fun_aresamegeom;
pub use h_builder::HBuilder;
pub use loop_classifier::LoopClassifier;
pub use loop_enum::LoopEnum;
pub use loop_set::{LoopSet, Loops};
pub use loops::{HLoop, ListOfLoop, Loop};
pub use pave::{HPave, Pave};
pub use pave_classifier::PaveClassifier;
pub use pave_set::PaveSet;
pub use section::fun_find_ein_slos;
pub use shape_list_of_shape::ShapeListOfShape;
pub use shape_set::{ShapeSet, ShapeSetClass};
pub use shell_face_classifier::ShellFaceClassifier;
pub use shell_face_set::ShellFaceSet;
pub use solid_area_builder::SolidAreaBuilder;
pub use solid_builder::SolidBuilder;
pub use wire_edge_classifier::WireEdgeClassifier;
pub use wire_edge_set::WireEdgeSet;
pub use wire_to_face::WireToFace;
