// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepLib (TKTopAlgo/BRepLib/BRepLib.cxx): SameParameter, SameRange, BuildCurve(s)3d, UpdateEdgeTol(erance),
//! EncodeRegularity, OrientClosedSolid, ExtendFace. CheckSameRange is occt-brepbuilder's.

pub mod curves;
pub mod extend_face;
pub mod make_face;
pub mod pcurve_on_plane;
pub mod regularity;
pub mod same_parameter;
pub mod valid_range;

pub use curves::{build_curve3d, build_curves3d, same_range, update_edge_tol, update_edge_tolerance};
pub use extend_face::extend_face;
pub use make_face::{make_face, make_face_bounds};
pub use occt_brepbuilder::brep_lib::check_same_range;
pub use pcurve_on_plane::{build_pcurve_for_edge_on_plane, missing_pcurve_on_plane};
pub use valid_range::{find_valid_range, find_valid_range_of_edge};
pub use same_parameter::{same_parameter_edge, same_parameter_edge_ext, same_parameter_shape};
pub use regularity::{continuity_of_faces, encode_regularity, encode_regularity_edge, encode_regularity_list, orient_closed_solid};
