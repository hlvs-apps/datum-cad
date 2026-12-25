// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of OCCT 8.0.2 topology (TKBRep, TopLoc from TKMath, TopAbs from TKG3d).
//!
//! See docs/occt-topo.md for the design (shared `Arc` TShapes with OCCT's identity semantics) and the measured
//! agreement with OCCT.

pub mod bin_tools;
pub mod brep;
pub mod brep_tools;
pub mod error;
pub mod exact;
pub mod nc_map;
mod shape_set;
pub mod poly;
pub mod top_abs;
pub mod top_exp;
pub mod top_loc;
pub mod top_tools;
pub mod topods;

pub use error::{Error, Result};
pub use nc_map::{IntMap, IntSet, NcKey, NcMap, NcSet};
pub use shape_set::{LocationSet, ShapeSet};
pub use top_abs::{Orientation, ShapeEnum, State};
pub use top_exp::Explorer;
pub use top_loc::{Datum3D, Location};
pub use top_tools::{
    DataMapOfShape, IndexedDataMapOfShape, IndexedDataMapOfShapeListOfShape, IndexedMapOfShape, MapOfShape,
};
pub use topods::{Builder, CompSolid, Compound, Edge, Face, Shape, Shell, Solid, TShape, Vertex, Wire};
