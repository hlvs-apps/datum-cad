// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! occt-classify: a port of OCCT 8.0.2 point classification.
//!
//! - 2D point in face: BRepClass_FaceClassifier, BRepClass_FClassifier, BRepClass_FaceExplorer, BRepClass_Edge,
//!   BRepClass_Intersector, BRepClass_FClass2dOfFClassifier (TopClass_FaceClassifier.pxx,
//!   TopClass_Classifier2d.pxx), TopTrans_CurveTransition.
//! - BRepTopAdaptor_FClass2d (polygon classifier, CSLib_Class2d).
//! - 3D point in solid: BRepClass3d_SolidClassifier, SClassifier, SolidExplorer, Intersector3d,
//!   SolidPassiveClassifier, IntCurvesFace_Intersector.

pub mod brep_class;
pub mod brep_class3d;
pub mod curves_face;
pub mod error;
pub mod fclass2d;
pub mod inter;
pub mod lprop;
pub mod pieces;
pub mod top_trans;
mod util;

pub use error::{Error, Result};
