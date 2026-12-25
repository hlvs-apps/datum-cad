// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `ModelingAlgorithms/TKOffset/{BRepOffset, BRepOffsetAPI, Draft}`: offset of shells and solids, thick solids, drafted
//! faces, the middle path of a pipe, and the offset of planar wires. `BRepAlgo_*` is in the crate `occt-brepalgo`.
//!
//! One file per C++ file. Static functions of a `.cxx` are `pub` in its file, so that a test can call them.
//!
//! # How C++ is mapped, here and in `occt-brepalgo`
//!
//! **Names.** `BRepOffset_MakeOffset` is `MakeOffset`, `BuildFaceComp` is `build_face_comp`, the member `myFaceComp` is
//! the field `face_comp`. Of two overloads one gets a longer name; the comment of each function names its C++ function.
//! Default arguments are written out by the caller.
//!
//! **Handles.**
//! - Geometry: `HCurve`, `HCurve2d`, `HSurface` (an `Arc` that nobody changes). `Option<_>` where C++ stores or tests a
//!   null handle. C++ that changes the object behind a handle (`Translate`, `Transform`, `SetPole`) makes a new one
//! here:
//!   such a function takes `&mut HCurve2d`.
//! - `occ::handle<BRepAlgo_AsDes>`: `HAsDes`, an `Rc`. Several objects write into the same AsDes, so its methods take
//!   `&self` and return copies of lists. `AsDes::new()` is `new BRepAlgo_AsDes()`.
//! - `occ::handle<IntTools_Context>`: `&mut Context`; a class that makes one owns it.
//! - `BRepAlgo_Image`, `BRepOffset_Analyse`, `BRepOffset_Offset` are values, passed as `&` or `&mut` like in C++.
//! - `BOPDS_PDS`: `&DS`. A `BOPAlgo_MakerVolume` given as `BOPAlgo_Builder&` is its member `builder`.
//!
//! **Shapes** are handles themselves: `clone` shares the TShape. The null shape is `default()`. A `TopoDS_Edge&` that a
//! function only changes through its TShape (by `BRep_Builder`) is `&Edge`; `&mut Edge` means the variable itself
//! changes (another TShape, orientation or location).
//!
//! **Lists and maps.** `NCollection_List` and `NCollection_Sequence` are `Vec`; a list to fill is `&mut Vec<Shape>` and
//! is appended to, and emptied first only where C++ does so. `NCollection_Map` is `MapOfShape`,
//! `NCollection_IndexedMap`
//! `IndexedMapOfShape` (1-based), `NCollection_IndexedDataMap` `IndexedDataMapOfShape<V>`, `NCollection_DataMap`
//! `DataMapOfShape<V>`, all of `occt-topo`, with `Shape::is_same` as the equality. All iterate in the order of
//! insertion. `NCollection_Map<TopoDS_Shape>` without `TopTools_ShapeMapHasher` tells orientations apart: that one is a
//! `HashSet<OrientedShapeKey>`. `BOPAlgo_Builder::Images()` and `Origins()` are `HashMap<ShapeKey, _>`; `ImagesOf`
//! reads
//! both kinds.
//!
//! **Results.** Every function that can throw or is not ported returns `Result`.
//! - A C++ exception, also `Standard_NoSuchObject` of a map, is `Err`. `Err(NotImplemented(name))` names the C++
//!   function that is not ported.
//! - An argument that only carries a result out is returned: after the C++ return value, in the order of the arguments.
//!   Where it means nothing when C++ returns false, the function returns `Option`. An argument that is read and written
//!   stays `&mut`.
//! - A failure that C++ stores in a member (`myError`, `myDone`, `myStatus`) is stored in the field, and the function
//!   returns `Ok`: the caller asks `error()`, `is_done()`, `status()` as in C++.
//! - `const T&` of a member is `&T`, a returned pointer `Option<&T>`.
//!
//! **Left out:** `Message_ProgressRange` and with it `BRepOffset_UserBreak` and `analyzeProgress`; `Build()` of the API
//! classes where it is empty; output for debugging (`OCCT_DEBUG`, `OFFSET_DEBUG`, `DRAW`).
//!
//! Licensed under LGPL-2.1-only WITH OCCT-exception-1.0.

#![allow(
    clippy::too_many_arguments,
    clippy::needless_range_loop,
    clippy::collapsible_else_if,
    clippy::collapsible_if,
    clippy::type_complexity,
    clippy::many_single_char_names,
    clippy::mutable_key_type
)]

pub mod analyse;
pub mod api;
pub mod brep_offset;
pub mod chfi3d;
pub mod draft;
pub mod enums;
pub mod error;
pub mod gce;
pub mod inter2d;
pub mod inter3d;
pub mod interval;
pub mod make_loops;
pub mod make_offset;
pub mod make_offset_1;
pub mod make_simple_offset;
pub mod offset;
// The offset of planar wires is being ported on its own; parts of this file have no caller until then.
#[allow(dead_code)]
pub(crate) mod offset2d;
pub mod shape_maps;
pub mod simple_offset;
pub mod tool;

pub use analyse::Analyse;
pub use api::{
    DraftAngle, FindContigousEdges, MakeDraft, MakeOffsetShape, MakeThickSolid, MakeWireOffset, MiddlePath,
    NormalProjection,
};
pub use draft::{DraftErrorStatus, DraftModification};
pub use enums::{JoinType, OffsetAlgoKind, OffsetMode, OffsetStatus, TypeOfConcavity};
pub use error::{Error, OffsetError, Result, SimpleOffsetStatus};
pub use inter3d::Inter3d;
pub use interval::{Interval, ListOfInterval};
pub use make_loops::MakeLoops;
pub use make_offset::MakeOffset;
pub use make_offset_1::BuildOffsetFaces;
pub use make_simple_offset::MakeSimpleOffset;
pub use occt_brepalgo::{AsDes, HAsDes, Image};
pub use offset::Offset;
pub use shape_maps::{
    DataMapOfShapeIndexedMapOfShape, DataMapOfShapeListOfInterval, DataMapOfShapeListOfShape, DataMapOfShapeMapOfShape,
    DataMapOfShapeOffset, DataMapOfShapeReal, DataMapOfShapeShape, ImagesOf,
};
pub use simple_offset::SimpleOffset;
