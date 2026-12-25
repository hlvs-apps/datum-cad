// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Reads and writes STEP files (ISO 10303-21 with the schemas AP203, AP214 and AP242): the toolkit `TKDESTEP` of OCCT, and
//! what it needs of `TKXSBase`.
//!
//! From the text to shapes and back, each step in the module that is called like the package of OCCT:
//!
//! | reading | writing |
//! |---|---|
//! | [`step_file`]: words, records | [`step_caf_control`]: names, colours, assemblies |
//! | [`step_data`]: the model and its [`entities`] | [`step_control`]: products, roots |
//! | [`step_to_geom`]: points, curves, surfaces | [`step_construct`]: parts, links, units, styles |
//! | [`step_to_topods`]: vertices, edges, faces, solids | [`topods_to_step`]: solids, faces, edges, vertices |
//! | [`step_control`]: products, assemblies, healing | [`geom_to_step`]: points, curves, surfaces |
//! | [`step_caf_control`]: names, colours, layers | [`step_tidy`], [`step_data`]: duplicates, the text |
//!
//! # How the C++ is mapped
//!
//! - **Entities.** The model owns them ([`step_data::StepModel`]). `occ::handle<StepGeom_Plane>` is
//!   `Handle<step_geom::Plane>`, an `Option<Ref<_>>`: a number that costs nothing to copy. `Ref` stands where the C++ may not
//!   get a null handle. `new StepGeom_Plane` with `Init` is `model.make(step_geom::Plane { .. })`, `plane->Position()` is
//!   `model[plane].position`, `plane->SetPosition(p)` is `model[plane].position = p`. `==` on handles asks whether they
//!   lead to the same entity, as in C++.
//! - **Bases.** `plane.into()` is the handle to a base class, `model.cast::<Plane>(x)` is `occ::down_cast`,
//!   `model.is_kind(x, Plane::CLASS)` is `IsKind`. A select type holds a `Handle<Any>`; `select.Plane()` is
//!   `model.cast::<Plane>(select)`, `SetValue(x)` is `x.into()`.
//! - **Who gets the model.** A function that reads entities takes `&StepModel`, one that makes some `&mut StepModel`. It is
//!   always the first parameter. A model that is only needed to look at entities is never locked or shared.
//! - **Handles to geometry and shapes** are those of the other crates: `HCurve`, `HSurface`, `HCurve2d` where several share
//!   them, the plain type where somebody new gets it, `Shape` for topology. They are never changed once they are shared.
//! - **Out parameters** are part of what comes back: `bool f(in, T& out)` is `Result<Option<T>>`, `int f(in, T& out)` is
//!   `Result<(i32, T)>`. Parameters that go in and come out are `&mut`.
//! - **Classes that do one thing in their constructor or `Init`** (`GeomToStep_*`, `StepToTopoDS_Translate*`,
//!   `TopoDSToStep_Make*`) are functions. `IsDone() == false` is `Ok(None)`, or `Ok(Err(_))` where the error says more.
//! - **Status flags and exceptions.** `Err` is what the C++ throws, a null handle that it would follow, and
//!   [`StepError::NotImplemented`]. A shape that cannot be translated is no `Err`: it is `None`, with a message in the
//!   process, and the rest of the file is still read.
//! - **`Transfer_TransientProcess` and `Transfer_FinderProcess`** ([`transfer`]) are `&mut` parameters. `TP->Graph()` is
//!   `tp.graph`, `TP->Model()` the parameter `model`. Triangulations lie in `tp.meshes` and `fp.meshes`, since the faces of
//!   this kernel have no place for them.
//! - **The session** (`XSControl_WorkSession` with its controller, reader and writer) is [`step_control::WorkSession`]: the
//!   model and the two processes. Classes with a `STEPConstruct_Tool` as base take it as a parameter.
//! - **`Interface_Static`** is [`destep::Parameters`] in the model. Nothing is global.
//! - **Progress and traces** (`Message_ProgressRange`, `Message_Messenger`) are left out.
//! - **`Quantity_Color`, XCAF documents** are [`step_caf_control::Color`] and [`step_caf_control::Document`].

pub mod api_header_section;
pub mod destep;
pub mod entities;
pub mod error;
pub mod for_datum;
pub mod geom_to_step;
pub mod interface;
pub mod step_caf_control;
pub mod step_construct;
pub mod step_control;
pub mod step_data;
pub mod step_file;
pub mod step_tidy;
pub mod step_to_geom;
pub mod step_to_topods;
pub mod topods_to_step;
pub mod transfer;

pub use error::{OrNull, Result, StepError};
