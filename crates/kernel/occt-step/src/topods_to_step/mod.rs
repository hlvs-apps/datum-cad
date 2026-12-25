// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `TopoDSToStep`: shapes as the topology of a file.
//!
//! A class with `Init` or constructors, `IsDone`, `Value` and `Error` is one function for each kind of shape it takes. The
//! triangulations are those on the faces.
//!
//! What C++ writes as `FP->AddWarning(new TransferBRep_ShapeMapper(shape), ..)` goes into `fp`, too. A shape that has a
//! message before its first result counts as one without a result, which decides what happens if it is written twice.

pub mod builder;
pub mod faceted_tool;
pub mod make_brep_with_voids;
pub mod make_faceted_brep;
pub mod make_faceted_brep_and_brep_with_voids;
pub mod make_geometric_curve_set;
pub mod make_manifold_solid_brep;
pub mod make_shell_based_surface_model;
pub mod make_step_edge;
pub mod make_step_face;
pub mod make_step_vertex;
pub mod make_step_wire;
pub mod make_tessellated_item;
mod tool;
pub mod wireframe_builder;

use crate::entities::step_repr::RepresentationItem;
use crate::entities::step_shape::{ClosedShell, ConnectedFaceSet, ManifoldSolidBrep, OpenShell, TopologicalRepresentationItem};
use crate::entities::step_visual::{TessellatedItem, TessellatedShell, TessellatedSolid};
use crate::entities::{text, Any, Handle, Ref};
use crate::error::Result;
use crate::geom_to_step::item;
use crate::step_data::StepModel;
use crate::transfer::{Binder, FinderProcess};
use occt_geom::geom2d::HCurve2d;
use occt_topo::{brep, Edge, Face, Shape};

pub use tool::Tool;

/// `TopoDSToStep_BuilderError`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BuilderError {
    NoFaceMapped,
    Other,
}

/// `TopoDSToStep_MakeFaceError`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MakeFaceError {
    InfiniteFace,
    NonManifoldFace,
    NoWireMapped,
    Other,
}

/// `TopoDSToStep_MakeWireError`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MakeWireError {
    NonManifoldWire,
    Other,
}

/// `TopoDSToStep_MakeEdgeError`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MakeEdgeError {
    NonManifoldEdge,
    Other,
}

/// `TopoDSToStep_FacetedError`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FacetedError {
    SurfaceNotPlane,
    PCurveNotLinear,
}

macro_rules! decoded {
    ($(#[$doc:meta])* $error:ident $($value:ident $text:literal)*) => {
        $(#[$doc])*
        impl std::fmt::Display for $error {
            fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
                f.write_str(match self { $(Self::$value => $text,)* })
            }
        }
    };
}
decoded!(/// `TopoDSToStep::DecodeBuilderError`.
    BuilderError NoFaceMapped "None of the Shell Faces has been mapped" Other "Other Error in Builder");
decoded!(/// `TopoDSToStep::DecodeFaceError`.
    MakeFaceError
    InfiniteFace "The Face has no Outer Wire"
    NonManifoldFace "The Face is Internal or External"
    NoWireMapped "None of the Face Wires has been mapped"
    Other "Other Error in Make STEP face");
decoded!(/// `TopoDSToStep::DecodeWireError`.
    MakeWireError NonManifoldWire "The Wire is Internal or External" Other "Other Error in Make STEP wire");
decoded!(/// `TopoDSToStep::DecodeEdgeError`.
    MakeEdgeError NonManifoldEdge "The Edge is Internal or External" Other "Other Error in Make STEP Edge");

/// `TopoDSToStep::AddResult`: notes an entity that a shape became, beside those that are there.
pub fn add_result(fp: &mut FinderProcess, shape: &Shape, entity: impl Into<Ref<Any>>) -> Result<()> {
    let result = Binder::transient(entity.into());
    if fp.find(shape).is_none() {
        return fp.process.bind(shape, result);
    }
    fp.process.find_else_bind(shape).add_result(result);
    Ok(())
}

/// `AddResult` for all shapes of a tool.
pub fn add_results(fp: &mut FinderProcess, tool: &Tool) -> Result<()> {
    tool.shapes().try_for_each(|(shape, entity)| add_result(fp, shape, entity))
}

/// `BRep_Tool::CurveOnSurface`: the curve of an edge on a face and its range. On a plane the edge may have none of its own;
/// then it is projected, and approximated where that gives no line, conic or spline.
fn curve_on_surface(e: &Edge, f: &Face) -> Result<(Option<HCurve2d>, f64, f64)> {
    if let (Some(curve), first, last, true) = brep::tool::curve_on_surface(e, f) {
        return Ok((Some(curve), first, last));
    }
    let (Some(surface), place) = brep::tool::surface(f) else { return Ok((None, 0., 0.)) };
    Ok(occt_projapprox::brep_tool::curve_on_plane(e, &surface, &place)?)
}

fn topological_item() -> TopologicalRepresentationItem {
    TopologicalRepresentationItem { base: RepresentationItem::new(text("")) }
}

/// The shell that a solid is made of. An open one is taken for closed, since the flag is often wrong.
fn closed_shell(model: &mut StepModel, shell: Handle<TopologicalRepresentationItem>) -> Handle<ClosedShell> {
    if let Some(open) = model.cast::<OpenShell>(shell) {
        let base: ConnectedFaceSet = model[open].base.clone();
        return Some(model.make(ClosedShell { base }));
    }
    model.cast(shell)
}

/// The faces of tessellated shells as one solid.
fn tessellated_solid(model: &mut StepModel, shells: &[Ref<TessellatedItem>], brep: Handle<ManifoldSolidBrep>) -> Ref<TessellatedItem> {
    let items = shells.iter().filter_map(|&s| model.get::<TessellatedShell>(s)).flat_map(|s| s.items.iter().copied()).collect();
    model.make(TessellatedSolid { base: TessellatedItem { base: item() }, items, geometric_link: brep }).into()
}
