// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `StepToTopoDS_Builder`: solids, shells and sets of geometry.
//!
//! `SetPrecision` and `SetMaxTol` are the parameters `preci` and `max_tol`. What gets no `NmTool` makes one of its own.
#![allow(unused_variables, dead_code)] // Until the functions are ported.

use super::NmTool;
use crate::entities::step_geom as sg;
use crate::entities::step_shape as ss;
use crate::entities::step_visual as sv;
use crate::entities::Ref;
use crate::error::{Result, StepError};
use crate::step_control::ActorRead;
use crate::step_data::{StepFactors, StepModel};
use crate::transfer::TransientProcess;
use occt_topo::Face;
use occt_topo::Shape;

/// `StepToTopoDS_Builder::Init(StepShape_ManifoldSolidBrep)`.
pub fn manifold_solid_brep(
    model: &StepModel,
    solid: Ref<ss::ManifoldSolidBrep>,
    tp: &mut TransientProcess,
    preci: f64,
    max_tol: f64,
    factors: &StepFactors,
) -> Result<Option<Shape>> {
    Err(StepError::NotImplemented("StepToTopoDS_Builder::Init(StepShape_ManifoldSolidBrep)"))
}

/// `StepToTopoDS_Builder::Init(StepShape_BrepWithVoids)`.
pub fn brep_with_voids(
    model: &StepModel,
    solid: Ref<ss::BrepWithVoids>,
    tp: &mut TransientProcess,
    preci: f64,
    max_tol: f64,
    factors: &StepFactors,
) -> Result<Option<Shape>> {
    Err(StepError::NotImplemented("StepToTopoDS_Builder::Init(StepShape_BrepWithVoids)"))
}

/// `StepToTopoDS_Builder::Init(StepShape_FacetedBrep)`.
pub fn faceted_brep(
    model: &StepModel,
    solid: Ref<ss::FacetedBrep>,
    tp: &mut TransientProcess,
    preci: f64,
    max_tol: f64,
    factors: &StepFactors,
) -> Result<Option<Shape>> {
    Err(StepError::NotImplemented("StepToTopoDS_Builder::Init(StepShape_FacetedBrep)"))
}

/// `StepToTopoDS_Builder::Init(StepShape_FacetedBrepAndBrepWithVoids)`.
pub fn faceted_brep_and_brep_with_voids(
    model: &StepModel,
    solid: Ref<ss::FacetedBrepAndBrepWithVoids>,
    tp: &mut TransientProcess,
    preci: f64,
    max_tol: f64,
    factors: &StepFactors,
) -> Result<Option<Shape>> {
    Err(StepError::NotImplemented("StepToTopoDS_Builder::Init(StepShape_FacetedBrepAndBrepWithVoids)"))
}

/// `StepToTopoDS_Builder::Init(StepShape_ShellBasedSurfaceModel)`.
pub fn shell_based_surface_model(
    model: &StepModel,
    shells: Ref<ss::ShellBasedSurfaceModel>,
    tp: &mut TransientProcess,
    nm_tool: &mut NmTool,
    preci: f64,
    max_tol: f64,
    factors: &StepFactors,
) -> Result<Option<Shape>> {
    Err(StepError::NotImplemented("StepToTopoDS_Builder::Init(StepShape_ShellBasedSurfaceModel)"))
}

/// `StepToTopoDS_Builder::Init(StepShape_EdgeBasedWireframeModel)`.
pub fn edge_based_wireframe_model(
    model: &StepModel,
    edges: Ref<ss::EdgeBasedWireframeModel>,
    tp: &mut TransientProcess,
    preci: f64,
    max_tol: f64,
    factors: &StepFactors,
) -> Result<Option<Shape>> {
    Err(StepError::NotImplemented("StepToTopoDS_Builder::Init(StepShape_EdgeBasedWireframeModel)"))
}

/// `StepToTopoDS_Builder::Init(StepShape_FaceBasedSurfaceModel)`.
pub fn face_based_surface_model(
    model: &StepModel,
    faces: Ref<ss::FaceBasedSurfaceModel>,
    tp: &mut TransientProcess,
    preci: f64,
    max_tol: f64,
    factors: &StepFactors,
) -> Result<Option<Shape>> {
    Err(StepError::NotImplemented("StepToTopoDS_Builder::Init(StepShape_FaceBasedSurfaceModel)"))
}

/// `actor` translates the elements that are neither points, curves nor surfaces.
/// `StepToTopoDS_Builder::Init(StepShape_GeometricSet)`.
pub fn geometric_set(
    model: &StepModel,
    elements: &[ss::GeometricSetSelect],
    actor: Option<&mut ActorRead>,
    is_manifold: bool,
    tp: &mut TransientProcess,
    preci: f64,
    max_tol: f64,
    factors: &StepFactors,
) -> Result<Option<Shape>> {
    Err(StepError::NotImplemented("StepToTopoDS_Builder::Init(StepShape_GeometricSet)"))
}

/// With the shape: whether it has surfaces that could be read (`theHasGeom`).
/// `StepToTopoDS_Builder::Init(StepVisual_TessellatedSolid)`.
pub fn tessellated_solid(
    model: &StepModel,
    solid: Ref<sv::TessellatedSolid>,
    only_without_brep: bool,
    tp: &mut TransientProcess,
    preci: f64,
    max_tol: f64,
    factors: &StepFactors,
) -> Result<(Option<Shape>, bool)> {
    Err(StepError::NotImplemented("StepToTopoDS_Builder::Init(StepVisual_TessellatedSolid)"))
}

/// `StepToTopoDS_Builder::Init(StepVisual_TessellatedShell)`.
pub fn tessellated_shell(
    model: &StepModel,
    shell: Ref<sv::TessellatedShell>,
    only_without_brep: bool,
    tp: &mut TransientProcess,
    preci: f64,
    max_tol: f64,
    factors: &StepFactors,
) -> Result<(Option<Shape>, bool)> {
    Err(StepError::NotImplemented("StepToTopoDS_Builder::Init(StepVisual_TessellatedShell)"))
}

/// `StepToTopoDS_Builder::Init(StepVisual_TessellatedFace)`.
pub fn tessellated_face(
    model: &StepModel,
    face: Ref<sv::TessellatedFace>,
    only_without_brep: bool,
    tp: &mut TransientProcess,
    preci: f64,
    max_tol: f64,
    factors: &StepFactors,
) -> Result<(Option<Shape>, bool)> {
    Err(StepError::NotImplemented("StepToTopoDS_Builder::Init(StepVisual_TessellatedFace)"))
}

/// `StepToTopoDS_Builder::Init(StepVisual_TessellatedSurfaceSet)`.
pub fn tessellated_surface_set(
    model: &StepModel,
    set: Ref<sv::TessellatedSurfaceSet>,
    tp: &mut TransientProcess,
    preci: f64,
    max_tol: f64,
    factors: &StepFactors,
) -> Result<(Option<Shape>, bool)> {
    Err(StepError::NotImplemented("StepToTopoDS_Builder::Init(StepVisual_TessellatedSurfaceSet)"))
}

/// Sets the tolerance of the last file read (`Interface_Static "lastpreci"`): the result, instead of a global.
/// `StepToTopoDS_Builder.cxx ResetPreci`.
fn reset_preci(shape: &Shape, max_tol: f64) -> Result<f64> {
    Err(StepError::NotImplemented("StepToTopoDS_Builder.cxx ResetPreci"))
}

/// `StepToTopoDS_Builder.cxx TranslateBoundedSurf`.
fn translate_bounded_surf(
    model: &StepModel,
    surface: Ref<sg::Surface>,
    tol_degen: f64,
    factors: &StepFactors,
) -> Result<Option<Face>> {
    Err(StepError::NotImplemented("StepToTopoDS_Builder.cxx TranslateBoundedSurf"))
}
