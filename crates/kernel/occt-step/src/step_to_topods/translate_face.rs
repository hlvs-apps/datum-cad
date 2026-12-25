// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `StepToTopoDS_TranslateFace`.
//!
//! A triangulation goes to `tp.meshes`, where OCCT puts it on the face.
#![allow(unused_variables, dead_code)] // Until the functions are ported.

use super::{NmTool, Tool};
use crate::entities::step_geom as sg;
use crate::entities::step_shape as ss;
use crate::entities::step_visual as sv;
use crate::entities::Ref;
use crate::entities::{Any, Grid};
use crate::error::{Result, StepError};
use crate::step_data::{StepFactors, StepModel};
use crate::transfer::TransientProcess;
use occt_mesh::Triangulation;
use occt_topo::Shape;

/// `StepToTopoDS_TranslateFace::Init(StepShape_FaceSurface)`.
pub fn translate_face_surface(
    model: &StepModel,
    face: Ref<ss::FaceSurface>,
    tool: &mut Tool,
    nm_tool: &mut NmTool,
    tp: &mut TransientProcess,
    preci: f64,
    max_tol: f64,
    factors: &StepFactors,
) -> Result<Option<Shape>> {
    Err(StepError::NotImplemented("StepToTopoDS_TranslateFace::Init(StepShape_FaceSurface)"))
}

/// With the face: whether it has a surface that could be read (`theHasGeom`).
/// `StepToTopoDS_TranslateFace::Init(StepVisual_TessellatedFace)`.
pub fn translate_tessellated_face(
    model: &StepModel,
    face: Ref<sv::TessellatedFace>,
    tool: &mut Tool,
    nm_tool: &mut NmTool,
    only_without_brep: bool,
    tp: &mut TransientProcess,
    preci: f64,
    max_tol: f64,
    factors: &StepFactors,
) -> Result<(Option<Shape>, bool)> {
    Err(StepError::NotImplemented("StepToTopoDS_TranslateFace::Init(StepVisual_TessellatedFace)"))
}

/// `StepToTopoDS_TranslateFace::Init(StepVisual_TessellatedSurfaceSet)`.
pub fn translate_tessellated_surface_set(
    model: &StepModel,
    set: Ref<sv::TessellatedSurfaceSet>,
    tool: &mut Tool,
    nm_tool: &mut NmTool,
    tp: &mut TransientProcess,
    factors: &StepFactors,
) -> Result<Option<Shape>> {
    Err(StepError::NotImplemented("StepToTopoDS_TranslateFace::Init(StepVisual_TessellatedSurfaceSet)"))
}

/// `StepToTopoDS_TranslateFace::createMesh`.
fn create_mesh(model: &StepModel, item: Ref<sv::TessellatedItem>, factors: &StepFactors) -> Result<Option<Triangulation>> {
    Err(StepError::NotImplemented("StepToTopoDS_TranslateFace::createMesh"))
}

/// What the classes of triangulated faces and surface sets have in common. `strips` and `fans` are only in the complex ones.
struct FaceElements<'a> {
    nodes: &'a [[f64; 3]],
    normals: &'a Grid<f64>,
    pn_indices: &'a [i32],
    triangles: Option<&'a Grid<i32>>,
    strips: &'a [Vec<i32>],
    fans: &'a [Vec<i32>],
}

/// `StepToTopoDS_TranslateFace.cxx GetSimpleFaceElements, GetComplexFaceElements`.
fn get_face_elements<'a>(model: &'a StepModel, item: Ref<Any>) -> Result<Option<FaceElements<'a>>> {
    Err(StepError::NotImplemented("StepToTopoDS_TranslateFace.cxx GetSimpleFaceElements, GetComplexFaceElements"))
}

/// `StepToTopoDS_TranslateFace.cxx SetNodes`.
fn set_nodes(mesh: &mut Triangulation, nodes: &[[f64; 3]], pn_indices: &[i32], length_factor: f64) -> Result<()> {
    Err(StepError::NotImplemented("StepToTopoDS_TranslateFace.cxx SetNodes"))
}

/// `StepToTopoDS_TranslateFace.cxx SetNormals`.
fn set_normals(mesh: &mut Triangulation, normals: &Grid<f64>, nb_nodes: usize) -> Result<()> {
    Err(StepError::NotImplemented("StepToTopoDS_TranslateFace.cxx SetNormals"))
}

/// `StepToTopoDS_TranslateFace.cxx SetTriangles`.
fn set_triangles(mesh: &mut Triangulation, elements: &FaceElements) -> Result<()> {
    Err(StepError::NotImplemented("StepToTopoDS_TranslateFace.cxx SetTriangles"))
}

/// `StepToTopoDS_TranslateFace.cxx isReversed`.
fn is_reversed(model: &StepModel, surface: Ref<sg::Surface>) -> Result<bool> {
    Err(StepError::NotImplemented("StepToTopoDS_TranslateFace.cxx isReversed"))
}
