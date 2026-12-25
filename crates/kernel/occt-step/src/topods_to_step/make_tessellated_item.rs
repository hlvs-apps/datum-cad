// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `TopoDSToStep_MakeTessellatedItem`.
//!
//! The triangulations are those in `fp.meshes`.
#![allow(unused_variables, dead_code)] // Until the functions are ported.

use super::Tool;
use crate::entities::step_visual as sv;
use crate::entities::Ref;
use crate::entities::{Grid, Text};
use crate::error::{Result, StepError};
use crate::step_data::{StepFactors, StepModel};
use crate::transfer::FinderProcess;
use occt_mesh::Triangulation;
use occt_topo::{Face, Shell};

/// `TopoDSToStep_MakeTessellatedItem::Init(TopoDS_Face)`.
pub fn make_tessellated_face(
    model: &mut StepModel,
    face: &Face,
    tool: &mut Tool,
    fp: &mut FinderProcess,
    prefer_surface_set: bool,
    factors: &StepFactors,
) -> Result<Option<Ref<sv::TessellatedItem>>> {
    Err(StepError::NotImplemented("TopoDSToStep_MakeTessellatedItem::Init(TopoDS_Face)"))
}

/// `TopoDSToStep_MakeTessellatedItem::Init(TopoDS_Shell)`.
pub fn make_tessellated_shell(
    model: &mut StepModel,
    shell: &Shell,
    tool: &mut Tool,
    fp: &mut FinderProcess,
    factors: &StepFactors,
) -> Result<Option<Ref<sv::TessellatedItem>>> {
    Err(StepError::NotImplemented("TopoDSToStep_MakeTessellatedItem::Init(TopoDS_Shell)"))
}

/// The nodes, normals, their numbers and the triangles.
/// `TopoDSToStep_MakeTessellatedItem.cxx InitTriangulation`.
fn init_triangulation(
    model: &mut StepModel,
    mesh: &Triangulation,
    name: &Text,
    factors: &StepFactors,
) -> Result<(Ref<sv::CoordinatesList>, Grid<f64>, Vec<i32>, Grid<i32>)> {
    Err(StepError::NotImplemented("TopoDSToStep_MakeTessellatedItem.cxx InitTriangulation"))
}
