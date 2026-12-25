// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `STEPControl_ActorWrite` with `STEPCAFControl_ActorWrite`: translates a shape into a product, or an assembly into a tree
//! of them.
//!
//! `None`: no result. The shapes of a group (`shapeGroup`) are those that share faces and go into one representation.
#![allow(unused_variables, dead_code)] // Until the functions are ported.

use crate::destep::{StepModelType, WriteAssembly};
use crate::entities::step_geom::GeometricRepresentationItem;
use crate::entities::step_shape::{GeometricSetSelect, NonManifoldSurfaceShapeRepresentation, ShapeDefinitionRepresentation};
use crate::entities::{Handle, Ref, ToAny};
use crate::error::{Result, StepError};
use crate::step_construct::ContextTool;
use crate::step_data::{StepFactors, StepModel};
use crate::transfer::{Binder, FinderProcess, ShapeOperations, ShapeProcessor};
use occt_topo::topods::Iterator;
use occt_topo::{MapOfShape, Shape, ShapeEnum, Vertex};

pub struct ActorWrite {
    /// `SetMode`.
    pub mode: StepModelType,
    /// `SetGroupMode`: whether a compound is an assembly.
    pub group_mode: WriteAssembly,
    /// `STEPCAFControl_ActorWrite::RegisterAssembly`: the compounds that are assemblies, whatever `group_mode` says. `None`:
    /// it decides (`SetStdMode`).
    pub assemblies: Option<MapOfShape>,
    /// `SetTolerance`: `None`: taken from the shape.
    pub tolerance: Option<f64>,
    pub context: ContextTool,
    /// `SetShapeFixParameters`.
    pub healing: ShapeProcessor,
    /// `SetShapeProcessFlags`.
    pub operations: ShapeOperations,
}

impl Default for ActorWrite {
    fn default() -> Self {
        Self {
            mode: StepModelType::AsIs,
            group_mode: WriteAssembly::Off,
            assemblies: None,
            tolerance: None,
            context: ContextTool::default(),
            healing: ShapeProcessor::default(),
            operations: ShapeOperations { split_common_vertex: true, direct_faces: true, ..ShapeOperations::default() },
        }
    }
}

impl ActorWrite {
    /// Whether the kind of a shape can be written in this mode.
    /// `STEPControl_ActorWrite::Recognize`.
    pub fn recognize(&self, start: &Shape) -> Result<bool> {
        Err(StepError::NotImplemented("STEPControl_ActorWrite::Recognize"))
    }

    /// `STEPControl_ActorWrite::Transfer`.
    pub fn transfer(&mut self, model: &mut StepModel, start: &Shape, fp: &mut FinderProcess) -> Result<Option<Binder>> {
        Err(StepError::NotImplemented("STEPControl_ActorWrite::Transfer"))
    }

    /// Writes a component. `placement`: where it lies in the assembly, if it was not placed yet.
    /// `STEPControl_ActorWrite::TransferSubShape`.
    pub fn transfer_sub_shape(
        &mut self,
        model: &mut StepModel,
        start: &Shape,
        sdr: Ref<ShapeDefinitionRepresentation>,
        placement: &mut Handle<GeometricRepresentationItem>,
        fp: &mut FinderProcess,
        factors: &StepFactors,
        shape_group: Option<&[Shape]>,
        is_manifold: bool,
    ) -> Result<Option<Binder>> {
        Err(StepError::NotImplemented("STEPControl_ActorWrite::TransferSubShape"))
    }

    /// `STEPControl_ActorWrite::TransferShape`.
    pub fn transfer_shape(
        &mut self,
        model: &mut StepModel,
        start: &Shape,
        sdr: Ref<ShapeDefinitionRepresentation>,
        fp: &mut FinderProcess,
        factors: &StepFactors,
        shape_group: Option<&[Shape]>,
        is_manifold: bool,
    ) -> Result<Option<Binder>> {
        Err(StepError::NotImplemented("STEPControl_ActorWrite::TransferShape"))
    }

    /// `STEPControl_ActorWrite::TransferCompound`.
    pub fn transfer_compound(
        &mut self,
        model: &mut StepModel,
        start: &Shape,
        sdr: Ref<ShapeDefinitionRepresentation>,
        fp: &mut FinderProcess,
        factors: &StepFactors,
    ) -> Result<Option<Binder>> {
        Err(StepError::NotImplemented("STEPControl_ActorWrite::TransferCompound"))
    }

    /// `IsAssembly`, of this class and of `STEPCAFControl_ActorWrite`. The shape may be unpacked: a compound with one part
    /// becomes that part.
    pub fn is_assembly(&self, model: &StepModel, shape: &mut Shape) -> bool {
        if let Some(assemblies) = &self.assemblies {
            return assemblies.contains(shape);
        }
        loop {
            if self.group_mode == WriteAssembly::Off || shape.shape_type() != ShapeEnum::Compound {
                return false;
            }
            let mut parts: Vec<Shape> = Iterator::of(shape).collect();
            let only_vertices = parts.iter().all(|p| p.shape_type() == ShapeEnum::Vertex);
            if !model.parameters.write_vertex_single && only_vertices {
                return false;
            }
            if self.group_mode == WriteAssembly::On {
                return true;
            }
            match parts.len() {
                0 => return false,
                1 => *shape = parts.swap_remove(0),
                _ => return true,
            }
        }
    }

    /// The representation of a group, and whether it was made just now.
    /// `STEPControl_ActorWrite::getNMSSRForGroup`.
    fn nmssr_for_group(
        &self,
        model: &mut StepModel,
        shape_group: &[Shape],
        fp: &mut FinderProcess,
    ) -> Result<(Handle<NonManifoldSurfaceShapeRepresentation>, bool)> {
        Err(StepError::NotImplemented("STEPControl_ActorWrite::getNMSSRForGroup"))
    }

    /// `STEPControl_ActorWrite::mergeInfoForNM`.
    fn merge_info_for_nm(&self, model: &mut StepModel, fp: &mut FinderProcess, info: impl ToAny) -> Result<()> {
        Err(StepError::NotImplemented("STEPControl_ActorWrite::mergeInfoForNM"))
    }

    /// The vertices that are alone in a compound, and whether there are any others.
    /// `STEPControl_ActorWrite::separateShapeToSoloVertex`.
    fn separate_shape_to_solo_vertex(&self, shape: &Shape) -> Result<(Vec<Vertex>, bool)> {
        Err(StepError::NotImplemented("STEPControl_ActorWrite::separateShapeToSoloVertex"))
    }
}

/// `STEPControl_ActorWrite.cxx hasGeometry`.
fn has_geometry(shape: &Shape) -> Result<bool> {
    Err(StepError::NotImplemented("STEPControl_ActorWrite.cxx hasGeometry"))
}

/// `STEPControl_ActorWrite.cxx IsManifoldShape`.
fn is_manifold_shape(shape: &Shape) -> Result<bool> {
    Err(StepError::NotImplemented("STEPControl_ActorWrite.cxx IsManifoldShape"))
}

/// The tolerance that stands in the file.
/// `STEPControl_ActorWrite.cxx UsedTolerance`.
fn used_tolerance(model: &StepModel, tolerance: Option<f64>, shape: &Shape) -> Result<f64> {
    Err(StepError::NotImplemented("STEPControl_ActorWrite.cxx UsedTolerance"))
}

/// The point of a vertex as an element of a set.
/// `STEPControl_ActorWrite.cxx transferVertex`.
fn transfer_vertex(
    model: &mut StepModel,
    fp: &mut FinderProcess,
    vertex: &Shape,
    factors: &StepFactors,
) -> Result<Option<GeometricSetSelect>> {
    Err(StepError::NotImplemented("STEPControl_ActorWrite.cxx transferVertex"))
}
