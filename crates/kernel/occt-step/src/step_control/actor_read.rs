// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `STEPControl_ActorRead`: translates a product, a link between products or a representation into a shape.
//!
//! The C++ has one name, `TransferEntity`, for each kind of entity; here the kind is in the name. `None`: no result.
#![allow(unused_variables, dead_code)] // Until the functions are ported.

use crate::entities::step_basic::ProductDefinition;
use crate::entities::step_geom::{Axis2Placement3d, GeometricRepresentationItem};
use crate::entities::step_repr::*;
use crate::entities::step_shape::{ContextDependentShapeRepresentation, FaceSurface, ShapeRepresentation};
use crate::entities::{Any, Handle, Ref, ToAny};
use crate::error::{Result, StepError};
use crate::step_data::{StepFactors, StepModel};
use crate::step_to_topods::NmTool;
use crate::transfer::{Binder, ShapeOperations, ShapeProcessor, TransientProcess};
use occt_gp::Trsf;
use occt_topo::{Compound, IndexedDataMapOfShapeListOfShape, Shape, Shell};

pub struct ActorRead {
    nm_tool: NmTool,
    precision: f64,
    max_tol: f64,
    /// `mySRContext`.
    sr_context: Handle<Representation>,
    /// `NM_DETECTED`, a global of the C++: the item that is being translated is not manifold.
    nm_detected: bool,
    /// `SetShapeFixParameters`.
    pub healing: ShapeProcessor,
    /// `SetShapeProcessFlags`.
    pub operations: ShapeOperations,
}

impl Default for ActorRead {
    fn default() -> Self {
        Self {
            nm_tool: NmTool::default(),
            precision: 0.,
            max_tol: 0.,
            sr_context: None,
            nm_detected: false,
            healing: ShapeProcessor::default(),
            operations: ShapeOperations { fix_shape: true, ..ShapeOperations::default() },
        }
    }
}

impl ActorRead {
    /// Whether this actor translates an entity.
    /// `STEPControl_ActorRead::Recognize`.
    pub fn recognize(model: &StepModel, start: impl ToAny) -> Result<bool> {
        Err(StepError::NotImplemented("STEPControl_ActorRead::Recognize"))
    }

    /// Translates a root of the file.
    /// `STEPControl_ActorRead::Transfer`.
    pub fn transfer(&mut self, model: &StepModel, start: Ref<Any>, tp: &mut TransientProcess) -> Result<Option<Binder>> {
        Err(StepError::NotImplemented("STEPControl_ActorRead::Transfer"))
    }

    /// `STEPControl_ActorRead::TransferShape`.
    pub fn transfer_shape(
        &mut self,
        model: &StepModel,
        start: Ref<Any>,
        tp: &mut TransientProcess,
        factors: &StepFactors,
        is_manifold: bool,
        use_trsf: bool,
    ) -> Result<Option<Binder>> {
        Err(StepError::NotImplemented("STEPControl_ActorRead::TransferShape"))
    }

    /// Finds the units and the precision of a representation.
    /// `STEPControl_ActorRead::PrepareUnits`.
    pub fn prepare_units(
        &mut self,
        model: &StepModel,
        rep: Ref<Representation>,
        tp: &mut TransientProcess,
        factors: &mut StepFactors,
    ) -> Result<()> {
        Err(StepError::NotImplemented("STEPControl_ActorRead::PrepareUnits"))
    }

    /// `STEPControl_ActorRead::ResetUnits`.
    pub fn reset_units(&mut self, model: &StepModel, factors: &mut StepFactors) -> Result<()> {
        Err(StepError::NotImplemented("STEPControl_ActorRead::ResetUnits"))
    }

    /// The transformation from one placement to another one. `None`: there is none to be made.
    /// `STEPControl_ActorRead::ComputeTransformation`.
    pub fn compute_transformation(
        &mut self,
        model: &StepModel,
        origin: Handle<Axis2Placement3d>,
        target: Handle<Axis2Placement3d>,
        orig_context: Handle<Representation>,
        targ_context: Handle<Representation>,
        tp: &mut TransientProcess,
        factors: &StepFactors,
    ) -> Result<Option<Trsf>> {
        Err(StepError::NotImplemented("STEPControl_ActorRead::ComputeTransformation"))
    }

    /// `STEPControl_ActorRead::ComputeSRRWT`.
    pub fn compute_srrwt(
        &mut self,
        model: &StepModel,
        srr: Ref<RepresentationRelationship>,
        tp: &mut TransientProcess,
        factors: &StepFactors,
    ) -> Result<Option<Trsf>> {
        Err(StepError::NotImplemented("STEPControl_ActorRead::ComputeSRRWT"))
    }

    /// `STEPControl_ActorRead::TransferEntity(StepBasic_ProductDefinition)`.
    fn transfer_product_definition(
        &mut self,
        model: &StepModel,
        pd: Ref<ProductDefinition>,
        tp: &mut TransientProcess,
        factors: &StepFactors,
        use_trsf: bool,
    ) -> Result<Option<Binder>> {
        Err(StepError::NotImplemented("STEPControl_ActorRead::TransferEntity(StepBasic_ProductDefinition)"))
    }

    /// `STEPControl_ActorRead::TransferEntity(StepRepr_NextAssemblyUsageOccurrence)`.
    fn transfer_nauo(
        &mut self,
        model: &StepModel,
        nauo: Ref<NextAssemblyUsageOccurrence>,
        tp: &mut TransientProcess,
        factors: &StepFactors,
    ) -> Result<Option<Binder>> {
        Err(StepError::NotImplemented("STEPControl_ActorRead::TransferEntity(StepRepr_NextAssemblyUsageOccurrence)"))
    }

    /// With the result: whether it was there before (`isBound`).
    /// `STEPControl_ActorRead::TransferEntity(StepShape_ShapeRepresentation)`.
    fn transfer_shape_representation(
        &mut self,
        model: &StepModel,
        sr: Ref<ShapeRepresentation>,
        tp: &mut TransientProcess,
        factors: &StepFactors,
        use_trsf: bool,
    ) -> Result<(Option<Binder>, bool)> {
        Err(StepError::NotImplemented("STEPControl_ActorRead::TransferEntity(StepShape_ShapeRepresentation)"))
    }

    /// `STEPControl_ActorRead::TransferEntity(StepShape_ContextDependentShapeRepresentation)`.
    fn transfer_cdsr(
        &mut self,
        model: &StepModel,
        cdsr: Ref<ContextDependentShapeRepresentation>,
        tp: &mut TransientProcess,
        factors: &StepFactors,
    ) -> Result<Option<Binder>> {
        Err(StepError::NotImplemented("STEPControl_ActorRead::TransferEntity(StepShape_ContextDependentShapeRepresentation)"))
    }

    /// `nbrep`: which of the two representations is to be read, 0 for the one that was not read yet.
    /// `STEPControl_ActorRead::TransferEntity(StepRepr_ShapeRepresentationRelationship)`.
    fn transfer_srr(
        &mut self,
        model: &StepModel,
        srr: Ref<ShapeRepresentationRelationship>,
        tp: &mut TransientProcess,
        factors: &StepFactors,
        nbrep: i32,
        use_trsf: bool,
    ) -> Result<Option<Binder>> {
        Err(StepError::NotImplemented("STEPControl_ActorRead::TransferEntity(StepRepr_ShapeRepresentationRelationship)"))
    }

    /// `STEPControl_ActorRead::TransferEntity(StepGeom_GeometricRepresentationItem)`.
    fn transfer_geometric_item(
        &mut self,
        model: &StepModel,
        item: Ref<GeometricRepresentationItem>,
        tp: &mut TransientProcess,
        factors: &StepFactors,
        is_manifold: bool,
    ) -> Result<Option<Binder>> {
        Err(StepError::NotImplemented("STEPControl_ActorRead::TransferEntity(StepGeom_GeometricRepresentationItem)"))
    }

    /// `STEPControl_ActorRead::TransferEntity(StepRepr_MappedItem)`.
    fn transfer_mapped_item(
        &mut self,
        model: &StepModel,
        item: Ref<MappedItem>,
        tp: &mut TransientProcess,
        factors: &StepFactors,
    ) -> Result<Option<Binder>> {
        Err(StepError::NotImplemented("STEPControl_ActorRead::TransferEntity(StepRepr_MappedItem)"))
    }

    /// `STEPControl_ActorRead::TransferEntity(StepShape_FaceSurface)`.
    fn transfer_face_surface(
        &mut self,
        model: &StepModel,
        face: Ref<FaceSurface>,
        tp: &mut TransientProcess,
        factors: &StepFactors,
    ) -> Result<Option<Binder>> {
        Err(StepError::NotImplemented("STEPControl_ActorRead::TransferEntity(StepShape_FaceSurface)"))
    }

    /// `STEPControl_ActorRead::TransferEntity(StepRepr_ConstructiveGeometryRepresentationRelationship)`.
    fn transfer_cgrr(
        &mut self,
        model: &StepModel,
        cgrr: Ref<ConstructiveGeometryRepresentationRelationship>,
        tp: &mut TransientProcess,
        factors: &StepFactors,
    ) -> Result<Option<Binder>> {
        Err(StepError::NotImplemented(
            "STEPControl_ActorRead::TransferEntity(StepRepr_ConstructiveGeometryRepresentationRelationship)",
        ))
    }

    /// `STEPControl_ActorRead::TransferEntity(StepRepr_MechanicalDesignAndDraughtingRelationship)`.
    fn transfer_mdadr(
        &mut self,
        model: &StepModel,
        mdadr: Ref<MechanicalDesignAndDraughtingRelationship>,
        tp: &mut TransientProcess,
        factors: &StepFactors,
    ) -> Result<Option<Binder>> {
        Err(StepError::NotImplemented(
            "STEPControl_ActorRead::TransferEntity(StepRepr_MechanicalDesignAndDraughtingRelationship)",
        ))
    }

    /// For files whose products are not looked at (`ReadProductMode` off).
    /// `STEPControl_ActorRead::OldWay`.
    fn old_way(&mut self, model: &StepModel, start: Ref<Any>, tp: &mut TransientProcess) -> Result<Option<Binder>> {
        Err(StepError::NotImplemented("STEPControl_ActorRead::OldWay"))
    }

    /// `STEPControl_ActorRead::closeIDEASShell`.
    fn close_ideas_shell(&mut self, shell: &Shell, closing_shells: &[Shape]) -> Result<Shell> {
        Err(StepError::NotImplemented("STEPControl_ActorRead::closeIDEASShell"))
    }

    /// `STEPControl_ActorRead::computeIDEASClosings`.
    fn compute_ideas_closings(&mut self, comp: &Compound, closings: &mut IndexedDataMapOfShapeListOfShape) -> Result<()> {
        Err(StepError::NotImplemented("STEPControl_ActorRead::computeIDEASClosings"))
    }

    /// The first shape, and what else belongs to it in `compound`.
    /// `STEPControl_ActorRead::TransferRelatedSRR`.
    fn transfer_related_srr(
        &mut self,
        model: &StepModel,
        tp: &mut TransientProcess,
        rep: Ref<ShapeRepresentation>,
        use_trsf: bool,
        read_constructive_geom_rr: bool,
        factors: &StepFactors,
        compound: &mut Compound,
    ) -> Result<Option<Shape>> {
        Err(StepError::NotImplemented("STEPControl_ActorRead::TransferRelatedSRR"))
    }
}

/// `STEPControl_ActorRead.cxx ApplyTransformation`.
fn apply_transformation(shape: &mut Shape, trsf: &Trsf) -> Result<()> {
    Err(StepError::NotImplemented("STEPControl_ActorRead.cxx ApplyTransformation"))
}

/// `level`: how far to go up through the entities that use `start`; OCCT begins with 10.
/// `STEPControl_ActorRead.cxx FindContext`.
fn find_context(model: &StepModel, start: Ref<Any>, tp: &TransientProcess, level: i32) -> Result<Handle<Representation>> {
    Err(StepError::NotImplemented("STEPControl_ActorRead.cxx FindContext"))
}

/// `STEPControl_ActorRead.cxx FindShapeReprType`.
fn find_shape_repr_type(model: &StepModel, start: Handle<Any>) -> Result<i32> {
    Err(StepError::NotImplemented("STEPControl_ActorRead.cxx FindShapeReprType"))
}

/// `STEPControl_ActorRead.cxx getListSDR`.
fn get_list_sdr(model: &StepModel, aspect: Ref<ShapeAspect>, list_sdr: &mut Vec<Ref<Any>>, tp: &TransientProcess) -> Result<()> {
    Err(StepError::NotImplemented("STEPControl_ActorRead.cxx getListSDR"))
}

/// `STEPControl_ActorRead.cxx getSDR`.
fn get_sdr(
    model: &StepModel,
    pds: Ref<ProductDefinitionShape>,
    list_sdr: &mut Vec<Ref<Any>>,
    list_nauo: &mut Vec<Ref<Any>>,
    list_sdr_aspect: &mut Vec<Ref<Any>>,
    tp: &TransientProcess,
) -> Result<()> {
    Err(StepError::NotImplemented("STEPControl_ActorRead.cxx getSDR"))
}

/// `STEPControl_ActorRead.cxx IsNeedRepresentation`.
fn is_need_representation(
    model: &StepModel,
    aspect: Ref<ShapeAspect>,
    rep: Ref<Representation>,
    tp: &TransientProcess,
) -> Result<bool> {
    Err(StepError::NotImplemented("STEPControl_ActorRead.cxx IsNeedRepresentation"))
}
