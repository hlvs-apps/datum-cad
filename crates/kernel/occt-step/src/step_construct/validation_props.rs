// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `STEPConstruct_ValidationProps`: area, volume and centre of a shape, written beside it for a check.
#![allow(unused_variables, dead_code)] // Until the functions are ported.

use crate::entities::step_basic::{ProductDefinition, Unit};
use crate::entities::step_repr::{
    CharacterizedDefinition, NextAssemblyUsageOccurrence, PropertyDefinition, RepresentationContext, RepresentationItem,
};
use crate::entities::{Handle, Ref};
use crate::error::{Result, StepError};
use crate::step_control::WorkSession;
use crate::step_data::{StepFactors, StepModel};
use occt_gp::Pnt;
use occt_topo::Shape;

#[derive(Clone, Copy, Debug, Default)]
pub struct ValidationProps {
    area_unit: Unit,
    vol_unit: Unit,
    assembly_pd: Handle<ProductDefinition>,
}

impl ValidationProps {
    /// `instance`: for a component of an assembly, not for the product.
    /// `STEPConstruct_ValidationProps::AddProp(TopoDS_Shape)`.
    pub fn add_prop(
        &mut self,
        ws: &mut WorkSession,
        shape: &Shape,
        prop: Ref<RepresentationItem>,
        description: &str,
        instance: bool,
    ) -> Result<bool> {
        Err(StepError::NotImplemented("STEPConstruct_ValidationProps::AddProp(TopoDS_Shape)"))
    }

    /// `STEPConstruct_ValidationProps::AddProp(StepRepr_CharacterizedDefinition)`.
    pub fn add_prop_to(
        &mut self,
        ws: &mut WorkSession,
        target: CharacterizedDefinition,
        context: Handle<RepresentationContext>,
        prop: Ref<RepresentationItem>,
        description: &str,
    ) -> Result<bool> {
        Err(StepError::NotImplemented("STEPConstruct_ValidationProps::AddProp(StepRepr_CharacterizedDefinition)"))
    }

    /// `STEPConstruct_ValidationProps::AddArea`.
    pub fn add_area(&mut self, ws: &mut WorkSession, shape: &Shape, area: f64) -> Result<bool> {
        Err(StepError::NotImplemented("STEPConstruct_ValidationProps::AddArea"))
    }

    /// `STEPConstruct_ValidationProps::AddVolume`.
    pub fn add_volume(&mut self, ws: &mut WorkSession, shape: &Shape, volume: f64) -> Result<bool> {
        Err(StepError::NotImplemented("STEPConstruct_ValidationProps::AddVolume"))
    }

    /// `STEPConstruct_ValidationProps::AddCentroid`.
    pub fn add_centroid(&mut self, ws: &mut WorkSession, shape: &Shape, point: &Pnt, instance: bool) -> Result<bool> {
        Err(StepError::NotImplemented("STEPConstruct_ValidationProps::AddCentroid"))
    }

    /// What the property of a shape belongs to, with the context of its representation.
    /// `STEPConstruct_ValidationProps::FindTarget`.
    pub fn find_target(
        &self,
        ws: &mut WorkSession,
        shape: &Shape,
        instance: bool,
    ) -> Result<Option<(CharacterizedDefinition, Handle<RepresentationContext>)>> {
        Err(StepError::NotImplemented("STEPConstruct_ValidationProps::FindTarget"))
    }

    /// `STEPConstruct_ValidationProps::LoadProps`.
    pub fn load_props(ws: &WorkSession) -> Result<Vec<Ref<PropertyDefinition>>> {
        Err(StepError::NotImplemented("STEPConstruct_ValidationProps::LoadProps"))
    }

    /// `STEPConstruct_ValidationProps::GetPropNAUO`.
    pub fn prop_nauo(ws: &WorkSession, pd: Ref<PropertyDefinition>) -> Result<Handle<NextAssemblyUsageOccurrence>> {
        Err(StepError::NotImplemented("STEPConstruct_ValidationProps::GetPropNAUO"))
    }

    /// `STEPConstruct_ValidationProps::GetPropPD`.
    pub fn prop_pd(ws: &WorkSession, pd: Ref<PropertyDefinition>) -> Result<Handle<ProductDefinition>> {
        Err(StepError::NotImplemented("STEPConstruct_ValidationProps::GetPropPD"))
    }

    /// `STEPConstruct_ValidationProps::GetPropShape(StepBasic_ProductDefinition)`.
    pub fn shape_of_product(ws: &WorkSession, pd: Ref<ProductDefinition>) -> Result<Option<Shape>> {
        Err(StepError::NotImplemented("STEPConstruct_ValidationProps::GetPropShape(StepBasic_ProductDefinition)"))
    }

    /// `STEPConstruct_ValidationProps::GetPropShape(StepRepr_PropertyDefinition)`.
    pub fn shape_of_prop(ws: &WorkSession, pd: Ref<PropertyDefinition>) -> Result<Option<Shape>> {
        Err(StepError::NotImplemented("STEPConstruct_ValidationProps::GetPropShape(StepRepr_PropertyDefinition)"))
    }

    /// The number, and whether it is an area (else a volume).
    /// `STEPConstruct_ValidationProps::GetPropReal`.
    pub fn prop_real(model: &StepModel, item: Ref<RepresentationItem>, factors: &StepFactors) -> Result<Option<(f64, bool)>> {
        Err(StepError::NotImplemented("STEPConstruct_ValidationProps::GetPropReal"))
    }

    /// `STEPConstruct_ValidationProps::GetPropPnt`.
    pub fn prop_pnt(
        ws: &WorkSession,
        item: Ref<RepresentationItem>,
        context: Handle<RepresentationContext>,
        factors: &StepFactors,
    ) -> Result<Option<Pnt>> {
        Err(StepError::NotImplemented("STEPConstruct_ValidationProps::GetPropPnt"))
    }

    /// `STEPConstruct_ValidationProps::SetAssemblyShape`.
    pub fn set_assembly_shape(&mut self, ws: &WorkSession, shape: &Shape) -> Result<()> {
        Err(StepError::NotImplemented("STEPConstruct_ValidationProps::SetAssemblyShape"))
    }
}
