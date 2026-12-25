// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `STEPConstruct_Assembly`: the link that puts a component into an assembly.

use super::product_definition;
use crate::entities::step_basic::ProductDefinitionOrReference;
use crate::entities::step_basic::{ProductDefinition, ProductDefinitionRelationship};
use crate::entities::step_geom::{Axis2Placement3d, CartesianTransformationOperator3d};
use crate::entities::step_repr::{
    AssemblyComponentUsage, CharacterizedDefinition, ItemDefinedTransformation, NextAssemblyUsageOccurrence,
    ProductDefinitionShape, ProductDefinitionUsage, PropertyDefinition, Representation, RepresentationRelationship,
    RepresentationRelationshipWithTransformation, ShapeRepresentationRelationship,
    ShapeRepresentationRelationshipWithTransformation, Transformation,
};
use crate::entities::step_shape::{ContextDependentShapeRepresentation, ShapeDefinitionRepresentation, ShapeRepresentation};
use crate::entities::{text, EntityClass, Handle, Ref, ToAny};
use crate::error::{OrNull, Result};
use crate::interface::Graph;
use crate::step_data::StepModel;

/// How the component lies in the assembly.
#[derive(Clone, Copy, Debug)]
pub enum Placing {
    /// The placement of the assembly's axes and the one of the component in it (`Ax0`, `Loc`).
    Axes(Handle<Axis2Placement3d>, Handle<Axis2Placement3d>),
    /// For a transformation that scales or mirrors.
    Operator(Handle<CartesianTransformationOperator3d>),
}

#[derive(Clone, Copy, Debug)]
pub struct Assembly {
    component: Ref<ShapeDefinitionRepresentation>,
    assembly: Ref<ShapeDefinitionRepresentation>,
    placing: Placing,
    link: Handle<ContextDependentShapeRepresentation>,
}

impl Assembly {
    /// `Init`.
    pub fn new(
        component: Ref<ShapeDefinitionRepresentation>,
        assembly: Ref<ShapeDefinitionRepresentation>,
        placing: Placing,
    ) -> Self {
        Self { component, assembly, placing, link: None }
    }

    /// `MakeRelationship`. `id` is the id of the link: OCCT counts them from 1 on for as long as the program runs, here
    /// [`ContextTool::next_link`](super::ContextTool::next_link) does it for one file.
    pub fn make_relationship(&mut self, model: &mut StepModel, id: i32) -> Result<()> {
        let sr = representation(model, self.component);
        let sr0 = representation(model, self.assembly);
        let related = product_definition(model, self.component).or_null("the product definition of a component")?;
        let relating = product_definition(model, self.assembly).or_null("the product definition of an assembly")?;
        let relationship = ProductDefinitionRelationship {
            id: text(id.to_string()),
            name: text(""),
            description: text(""),
            relating_product_definition: ProductDefinitionOrReference(relating.to_any()),
            related_product_definition: ProductDefinitionOrReference(related.to_any()),
        };
        let base = AssemblyComponentUsage { base: ProductDefinitionUsage { base: relationship }, reference_designator: None };
        let nauo = model.make(NextAssemblyUsageOccurrence { base });
        let pds = model.make(ProductDefinitionShape {
            base: PropertyDefinition {
                name: text("Placement"),
                description: text("Placement of an item"),
                definition: CharacterizedDefinition(nauo.to_any()),
            },
        });
        let transformation = match self.placing {
            Placing::Axes(origin, target) => model
                .make(ItemDefinedTransformation {
                    name: text(""),
                    description: text(""),
                    transform_item1: origin.map(Into::into),
                    transform_item2: target.map(Into::into),
                })
                .to_any(),
            Placing::Operator(operator) => operator.to_any(),
        };
        let relationship = RepresentationRelationship { name: text(""), description: text(""), rep1: sr, rep2: sr0 };
        let relation = model.make(ShapeRepresentationRelationshipWithTransformation {
            base: RepresentationRelationshipWithTransformation {
                base: ShapeRepresentationRelationship { base: relationship },
                transformation_operator: Transformation(transformation),
            },
        });
        self.link = Some(model.make(ContextDependentShapeRepresentation {
            representation_relation: Some(relation.into()),
            represented_product_relation: Some(pds),
        }));
        Ok(())
    }

    /// `ItemValue`. Before [`Assembly::make_relationship`] the C++ gives back the representation of the component.
    pub fn link(&self) -> Handle<ContextDependentShapeRepresentation> {
        self.link
    }

    /// `ItemLocation`.
    pub fn item_location(&self) -> Handle<Axis2Placement3d> {
        match self.placing {
            Placing::Axes(_, location) => location,
            Placing::Operator(_) => None,
        }
    }

    /// `GetNAUO`.
    pub fn nauo(&self, model: &StepModel) -> Handle<NextAssemblyUsageOccurrence> {
        nauo_of(model, self.link?)
    }

    /// Whether the representations of a link stand the other way round than its products (`CheckSRRReversesNAUO`).
    pub fn check_srr_reverses_nauo(model: &StepModel, graph: &Graph, cdsr: Ref<ContextDependentShapeRepresentation>) -> bool {
        let Some(nauo) = nauo_of(model, cdsr) else { return false };
        let relation = model.get::<RepresentationRelationship>(model[cdsr].representation_relation);
        let Some((rep1, rep2)) = relation.and_then(|r| Some((r.rep1?, r.rep2?))) else { return false };
        let pd1 = product_of(model, graph, rep1);
        let pd2 = product_of(model, graph, rep2);
        let usage = &model[nauo].base.base.base;
        let related = model.cast::<ProductDefinition>(usage.related_product_definition);
        let relating = model.cast::<ProductDefinition>(usage.relating_product_definition);
        if pd1 == related && pd2 == relating {
            return false;
        }
        // One of the two is enough: some files have assemblies whose links do not fit.
        pd2 == related || pd1 == relating
    }
}

fn representation(model: &StepModel, sdr: Ref<ShapeDefinitionRepresentation>) -> Handle<Representation> {
    model.cast::<ShapeRepresentation>(model[sdr].base.used_representation).map(Into::into)
}

fn nauo_of(model: &StepModel, cdsr: Ref<ContextDependentShapeRepresentation>) -> Handle<NextAssemblyUsageOccurrence> {
    model.cast(model.get::<PropertyDefinition>(model[cdsr].represented_product_relation)?.definition)
}

/// The product definition of the first representation of a product that uses `rep` and has one.
fn product_of(model: &StepModel, graph: &Graph, rep: Ref<Representation>) -> Handle<ProductDefinition> {
    graph
        .sharings(rep)
        .iter()
        .filter(|&&r| model.class_of(r) == ShapeDefinitionRepresentation::CLASS)
        .filter_map(|&r| model.cast::<ShapeDefinitionRepresentation>(r))
        .filter(|&sdr| model[sdr].base.used_representation == Some(rep))
        .find_map(|sdr| product_definition(model, sdr))
}
